/*
 * KyteDrop Dual-Lane 9-Bit Serial ESC RCOutput Backend for ArduPilot (ChibiOS)
 *
 * Ported directly from KyteDrop Hardware/motor_bus.c:
 *   - MOTOR1: UART7  TX=PE8 (AF7), RX=PE7 (AF7), DMA2_Stream0 (DMAMUX1 ch8 req 79)
 *   - MOTOR2: USART3 TX=PD8 (AF7), RX=PD9 (AF7), DMA2_Stream1 (DMAMUX1 ch9 req 45)
 *   - Pacer : TIM15 @ 166 us per node burst (1 Mbps, 9-bit wake/mute, 2 stop bits)
 */
#include <hal.h>
#include "RCOutput_KyteESC.h"

#if defined(HAL_KYTE_ESC_ENABLED) && HAL_KYTE_ESC_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <cmath>
#include <cstdio>
#include <cstring>

extern const AP_HAL::HAL &hal;

using namespace ChibiOS;

/* Tunable defaults (can be overridden in hwdef.dat or promoted to AP_Param) */
#ifndef KYTE_ESC_BAUD
#define KYTE_ESC_BAUD                1000000U
#endif
#ifndef KYTE_ESC_MOTORS_PER_LANE
#define KYTE_ESC_MOTORS_PER_LANE     8U
#endif
#ifndef KYTE_ESC_POLES
#define KYTE_ESC_POLES               14U
#endif
#ifndef KYTE_ESC_PWM_FREQ_HZ
#define KYTE_ESC_PWM_FREQ_HZ         20000U
#endif
#ifndef KYTE_ESC_CURRENT_SCALE_A
#define KYTE_ESC_CURRENT_SCALE_A     0.01f
#endif
#ifndef KYTE_ESC_TIME_US
#define KYTE_ESC_TIME_US             166U
#endif
#ifndef KYTE_ESC_ONLINE_TIMEOUT_MS
#define KYTE_ESC_ONLINE_TIMEOUT_MS   200U
#endif
#ifndef KYTE_ESC_REPLY_TIMEOUT_MS
#define KYTE_ESC_REPLY_TIMEOUT_MS    25U
#endif

#define KYTE_BUS_CYCLE_US            ((RCOutput_KyteESC::MAX_PER_LANE + 1U) * KYTE_ESC_TIME_US)
#define KYTE_DMA_CR                  ((1U << DMA_SxCR_PSIZE_Pos) | (1U << DMA_SxCR_MSIZE_Pos) | DMA_SxCR_MINC)
#define KYTE_DMA_TIMEOUT_FAST        200U
#define KYTE_DMA_TIMEOUT_ARM         200000U
#define KYTE_UART_TX_TIMEOUT         200000U
#define KYTE_TIM15_IRQ_PRIO          4U
#define KYTE_UART_ERR_CLR_MASK       (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF)

#define KYTE_FRAME_ADDR_BIT          0x100U
#define KYTE_TELEM_DATA_MASK_14      0x3FU
#define KYTE_TELEM_DATA_MASK_15      0x7FU
#define KYTE_SPEED_ANGLE_SCALE       32768.0f
#define KYTE_SPEED_TO_RPM_SCALE      ((2.0f * 60.0f) / KYTE_SPEED_ANGLE_SCALE)
#define KYTE_TELEM_PREFIX_MASK       0xC0U
#define KYTE_TELEM_PREFIX_TEMP       0x80U
#define KYTE_TELEM_PREFIX_CURRENT    0xC0U

#define KYTE_NTC_BETA                3950.0f
#define KYTE_NTC_TEMP_MIN_C          (-40)
#define KYTE_NTC_TEMP_MAX_C          (150)
#define KYTE_NTC_ADC_MIN             200
#define KYTE_NTC_ADC_MAX             4090
#define KYTE_NTC_ADC_FULL_SCALE      4096.0f
#define KYTE_NTC_INV_T0_K            (1.0f / 298.15f)
#define KYTE_NTC_INV_BETA            (1.0f / KYTE_NTC_BETA)
#define KYTE_NTC_KELVIN_OFFSET       273.15f

#define KYTE_MOTOR1_UART             UART7
#define KYTE_MOTOR1_DMA_STREAM       DMA2_Stream0
#define KYTE_MOTOR1_DMAMUX_CH        DMAMUX1_Channel8
#define KYTE_MOTOR1_DMAMUX_REQ       79U
#define KYTE_MOTOR1_DMA_IFCR_MASK    (0x3DUL << 0U)

#define KYTE_MOTOR2_UART             USART3
#define KYTE_MOTOR2_DMA_STREAM       DMA2_Stream1
#define KYTE_MOTOR2_DMAMUX_CH        DMAMUX1_Channel9
#define KYTE_MOTOR2_DMAMUX_REQ       45U
#define KYTE_MOTOR2_DMA_IFCR_MASK    (0x3DUL << 6U)

/* DMA-safe buffers (32-byte aligned for D-cache invalidation on H7) */
static uint16_t s_motor_tx[RCOutput_KyteESC::LANE_COUNT][RCOutput_KyteESC::MAX_PER_LANE * RCOutput_KyteESC::TX_FRAME_WORDS];
static __attribute__((aligned(32))) uint16_t s_motor_rx[RCOutput_KyteESC::LANE_COUNT][RCOutput_KyteESC::MAX_PER_LANE * RCOutput_KyteESC::RX_FRAME_WORDS];

static volatile uint8_t s_tx_index = 0U;
static volatile uint8_t s_tx_limit = 0U;

static inline void set_pin_af7(stm32_gpio_t *port, uint8_t pin)
{
    port->MODER   = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR |= (3UL << (pin * 2U));
    port->PUPDR  &= ~(3UL << (pin * 2U));
    const uint8_t shift = (uint8_t)((pin & 7U) * 4U);
    if (pin < 8U) {
        port->AFRL = (port->AFRL & ~(0xFUL << shift)) | (7UL << shift);
    } else {
        port->AFRH = (port->AFRH & ~(0xFUL << shift)) | (7UL << shift);
    }
}

void RCOutput_KyteESC::_configure_pins(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    __DSB();
    (void)RCC->AHB4ENR;

    /* MOTOR1: UART7 PE8 (TX), PE7 (RX) AF7 */
    set_pin_af7(GPIOE, 8U);
    set_pin_af7(GPIOE, 7U);
    /* MOTOR2: USART3 PD8 (TX), PD9 (RX) AF7 */
    set_pin_af7(GPIOD, 8U);
    set_pin_af7(GPIOD, 9U);
}

void RCOutput_KyteESC::_configure_peripherals(void)
{
    osalSysLock();

    RCC->AHB1ENR  |= RCC_AHB1ENR_DMA2EN;
    RCC->APB1LENR |= RCC_APB1LENR_UART7EN | RCC_APB1LENR_USART3EN;
    __DSB();
    (void)RCC->APB1LENR;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_UART7RST | RCC_APB1LRSTR_USART3RST;
    RCC->APB1LRSTR &= ~(RCC_APB1LRSTR_UART7RST | RCC_APB1LRSTR_USART3RST);
    __DSB();

    RCC->APB2ENR |= RCC_APB2ENR_TIM15EN;
    __DSB();
    (void)RCC->APB2ENR;
    RCC->APB2RSTR |= RCC_APB2RSTR_TIM15RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_TIM15RST;
    __DSB();

    /* Lane 0: UART7 */
    KYTE_MOTOR1_UART->CR1 &= ~USART_CR1_UE;
    KYTE_MOTOR1_UART->CR1  = USART_CR1_M0 | USART_CR1_WAKE | USART_CR1_MME | USART_CR1_FIFOEN;
    KYTE_MOTOR1_UART->CR2  = (0U << USART_CR2_ADD_Pos) | USART_CR2_STOP_1;
    KYTE_MOTOR1_UART->CR3  = USART_CR3_DMAR | USART_CR3_OVRDIS;
    KYTE_MOTOR1_UART->BRR  = STM32_UART7CLK / KYTE_ESC_BAUD;
    KYTE_MOTOR1_UART->ICR  = 0xFFFFFFFFU;
    KYTE_MOTOR1_UART->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    KYTE_MOTOR1_DMAMUX_CH->CCR  = KYTE_MOTOR1_DMAMUX_REQ;
    DMA2->LIFCR                 = KYTE_MOTOR1_DMA_IFCR_MASK;
    KYTE_MOTOR1_DMA_STREAM->CR &= ~DMA_SxCR_EN;
    while (KYTE_MOTOR1_DMA_STREAM->CR & DMA_SxCR_EN) {}
    KYTE_MOTOR1_DMA_STREAM->PAR  = (uint32_t)&KYTE_MOTOR1_UART->RDR;
    KYTE_MOTOR1_DMA_STREAM->M0AR = (uint32_t)s_motor_rx[0];
    KYTE_MOTOR1_DMA_STREAM->NDTR = _rx_limit;
    KYTE_MOTOR1_DMA_STREAM->CR   = KYTE_DMA_CR;

    /* Lane 1: USART3 */
    KYTE_MOTOR2_UART->CR1 &= ~USART_CR1_UE;
    KYTE_MOTOR2_UART->CR1  = USART_CR1_M0 | USART_CR1_WAKE | USART_CR1_MME | USART_CR1_FIFOEN;
    KYTE_MOTOR2_UART->CR2  = (0U << USART_CR2_ADD_Pos) | USART_CR2_STOP_1;
    KYTE_MOTOR2_UART->CR3  = USART_CR3_DMAR | USART_CR3_OVRDIS;
    KYTE_MOTOR2_UART->BRR  = STM32_USART3CLK / KYTE_ESC_BAUD;
    KYTE_MOTOR2_UART->ICR  = 0xFFFFFFFFU;
    KYTE_MOTOR2_UART->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    KYTE_MOTOR2_DMAMUX_CH->CCR  = KYTE_MOTOR2_DMAMUX_REQ;
    DMA2->LIFCR                 = KYTE_MOTOR2_DMA_IFCR_MASK;
    KYTE_MOTOR2_DMA_STREAM->CR &= ~DMA_SxCR_EN;
    while (KYTE_MOTOR2_DMA_STREAM->CR & DMA_SxCR_EN) {}
    KYTE_MOTOR2_DMA_STREAM->PAR  = (uint32_t)&KYTE_MOTOR2_UART->RDR;
    KYTE_MOTOR2_DMA_STREAM->M0AR = (uint32_t)s_motor_rx[1];
    KYTE_MOTOR2_DMA_STREAM->NDTR = _rx_limit;
    KYTE_MOTOR2_DMA_STREAM->CR   = KYTE_DMA_CR;

    /* TIM15 frame pacer: 1 MHz tick, 166 us period */
    TIM15->CR1  = 0U;
    TIM15->PSC  = (STM32_TIMCLK2 / 1000000U) - 1U;
    TIM15->ARR  = KYTE_ESC_TIME_US - 1U;
    TIM15->DIER = TIM_DIER_UIE;

    nvicEnableVector(STM32_TIM15_NUMBER, KYTE_TIM15_IRQ_PRIO);
    osalSysUnlock();
}

void RCOutput_KyteESC::init()
{
    memset(s_motor_tx, 0, sizeof(s_motor_tx));
    memset(s_motor_rx, 0, sizeof(s_motor_rx));
    memset(_period_us, 0, sizeof(_period_us));
    memset(_last_sent_us, 0, sizeof(_last_sent_us));
    memset(_last_thr, 0, sizeof(_last_thr));
    memset(_rpm_last_ms, 0, sizeof(_rpm_last_ms));

    _motors_per_lane = KYTE_ESC_MOTORS_PER_LANE;
    _tx_limit        = (uint8_t)(_motors_per_lane * TX_FRAME_WORDS);
    _rx_limit        = (uint8_t)(_motors_per_lane * RX_FRAME_WORDS);
    s_tx_limit       = _tx_limit;
    s_tx_index       = 0U;

    _rpm_scale       = ((float)KYTE_ESC_PWM_FREQ_HZ * KYTE_SPEED_TO_RPM_SCALE) / (float)KYTE_ESC_POLES;
    _current_scale_a = KYTE_ESC_CURRENT_SCALE_A;

    _enabled_mask       = 0U;
    _freq_hz            = 400U;
    _last_tx_us         = 0U;
    _corked             = false;
    _safety_on          = false;
    _passthrough_active = false;

    cacheBufferFlush(s_motor_rx, sizeof(s_motor_rx));
    _configure_pins();
    _configure_peripherals();
    _initialized = true;
}

void RCOutput_KyteESC::set_freq(uint32_t chmask, uint16_t freq_hz)
{
    (void)chmask;
    if (freq_hz > 0U) {
        _freq_hz = freq_hz;
    }
}

uint16_t RCOutput_KyteESC::get_freq(uint8_t ch)
{
    (void)ch;
    return _freq_hz;
}

void RCOutput_KyteESC::enable_ch(uint8_t ch)
{
    if (ch < MAX_MOTORS) {
        _enabled_mask |= (1UL << ch);
    }
}

void RCOutput_KyteESC::disable_ch(uint8_t ch)
{
    if (ch < MAX_MOTORS) {
        _enabled_mask &= ~(1UL << ch);
        _period_us[ch] = 0U;
    }
}

void RCOutput_KyteESC::write(uint8_t ch, uint16_t period_us)
{
    if (ch >= MAX_MOTORS) {
        return;
    }
    _period_us[ch] = period_us;
    if (!_corked) {
        push();
    }
}

uint16_t RCOutput_KyteESC::read(uint8_t ch)
{
    return (ch < MAX_MOTORS) ? _period_us[ch] : 0U;
}

void RCOutput_KyteESC::read(uint16_t *period_us, uint8_t len)
{
    if (period_us == nullptr) {
        return;
    }
    for (uint8_t i = 0U; i < len; i++) {
        period_us[i] = (i < MAX_MOTORS) ? _period_us[i] : 0U;
    }
}

uint16_t RCOutput_KyteESC::read_last_sent(uint8_t ch)
{
    return (ch < MAX_MOTORS) ? _last_sent_us[ch] : 0U;
}

void RCOutput_KyteESC::read_last_sent(uint16_t *period_us, uint8_t len)
{
    if (period_us == nullptr) {
        return;
    }
    for (uint8_t i = 0U; i < len; i++) {
        period_us[i] = (i < MAX_MOTORS) ? _last_sent_us[i] : 0U;
    }
}

void RCOutput_KyteESC::cork(void)
{
    _corked = true;
}

void RCOutput_KyteESC::_tim15_irq_handler(void)
{
    TIM15->SR &= ~TIM_SR_UIF;
    const uint8_t idx = s_tx_index;
    if (idx >= s_tx_limit) {
        TIM15->CR1 &= ~TIM_CR1_CEN;
        return;
    }

    KYTE_MOTOR1_UART->RQR = USART_RQR_MMRQ;
    KYTE_MOTOR1_UART->TDR = s_motor_tx[0][idx + 0U] & 0x01FFU;
    KYTE_MOTOR1_UART->TDR = s_motor_tx[0][idx + 1U] & 0x00FFU;
    KYTE_MOTOR1_UART->TDR = s_motor_tx[0][idx + 2U] & 0x00FFU;

    KYTE_MOTOR2_UART->RQR = USART_RQR_MMRQ;
    KYTE_MOTOR2_UART->TDR = s_motor_tx[1][idx + 0U] & 0x01FFU;
    KYTE_MOTOR2_UART->TDR = s_motor_tx[1][idx + 1U] & 0x00FFU;
    KYTE_MOTOR2_UART->TDR = s_motor_tx[1][idx + 2U] & 0x00FFU;

    const uint8_t next = (uint8_t)(idx + TX_FRAME_WORDS);
    s_tx_index = next;
    if (next >= s_tx_limit) {
        TIM15->CR1 &= ~TIM_CR1_CEN;
    }
}

extern "C" void STM32_TIM15_HANDLER(void);
OSAL_IRQ_HANDLER(STM32_TIM15_HANDLER)
{
    OSAL_IRQ_PROLOGUE();
    RCOutput_KyteESC::_tim15_irq_handler();
    OSAL_IRQ_EPILOGUE();
}

void RCOutput_KyteESC::_launch_transfer(void)
{
    TIM15->CR1 &= ~TIM_CR1_CEN;
    TIM15->SR   = 0U;

    KYTE_MOTOR1_DMA_STREAM->CR = KYTE_DMA_CR;
    KYTE_MOTOR2_DMA_STREAM->CR = KYTE_DMA_CR;
    uint32_t timeout = KYTE_DMA_TIMEOUT_FAST;
    while (((KYTE_MOTOR1_DMA_STREAM->CR | KYTE_MOTOR2_DMA_STREAM->CR) & DMA_SxCR_EN) && --timeout) {}

    DMA2->LIFCR                  = KYTE_MOTOR1_DMA_IFCR_MASK;
    KYTE_MOTOR1_UART->ICR        = KYTE_UART_ERR_CLR_MASK;
    KYTE_MOTOR1_UART->RQR        = USART_RQR_RXFRQ | USART_RQR_MMRQ;
    KYTE_MOTOR1_DMA_STREAM->M0AR = (uint32_t)s_motor_rx[0];
    KYTE_MOTOR1_DMA_STREAM->NDTR = _rx_limit;
    KYTE_MOTOR1_DMA_STREAM->CR   = KYTE_DMA_CR | DMA_SxCR_EN;

    DMA2->LIFCR                  = KYTE_MOTOR2_DMA_IFCR_MASK;
    KYTE_MOTOR2_UART->ICR        = KYTE_UART_ERR_CLR_MASK;
    KYTE_MOTOR2_UART->RQR        = USART_RQR_RXFRQ | USART_RQR_MMRQ;
    KYTE_MOTOR2_DMA_STREAM->M0AR = (uint32_t)s_motor_rx[1];
    KYTE_MOTOR2_DMA_STREAM->NDTR = _rx_limit;
    KYTE_MOTOR2_DMA_STREAM->CR   = KYTE_DMA_CR | DMA_SxCR_EN;

    s_tx_index = 0U;
    __DMB();

    TIM15->CNT = 0U;
    TIM15->SR  = 0U;
    TIM15->CR1 = TIM_CR1_CEN;
    TIM15->EGR = TIM_EGR_UG;
}

void RCOutput_KyteESC::push(void)
{
    _corked = false;
    if (!_initialized || _passthrough_active) {
        return;
    }

    const uint32_t now_us = AP_HAL::micros();
    if (_last_tx_us != 0U && (uint32_t)(now_us - _last_tx_us) < KYTE_BUS_CYCLE_US) {
        return;
    }
    _last_tx_us = now_us;

    /* Decode previous DMA RX cycle before re-arming buffers */
    _read_telemetry();

    const bool armed = hal.util->get_soft_armed() && !_safety_on;
    for (uint8_t lane = 0U; lane < LANE_COUNT; lane++) {
        for (uint8_t i = 0U; i < _motors_per_lane; i++) {
            const uint8_t ch      = (uint8_t)((lane * _motors_per_lane) + i);
            const uint8_t node_id = (uint8_t)(i + 1U);
            int16_t thr = 0;

            if (armed && ((_enabled_mask & (1UL << ch)) != 0U) && _period_us[ch] > 1000U) {
                uint32_t us = _period_us[ch];
                if (us > 2000U) {
                    us = 2000U;
                }
                thr = (int16_t)(((us - 1000U) * MAX_THROTTLE + 500U) / 1000U);
                if (thr > (int16_t)MAX_THROTTLE) {
                    thr = (int16_t)MAX_THROTTLE;
                }
            }

            _last_sent_us[ch] = armed ? _period_us[ch] : 0U;
            _last_thr[ch]     = thr;

            uint16_t *const dst = &s_motor_tx[lane][i * TX_FRAME_WORDS];
            const uint16_t w0 = (uint16_t)(KYTE_FRAME_ADDR_BIT | ((thr >> 4) & 0xF0) | node_id);
            const uint16_t w1 = (uint16_t)(thr & 0xFF);
            dst[0] = w0;
            dst[1] = w1;
            dst[2] = (uint16_t)((w0 & 0xFFU) ^ w1);
        }
    }

    _launch_transfer();
}

int16_t RCOutput_KyteESC::_ntc_adc_to_cdeg(uint16_t adc)
{
    const int16_t raw = (int16_t)(adc & 0x7FFFU);
    if (raw <= KYTE_NTC_ADC_MIN || raw >= KYTE_NTC_ADC_MAX) {
        return (int16_t)(KYTE_NTC_TEMP_MAX_C * 100);
    }
    const float r     = (float)raw / (KYTE_NTC_ADC_FULL_SCALE - (float)raw);
    const float inv_t = KYTE_NTC_INV_T0_K + KYTE_NTC_INV_BETA * logf(r);
    float deg         = (1.0f / inv_t) - KYTE_NTC_KELVIN_OFFSET;
    if (deg < (float)KYTE_NTC_TEMP_MIN_C) deg = (float)KYTE_NTC_TEMP_MIN_C;
    if (deg > (float)KYTE_NTC_TEMP_MAX_C) deg = (float)KYTE_NTC_TEMP_MAX_C;
    return (int16_t)(deg * 100.0f);
}

void RCOutput_KyteESC::_read_telemetry(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    const uint8_t total   = (uint8_t)(_motors_per_lane * LANE_COUNT);
    for (uint8_t m = 0U; m < total; m++) {
        if (_rpm_last_ms[m] != 0U && (uint32_t)(now_ms - _rpm_last_ms[m]) > KYTE_ESC_ONLINE_TIMEOUT_MS) {
            update_rpm(m, 0.0f, 0.0f);
            _rpm_last_ms[m] = 0U;
        }
    }

    cacheBufferInvalidate(s_motor_rx, sizeof(s_motor_rx));
    __DMB();

    const uint8_t rx_words = _rx_limit;
    for (uint8_t lane = 0U; lane < LANE_COUNT; lane++) {
        uint8_t idx = 0U;
        while ((uint8_t)(idx + RX_FRAME_WORDS) <= rx_words) {
            volatile uint16_t *const fp = &s_motor_rx[lane][idx];
            const uint16_t w0 = fp[0];
            if ((w0 & KYTE_FRAME_ADDR_BIT) == 0U) {
                idx++;
                continue;
            }
            fp[0] = 0U;

            const uint16_t w1 = fp[1];
            const uint16_t w2 = fp[2];
            const uint16_t w3 = fp[3];
            if (w3 != ((w0 & 0xFFU) ^ w1 ^ w2)) {
                idx++;
                continue;
            }

            const uint8_t node = (uint8_t)((w0 >> 4) & 0x0FU);
            if (node == 0U || node > _motors_per_lane) {
                idx += RX_FRAME_WORDS;
                continue;
            }

            const uint8_t addr = (uint8_t)((lane * _motors_per_lane) + node - 1U);
            const uint8_t type = (uint8_t)(w1 & KYTE_TELEM_PREFIX_MASK);

            if (type == KYTE_TELEM_PREFIX_TEMP) {
                const uint16_t adc = (uint16_t)(((w1 & KYTE_TELEM_DATA_MASK_14) << 8) | w2);
                TelemetryData td {};
                td.temperature_cdeg = _ntc_adc_to_cdeg(adc);
                update_telem_data(addr, td, AP_ESC_Telem_Backend::TelemetryType::TEMPERATURE);
            } else if (type == KYTE_TELEM_PREFIX_CURRENT) {
                const uint16_t counts = (uint16_t)(((w1 & KYTE_TELEM_DATA_MASK_14) << 8) | w2);
                TelemetryData td {};
                td.current = (float)counts * _current_scale_a;
                update_telem_data(addr, td, AP_ESC_Telem_Backend::TelemetryType::CURRENT);
            } else {
                const uint16_t step = (uint16_t)(((w1 & KYTE_TELEM_DATA_MASK_15) << 8) | w2);
                update_rpm(addr, (float)step * _rpm_scale, 0.0f);
                _rpm_last_ms[addr] = now_ms;
            }

            idx += RX_FRAME_WORDS;
        }
    }
}

bool RCOutput_KyteESC::force_safety_on(void)
{
    _safety_on = true;
    return true;
}

void RCOutput_KyteESC::force_safety_off(void)
{
    _safety_on = false;
}

bool RCOutput_KyteESC::get_output_mode_banner(char banner_msg[], uint8_t banner_msg_len) const
{
    snprintf(banner_msg, banner_msg_len, "KyteESC 9-bit 2x%u @ 1M", (unsigned)_motors_per_lane);
    return true;
}

void RCOutput_KyteESC::rcout_thread(void)
{
    while (true) {
        hal.scheduler->delay_microseconds(2000U);
        if (_initialized && !_passthrough_active && !_corked) {
            push();
        }
    }
}

void RCOutput_KyteESC::_arm_rx(uint8_t lane)
{
    DMA_Stream_TypeDef *const s = (lane == 0U) ? KYTE_MOTOR1_DMA_STREAM : KYTE_MOTOR2_DMA_STREAM;
    USART_TypeDef      *const u = (lane == 0U) ? KYTE_MOTOR1_UART       : KYTE_MOTOR2_UART;

    s->CR = KYTE_DMA_CR;
    uint32_t timeout = KYTE_DMA_TIMEOUT_ARM;
    while ((s->CR & DMA_SxCR_EN) && --timeout) {}

    DMA2->LIFCR = (lane == 0U) ? KYTE_MOTOR1_DMA_IFCR_MASK : KYTE_MOTOR2_DMA_IFCR_MASK;
    u->ICR      = KYTE_UART_ERR_CLR_MASK;
    u->RQR      = USART_RQR_RXFRQ | USART_RQR_MMRQ;

    s->M0AR = (uint32_t)s_motor_rx[lane];
    s->NDTR = MAX_PER_LANE * RX_FRAME_WORDS;
    s->CR   = KYTE_DMA_CR | DMA_SxCR_EN;
}

void RCOutput_KyteESC::_send_frame(uint8_t lane, const uint16_t *words, uint8_t n)
{
    USART_TypeDef *const u = (lane == 0U) ? KYTE_MOTOR1_UART : KYTE_MOTOR2_UART;
    for (uint8_t i = 0U; i < n; i++) {
        const uint16_t w = (i == 0U) ? (uint16_t)(words[i] | 0x0100U) : (uint16_t)(words[i] & 0x00FFU);
        uint32_t timeout = KYTE_UART_TX_TIMEOUT;
        while (!(u->ISR & USART_ISR_TXE_TXFNF) && --timeout) {}
        if (timeout == 0U) {
            return;
        }
        u->TDR = w;
    }
    uint32_t timeout = KYTE_UART_TX_TIMEOUT;
    while (!(u->ISR & USART_ISR_TC) && --timeout) {}
}

uint16_t RCOutput_KyteESC::_read_rx(uint8_t lane, uint16_t *out, uint16_t max_words)
{
    DMA_Stream_TypeDef *const s = (lane == 0U) ? KYTE_MOTOR1_DMA_STREAM : KYTE_MOTOR2_DMA_STREAM;
    const uint16_t cap = (uint16_t)(MAX_PER_LANE * RX_FRAME_WORDS);
    uint16_t received  = (uint16_t)(cap - s->NDTR);
    if (received > cap)       received = 0U;
    if (received > max_words) received = max_words;
    if (received == 0U)       return 0U;

    cacheBufferInvalidate(s_motor_rx[lane], sizeof(s_motor_rx[lane]));
    __DMB();
    for (uint16_t i = 0U; i < received; i++) {
        out[i] = s_motor_rx[lane][i];
    }
    return received;
}

bool RCOutput_KyteESC::passthrough_exchange(uint8_t lane,
                                            const uint8_t *tx_bytes, uint8_t tx_len,
                                            uint16_t *rx_words, uint8_t max_rx_words,
                                            uint8_t &rx_count)
{
    rx_count = 0U;
    if (!_initialized || hal.util->get_soft_armed()) {
        return false;
    }
    if (lane >= LANE_COUNT || tx_bytes == nullptr || tx_len < 3U || tx_len > 7U) {
        return false;
    }

    WITH_SEMAPHORE(_passthrough_sem);
    _passthrough_active = true;

    TIM15->CR1 &= ~TIM_CR1_CEN;
    hal.scheduler->delay_microseconds(KYTE_BUS_CYCLE_US);

    uint16_t words[7];
    for (uint8_t i = 0U; i < tx_len; i++) {
        words[i] = tx_bytes[i];
    }

    _arm_rx(lane);
    _send_frame(lane, words, tx_len);

    uint16_t n = 0U;
    const uint32_t t0 = AP_HAL::millis();
    while ((uint32_t)(AP_HAL::millis() - t0) < KYTE_ESC_REPLY_TIMEOUT_MS) {
        n = _read_rx(lane, rx_words, max_rx_words);
        if (n > 0U) {
            break;
        }
        hal.scheduler->delay(1);
    }

    if (n > 0U) {
        hal.scheduler->delay(2);
        const uint16_t n2 = _read_rx(lane, rx_words, max_rx_words);
        if (n2 > n) {
            n = n2;
        }
    }

    rx_count = (uint8_t)n;
    _passthrough_active = false;
    return (n > 0U);
}

#endif /* HAL_KYTE_ESC_ENABLED */
