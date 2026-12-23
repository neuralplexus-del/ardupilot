/*
 * KyteDrop Dual-Lane 9-Bit Serial ESC RCOutput Backend for ArduPilot (ChibiOS)
 *
 * Drives UART7 (PE8/PE7 AF7, DMA1_Stream4) and USART3 (PD8/PD9 AF7, DMA1_Stream5)
 * paced by TIM15 @ 166 us (1 Mbps, 9-bit wake/mute, 2 stop bits).
 * Feeds RPM, phase current, and NTC temp directly into AP_ESC_Telem.
 * Supports armed-gated diagnostic/config passthrough via MAVLink TUNNEL (0x4B59).
 */
#pragma once

#include "AP_HAL_ChibiOS.h"

#if defined(HAL_KYTE_ESC_ENABLED) && HAL_KYTE_ESC_ENABLED

#include <AP_HAL/RCOutput.h>
#include <AP_HAL/Semaphores.h>
#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>

class ChibiOS::RCOutput_KyteESC : public AP_HAL::RCOutput, public AP_ESC_Telem_Backend {
public:
    static constexpr uint8_t LANE_COUNT       = 2U;
    static constexpr uint8_t MAX_PER_LANE     = 8U;
    static constexpr uint8_t MAX_MOTORS       = LANE_COUNT * MAX_PER_LANE;
    static constexpr uint8_t TX_FRAME_WORDS   = 3U;
    static constexpr uint8_t RX_FRAME_WORDS   = 4U;
    static constexpr uint16_t MAX_THROTTLE    = 2047U;
    static constexpr uint16_t TUNNEL_TYPE_KY  = 0x4B59U; /* "KY" */

    void     init() override;
    void     set_freq(uint32_t chmask, uint16_t freq_hz) override;
    uint16_t get_freq(uint8_t ch) override;
    void     enable_ch(uint8_t ch) override;
    void     disable_ch(uint8_t ch) override;
    void     write(uint8_t ch, uint16_t period_us) override;
    uint16_t read(uint8_t ch) override;
    void     read(uint16_t *period_us, uint8_t len) override;
    uint16_t read_last_sent(uint8_t ch) override;
    void     read_last_sent(uint16_t *period_us, uint8_t len) override;
    void     cork(void) override;
    void     push(void) override;
    bool     force_safety_on(void) override;
    void     force_safety_off(void) override;
    bool     get_output_mode_banner(char banner_msg[], uint8_t banner_msg_len) const override;

    void     rcout_thread(void);

    /* Armed-gated single-lane 9-bit config/diagnostic passthrough exchange */
    bool     passthrough_exchange(uint8_t lane,
                                  const uint8_t *tx_bytes, uint8_t tx_len,
                                  uint16_t *rx_words, uint8_t max_rx_words,
                                  uint8_t &rx_count);

    /* Called from STM32_TIM15_HANDLER ISR */
    static void _tim15_irq_handler(void);

private:
    void     _configure_pins(void);
    void     _configure_peripherals(void);
    void     _launch_transfer(void);
    void     _read_telemetry(void);
    void     _arm_rx(uint8_t lane);
    void     _send_frame(uint8_t lane, const uint16_t *words, uint8_t n);
    uint16_t _read_rx(uint8_t lane, uint16_t *out, uint16_t max_words);
    static int16_t _ntc_adc_to_cdeg(uint16_t adc);

    uint16_t _period_us[MAX_MOTORS];
    uint16_t _last_sent_us[MAX_MOTORS];
    int16_t  _last_thr[MAX_MOTORS];
    uint32_t _enabled_mask;
    uint16_t _freq_hz;
    uint32_t _last_tx_us;
    uint32_t _rpm_last_ms[MAX_MOTORS];
    uint8_t  _motors_per_lane;
    uint8_t  _tx_limit;
    uint8_t  _rx_limit;
    float    _rpm_scale;
    float    _current_scale_a;
    volatile bool _corked;
    volatile bool _safety_on;
    volatile bool _passthrough_active;
    volatile bool _initialized;
    HAL_Semaphore _passthrough_sem;
};

#endif /* HAL_KYTE_ESC_ENABLED */
