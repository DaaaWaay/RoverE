#include "motor_control.h"
#include "config.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include <algorithm>
struct Motor { unsigned pwm, dir; bool invert; };
static constexpr Motor motors[] = {
    {LF_PWM_PIN, LF_DIR_PIN, LF_MOTOR_INVERT},
    {LR_PWM_PIN, LR_DIR_PIN, LR_MOTOR_INVERT},
    {RF_PWM_PIN, RF_DIR_PIN, RF_MOTOR_INVERT},
    {RR_PWM_PIN, RR_DIR_PIN, RR_MOTOR_INVERT}
};
constexpr bool valid_pins() {
    unsigned pins[] = {LF_PWM_PIN, LF_DIR_PIN, LR_PWM_PIN, LR_DIR_PIN,
                       RF_PWM_PIN, RF_DIR_PIN, RR_PWM_PIN, RR_DIR_PIN};
    for (unsigned i=0; i<8; ++i) {
        if (pins[i]>28 || pins[i]==23 || pins[i]==24 || pins[i]==25) return false;
        for (unsigned j=0; j<i; ++j) if (pins[i]==pins[j]) return false;
    }
    // RP2040 PWM channels repeat every 16 GPIOs.
    for (unsigned i=0; i<4; ++i)
        for (unsigned j=0; j<i; ++j)
            if (motors[i].pwm%16==motors[j].pwm%16) return false;
    return true;
}
static_assert(valid_pins(), "Invalid or conflicting motor GPIO/PWM channels");
static uint32_t period;
void motor_init() {
    // Hold all outputs low before enabling PWM. 上电初始化先保持低电平。
    for (const auto &m : motors) {
        gpio_init(m.pwm); gpio_put(m.pwm, 0); gpio_set_dir(m.pwm, GPIO_OUT);
        gpio_init(m.dir); gpio_put(m.dir, 0); gpio_set_dir(m.dir, GPIO_OUT);
    }
    period = clock_get_hz(clk_sys)/PWM_FREQ_HZ;
    if (period > 65535 || period < 2) period = 65535;
    for (const auto &m : motors) {
        unsigned slice = pwm_gpio_to_slice_num(m.pwm);
        pwm_set_enabled(slice, false);
        pwm_set_clkdiv(slice, 1.0f);
        pwm_set_wrap(slice, period-1);
        pwm_set_gpio_level(m.pwm, 0);
    }
    for (const auto &m : motors) gpio_set_function(m.pwm, GPIO_FUNC_PWM);
    for (const auto &m : motors) pwm_set_enabled(pwm_gpio_to_slice_num(m.pwm), true);
}
void motor_stop_all() {
    // Zero duty; physical braking depends on the driver mode.
    for (const auto &m : motors) pwm_set_gpio_level(m.pwm, 0);
}
static void set_channel(const Motor &m, int value) {
    value = std::clamp(value, -PWM_CMD_MAX, PWM_CMD_MAX);
    if (!value) { pwm_set_gpio_level(m.pwm, 0); return; }
    gpio_put(m.dir, (value > 0) != m.invert);
    unsigned magnitude = value < 0 ? -value : value;
    pwm_set_gpio_level(m.pwm, magnitude*period/PWM_CMD_MAX);
}
void motor_set(int16_t left, int16_t right, bool brake) {
    if (brake || !MOTOR_WIRING_CONFIRMED) { motor_stop_all(); return; }
    for (unsigned i=0; i<4; ++i) set_channel(motors[i], i<2 ? left : right);
}
