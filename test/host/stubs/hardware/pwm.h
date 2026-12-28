// PWM is only used for the buzzer: the simulator reports the tones, see simulator.cpp
#pragma once
#include <Arduino.h>
#define GPIO_FUNC_PWM 4
inline void gpio_set_function(uint32_t, int) {}
inline uint32_t pwm_gpio_to_slice_num(uint32_t gpio) { return gpio; }
inline uint32_t pwm_gpio_to_channel(uint32_t) { return 0; }
inline void pwm_set_chan_level(uint32_t, uint32_t, uint16_t) {}
void pwm_set_clkdiv(uint32_t slice, float divider);
void pwm_set_wrap(uint32_t slice, uint16_t wrap);
void pwm_set_enabled(uint32_t slice, bool enabled);
