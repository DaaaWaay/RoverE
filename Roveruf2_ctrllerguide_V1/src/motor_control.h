#pragma once
#include <stdint.h>
void motor_init();
// Logical side commands, -1000..1000; zero PWM when stopped.
void motor_set(int16_t left, int16_t right, bool brake);
void motor_stop_all();
