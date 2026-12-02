#pragma once
#define BLE_DEVICE_NAME "ROVER_BLE"
// TODO: Verify actual GPIO numbers, motor positions and polarity before power-on.
// 上电前必须核对实车 GPIO、轮位及方向；以下仅为暂定接线。
// GPIO numbers, not physical header pin numbers. Independent PWM + DIR mode.
#define LF_PWM_PIN 2
#define LF_DIR_PIN 3
#define LR_PWM_PIN 6
#define LR_DIR_PIN 7
#define RF_PWM_PIN 4
#define RF_DIR_PIN 5
#define RR_PWM_PIN 8
#define RR_DIR_PIN 9
// TODO: Test each wheel separately and change 0/1 as required.
#define LF_MOTOR_INVERT 0
#define LR_MOTOR_INVERT 0
#define RF_MOTOR_INVERT 1
#define RR_MOTOR_INVERT 1
// Safety interlock: set to 1 only after verifying wiring and driver mode.
// 安全锁：核对接线和驱动器模式后才改为 1。
#define MOTOR_WIRING_CONFIRMED 1
#define PWM_FREQ_HZ 20000u
#define PWM_CMD_MAX 1000
#define CONTROL_LOOP_HZ 100
#define CONTROL_LOOP_US (1000000u / CONTROL_LOOP_HZ)
#define SLEW_RATE_PER_TICK 20
#define FAILSAFE_TIMEOUT_MS 250
