# Active suspension controller - Raspberry Pi Pico W (RP2040), MicroPython
#
# What it does
#   * Reads an MPU6050 IMU (accelerometer + gyro) over I2C.
#   * Works out body pitch, roll and vertical (bounce) speed.
#   * Three PID controllers (pitch, roll, heave) decide how far to move
#     each of the 4 servos that shift the coilover mounting points.
#   * Logs all IMU data and servo positions to a CSV file on the Pico's flash.
#
# How to use
#   1. Flash MicroPython for the Pico W.
#   2. Edit the SETTINGS section below (pins, lock, PID constants, servo limits).
#   3. Copy this file to the Pico as "main.py" (e.g. with Thonny) so it runs on power-up.
#   4. Keep the robot still for ~2 s after power-up while the gyro calibrates.
#   5. Log files appear on the Pico as log_000.csv, log_001.csv, ... (new one per boot).
#
# Sign conventions (IMU mounted flat, chip side up, X arrow forward, Y arrow left)
#   pitch  > 0  = nose down
#   roll   > 0  = right side down
#   vz     > 0  = body moving up
#   "height" command > 0 = raise that corner

import math
import os
import struct
import time
from machine import I2C, PWM, Pin

# =============================================================================
# SETTINGS - change these, then re-copy the file to the Pico
# =============================================================================

# ---- Servo lock -------------------------------------------------------------
# True  = all servos are held at their centre angle and never move.
#         (IMU data is still read and logged.)
# False = active suspension runs normally.
LOCK_SERVOS = False

# ---- PID constants ----------------------------------------------------------
# Output of every PID is in servo degrees.
# Pitch/roll: input error in degrees of body tilt.
PITCH_KP = 1.0
PITCH_KI = 0.5
PITCH_KD = 0.05

ROLL_KP = 1.0
ROLL_KI = 0.5
ROLL_KD = 0.05

# Heave (bounce damping): input error is vertical speed in m/s.
# Set HEAVE_KP = 0 to turn bounce damping off.
HEAVE_KP = 20.0
HEAVE_KI = 0.0
HEAVE_KD = 0.0

# Largest correction (servo degrees) each PID is allowed to ask for.
PITCH_MAX_OUT = 25.0
ROLL_MAX_OUT = 25.0
HEAVE_MAX_OUT = 10.0

# Body angle to hold (degrees). Leave at 0 for level. Can also be used to
# trim out an IMU that is not mounted perfectly flat.
TARGET_PITCH = 0.0
TARGET_ROLL = 0.0

# ---- Pins -------------------------------------------------------------------
I2C_ID = 0
I2C_SDA_PIN = 20  # GP20 (physical pin 26)
I2C_SCL_PIN = 21  # GP21 (physical pin 27)
MPU_ADDR = 0x68  # 0x69 if the AD0 pin is pulled high

# Order used everywhere: front-left, front-right, rear-left, rear-right
CORNER_NAMES = ("FL", "FR", "RL", "RR")
SERVO_PINS = (6, 7, 8, 9)  # GP2..GP5 = SERVO_1..SERVO_4

# ---- Servo setup ------------------------------------------------------------
SERVO_MIN_US = 500   # pulse width at 0 degrees
SERVO_MAX_US = 2500  # pulse width at SERVO_RANGE_DEG degrees
SERVO_RANGE_DEG = 180.0

# Centre (ride-height) angle of each servo. Also the angle used when locked.
SERVO_CENTER_DEG = (180.0, 180.0, 180.0, 180.0)

# How far each servo may move away from its centre (degrees, both ways).
# Set this to what your linkage can physically do without binding!
SERVO_TRAVEL_DEG = 45.0
# +1 if increasing the servo angle RAISES that corner, -1 if it LOWERS it.
# CHECK THIS on the robot (mirrored left/right servos usually need opposite signs).
SERVO_DIR = (1, 1, 1, 1)

# ---- IMU mounting -----------------------------------------------------------
# Flip to -1 if the logged/printed pitch or roll comes out with the wrong sign.
PITCH_SIGN = 1
ROLL_SIGN = 1

# ---- Filter / loop ----------------------------------------------------------
LOOP_HZ = 50              # control loop rate (servos update at 50 Hz anyway)
COMP_ALPHA = 0.98         # complementary filter: how much to trust the gyro
HEAVE_LEAK_TIME_S = 1.0   # vertical speed estimate slowly decays to 0 (stops drift)
GYRO_CAL_SAMPLES = 200    # samples averaged at start-up for gyro offset

# ---- Logging ----------------------------------------------------------------
LOG_ENABLED = True
LOG_EVERY_N_LOOPS = 1          # 1 = log every loop (50 rows/s), 2 = every other loop...
LOG_MIN_FREE_BYTES = 64 * 1024  # stop logging when flash has less than this left
PRINT_STATUS = True             # print a status line once a second over USB (for testing)

# =============================================================================
# END OF SETTINGS
# =============================================================================

G = 9.81
RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


def clamp(x, low, high):
    if x < low:
        return low
    if x > high:
        return high
    return x


# -----------------------------------------------------------------------------
# MPU6050
# -----------------------------------------------------------------------------
class MPU6050:
    ACCEL_SCALE = 8192.0  # LSB per g  at +-4 g
    GYRO_SCALE = 65.5     # LSB per deg/s at +-500 deg/s

    def __init__(self, i2c, addr):
        self.i2c = i2c
        self.addr = addr
        self.gyro_offset = [0.0, 0.0, 0.0]

        if addr not in i2c.scan():
            raise OSError("MPU6050 not found at address 0x%02X - check wiring" % addr)

        self._write(0x6B, 0x80)  # PWR_MGMT_1: reset
        time.sleep_ms(100)
        self._write(0x6B, 0x01)  # wake up, clock = gyro X PLL
        time.sleep_ms(10)
        self._write(0x19, 0x00)  # SMPLRT_DIV: 1 kHz sample rate
        self._write(0x1A, 0x03)  # CONFIG: digital low-pass filter ~44 Hz
        self._write(0x1B, 0x08)  # GYRO_CONFIG: +-500 deg/s
        self._write(0x1C, 0x08)  # ACCEL_CONFIG: +-4 g
        time.sleep_ms(50)

    def _write(self, reg, value):
        self.i2c.writeto_mem(self.addr, reg, bytes([value]))

    def read_raw(self):
        """Returns accel in g and gyro in deg/s (gyro offset not removed)."""
        data = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">hhhhhhh", data)
        s_a = self.ACCEL_SCALE
        s_g = self.GYRO_SCALE
        return (ax / s_a, ay / s_a, az / s_a), (gx / s_g, gy / s_g, gz / s_g)

    def read(self):
        """Returns accel in g and gyro in deg/s with gyro offset removed."""
        acc, gyro = self.read_raw()
        o = self.gyro_offset
        return acc, (gyro[0] - o[0], gyro[1] - o[1], gyro[2] - o[2])

    def calibrate_gyro(self, samples):
        """Robot must be still. Averages the gyro to find its zero offset."""
        sx = sy = sz = 0.0
        for _ in range(samples):
            _acc, g = self.read_raw()
            sx += g[0]
            sy += g[1]
            sz += g[2]
            time.sleep_ms(5)
        self.gyro_offset = [sx / samples, sy / samples, sz / samples]


# -----------------------------------------------------------------------------
# Servo
# -----------------------------------------------------------------------------
class Servo:
    def __init__(self, pin, center, direction):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(50)
        self.center = center
        self.direction = direction
        self.min_angle = center - SERVO_TRAVEL_DEG
        self.max_angle = center + SERVO_TRAVEL_DEG
        self.angle = center
        self.set_angle(center)

    def set_angle(self, angle):
        angle = clamp(angle, self.min_angle, self.max_angle)
        angle = clamp(angle, 0.0, SERVO_RANGE_DEG)
        pulse_us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle / SERVO_RANGE_DEG
        self.pwm.duty_ns(int(pulse_us * 1000))
        self.angle = angle

    def set_height(self, height):
        """height > 0 raises this corner. Units: servo degrees from centre."""
        self.set_angle(self.center + self.direction * height)


# -----------------------------------------------------------------------------
# PID
# -----------------------------------------------------------------------------
class PID:
    def __init__(self, kp, ki, kd, max_out):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        # Integral, limited so it can never push the output past max_out (anti-windup)
        if self.ki != 0:
            self.integral += error * dt
            limit = self.max_out / abs(self.ki)
            self.integral = clamp(self.integral, -limit, limit)

        # Derivative (0 on the first call)
        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return clamp(out, -self.max_out, self.max_out)


# -----------------------------------------------------------------------------
# Logging
# -----------------------------------------------------------------------------
LOG_HEADER = ("time_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,"
              "pitch_deg,roll_deg,vz_ms,"
              "fl_deg,fr_deg,rl_deg,rr_deg,locked\n")


def flash_free_bytes():
    s = os.statvfs("/")
    return s[0] * s[3]  # block size * free blocks


def open_new_log():
    """Creates log_NNN.csv with the next free number."""
    highest = -1
    for name in os.listdir():
        if name.startswith("log_") and name.endswith(".csv"):
            try:
                highest = max(highest, int(name[4:-4]))
            except ValueError:
                pass
    name = "log_%03d.csv" % (highest + 1)
    f = open(name, "w")
    f.write(LOG_HEADER)
    return f, name


# -----------------------------------------------------------------------------
# Main
# -----------------------------------------------------------------------------
def main():
    # Servos first, so they go straight to centre on power-up
    servos = [Servo(SERVO_PINS[i], SERVO_CENTER_DEG[i], SERVO_DIR[i]) for i in range(4)]

    i2c = I2C(I2C_ID, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=400000)
    imu = MPU6050(i2c, MPU_ADDR)

    print("Calibrating gyro - keep the robot still...")
    imu.calibrate_gyro(GYRO_CAL_SAMPLES)
    print("Gyro offset (deg/s):", imu.gyro_offset)

    pitch_pid = PID(PITCH_KP, PITCH_KI, PITCH_KD, PITCH_MAX_OUT)
    roll_pid = PID(ROLL_KP, ROLL_KI, ROLL_KD, ROLL_MAX_OUT)
    heave_pid = PID(HEAVE_KP, HEAVE_KI, HEAVE_KD, HEAVE_MAX_OUT)

    # Start the angle estimate from the accelerometer
    (ax, ay, az), _g = imu.read()
    pitch = PITCH_SIGN * math.atan2(-ax, math.sqrt(ay * ay + az * az)) * RAD2DEG
    roll = ROLL_SIGN * math.atan2(ay, az) * RAD2DEG
    vz = 0.0

    log_file = None
    if LOG_ENABLED:
        log_file, log_name = open_new_log()
        print("Logging to", log_name)

    print("Servos LOCKED" if LOCK_SERVOS else "Active suspension running")

    period_us = 1000000 // LOOP_HZ
    start_ms = time.ticks_ms()
    last_us = time.ticks_us()
    next_us = time.ticks_add(last_us, period_us)
    loop_count = 0
    imu_errors = 0
    last_second_ms = start_ms

    try:
        while True:
            # ---- Wait for the next loop tick ----
            wait = time.ticks_diff(next_us, time.ticks_us())
            if wait > 0:
                time.sleep_us(wait)
                next_us = time.ticks_add(next_us, period_us)
            else:
                # Running late (e.g. a slow flash write) - don't try to catch up
                next_us = time.ticks_add(time.ticks_us(), period_us)

            now_us = time.ticks_us()
            dt = time.ticks_diff(now_us, last_us) / 1000000.0
            last_us = now_us
            dt = clamp(dt, 0.001, 0.1)  # protect the filters against odd values
            loop_count += 1

            # ---- Read IMU ----
            try:
                (ax, ay, az), (gx, gy, gz) = imu.read()
            except OSError:
                imu_errors += 1  # bad I2C read: keep servos where they are, try again
                continue

            # ---- Pitch / roll: complementary filter ----
            acc_pitch = PITCH_SIGN * math.atan2(-ax, math.sqrt(ay * ay + az * az)) * RAD2DEG
            acc_roll = ROLL_SIGN * math.atan2(ay, az) * RAD2DEG
            pitch = COMP_ALPHA * (pitch + PITCH_SIGN * gy * dt) + (1 - COMP_ALPHA) * acc_pitch
            roll = COMP_ALPHA * (roll + ROLL_SIGN * gx * dt) + (1 - COMP_ALPHA) * acc_roll

            # ---- Vertical speed (for bounce damping) ----
            # Accel along the world "up" direction, minus gravity, in m/s^2
            p = pitch * DEG2RAD * PITCH_SIGN
            r = roll * DEG2RAD * ROLL_SIGN
            up_x = -math.sin(p)
            up_y = math.cos(p) * math.sin(r)
            up_z = math.cos(p) * math.cos(r)
            a_up = (ax * up_x + ay * up_y + az * up_z - 1.0) * G
            # Integrate to speed, with a slow leak back to 0 so it can't drift away
            vz = (vz + a_up * dt) * (1.0 - dt / HEAVE_LEAK_TIME_S)

            # ---- Control ----
            if LOCK_SERVOS:
                for s in servos:
                    s.set_angle(s.center)
            else:
                # Positive outputs mean: raise front / raise right / raise all
                pitch_out = pitch_pid.update(pitch - TARGET_PITCH, dt)
                roll_out = roll_pid.update(roll - TARGET_ROLL, dt)
                heave_out = heave_pid.update(-vz, dt)

                servos[0].set_height(+pitch_out - roll_out + heave_out)  # FL
                servos[1].set_height(+pitch_out + roll_out + heave_out)  # FR
                servos[2].set_height(-pitch_out - roll_out + heave_out)  # RL
                servos[3].set_height(-pitch_out + roll_out + heave_out)  # RR

            # ---- Log ----
            t_ms = time.ticks_diff(time.ticks_ms(), start_ms)
            if log_file is not None and loop_count % LOG_EVERY_N_LOOPS == 0:
                log_file.write("%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f,%.1f,%.1f,%d\n" % (
                    t_ms, ax, ay, az, gx, gy, gz, pitch, roll, vz,
                    servos[0].angle, servos[1].angle, servos[2].angle, servos[3].angle,
                    1 if LOCK_SERVOS else 0))

            # ---- Once a second: save log, check space, print status ----
            if time.ticks_diff(time.ticks_ms(), last_second_ms) >= 1000:
                last_second_ms = time.ticks_ms()
                if log_file is not None:
                    log_file.flush()
                    if flash_free_bytes() < LOG_MIN_FREE_BYTES:
                        log_file.close()
                        log_file = None
                        print("Flash nearly full - logging stopped (control keeps running)")
                if PRINT_STATUS:
                    print("t=%.1fs pitch=%.1f roll=%.1f vz=%.2f servos=%.0f,%.0f,%.0f,%.0f imu_err=%d" % (
                        t_ms / 1000, pitch, roll, vz,
                        servos[0].angle, servos[1].angle, servos[2].angle, servos[3].angle,
                        imu_errors))
    finally:
        # Runs on Ctrl+C / Thonny stop / crash: make sure the log is saved
        if log_file is not None:
            log_file.close()
            print("Log closed")


main()
