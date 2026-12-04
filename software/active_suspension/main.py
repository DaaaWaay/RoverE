# Active suspension controller - Raspberry Pi Pico WH (RP2040), MicroPython
#
#   * Reads an MPU6050 IMU and works out pitch, roll and bounce speed.
#   * Three PIDs (pitch, roll, heave) move 4 servos that shift the coilover mounts.
#   * Over WiFi it streams all IMU + servo data to a laptop and accepts commands
#     (lock/unlock servos, change PID values). Run laptop_link.py on the laptop.
#   * The suspension keeps working with or without the laptop connected.
#
# Sign conventions (IMU flat, chip side up, X arrow forward, Y arrow left)
#   pitch > 0 = nose down,  roll > 0 = right side down,  vz > 0 = moving up
#   corner "height" > 0 = raise that corner

import math
import socket
import struct
import time

import network
from machine import I2C, PWM, Pin

# =============================================================================
# SETTINGS - these are the values used at power-up.
# PID values / lock can also be changed live from the laptop (lost on reboot).
# =============================================================================

# ---- Servo lock -------------------------------------------------------------
# True  = all servos are held at their centre angle and never move.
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

# ---- WiFi -------------------------------------------------------------------
# "ap"      = the Pico makes its own WiFi network; connect the laptop to it.
#             Works anywhere, no router needed. Pico IP is always 192.168.4.1
# "station" = the Pico joins an existing network (router / phone hotspot).
#             The Pico's IP is printed over USB at start-up.
# None      = WiFi off.
WIFI_MODE = "ap"
WIFI_SSID = "RoverE-Suspension"   # network name (made by the Pico in "ap" mode)
WIFI_PASSWORD = "rovere1234"      # at least 8 characters
UDP_PORT = 4210

STREAM_EVERY_N_LOOPS = 1      # 1 = send every loop (50 rows/s), 2 = every other loop...
LAPTOP_TIMEOUT_MS = 5000      # stop streaming if the laptop goes quiet this long
PRINT_STATUS = True           # print a status line once a second over USB (for testing)

# ---- Pins -------------------------------------------------------------------
I2C_ID = 0
I2C_SDA_PIN = 20  # GP20 (physical pin 26)
I2C_SCL_PIN = 21  # GP21 (physical pin 27)
MPU_ADDR = 0x68  # 0x69 if the AD0 pin is pulled high

# Order used everywhere: front-left, front-right, rear-left, rear-right
CORNER_NAMES = ("FL", "FR", "RL", "RR")
SERVO_PINS = (6, 7, 8, 9)  # GP6..GP9 = SERVO_1..SERVO_4

# ---- Servo setup ------------------------------------------------------------
SERVO_MIN_US = 500   # pulse width at 0 degrees
SERVO_MAX_US = 2500  # pulse width at SERVO_RANGE_DEG degrees
SERVO_RANGE_DEG = 180.0

# Centre (ride-height) angle of each servo. Also the angle used when locked.
SERVO_CENTER_DEG = (140.0, 20.0, 0.0, 40.0)

# How far each servo may move away from its centre (degrees, both ways).
# Set this to what your linkage can physically do without binding!
SERVO_TRAVEL_DEG = 30.0

# +1 if increasing the servo angle RAISES that corner, -1 if it LOWERS it.
# CHECK THIS on the robot (mirrored left/right servos usually need opposite signs).
SERVO_DIR = (1, -1, -1, 1)

# ---- IMU mounting -----------------------------------------------------------
# Flip to -1 if the pitch or roll comes out with the wrong sign.
PITCH_SIGN = 1
ROLL_SIGN = 1

# ---- Filter / loop ----------------------------------------------------------
LOOP_HZ = 50              # control loop rate (servos update at 50 Hz anyway)

# Drift correction: gravity (from the accelerometer) is used as the "true down".
GRAVITY_GAIN = 1.0        # how fast tilt is pulled toward gravity (1/s). Higher = less drift, more bump noise
GYRO_BIAS_GAIN = 0.1      # how fast the gyro drift estimate learns (1/s^2). 0 = off
GYRO_BIAS_MAX = 5.0       # largest gyro drift it may learn (deg/s)
GRAVITY_TRUST_G = 0.1     # only trust gravity when total accel is within 1 +- this (g),
                          # i.e. ignore it during bumps, hard braking, etc.
ACCEL_OFFSET_TIME_S = 5.0 # vertical accel offset is learned over this time (stops vz drift)
HEAVE_LEAK_TIME_S = 1.0   # vertical speed estimate slowly decays to 0 (extra drift protection)
GYRO_CAL_SAMPLES = 200    # samples averaged at start-up for gyro offset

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
        self.max = max_out
        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error, dt):
        # Integral, limited so it can never push the output past max (anti-windup)
        if self.ki != 0:
            self.integral += error * dt
            limit = self.max / abs(self.ki)
            self.integral = clamp(self.integral, -limit, limit)

        # Derivative (0 on the first call)
        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return clamp(out, -self.max, self.max)


# -----------------------------------------------------------------------------
# WiFi link
# -----------------------------------------------------------------------------
# Data rows sent to the laptop start with "D," followed by these columns.
# (laptop_link.py has the same list - keep them in step.)
DATA_COLUMNS = ("time_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,"
                "pitch_deg,roll_deg,vz_ms,pitch_drift_dps,roll_drift_dps,"
                "fl_deg,fr_deg,rl_deg,rr_deg,locked")


def start_wifi():
    """Starts WiFi and returns a non-blocking UDP socket, or None if it failed."""
    if WIFI_MODE is None:
        return None

    if WIFI_MODE == "ap":
        wlan = network.WLAN(network.AP_IF)
        wlan.config(essid=WIFI_SSID, password=WIFI_PASSWORD)
        wlan.active(True)
        while not wlan.active():
            time.sleep_ms(100)
        print("WiFi network '%s' started" % WIFI_SSID)
    else:
        wlan = network.WLAN(network.STA_IF)
        wlan.active(True)
        wlan.config(pm=0xa11140)  # WiFi power saving off = lower delay
        wlan.connect(WIFI_SSID, WIFI_PASSWORD)
        print("Joining WiFi '%s'..." % WIFI_SSID)
        for _ in range(150):  # wait up to 15 s
            if wlan.isconnected():
                break
            time.sleep_ms(100)
        if not wlan.isconnected():
            print("WiFi failed - running WITHOUT the laptop link")
            wlan.active(False)
            return None

    print("Pico IP: %s  UDP port: %d" % (wlan.ifconfig()[0], UDP_PORT))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", UDP_PORT))
    sock.setblocking(False)
    return sock


def settings_text(pids, state):
    """One line listing everything that can be changed from the laptop."""
    text = "locked=%d target_pitch=%.2f target_roll=%.2f" % (
        state["locked"], state["target_pitch"], state["target_roll"])
    for name in ("pitch", "roll", "heave"):
        p = pids[name]
        text += " | %s_kp=%g %s_ki=%g %s_kd=%g %s_max=%g" % (
            name, p.kp, name, p.ki, name, p.kd, name, p.max)
    return text


def handle_command(text, pids, state):
    """Runs one command from the laptop. Returns the reply text (or None)."""
    parts = text.split()
    if not parts or parts[0] == "hello":  # "hello" just says "I'm here"
        return None
    cmd = parts[0]

    if cmd == "lock":
        state["locked"] = True
    elif cmd == "unlock":
        for p in pids.values():
            p.reset()  # start fresh so the servos don't jump
        state["locked"] = False
    elif cmd == "reset":
        for p in pids.values():
            p.reset()
    elif cmd == "get":
        pass
    elif cmd == "set" and len(parts) >= 3 and len(parts) % 2 == 1:
        # "set name value [name value ...]" - all are checked before any is changed
        changes = []
        for i in range(1, len(parts), 2):
            name = parts[i]
            try:
                value = float(parts[i + 1])
            except ValueError:
                return "ERR not a number: " + parts[i + 1]
            if name in ("target_pitch", "target_roll"):
                changes.append((state, name, value))
                continue
            axis, _, gain = name.partition("_")
            if axis not in pids or gain not in ("kp", "ki", "kd", "max"):
                return "ERR unknown setting: " + name
            if gain == "max" and value < 0:
                return "ERR max must be >= 0"
            changes.append((pids[axis], gain, value))
        for target, name, value in changes:
            if isinstance(target, dict):
                target[name] = value
            else:
                setattr(target, name, value)
    else:
        return "ERR unknown command: " + text

    return "OK " + settings_text(pids, state)


# -----------------------------------------------------------------------------
# Main
# -----------------------------------------------------------------------------
def main():
    # Servos first, so they go straight to centre on power-up
    servos = [Servo(SERVO_PINS[i], SERVO_CENTER_DEG[i], SERVO_DIR[i]) for i in range(4)]

    i2c = I2C(I2C_ID, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=400000)
    imu = MPU6050(i2c, MPU_ADDR)

    sock = start_wifi()

    print("Calibrating gyro - keep the robot still...")
    imu.calibrate_gyro(GYRO_CAL_SAMPLES)
    print("Gyro offset (deg/s):", imu.gyro_offset)

    pids = {
        "pitch": PID(PITCH_KP, PITCH_KI, PITCH_KD, PITCH_MAX_OUT),
        "roll": PID(ROLL_KP, ROLL_KI, ROLL_KD, ROLL_MAX_OUT),
        "heave": PID(HEAVE_KP, HEAVE_KI, HEAVE_KD, HEAVE_MAX_OUT),
    }
    # Things the laptop can change while running
    state = {"locked": LOCK_SERVOS, "target_pitch": TARGET_PITCH, "target_roll": TARGET_ROLL}

    # Start the angle estimate from the accelerometer
    (ax, ay, az), _g = imu.read()
    pitch = PITCH_SIGN * math.atan2(-ax, math.sqrt(ay * ay + az * az)) * RAD2DEG
    roll = ROLL_SIGN * math.atan2(ay, az) * RAD2DEG
    vz = 0.0
    pitch_bias = 0.0     # learned gyro drift (deg/s), on top of the start-up calibration
    roll_bias = 0.0
    a_up_offset = 0.0    # learned vertical accel error (m/s^2)

    laptop = None        # laptop address, learnt from the first message it sends
    laptop_heard_ms = 0
    send_errors = 0

    print("Servos LOCKED" if state["locked"] else "Active suspension running")

    period_us = 1000000 // LOOP_HZ
    start_ms = time.ticks_ms()
    last_us = time.ticks_us()
    next_us = time.ticks_add(last_us, period_us)
    loop_count = 0
    imu_errors = 0
    last_second_ms = start_ms

    while True:
        # ---- Wait for the next loop tick ----
        wait = time.ticks_diff(next_us, time.ticks_us())
        if wait > 0:
            time.sleep_us(wait)
            next_us = time.ticks_add(next_us, period_us)
        else:
            # Running late - don't try to catch up
            next_us = time.ticks_add(time.ticks_us(), period_us)

        now_us = time.ticks_us()
        dt = time.ticks_diff(now_us, last_us) / 1000000.0
        last_us = now_us
        dt = clamp(dt, 0.001, 0.1)  # protect the filters against odd values
        loop_count += 1

        # ---- Commands from the laptop (never waits) ----
        if sock is not None:
            for _ in range(4):  # handle at most a few per loop
                try:
                    data, addr = sock.recvfrom(512)
                except OSError:
                    break  # nothing waiting
                if laptop is None or addr != laptop:
                    print("Laptop connected:", addr[0])
                laptop = addr
                laptop_heard_ms = time.ticks_ms()
                try:
                    reply = handle_command(data.decode().strip(), pids, state)
                except Exception as e:  # a bad message must never stop the suspension
                    reply = "ERR " + str(e)
                if reply:
                    try:
                        sock.sendto(reply.encode(), laptop)
                    except OSError:
                        send_errors += 1

        # ---- Read IMU ----
        try:
            (ax, ay, az), (gx, gy, gz) = imu.read()
        except OSError:
            imu_errors += 1  # bad I2C read: keep servos where they are, try again
            continue

        # ---- Pitch / roll with drift correction ----
        # 1) Gyro: fast and smooth, but drifts. Remove the learned drift.
        pitch += (PITCH_SIGN * gy - pitch_bias) * dt
        roll += (ROLL_SIGN * gx - roll_bias) * dt

        # 2) Gravity: never drifts, but is only trustworthy when the robot is
        #    not being shaken or accelerated (total accel close to 1 g).
        ayz = math.sqrt(ay * ay + az * az)
        a_total = math.sqrt(ax * ax + ayz * ayz)
        if abs(a_total - 1.0) < GRAVITY_TRUST_G:
            pitch_err = PITCH_SIGN * math.atan2(-ax, ayz) * RAD2DEG - pitch
            roll_err = ROLL_SIGN * math.atan2(ay, az) * RAD2DEG - roll
            # Pull the angle toward gravity
            pitch += pitch_err * GRAVITY_GAIN * dt
            roll += roll_err * GRAVITY_GAIN * dt
            # If the error keeps pointing one way, the gyro is drifting: learn it
            pitch_bias = clamp(pitch_bias - pitch_err * GYRO_BIAS_GAIN * dt, -GYRO_BIAS_MAX, GYRO_BIAS_MAX)
            roll_bias = clamp(roll_bias - roll_err * GYRO_BIAS_GAIN * dt, -GYRO_BIAS_MAX, GYRO_BIAS_MAX)

        # ---- Vertical speed (for bounce damping) ----
        # Accel along the world "up" direction, minus gravity, in m/s^2
        p = pitch * DEG2RAD * PITCH_SIGN
        r = roll * DEG2RAD * ROLL_SIGN
        up_x = -math.sin(p)
        up_y = math.cos(p) * math.sin(r)
        up_z = math.cos(p) * math.cos(r)
        a_up = (ax * up_x + ay * up_y + az * up_z - 1.0) * G
        # On average the robot isn't going anywhere vertically, so any long-term
        # average of a_up is sensor error (e.g. it reads 1.02 g at rest). Remove it.
        a_up_offset += (a_up - a_up_offset) * dt / ACCEL_OFFSET_TIME_S
        a_up -= a_up_offset
        # Integrate to speed, with a slow leak back to 0 so it can't drift away
        vz = (vz + a_up * dt) * (1.0 - dt / HEAVE_LEAK_TIME_S)

        # ---- Control ----
        if state["locked"]:
            for s in servos:
                s.set_angle(s.center)
        else:
            # Positive outputs mean: raise front / raise right / raise all
            pitch_out = pids["pitch"].update(pitch - state["target_pitch"], dt)
            roll_out = pids["roll"].update(roll - state["target_roll"], dt)
            heave_out = pids["heave"].update(-vz, dt)

            servos[0].set_height(+pitch_out - roll_out + heave_out)  # FL
            servos[1].set_height(+pitch_out + roll_out + heave_out)  # FR
            servos[2].set_height(-pitch_out - roll_out + heave_out)  # RL
            servos[3].set_height(-pitch_out + roll_out + heave_out)  # RR

        # ---- Stream data to the laptop ----
        t_ms = time.ticks_diff(time.ticks_ms(), start_ms)
        if laptop is not None and loop_count % STREAM_EVERY_N_LOOPS == 0:
            row = "D,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%d" % (
                t_ms, ax, ay, az, gx, gy, gz, pitch, roll, vz, pitch_bias, roll_bias,
                servos[0].angle, servos[1].angle, servos[2].angle, servos[3].angle,
                1 if state["locked"] else 0)
            try:
                sock.sendto(row.encode(), laptop)
            except OSError:
                send_errors += 1  # WiFi busy: drop this row, never wait

        # ---- Once a second: check laptop, print status ----
        if time.ticks_diff(time.ticks_ms(), last_second_ms) >= 1000:
            last_second_ms = time.ticks_ms()
            if laptop is not None and time.ticks_diff(last_second_ms, laptop_heard_ms) > LAPTOP_TIMEOUT_MS:
                print("Laptop gone quiet - streaming stopped")
                laptop = None
            if PRINT_STATUS:
                print("t=%.1fs pitch=%.1f roll=%.1f vz=%.2f drift=%.2f,%.2f servos=%.0f,%.0f,%.0f,%.0f "
                      "locked=%d laptop=%s imu_err=%d send_err=%d" % (
                          t_ms / 1000, pitch, roll, vz, pitch_bias, roll_bias,
                          servos[0].angle, servos[1].angle, servos[2].angle, servos[3].angle,
                          state["locked"], "yes" if laptop else "no", imu_errors, send_errors))


main()
