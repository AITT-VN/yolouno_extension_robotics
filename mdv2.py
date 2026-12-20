from micropython import const
from machine import SoftI2C, Pin, PWM
from time import ticks_ms, ticks_diff
from setting import *
from utility import *
from constants import *

MDV2_STEPPER1 = const(0)
MDV2_STEPPER2 = const(1)

MDV2_DEFAULT_I2C_ADDRESS = 0x54

# version command
CMD_FIRMWARE_INFO = const(0x00)

MDV2_REG_RESET_ENC  = const(0)

MDV2_REG_MOTOR_INDEX = const(16) # set motor speed - motor index
MDV2_REG_MOTOR_SPEED = const(18) # set motor speed - speed

MDV2_REG_MOTOR_BRAKE = const(22)
MDV2_REG_REVERSE     = const(23)

MDV2_REG_SERVO1 = const(24)
MDV2_REG_SERVO2 = const(26)
MDV2_REG_SERVO3 = const(28)
MDV2_REG_SERVO4 = const(30)
MDV2_REG_SERVOS = [MDV2_REG_SERVO1, MDV2_REG_SERVO2, MDV2_REG_SERVO3, MDV2_REG_SERVO4]

# Read-only registers
MDV2_REG_FW_VERSION     = const(40)
MDV2_REG_WHO_AM_I       = const(42)
MDV2_REG_BATTERY        = const(43)
MDV2_REG_ENCODER1       = const(44)
MDV2_REG_ENCODER2       = const(48)
MDV2_REG_SPEED_E1       = const(52)
MDV2_REG_SPEED_E2       = const(54)

# Motor / servo protection (firmware 1.3: CH32V203 on ORC Hub rev F, RP2040 on rev D / E).
# Older firmware ignores writes to these registers, so the functions below are safe there.
MDV2_REG_FAULT          = const(56)  # motors cut by the stall protection now
MDV2_REG_FAULT_LATCHED  = const(57)  # motors cut since the last clear
MDV2_REG_STATUS         = const(58)  # bit 0: the command timeout stopped the motors
MDV2_REG_FAULT_CLEAR    = const(64)
MDV2_REG_CONFIG_RESET   = const(65)  # write 0xA5: all protection settings to defaults
MDV2_REG_SERVO_RELEASE  = const(66)
MDV2_REG_MOTOR_VOLTAGE  = const(68)  # u8 x 4 (M1, M2, E1, E2), 0.1 V, 0 = no limit
MDV2_REG_RAMP_MS        = const(72)
MDV2_REG_STALL_MS       = const(74)
MDV2_REG_STALL_COOL_MS  = const(76)
MDV2_REG_STALL_POWER    = const(78)
MDV2_REG_CMD_TIMEOUT_MS = const(80)
MDV2_REG_SERVO_MIN_US   = const(84)  # u16 x 4
MDV2_REG_SERVO_MAX_US   = const(92)  # u16 x 4
MDV2_REG_SERVO_SPEED    = const(100) # u16 x 4, degrees per second, 0 = no limit
_MDV2_PORTS = (M1, M2, E1, E2)       # order of the per-motor registers

MOTOR_FREQ = const(1000)
MOTOR_MAX_DUTY = const(1023)
M3_IN1_PIN = D2_PIN
M3_IN2_PIN = A3_PIN
M4_IN1_PIN = A7_PIN
M4_IN2_PIN = A6_PIN

class MotorDriverV2():
    def __init__(self, address=MDV2_DEFAULT_I2C_ADDRESS):
        self._i2c = SoftI2C(scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=100000)
        self._addr = address
        self._encoders = [0, 0]
        self._speeds = [0, 0]
        self._reverse = [0, 0] # reverse status of encoders
        
        # ESP32-S3 motor pins. Stop using D2, A3, A6, A7 pin on YoloUNO.
        # Each H-bridge input keeps its own LEDC channel for the whole lifetime of
        # the driver. Do NOT deinit()/init() them to switch direction: since
        # MicroPython 1.26 PWM.deinit() no longer detaches the LEDC signal from the
        # pin (it only calls ledc_stop()), so the freed channel gets handed to the
        # next init() while the old pin is still wired to it. Both inputs of the
        # bridge then carry the same waveform and the motor never turns.
        self.m3_1 = PWM(Pin(M3_IN1_PIN), freq=MOTOR_FREQ, duty=0)
        self.m3_2 = PWM(Pin(M3_IN2_PIN), freq=MOTOR_FREQ, duty=0)
        self.m4_1 = PWM(Pin(M4_IN1_PIN), freq=MOTOR_FREQ, duty=0)
        self.m4_2 = PWM(Pin(M4_IN2_PIN), freq=MOTOR_FREQ, duty=0)
        
        # check i2c connection
        try:
            who_am_i = self._read_8(MDV2_REG_WHO_AM_I)
        except OSError:
            who_am_i = 0

        if who_am_i != MDV2_DEFAULT_I2C_ADDRESS:
            raise RuntimeError("Motor driver not found. Expected: " + str(address) + ", scanned: " + str(who_am_i))
        else:
            # The board keeps its settings while the Yolo UNO restarts: every program starts
            # from the protection defaults (stall cut-off on E1 / E2 only).
            self._rated = {M3: 0, M4: 0}   # rated voltage of the ESP32-driven ports
            self._bat = 0
            self._bat_ms = 0
            self._write_8(MDV2_REG_CONFIG_RESET, 0xA5)
            self.stop(ALL)

    #################### BASIC  FUNCTIONS ####################

    def fw_version(self):
        minor = self._read_8(MDV2_REG_FW_VERSION)
        major = self._read_8(MDV2_REG_FW_VERSION + 1)
        return("{}.{}".format(major, minor))

    def battery(self):
        battery = self._read_8(MDV2_REG_BATTERY)
        return round(battery/10, 1)
    
    #################### ESP32 MOTOR CONTROL ##################
    def _esp_scale(self, index):
        # rated-voltage limit for M3 / M4 (the board does it for the other ports)
        rated = self._rated.get(index, 0)
        if not rated:
            return 1
        if self._bat == 0 or ticks_diff(ticks_ms(), self._bat_ms) > 1000:
            try:
                self._bat = self.battery()
            except OSError:
                pass
            self._bat_ms = ticks_ms()
        if self._bat < 3 or self._bat <= rated:
            return 1
        return rated / self._bat

    def _set_motors_esp(self, index, value=0):
        value = max(min(100, value), -100)
        duty = int(translate(abs(value), 0, 100, 0, MOTOR_MAX_DUTY))
        if index in (M3, M4):
            duty = int(duty * self._esp_scale(index))

        if index & M3:
            if value >= 0: # Forward
                self.m3_2.duty(0)
                self.m3_1.duty(duty)
            else: # Backward
                self.m3_1.duty(0)
                self.m3_2.duty(duty)

        if index & M4:
            if value >= 0: # Forward
                self.m4_2.duty(0)
                self.m4_1.duty(duty)
            else: # Backward
                self.m4_1.duty(0)
                self.m4_2.duty(duty)

    def _brake_motors_esp(self, index):
        # Both inputs driven high shorts the motor through the H-bridge
        if index & M3:
            self.m3_1.duty(MOTOR_MAX_DUTY)
            self.m3_2.duty(MOTOR_MAX_DUTY)
        if index & M4:
            self.m4_1.duty(MOTOR_MAX_DUTY)
            self.m4_2.duty(MOTOR_MAX_DUTY)

    #################### MOTOR CONTROL ####################

    def set_motors(self, motors, speed):
        self._write_16_array(MDV2_REG_MOTOR_INDEX, [motors, int(round(speed*10))])
        for i in [M3, M4]:
            if motors&i:
                self._set_motors_esp(i ,speed)
        
    def stop(self, motors=ALL):
        self._set_motors_esp(motors ,0)
        self.set_motors(motors, 0)

    def brake(self, motors=ALL):
        self._write_8(MDV2_REG_MOTOR_BRAKE, motors)
        for i in [M3, M4]:
            if motors&i:
                self._brake_motors_esp(i)

    def set_servo(self, index, angle, max=180):
        angle = int(angle*180/max)
        self._write_16(MDV2_REG_SERVOS[index], angle)

    #################### PROTECTION (firmware 1.3) ####################

    def set_motor_voltage(self, motors, volts):
        # Rated voltage of the motors on these ports: speed 100 % then gives this voltage on
        # average whatever the battery (6 V TT motor on a 3S pack). 0 = no limit.
        dv = int(max(0, min(25.5, volts)) * 10)
        for i in range(4):
            if motors & _MDV2_PORTS[i]:
                self._write_8(MDV2_REG_MOTOR_VOLTAGE + i, dv)
        for p in (M3, M4):
            if motors & p:
                self._rated[p] = dv / 10

    def set_ramp(self, ms):
        # time from stop to full speed for M1, M2, E1, E2 (0 = no ramp)
        self._write_16(MDV2_REG_RAMP_MS, int(max(0, min(65535, ms))))

    def set_stall_time(self, ms, cooldown_ms=None, min_power=None):
        # E1 / E2 (ports with encoder): power on but the encoder does not move for ms -> the
        # motor is switched off for cooldown_ms (doubled after each new stall). 0 = off.
        self._write_16(MDV2_REG_STALL_MS, int(max(0, min(65535, ms))))
        if cooldown_ms is not None:
            self._write_16(MDV2_REG_STALL_COOL_MS, int(max(100, min(65535, cooldown_ms))))
        if min_power is not None:
            # % of full power from which a standstill counts as a stall (default 30)
            self._write_16(MDV2_REG_STALL_POWER, int(max(1, min(100, min_power)) * 10))

    def set_command_timeout(self, ms):
        # stop M1, M2, E1, E2 when the board hears nothing for ms (program stopped or crashed); 0 = off
        self._write_16(MDV2_REG_CMD_TIMEOUT_MS, int(max(0, min(65535, ms))))

    def stalled(self, motors=ALL):
        # True if one of these motors is switched off by the stall protection now
        try:
            return bool(self._read_8(MDV2_REG_FAULT) & motors)
        except OSError:
            return False

    def stalled_before(self, motors=ALL):
        # True if one of these motors was switched off since the last clear_stall()
        try:
            return bool(self._read_8(MDV2_REG_FAULT_LATCHED) & motors)
        except OSError:
            return False

    def clear_stall(self, motors=ALL):
        self._write_8(MDV2_REG_FAULT_CLEAR, motors & ALL)

    def timed_out(self):
        # True if the command timeout stopped the motors (cleared by clear_stall())
        return bool(self._read_8(MDV2_REG_STATUS) & 1)

    def set_servo_range(self, index, min_us, max_us):
        # pulse range of a servo port: keeps it off its mechanical end stops
        self._write_16(MDV2_REG_SERVO_MIN_US + 2 * index, int(min_us))
        self._write_16(MDV2_REG_SERVO_MAX_US + 2 * index, int(max_us))

    def set_servo_speed(self, index, deg_per_s):
        # top speed of a servo port in degrees per second (0 = no limit)
        self._write_16(MDV2_REG_SERVO_SPEED + 2 * index, int(max(0, min(65535, deg_per_s))))

    def release_servo(self, index):
        # stop the pulses: the servo goes limp and stops pushing
        self._write_8(MDV2_REG_SERVO_RELEASE, 1 << index)

    def get_encoder(self, motors=ALL):
        self._read_32_array(MDV2_REG_ENCODER1, self._encoders)
        
        if (motors == ALL):
            return list(self._encoders)
        elif motors & E1:
            return self._encoders[0]
        elif motors & E2:
            return self._encoders[1]
        else:
            return 0
        
    def reset_encoder(self, motors=ALL):
        self._write_8(MDV2_REG_RESET_ENC, motors)
    
    def reverse_encoder(self, motors):
        self._write_8(MDV2_REG_REVERSE, motors)

    def get_speed(self, motor=ALL):
        self._read_16_array(MDV2_REG_SPEED_E1, self._speeds)

        if motor == ALL:
            return list(self._speeds)
        elif motor & E1:
            return self._speeds[0]
        elif motor & E2:
            return self._speeds[1]
        else:
            return 0

    def stepper_speed(self, stepper, steps_per_rev, speed):
        if stepper not in (MDV2_STEPPER1, MDV2_STEPPER2):
            raise RuntimeError('Invalid stepper motor port')
        # To be implemented
    

    def stepper_step(self, stepper, steps):
        if stepper not in (MDV2_STEPPER1, MDV2_STEPPER2):
            raise RuntimeError('Invalid stepper motor port')
        # To be implemented

    #################### I2C COMMANDS ####################

    def _write_8(self, register, data):
        # Write 1 byte of data to the specified  register address.
        self._i2c.writeto_mem(self._addr, register, bytes([data]))

    def _write_8_array(self, register, data):
        # Write multiple bytes of data to the specified  register address.
        self._i2c.writeto_mem(self._addr, register, data)

    def _write_16(self, register, data):
        # Write a 16-bit little endian value to the specified register
        # address.
        self._i2c.writeto_mem(self._addr, register, bytes(
            [data & 0xFF, (data >> 8) & 0xFF]))

    def _write_16_array(self, register, data):
        # write an array of litte endian 16-bit values  to specified register address
        l = len(data)
        buffer = bytearray(2*l)
        for i in range(l):
            buffer[2*i] = data[i] & 0xFF
            buffer[2*i+1] = (data[i] >> 8) & 0xFF
        self._i2c.writeto_mem(self._addr, register, buffer)

    def _write_32(self, register, data):
        # Write a 32-bit little endian value to the specified register
        # address.
        self._i2c.writeto_mem(self._addr, register, bytes(
            [data & 0xFF, (data >> 8) & 0xFF, (data >> 16) & 0xFF, (data >> 24) & 0xFF]))

    def _read_8(self, register):
        # Read and return a byte from  the specified register address.
        self._i2c.writeto(self._addr, bytes([register]))
        result = self._i2c.readfrom(self._addr, 1)
        return result[0]

    def _read_8_array(self, register, result_array):
        # Read and  saves into result_arrray a sequence of bytes
        # starting from the specified  register address.
        l = len(result_array)
        self._i2c.writeto(self._addr, bytes([register]))
        in_buffer = self._i2c.readfrom(self._addr, l)
        for i in range(l):
            result_array[i] = in_buffer[i]

    def _read_16(self, register):
        # Read and return a 16-bit signed little  endian value  from the
        # specified  register address.
        self._i2c.writeto(self._addr, bytes([register]))
        in_buffer = self._i2c.readfrom(self._addr, 2)
        raw = (in_buffer[1] << 8) | in_buffer[0]
        if (raw & (1 << 15)):  # sign bit is set
            return (raw - (1 << 16))
        else:
            return raw

    def _read_16_array(self, register, result_array):
        # Read and  saves into result_arrray a sequence of 16-bit little  endian
        # values  starting from the specified  register address.
        l = len(result_array)
        self._i2c.writeto(self._addr, bytes([register]))
        in_buffer = self._i2c.readfrom(self._addr, 2*l)
        for i in range(l):
            raw = (in_buffer[2*i+1] << 8) | in_buffer[2*i]
            if (raw & (1 << 15)):  # sign bit is set
                result_array[i] = (raw - (1 << 16))
            else:
                result_array[i] = raw

    def _read_32(self, register):
        # Read and return a 32-bit signed little  endian value  from the
        # specified  register address.

        self._i2c.writeto(self._addr, bytes([register]))
        in_buffer = self._i2c.readfrom(self._addr, 4)
        raw = (in_buffer[3] << 24) | (in_buffer[2] << 16) | (
            in_buffer[1] << 8) | in_buffer[0]
        if (raw & (1 << 31)):  # sign bit is set
            return (raw - (1 << 32))
        else:
            return raw

    def _read_32_array(self, register, result_array):
        # Read and  saves into result_arrray a sequence of 32-bit little  endian
        # values  starting from the specified  register address.
        l = len(result_array)
        self._i2c.writeto(self._addr, bytes([register]))
        in_buffer = self._i2c.readfrom(self._addr, 4*l)

        for i in range(l):
            raw = (in_buffer[4*i+3] << 24) | (in_buffer[4*i+2]
                                              << 16) | (in_buffer[4*i+1] << 8) | in_buffer[4*i]
            if (raw & (1 << 31)):  # sign bit is set
                result_array[i] = (raw - (1 << 32))
            else:
                result_array[i] = raw




