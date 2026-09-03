import time
from smbus2 import SMBus


class PCA9685:
    MODE1 = 0x00
    PRESCALE = 0xFE

    def __init__(self, bus_num=7, address=0x40, freq=50):
        self.bus_num = bus_num
        self.address = address
        self.bus = SMBus(self.bus_num)

        self._set_pwm_freq(freq)

    def _set_pwm_freq(self, freq):
        self.bus.write_byte_data(self.address, self.MODE1, 0x00)
        time.sleep(0.005)  # Allow oscillator to stabilize
        prescale_val = int(25000000.0 / (4096 * freq) - 1)

        old_mode = self.bus.read_byte_data(self.address, self.MODE1)
        new_mode = (old_mode & 0x7F) | 0x10  # sleep

        self.bus.write_byte_data(self.address, self.MODE1, new_mode)
        self.bus.write_byte_data(self.address, self.PRESCALE, prescale_val)
        self.bus.write_byte_data(self.address, self.MODE1, old_mode)

        time.sleep(0.005)

        self.bus.write_byte_data(self.address, self.MODE1, old_mode | 0x80)

    def angle_to_pwm(self, angle, min_us=500, max_us=2400):
        angle = max(0, min(180, angle))
        pulse_us = min_us + (angle / 180.0) * (max_us - min_us)
        pwm_value = int((pulse_us / 20000.0) * 4096)
        return pwm_value

    def set_pwm(self,channel, duty):
        BASE = 0x06 + (channel * 4)

        if duty <= 0:
            self.bus.write_byte_data(self.address, BASE, 0)
            self.bus.write_byte_data(self.address, BASE + 1, 0)
            self.bus.write_byte_data(self.address, BASE + 2, 0)
            self.bus.write_byte_data(self.address, BASE + 3, 0x10)
        elif duty >= 4095:
            self.bus.write_byte_data(self.address, BASE, 0)
            self.bus.write_byte_data(self.address, BASE + 1, 0x10)
            self.bus.write_byte_data(self.address, BASE + 2, 0)
            self.bus.write_byte_data(self.address, BASE + 3, 0)
        else:
            self.bus.write_byte_data(self.address, BASE, 0)
            self.bus.write_byte_data(self.address, BASE + 1, 0)
            self.bus.write_byte_data(self.address, BASE + 2, duty & 0xFF)
            self.bus.write_byte_data(self.address, BASE + 3, duty >> 8)


    def set_angle(self, channel, angle):
        duty = self.angle_to_pwm(angle)
        self.set_pwm(channel, duty)
        

    def brake(self, channel):
        self.set_pwm(channel, 0)
        time.sleep(0.2)
        self.set_pwm(channel, self.angle_to_pwm(0))
        time.sleep(0.1)

    def close(self):
        self.bus.close()

