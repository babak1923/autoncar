import time

from smbus2 import SMBus

# Register map (MPU6050 datasheet, register map rev 4.2)
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
TEMP_OUT_H = 0x41
GYRO_XOUT_H = 0x43
WHO_AM_I = 0x75

GRAVITY_MPS2 = 9.80665

# accel_fs_sel -> (register bits, LSB/g)
ACCEL_FS_MAP = {
    2: (0x00, 16384.0),
    4: (0x08, 8192.0),
    8: (0x10, 4096.0),
    16: (0x18, 2048.0),
}

# gyro_fs_sel -> (register bits, LSB/(deg/s))
GYRO_FS_MAP = {
    250: (0x00, 131.0),
    500: (0x08, 65.5),
    1000: (0x10, 32.8),
    2000: (0x18, 16.4),
}


class MPU6050:

    def __init__(self, bus_num=7, address=0x68, accel_fs=2, gyro_fs=250, dlpf_cfg=3):
        if accel_fs not in ACCEL_FS_MAP:
            raise ValueError(f'accel_fs must be one of {sorted(ACCEL_FS_MAP)}')
        if gyro_fs not in GYRO_FS_MAP:
            raise ValueError(f'gyro_fs must be one of {sorted(GYRO_FS_MAP)}')

        self.bus_num = bus_num
        self.address = address
        self.bus = SMBus(self.bus_num)

        accel_bits, self.accel_lsb_per_g = ACCEL_FS_MAP[accel_fs]
        gyro_bits, self.gyro_lsb_per_dps = GYRO_FS_MAP[gyro_fs]

        # Wake from sleep, use the gyro X-axis PLL as the clock reference
        # (recommended over the internal 8MHz oscillator in the datasheet).
        self.bus.write_byte_data(self.address, PWR_MGMT_1, 0x01)
        time.sleep(0.1)
        self.bus.write_byte_data(self.address, SMPLRT_DIV, 0x00)
        self.bus.write_byte_data(self.address, CONFIG, dlpf_cfg & 0x07)
        self.bus.write_byte_data(self.address, GYRO_CONFIG, gyro_bits)
        self.bus.write_byte_data(self.address, ACCEL_CONFIG, accel_bits)

    def who_am_i(self):
        return self.bus.read_byte_data(self.address, WHO_AM_I)

    def _read_word_signed(self, reg):
        high = self.bus.read_byte_data(self.address, reg)
        low = self.bus.read_byte_data(self.address, reg + 1)
        value = (high << 8) | low
        if value >= 0x8000:
            value -= 0x10000
        return value

    def read_accel_mps2(self):
        x = self._read_word_signed(ACCEL_XOUT_H) / self.accel_lsb_per_g * GRAVITY_MPS2
        y = self._read_word_signed(ACCEL_XOUT_H + 2) / self.accel_lsb_per_g * GRAVITY_MPS2
        z = self._read_word_signed(ACCEL_XOUT_H + 4) / self.accel_lsb_per_g * GRAVITY_MPS2
        return x, y, z

    def read_gyro_rps(self):
        deg_per_sec_to_rad = 3.141592653589793 / 180.0
        x = self._read_word_signed(GYRO_XOUT_H) / self.gyro_lsb_per_dps * deg_per_sec_to_rad
        y = self._read_word_signed(GYRO_XOUT_H + 2) / self.gyro_lsb_per_dps * deg_per_sec_to_rad
        z = self._read_word_signed(GYRO_XOUT_H + 4) / self.gyro_lsb_per_dps * deg_per_sec_to_rad
        return x, y, z

    def read_temp_c(self):
        raw = self._read_word_signed(TEMP_OUT_H)
        return raw / 340.0 + 36.53

    def close(self):
        self.bus.close()
