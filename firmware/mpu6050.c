/*
 * mpu6050.c — MPU-6050 I2C driver implementation
 *
 * Uses the Arduino Wire library. For STM32 HAL, replace Wire calls with
 * HAL_I2C_Mem_Read / HAL_I2C_Mem_Write targeting the same register addresses.
 */
#include "mpu6050.h"
#include <Wire.h>
#include <math.h>

/* ── Low-level helpers ──────────────────────────────────────────────────── */

static void write_reg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static uint8_t read_reg(uint8_t reg) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}

static int16_t read_word(uint8_t reg_high) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg_high);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2);
    if (Wire.available() < 2) return 0;
    int16_t val = (Wire.read() << 8) | Wire.read();
    return val;
}

/* ── Public API ─────────────────────────────────────────────────────────── */

int mpu6050_init(void) {
    Wire.begin();

    /* Verify device identity */
    if ((read_reg(MPU6050_REG_WHO_AM_I) & 0x7E) != 0x68) return -1;

    write_reg(MPU6050_REG_PWR_MGMT_1,   0x00);  /* Wake up, use internal oscillator */
    write_reg(MPU6050_REG_SMPLRT_DIV,   0x09);  /* Sample rate = 100 Hz (1 kHz / (1+9)) */
    write_reg(MPU6050_REG_CONFIG,        0x03);  /* DLPF bandwidth ~44 Hz */
    write_reg(MPU6050_REG_GYRO_CONFIG,   GYRO_FS_250);
    write_reg(MPU6050_REG_ACCEL_CONFIG,  ACCEL_FS_2G);
    return 0;
}

int mpu6050_read(MPU6050_Data *dst) {
    /* Burst-read 14 bytes starting at ACCEL_XOUT_H */
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(MPU6050_REG_ACCEL_XOUT_H);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)14);
    if (Wire.available() < 14) return -1;

    int16_t raw[7];
    for (int i = 0; i < 7; i++) {
        raw[i] = (Wire.read() << 8) | Wire.read();
    }

    dst->ax = (float)raw[0] / ACCEL_SENS;
    dst->ay = (float)raw[1] / ACCEL_SENS;
    dst->az = (float)raw[2] / ACCEL_SENS;
    /* raw[3] = temperature — skipped */
    dst->gx = (float)raw[4] / GYRO_SENS;
    dst->gy = (float)raw[5] / GYRO_SENS;
    dst->gz = (float)raw[6] / GYRO_SENS;
    return 0;
}

void mpu6050_accel_angles(const MPU6050_Data *d, float *roll, float *pitch) {
    *roll  = atan2f(d->ay, d->az) * (180.0f / M_PI);
    *pitch = atan2f(-d->ax, sqrtf(d->ay * d->ay + d->az * d->az)) * (180.0f / M_PI);
}
