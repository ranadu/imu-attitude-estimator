/*
 * mpu6050.h — MPU-6050 IMU driver over I2C
 * Reads accelerometer and gyroscope via Wire library (Arduino / STM32 HAL wrapper)
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

/* I2C address (AD0 pin low = 0x68, high = 0x69) */
#define MPU6050_ADDR        0x68

/* Register map */
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_GYRO_CONFIG  0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_GYRO_XOUT_H  0x43
#define MPU6050_REG_WHO_AM_I     0x75

/* Full-scale range selectors */
#define GYRO_FS_250   0x00   /* ±250 °/s  — LSB: 131.0 LSB/°/s */
#define GYRO_FS_500   0x08   /* ±500 °/s  — LSB:  65.5 LSB/°/s */
#define ACCEL_FS_2G   0x00   /* ±2 g      — LSB: 16384 LSB/g    */
#define ACCEL_FS_4G   0x08   /* ±4 g      — LSB:  8192 LSB/g    */

#define GYRO_SENS     131.0f   /* LSB / (°/s) for ±250 °/s range */
#define ACCEL_SENS  16384.0f   /* LSB / g    for ±2 g range       */

typedef struct {
    float ax, ay, az;   /* acceleration [g] */
    float gx, gy, gz;   /* angular rate [°/s] */
} MPU6050_Data;

/* Initialise the sensor — returns 0 on success, -1 on WHO_AM_I mismatch */
int  mpu6050_init(void);

/* Read accelerometer + gyroscope into dst — returns 0 on success */
int  mpu6050_read(MPU6050_Data *dst);

/* Compute roll and pitch from accelerometer [degrees] */
void mpu6050_accel_angles(const MPU6050_Data *d, float *roll, float *pitch);

#endif /* MPU6050_H */
