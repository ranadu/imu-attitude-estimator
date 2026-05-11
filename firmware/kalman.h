/*
 * kalman.h — 2-state discrete Kalman filter for IMU attitude estimation
 *
 * State vector:  x = [angle (deg), gyro_bias (deg/s)]
 * Measurement:   z = accelerometer-derived angle (noisy, but drift-free)
 * Input:         gyroscope rate (fast, but biased)
 *
 * The filter simultaneously estimates the attitude AND the gyroscope bias,
 * eliminating drift without requiring factory calibration.
 */
#ifndef KALMAN_H
#define KALMAN_H

typedef struct {
    float angle;        /* Estimated angle [degrees]     */
    float bias;         /* Estimated gyro bias [deg/s]   */
    float rate;         /* Bias-compensated rate [deg/s] */

    /* 2x2 error covariance matrix (stored flat: P[row][col]) */
    float P[2][2];

    /* Tuning — set before calling kalman_init() */
    float Q_angle;      /* Process noise — angle     (default 0.001) */
    float Q_bias;       /* Process noise — gyro bias (default 0.003) */
    float R_measure;    /* Measurement noise         (default 0.03)  */
} KalmanFilter;

/* Initialise with defaults. Call once before first kalman_update(). */
void  kalman_init(KalmanFilter *kf, float initial_angle);

/*
 * Run one predict-update cycle.
 *   newAngle — accelerometer-derived angle [degrees]
 *   newRate  — gyroscope angular rate      [degrees/s]
 *   dt       — time since last call        [seconds]
 * Returns the updated angle estimate.
 */
float kalman_update(KalmanFilter *kf, float newAngle, float newRate, float dt);

#endif /* KALMAN_H */
