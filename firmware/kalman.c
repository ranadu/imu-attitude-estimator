/*
 * kalman.c — 2-state Kalman filter implementation
 *
 * Predict step:
 *   x_k|k-1 = F * x_k-1  (F = [[1, -dt], [0, 1]])
 *   P_k|k-1 = F * P_k-1 * F^T + Q
 *
 * Update step:
 *   y   = z - H * x_k|k-1        (innovation)
 *   S   = H * P_k|k-1 * H^T + R  (innovation covariance)
 *   K   = P_k|k-1 * H^T * S^-1   (Kalman gain)
 *   x_k = x_k|k-1 + K * y
 *   P_k = (I - K * H) * P_k|k-1
 *
 * H = [1, 0] — we directly observe the angle from the accelerometer.
 */
#include "kalman.h"

void kalman_init(KalmanFilter *kf, float initial_angle) {
    kf->angle   = initial_angle;
    kf->bias    = 0.0f;
    kf->rate    = 0.0f;

    kf->P[0][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.0f;

    /* Defaults tuned for MPU-6050 at 100 Hz */
    kf->Q_angle   = 0.001f;
    kf->Q_bias    = 0.003f;
    kf->R_measure = 0.03f;
}

float kalman_update(KalmanFilter *kf, float newAngle, float newRate, float dt) {
    /* ── Predict ─────────────────────────────────────────────────────── */
    kf->rate  = newRate - kf->bias;
    kf->angle += dt * kf->rate;

    kf->P[0][0] += dt * (dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias * dt;

    /* ── Update ──────────────────────────────────────────────────────── */
    float S = kf->P[0][0] + kf->R_measure;   /* innovation covariance */

    float K0 = kf->P[0][0] / S;              /* Kalman gain, row 0 */
    float K1 = kf->P[1][0] / S;              /* Kalman gain, row 1 */

    float y = newAngle - kf->angle;           /* innovation */

    kf->angle += K0 * y;
    kf->bias  += K1 * y;

    float P00_tmp = kf->P[0][0];
    float P01_tmp = kf->P[0][1];

    kf->P[0][0] -= K0 * P00_tmp;
    kf->P[0][1] -= K0 * P01_tmp;
    kf->P[1][0] -= K1 * P00_tmp;
    kf->P[1][1] -= K1 * P01_tmp;

    return kf->angle;
}
