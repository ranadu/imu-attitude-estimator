/*
 * attitude_estimator.ino — Real-time roll/pitch estimator
 * Hardware: Arduino Uno / Nano / STM32 (via STM32duino) + MPU-6050 IMU
 *
 * Wiring:
 *   MPU-6050 VCC → 3.3 V (or 5 V with on-board regulator)
 *   MPU-6050 GND → GND
 *   MPU-6050 SDA → A4  (Uno/Nano) or PB7 (STM32F103)
 *   MPU-6050 SCL → A5  (Uno/Nano) or PB6 (STM32F103)
 *   MPU-6050 AD0 → GND (I2C address 0x68)
 *
 * Serial output @ 115200 baud (CSV):
 *   time_ms, roll_accel, roll_kalman, pitch_accel, pitch_kalman
 *
 * Use the Arduino Serial Plotter or a Python logger to visualise in real time.
 */

#include "mpu6050.h"
#include "kalman.h"

/* ── Configuration ─────────────────────────────────────────────────────── */
#define SAMPLE_RATE_HZ  100          /* Target loop rate */
#define DT_MS           (1000 / SAMPLE_RATE_HZ)
#define DT_S            (1.0f / SAMPLE_RATE_HZ)

/* ── Globals ────────────────────────────────────────────────────────────── */
static KalmanFilter kf_roll;
static KalmanFilter kf_pitch;
static MPU6050_Data imu;

static unsigned long last_time = 0;

/* ── Setup ──────────────────────────────────────────────────────────────── */
void setup(void) {
    Serial.begin(115200);
    while (!Serial);  /* Wait for USB CDC on Leonardo/STM32 */

    if (mpu6050_init() != 0) {
        Serial.println("ERROR: MPU-6050 not found. Check wiring and I2C address.");
        while (1);
    }

    /* Cold-start: use first accelerometer reading as initial angle */
    mpu6050_read(&imu);
    float roll0, pitch0;
    mpu6050_accel_angles(&imu, &roll0, &pitch0);

    kalman_init(&kf_roll,  roll0);
    kalman_init(&kf_pitch, pitch0);

    /* Tighten measurement noise slightly for pitch (less gravity projection error) */
    kf_pitch.R_measure = 0.05f;

    Serial.println("time_ms,roll_accel_deg,roll_kalman_deg,pitch_accel_deg,pitch_kalman_deg");
    last_time = millis();
}

/* ── Main loop ──────────────────────────────────────────────────────────── */
void loop(void) {
    unsigned long now = millis();
    float dt = (float)(now - last_time) / 1000.0f;
    last_time = now;

    if (mpu6050_read(&imu) != 0) return;  /* Skip on I2C error */

    float roll_accel, pitch_accel;
    mpu6050_accel_angles(&imu, &roll_accel, &pitch_accel);

    float roll_k  = kalman_update(&kf_roll,  roll_accel,  imu.gx, dt);
    float pitch_k = kalman_update(&kf_pitch, pitch_accel, imu.gy, dt);

    /* CSV output for Serial Plotter / Python logger */
    Serial.print(now);       Serial.print(',');
    Serial.print(roll_accel, 3);  Serial.print(',');
    Serial.print(roll_k,     3);  Serial.print(',');
    Serial.print(pitch_accel,3);  Serial.print(',');
    Serial.println(pitch_k,  3);

    /* Pace the loop to SAMPLE_RATE_HZ */
    long elapsed = (long)(millis() - now);
    if (elapsed < DT_MS) delay(DT_MS - elapsed);
}
