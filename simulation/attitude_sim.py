"""
attitude_sim.py — IMU Attitude Estimator: Validation Simulation

Simulates a rotating body with realistic MPU-6050 noise characteristics and
compares four estimation strategies:
  1. Accelerometer only        — low latency but very noisy
  2. Gyroscope integration     — smooth but accumulates drift
  3. Complementary filter      — simple fusion, good baseline
  4. Kalman filter (2-state)   — optimal fusion + online bias estimation

Run:  python attitude_sim.py
Output: attitude_estimation_results.png  (saved in current directory)
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

# ── Reproducible results ──────────────────────────────────────────────────
rng = np.random.default_rng(42)

# ── Simulation parameters ─────────────────────────────────────────────────
DT   = 0.01          # sample period [s] — 100 Hz matches firmware
T    = 40.0          # total duration [s]
t    = np.arange(0.0, T, DT)
N    = len(t)

# ── Ground truth: realistic manoeuvre profile [degrees] ───────────────────
roll_true = (
    25 * np.sin(2 * np.pi * 0.08 * t)
  + 12 * np.sin(2 * np.pi * 0.17 * t + 0.8)
  +  5 * np.sin(2 * np.pi * 0.40 * t + 1.4)
)

# ── MPU-6050 noise model ──────────────────────────────────────────────────
ACCEL_NOISE_STD = 2.0    # deg   — vibration + quantisation
GYRO_NOISE_STD  = 0.25   # deg/s — white noise floor
GYRO_BIAS       = 0.6    # deg/s — constant offset (the key challenge)

gyro_rate_true = np.gradient(roll_true, DT)
gyro_meas  = gyro_rate_true + GYRO_NOISE_STD * rng.standard_normal(N) + GYRO_BIAS
accel_meas = roll_true       + ACCEL_NOISE_STD * rng.standard_normal(N)

# ── Method 1: Accelerometer only ─────────────────────────────────────────
roll_accel = accel_meas.copy()

# ── Method 2: Gyroscope integration ──────────────────────────────────────
roll_gyro = np.zeros(N)
roll_gyro[0] = roll_true[0]
for i in range(1, N):
    roll_gyro[i] = roll_gyro[i-1] + gyro_meas[i] * DT

# ── Method 3: Complementary filter ───────────────────────────────────────
ALPHA = 0.98   # trust gyro 98 %, accel 2 % — standard tuning
roll_comp = np.zeros(N)
roll_comp[0] = roll_true[0]
for i in range(1, N):
    roll_comp[i] = ALPHA * (roll_comp[i-1] + gyro_meas[i] * DT) + (1 - ALPHA) * accel_meas[i]

# ── Method 4: 2-state Kalman filter ──────────────────────────────────────
# State: x = [roll_angle, gyro_bias]
Q = np.diag([0.001, 0.003])     # process noise (angle, bias)
R = np.array([[ACCEL_NOISE_STD ** 2]])  # measurement noise
H = np.array([[1.0, 0.0]])      # observe angle only

x = np.array([roll_true[0], 0.0])
P = np.eye(2) * 1.0

roll_kalman = np.zeros(N)
bias_est    = np.zeros(N)

for i in range(N):
    # Predict
    rate    = gyro_meas[i] - x[1]
    F       = np.array([[1.0, -DT], [0.0, 1.0]])
    x_pred  = np.array([x[0] + rate * DT, x[1]])
    P_pred  = F @ P @ F.T + Q

    # Update
    y   = accel_meas[i] - H @ x_pred
    S   = H @ P_pred @ H.T + R
    K   = P_pred @ H.T @ np.linalg.inv(S)
    x   = x_pred + K.flatten() * y.item()
    P   = (np.eye(2) - np.outer(K.flatten(), H)) @ P_pred

    roll_kalman[i] = x[0]
    bias_est[i]    = x[1]

# ── Performance metrics ───────────────────────────────────────────────────
def rms(est, truth):
    return float(np.sqrt(np.mean((est - truth) ** 2)))

rms_accel  = rms(roll_accel,  roll_true)
rms_gyro   = rms(roll_gyro,   roll_true)
rms_comp   = rms(roll_comp,   roll_true)
rms_kalman = rms(roll_kalman, roll_true)

print("── RMS Estimation Error ──────────────────────────────")
print(f"  Accelerometer only:    {rms_accel:6.3f} °")
print(f"  Gyroscope integration: {rms_gyro:6.3f} °")
print(f"  Complementary filter:  {rms_comp:6.3f} °")
print(f"  Kalman filter:         {rms_kalman:6.3f} °")
print(f"  Kalman improvement vs complementary: "
      f"{(rms_comp - rms_kalman) / rms_comp * 100:.1f} %")
print(f"  Final bias estimate: {bias_est[-1]:.4f} °/s  (true: {GYRO_BIAS} °/s)")

# ── Plot ──────────────────────────────────────────────────────────────────
COLORS = {
    "truth":  "#111111",
    "accel":  "#E74C3C",
    "gyro":   "#3498DB",
    "comp":   "#F39C12",
    "kalman": "#27AE60",
    "bias":   "#8E44AD",
}

fig = plt.figure(figsize=(14, 9), facecolor="white")
gs  = gridspec.GridSpec(2, 2, figure=fig, hspace=0.40, wspace=0.32)

# ── Panel 1: All methods vs ground truth ──────────────────────────────────
ax1 = fig.add_subplot(gs[0, :])
ax1.plot(t, roll_true,   color=COLORS["truth"],  lw=2.0,  label="Ground Truth",                       zorder=6)
ax1.plot(t, roll_accel,  color=COLORS["accel"],  lw=0.7,  alpha=0.65, label=f"Accel Only   (RMS {rms_accel:.2f}°)")
ax1.plot(t, roll_gyro,   color=COLORS["gyro"],   lw=1.0,  alpha=0.80, label=f"Gyro Integr. (RMS {rms_gyro:.2f}°)")
ax1.plot(t, roll_comp,   color=COLORS["comp"],   lw=1.5,              label=f"Comp. Filter (RMS {rms_comp:.2f}°)")
ax1.plot(t, roll_kalman, color=COLORS["kalman"], lw=2.0,              label=f"Kalman Filter (RMS {rms_kalman:.2f}°)")
ax1.set_xlabel("Time (s)")
ax1.set_ylabel("Roll Angle (°)")
ax1.set_title("Attitude Estimation — All Methods vs Ground Truth", fontweight="bold")
ax1.legend(loc="upper right", fontsize=9)
ax1.grid(True, alpha=0.25)

# ── Panel 2: Estimation error ─────────────────────────────────────────────
ax2 = fig.add_subplot(gs[1, 0])
ax2.plot(t, roll_accel  - roll_true, color=COLORS["accel"],  lw=0.6, alpha=0.6, label=f"Accel  ({rms_accel:.2f}°)")
ax2.plot(t, roll_comp   - roll_true, color=COLORS["comp"],   lw=1.2,            label=f"Comp.  ({rms_comp:.2f}°)")
ax2.plot(t, roll_kalman - roll_true, color=COLORS["kalman"], lw=1.8,            label=f"Kalman ({rms_kalman:.2f}°)")
ax2.axhline(0, color="black", lw=0.8, ls="--")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Error (°)")
ax2.set_title("Estimation Error", fontweight="bold")
ax2.legend(fontsize=9)
ax2.grid(True, alpha=0.25)

# ── Panel 3: Kalman online bias estimation ────────────────────────────────
ax3 = fig.add_subplot(gs[1, 1])
ax3.plot(t, bias_est,
         color=COLORS["bias"], lw=1.8, label="Estimated bias")
ax3.axhline(GYRO_BIAS, color="black", lw=1.5, ls="--",
            label=f"True bias ({GYRO_BIAS} °/s)")
ax3.fill_between(t, bias_est, GYRO_BIAS, alpha=0.12, color=COLORS["bias"])
ax3.set_xlabel("Time (s)")
ax3.set_ylabel("Gyro Bias (°/s)")
ax3.set_title("Kalman Filter — Online Gyro Bias Estimation", fontweight="bold")
ax3.legend(fontsize=9)
ax3.grid(True, alpha=0.25)

out = "attitude_estimation_results.png"
plt.savefig(out, dpi=150, bbox_inches="tight")
plt.close()
print(f"\nSaved → {out}")
