#include "ekf.hpp"
#include <cmath>     // Standard math: sinf, cosf, tanf, atan2f, sqrtf

static constexpr float RAD_TO_DEG = 57.2957795f;

// -------------------------------------------------------------------------
// CONSTRUCTOR
// CALLED BY:  app.cpp -> AttitudeEKF ekf;
// DATA IN:    None
// DATA OUT:   Initializes starting angle (0,0) and starting P, Q, R matrices in RAM
// -------------------------------------------------------------------------
AttitudeEKF::AttitudeEKF() : roll_(0.0f), pitch_(0.0f) {
    // Initial uncertainty P (start fairly uncertain = 0.1 rad²)
    P_[0][0] = 0.1f;   P_[0][1] = 0.0f;
    P_[1][0] = 0.0f;   P_[1][1] = 0.1f;

    // Process noise Q (small = trust gyro over short 10 ms steps)
    Q_[0][0] = 0.001f; Q_[0][1] = 0.0f;
    Q_[1][0] = 0.0f;   Q_[1][1] = 0.001f;

    // Measurement noise R (larger = ignore quick vibration spikes in accelerometer)
    // In Gate 4, you will replace these numbers with real measured IMU variances!
    R_[0][0] = 0.05f;  R_[0][1] = 0.0f;
    R_[1][0] = 0.0f;   R_[1][1] = 0.05f;
}

// -------------------------------------------------------------------------
// PREDICT STEP
// CALLED BY:  app.cpp -> ekf.predict(raw_data.gyro, dt);
// DATA IN:    'gyro[3]' = READ-ONLY (const) pointer to raw_data.gyro filled by imu.cpp
//             'dt'      = time step in seconds (e.g., 0.01f for 100 Hz) from app.cpp
// DATA OUT:   Updates private state (roll_, pitch_) and uncertainty matrix (P_) in RAM
// -------------------------------------------------------------------------
void AttitudeEKF::predict(const float gyro[3], float dt) {
    float p = gyro[0]; // Roll rate  (rad/s)
    float q = gyro[1]; // Pitch rate (rad/s)
    float r = gyro[2]; // Yaw rate   (rad/s)

    float sin_r = sinf(roll_);
    float cos_r = cosf(roll_);
    float cos_p = cosf(pitch_);
    // Guard against division by zero if board is pitched straight vertical (±90°)
    if (fabsf(cos_p) < 0.05f) cos_p = (cos_p >= 0.0f) ? 0.05f : -0.05f;
    float tan_p = sinf(pitch_) / cos_p;

    // 1. Nonlinear State Prediction: x_new = x + f(x, u) * dt
    float roll_dot  = p + (q * sin_r + r * cos_r) * tan_p;
    float pitch_dot = q * cos_r - r * sin_r;

    roll_  += roll_dot  * dt;
    pitch_ += pitch_dot * dt;

    // 2. Compute 2x2 Jacobian F = I + (df/dx) * dt
    float F00 = 1.0f + dt * (q * cos_r - r * sin_r) * tan_p;
    float F01 = dt * (q * sin_r + r * cos_r) / (cos_p * cos_p);
    float F10 = dt * (-q * sin_r - r * cos_r);
    float F11 = 1.0f;

    // 3. Covariance Prediction: P_new = F * P * F^T + Q
    float FP00 = F00 * P_[0][0] + F01 * P_[1][0];
    float FP01 = F00 * P_[0][1] + F01 * P_[1][1];
    float FP10 = F10 * P_[0][0] + F11 * P_[1][0];
    float FP11 = F10 * P_[0][1] + F11 * P_[1][1];

    P_[0][0] = FP00 * F00 + FP01 * F01 + Q_[0][0];
    P_[0][1] = FP00 * F10 + FP01 * F11 + Q_[0][1];
    P_[1][0] = FP10 * F00 + FP11 * F01 + Q_[1][0];
    P_[1][1] = FP10 * F10 + FP11 * F11 + Q_[1][1];
}

// -------------------------------------------------------------------------
// UPDATE (CORRECTION) STEP
// CALLED BY:  app.cpp -> ekf.update(raw_data.accel);
// DATA IN:    'accel[3]' = READ-ONLY pointer to raw_data.accel filled by imu.cpp
// DATA OUT:   Corrects private state (roll_, pitch_) and shrinks uncertainty (P_)
// -------------------------------------------------------------------------
void AttitudeEKF::update(const float accel[3]) {
    float ax = accel[0];
    float ay = accel[1];
    float az = accel[2];

    // 1. Measured tilt angles from gravity vector (z)
    float z_roll  = atan2f(ay, az);
    float z_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    // 2. Innovation (difference between accel measurement and gyro prediction): y = z - x
    float y0 = z_roll  - roll_;
    float y1 = z_pitch - pitch_;

    // 3. Innovation Covariance: S = P + R (since H = Identity)
    float S00 = P_[0][0] + R_[0][0];
    float S01 = P_[0][1] + R_[0][1];
    float S10 = P_[1][0] + R_[1][0];
    float S11 = P_[1][1] + R_[1][1];

    // Exact 2x2 inverse of S
    float det = S00 * S11 - S01 * S10;
    if (fabsf(det) < 1e-9f) return; // Safety guard
    float inv_det = 1.0f / det;

    float Sinv00 =  S11 * inv_det;
    float Sinv01 = -S01 * inv_det;
    float Sinv10 = -S10 * inv_det;
    float Sinv11 =  S00 * inv_det;

    // 4. Kalman Gain: K = P * S^(-1)
    float K00 = P_[0][0] * Sinv00 + P_[0][1] * Sinv10;
    float K01 = P_[0][0] * Sinv01 + P_[0][1] * Sinv11;
    float K10 = P_[1][0] * Sinv00 + P_[1][1] * Sinv10;
    float K11 = P_[1][0] * Sinv01 + P_[1][1] * Sinv11;

    // 5. State Update: x = x + K * y
    roll_  += K00 * y0 + K01 * y1;
    pitch_ += K10 * y0 + K11 * y1;

    // 6. Covariance Update: P_new = (I - K) * P
    float P00 = (1.0f - K00) * P_[0][0] - K01 * P_[1][0];
    float P01 = (1.0f - K00) * P_[0][1] - K01 * P_[1][1];
    float P10 = -K10 * P_[0][0] + (1.0f - K11) * P_[1][0];
    float P11 = -K10 * P_[0][1] + (1.0f - K11) * P_[1][1];

    P_[0][0] = P00; P_[0][1] = P01;
    P_[1][0] = P10; P_[1][1] = P11;
}

// -------------------------------------------------------------------------
// GETTER
// CALLED BY:  app.cpp -> EulerAngles angles = ekf.getAngles();
// DATA IN:    None ('const' promises this function will NOT modify roll_ or pitch_)
// DATA OUT:   Packages private roll_/pitch_ into degrees and hands a fresh copy to app.cpp
// -------------------------------------------------------------------------
EulerAngles AttitudeEKF::getAngles() const {
    EulerAngles out;
    out.roll_deg  = roll_  * RAD_TO_DEG;
    out.pitch_deg = pitch_ * RAD_TO_DEG;
    return out;
}