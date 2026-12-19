#pragma once

// DATA BOX #2: Returned by ekf.cpp -> received by app.cpp for UART/CAN printing
struct EulerAngles {
    float roll_deg;
    float pitch_deg;
};

class AttitudeEKF {
public:
    // Called ONCE in app.cpp when creating the ekf object
    AttitudeEKF();

    // Step 1 (Called EVERY loop in app.cpp): Uses gyro to predict new angle & uncertainty
    void predict(const float gyro[3], float dt);

    // Step 2 (Called EVERY loop in app.cpp): Uses gravity (accel) to correct gyro drift
    void update(const float accel[3]);

    // Step 3 (Called EVERY loop in app.cpp): Hands finished Roll/Pitch (in degrees) back to app.cpp
    EulerAngles getAngles() const;

private:
    float roll_;       // Internal EKF state x[0] (radians)
    float pitch_;      // Internal EKF state x[1] (radians)
    float P_[2][2];    // Error Covariance matrix (how uncertain the filter currently is)
    float Q_[2][2];    // Process Noise (how much we distrust the gyro)
    float R_[2][2];    // Measurement Noise (how much we distrust the accelerometer)
};