#pragma once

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
    float roll_;       
    float pitch_;      
    float P_[2][2];    
    float Q_[2][2];    
    float R_[2][2];    
};
