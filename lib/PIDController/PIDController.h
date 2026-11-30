#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
private:
    float kp, ki, kd;
    float previousError;
    float integral;
    float integralLimit; 

public:
    PIDController(float p, float i, float d, float iLimit = 100.0f);

    float compute(float setpoint, float measured, float dt);
    void setTunings(float p, float i, float d);
    void reset();
};

#endif
