#include "PIDController.h"
#include <Arduino.h> // dùng cho constrain()

PIDController::PIDController(float p, float i, float d, float iLimit) {
    kp = p;
    ki = i;
    kd = d;
    previousError = 0.0;
    integral = 0.0;
    integralLimit = iLimit;
}

float PIDController::compute(float setpoint, float measured, float dt) {
    if (dt <= 0) return 0.0f; // tránh chia cho 0 ở phần derivative

    float error = setpoint - measured;

    integral += error * dt;
    // CHỐNG WINDUP: giới hạn integral trong khoảng [-integralLimit, +integralLimit].
    // Không có giới hạn này, integral có thể tích lũy rất lớn khi sai số tồn tại
    // lâu (VD lúc disarm, hoặc setpoint đổi đột ngột), gây phản ứng giật khi
    // sai số đổi dấu trở lại.
    integral = constrain(integral, -integralLimit, integralLimit);

    float derivative = (error - previousError) / dt;
    float output = (kp * error) + (ki * integral) + (kd * derivative);
    previousError = error;
    return output;
}

void PIDController::setTunings(float p, float i, float d) {
    kp = p;
    ki = i;
    kd = d;
}

void PIDController::reset() {
    integral = 0.0f;
    previousError = 0.0f;
}
