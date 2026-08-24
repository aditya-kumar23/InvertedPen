#include "PIDController.h"

PIDController::PIDController(float kp, float kd, float ki, float dt)
    : Kp(kp), Kd(kd), Ki(ki), dt(dt), prev_error(0), integral_error(0) {}

float PIDController::compute(float setpoint, float measured_value) {
    float error = setpoint - measured_value;
    integral_error += error * dt;
    float derivative_error = (error - prev_error) / dt;
    prev_error = error;
    
    float control = Kp * error + Kd * derivative_error + Ki * integral_error;
    return control;
}

void PIDController::setTunings(float kp, float kd, float ki) {
    Kp = kp;
    Kd = kd;
    Ki = ki;
}
