#ifndef PIDCONTROLLER_H
#define PIDCONTROLLER_H

class PIDController {
public:
    PIDController(float kp, float kd, float ki, float dt);

    float compute(float setpoint, float measured_value);

    void setTunings(float kp, float kd, float ki);

private:
    float Kp, Kd, Ki, dt;
    float prev_error;
    float integral_error;
};

#endif // PIDCONTROLLER_H
