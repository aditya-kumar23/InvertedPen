#ifndef _MOTOR_DRIVER_
#define _MOTOR_DRIVER_

#include "AccelStepper.h"

class motor_driver{
private:
    int maxSpeed; 
    int curSpeed;
public:
    AccelStepper stepper;
    motor_driver(int stepPin, int dirPin);
    void setup();
    void setMaxSpeed(int newMaxspeed);
    void move(int newSpeed);
    int getSpeed();
    int getMaxSpeed();
};

#endif
