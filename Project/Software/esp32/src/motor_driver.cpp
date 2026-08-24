#include "motor_driver.h"

motor_driver::motor_driver(int stepPin, int dirPin){
    stepper = AccelStepper(1, stepPin, dirPin);
    maxSpeed = 1000;
    stepper.setMaxSpeed(maxSpeed);
    stepper.setSpeed(0);
    curSpeed = 0;
}
void motor_driver::setMaxSpeed(int newMaxSpeed){
    maxSpeed = newMaxSpeed;
    stepper.setMaxSpeed(maxSpeed);
}
void motor_driver::move(int value){

  if (stepper.distanceToGo() == 0)
    {
        stepper.move(value % 200);
        curSpeed = value % 200;
    }
    stepper.run();
    
}
int motor_driver::getSpeed(){
    return curSpeed;
}
int motor_driver::getMaxSpeed(){
    return maxSpeed;
}