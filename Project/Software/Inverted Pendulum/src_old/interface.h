#ifndef __INTERFACE__
#define __INTERFACE__

#include <Arduino.h>
#include "AccelStepper.h"
#include <PID_v1.h>
//#include <Wire.h>
#include "MPU6050_6Axis_MotionApps20.h"
#include <pins_arduino.h>
#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif
#define MPU_INTERRUPT_PIN 2 
#define OUTPUT_READABLE_YAWPITCHROLL


//# Sensor
// - Gyro Sensor
class gyroSensor {
private:
    int interrupt_pin;
public:
    MPU6050 mpu;
    bool dmpReady = false;  // set true if DMP init was successful
    uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
    uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
    uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
    uint16_t fifoCount;     // count of all bytes currently in FIFO
    uint8_t fifoBuffer[64]; // FIFO storage buffer

    Quaternion q;           // [w, x, y, z]         quaternion container
    VectorInt16 aa;         // [x, y, z]            accel sensor measurements
    VectorInt16 aaReal;     // [x, y, z]            gravity-free accel sensor measurements
    VectorInt16 aaWorld;    // [x, y, z]            world-frame accel sensor measurements
    VectorFloat gravity;    // [x, y, z]            gravity vector
    float euler[3];         // [psi, theta, phi]    Euler angle container
    float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

    static volatile bool mpuInterrupt;     // indicates whether MPU interrupt pin has gone high
    static gyroSensor* instance;           // static pointer to hold the instance for the ISR

    int proportionality_constant;
    int set_point;

    gyroSensor(int new_interrupt_pin);
    void setup();
    static void dmpDataReady();
    void handleInterrupt(); // actual interrupt handler for instance
    void run();

    int output;
};


// - Distance Sensor
class distanceSensor{
private:
int dustance;
int trigPin, echoPin;
float duration, distance; 
public:
distanceSensor(int newTrigPin,  int newEchoPin);
void read();
float getDistance();
};


//# Actuator
// - Motor
class motor{
private:
    AccelStepper stepper;
    // Set the maximum speed in steps per second:
    int maxSpeed; 
    int curSpeed;

public:
    motor(int stepPin, int dirPin);
    void setMaxSpeed(int newMaxspeed);
    void setSpeed(int newSpeed);
    int getSpeed();
    int getMaxSpeed();
    void run();
};

class controller{
private:
public:
    PID pid;
    controller(double*,double*,double*,int,int,int,int ControllerDirection = DIRECT);

};
#endif