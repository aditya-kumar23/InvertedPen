#include "interface.h"

int index_interface = 0;

// Sensor
// - Gyro Sensor
// Initialize static members
gyroSensor* gyroSensor::instance = nullptr;
volatile bool gyroSensor::mpuInterrupt = false;

// Constructor
gyroSensor::gyroSensor(int new_interrupt_pin) : interrupt_pin(new_interrupt_pin) {
    instance = this;  // Set the static instance pointer to the current object
    mpuInterrupt = false;
    proportionality_constant = 20;
    set_point = 0;
    output = 0;
}
// Static ISR
void gyroSensor::dmpDataReady() {
    if (instance) {
        instance->handleInterrupt();
    }
}
// Instance method for handling the interrupt
void gyroSensor::handleInterrupt() {
    mpuInterrupt = true;
}
// Setup method
void gyroSensor::setup() {
    // join I2C bus (I2Cdev library doesn't do this automatically)
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        Wire.setClock(400000); // 400kHz I2C clock. Comment this line if having compilation difficulties
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif
    
    Serial.println(F("Initializing I2C devices..."));
    mpu.initialize();
    pinMode(interrupt_pin, INPUT);

    // verify connection
    Serial.println(F("Testing device connections..."));
    Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));

    // wait for ready
    Serial.println(F("\nSend any character to begin DMP programming and demo: "));
    while (Serial.available() && Serial.read()); // empty buffer
    while (!Serial.available());                 // wait for data
    while (Serial.available() && Serial.read()); // empty buffer again

    // load and configure the DMP
    Serial.println(F("Initializing DMP..."));
    devStatus = mpu.dmpInitialize();

    // supply your own gyro offsets here, scaled for min sensitivity
    mpu.setXGyroOffset(220);
    mpu.setYGyroOffset(76);
    mpu.setZGyroOffset(-85);
    mpu.setZAccelOffset(1788); // 1688 factory default for my test chip

    // make sure it worked (returns 0 if so)
    if (devStatus == 0) {
        // turn on the DMP, now that it's ready
        Serial.println(F("Enabling DMP..."));
        mpu.setDMPEnabled(true);

        // enable Arduino interrupt detection
        Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
        Serial.print(digitalPinToInterrupt(interrupt_pin));
        Serial.println(F(")..."));
        attachInterrupt(digitalPinToInterrupt(interrupt_pin), gyroSensor::dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();

        // set our DMP Ready flag so the main loop() function knows it's okay to use it
        Serial.println(F("DMP ready! Waiting for first interrupt..."));
        dmpReady = true;

        // get expected DMP packet size for later comparison
        packetSize = mpu.dmpGetFIFOPacketSize();
    } else {
        // ERROR!
        // 1 = initial memory load failed
        // 2 = DMP configuration updates failed
        // (if it's going to break, usually the code will be 1)
        Serial.print(F("DMP Initialization failed (code "));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
}

void gyroSensor::run(){
    // if programming failed, don't try to do anything
    if (!dmpReady) return;

    // wait for MPU interrupt or extra packet(s) available
    while (!mpuInterrupt && fifoCount < packetSize) {
        if (mpuInterrupt && fifoCount < packetSize) {
          // try to get out of the infinite loop 
          fifoCount = mpu.getFIFOCount();
        }  
    }

    // reset interrupt flag and get INT_STATUS byte
    gyroSensor::mpuInterrupt = false;
    mpuIntStatus = mpu.getIntStatus();

    // get current FIFO count
    fifoCount = mpu.getFIFOCount();

    // check for overflow (this should never happen unless our code is too inefficient)
    if ((mpuIntStatus & _BV(MPU6050_INTERRUPT_FIFO_OFLOW_BIT)) || fifoCount >= 1024) {
        // reset so we can continue cleanly
        mpu.resetFIFO();
        fifoCount = mpu.getFIFOCount();
        Serial.println(F("FIFO overflow!"));

    // otherwise, check for DMP data ready interrupt (this should happen frequently)
    } else if (mpuIntStatus & _BV(MPU6050_INTERRUPT_DMP_INT_BIT)) {
        // wait for correct available data length, should be a VERY short wait
        while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();

        // read a packet from FIFO
        mpu.getFIFOBytes(fifoBuffer, packetSize);
        
        // track FIFO count here in case there is > 1 packet available
        // (this lets us immediately read more without waiting for an interrupt)
        fifoCount -= packetSize;

        #ifdef OUTPUT_READABLE_YAWPITCHROLL
            // display Euler angles in degrees
            mpu.dmpGetQuaternion(&q, fifoBuffer);
            mpu.dmpGetGravity(&gravity, &q);
            mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
            Serial.print("ypr\t");
            Serial.print(ypr[0] * 180/M_PI);
            Serial.print("\t");
            Serial.print(ypr[1] * 180/M_PI);
            Serial.print("\t");
            Serial.println(ypr[2] * 180/M_PI);
        #endif
    }
    output = proportionality_constant*(ypr[2] - set_point);
}

// - Distance Sensor
 
distanceSensor::distanceSensor(int newTrigPin, int newEchoPin){
    trigPin = newTrigPin;
    echoPin = newEchoPin;
	pinMode(trigPin, OUTPUT);  
	pinMode(echoPin, INPUT);  
}
void distanceSensor::read(){
	digitalWrite(trigPin, LOW);  
	delayMicroseconds(2);  
	digitalWrite(trigPin, HIGH);  
	delayMicroseconds(10);  
	digitalWrite(trigPin, LOW);

    duration = pulseIn(echoPin, HIGH);
    distance = (duration*.0343)/2; 
}
float distanceSensor::getDistance(){
    return distance;
}

// Actuator
// - Motor
motor::motor(int stepPin, int dirPin){
    stepper = AccelStepper(1, stepPin, dirPin);
    // Set the maximum speed in steps per second:
    maxSpeed = 1000;
    stepper.setMaxSpeed(maxSpeed);
    stepper.setSpeed(0);
    curSpeed = 0;
}
void motor::setMaxSpeed(int newMaxSpeed){
    maxSpeed = newMaxSpeed;
    stepper.setMaxSpeed(maxSpeed);
}
void motor::setSpeed(int newSpeed){
    stepper.setSpeed(newSpeed);
    stepper.runSpeed();
    curSpeed = newSpeed;
}
void motor::run(){
    //stepper.runSpeed();
}

int motor::getSpeed(){
    return curSpeed;
}

int motor::getMaxSpeed(){
    return maxSpeed;
}

/*
controller::controller(double *Input, double *Output, double *Setpoint, int kp, int ki, int kd, int ControllerDirection)
{
    //pid = PID(Input, Output, Setpoint,kp,ki,kd, ControllerDirection);
}
*/