#include <Arduino.h>
#include "interface.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif

TaskHandle_t motor_t;
TaskHandle_t controller_t;
TaskHandle_t distanceSensor_t;
TaskHandle_t gyro_t;

#define dirPin 18
#define stepPin 5

#define trigPin 5
#define echoPin 19


motor motor1 = motor(stepPin, dirPin);
distanceSensor distanceSensor1 = distanceSensor(trigPin, echoPin);
gyroSensor gyroSensor1 = gyroSensor(MPU_INTERRUPT_PIN);


void distance_thread(void * pvParameters) {
  for (;;) {
    distanceSensor1.read();
    vTaskDelay(10);
  }
}

void motor_thread(void * pvParameters) {
  for (;;) {
    motor1.run();
    vTaskDelay(10);
  }
}

void gyro_thread(void * pvParameters) {
  for (;;) {
    vTaskDelay(10);
    gyroSensor1.run();
  }
}

void pid_thread(void * pvParameters) {
  for (;;) {
    motor1.setSpeed(gyroSensor1.output); 
    /*
    Serial.println(-1);
    motor1.setSpeed(-1); 
    vTaskDelay(5000);
    Serial.println(10);
    motor1.setSpeed(10); 
    vTaskDelay(5000);
    Serial.println(-100);
    motor1.setSpeed(-100); 
    vTaskDelay(5000);
    Serial.println(100);
    motor1.setSpeed(100); 
    vTaskDelay(5000);
    Serial.println(-1000);
    motor1.setSpeed(-1000); 
    vTaskDelay(5000);
    Serial.println(1000);
    motor1.setSpeed(1000); 
    Serial.println(distanceSensor1.getDistance());
    vTaskDelay(5000);
    */
  }
}


void setup() {
  
    Serial.begin(115200);
    while (!Serial); 
    gyroSensor1.setup();

    xTaskCreatePinnedToCore(
    gyro_thread,    
    "Gyro Sensor",      
    2000,         
    NULL,        
    1,           
    &gyro_t,
    1       
  );

    xTaskCreatePinnedToCore(
    distance_thread,    
    "Distance Sensor",      
    2000,         
    NULL,        
    1,           
    &distanceSensor_t,
    1       
  );

    xTaskCreatePinnedToCore(
    pid_thread,    
    "controller",      
    5000,         
    NULL,        
    1,           
    &controller_t,
    0       
  );

    xTaskCreatePinnedToCore(
    motor_thread,    
    "motor",      
    1000,        
    NULL,         
    1,           
    &motor_t ,
    1       
  );




}


void loop() {
    vTaskDelay(1000000);
}











