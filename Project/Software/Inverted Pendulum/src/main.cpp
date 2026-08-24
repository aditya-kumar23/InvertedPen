#include <Arduino.h>
#include "gyro_sensor.h"
#include "motor_driver.h"
#include "distance_sensor.h"
#include "propotional_control.h"
#include "pid_control.h"
#include "gpio.h"

const bool debug_control_output = true;
const bool debug_mode = true;

//const bool propotional_ctrl = true;
//const bool pid_ctrl = !propotional_ctrl;

//const int debug_input_pin = 34;


TaskHandle_t core_0_t;
TaskHandle_t core_1_t;

//distance_sensor distanceSensor = distance_sensor(distance_sensor_trigger_pin, distance_sensor_echo_pin);

void core_0(void * pvParameters) {
        Serial.println("core 0");
    while (true)
    {
        gyro_sensor_loop();
        //Serial.println(ypr[2] * 180/M_PI);
        vTaskDelay(1);
    }
}



void core_1(void * pvParameters) {
    motor_driver driver = motor_driver(motor_driver_step_pin,motor_driver_direction_pin);
    propotional_control propotional_controller = propotional_control();
    Serial.println("core 1");
    double output = 0;
    double set_point = -0.02;
    double proportionality_constant = 6000.0;
    driver.stepper.setMaxSpeed(1300);
    double error = 0;

    //double Setpoint = 100.0;  // Desired value
    double Input, Output;
    double Kp = 9000.0, Ki = 0.0, Kd = 50.0; // PID constants
    double previousError = 0.0;
    double integral = 0.0;

    // Compute time difference
    unsigned long currentTime = 0;
    double elapsedTime = 0 ;// Convert to seconds
    double derivative = 0;
    unsigned long lastTime;
    
    // controll
    while(true){
        //double input = ypr[2];
        error = (ypr[2]-set_point);
        //Output = proportionality_constant*(ypr[2]-set_point);
        
        //output = (error);//propotional_controller.control(proportionality_constant,set_point, ypr[2]); 
        //output = pid_control(proportionality_constant, set_point, input);

        //if(debug_control_output){
            //Serial.println(output);
        //    Serial.print(ypr[2] - set_point);
        //    Serial.print("\t");
        //    Serial.println(ypr[2]);
        //}

        currentTime = millis();
        elapsedTime = (currentTime - lastTime) / 1000.0;  // Convert to seconds
        // Compute integral
        integral += error * elapsedTime;
        derivative = (error - previousError) / elapsedTime;
        Output = Kp * error + Ki * integral + Kd * derivative;

        previousError = error;
        lastTime = currentTime;

        driver.stepper.setSpeed(Output);
        driver.stepper.runSpeed();
        Serial.println(error);
        vTaskDelay(1);
    } 
}


void setup() {  
    Serial.begin(115200);
    //if (debug_mode){
    //    while (!Serial); 
    //}

    gyro_sensor_setup();
    //pid_setup();
    //distanceSensor.setup();

    xTaskCreatePinnedToCore(
        core_0,    
        "core_0",      
        2000,         
        NULL,        
        1,           
        &core_0_t,
        0   
    );

    xTaskCreatePinnedToCore(
        core_1,    
        "core_1",      
        2000,         
        NULL,        
        1,           
        &core_1_t,
        1   
    );

}

void loop() {
    vTaskDelay(10000000);
}



















// core 1 
    // test motor and distance
    /*
    while(false){ 
        distanceSensor.read();
        double dis = distanceSensor.getDistance(); //! blocking process;
        Serial.println(dis);


        if(debug_input_pin){
            driver.stepper.setSpeed(1000);
        }else{
            driver.stepper.setSpeed(-1000);
        }

        if( dis < 40 && dis > 8){
            driver.stepper.runSpeed();
        } 
        vTaskDelay(1);
    }


    // test motor only
    int s;
    int a;


    if (Serial.available() > 0) {
        // Read the speed value from the serial input
        s = Serial.parseInt();
        
        // Wait for a little while to ensure the next integer is also available
        delay(10);
        
        // Read the acceleration value from the serial input
        a = Serial.parseInt();

        // Print the values to the serial monitor (for debugging)
        Serial.print("Speed: ");
        Serial.print(s);
        Serial.print(" Acceleration: ");
        Serial.println(a);
    }
    */

    //driver.stepper.setSpeed(s);
    //driver.stepper.setAcceleration(a);
    //while(true){
    //    driver.stepper.runSpeed();
    //    vTaskDelay(1);
    //}


// one proc
/*
    xTaskCreatePinnedToCore(
        //one_proc,    
        //"one_proc",    
        core_1,    
        "core_1",  
        2000,         
        NULL,        
        1,           
        &core_1_t,
        1   
    );*/

    /*
    void one_proc(void * pvParameters){
    motor_driver driver = motor_driver(motor_driver_step_pin,motor_driver_direction_pin);
    propotional_control propotional_controller = propotional_control();
    double output = 0.0;
    double set_point = 0.0;
    double proportionality_constant = 4000.0;

    while(true){
        gyro_sensor_loop();
        output = propotional_controller.control(proportionality_constant,set_point,ypr[2]);
        //output = pid_control(proportionality_constant, set_point, ypr[2]);

        if(debug_control_output){// && count%25 == 0){
            Serial.print(output);
            Serial.print("\t");
            Serial.print(ypr[2]);
            Serial.print("\t");
            Serial.print(ypr[2] - set_point);
            Serial.print("\t");
            Serial.println(proportionality_constant *(ypr[2] - set_point));
            //Serial.println((output % 200));

            //Serial.print("ypr\t");
            //Serial.print(ypr[0] * 180/M_PI);
            //Serial.print("\t");
            //Serial.print(ypr[1] * 180/M_PI);
            //Serial.print("\t");
            //Serial.println(ypr[2] * 180/M_PI);
        }
        //driver.move(output);
        //vTaskDelay(10);
    }
}
*/
