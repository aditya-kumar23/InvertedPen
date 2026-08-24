#include <Arduino.h>
#include "gyro_sensor.h"
#include "motor_driver.h"
#include "distance_sensor.h"
#include "propotional_control.h"
#include "pid_control.h"
#include "gpio.h"

const bool debug_control_output = true;
const bool debug_mode = true;

const bool propotional_ctrl = false;
const bool pid_ctrl = !propotional_ctrl;

const int debug_input_pin = 34;

TaskHandle_t core_0_t;
TaskHandle_t core_1_t;

distance_sensor distanceSensor = distance_sensor(distance_sensor_trigger_pin, distance_sensor_echo_pin);

void core_0(void * pvParameters) {
        Serial.println("core 0");
    while (true)
    {
        gyro_sensor_loop();
        //Serial.println(ypr[2] * 180/M_PI);
        //vTaskDelay(10);
    }
}


int count =0;
void one_proc(void * pvParameters){
    motor_driver driver = motor_driver(motor_driver_step_pin,motor_driver_direction_pin);
    propotional_control propotional_controller = propotional_control();
    double output = 0.0;
    double set_point = 0.0;
    double proportionality_constant = 200.0;

    while(true){
        gyro_sensor_loop();

        

        if (propotional_ctrl){
            output = propotional_controller.control(proportionality_constant,set_point,ypr[2]);
        }

        if (pid_ctrl){
            
            output = pid_control(proportionality_constant, set_point, ypr[2]);
        }
        count++;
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
        driver.move(output);
        //vTaskDelay(10);
    }
}

void core_1(void * pvParameters) {
    motor_driver driver = motor_driver(motor_driver_step_pin,motor_driver_direction_pin);
    propotional_control propotional_controller = propotional_control();
    Serial.println("core 1");
    double output = 0;
    double set_point = 0;
    double proportionality_constant = 20;
    
    
    // test motor and distance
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






    driver.stepper.setMaxSpeed(s);
    driver.stepper.setSpeed(s);
    driver.stepper.setAcceleration(a);
    while(true){
        driver.stepper.runSpeed();
        vTaskDelay(1);
    }

    // controll
    while(true){
        double input = ypr[2];

        if (propotional_ctrl){
            output = propotional_controller.control(proportionality_constant,set_point,input);
        }

        if (pid_ctrl){
            
            output = pid_control(proportionality_constant, set_point, input);
        }

        if(debug_control_output){
            Serial.println(output);
            //Serial.println((output % 200));
        }
        driver.move(output);
        //vTaskDelay(10);

    } 
    while(true){vTaskDelay(10000);}
}



void setup() {  
    Serial.begin(115200);
    if (debug_mode){
        while (!Serial); 
    }

    pinMode(debug_input_pin, INPUT);

    gyro_sensor_setup();
    pid_setup();
    distanceSensor.setup();

    /*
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
    );*/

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
    );
    
    
}


void loop() {
    vTaskDelay(10000000);
}
























