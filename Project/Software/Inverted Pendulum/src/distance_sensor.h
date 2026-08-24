#ifndef _DISTANCE_SENSOR_
#define _DISTANCE_SENSOR_
#include "gpio.h"
class distance_sensor{
private:
    int dustance;
    int trigPin, echoPin;
    float duration, distance; 
public:
    distance_sensor(int newTrigPin,  int newEchoPin);
    void read();
    float getDistance();
    void setup();
};



#endif