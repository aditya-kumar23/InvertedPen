#include "distance_sensor.h"
#include <Arduino.h>

distance_sensor::distance_sensor(int newTrigPin, int newEchoPin){
    trigPin = newTrigPin;
    echoPin = newEchoPin;
}
void distance_sensor::read(){
	digitalWrite(trigPin, LOW);  
	delayMicroseconds(2);  
	digitalWrite(trigPin, HIGH);  
	delayMicroseconds(10);  
	digitalWrite(trigPin, LOW);

    duration = pulseIn(echoPin, HIGH);
    distance = (duration*.0343)/2;
}
float distance_sensor::getDistance(){
    return distance;
}

void distance_sensor::setup(){
	pinMode(trigPin, OUTPUT);  
	pinMode(echoPin, INPUT);  
}