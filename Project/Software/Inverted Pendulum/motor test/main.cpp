// test motor
#include <Arduino.h>
#include "I2Cdev.h"
#include <AccelStepper.h>

// Define pin connections and create an instance of the AccelStepper class
const int stepPin = 15;
const int dirPin = 2;
AccelStepper stepper(AccelStepper::DRIVER, stepPin, dirPin);
void parseInput(String input);
int s = 0; // Variable to store speed
int a = 0; // Variable to store acceleration
bool isSet = false; // Flag to indicate if speed and acceleration have been set

void setup() {
  // Start serial communication at 9600 baud rate
  Serial.begin(115200);

  // Print instructions to the serial monitor
  Serial.println("Enter speed and acceleration values separated by a space:");
}

void loop() {
  // Wait for user input only if speed and acceleration have not been set
  if (!isSet) {
    // Check if data is available to read
    if (Serial.available() > 0) {
      // Read the input string from the serial monitor
      String input = Serial.readStringUntil('\n');
      
      // Parse the input string
      parseInput(input);

      // Set the speed and acceleration using the obtained values
      stepper.setMaxSpeed(s);
      stepper.setSpeed(s);
      stepper.setAcceleration(a);

      // Print the values to the serial monitor (for debugging)
      Serial.print("Speed: ");
      Serial.print(s);
      Serial.print(" Acceleration: ");
      Serial.println(a);

      // Set the flag to indicate speed and acceleration have been set
      isSet = true;
    }
  } else {
    // Run the stepper motor continuously
    stepper.runSpeed();
  }
}

void parseInput(String input) {
  // Find the index of the space character
  int spaceIndex = input.indexOf(' ');

  // Extract the speed and acceleration values from the input string
  if (spaceIndex != -1) {
    s = input.substring(0, spaceIndex).toInt();
    a = input.substring(spaceIndex + 1).toInt();
  } else {
    Serial.println("Invalid input. Please enter two numbers separated by a space.");
  }
}