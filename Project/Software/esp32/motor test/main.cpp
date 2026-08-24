// test motor
#include <AccelStepper.h>

// Define pin connections and create an instance of the AccelStepper class
const int stepPin = 2;
const int dirPin = 3;
AccelStepper stepper(AccelStepper::DRIVER, 15, 2);

int s = 0; // Variable to store speed
int a = 0; // Variable to store acceleration

void parseInput(String input);

void setup() {
  // Start serial communication at 9600 baud rate
  Serial.begin(9600);

  // Set initial speed and acceleration
  stepper.setMaxSpeed(s);
  stepper.setSpeed(s);
  stepper.setAcceleration(a);

  // Print instructions to the serial monitor
  Serial.println("Enter speed and acceleration values separated by a space:");
}

void loop() {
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
  }

  // Add your code to drive the stepper motor here
  stepper.run();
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
