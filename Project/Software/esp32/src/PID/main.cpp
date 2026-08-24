#include <Arduino.h>
#include "PIDController.h"

// Create a PID controller instance
PIDController pid(100.0, 20.0, 0.0, dt);

void setup() {
    Serial.begin(115200);
    // Tune the PID controller (currently a placeholder)
    tunePID(pid, dt, Tmax, initial_th, initial_Y, initial_x, initial_Z, g, L, d);
}

void loop() {
    // Initialize state variables
    float th, Y, x, Z;
    resetState(th, Y, x, Z, initial_th, initial_Y, initial_x, initial_Z);
    
    // Simulate one step (currently a placeholder)
    simulateStep(pid, th, Y, x, Z, dt, g, L, d);

    // Output the state to Serial Monitor
    Serial.print("th: "); Serial.print(th);
    Serial.print(", Y: "); Serial.print(Y);
    Serial.print(", x: "); Serial.print(x);
    Serial.print(", Z: "); Serial.println(Z);
    
    delay(dt * 1000); // Wait for the next time step
}
