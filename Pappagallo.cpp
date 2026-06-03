#include <Servo.h>

// Definition of the 4 software objects for PWM control of the respective animatronic servomotors
Servo servo1; 
Servo servo2; 
Servo servo3; 
Servo servo4;

// Static definition of physical ports (Arduino PWM pins) for connecting the control signals
const int pinServo1 = 3; 
const int pinServo2 = 5; 
const int pinServo3 = 6;
const int pinServo4 = 9; 

void setup() {
  // Binding of physical pins to the previously defined software objects
  servo1.attach(pinServo1);
  servo2.attach(pinServo2);
  servo3.attach(pinServo3);
  servo4.attach(pinServo4);
  
  // HOMING PROCEDURE (Initial Zeroing):
  // Brings all motors to the geometric position of 0 degrees to ensure a known starting point at startup.
  servo1.write(0);
  servo2.write(0);
  servo3.write(0);
  servo4.write(0);
  delay(1000); // Waits for one second to give physical time for the motors to reach zero
}

void loop() {
  // --- PHASE 1: SYNCHRONIZED OPENING / EXTENSION ---
  // Gradually increments the angle from 0 to 45 degrees in steps of 1 degree at a time
  for (int angolo = 0; angolo <= 45; angolo++) {
    servo1.write(angolo); // Updates the angle of motor 1
    servo2.write(angolo); // Updates the angle of motor 2
    servo3.write(angolo); // Updates the angle of motor 3
    servo4.write(angolo); // Updates the angle of motor 4
    delay(20); // 20ms pause between each degree: determines the angular speed of the movement
  }
  delay(500); // Maintains the maximum extension position (45°) for half a second
  
  // --- PHASE 2: SYNCHRONIZED CLOSING / RETURN ---
  // Gradually decrements the angle backwards from 45 degrees down to 0 degrees
  for (int angolo = 45; angolo >= 0; angolo--) {
    servo1.write(angolo);
    servo2.write(angolo);
    servo3.write(angolo);
    servo4.write(angolo);
    delay(20); // Guarantees the same smoothness as the forward movement
  }
  delay(500); // Half-second pause in the resting position (0°) before repeating the cycle
}