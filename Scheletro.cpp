#include <Servo.h>

Servo servo1; // Creates the object for managing the first servomotor
Servo servo2; // Creates the object for managing the second servomotor
const int trigPin = 6; // Arduino digital pin connected to the Trigger input of the sensor
const int echoPin = 7; // Arduino digital pin connected to the Echo output of the sensor
long durata; // Variable to store the time of flight of the sound wave
int distanza; // Variable to store the final calculated distance in centimeters
bool avviato = false; // Boolean state variable (flag) to avoid multiple simultaneous activations

void setup() {
  servo1.attach(9); // Connects the PWM control signal of servo 1 to digital pin 9
  servo2.attach(10); // Connects the PWM control signal of servo 2 to digital pin 10
  pinMode(trigPin, OUTPUT); // Configures the Trigger pin as an output (emits the sound)
  pinMode(echoPin, INPUT); // Configures the Echo pin as an input (receives the sound)
  Serial.begin(9600); // Initializes the serial port at 9600 baud to monitor data on screen
}

// --- ULTRASONIC TELEMETRY FUNCTION ---
int leggiDistanza() {
  digitalWrite(trigPin, LOW); // Pulls the trigger to a logical low level to clear the line
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); // Sends a high-frequency pulse for 10 microseconds
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW); // Interrupts the pulse by pulling the trigger to LOW
  
  // Native function that measures the duration (in microseconds) for which the pin 'echoPin' remains HIGH.
  // The HIGH state lasts until the echo of the wave bounce returns to the sensor.
  durata = pulseIn(echoPin, HIGH); 
  
  // Distance calculation in cm: the speed of sound in air is ~343 m/s, which is 0.034 cm/microsecond.
  // It is divided by 2 because the measured time includes both the outward and return journey of the wave.
  distanza = durata * 0.034 / 2; 
  return distanza; // Returns the calculated integer value
}

// --- BLOCKING CHOREOGRAPHIC ROUTINE ---
void movimentoContinuo() {
  while (true) { // Infinite internal loop: once started, the code will remain stuck in here
  
    // Progressive forward rotation (from an angle of 45 degrees up to 160 degrees)
    for (int pos = 45; pos <= 160; pos++) {
      servo1.write(pos); // Positions servo 1 at the angle set by the 'pos' variable
      servo2.write(pos); // Positions servo 2 synchronously at the same angle
      delay(15); // 15-millisecond pause that determines the smoothness and speed of the movement
    }
    
    // Progressive backward rotation (from an angle of 160 degrees backwards down to 45 degrees)
    for (int pos = 160; pos >= 45; pos--) {
      servo1.write(pos); // Updates the angle of servo 1
      servo2.write(pos); // Updates the angle of servo 2
      delay(15); // Maintains the same scan speed for the movement
    }
  }
}

void loop() {
  int d = leggiDistanza(); // Performs the distance reading at each iteration of the main loop
  Serial.println(d); // Sends the numerical data to the serial console for calibration purposes
  
  // ACTIVATION CONDITION:
  // If an obstacle is detected at a positive distance of less than 20 cm, and the animation hasn't started yet:
  if (d > 0 && d < 20 && !avviato) {
    avviato = true; // Raises the state flag to mark the robot's activation
    movimentoContinuo(); // Calls the animation function with no return
  }
  delay(100); // Scans the environment 10 times per second (every 100ms)
}