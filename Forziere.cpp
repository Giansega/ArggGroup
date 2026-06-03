#include <Servo.h>

Servo servo; // Declaration of the object for controlling the lid servomotor
const int trigPin = 6; // Trigger pin of the ultrasonic sensor
const int echoPin = 7; // Echo pin of the ultrasonic sensor
const int servoPin = 5; // Output pin of the servo command signal
long durata;
int distanza;
bool aperto = false; // Boolean state variable: false indicates chest closed, true indicates chest open

// --- DISTANCE ACQUISITION WITH TIMEOUT FILTER ---
int leggiDistanza() {
  digitalWrite(trigPin, LOW); 
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); 
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  // The pulseIn function includes an optional third parameter here: the timeout (30000 microseconds).
  // If the wave does not return within 30ms (indicating no close obstacles), the function interrupts
  // immediately returning 0, avoiding parasitic code blocking.
  durata = pulseIn(echoPin, HIGH, 30000); 
  
  if (durata == 0) return 999; // If a timeout occurs, sets a very high dummy distance value (999 cm)
  return durata * 0.034 / 2; // Calculates the actual distance in centimeters
}

void setup() {
  Serial.begin(115200); // Initializes high-speed serial (native feature of Portenta H7)
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  servo.attach(servoPin);
  
  servo.write(180); // Safety initial configuration: positions the servo at 180° (Lid Completely Closed)
}

void loop() {
  distanza = leggiDistanza(); // Performs distance sampling
  Serial.println(distanza);
  
  // Defines a valid activation spatial window between 2 and 15 centimeters
  bool rilevato = (distanza > 2 && distanza < 15);
  
  if (rilevato) {
    delay(200); // Debounce Delay: waits 200ms to verify that the signal is stable and not a false contact
    
    // --- TWO-STATE MACHINE (TOGGLE) ---
    if (!aperto) { // CASE A: If the chest is in the CLOSED state
      servo.write(0); // Rotates the servo shaft to 0° to actuate the mechanical opening of the lid
      Serial.println("OPEN");
      aperto = true; // Updates the logical state of the variable to OPEN
    } 
    else { // CASE B: If the chest is already in the OPEN state
      servo.write(180); // Brings the servomotor back to 180° to close the chest lid
      Serial.println("CLOSED");
      aperto = false; // Updates the logical state of the variable to CLOSED
    }
    
    // --- ANTI-REPETITION CONTROL LOOP (PARASITIC BLOCK) ---
    // This 'while' loop keeps the program locked inside itself as long as the obstacle
    // (e.g., the operator's hand or the scenic key) remains stationary in front of the sensor.
    // It prevents the chest from continuously opening and closing infinitely if the hand does not move.
    while (leggiDistanza() < 15) {
      delay(50); // Samples the state of the obstacle every 50ms until its removal
    }
  }
  delay(50); // Structural delay before the next scan
}