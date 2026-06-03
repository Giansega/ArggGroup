# ROBOCUPJUNIOR ONSTAGE 2026 - COMPLETE SOURCE CODE ARCHIVE
================================================================================
Technical Documentation and Line-by-Line Analysis for Study Purposes.
--------------------------------------------------------------------------------
## 1. DAVY JONES: SELF-BALANCING ROBOT (Lego Spike / Python)
--------------------------------------------------------------------------------
This script implements a closed-loop PID (Proportional-Integral-Derivative) control cycle. Its main purpose is to maintain a two-wheeled robot in a dynamic vertical equilibrium, calculating instant by instant the corrective power to send to the motors based on the tilt detected by the IMU.

### SOURCE CODE:
```python
from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor
from pybricks.parameters import Port
from pybricks.tools import wait, StopWatch

# Initialization of hardware components and system timers
hub = PrimeHub() # Initializes the main programmable hub of Lego Spike
left = Motor(Port.C) # Configures the left motor physically connected to port C
right = Motor(Port.D) # Configures the right motor physically connected to port D
watch = StopWatch() # Partial timer: calculates the actual duration of each single cycle (loop)
total_timer = StopWatch() # Global timer: defines the overall duration of the movement routine

# --- PARAMETRIZATION OF THE PID SYSTEM ---
KP = 65 # Proportional Gain: multiplies the current error. The higher it is, the more reactive the initial response.
KI = 0.5 # Integral Gain: corrects the error accumulated over time (eliminates steady-state error).
KD = 5 # Derivative Gain: acts based on the rate of change of the error, damping sudden oscillations.
I_LIMIT = 600 # Anti-Windup Limit: prevents the integral component from accumulating too high a value when the robot is blocked, avoiding violently unstable responses.

# --- STATE VARIABLES AND THRESHOLDS ---
setpoint = 0 # Optimal target angle (0 degrees means the robot is perfectly vertical)
integral = 0 # Static error accumulator over time (essential for the Integral component)
same_direction_time = 0 # Counter of cycles in which the robot consecutively pushes in the same direction
limit_time = 200 # Time threshold (in milliseconds) to detect an imminent fall or stall state
kick_power = 800 # Shock power level (from -1000 to 1000) applied during the recovery maneuver ("kick")
kick_time = 40 # Duration of the corrective energy pulse (expressed in milliseconds)
last_sign = 0 # Stores the direction of the applied power in the previous iteration

total_timer.reset() # Starts the global stopwatch before entering the operational loop

# Operational loop set for a maximum duration of 15 seconds (15000 ms)
while total_timer.time() < 15000:
    watch.reset() # Resets the partial timer to measure the frequency of this loop
    
    # --- SENSOR DATA ACQUISITION FROM THE IMU ---
    # The internal IMU returns the angular orientation (pitch, roll) based on gravity
    pitch, roll = hub.imu.tilt() 
    # Returns the instantaneous angular velocities (degrees per second) on the three geometric axes
    gyro_x, gyro_y, gyro_z = hub.imu.angular_velocity() 
    
    angle = roll # The falling tilt of the robot geometrically corresponds to the roll axis
    gyro_rate = gyro_x # The angular velocity on the X axis indicates how fast the robot is falling
    
    # --- ANTI-FALL SAFETY SYSTEM ---
    # If the robot exceeds a critical tilt of 45 degrees, it means it has fallen.
    if abs(angle) > 45:
        left.stop() # Instantly deactivates power to the left motor
        right.stop() # Instantly deactivates power to the right motor
        integral = 0 # Resets the integral to prevent anomalous accumulation while the robot is on the ground
        same_direction_time = 0 # Resets the stall counter
        wait(10) # Small pause to not saturate the CPU
        continue # Skips subsequent instructions and restarts from the beginning of the 'while' loop
    
    # --- PID ALGORITHM CALCULATION ---
    error = angle - setpoint # Calculates the current deviation from the desired vertical position
    
    # Integration of the error (summation over time)
    integral += error
    # Application of the hardware Anti-Windup constraint to limit the maximum value of 'integral'
    if integral > I_LIMIT: integral = I_LIMIT
    elif integral < -I_LIMIT: integral = -I_LIMIT
    
    # Final mathematical formula of the PID control to determine the power command
    # Uses the gyroscope speed (gyro_rate) directly for the derivative action for greater stability
    power = (KP * error) + (KI * integral) + (KD * gyro_rate)
    
    # Output saturation: the Pybricks library accepts limit values between -1000 and 1000
    if power > 1000: power = 1000
    elif power < -1000: power = -1000
    
    # Extracts the algebraic sign of the power to determine the movement direction (1 = forward, -1 = backward, 0 = stationary)
    sign = 1 if power > 0 else -1 if power < 0 else 0
    
    # --- ACTIVE RECOVERY LOGIC (ANTI-STALL / KICK) ---
    # If the robot continues to apply force in the same direction without reversing the oscillation,
    # it means the wheels cannot get underneath the center of mass to stabilize it.
    if sign == last_sign and sign != 0:
        same_direction_time += 10 # Increments the time counter (assuming stable 10ms cycles)
    else:
        same_direction_time = 0 # The robot reversed direction or is balanced, so the situation is under control
        
    # If the effort in the same direction persists beyond the critical threshold (limit_time)
    if same_direction_time > limit_time:
        # Generates a fixed power surge (kick_power) opposite to the fall to force mechanical straightening
        left.run(kick_power * sign) 
        right.run(-kick_power * sign) # Sign inverted because the motors are mirrored on the chassis
        wait(kick_time) # Maintains the pulse for a very short controlled time (40ms)
        same_direction_time = 0 # Resets the alarm state
        integral = 0 # Clears the integral to avoid violent post-impact oscillations
    else:
        # Standard PID Operation: the motors rotate in opposite directions based on physical wiring
        left.run(-power)
        right.run(power)
    
    last_sign = sign # Saves the sign of this cycle to compare it in the next cycle
    
    # --- DETERMINISTIC TIMING ---
    # Calculates the remaining time needed to make the cycle last exactly 10 milliseconds.
    # This ensures that the PID sampling frequency is constant at 100Hz, a vital parameter for mathematical stability.
    wait(max(1, 10 - watch.time()))

# Upon exiting the 15-second loop, safely stops the motors
left.stop()
right.stop()
```

--------------------------------------------------------------------------------
## 2. SKELETON: THE GHOST HELMSMAN (Arduino)
--------------------------------------------------------------------------------
This code manages the human-machine interaction for the "Skeleton" robot. It leverages an HC-SR04 ultrasonic sensor to detect the proximity of the audience and, upon exceeding the threshold, starts an infinite choreographic movement routine to rotate the rudder via two servomotors.

### SOURCE CODE:
```cpp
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
```

--------------------------------------------------------------------------------
## 3. PARROT: THE ANIMATRONIC PARROT (Arduino / Servomotors)
--------------------------------------------------------------------------------
This script synchronously and in parallel manages 4 independent servomotors associated with the mechanical movements of the parrot's wings, beak, and head to simulate natural behavior (repeated opening and closing).

### SOURCE CODE:
```cpp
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
```

--------------------------------------------------------------------------------
## 4. FORZIERE: THE SMART CHEST (Arduino Portenta H7)
--------------------------------------------------------------------------------
This firmware implements a Toggle logic associated with hardware anti-bounce protection (software debounce) to manage the automatic opening and closing of a chest lid via an ultrasonic sensor.

### SOURCE CODE:
```cpp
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
```

--------------------------------------------------------------------------------
## 5. DOLL: THE GODDESS CALYPSO (3-Wheel Omnidirectional Mobile Robot)
--------------------------------------------------------------------------------
This is architecturally the most complex code in the system. It controls a robot with a kinematic base consisting of 3 omnidirectional wheels arranged at 120°. It integrates high-frequency background encoder readings (via Interrupts) and executes an autonomous PID control loop for each wheel, embedded within a state machine to track geometric trajectories expressed in Cartesian coordinates.

### SOURCE CODE:
```cpp
#define NUM_MOTORS 3

// Ordered mapping of hardware channels for the 3 independent motors [Motor 0, Motor 1, Motor 2]
const int PWM_PINS[NUM_MOTORS] = {11, 10, 9}; // Pins for Pulse Width Modulation (PWM) regulating output speed
const int DIR_PINS[NUM_MOTORS] = {7, 6, 5}; // Digital pins to reverse driver polarity and change direction (HIGH/LOW)
const int FG_PINS[NUM_MOTORS] = {3, 2, 1}; // Pins coupled to Frequency Generator outputs (encoder channels) of the wheels

float targetRPM = 150.0; // Standard reference speed set to 150 Revolutions Per Minute (RPM)

#define PWM_MIN 180 // Minimum output PWM threshold: below this, static friction stalls the motor causing a whining sound
#define PWM_STOP 255 // Logical stop value (Based on the driver used, 255 cuts power delivery)

// PID gain coefficients tuned for each of the 3 robot motors
float Kp[NUM_MOTORS] = {0.8, 0.8, 0.8}; // Proportional Gain (instantaneous correction of speed error)
float Ki[NUM_MOTORS] = {0.3, 0.3, 0.3}; // Integral Gain (recovery of friction losses on the ground)
float Kd[NUM_MOTORS] = {0.1, 0.1, 0.1}; // Derivative Gain (speed stability during transients)

// Historical memories of the PID algorithm structured in vector arrays
float integralSum[NUM_MOTORS] = {0}; // Sums error over time (integral) independently for each wheel
float lastError[NUM_MOTORS] = {0}; // Stores the previous cycle's error (needed to calculate variation/derivative)
volatile unsigned long pulseCount[NUM_MOTORS] = {0}; // Encoder pulse counters incremented real-time by ISRs (declared "volatile")

// ENCODER CALCULATION RESOLUTION:
// The motor generates 45 baseline pulses per revolution on its internal shaft. Multiplied by the mechanical reduction ratio (6:1) of the gearmotor,
// exactly 270 total pulses are obtained for every single full rotation of the external wheel on the ground.
const float PULSES_PER_REV = 45.0 * 6.0; 

unsigned long lastTime = 0; // Timestamp to store the last start of the PID function
const unsigned long PERIOD = 50; // Speed control loop interval set to 50 milliseconds (Frequency = 20Hz)

// Global variables for choreographic timeline execution
unsigned long startDelay = 0; // Control timer for the initial pre-race delay
int stato = 0; // Records the active state of the Finite State Machine
unsigned long tStart = 0; // Partial timer to measure the duration of individual straight movement steps
unsigned long circoStart = 0; // Partial timer dedicated to the synchronization of circular trajectories

// --- INTERRUPT SERVICE ROUTINES (ISR) ---
// These functions are executed instantly by the hardware in the background whenever the encoder pin detects a rising edge.
// They increment pulse counters without interfering with the linearity of the main loop.
void onPulse0() { pulseCount[0]++; }
void onPulse1() { pulseCount[1]++; }
void onPulse2() { pulseCount[2]++; }

void setup() {
  Serial.begin(115200);
  pinMode(8, OUTPUT);
  digitalWrite(8, LOW); // Configures pin 8 as an output signal for performance end
  
  // Electrical initialization of motor control ports
  for(int i = 0; i < NUM_MOTORS; i++){
    pinMode(PWM_PINS[i], OUTPUT);
    pinMode(DIR_PINS[i], OUTPUT);
    pinMode(FG_PINS[i], INPUT_PULLUP); // Activates internal pull-up resistor to clean up square wave encoder signals
    digitalWrite(DIR_PINS[i], LOW);
    analogWrite(PWM_PINS[i], PWM_STOP); // Initializes motors in off mode
  }
  
  // Mapping of physical external interrupt pins to respective hardware ISR functions (RISING = activation on wave rising edge)
  attachInterrupt(digitalPinToInterrupt(3), onPulse0, RISING);
  attachInterrupt(digitalPinToInterrupt(2), onPulse1, RISING);
  attachInterrupt(digitalPinToInterrupt(1), onPulse2, RISING);
}

void loop() {
  if (startDelay == 0) startDelay = millis(); // Records absolute system power-on time
  
  // --- REGULATION SAFETY PROCEDURE: 45-SECOND WAITING CORRIDOR ---
  // The robot remains completely locked on stage for 45 seconds waiting for other actors and robots
  // to complete their lines and initial scene movements.
  if (millis() - startDelay < 45000) {
    stopMotori();
    return; // Interrupts loop execution and restarts time monitoring
  }
  
  // Guarantees that subsequent code (PID and state changes) is strictly executed once every 50 milliseconds.
  if (millis() - lastTime < PERIOD) return;
  lastTime = millis();
  
  // --- FINITE STATE MACHINE OF THE CHOREOGRAPHY ---
  switch(stato) {
    case 0:
      stopMotori();
      stato = 1; // Immediate transition to the next state
      break;
    
    case 1: // LATERAL TRANSLATION TO THE RIGHT (Duration: 8000ms)
      if (tStart == 0) tStart = millis(); // Records entry time into the current state
      destra(LOW, HIGH); // Calls movement primitive setting wheel directions
      if (millis() - tStart >= 8000) {
        stato = 2; tStart = 0; // Resets partial timer and advances state
      }
      break;
    
    case 2: // STRAIGHT FORWARD TRANSLATION (Duration: 6000ms)
      if (tStart == 0) tStart = millis();
      avanti(LOW, HIGH);
      if (millis() - tStart >= 6000) {
        stato = 3; tStart = 0;
      }
      break;
    
    case 3: // LATERAL TRANSLATION TO THE LEFT (Duration: 5000ms)
      if (tStart == 0) tStart = millis();
      sinistra(HIGH, LOW);
      if (millis() - tStart >= 5000) {
        stato = 4; circoStart = 0; // Initializes timer dedicated to circular orbits
      }
      break;
    
    case 4: // ORBITAL CIRCULAR TRAJECTORY 1 (Duration: 6000ms)
      circonferenza1(); // Generates sinusoidal displacement combining X and Y vectors
      if (millis() - circoStart >= 6000) {
        stato = 5; circoStart = 0; // Proceeds to second modified orbit
      }
      break;
    
    case 5: // ORBITAL CIRCULAR TRAJECTORY 2 (Variation of radius and speed) (Duration: 6000ms)
      circonferenza2();
      if (millis() - circoStart >= 6000) {
        stato = 6; circoStart = 0;
      }
      break;
    
    case 6: // FINAL STATE OF END CHOREOGRAPHY
      digitalWrite(8, HIGH); // Sends a HIGH logical signal on pin 8 to notify completion to other modules
      omniMix(0, 0, 120); // Robot stops translation and spins on itself (yaw speed W = 120) for scene closing effect
      break;
  }
}

// Instantly stops all power channels by setting PWMs to the stop limit value
void stopMotori() {
  for(int i = 0; i < NUM_MOTORS; i++){
    analogWrite(PWM_PINS[i], PWM_STOP);
  }
}

// --- TRANSLATION PRIMITIVE FUNCTIONS ---
// Leverage kinematics by excluding one wheel and making the remaining two mirrored pairs work
void avanti(uint8_t d0, uint8_t d1) {
  analogWrite(PWM_PINS[2], PWM_STOP); // Turns off and isolates the rear wheel 2
  motorePID(0, targetRPM, d0); // Performs speed PID control on wheel 0
  motorePID(1, targetRPM, d1); // Performs speed PID control on wheel 1
}

void destra(uint8_t d0, uint8_t d1) {
  analogWrite(PWM_PINS[1], PWM_STOP); // Isolates central wheel 1
  motorePID(0, targetRPM, d0);
  motorePID(2, targetRPM, d1);
}

void sinistra(uint8_t d1, uint8_t d2) {
  analogWrite(PWM_PINS[0], PWM_STOP); // Isolates front wheel 0
  motorePID(1, targetRPM, d1);
  motorePID(2, targetRPM, d2);
}

// --- SPEED CONTROL PID LOOP FOR SINGLE MOTOR ---
void motorePID(int i, float target, uint8_t dir) {
  // ATOMIC MEMORY PROTECTION BLOCK:
  // Temporarily disables interrupts to copy the pulse counter. Prevents encoder overwriting during read from corrupting binary data.
  noInterrupts(); 
  unsigned long pulses = pulseCount[i];
  pulseCount[i] = 0; // Instantly clears the register to collect next cycle's data
  interrupts(); // Instantly reactivates interrupts to not lose any wheel pulses
  
  // CONVERSION FORMULA TO RPM (Revolutions Per Minute):
  // RPM = (Pulses read * 60000 milliseconds in a minute) / (Total encoder resolution * Sampling time window)
  float rpm = (pulses * 60000.0) / (PULSES_PER_REV * PERIOD);
  
  float error = target - rpm; // Calculates deviation (error) between target and real speed of the wheel
  
  // Calculation of the Integral term based on discrete time (multiplied by the period fraction of a second)
  integralSum[i] += error * (PERIOD / 1000.0);
  integralSum[i] = constrain(integralSum[i], -100, 100); // Clamping the integral to prevent motor saturation (software Anti-Windup)
  
  // Calculation of the Derivative term: expresses error acceleration in unit time
  float derivative = (error - lastError[i]) / (PERIOD / 1000.0);
  lastError[i] = error; // Updates error history for the next cycle
  
  // PID Summation Equation to determine the numerical corrective signal
  float control = Kp[i]*error + Ki[i]*integralSum[i] + Kd[i]*derivative;
  
  // Adapts output to the specific inverted logic of the hardware driver
  int pwm = PWM_STOP - control; 
  pwm = constrain(pwm, PWM_MIN, PWM_STOP - 1); // Forces value within the real operational electrical window
  
  digitalWrite(DIR_PINS[i], dir); // Sets direction pin state (clockwise/counterclockwise)
  analogWrite(PWM_PINS[i], pwm); // Applies final PWM square wave to power motor H-bridge
}

// --- KINEMATIC EQUATIONS AND MIXING MATRICES FOR TRANSLATIONAL PROJECTION ---
// Generates a circular orbit translating continuously in 360° space without rotating the robot head (Yaw W = 0)
void circonferenza1() {
  if (circoStart == 0) circoStart = millis(); // Initializes orbit reference time
  float t = (millis() - circoStart) / 1000.0; // Transforms elapsed time from milliseconds to seconds (float type)
  float omega = 1.0; // Spatial revolution angular velocity of the orbit (wave frequency)
  float speed = targetRPM;
  
  // TRIGONOMETRIC CARTESIAN VECTOR DECOMPOSITION EQUATIONS:
  // By continuously modifying Vx and Vy modules via Sine and Cosine functions over time (t),
  // the resulting velocity vector translates linearly describing a perfect circle on the ground.
  float vx = -sin(omega * t) * speed; // Calculates velocity projection along transverse X-axis
  float vy = cos(omega * t) * speed; // Calculates velocity projection along longitudinal Y-axis
  omniMix(vx, vy, 0); // Sends calculated spatial velocities to mixing matrix (W = 0 indicates no rotation)
}

// Generates an orbit variant (Faster circle and smaller radius for scenic dynamism)
void circonferenza2() {
  if (circoStart == 0) circoStart = millis();
  float t = (millis() - circoStart) / 1000.0;
  float omega = 1.4; // Increments angular frequency (orbit executed in less time)
  float speed = targetRPM * 0.9; // Slightly reduces maximum tangential speed to compensate for centrifugal force
  float vx = -sin(omega * t) * speed;
  float vy = cos(omega * t) * speed;
  omniMix(vx, vy, 0);
}

// KINEMATIC TRANSFORMATION MIXING MATRIX:
// Translates abstract geometric velocities from the Cartesian plane (Vx, Vy) and yaw (w)
// into real rotational angular velocities for each of the 3 wheels arranged at 120 degrees.
void omniMix(float vx, float vy, float w) {
  // Geometric projections based on vector force decomposition at 120°:
  // The value 0.866 represents the numerical approximation of cos(30°) or sin(60°).
  float m0 = -0.5 * vx + 0.866 * vy + w; // Linear equation coupled to Wheel 0
  float m1 = -0.5 * vx - 0.866 * vy + w; // Linear equation coupled to Wheel 1
  float m2 = vx + w; // Linear equation for Wheel 2 (natively aligned to longitudinal axis)
  
  // Sends resulting linear speed commands to respective wheel PID control routines
  setMotor(0, m0);
  setMotor(1, m1);
  setMotor(2, m2);
}

// Extracts absolute velocity value and assigns correct logical direction by analyzing mathematical sign (+ / -)
void setMotor(int i, float cmd) {
  float target = abs(cmd); // The PID algorithm accepts exclusively positive modules for RPM calculation
  uint8_t dir = (cmd >= 0) ? HIGH : LOW; // If command is positive assigns forward gear (HIGH), otherwise reverse gear (LOW)
  motorePID(i, target, dir); // Executes effective wheel movement
}
```

--------------------------------------------------------------------------------
## 6. WI-FI SYNCHRONIZATION SYSTEM (TCP/IP Socket in Python)
--------------------------------------------------------------------------------
This system manages wireless interconnection between devices on stage, implementing a stable Server-Client architecture based on the TCP/IP protocol to enable communication between the central unit (Orange Pi) and peripheral robotic actors (e.g., Arduino Uno Q).

### SERVER (Running on Orange Pi 5 Plus):
```python
import socket

HOST = "0.0.0.0" # "0.0.0.0" is a wildcard IP address: tells the server to accept connections from any active network interface on the system
PORT = 5000 # Listening logical port (must be identical on client and not occupied by other system services)

# Initializes the network socket instance
# AF_INET specifies the use of IPv4 address space
# SOCK_STREAM defines the use of TCP protocol (stream-oriented connection, stable and with packet integrity check)
server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.bind((HOST, PORT)) # Physically associates HOST address and logical PORT to the created socket
server.listen(1) # Puts server in active listening state. The parameter '1' defines max number of queued client connections
print("Server listening...")

# COMPLETELY BLOCKING FUNCTION:
# The program stops on this line and waits until a remote client sends a valid connection request.
# Upon contact, it returns a new dedicated socket ('conn') and the client's IP address ('addr').
conn, addr = server.accept() 
print(f"Connection successfully established by client: {addr}")

# Continuous cycle of receiving data from connected client
while True:
    data = conn.recv(1024) # Reads incoming network stream data, storing it in a buffer of maximum 1024 bytes
    if not data: # If buffer is empty, it means client cleanly closed the connection or suddenly disconnected
        break # Interrupts listening loop to proceed with socket closure
        
    # Decodes raw byte array arrived over the air into a human-readable alphanumeric string (standard UTF-8 encoding)
    print("Message received:", data.decode()) 

# Formal closure of communication resources to free system logical port
conn.close()
server.close()
```

### CLIENT (Running on Arduino UNO Q or Python Client Wi-Fi script):
```python
import socket

SERVER_IP = "192.168.1.100" # Static unique IP address assigned to Orange Pi (Server) inside local Wi-Fi network
PORT = 5000 # Server communication logical port to connect to

# Initialization of client socket in IPv4 / TCP mode
client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
# Sends synchronization and active connection request towards remote server IP address
client.connect((SERVER_IP, PORT))
print("Connected to server. Write messages:")

# Infinite loop of transmitting operational commands
while True:
    msg = input("> ") # Captures text string entered manually via terminal by operator (or produced by sensors)
    client.send(msg.encode()) # Converts readable text string into serialized byte array (encode) and transmits instantly via Wi-Fi to server
```
================================================================================
