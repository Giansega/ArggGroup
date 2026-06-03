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