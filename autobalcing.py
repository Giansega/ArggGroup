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