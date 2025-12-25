/*
 * Luxury Watch Winder Code for ESP32-C3 and TMC2209
 * * Hardware:
 * - ESP32-C3 Super Mini
 * - TMC2209 v1.3 Driver
 * - NEMA17 Stepper Motor (1A)
 * - 10K Potentiometer (for speed and ON/OFF)
 * * Features:
 * - TMC2209 in UART mode for ultra-silent StealthChop (256 microsteps + Interpolation)
 * - AccelStepper for smooth acceleration/deceleration
 * - Cycle: 5 turns Right, 30s rest (power-off), 5 turns Left, 30s rest (power-off), repeat.
 * - Potentiometer control: Real-time speed adjustment.
 * - Potentiometer OFF switch: First 5% of turn deactivates motor power completely.
 */

// 1. INCLUDE LIBRARIES
// ===================================
#include <AccelStepper.h>  // Manages acceleration and movement
#include <TMCStepper.h>    // For UART communication with the TMC2209
#include <HardwareSerial.h>  // For the ESP32's second hardware serial port

// --- NEW HELPER FUNCTION for accurate floating-point mapping ---
// This replaces the integer-only map() function for smoother speed control
float fmap(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// 2. PIN DEFINITIONS
// ===================================
#define STEP_PIN 6  // STEP pin to TMC2209
#define DIR_PIN  7  // DIR pin to TMC2209
#define EN_PIN   10 // ENABLE pin to TMC2209 (HIGH = Disabled, LOW = Enabled)

#define POT_PIN  4  // Potentiometer middle leg (ADC1_CH4 / A4)

// For TMC2209 UART on Serial1 (Single-wire setup: TX is connected to RX/PDN_UART via a 1K resistor)
#define SERIAL_PORT Serial1 // ESP32-C3: RX=20, TX=21
#define DRIVER_ADDRESS 0b00 // TMC2209 default address
#define R_SENSE 0.11f      // R_SENSE resistor value on BigTreeTech TMC2209 v1.3 is 0.11 Ohms

// 3. GLOBAL OBJECTS & CONSTANTS
// ===================================

// Use Serial1 for TMC2209 communication
TMC2209Stepper driver(&SERIAL_PORT, R_SENSE, DRIVER_ADDRESS);

// AccelStepper setup for a DRIVER-style interface (STEP/DIR)
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// Motor steps per revolution (1.8 deg/step)
const int STEPS_PER_REV = 200;
// Microsteps set on the driver
const int MICROSTEPS = 64;
// Total microsteps for one full turn
const long STEPS_PER_TURN = (long)STEPS_PER_REV * MICROSTEPS;

// --- ROTATION SETTING ---
const int NUMBER_OF_TURNS = 5; 
// Total steps for a single rotation cycle (e.g., 5 turns)
const long STEPS_FOR_ROTATION = STEPS_PER_TURN * NUMBER_OF_TURNS; 

// Rest period in milliseconds
const unsigned long REST_PERIOD = 30000; // 30 seconds

// Potentiometer ADC range is 12-bit (0-4095)
const int POT_MAX_VAL = 4095;
// 5% of max value is the "OFF" deadzone
const int POT_OFF_THRESHOLD = (int)(POT_MAX_VAL * 0.05);

// Speed settings (Using a high max speed and minimum speed)
const float MIN_SPEED_SPS = 1000.0;     
const float MAX_SPEED_SPS = 10000.0;

// Acceleration: *** ADJUSTED TO 1000.0 ***
// This provides much smoother speed changes.
const float ACCEL_VALUE = 1000.0; 

// 4. STATE MANAGEMENT
// ===================================
// Define the winder's possible states
enum WinderState {
  OFF,
  TURNING_RIGHT,
  RESTING_AFTER_RIGHT,
  TURNING_LEFT,
  RESTING_AFTER_LEFT
};

WinderState currentState = OFF;      // Start in the OFF state
unsigned long lastRestTime = 0;   // Timer for rest periods
bool motorWasEnabled = false;       // Tracks state change from OFF to ON

// 5. SETUP FUNCTION
// ===================================
void setup() {
  Serial.begin(115200); // For debug messages
  delay(500);
  Serial.println("Starting Watch Winder...");

  // --- Initialize Pins ---
  pinMode(EN_PIN, OUTPUT);
  pinMode(POT_PIN, INPUT);
  digitalWrite(EN_PIN, HIGH); // Start with driver disabled (HIGH = disabled for TMC2209)

  // --- Initialize TMC2209 Driver over UART ---
  // ESP32-C3 Serial1: RX=20, TX=21
  SERIAL_PORT.begin(115200, SERIAL_8N1, 20, 21); 
  driver.begin();

  // Set motor current (1A RMS motor). Using 1000mA (100% of rating)
  driver.rms_current(1000); 
  driver.mstep_reg_select(true); // Enable microstep setting via UART
  driver.microsteps(MICROSTEPS); // Set 256 microsteps

  // --- Enable StealthChop for silent operation and maximum smoothness ---
  driver.toff(5);           // Driver off time (standard setting)
  driver.tbl(2);           // Blanking time (standard setting)
  driver.hysteresis_end(3);
  driver.hysteresis_start(3);
  driver.en_spreadCycle(false);  // **THIS ENABLES STEALTHCHOP (Silent Mode)**
  
  // Set hold current to a minimal value when motor is powered but stopped
  driver.ihold(1); 
  
  // ** CRITICAL FOR SMOOTHNESS **
  // 1. Enable Microstep Interpolation: Converts 256 microsteps into a continuous 16,384 for smooth rotation.
  driver.intpol(true);
  
  // 2. Enable Automatic PWM Scaling/Grading: Improves quietness and power delivery at low speeds.
  driver.pwm_autoscale(true);
  driver.pwm_autograd(true);

  // --- Configure AccelStepper ---
  
  // Set initial speed and acceleration (will be updated by pot)
  stepper.setMaxSpeed(MIN_SPEED_SPS);
  stepper.setAcceleration(ACCEL_VALUE); // Using fixed acceleration
  
  Serial.println("Setup complete. Winder is OFF.");
}

// 6. MAIN LOOP
// ===================================
void loop() {
  
  // --- 1. Read Potentiometer and Handle ON/OFF ---
  int potValue = analogRead(POT_PIN);
  
  if (potValue < POT_OFF_THRESHOLD) {
    // Pot is in the "OFF" zone (first 5%)
    if (motorWasEnabled) {
      // Motor was on, so transition to OFF state
      Serial.println("Pot turned to OFF. Disabling motor.");
      digitalWrite(EN_PIN, HIGH); // Disable driver (Power Saving)
      currentState = OFF;
      motorWasEnabled = false;
      stepper.stop(); // Tell AccelStepper to stop immediately
      stepper.setCurrentPosition(0); // Reset position for next start
    }
    // Stay in OFF state
    return; // Skip the rest of the loop to save power
    
  } else {
    // Pot is in the "ON" zone (95% of range)
    if (!motorWasEnabled) {
      // Motor was OFF, so turn it ON and start the cycle
      Serial.println("Pot turned ON. Enabling motor and starting cycle (5 turns right).");
      digitalWrite(EN_PIN, LOW); // Enable driver
      currentState = TURNING_RIGHT;
      motorWasEnabled = true;
      stepper.setCurrentPosition(0); // Start from 0
      stepper.moveTo(STEPS_FOR_ROTATION); // Set first target
      Serial.println("Starting first move: 5 turns right.");
    }

    // --- 2. Update Speed in Real-Time ---
    // Use the custom fmap() for precise floating point speed calculation
    float newSpeed = fmap((float)potValue, (float)POT_OFF_THRESHOLD, (float)POT_MAX_VAL, MIN_SPEED_SPS, MAX_SPEED_SPS);
    
    // Apply new speed and FIXED acceleration for real-time control
    stepper.setMaxSpeed(newSpeed);
    // Acceleration is kept fixed (ACCEL_VALUE) to ensure smooth, responsive start/stop
    stepper.setAcceleration(ACCEL_VALUE); 
  }

  // --- 3. Run State Machine (only if not OFF) ---
  switch (currentState) {
    
    case TURNING_RIGHT:
      // If the motor has reached its target position
      if (stepper.distanceToGo() == 0) {
        Serial.println("Right turns complete. Resting for 30s (Driver Disabled).");
        digitalWrite(EN_PIN, HIGH); // Disable driver for power saving during rest
        lastRestTime = millis();    // Start rest timer
        currentState = RESTING_AFTER_RIGHT;
      }
      break;
      
    case RESTING_AFTER_RIGHT:
      // Check if 30 seconds have passed
      if (millis() - lastRestTime >= REST_PERIOD) {
        Serial.println("Rest complete. Starting 5 turns left.");
        digitalWrite(EN_PIN, LOW); // Re-enable driver
        // New target is 5 turns in the opposite direction
        stepper.moveTo(stepper.currentPosition() - STEPS_FOR_ROTATION);
        currentState = TURNING_LEFT;
      }
      break;
      
    case TURNING_LEFT:
      // If the motor has reached its target position
      if (stepper.distanceToGo() == 0) {
        Serial.println("Left turns complete. Resting for 30s (Driver Disabled).");
        digitalWrite(EN_PIN, HIGH); // Disable driver for power saving during rest
        lastRestTime = millis();    // Start rest timer
        currentState = RESTING_AFTER_LEFT;
      }
      break;
      
    case RESTING_AFTER_LEFT:
      // Check if 30 seconds have passed
      if (millis() - lastRestTime >= REST_PERIOD) {
        Serial.println("Rest complete. Starting 5 turns right.");
        digitalWrite(EN_PIN, LOW); // Re-enable driver
        // New target is 5 turns in the original direction
        stepper.moveTo(stepper.currentPosition() + STEPS_FOR_ROTATION);
        currentState = TURNING_RIGHT;
      }
      break;

    case OFF:
      // Handled by the pot check at the top. This case only exists for completeness.
      break;
  }

  // --- 4. Run the Stepper ---
  // This is what generates the step pulses and handles acceleration/deceleration.
  // It MUST be called very frequently.
  stepper.run();
}
