/*
  Wired_Car_Controller_Calibrated.ino

  This sketch controls a car with a directly connected joystick and has been
  modified to use the car's physical dimensions for more accurate autonomous movements.
  It reads the joystick (A0, A1) and its switch (D2) to control the motors.

  Pressing the joystick cycles through 4 modes:
  - Mode 0: Manual joystick control.
  - Mode 1: Drive in a continuous circle.
  - Mode 2: Drive the perimeter of a rectangle.
  - Mode 3: Perform a pre-programmed parallel park maneuver.
*/

// =================================================================
// --- Car & Motor Configuration ---
// =================================================================

// --- Motor Driver Pins ---
// These pin mappings assume a dual H-bridge driver (e.g., L298N/L9110) with
// enable (PWM) and two direction lines per motor.
#define enA 9  // PWM Speed control for Motor A (Left)
#define in1 4  // Direction control 1 for Motor A
#define in2 5  // Direction control 2 for Motor A
#define enB 10 // PWM Speed control for Motor B (Right)
#define in3 6  // Direction control 1 for Motor B
#define in4 7  // Direction control 2 for Motor B
#define LED_PIN 13 // Built-in LED for visual feedback (mode flashes, diagnostics)

// --- Joystick Input Pins ---
// Typical 2-axis analog joystick with a pushbutton.
#define JOYSTICK_X_PIN A0
#define JOYSTICK_Y_PIN A1
#define JOYSTICK_SWITCH_PIN 2  // Uses INPUT_PULLUP; pressed == LOW

// --- Car Physical Dimensions ---
// Used to derive time delays for turns and distances (approximate calibration).
const float CAR_WIDTH_MM = 140.0;
const float CAR_LENGTH_MM = 191.44;

// =================================================================
// !!!! IMPORTANT CALIBRATION !!!!
// =================================================================
// Speeds are given as PWM values (0–255). Calibrate to your platform.
const int FWD_SPEED = 90;
const int MAX_FWD_SPEED = 90;
const int MAX_TURN_SPEED = 90;
const int TURN_SPEED = 90;

// Delay for approximately 1 meter of straight travel at FWD_SPEED (ms).
const int DELAY_FOR_ONE_METER = 2220;

// Approx linear speed at TURN_SPEED (mm/s) — used to convert distance->time.
const float MM_PER_SEC_AT_TURN_SPEED = 125.0;

// Circle mode parameters
const float TURN_RADIUS = 2.0;     // meters (outer path radius used in circle mode)
const float TRACK_WIDTH = 0.140;   // meters between wheels (used to ratio inner/outer wheel)
const float HALF_SPEED = 0.75;     // relative speed scaling
const float TURN_RATIO_SCALAR = 1.0; // safety scalar for inner wheel ratio (>= 1)
const float circle_time_adjust = 0.9; // tweak to better match real-world loop time

// Straight driving compensation between left/right wheels.
// >1 biases Motor A slightly higher; <1 would bias B.
const float straight_drive_ratio = 1.05; // ~5% more power to right or left depending how applied

// --- Auto-calculated Delays ---
// These offsets empirically scale the theoretical arc length to what the robot does in practice.
const float turn_delay_offset = 0.72;
const float turn_delay_offset_45 = 0.6;

// Arc lengths for 90° and 45° turns based on car width (approx pivot/ICC behavior).
const float DISTANCE_FOR_90_DEG_TURN_MM = turn_delay_offset * (PI * CAR_WIDTH_MM) / 4.0;
const float DISTANCE_FOR_45_DEG_TURN_MM = turn_delay_offset_45 * (PI * CAR_WIDTH_MM) / 8.0;

// Convert those distances to time delays (ms) using the calibrated turning speed.
const unsigned int DELAY_FOR_90_DEG_TURN = (unsigned int)((DISTANCE_FOR_90_DEG_TURN_MM / MM_PER_SEC_AT_TURN_SPEED) * 1000.0);
const unsigned int DELAY_FOR_45_DEG_TURN = (unsigned int)((DISTANCE_FOR_45_DEG_TURN_MM / MM_PER_SEC_AT_TURN_SPEED) * 1000.0);

// --- Other Constants ---
// (Kept for reference if you want to switch to geometry-based circle timing.)
// const float circleRadius = 2;
// const float CIRCLE_TURN_RATIO = (circleRadius/(circleRadius-(CAR_WIDTH_MM/1000)));

// --- State Management Variables ---
int currentMode = 0;       // 0=manual, 1=circle, 2=rectangle, 3=parallel park, 4=straight (internal)
bool isTaskRunning = false; // not currently used to gate tasks

// --- Button Debouncing Variables ---
// Variables for an earlier debouncing approach (some are unused after refactor).
int buttonState;
int lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
unsigned long debounceDelay = 50;

// Forward declaration of the test function
void testMotors();

void setup() {
  // Configure motor, LED, and input pins.
  pinMode(enA, OUTPUT);
  pinMode(enB, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(JOYSTICK_SWITCH_PIN, INPUT_PULLUP); // Button: HIGH=not pressed, LOW=pressed
  
  stopMotors();   // Ensure motors are stopped on boot
  // testMotors(); // Optional motor sanity check on startup
  Serial.begin(9600);
}

void loop() {
  // Read joystick axes continuously for manual mode.
  int xAxis = analogRead(JOYSTICK_X_PIN);
  int yAxis = analogRead(JOYSTICK_Y_PIN);

  // Poll the joystick button and set currentMode to the number of clicks (0–4).
  handleButtonPress();

  // Mode 0: live manual control (tank mix of throttle/steer).
  if (currentMode == 0) {
    // Debug prints can be re-enabled if needed:
    // Serial.print(xAxis); Serial.print(","); Serial.println(yAxis);
    manualControl(xAxis, yAxis);
  } else {
    // Non-zero modes run once, then return to manual mode.
    switch (currentMode) {
      case 1:
        flashLed(1);                 // Visual cue: 1 flash
        delay(100);
        runCircleMode(TURN_RADIUS, TRACK_WIDTH, HALF_SPEED * circle_time_adjust);
        stopMotors();
        break;
      case 2:
        flashLed(2);
        delay(100);
        runRectangleMode(1.0, 0.5);  // Perimeter: 1.0m by 0.5m rectangle
        stopMotors();
        break;
      case 3:
        flashLed(3);
        delay(100);
        runParallelParkMode();       // Pre-scripted 3-point style park
        stopMotors();
        break;
      case 4:
        flashLed(4);
        delay(100);
        runStraight();               // Short straight run (calibration/demo)
        stopMotors();
        break;
    }
    currentMode = 0; // Return to manual control after any autonomous action
  }
}

void handleButtonPress() {
  // Interprets clustered button presses (LOW level) within a time window as a "click count".
  // Example: 2 quick presses -> mode 2. Idle/no press -> mode 0.
  int timeLimit = 1500;        // Max time window (ms) to collect multiple clicks
  int debounceTime = 50;       // Basic debounce delay (ms)
  int reading = 0;
  unsigned long startDebounceTime = millis();
  unsigned long lastDebounceTime = startDebounceTime;
  unsigned long currentTime = startDebounceTime;
  bool debounceOpen = false;   // (unused) left from prior version
  int totalClicks = 0;
  int lastState = 1;           // 1=HIGH (not pressed), 0=LOW (pressed) due to INPUT_PULLUP

  while (true) {
    currentTime = millis();
    if ((currentTime - startDebounceTime) > timeLimit) {
      // Time window closed
      break;
    }

    reading = digitalRead(JOYSTICK_SWITCH_PIN);

    // If we haven't detected any click and the button is still unpressed, exit early.
    if ((reading == 1) && (totalClicks == 0)){
      break;
    } 
    // Edge detect: HIGH -> LOW transition counts as one click.
    else if ((reading == 0) && (lastState == 1)){
      totalClicks++;
      lastState = 0;
      delay(debounceTime); // crude debounce to avoid bouncing
    }

    lastState = reading;

    // Limit modes to 4 clicks max (we only implement up to mode 4).
    if (totalClicks >= 4) {
      break;
    }
  }

  currentMode = totalClicks;  // 0..4 based on number of presses caught in the window
  // lastButtonState = reading; // kept from earlier debounce logic
}

// ===================================
// --- Core Movement Functions ---
// ===================================

void move(int speedA, int speedB, bool dirA, bool dirB) {
  // Sends direction and PWM to both motors.
  // NOTE: The HIGH/LOW mapping below is intentionally swapped to match the actual wiring,
  // so 'dirX == true' still conceptually means "forward" in this codebase.
  digitalWrite(in1, dirA ? LOW : HIGH); // Motor A direction pin 1
  digitalWrite(in2, dirA ? HIGH : LOW); // Motor A direction pin 2
  digitalWrite(in3, dirB ? LOW : HIGH); // Motor B direction pin 1
  digitalWrite(in4, dirB ? HIGH : LOW); // Motor B direction pin 2
  analogWrite(enA, speedA);             // Motor A speed (0–255)
  analogWrite(enB, speedB);             // Motor B speed (0–255)
}

void stopMotors() {
  // Convenience: set both motors to zero speed, arbitrary forward dir flags.
  move(0, 0, true, true);
}

// ===================================
// --- Autonomous Mode Functions ---
// ===================================

void runCircleMode(float circle_radius, float track_width, float full_speed) {
  // Drives a circle by setting inner wheel slower than outer.
  // inside_ratio scales inner wheel based on desired radius and track width.
  float inside_ratio = (circle_radius - track_width) / (circle_radius);
  //Scales speed of left motor to TURN_SPEED on right motor, false = forward left, true = forward right
  move(int((1.0 / TURN_RATIO_SCALAR) * inside_ratio * TURN_SPEED), TURN_SPEED, false, true);
  // Duration approximated as circumference / (linear speed scaling).
  delay(int(3.14 * circle_radius * 2 * 1000 / full_speed));
}

void runRectangleMode(float x_meters, float y_meters) {
  // Drives a rectangle path: forward x, 90° turn, forward y, 90° turn (twice).
  for (int i = 0; i < 2; i++) {
    // Straight segment along X, using small left/right bias compensation to match speed
    move(straight_drive_ratio * FWD_SPEED, FWD_SPEED / straight_drive_ratio, false, true);
    //Delay for time required for desired distance, x_meters
    delay(x_meters * DELAY_FOR_ONE_METER);

    // 90° pivot/turn on one wheel
    move(TURN_SPEED, 0, true, false);
    delay(DELAY_FOR_90_DEG_TURN);

    // Straight segment along Y
    move(straight_drive_ratio * FWD_SPEED, FWD_SPEED / straight_drive_ratio, false, true);
    delay(y_meters * DELAY_FOR_ONE_METER);

    // 90° pivot/turn on one wheel
    move(TURN_SPEED, 0, true, false);
    delay(DELAY_FOR_90_DEG_TURN);
  }
}

void runParallelParkMode() {
  // This sequence performs a classic 3-point maneuver for parallel parking.
  // It assumes the car starts parallel to the parking space.
  // Durations are calculated based on the car's dimensions and calibrated speeds.

  // Estimate reverse time for ~70% of the car length (empirical scaling).
  unsigned int reverse_duration_ms = (unsigned int)((CAR_LENGTH_MM * 0.7 / 1000.0) * DELAY_FOR_ONE_METER);

  // --- Maneuver Start ---

  // Step 1: Pull forward slightly to align past the parking gap.
  move(FWD_SPEED, FWD_SPEED, false, true);
  delay(500);

  // Step 2: Back in at ~45°, swinging the tail to the right.
  // Left wheel reverses (A), right wheel forward (B).
  move(0, TURN_SPEED, true, false);
  delay(DELAY_FOR_45_DEG_TURN);

  // Step 3: Reverse straight to tuck the rear into the space.
  move(FWD_SPEED, FWD_SPEED, true, false);
  delay(reverse_duration_ms);

  // Small additional pivot (right) to align before final straighten.
  move(TURN_SPEED, 0, true, false);
  delay(DELAY_FOR_45_DEG_TURN);

  // Step 4: (Optionally) counter-rotate 45° left to fully straighten.
  // Disabled by default; uncomment to add an explicit straighten step.
  // move(0, TURN_SPEED, false, true);
  // delay(DELAY_FOR_45_DEG_TURN);

  // Step 5: Small forward nudge to center within the space.
  move(FWD_SPEED, FWD_SPEED, false, true);
  delay(200);

  // --- Maneuver Complete ---
  stopMotors(); // Final stop
}

void runStraight(){
  // Simple straight run for a fixed time (useful for quick calibration checks).
  move(straight_drive_ratio * FWD_SPEED, FWD_SPEED / straight_drive_ratio, false, true);
  delay(1000);
  stopMotors();
}

// ===================================
// --- Helper & Manual Functions ---
// ===================================

void testMotors() {
  // Quick diagnostic: blink LED, then spin each motor independently.
  for (int i=0; i<3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(100); digitalWrite(LED_PIN, LOW); delay(100);
  }
  delay(500);

  flashLed(1);                  // Indicate Motor A test
  move(FWD_SPEED, 0, true, true);
  delay(1000);
  stopMotors();
  delay(500);

  flashLed(2);                  // Indicate Motor B test
  move(0, FWD_SPEED, true, true);
  delay(1000);
  stopMotors();
  delay(500);
}

void flashLed(int flashes) {
  // Visual feedback: blink N times with short intervals.
  for (int i = 0; i < flashes; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(150);
    digitalWrite(LED_PIN, LOW);
    delay(150);
  }
}

// --- **** REFACTORED AND FIXED manualControl FUNCTION **** ---
void manualControl(int xAxis, int yAxis) {
  // Convert joystick X/Y to signed throttle (forward/back) and steer (left/right).
  // Deadband around ~[470..550] prevents jitter when joystick is near center.

  // Throttle: negative = reverse, positive = forward (sign handled later)
  int throttle = 0;
  if (yAxis < 470) {
    throttle = map(yAxis, 470, 0, 0, MAX_FWD_SPEED);       // push up => forward
  } else if (yAxis > 550) {
    throttle = map(yAxis, 550, 1023, 0, -MAX_FWD_SPEED);   // pull down => reverse (negative)
  }

  // Steer: negative = left, positive = right
  int steer = 0;
  if (xAxis < 470) {
    steer = map(xAxis, 470, 0, 0, -MAX_TURN_SPEED);        // left
  } else if (xAxis > 550) {
    steer = map(xAxis, 550, 1023, 0, MAX_TURN_SPEED);      // right
  }

  // Differential mix: left = throttle + steer, right = throttle - steer
  int motorSpeedA = straight_drive_ratio * (throttle + steer);  // Left motor bias applied
  int motorSpeedB = straight_drive_ratio * (throttle - steer);  // Right motor bias applied

  // Clamp to valid PWM range (with room for negative values pre-direction extraction).
  motorSpeedA = constrain(motorSpeedA, -255, 255);
  motorSpeedB = constrain(motorSpeedB, -255, 255);

  // Determine forward/reverse direction per motor from sign.
  // In this codebase, dir==true means "forward" semantics (see move()).
  bool dirA = (motorSpeedA <= 0); // <=0 -> true (forward mapping per wiring)
  bool dirB = (motorSpeedB <= 0);

  // PWM must be non-negative — take magnitude for speed.
  int speedA = abs(motorSpeedA);
  int speedB = abs(motorSpeedB);

  // Send the final command to the motors.
  move(speedA, speedB, dirA, dirB);
}
