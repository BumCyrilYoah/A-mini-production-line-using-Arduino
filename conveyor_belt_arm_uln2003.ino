/*
  Conveyor Belt Sorting Arm — ULN2003 + 28BYJ-48 version
  --------------------------------------------------------
  - servoBase: rotates the arm's base left/right (0 <-> 45 degrees)
  - servoArm:  sweeps the arm up/down (0 <-> 45 degrees)
  - 28BYJ-48 stepper (via ULN2003 driver board): turns continuously,
    non-stop, independent of the servo cycle
  - Red LED: blinks continuously while the system is operating

  IMPORTANT: The ULN2003 board does NOT take STEP/DIR pulses like an
  A4988/DRV8825 does. Instead the Arduino has to output the 4-phase
  coil sequence itself on IN1-IN4. This sketch uses the AccelStepper
  library in FULL4WIRE mode to do that, and to spin the motor
  continuously without blocking the servos or the LED.

  Install "AccelStepper" via Arduino IDE: Tools > Manage Libraries.

  Sequence (repeats forever):
    1. Base moves  0 -> 45   (turns right)
    2. Arm  moves  0 -> 45   (sweeps up/out)
    3. Base moves 45 ->  0   (returns)
    4. Arm  moves 45 ->  0   (returns)
*/

#include <Servo.h>
#include <AccelStepper.h>

// ------------------- Pin assignments -------------------
const uint8_t PIN_SERVO_BASE = 9;
const uint8_t PIN_SERVO_ARM  = 10;

// ULN2003 board: IN1, IN2, IN3, IN4
const uint8_t PIN_STEPPER_IN1 = 2;
const uint8_t PIN_STEPPER_IN2 = 3;
const uint8_t PIN_STEPPER_IN3 = 4;
const uint8_t PIN_STEPPER_IN4 = 5;

const uint8_t PIN_LED_RED = 13;

// ------------------- Servo motion settings -------------------
const int ANGLE_MIN = 0;
const int ANGLE_MAX = 45;
const int SERVO_STEP_DEG = 1;
const unsigned long SERVO_STEP_INTERVAL_MS = 6;

Servo servoBase;
Servo servoArm;

int baseAngle = ANGLE_MIN;
int armAngle  = ANGLE_MIN;

unsigned long lastServoStepTime = 0;

enum SequenceState {
  BASE_TO_45,
  ARM_TO_45,
  BASE_TO_0,
  ARM_TO_0
};
SequenceState seqState = BASE_TO_45;

// ------------------- Stepper motor settings -------------------
// AccelStepper handles the 4-phase ULN2003 sequence for us.
// IMPORTANT pin order for AccelStepper's FULL4WIRE mode is IN1, IN3, IN2, IN4
// (not IN1, IN2, IN3, IN4) — this matches the 28BYJ-48 coil pairing.
AccelStepper stepper(AccelStepper::FULL4WIRE,
                      PIN_STEPPER_IN1, PIN_STEPPER_IN3,
                      PIN_STEPPER_IN2, PIN_STEPPER_IN4);

const float STEPPER_SPEED = 500.0; // steps/sec — raise or lower to change spin speed

// ------------------- LED blink settings -------------------
const unsigned long LED_BLINK_INTERVAL_MS = 250;
unsigned long lastLedToggleTime = 0;
bool ledState = false;

// =========================================================
void setup() {
  servoBase.attach(PIN_SERVO_BASE);
  servoArm.attach(PIN_SERVO_ARM);
  servoBase.write(baseAngle);
  servoArm.write(armAngle);

  stepper.setMaxSpeed(1000.0);
  stepper.setSpeed(STEPPER_SPEED); // continuous rotation speed

  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_LED_RED, LOW);
}

// =========================================================
void loop() {
  stepper.runSpeed();   // must be called as often as possible — keeps the stepper spinning smoothly
  blinkLed();
  runServoSequence();
}

// ---------------------------------------------------------
void blinkLed() {
  unsigned long now = millis();
  if (now - lastLedToggleTime >= LED_BLINK_INTERVAL_MS) {
    lastLedToggleTime = now;
    ledState = !ledState;
    digitalWrite(PIN_LED_RED, ledState ? HIGH : LOW);
  }
}

// ---------------------------------------------------------
void runServoSequence() {
  unsigned long now = millis();
  if (now - lastServoStepTime < SERVO_STEP_INTERVAL_MS) {
    return;
  }
  lastServoStepTime = now;

  switch (seqState) {

    case BASE_TO_45:
      baseAngle += SERVO_STEP_DEG;
      if (baseAngle >= ANGLE_MAX) {
        baseAngle = ANGLE_MAX;
        seqState = ARM_TO_45;
      }
      servoBase.write(baseAngle);
      break;

    case ARM_TO_45:
      armAngle += SERVO_STEP_DEG;
      if (armAngle >= ANGLE_MAX) {
        armAngle = ANGLE_MAX;
        seqState = BASE_TO_0;
      }
      servoArm.write(armAngle);
      break;

    case BASE_TO_0:
      baseAngle -= SERVO_STEP_DEG;
      if (baseAngle <= ANGLE_MIN) {
        baseAngle = ANGLE_MIN;
        seqState = ARM_TO_0;
      }
      servoBase.write(baseAngle);
      break;

    case ARM_TO_0:
      armAngle -= SERVO_STEP_DEG;
      if (armAngle <= ANGLE_MIN) {
        armAngle = ANGLE_MIN;
        seqState = BASE_TO_45;
      }
      servoArm.write(armAngle);
      break;
  }
}
