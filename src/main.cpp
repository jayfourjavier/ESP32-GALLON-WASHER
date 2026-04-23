#include <Arduino.h>
#include <FastAccelStepper.h>

// ===================== PINS =====================
#define CHLORINE_PUMP_PWM_PIN 13
#define ROTOR_PWM_PIN 14

#define STEPPER_ENA_PIN 21
#define STEPPER_DIR_PIN 19
#define STEPPER_PUL_PIN 18

#define EMERGENCY_STOP_PIN 25
#define OPEN_BUTTON_PIN 26
#define START_BUTTON_PIN 27

#define STEPPER_HOME_LIMIT_SWITCH_PIN 33
#define WATER_PUMP_RELAY_PIN 4

#define ROTOR_SPEED_PERCENT 50          // 0-100
#define CHLORINE_PUMP_SPEED_PERCENT 100 // 0-100

// ===================== STEPPER =====================
FastAccelStepperEngine engine;
FastAccelStepper *stepper;

const int Channel_15 = 15;
const int Channel_14 = 14;
const int freq = 1000;
const int res = 8;

// ===================== CONFIG =====================
#define MICROSTEP 4
const int TEST_STEPS = 25500 * MICROSTEP;

#define MOVING_UP_SPEED 1900 * MICROSTEP
#define MOVING_UP_ACCEL 500 * MICROSTEP

#define MOVING_DOWN_SPEED 1900 * MICROSTEP
#define MOVING_DOWN_ACCEL 500 * MICROSTEP

// ===================== STATES =====================
bool isStepperHome = false;
bool isPumpOn = false;
bool isChlorinePumpOn = false;
bool isRotorOn = false;

bool moveLocked = false;

enum MoveState
{
  IDLE,
  MOVING_UP,
  MOVING_DOWN
};

MoveState moveState = IDLE;

// ===================== INTERRUPT FLAGS =====================
volatile bool startPressedFlag = false;
volatile bool stopPressedFlag = false;
volatile bool openPressedFlag = false;
volatile bool homeTriggeredFlag = false;

// ===================== ISR =====================
void IRAM_ATTR isrStart()
{
  startPressedFlag = true;
}

void IRAM_ATTR isrStop()
{
  stopPressedFlag = true;
}

void IRAM_ATTR isrOpen()
{
  openPressedFlag = true;
}

void IRAM_ATTR isrHome()
{
  homeTriggeredFlag = true;
}

// ===================== RELAY PUMP =====================
void turnOnWaterPump()
{
  if (isPumpOn)
    return;
  digitalWrite(WATER_PUMP_RELAY_PIN, HIGH);
  Serial.println("WATER PUMP ON");
  isPumpOn = true;
}

void turnOffWaterPump()
{
  if (!isPumpOn)
    return;
  digitalWrite(WATER_PUMP_RELAY_PIN, LOW);
  Serial.println("WATER PUMP OFF");
  isPumpOn = false;
}

// ===================== STEPPER CONTROL =====================

void startMoveUp()
{
  if (moveLocked)
    return;

  moveLocked = true;

  stepper->setSpeedInHz(MOVING_UP_SPEED);
  stepper->setAcceleration(MOVING_UP_ACCEL);
  stepper->move(TEST_STEPS);

  moveState = MOVING_UP;
  Serial.println("STARTED MOVING UP");
}

void startMoveDown()
{
  stepper->setSpeedInHz(MOVING_DOWN_SPEED);
  stepper->setAcceleration(MOVING_DOWN_ACCEL);
  stepper->move(-TEST_STEPS);

  moveState = MOVING_DOWN;
  Serial.println("STARTED MOVING DOWN");
}

// ===================== HOMING =====================

void turnOnChlorinePump()
{
  if (isChlorinePumpOn)
    return;

  int duty = map(CHLORINE_PUMP_SPEED_PERCENT, 0, 100, 0, 255);
  ledcWrite(Channel_15, duty);
  isChlorinePumpOn = true;
  Serial.println("CHLORINE PUMP ON");
}

void turnOffChlorinePump()
{
  if (!isChlorinePumpOn)
    return;

  ledcWrite(Channel_15, 0);
  isChlorinePumpOn = false;
  Serial.println("CHLORINE PUMP OFF");
}

void turnOnRotor()
{
  if (isRotorOn)
    return;

  int duty = map(ROTOR_SPEED_PERCENT, 0, 100, 0, 255);
  ledcWrite(Channel_14, duty);
  isRotorOn = true;

  Serial.println("ROTOR ON");
}

void turnOffRotor()
{
  if (!isRotorOn)
    return;

  ledcWrite(Channel_14, 0);
  isRotorOn = false;
  Serial.println("ROTOR OFF");
}

void emergencyStop()
{
  Serial.println("EMERGENCY STOP");

  stepper->forceStop();
  turnOffWaterPump();
  turnOffChlorinePump();
  turnOffRotor();

  moveState = IDLE;
}

void homeMotor()
{
  Serial.println("HOMING...");

  stepper->setSpeedInHz(1000 * MICROSTEP);
  stepper->setAcceleration(200 * MICROSTEP);

  stepper->runBackward();

  while (digitalRead(STEPPER_HOME_LIMIT_SWITCH_PIN) == HIGH)
  {
    // still moving until switch is pressed

    // allow emergency stop during homing
    if (stopPressedFlag)
    {
      stopPressedFlag = false;
      emergencyStop();
      return;
    }
  }

  stepper->forceStop();
  stepper->setCurrentPosition(0);

  isStepperHome = true;
  Serial.println("HOMING DONE");

  moveState = IDLE;
}

// ===================== SETUP =====================
void setup()
{
  Serial.begin(115200);

  pinMode(STEPPER_HOME_LIMIT_SWITCH_PIN, INPUT_PULLUP);
  pinMode(WATER_PUMP_RELAY_PIN, OUTPUT);

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);
  pinMode(EMERGENCY_STOP_PIN, INPUT_PULLUP);
  pinMode(OPEN_BUTTON_PIN, INPUT_PULLUP);

  digitalWrite(WATER_PUMP_RELAY_PIN, LOW);

  // ===================== INTERRUPTS =====================
  attachInterrupt(digitalPinToInterrupt(START_BUTTON_PIN), isrStart, FALLING);
  attachInterrupt(digitalPinToInterrupt(EMERGENCY_STOP_PIN), isrStop, FALLING);
  attachInterrupt(digitalPinToInterrupt(OPEN_BUTTON_PIN), isrOpen, FALLING);
  attachInterrupt(digitalPinToInterrupt(STEPPER_HOME_LIMIT_SWITCH_PIN), isrHome, FALLING);

  ledcSetup(Channel_15, freq, res);
  ledcSetup(Channel_14, freq, res);
  ledcAttachPin(CHLORINE_PUMP_PWM_PIN, Channel_15);
  ledcAttachPin(ROTOR_PWM_PIN, Channel_14);

  engine.init();
  stepper = engine.stepperConnectToPin(STEPPER_PUL_PIN);

  if (stepper)
  {
    stepper->setDirectionPin(STEPPER_DIR_PIN);
    stepper->setEnablePin(STEPPER_ENA_PIN);
    stepper->setAutoEnable(true);
  }

  homeMotor();

  stepper->setSpeedInHz(1666);
  stepper->setAcceleration(500);
}

// ===================== LOOP =====================
void loop()
{
  if (digitalRead(EMERGENCY_STOP_PIN) == LOW)
  {
    return;
  }
  //   // ===================== IDLE =====================
  if (moveState == IDLE)
  {
    if (digitalRead(START_BUTTON_PIN) == 0)
    {
      startPressedFlag = false;
      Serial.println("PROCESS STARTED");

      turnOnRotor();
      delay(1000);
      turnOnWaterPump();
      delay(500);
      turnOnChlorinePump();
      delay(500);

      startMoveUp();

      moveState = MOVING_UP;
    }

    if (openPressedFlag && !stepper->isRunning())
    {
      openPressedFlag = false;
      homeMotor();
    }
  }
  if (moveState == MOVING_UP && !stepper->isRunning())
  {
    Serial.println("REACHED TOP");

    turnOffChlorinePump();
    startMoveDown();
    moveState = MOVING_DOWN;
  }

  // if (moveState == MOVING_DOWN && !stepper->isRunning())
  // {
  //   Serial.println("REACHED BOT");

  //   // delay(2000);

  //   turnOffRotor();
  //   turnOffWaterPump();

  //   // moveState = IDLE;
  // }

  if (moveState == MOVING_DOWN && !stepper->isRunning())
  {
    Serial.println("REACHED BOT");

    // Wait 2 seconds before turning off (as per your requirement)
    delay(2000);

    // Turn off rotor and water pump
    turnOffRotor();
    turnOffWaterPump();

    moveLocked = false; // Unlock movement for next cycle

    if (digitalRead(STEPPER_HOME_LIMIT_SWITCH_PIN) == 0)
    {
      isStepperHome = true; // Stepper is at home position
    }
    else
    {
      homeMotor();
    }

    // CRITICAL: Reset all state variables for next cycle
    moveState = IDLE; // Return to idle state

    // Clear any pending flags
    startPressedFlag = false;
    openPressedFlag = false;
    stopPressedFlag = false;

    Serial.println("PROCESS COMPLETE - READY FOR NEXT CYCLE");
    Serial.println("=========================================");
  }
}