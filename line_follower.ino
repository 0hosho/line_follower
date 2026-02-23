#include <Arduino.h>
#include "TRSensors.h"

#define RIGHT_MOTOR_IN1 A1
#define RIGHT_MOTOR_IN2 A0
#define RIGHT_MOTOR_ENABLE 5

#define LEFT_MOTOR_IN1 A3
#define LEFT_MOTOR_IN2 A2
#define LEFT_MOTOR_ENABLE 6

static const uint8_t  NUM_SENSORS = 5;
static const uint32_t PID_PERIOD  = 20000;
static int16_t BASE_SPEED  = 185;

static float KP = 0.18f;
static float KI = 0.003f;
static float KD = 1.0f;

static const uint32_t UPDATE_TIME_MS = 150;
static uint32_t lastUpdate = 0;

static int8_t LEFT_TRIM  = 0;
static int8_t RIGHT_TRIM = 0;

TRSensors trs;
uint16_t sensorValues[NUM_SENSORS];
int16_t lastError = 0;
int32_t integral = 0;

class Motor {
  private:
    uint8_t pinFwd, pinRev, pinPWM;
  public:
    Motor(uint8_t f, uint8_t r, uint8_t p);
    void init();
    void set_speed(int speed);
    void set_direction(bool forward);
    void stop();
};
Motor::Motor(uint8_t f, uint8_t r, uint8_t p) : pinFwd(f), pinRev(r), pinPWM(p) {}
void Motor::init() {
  pinMode(pinFwd, OUTPUT); pinMode(pinRev, OUTPUT); pinMode(pinPWM, OUTPUT); stop();
}
void Motor::set_direction(bool forward) {
  digitalWrite(pinFwd, forward ? HIGH : LOW);
  digitalWrite(pinRev, forward ? LOW  : HIGH);
}
void Motor::set_speed(int speed) {
  analogWrite(pinPWM, constrain(speed, 0, 255));
}
void Motor::stop() { set_direction(true); set_speed(0); }

Motor leftMotor (LEFT_MOTOR_IN1,  LEFT_MOTOR_IN2,  LEFT_MOTOR_ENABLE);
Motor rightMotor(RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, RIGHT_MOTOR_ENABLE);

void PID() {
  uint16_t position = trs.readLine(sensorValues);
  int16_t error;

  bool offLine = (position == 500 || position == 3500);

  if (offLine) {
    int16_t lSpeed, rSpeed;

    if (lastError < 500) {
      lSpeed = 0;
      rSpeed = BASE_SPEED;
    } else if (lastError > 3500) {
      rSpeed = 0;
      lSpeed = BASE_SPEED;
    } else {
      lSpeed = BASE_SPEED;
      rSpeed = BASE_SPEED;
    }

    lSpeed += LEFT_TRIM;
    rSpeed += RIGHT_TRIM;

    lSpeed = constrain(lSpeed, -255, 255);
    rSpeed = constrain(rSpeed, -255, 255);

    leftMotor.set_direction (lSpeed >= 0);  leftMotor.set_speed (abs(lSpeed));
    rightMotor.set_direction(rSpeed >= 0);  rightMotor.set_speed(abs(rSpeed));
    return;
  }

  error = (int16_t)position - 2000;
  
  if (abs(error) < 75) {
    error = 0;
  }

  integral += error;
  integral = constrain(integral, -200, 200);

  int16_t derivative = error - lastError;
  lastError = error;

  int16_t pid = KP * error + KI * integral + KD * derivative;
  pid = constrain(pid, -120, 120);

  int16_t lSpeed = BASE_SPEED + pid;
  int16_t rSpeed = BASE_SPEED - pid;

  lSpeed += LEFT_TRIM;
  rSpeed += RIGHT_TRIM;

  lSpeed = constrain(lSpeed, -255, 255);
  rSpeed = constrain(rSpeed, -255, 255);

  leftMotor.set_direction (lSpeed >= 0);  leftMotor.set_speed (abs(lSpeed));
  rightMotor.set_direction(rSpeed >= 0);  rightMotor.set_speed(abs(rSpeed));
}


void process_serial() {
  static String cmd;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      cmd.trim();
      if (cmd == "STOP")      { leftMotor.stop(); rightMotor.stop(); }
      else if (cmd == "GO")   { BASE_SPEED = 150; }
      else if (cmd.startsWith("SPD")) { BASE_SPEED = cmd.substring(3).toInt(); }
      else if (cmd.startsWith("KP")) { KP = cmd.substring(2).toFloat(); }
      else if (cmd.startsWith("KI")) { KI = cmd.substring(2).toFloat(); }
      else if (cmd.startsWith("KD")) { KD = cmd.substring(2).toFloat(); }
      cmd = "";
    } else cmd += c;
  }
}

void setup() {
  Serial.begin(9600);
  leftMotor.init(); rightMotor.init();

  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println(F("Calibrating… wave bot over line"));
  for (uint8_t i = 0; i < 120; i++) {
    trs.calibrate();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(17);
  }
  Serial.println(F("Calibration done."));
}

void loop() {

  size_t current_time = millis(); 

  if (current_time - lastUpdate > UPDATE_TIME_MS) { 
    lastUpdate = current_time;
    trs.readCalibrated(sensorValues);
    PID();
  }

  process_serial(); 

  static uint32_t lastPID = micros();
  static uint32_t last10Hz = millis();

  if (micros() - lastPID >= PID_PERIOD) {
    lastPID += PID_PERIOD;
    trs.readCalibrated(sensorValues);
    PID();
  }

  if (millis() - last10Hz >= 100) {
    last10Hz += 100;
    process_serial();
  }
}