#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "motionbit.h"

// ================= PIN MAP =================
#define BTN_A 36
#define BTN_B 4
#define SENSOR_PIN 2

#define NEOPIXEL_PIN 13
#define NEOPIXEL_COUNT 25

// ================= NeoPixel =================
Adafruit_NeoPixel pixels(
    NEOPIXEL_COUNT,
    NEOPIXEL_PIN,
    NEO_GRB + NEO_KHZ800);

// ================= Timing =================
const unsigned long MOTOR_DURATION_MS = 5000;
const unsigned long SENSOR_READ_INTERVAL_MS = 200;
const uint8_t MOTOR_SPEED = 100;

// ================= Sensor Calibration =================
const int SENSOR_MIN_RAW = 0;
const int SENSOR_ZERO_RAW = 2590;
const int SENSOR_MAX_RAW = 4095;
const float SENSOR_MIN_MMHG = -60.0f;
const float SENSOR_MAX_MMHG = 60.0f;

// ================= State =================
bool motorRunning = false;
unsigned long motorStart = 0;
unsigned long lastSensorRead = 0;
String serialCommand = "";

int prevA;
int prevB;

// ================= Sensor Helper =================
float rawToMmHg(int raw)
{
  raw = constrain(raw, SENSOR_MIN_RAW, SENSOR_MAX_RAW);

  if (raw <= SENSOR_ZERO_RAW)
  {
    return (raw - SENSOR_ZERO_RAW) * ((0.0f - SENSOR_MIN_MMHG) / (SENSOR_ZERO_RAW - SENSOR_MIN_RAW));
  }

  return (raw - SENSOR_ZERO_RAW) * (SENSOR_MAX_MMHG / (SENSOR_MAX_RAW - SENSOR_ZERO_RAW));
}

void readSensor()
{
  if (millis() - lastSensorRead < SENSOR_READ_INTERVAL_MS)
  {
    return;
  }

  lastSensorRead = millis();

  int sensorRaw = analogRead(SENSOR_PIN);
  float pressureMmHg = rawToMmHg(sensorRaw);

  Serial.print("[SENSOR] raw=");
  Serial.print(sensorRaw);
  Serial.print(" pressure=");
  Serial.print(pressureMmHg, 2);
  Serial.println(" mmHg");
}

// ================= Pixel Helpers =================
void pixelOff()
{
  pixels.clear();
  pixels.show();
}

void pixelRed()
{
  pixels.clear();
  pixels.setPixelColor(0, pixels.Color(255, 0, 0));
  pixels.show();
}

void pixelBlue()
{
  pixels.clear();
  pixels.setPixelColor(0, pixels.Color(0, 0, 255));
  pixels.show();
}

// ================= Motor Actions =================
// ปล่อยลมออก: M2 + M3
void startExhaust()
{
  pixelRed();

  // M2 = channel 4/5
  // M3 = channel 2/3
  MotionBit.Motor.run(M2, ROTATE_B, MOTOR_SPEED);
  MotionBit.Motor.run(M3, ROTATE_B, MOTOR_SPEED);

  motorRunning = true;
  motorStart = millis();

  Serial.println("[ACTION] M2+M3 (RED / EXHAUST)");
}

// ดูดลมเข้า: M2 + M4
void startInflate()
{
  pixelBlue();

  // M2 = channel 4/5
  // M4 = channel 0/1
  MotionBit.Motor.run(M2, ROTATE_B, MOTOR_SPEED);
  MotionBit.Motor.run(M4, ROTATE_F, MOTOR_SPEED);

  motorRunning = true;
  motorStart = millis();

  Serial.println("[ACTION] M2+M4 (BLUE / INFLATE)");
}

void stopAll()
{
  MotionBit.Motor.brake(ALL_CH);
  pixelOff();
  motorRunning = false;
  Serial.println("[ACTION] STOP");
}

// ================= Serial Commands =================
void runSingleMotor(motionbit_motor_ch_t motor, motionbit_motor_dir_t dir, const char *label)
{
  stopAll();

  if (dir == ROTATE_F)
  {
    pixelBlue();
  }
  else
  {
    pixelRed();
  }

  MotionBit.Motor.run(motor, dir, MOTOR_SPEED);

  motorRunning = true;
  motorStart = millis();

  Serial.print("[ACTION] ");
  Serial.println(label);
}

void runRawPwmPair(uint8_t chA, uint8_t chB, bool forward, const char *label)
{
  stopAll();

  if (forward)
  {
    pixelBlue();
    MotionBit.PCA9685.set_pwm(chA, 4095);
    MotionBit.PCA9685.set_pwm(chB, 0);
  }
  else
  {
    pixelRed();
    MotionBit.PCA9685.set_pwm(chA, 0);
    MotionBit.PCA9685.set_pwm(chB, 4095);
  }

  motorRunning = true;
  motorStart = millis();

  Serial.print("[ACTION] RAW ");
  Serial.println(label);
}

void setRawPwmPair(uint8_t chA, uint8_t chB, bool forward)
{
  MotionBit.PCA9685.set_pwm(chA, forward ? 4095 : 0);
  MotionBit.PCA9685.set_pwm(chB, forward ? 0 : 4095);
}

void runTwoRawPairs(
    uint8_t chA1,
    uint8_t chB1,
    bool forward1,
    uint8_t chA2,
    uint8_t chB2,
    bool forward2,
    const char *label)
{
  stopAll();

  pixelBlue();

  setRawPwmPair(chA1, chB1, forward1);
  setRawPwmPair(chA2, chB2, forward2);

  motorRunning = true;
  motorStart = millis();

  Serial.print("[ACTION] PAIR ");
  Serial.println(label);
}

void runAllRawPairs(bool forward)
{
  stopAll();

  if (forward)
  {
    pixelBlue();
  }
  else
  {
    pixelRed();
  }

  // Only motor channels:
  // M4 = 0/1
  // M3 = 2/3
  // M2 = 4/5
  // M1 = 6/7
  for (uint8_t ch = 0; ch <= 6; ch += 2)
  {
    MotionBit.PCA9685.set_pwm(ch, forward ? 4095 : 0);
    MotionBit.PCA9685.set_pwm(ch + 1, forward ? 0 : 4095);
  }

  motorRunning = true;
  motorStart = millis();

  Serial.print("[ACTION] RAW ALL MOTOR ");
  Serial.println(forward ? "FORWARD" : "BACKWARD");
}

void runM2M3()
{
  if (motorRunning)
  {
    stopAll();
    delay(20);
  }

  startExhaust();
}

void runM2M4()
{
  if (motorRunning)
  {
    stopAll();
    delay(20);
  }

  startInflate();
}

void handleSerialCommand(String command)
{
  command.trim();
  command.toUpperCase();

  if (command.length() == 0)
  {
    return;
  }

  Serial.print("[SERIAL] cmd=");
  Serial.println(command);

  // ================= Main Pair Commands =================
  if (command == "M2M3" || command == "M23" || command == "A")
  {
    runM2M3();
  }
  else if (command == "M2M4" || command == "M24" || command == "B")
  {
    runM2M4();
  }

  // ================= Single Motor Commands =================
  else if (command == "M1F")
  {
    runSingleMotor(M1, ROTATE_F, "M1 FORWARD");
  }
  else if (command == "M1B")
  {
    runSingleMotor(M1, ROTATE_B, "M1 BACKWARD");
  }
  else if (command == "M2F")
  {
    runSingleMotor(M2, ROTATE_F, "M2 FORWARD");
  }
  else if (command == "M2B")
  {
    runSingleMotor(M2, ROTATE_B, "M2 BACKWARD");
  }
  else if (command == "M3F")
  {
    runSingleMotor(M3, ROTATE_F, "M3 FORWARD");
  }
  else if (command == "M3B")
  {
    runSingleMotor(M3, ROTATE_B, "M3 BACKWARD");
  }
  else if (command == "M4F")
  {
    runSingleMotor(M4, ROTATE_F, "M4 FORWARD");
  }
  else if (command == "M4B")
  {
    runSingleMotor(M4, ROTATE_B, "M4 BACKWARD");
  }

  // ================= Raw PWM Pair Test =================
  // Correct mapping:
  // P67 = M1
  // P45 = M2
  // P23 = M3
  // P01 = M4
  else if (command == "P67F")
  {
    runRawPwmPair(6, 7, true, "M1 PAIR 6/7 FORWARD");
  }
  else if (command == "P67B")
  {
    runRawPwmPair(6, 7, false, "M1 PAIR 6/7 BACKWARD");
  }
  else if (command == "P45F")
  {
    runRawPwmPair(4, 5, true, "M2 PAIR 4/5 FORWARD");
  }
  else if (command == "P45B")
  {
    runRawPwmPair(4, 5, false, "M2 PAIR 4/5 BACKWARD");
  }
  else if (command == "P23F")
  {
    runRawPwmPair(2, 3, true, "M3 PAIR 2/3 FORWARD");
  }
  else if (command == "P23B")
  {
    runRawPwmPair(2, 3, false, "M3 PAIR 2/3 BACKWARD");
  }
  else if (command == "P01F")
  {
    runRawPwmPair(0, 1, true, "M4 PAIR 0/1 FORWARD");
  }
  else if (command == "P01B")
  {
    runRawPwmPair(0, 1, false, "M4 PAIR 0/1 BACKWARD");
  }

  // ================= All Motor Raw Test =================
  else if (command == "ALLF")
  {
    runAllRawPairs(true);
  }
  else if (command == "ALLB")
  {
    runAllRawPairs(false);
  }

  // ================= Pair Air Test: M2 + M3 =================
  else if (command == "M2M3FF")
  {
    runTwoRawPairs(4, 5, true, 2, 3, true, "M2 4/5 F + M3 2/3 F");
  }
  else if (command == "M2M3FB")
  {
    runTwoRawPairs(4, 5, true, 2, 3, false, "M2 4/5 F + M3 2/3 B");
  }
  else if (command == "M2M3BF")
  {
    runTwoRawPairs(4, 5, false, 2, 3, true, "M2 4/5 B + M3 2/3 F");
  }
  else if (command == "M2M3BB")
  {
    runTwoRawPairs(4, 5, false, 2, 3, false, "M2 4/5 B + M3 2/3 B");
  }

  // ================= Pair Air Test: M2 + M4 =================
  else if (command == "M2M4FF")
  {
    runTwoRawPairs(4, 5, true, 0, 1, true, "M2 4/5 F + M4 0/1 F");
  }
  else if (command == "M2M4FB")
  {
    runTwoRawPairs(4, 5, true, 0, 1, false, "M2 4/5 F + M4 0/1 B");
  }
  else if (command == "M2M4BF")
  {
    runTwoRawPairs(4, 5, false, 0, 1, true, "M2 4/5 B + M4 0/1 F");
  }
  else if (command == "M2M4BB")
  {
    runTwoRawPairs(4, 5, false, 0, 1, false, "M2 4/5 B + M4 0/1 B");
  }

  // ================= System =================
  else if (command == "I2C" || command == "INIT")
  {
    Serial.println("[SYSTEM] Re-initialize MotionBit / PCA9685");
    MotionBit.begin(50);
  }
  else if (command == "STOP" || command == "S")
  {
    stopAll();
  }
  else
  {
    Serial.println("[SERIAL] UNKNOWN COMMAND");
  }
}

void readSerialCommands()
{
  while (Serial.available() > 0)
  {
    char ch = (char)Serial.read();

    if (ch == '\n' || ch == '\r')
    {
      handleSerialCommand(serialCommand);
      serialCommand = "";
    }
    else if (serialCommand.length() < 32)
    {
      serialCommand += ch;
    }
  }
}

// ================= Setup =================
void setup()
{
  Serial.begin(115200);
  serialCommand.reserve(32);

  Serial.println("SYSTEM READY");
  Serial.println("[MAP] M1=6/7 M2=4/5 M3=2/3 M4=0/1");

  pinMode(BTN_A, INPUT);
  pinMode(BTN_B, INPUT);

  pinMode(SENSOR_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(SENSOR_PIN, ADC_11db);

  pixels.begin();
  pixelOff();

  MotionBit.begin(50);

  prevA = digitalRead(BTN_A);
  prevB = digitalRead(BTN_B);
}

// ================= Loop =================
void loop()
{
  readSerialCommands();
  readSensor();

  int nowA = digitalRead(BTN_A);
  int nowB = digitalRead(BTN_B);

  // Button A: LOW -> HIGH
  if (!motorRunning && prevA == LOW && nowA == HIGH)
  {
    startExhaust();
  }

  // Button B: LOW -> HIGH
  if (!motorRunning && prevB == LOW && nowB == HIGH)
  {
    startInflate();
  }

  // Stop after duration
  if (motorRunning && millis() - motorStart >= MOTOR_DURATION_MS)
  {
    stopAll();
  }

  prevA = nowA;
  prevB = nowB;
}