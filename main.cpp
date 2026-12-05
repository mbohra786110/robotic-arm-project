/*
  Robot arm firmware for live control (gamepad page).
  Protocol over USB serial, 115200 baud, one line per command:
    A a0 a1 a2 a3 a4 a5    set target angles for all 6 servos
    h                      go to home pose
    <servo> <angle>        set one servo (e.g. "0 120")
  The servos glide toward their targets, so the loop never blocks.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int NUM_SERVOS = 6;
const int PULSE_MIN = 600;
const int PULSE_MAX = 2400;

int homeAngle[NUM_SERVOS] = {90, 90, 90, 90, 90, 90};
int minAngle[NUM_SERVOS]  = {0, 20, 20, 0, 0, 30};
int maxAngle[NUM_SERVOS]  = {180, 160, 160, 180, 180, 120};
// Max degrees moved per 15 ms tick (big servos slower, small ones faster)
int maxStep[NUM_SERVOS]   = {2, 2, 2, 3, 3, 3};

int currentAngle[NUM_SERVOS];
int targetAngle[NUM_SERVOS];

String buf;
unsigned long lastTick = 0;

void writeServo(int ch, int angle) {
  int pulse = map(angle, 0, 180, PULSE_MIN, PULSE_MAX);
  pwm.writeMicroseconds(ch, pulse);
}

void setTarget(int ch, int angle) {
  targetAngle[ch] = constrain(angle, minAngle[ch], maxAngle[ch]);
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "h") {
    for (int i = 0; i < NUM_SERVOS; i++) setTarget(i, homeAngle[i]);
    return;
  }

  int a[NUM_SERVOS];
  if (line.charAt(0) == 'A' &&
      sscanf(line.c_str(), "A %d %d %d %d %d %d",
             &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]) == 6) {
    for (int i = 0; i < NUM_SERVOS; i++) setTarget(i, a[i]);
    return;
  }

  int ch, ang;
  if (sscanf(line.c_str(), "%d %d", &ch, &ang) == 2 && ch >= 0 && ch < NUM_SERVOS) {
    setTarget(ch, ang);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = homeAngle[i];
    targetAngle[i] = homeAngle[i];
    writeServo(i, homeAngle[i]);
    delay(300);
  }
  Serial.println("Robot arm ready!");
}

void loop() {
  // 1) Read serial without blocking
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleLine(buf);
      buf = "";
    } else if (c != '\r' && buf.length() < 80) {
      buf += c;
    }
  }

  // 2) Every 15 ms, nudge each servo toward its target
  unsigned long now = millis();
  if (now - lastTick >= 15) {
    lastTick = now;
    for (int i = 0; i < NUM_SERVOS; i++) {
      int diff = targetAngle[i] - currentAngle[i];
      if (diff == 0) continue;
      int step = constrain(diff, -maxStep[i], maxStep[i]);
      currentAngle[i] += step;
      writeServo(i, currentAngle[i]);
    }
  }
}
