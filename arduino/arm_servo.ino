#include <Servo.h>

// 5 servos: joint1..joint4 + gripper (joint5, Lab 3).
// NOTE: array sizes must be compile-time constants, so servo_num is const.
const int servo_num = 5;
const int servo_pin[servo_num] = {3, 5, 6, 9, 10};
const unsigned long time_ms = 20;

Servo servos[servo_num];
float startDeg[servo_num];
float targetDeg[servo_num];
float currentDeg[servo_num];
unsigned long moveStart = 0;
unsigned long moveDuration = 0;
unsigned long lastUpdate = 0;

char buf[48];
int bufLen = 0;
bool inMsg = false;

void startMove(const int *angles, unsigned long durationMs) {
  for (uint8_t i = 0; i < servo_num; i++) {
    startDeg[i] = currentDeg[i];
    targetDeg[i] = constrain(angles[i], 0, 180);
  }
  moveStart = millis();
  moveDuration = durationMs;
}

void parseMessage(char *msg) {
  int values[servo_num + 1];
  uint8_t count = 0;
  char *tok = strtok(msg, ",");
  while (tok != NULL && count < servo_num + 1) {
    values[count++] = atoi(tok);
    tok = strtok(NULL, ",");
  }
  if (count != servo_num + 1) {
    Serial.println(F("ERR expected 6 values"));
    return;
  }
  long t = values[servo_num];
  if (t < 0) t = 0;
  startMove(values, (unsigned long)t);

  Serial.print(F("OK "));
  for (uint8_t i = 0; i < servo_num; i++) {
    Serial.print((int)targetDeg[i]);
    Serial.print(',');
  }
  Serial.println(t);
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '<') {                 // start of a new message
      inMsg = true;
      bufLen = 0;
    } else if (c == '>' && inMsg) { // end of message
      buf[bufLen] = '\0';
      inMsg = false;
      parseMessage(buf);
    } else if (inMsg) {
      if (bufLen < sizeof(buf) - 1) {
        buf[bufLen++] = c;
      } else {                      // too long -> drop it
        inMsg = false;
        Serial.println(F("ERR message too long"));
      }
    }
  }
}

void updateServos() {
  unsigned long now = millis();
  if (now - lastUpdate < time_ms) return;
  lastUpdate = now;

  float s = 1.0;
  if (moveDuration > 0) {
    s = (float)(now - moveStart) / (float)moveDuration;
    if (s > 1.0) s = 1.0;
  }
  for (uint8_t i = 0; i < servo_num; i++) {
    currentDeg[i] = startDeg[i] + (targetDeg[i] - startDeg[i]) * s;
    servos[i].write((int)(currentDeg[i] + 0.5));
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < servo_num; i++) {
    startDeg[i] = targetDeg[i] = currentDeg[i] = 90;  
    servos[i].attach(servo_pin[i]);
    servos[i].write(90);
  }
  Serial.println(F("READY"));
}

void loop() {
  readSerial();
  updateServos();
}
