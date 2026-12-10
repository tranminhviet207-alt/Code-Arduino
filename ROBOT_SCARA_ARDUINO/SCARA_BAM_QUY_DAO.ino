#include "Adafruit_TCS34725.h"
#include <AccelStepper.h>
#include <Servo.h>
#include <Wire.h>
#include <math.h>

Adafruit_TCS34725 tcs =
    Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_154MS, TCS34725_GAIN_60X);
bool tcsAvailable = false;

#define limitSwitch1 9  
#define limitSwitch2 10 
#define limitSwitch3 A3 
#define limitSwitch4 11 
#define EN_PIN 8

#define SERVO_PIN A0

AccelStepper stepper1(1, 2, 5);   
AccelStepper stepper2(1, 3, 6);   
AccelStepper stepperZ(1, 4, 7);   
AccelStepper stepperA(1, 12, 13); 

Servo gripperServo;

const float STEPS_PER_REV = 200.0;
const float MICROSTEP = 16.0;
const float RATIO_J1 = 5.0;
const float RATIO_J2 = 4.0;
const float RATIO_A = 1.125;
const float L1 = 228.0;
const float L2 = 136.5;

const float theta1AngleToSteps =
    4.0 * ((STEPS_PER_REV * RATIO_J1 * MICROSTEP) / 360.0);
const float theta2AngleToSteps =
    4.0 * ((STEPS_PER_REV * RATIO_J2 * MICROSTEP) / 360.0);
const float zMmToSteps = 400.0 * 4.0;
const float aAngleToSteps = 4.0 * (STEPS_PER_REV * RATIO_A * MICROSTEP) / 360.0;

const float HOMING_BACKOFF_ANGLE_X = 93.0;
const float HOMING_BACKOFF_ANGLE_Y = 152.0;
const float HOMING_BACKOFF_ANGLE_A = 235.0;

const float LIMIT_BACKOFF_ANGLE_J1 = 5.0;
const float LIMIT_BACKOFF_ANGLE_J2 = 5.0;
const float LIMIT_BACKOFF_Z_MM = 5.0;
const float LIMIT_BACKOFF_ANGLE_A = 5.0;

bool isHomed = false;
bool limitErrorActive = false;
float currentX = 0.0;
float currentY = 0.0;
float currentAngle1 = 0.0;
float currentAngle2 = 0.0;
float currentZ = 0.0;
float currentAngleA = 0.0;
int currentServoAngle = 90;

int normalStateLS1, normalStateLS2, normalStateLS3, normalStateLS4;

#define REALTIME_REPORT_INTERVAL 2
static int _reportCounter = 0;

void reportStatus() {
  float t1r = currentAngle1 * PI / 180.0;
  float t2r = currentAngle2 * PI / 180.0;
  float cx = L1 * cos(t1r) + L2 * cos(t1r + t2r);
  float cy = L1 * sin(t1r) + L2 * sin(t1r + t2r);
  Serial.print("STATUS,");
  Serial.print(cx, 2);
  Serial.print(",");
  Serial.print(cy, 2);
  Serial.print(",");
  Serial.print(currentZ, 2);
  Serial.print(",");
  Serial.print(currentAngleA, 2);
  Serial.print(",");
  Serial.print(currentAngle1, 2);
  Serial.print(",");
  Serial.print(currentAngle2, 2);
  Serial.print(",");
  Serial.println(currentServoAngle);
}

void reportStatusIntermediate() {
  float a1 = (float)stepper1.currentPosition() / theta1AngleToSteps;
  float a2 = (float)stepper2.currentPosition() / theta2AngleToSteps;
  float z = (float)stepperZ.currentPosition() / zMmToSteps;
  float a = (float)stepperA.currentPosition() / aAngleToSteps;
  float t1r = a1 * PI / 180.0;
  float t2r = a2 * PI / 180.0;
  Serial.print("ISTATUS,");
  Serial.print(L1 * cos(t1r) + L2 * cos(t1r + t2r), 2);
  Serial.print(",");
  Serial.print(L1 * sin(t1r) + L2 * sin(t1r + t2r), 2);
  Serial.print(",");
  Serial.print(z, 2);
  Serial.print(",");
  Serial.print(a, 2);
  Serial.print(",");
  Serial.print(a1, 2);
  Serial.print(",");
  Serial.println(a2, 2);
}

void handleLimitTriggered(bool hit1, bool hit2, bool hitZ, bool hitA) {
  if (limitErrorActive)
    return;
  limitErrorActive = true;

  stepper1.stop();
  stepper2.stop();
  stepperZ.stop();
  stepperA.stop();
  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 ||
         stepperZ.distanceToGo() != 0 || stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperZ.run();
    stepperA.run();
  }

  float a1s = (float)stepper1.currentPosition() / theta1AngleToSteps;
  float a2s = (float)stepper2.currentPosition() / theta2AngleToSteps;
  float zs = (float)stepperZ.currentPosition() / zMmToSteps;
  float as = (float)stepperA.currentPosition() / aAngleToSteps;

  Serial.print("LIMIT_HIT,");
  if (hit1)
    Serial.print("J1,");
  if (hit2)
    Serial.print("J2,");
  if (hitZ)
    Serial.print("Z,");
  if (hitA)
    Serial.print("A,");
  Serial.print("POS,");
  Serial.print(a1s, 2);
  Serial.print(",");
  Serial.print(a2s, 2);
  Serial.print(",");
  Serial.print(zs, 2);
  Serial.print(",");
  Serial.println(as, 2);

  long t1 = stepper1.currentPosition();
  long t2 = stepper2.currentPosition();
  long tZ = stepperZ.currentPosition();
  long tA = stepperA.currentPosition();
  if (hit1)
    t1 += (long)(LIMIT_BACKOFF_ANGLE_J1 * theta1AngleToSteps);
  if (hit2)
    t2 += (long)(LIMIT_BACKOFF_ANGLE_J2 * theta2AngleToSteps);
  if (hitZ) {
    tZ -= (long)(LIMIT_BACKOFF_Z_MM * zMmToSteps);
    tZ = max(tZ, 0L);
  }
  if (hitA)
    tA += (long)(LIMIT_BACKOFF_ANGLE_A * aAngleToSteps);

  stepper1.setMaxSpeed(1500);
  stepper1.setAcceleration(500);
  stepper2.setMaxSpeed(1500);
  stepper2.setAcceleration(500);
  stepperZ.setMaxSpeed(8000);
  stepperZ.setAcceleration(4000);
  stepperA.setMaxSpeed(1500);
  stepperA.setAcceleration(500);
  stepper1.moveTo(t1);
  stepper2.moveTo(t2);
  stepperZ.moveTo(tZ);
  stepperA.moveTo(tA);
  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 ||
         stepperZ.distanceToGo() != 0 || stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperZ.run();
    stepperA.run();
  }

  stepper1.setMaxSpeed(6000);
  stepper1.setAcceleration(2000);
  stepper2.setMaxSpeed(6000);
  stepper2.setAcceleration(2000);
  stepperZ.setMaxSpeed(16000);
  stepperZ.setAcceleration(10000);
  stepperA.setMaxSpeed(6000);
  stepperA.setAcceleration(2000);

  currentAngle1 = (float)stepper1.currentPosition() / theta1AngleToSteps;
  currentAngle2 = (float)stepper2.currentPosition() / theta2AngleToSteps;
  currentZ = (float)stepperZ.currentPosition() / zMmToSteps;
  currentAngleA = (float)stepperA.currentPosition() / aAngleToSteps;
  float t1r = currentAngle1 * PI / 180.0, t2r = currentAngle2 * PI / 180.0;
  currentX = L1 * cos(t1r) + L2 * cos(t1r + t2r);
  currentY = L1 * sin(t1r) + L2 * sin(t1r + t2r);

  Serial.println("LIMIT_BACKOFF_DONE");
  limitErrorActive = false;
}

bool checkLimitSwitches() {
  bool h1 = (digitalRead(limitSwitch1) != normalStateLS1);
  bool h2 = (digitalRead(limitSwitch2) != normalStateLS2);
  bool hZ = (digitalRead(limitSwitch3) != normalStateLS3);
  bool hA = (digitalRead(limitSwitch4) != normalStateLS4);
  if (h1 || h2 || hZ || hA) {
    handleLimitTriggered(h1, h2, hZ, hA);
    return true;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  pinMode(limitSwitch1, INPUT_PULLUP);
  pinMode(limitSwitch2, INPUT_PULLUP);
  pinMode(limitSwitch3, INPUT_PULLUP);
  pinMode(limitSwitch4, INPUT_PULLUP);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  stepperZ.setPinsInverted(true);
  stepperA.setPinsInverted(true);

  normalStateLS1 = digitalRead(limitSwitch1);
  normalStateLS2 = digitalRead(limitSwitch2);
  normalStateLS3 = digitalRead(limitSwitch3);
  normalStateLS4 = digitalRead(limitSwitch4);

  stepper1.setMaxSpeed(6000);
  stepper1.setAcceleration(2000);
  stepper2.setMaxSpeed(6000);
  stepper2.setAcceleration(2000);
  stepperZ.setMaxSpeed(25000);
  stepperZ.setAcceleration(120000);
  stepperA.setMaxSpeed(6000);
  stepperA.setAcceleration(2000);

  gripperServo.attach(SERVO_PIN);
  gripperServo.write(currentServoAngle);

  if (tcs.begin()) {
    tcsAvailable = true;
    Serial.println("TCS34725: OK");
  } else {
    tcsAvailable = false;
    Serial.println("TCS34725: KHONG TIM THAY");
  }

  Serial.println("READY");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0)
      return;

    char fc = input.charAt(0);

    if (fc == 'S' || fc == 's') {
      reportStatus();
      return;
    }

    if (fc == 'H' || fc == 'h') {
      homing();
      return;
    }

    if (fc == 'R' || fc == 'r') {
      if (!isHomed) {
        Serial.println("ERR:NH");
        return;
      }
      readColorSensor();
      reportStatus();
      return;
    }

    if (!isHomed) {
      Serial.println("ERR:NH");
      return;
    }

    if (fc == 'G' || fc == 'g') {
      int c = input.indexOf(',');
      if (c > 0) {
        int ang = constrain(input.substring(c + 1).toInt(), 0, 180);
        gripperServo.write(ang);
        currentServoAngle = ang;
      }
    }

    else if (fc == 'J' || fc == 'j') {
      int c1 = input.indexOf(',');
      int c2 = input.indexOf(',', c1 + 1);
      if (c1 > 0 && c2 > 0) {
        int id = input.substring(c1 + 1, c2).toInt();
        float val = input.substring(c2 + 1).toFloat();
        if (id == 1)
          moveToAngleWithZA(currentAngle1 + val, currentAngle2, currentZ,
                            currentAngleA);
        else if (id == 2)
          moveToAngleWithZA(currentAngle1, currentAngle2 + val, currentZ,
                            currentAngleA);
        else if (id == 3)
          moveToAngleWithZA(currentAngle1, currentAngle2, currentZ + val,
                            currentAngleA);
        else if (id == 4)
          moveToAngleWithZA(currentAngle1, currentAngle2, currentZ,
                            currentAngleA + val);
      }
    }

    else if (fc == 'A' || fc == 'a') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      int c3 = input.indexOf(',', c2 + 1), c4 = input.indexOf(',', c3 + 1);
      if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0) {
        moveToAngleWithZA(input.substring(c1 + 1, c2).toFloat(),
                          input.substring(c2 + 1, c3).toFloat(),
                          input.substring(c3 + 1, c4).toFloat(),
                          input.substring(c4 + 1).toFloat());
      }
    }

    else if (fc == 'M' || fc == 'm') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      int c3 = input.indexOf(',', c2 + 1), c4 = input.indexOf(',', c3 + 1);
      if (c1 > 0 && c2 > 0 && c3 > 0) {
        float tx = input.substring(c1 + 1, c2).toFloat();
        float ty = input.substring(c2 + 1, c3).toFloat();
        float tz = (c4 > 0) ? input.substring(c3 + 1, c4).toFloat()
                            : input.substring(c3 + 1).toFloat();
        float ta = (c4 > 0) ? input.substring(c4 + 1).toFloat() : currentAngleA;
        moveToXYZ(tx, ty, tz, ta);
      }
    }

    else if (fc == 'W' || fc == 'w') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      int c3 = input.indexOf(',', c2 + 1), c4 = input.indexOf(',', c3 + 1);
      if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0) {
        float tx = input.substring(c1 + 1, c2).toFloat();
        float ty = input.substring(c2 + 1, c3).toFloat();
        float tz = input.substring(c3 + 1, c4).toFloat();
        float global_a = input.substring(c4 + 1).toFloat();

        float r_sq = tx * tx + ty * ty;
        if (r_sq <= pow(L1 + L2, 2) && r_sq >= pow(L1 - L2, 2)) {
          float cosT2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
          cosT2 = constrain(cosT2, -1.0, 1.0);
          float t2r = acos(cosT2);
          float t1r = atan2(ty, tx) - atan2(L2 * sin(t2r), L1 + L2 * cosT2);
          float t1d = t1r * 180.0 / PI, t2d = t2r * 180.0 / PI;

          float a_motor = global_a - (t1d + t2d);

          moveToXYZ(tx, ty, tz, a_motor);
        } else {
          Serial.println("ERR:OOB");
        }
      }
    }

    else if (fc == 'P' || fc == 'p') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      if (c1 > 0 && c2 > 0) {
        moveToXY_Drawing(input.substring(c1 + 1, c2).toFloat(),
                         input.substring(c2 + 1).toFloat(), currentZ);
      }
    }

    else if (fc == 'L' || fc == 'l') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      if (c1 > 0 && c2 > 0) {
        drawLine(input.substring(c1 + 1, c2).toFloat(),
                 input.substring(c2 + 1).toFloat());
      }
    }

    else if (fc == 'Z' || fc == 'z') {
      int c1 = input.indexOf(',');
      if (c1 > 0) {
        moveZ_Only(constrain(input.substring(c1 + 1).toFloat(), 0.0, 245.0));
      }
    }

    else if (fc == 'D' || fc == 'd') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      int c3 = input.indexOf(',', c2 + 1), c4 = input.indexOf(',', c3 + 1);
      int c5 = input.indexOf(',', c4 + 1), c6 = input.indexOf(',', c5 + 1);
      if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0 && c5 > 0 && c6 > 0) {
        float x1 = input.substring(c1 + 1, c2).toFloat(),
              y1 = input.substring(c2 + 1, c3).toFloat();
        float x2 = input.substring(c3 + 1, c4).toFloat(),
              y2 = input.substring(c4 + 1, c5).toFloat();
        float zUp = input.substring(c5 + 1, c6).toFloat(),
              zDn = input.substring(c6 + 1).toFloat();
        moveZ_Only(zUp);
        moveToXY_Drawing(x1, y1, zUp);
        moveZ_Only(zDn);
        drawLine(x2, y2);
        moveZ_Only(zUp);
      }
    }

    else if (fc == 'C' || fc == 'c') {
      int c1 = input.indexOf(','), c2 = input.indexOf(',', c1 + 1);
      int c3 = input.indexOf(',', c2 + 1), c4 = input.indexOf(',', c3 + 1);
      int c5 = input.indexOf(',', c4 + 1);
      if (c1 > 0 && c2 > 0 && c3 > 0 && c4 > 0 && c5 > 0) {
        float cx = input.substring(c1 + 1, c2).toFloat(),
              cy = input.substring(c2 + 1, c3).toFloat();
        float r = input.substring(c3 + 1, c4).toFloat();
        float zUp = input.substring(c4 + 1, c5).toFloat(),
              zDn = input.substring(c5 + 1).toFloat();
        moveZ_Only(zUp);
        moveToXY_Drawing(cx + r, cy, zUp);
        moveZ_Only(zDn);
        drawCircle(cx, cy, r);
        moveZ_Only(zUp);
      }
    }

    reportStatus();
  }
}

void homing() {
  limitErrorActive = false;

  Serial.println("H:Z");
  int nsZ = digitalRead(limitSwitch3);
  digitalWrite(7, LOW); 
  float c = 1000.0; 
  float min_delay = 40.0; 
  long step_count = 0;

  while (digitalRead(limitSwitch3) == nsZ) {
    digitalWrite(4, HIGH);
    delayMicroseconds(2);
    digitalWrite(4, LOW);

    if (c > 2.0) delayMicroseconds((long)c - 2);

    if (c > min_delay) {
      step_count++;
      c = c - (2.0 * c) / (4.0 * step_count + 1.0);
      if (c < min_delay) c = min_delay;
    }
  }
  stepperZ.setCurrentPosition((long)(250.0 * zMmToSteps));
  moveZ_Only(245.0);
  Serial.println("Z:OK");

  Serial.println("H:J1,J2,A");
  int nsA = digitalRead(limitSwitch4);
  int ns1 = digitalRead(limitSwitch1);
  int ns2 = digitalRead(limitSwitch2);
  bool doneA = false, done1 = false, done2 = false;

  stepperA.setSpeed(-3500); 
  stepper1.setSpeed(-5000);
  stepper2.setSpeed(-5000);

  while (!doneA || !done1 || !done2) {
    if (!doneA) {
      if (digitalRead(limitSwitch4) == nsA)
        stepperA.runSpeed();
      else {
        stepperA.setCurrentPosition(stepperA.currentPosition());
        doneA = true;
        Serial.println("A:HIT");
      }
    }
    if (!done1) {
      if (digitalRead(limitSwitch1) == ns1)
        stepper1.runSpeed();
      else {
        stepper1.setCurrentPosition(stepper1.currentPosition());
        done1 = true;
        Serial.println("J1:HIT");
      }
    }
    if (!done2) {
      if (digitalRead(limitSwitch2) == ns2)
        stepper2.runSpeed();
      else {
        stepper2.setCurrentPosition(stepper2.currentPosition());
        done2 = true;
        Serial.println("J2:HIT");
      }
    }
  }

  Serial.println("H:BO");
  stepperA.setMaxSpeed(4000);
  stepperA.setAcceleration(3000);
  stepper1.setMaxSpeed(8000);
  stepper1.setAcceleration(5000);
  stepper2.setMaxSpeed(8000);
  stepper2.setAcceleration(5000);

  stepperA.move((long)(HOMING_BACKOFF_ANGLE_A * aAngleToSteps));
  stepper1.move((long)(HOMING_BACKOFF_ANGLE_X * theta1AngleToSteps));
  stepper2.move((long)(HOMING_BACKOFF_ANGLE_Y * theta2AngleToSteps));

  while (stepperA.distanceToGo() != 0 || stepper1.distanceToGo() != 0 ||
         stepper2.distanceToGo() != 0) {
    stepperA.run();
    stepper1.run();
    stepper2.run();
  }

  stepperA.setCurrentPosition(0);
  currentAngleA = 0;
  stepper1.setCurrentPosition(0);
  currentAngle1 = 0;
  stepper2.setCurrentPosition(0);
  currentAngle2 = 0;
  currentX = L1 + L2;
  currentY = 0.0;
  isHomed = true;

  stepper1.setMaxSpeed(6000);
  stepper1.setAcceleration(2000);
  stepper2.setMaxSpeed(6000);
  stepper2.setAcceleration(2000);
  stepperZ.setMaxSpeed(25000);
  stepperZ.setAcceleration(120000);
  stepperA.setMaxSpeed(6000);
  stepperA.setAcceleration(2000);

  normalStateLS1 = digitalRead(limitSwitch1);
  normalStateLS2 = digitalRead(limitSwitch2);
  normalStateLS3 = digitalRead(limitSwitch3);
  normalStateLS4 = digitalRead(limitSwitch4);

  Serial.println("H:DONE");
  reportStatus();
}

void moveZ_Only(float z_mm) {
  z_mm = constrain(z_mm, 0.0, 245.0);
  long targetSteps = (long)(z_mm * zMmToSteps);
  long currentSteps = stepperZ.currentPosition();
  long stepsToMove = abs(targetSteps - currentSteps);
  if (stepsToMove == 0)
    return;

  bool dir = (targetSteps > currentSteps);
  digitalWrite(7, dir ? LOW : HIGH);

  float max_speed = 25000.0; 
  float accel = 120000.0;    

  float c0 = 0.676 * sqrt(2.0 / accel) * 1000000.0;
  float c = c0;
  float min_delay = 1000000.0 / max_speed;

  long n = 0;
  long d = stepsToMove;

  for (long i = 0; i < stepsToMove; i++) {
    digitalWrite(4, HIGH);
    delayMicroseconds(2);
    digitalWrite(4, LOW);

    if (c > 2.0) {
      delayMicroseconds((long)c - 2);
    }

    if (i < d / 2 && c > min_delay) {
      n++;
      c = c - (2.0 * c) / (4.0 * n + 1.0);
      if (c < min_delay)
        c = min_delay;
    } else if (i >= d - n) {
      n--;
      if (n <= 0)
        n = 1;
      c = c + (2.0 * c) / (4.0 * n + 1.0);
    }

    if (dir)
      currentSteps++;
    else
      currentSteps--;

    if (i % 200 == 0) {
      stepperZ.setCurrentPosition(currentSteps);
      reportStatusIntermediate(); 
      if (checkLimitSwitches()) {
        currentZ = (float)currentSteps / zMmToSteps;
        return;
      }
    }
  }

  stepperZ.setCurrentPosition(targetSteps);
  currentZ = z_mm;
}

void moveToXY_Drawing(float x, float y, float z_mm) {
  float r_sq = x * x + y * y;
  if (r_sq > pow(L1 + L2, 2) || r_sq < pow(L1 - L2, 2))
    return;

  float cosT2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  cosT2 = constrain(cosT2, -1.0, 1.0);
  float t2r = acos(cosT2);
  float t1r = atan2(y, x) - atan2(L2 * sin(t2r), L1 + L2 * cosT2);
  float t1d = t1r * 180.0 / PI, t2d = t2r * 180.0 / PI;
  z_mm = constrain(z_mm, 0.0, 245.0);

  float global_A = currentAngle1 + currentAngle2 + currentAngleA;
  float target_a_motor = global_A - (t1d + t2d);

  stepper1.moveTo((long)(t1d * theta1AngleToSteps));
  stepper2.moveTo((long)(t2d * theta2AngleToSteps));
  stepperZ.moveTo((long)(z_mm * zMmToSteps));
  stepperA.moveTo((long)(target_a_motor * aAngleToSteps));

  _reportCounter = 0;
  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 ||
         stepperZ.distanceToGo() != 0 || stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperZ.run();
    stepperA.run();
    if (checkLimitSwitches())
      return;
    if (++_reportCounter >= REALTIME_REPORT_INTERVAL * 200) {
      _reportCounter = 0;
      reportStatusIntermediate();
    }
  }
  currentAngle1 = t1d;
  currentAngle2 = t2d;
  currentAngleA = target_a_motor;
  currentZ = z_mm;
  float tr1 = t1d * PI / 180.0, tr2 = t2d * PI / 180.0;
  currentX = L1 * cos(tr1) + L2 * cos(tr1 + tr2);
  currentY = L1 * sin(tr1) + L2 * sin(tr1 + tr2);
}

void moveToAngleWithZA(float t1d, float t2d, float z_mm, float a_deg) {
  z_mm = constrain(z_mm, 0.0, 245.0);
  stepper1.moveTo((long)(t1d * theta1AngleToSteps));
  stepper2.moveTo((long)(t2d * theta2AngleToSteps));
  stepperZ.moveTo((long)(z_mm * zMmToSteps));
  stepperA.moveTo((long)(a_deg * aAngleToSteps));

  _reportCounter = 0;
  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 ||
         stepperZ.distanceToGo() != 0 || stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperZ.run();
    stepperA.run();
    if (checkLimitSwitches())
      return;
    if (++_reportCounter >= REALTIME_REPORT_INTERVAL * 200) {
      _reportCounter = 0;
      reportStatusIntermediate();
    }
  }
  currentAngle1 = t1d;
  currentAngle2 = t2d;
  currentZ = z_mm;
  currentAngleA = a_deg;
  float tr1 = t1d * PI / 180.0, tr2 = t2d * PI / 180.0;
  currentX = L1 * cos(tr1) + L2 * cos(tr1 + tr2);
  currentY = L1 * sin(tr1) + L2 * sin(tr1 + tr2);
}

void moveToXYZ(float x, float y, float z, float a_deg) {
  float r_sq = x * x + y * y;
  if (r_sq > pow(L1 + L2, 2) || r_sq < pow(L1 - L2, 2)) {
    Serial.println("ERR:OOB");
    return;
  }

  float cosT2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  cosT2 = constrain(cosT2, -1.0, 1.0);
  float t2r = acos(cosT2);
  float t1r = atan2(y, x) - atan2(L2 * sin(t2r), L1 + L2 * cosT2);
  float t1d = t1r * 180.0 / PI, t2d = t2r * 180.0 / PI;
  float zc = constrain(z, 0.0, 245.0);

  long targetSteps1 = (long)(t1d * theta1AngleToSteps);
  long targetSteps2 = (long)(t2d * theta2AngleToSteps);
  long targetStepsA = (long)(a_deg * aAngleToSteps);

  long dist1 = abs(targetSteps1 - stepper1.currentPosition());
  long dist2 = abs(targetSteps2 - stepper2.currentPosition());
  long distA = abs(targetStepsA - stepperA.currentPosition());

  float MAX_V1 = 6000.0, MAX_A1 = 2000.0;
  float MAX_V2 = 6000.0, MAX_A2 = 2000.0;
  float MAX_VA = 6000.0, MAX_AA = 2000.0;

  long maxDist = max(max(dist1, dist2), distA);

  if (maxDist > 0) {
    if (dist1 > 0) {
      stepper1.setMaxSpeed(max(0.1f, MAX_V1 * ((float)dist1 / maxDist)));
      stepper1.setAcceleration(max(0.1f, MAX_A1 * ((float)dist1 / maxDist)));
    }
    if (dist2 > 0) {
      stepper2.setMaxSpeed(max(0.1f, MAX_V2 * ((float)dist2 / maxDist)));
      stepper2.setAcceleration(max(0.1f, MAX_A2 * ((float)dist2 / maxDist)));
    }
    if (distA > 0) {
      stepperA.setMaxSpeed(max(0.1f, MAX_VA * ((float)distA / maxDist)));
      stepperA.setAcceleration(max(0.1f, MAX_AA * ((float)distA / maxDist)));
    }
  }

  if (zc < currentZ) {
    moveZ_Only(zc);
  }

  stepper1.moveTo(targetSteps1);
  stepper2.moveTo(targetSteps2);
  stepperA.moveTo(targetStepsA);

  _reportCounter = 0;
  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 ||
         stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperA.run();
    if (checkLimitSwitches())
      return;
    if (++_reportCounter >= REALTIME_REPORT_INTERVAL * 200) {
      _reportCounter = 0;
      reportStatusIntermediate();
    }
  }

  if (zc > currentZ) {
    moveZ_Only(zc);
  }

  stepper1.setMaxSpeed(MAX_V1);
  stepper1.setAcceleration(MAX_A1);
  stepper2.setMaxSpeed(MAX_V2);
  stepper2.setAcceleration(MAX_A2);
  stepperA.setMaxSpeed(MAX_VA);
  stepperA.setAcceleration(MAX_AA);

  currentAngle1 = t1d;
  currentAngle2 = t2d;
  currentAngleA = a_deg;
  currentZ = zc;
  float tr1 = t1d * PI / 180.0, tr2 = t2d * PI / 180.0;
  currentX = L1 * cos(tr1) + L2 * cos(tr1 + tr2);
  currentY = L1 * sin(tr1) + L2 * sin(tr1 + tr2);
}

void drawLine(float targetX, float targetY) {
  float dx = targetX - currentX, dy = targetY - currentY;
  float dist = sqrt(dx * dx + dy * dy);
  int segs = max(1, (int)(dist / 0.5));

  stepper1.setAcceleration(8000);
  stepper2.setAcceleration(8000);
  stepperA.setAcceleration(8000);
  stepper1.setMaxSpeed(4000);
  stepper2.setMaxSpeed(4000);
  stepperA.setMaxSpeed(4000);

  for (int i = 1; i <= segs; i++) {
    if (!calculateAndRunIK_Drawing(currentX + dx * ((float)i / segs),
                                   currentY + dy * ((float)i / segs)))
      break;
    if (i % REALTIME_REPORT_INTERVAL == 0)
      reportStatusIntermediate();
  }

  stepper1.setAcceleration(2000);
  stepper2.setAcceleration(2000);
  stepperA.setAcceleration(2000);
  stepper1.setMaxSpeed(6000);
  stepper2.setMaxSpeed(6000);
  stepperA.setMaxSpeed(6000);
  currentX = targetX;
  currentY = targetY;
}

void drawCircle(float cx, float cy, float r) {
  int segs = max(10, (int)(2.0 * PI * r / 0.5));
  stepper1.setAcceleration(8000);
  stepper2.setAcceleration(8000);
  stepperA.setAcceleration(8000);
  stepper1.setMaxSpeed(4000);
  stepper2.setMaxSpeed(4000);
  stepperA.setMaxSpeed(4000);

  for (int i = 1; i <= segs; i++) {
    float ang = 2.0 * PI * i / segs;
    if (!calculateAndRunIK_Drawing(cx + r * cos(ang), cy + r * sin(ang)))
      break;
    if (i % REALTIME_REPORT_INTERVAL == 0)
      reportStatusIntermediate();
  }

  stepper1.setAcceleration(2000);
  stepper2.setAcceleration(2000);
  stepperA.setAcceleration(2000);
  stepper1.setMaxSpeed(6000);
  stepper2.setMaxSpeed(6000);
  stepperA.setMaxSpeed(6000);
  currentX = cx + r;
  currentY = cy;
}

bool calculateAndRunIK_Drawing(float x, float y) {
  float r_sq = x * x + y * y;
  if (r_sq > pow(L1 + L2, 2) || r_sq < pow(L1 - L2, 2))
    return true;

  float cosT2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  cosT2 = constrain(cosT2, -1.0, 1.0);
  float t2r = acos(cosT2);
  float t1r = atan2(y, x) - atan2(L2 * sin(t2r), L1 + L2 * cosT2);
  float t1d = t1r * 180.0 / PI, t2d = t2r * 180.0 / PI;

  float global_A = currentAngle1 + currentAngle2 + currentAngleA;
  float target_a_motor = global_A - (t1d + t2d);

  stepper1.moveTo((long)(t1d * theta1AngleToSteps));
  stepper2.moveTo((long)(t2d * theta2AngleToSteps));
  stepperA.moveTo((long)(target_a_motor * aAngleToSteps));

  while (stepper1.distanceToGo() != 0 || stepper2.distanceToGo() != 0 || stepperA.distanceToGo() != 0) {
    stepper1.run();
    stepper2.run();
    stepperA.run();
    if (checkLimitSwitches())
      return false;
  }
  currentAngle1 = t1d;
  currentAngle2 = t2d;
  currentAngleA = target_a_motor;
  return true;
}

void readColorSensor() {
  if (!tcsAvailable) {
    Serial.println("COLOR,ERROR");
    return;
  }

  delay(300);

  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  if (c == 0) {
    Serial.println("COLOR,UNKNOWN");
    return;
  }

  float r_ratio = (float)r / c;
  float g_ratio = (float)g / c;
  float b_ratio = (float)b / c;

  if (r_ratio > 0.55) {
    Serial.println("COLOR,RED");
  } 
  else if (b_ratio > 0.45) {
    Serial.println("COLOR,BLUE");
  } 
  else if (r_ratio > 0.35 && g_ratio > 0.40) {
    Serial.println("COLOR,YELLOW");
  } 
  else {
    Serial.println("COLOR,UNKNOWN");
  }
}