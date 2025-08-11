#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <PS4Controller.h>

Adafruit_PWMServoDriver pwm1 = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pwm2 = Adafruit_PWMServoDriver(0x41);

const int NUM_LEGS = 6;
const int DOF = 3;
const int SERVOS_PER_DRIVER = 16;

float coxaLen = 35.0;
float femurLen = 60.0;
float tibiaLen = 90.0;

int pwmMin = 150;
int pwmMax = 600;

struct Leg {
  int chCoxa;
  int chFemur;
  int chTibia;
  float offCoxa;
  float offFemur;
  float offTibia;
  float homeX;
  float homeY;
  float homeZ;
};
Leg legs[NUM_LEGS];

float bodyX = 0, bodyY = 0, bodyZ = -80;
float velocity = 0;
float yawRate = 0;

unsigned long lastStep = 0;
int gaitStep = 0;
int stepPeriod = 200;

void setServoRaw(int channel, int value) {
  if (channel < 16) pwm1.setPWM(channel, 0, value);
  else pwm2.setPWM(channel - 16, 0, value);
}

int angleToPwm(float angleDeg, float offset) {
  float a = angleDeg + offset;
  float pulse = map((int)a, -90, 90, pwmMin, pwmMax);
  return constrain((int)pulse, pwmMin, pwmMax);
}

void writeLegServo(int legIndex, float aCoxa, float aFemur, float aTibia) {
  Leg &L = legs[legIndex];
  setServoRaw(L.chCoxa, angleToPwm(aCoxa, L.offCoxa));
  setServoRaw(L.chFemur, angleToPwm(aFemur, L.offFemur));
  setServoRaw(L.chTibia, angleToPwm(aTibia, L.offTibia));
}

void initLegs() {
  legs[0] = {0,1,2, 0,0,0, 70, 60, -80};
  legs[1] = {3,4,5, 0,0,0, 35, 100, -80};
  legs[2] = {6,7,8, 0,0,0, -35, 100, -80};
  legs[3] = {9,10,11,0,0,0, -70, 60, -80};
  legs[4] = {12,13,14,0,0,0, -35, 20, -80};
  legs[5] = {15,  /* chFemur on next driver */ 16,17, 0,0,0, 35, 20, -80};
}

void setup() {
  Wire.begin();
  pwm1.begin();
  pwm1.setPWMFreq(50);
  pwm2.begin();
  pwm2.setPWMFreq(50);
  initLegs();
  PS4.begin("01:02:03:04:05:06");
  PS4.attach(onConnect);
  PS4.attach(onDisconnect);
  PS4.attach(PS4Event);
  for (int i=0;i<NUM_LEGS;i++) {
    writeLegServo(i, 0, 0, 0);
  }
}

void onConnect() {}
void onDisconnect() {}

void PS4Event() {
  if (PS4.isConnected()) {
    float lx = PS4.LStickX();
    float ly = PS4.LStickY();
    float rx = PS4.RStickX();
    velocity = -ly / 128.0;
    yawRate = rx / 128.0;
    if (PS4.Right()) stepPeriod = max(50, stepPeriod - 10);
    if (PS4.Left()) stepPeriod = stepPeriod + 10;
    if (PS4.Up()) bodyZ -= 2;
    if (PS4.Down()) bodyZ += 2;
    if (PS4.Cross()) bodyX = 0, bodyY = 0;
  }
}

void loop() {
  if (!PS4.isConnected()) {
    delay(50);
  }
  unsigned long now = millis();
  if (now - lastStep >= stepPeriod) {
    lastStep = now;
    gaitStep = (gaitStep + 1) % 6;
    performGait(gaitStep);
  }
}

void performGait(int stepIndex) {
  float moveScale = velocity * 10.0;
  for (int i=0;i<NUM_LEGS;i++) {
    float tx = legs[i].homeX + moveScale;
    float ty = legs[i].homeY;
    float tz = legs[i].homeZ;
    if (shouldLift(i, stepIndex)) tz += 30;
    float aCoxa, aFemur, aTibia;
    solveIK(tx, ty, tz, aCoxa, aFemur, aTibia);
    writeLegServo(i, aCoxa, aFemur, aTibia);
  }
}

bool shouldLift(int legIdx, int stepIdx) {
  int phase = legIdx % 3;
  return stepIdx == phase;
}

void solveIK(float x, float y, float z, float &cA, float &fA, float &tA) {
  float cx = sqrt(x*x + y*y);
  cA = atan2(y, x) * 180.0 / PI;
  float hx = cx - coxaLen;
  float dist = sqrt(hx*hx + z*z);
  if (dist < 1) dist = 1;
  float cosA = (femurLen*femurLen + dist*dist - tibiaLen*tibiaLen) / (2*femurLen*dist);
  cosA = constrain(cosA, -1, 1);
  fA = acos(cosA) * 180.0 / PI;
  float cosB = (femurLen*femurLen + tibiaLen*tibiaLen - dist*dist) / (2*femurLen*tibiaLen);
  cosB = constrain(cosB, -1, 1);
  tA = acos(cosB) * 180.0 / PI;
  float ang1 = atan2(z, hx) * 180.0 / PI;
  fA = ang1 + fA;
  tA = 180.0 - tA;
}
