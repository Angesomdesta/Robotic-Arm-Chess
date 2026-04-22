#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// --- GEOMETRY & CONSTRAINTS ---
const float L1 = 220.0; // Upper arm length (mm)
const float L2 = 128.0; // Forearm length (mm)
const float X_HOME = 150.0;
const float Y_HOME = 300.0;
const float Z_TRAVEL = 50.0;
const float Z_GRIP = 0.0;

// --- CALIBRATION: ENTER YOUR PULSE VALUES HERE ---
const int BASE_0_DEG_PULSE = 150;  // Pulse for 0 deg
const int BASE_90_DEG_PULSE = 300; // Pulse for 90 deg
const int ELBOW_0_DEG_PULSE = 150; // Pulse for 0 deg
const int ELBOW_90_DEG_PULSE = 300; // Pulse for 90 deg

// Hardware Channels
#define BASE 0
#define ELBOW 1
#define SHOULDER 2 // Vertical axis
#define GRIPPER 3

int currentPulseLengths[16];

void setup() {
  Serial.begin(9600);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  
  // Set initial home positions
  currentPulseLengths[BASE] = BASE_90_DEG_PULSE;
  currentPulseLengths[ELBOW] = ELBOW_90_DEG_PULSE;
  currentPulseLengths[SHOULDER] = 300;
  currentPulseLengths[GRIPPER] = 300;
}

// --- IK SOLVER & CARTESIAN MOVEMENT ---
void moveToCartesian(float targetX, float targetY, float targetZ) {
  float x = targetX - X_HOME;
  float y = targetY - Y_HOME;
  
  float D2 = (x * x + y * y);
  float cosTheta2 = (D2 - L1*L1 - L2*L2) / (2 * L1 * L2);
  cosTheta2 = constrain(cosTheta2, -1.0, 1.0);
  float theta2 = acos(cosTheta2);
  float theta1 = atan2(y, x) - atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));

  int pulseBase = mapDegreesToPulse(theta1 * (180.0 / PI), BASE_0_DEG_PULSE, BASE_90_DEG_PULSE);
  int pulseElbow = mapDegreesToPulse(theta2 * (180.0 / PI), ELBOW_0_DEG_PULSE, ELBOW_90_DEG_PULSE);

  setPoseSimultaneous(pulseBase, pulseElbow, targetZ, currentPulseLengths[GRIPPER], 1000);
}

int mapDegreesToPulse(float degrees, int pulseAt0, int pulseAt90) {
  return (int)(pulseAt0 + (degrees * ((pulseAt90 - pulseAt0) / 90.0)));
}

// --- SMOOTH SIMULTANEOUS MOVEMENT ---
void setPoseSimultaneous(int targetBase, int targetElbow, int targetShoulder, int targetGripper, int durationMs) {
  int startB = currentPulseLengths[BASE], startE = currentPulseLengths[ELBOW], startS = currentPulseLengths[SHOULDER], startG = currentPulseLengths[GRIPPER];
  int steps = 100;
  for (int i = 1; i <= steps; i++) {
    float prog = (1.0 - cos((i / (float)steps) * PI)) / 2.0;
    pwm.setPWM(BASE, 0, startB + ((targetBase - startB) * prog));
    pwm.setPWM(ELBOW, 0, startE + ((targetElbow - startE) * prog));
    pwm.setPWM(SHOULDER, 0, startS + ((targetShoulder - startS) * prog));
    pwm.setPWM(GRIPPER, 0, startG + ((targetGripper - startG) * prog));
    delay(durationMs / steps);
  }
  currentPulseLengths[BASE] = targetBase; currentPulseLengths[ELBOW] = targetElbow; currentPulseLengths[SHOULDER] = targetShoulder; currentPulseLengths[GRIPPER] = targetGripper;
}

// --- CHESS LOGIC ---
struct Point { float x, y, z; };
Point e2={155,400,0}, e4={160,370,0}, f1={135,415,0}, c4={180,365,0}, d1={170,417,0}, h5={132,340,0}, f7={172,310,0}, graveyard={160,250,0};

void executeChessMove(Point start, Point end) {
  moveToCartesian(start.x, start.y, Z_TRAVEL);
  moveToCartesian(start.x, start.y, Z_GRIP);
  pwm.setPWM(GRIPPER, 0, 450); delay(500);
  moveToCartesian(start.x, start.y, Z_TRAVEL);
  moveToCartesian(end.x, end.y, Z_TRAVEL);
  moveToCartesian(end.x, end.y, Z_GRIP);
  pwm.setPWM(GRIPPER, 0, 300); delay(500);
  moveToCartesian(end.x, end.y, Z_TRAVEL);
}

void capturePiece(Point target, Point attacker, Point dropOff) {
  moveToCartesian(target.x, target.y, Z_TRAVEL);
  moveToCartesian(target.x, target.y, Z_GRIP);
  pwm.setPWM(GRIPPER, 0, 450); delay(500);
  moveToCartesian(target.x, target.y, Z_TRAVEL);
  moveToCartesian(dropOff.x, dropOff.y, Z_TRAVEL);
  pwm.setPWM(GRIPPER, 0, 300); delay(500);
  executeChessMove(attacker, target);
}

void loop() {
  executeChessMove(e2, e4);
  executeChessMove(f1, c4);
  executeChessMove(d1, h5);
  capturePiece(f7, h5, graveyard);
  while(true); 
}