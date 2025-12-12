#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ==========================================
//              PIN DEFINITIONS
// ==========================================
// --- Arm Pins ---
#define SERVO_360_PIN     4   // Pin 4 for 360 Servo
#define SERVO_180Down_PIN 12  // front & back rotation
#define SERVO_180Up_PIN   33  // up & down rotation
#define Rservo_gripper    26  // righthand
#define Lservo_gripper    27  // lefthand

// --- Gimbal Pins ---
const int ROLL_PIN = 18;
const int PITCH_PIN = 19;

// ==========================================
//              BLE SETTINGS
// ==========================================
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer *pServer = NULL;
BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;

// ==========================================
//           SERVO & SENSOR OBJECTS
// ==========================================
Adafruit_MPU6050 mpu;

// Arm Servos
Servo servo360; 
Servo servo180Down;
Servo servo180Up;
Servo lefthand; 
Servo righthand; 

// Gimbal Servos
Servo servoRoll;
Servo servoPitch;

// ==========================================
//           ARM VARIABLES & CONSTANTS
// ==========================================
// Gripper Positions
const int L_POS_A = 45;   // Open
const int R_POS_A = 135;
const int L_POS_B = 100;  // Closed
const int R_POS_B = 80;

// Arm Positions
const int UP_POS_GRAB = 0; 
const int DOWN_POS_GRAB = 90; 
const int UP_POS_DROP = 100;
const int DOWN_POS_DROP = 20;

// Timing
const unsigned long CLAMP_DURATION = 1500;
const unsigned long INTERVAL = 10;
const unsigned long CLAMP_PAUSE = 1000;

// Motion Control
int START_ANGLE_1 = L_POS_A; 
int START_ANGLE_2 = R_POS_A;
int TARGET_ANGLE_1 = L_POS_B; 
int TARGET_ANGLE_2 = R_POS_B;

bool motionActive = false; 
unsigned long startTime = 0;

// --- MANUAL CONTROL VARIABLES (NEW) ---
int selectedServo = 0; // 0=None, 1=Down(Base), 2=Up(Lift)
bool btnUpPressed = false;   // Is Up Arrow being held?
bool btnDownPressed = false; // Is Down Arrow being held?
int manualDownPos = DOWN_POS_GRAB; // Track current pos
int manualUpPos = UP_POS_GRAB;     // Track current pos

struct SlowMove {
  Servo* targetServo;
  int startPos;
  int targetPos;
  unsigned long duration; 
  unsigned long moveStart;
  bool active = false;
};

SlowMove slowMoveUp;     
SlowMove slowMoveDown;   

enum ArmState {
  ARM_IDLE,               
  ARM_INIT,               
  ARM_WAIT_OPEN,           
  ARM_GRAB_PAUSE,          
  ARM_GRAB_WAIT,          
  ARM_LIFT_START,         
  ARM_LIFT_MOVING,        
  ARM_DROP_PAUSE,         
  ARM_RELEASE_MOVE,       
  ARM_RELEASE_PAUSE,      
  ARM_RETURN_START,       
  ARM_RETURN_MOVING,      
  ARM_CYCLE_COMPLETE      
};

ArmState currentArmState = ARM_IDLE; 
unsigned long stateEnterTime = 0;

// ==========================================
//           GIMBAL VARIABLES
// ==========================================
int sequenceState = 0; 
unsigned long animTimer = 0; 
unsigned long lastAnimStep = 0;

const int TARGET_BACK_ANGLE = 170; 
const int ANIM_SPEED_DELAY = 20;   
const int HOLD_TIME = 3000;    
const int ROLL_CENTER = 90;   // Change this to your desired Roll Angle
const int PITCH_CENTER = 110;  // Change this to your desired Pitch Angle    

float roll_angle = 0, pitch_angle = 0;
unsigned long last_time;
float dt; 
float smooth_roll = ROLL_CENTER;  
float smooth_pitch = PITCH_CENTER; 
float animRoll = ROLL_CENTER;
float alpha = 0.2;


// ==========================================
//           HELPER FUNCTIONS
// ==========================================

void sendLog(String msg) {
    Serial.println(msg);
    if (deviceConnected) {
        if(msg.length() > 20) msg = msg.substring(0, 20); 
        msg += "\n"; 
        pTxCharacteristic->setValue((uint8_t*)msg.c_str(), msg.length());
        pTxCharacteristic->notify();
    }
}

// --- ARM: Gripper Motion ---
void startMotion(int target1, int target2, unsigned long duration) {
  if (duration == 0) return;
  START_ANGLE_1 = lefthand.read();
  START_ANGLE_2 = righthand.read();
  TARGET_ANGLE_1 = target1;
  TARGET_ANGLE_2 = target2;
  startTime = millis();
  motionActive = true;
}

void updateServoPositions() {
  unsigned long timeElapsed = millis() - startTime;
  if (timeElapsed >= CLAMP_DURATION) {
    lefthand.write(TARGET_ANGLE_1);
    righthand.write(TARGET_ANGLE_2);
    motionActive = false;
    return;
  }
  float progress = (float)timeElapsed / CLAMP_DURATION;
  int angleDiff1 = TARGET_ANGLE_1 - START_ANGLE_1;
  int newAngle1 = START_ANGLE_1 + (int)(angleDiff1 * progress);
  int angleDiff2 = TARGET_ANGLE_2 - START_ANGLE_2;
  int newAngle2 = START_ANGLE_2 + (int)(angleDiff2 * progress);
  lefthand.write(newAngle1);
  righthand.write(newAngle2);
}

// --- ARM: Slow Move ---
void startSlowMove(SlowMove& move, Servo& targetServo, int targetPos, unsigned long duration) {
  move.targetServo = &targetServo;
  move.startPos = targetServo.read();
  move.targetPos = targetPos;
  move.duration = duration;
  move.moveStart = millis();
  move.active = true;
}

bool updateSlowMove(SlowMove& move) {
  if (!move.active) return true;
  unsigned long timeElapsed = millis() - move.moveStart;
  if (timeElapsed >= move.duration) {
    move.targetServo->write(move.targetPos);
    move.active = false;
    return true;
  }
  float progress = (float)timeElapsed / move.duration;
  int angleDiff = move.targetPos - move.startPos;
  int newAngle = move.startPos + (int)(angleDiff * progress);
  move.targetServo->write(newAngle);
  return false; 
}

bool allSlowMovesFinished() {
  return !slowMoveUp.active && !slowMoveDown.active;
}

// --- ARM: State Machine ---
void handleArmState() {
 switch (currentArmState) {
    case ARM_IDLE: break;
    case ARM_INIT:
      startMotion(L_POS_A, R_POS_A, CLAMP_DURATION);
      currentArmState = ARM_WAIT_OPEN;
      sendLog("Cycle: Start");
      break;
    case ARM_WAIT_OPEN:
      if (!motionActive) { stateEnterTime = millis(); currentArmState = ARM_GRAB_PAUSE; }
      sendLog("Cycle: WAITING GRIPPER OPEN...");
      break;
    case ARM_GRAB_PAUSE: 
      if (millis() - stateEnterTime >= CLAMP_PAUSE) {
        startMotion(L_POS_B, R_POS_B, CLAMP_DURATION);
        currentArmState = ARM_GRAB_WAIT;
        sendLog("OPENING GRIPPER...");
      }
      break;
    case ARM_GRAB_WAIT: 
      if (!motionActive) currentArmState = ARM_LIFT_START;
      break;
    case ARM_LIFT_START:
      startSlowMove(slowMoveDown, servo180Down, DOWN_POS_DROP, 2500); 
      startSlowMove(slowMoveUp, servo180Up, UP_POS_DROP, 2500);
      currentArmState = ARM_LIFT_MOVING;
      sendLog("Cycle: LIFTING UP...");
      break;
    case ARM_LIFT_MOVING:
      if (allSlowMovesFinished()) { stateEnterTime = millis(); currentArmState = ARM_DROP_PAUSE; }
      break;
    case ARM_DROP_PAUSE: 
      if (millis() - stateEnterTime >= CLAMP_PAUSE) {
        startMotion(L_POS_A, R_POS_A, CLAMP_DURATION);
        currentArmState = ARM_RELEASE_MOVE;
      }
      break;
    case ARM_RELEASE_MOVE:
      if (!motionActive) { stateEnterTime = millis(); currentArmState = ARM_RELEASE_PAUSE; }
      break;
    case ARM_RELEASE_PAUSE:
      if (millis() - stateEnterTime >= CLAMP_PAUSE) currentArmState = ARM_RETURN_START;
      break;
    case ARM_RETURN_START:
      startSlowMove(slowMoveDown, servo180Down, DOWN_POS_GRAB, 2500);
      startSlowMove(slowMoveUp, servo180Up, UP_POS_GRAB, 2500);
      currentArmState = ARM_RETURN_MOVING;
      break;
    case ARM_RETURN_MOVING:
      if (allSlowMovesFinished()) currentArmState = ARM_CYCLE_COMPLETE;
      break;
    case ARM_CYCLE_COMPLETE:
      sendLog("Cycle: Complete");
      // Reset manual trackers to match where the arm actually is (Home)
      manualDownPos = DOWN_POS_GRAB;
      manualUpPos = UP_POS_GRAB;
      currentArmState = ARM_IDLE; 
      break;
  }
}

// ==========================================
//            BLE CALLBACKS
// ==========================================
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) { deviceConnected = true; };
    void onDisconnect(BLEServer* pServer) { deviceConnected = false; }
};

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String rxValue = String(pCharacteristic->getValue().c_str());
      
      if (rxValue.length() > 0 && rxValue.startsWith("!B")) {
            char button = rxValue.charAt(2);
            char state = rxValue.charAt(3); // '1' = Press, '0' = Release

            // --- 1. MOVEMENT ARROWS (HOLD LOGIC) ---
            // If button is 5 (UP) or 6 (DOWN), we update the boolean flags
            if (button == '6') btnUpPressed = (state == '1');
            if (button == '5') btnDownPressed = (state == '1');

            // --- 2. SINGLE PRESS COMMANDS ---
            if (state == '1') { 
                if (button == '1') {
                    selectedServo = 1; 
                    sendLog("Sel: Shoulder");
                }
                else if (button == '2') {
                    selectedServo = 2;
                    sendLog("Sel: Elbow");
                }
                else if (button == '3') {
                    if(currentArmState == ARM_IDLE || currentArmState == ARM_CYCLE_COMPLETE) {
                        currentArmState = ARM_INIT; 
                    } else {
                        sendLog("Busy!");
                    }
                }
                else if (button == '4') {
                    if(sequenceState == 0) {
                        sequenceState = 1; 
                        sendLog("CMD: Gimbal Roll");
                    }
                }
                else if (button == '7') { // LEFT -> OPEN
                    startMotion(L_POS_A, R_POS_A, 500); 
                    sendLog("CMD: Grip Open");
                }
                else if (button == '8') { // RIGHT -> CLOSE
                    startMotion(L_POS_B, R_POS_B, 500); 
                    sendLog("CMD: Grip Close");
                }
            }
      }
    }
};

// ==========================================
//               SETUP
// ==========================================
void setup() {
  Serial.begin(115200);

  if (!mpu.begin()) { while (1) delay(10); }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servo360.attach(SERVO_360_PIN);
  servo180Down.attach(SERVO_180Down_PIN); 
  servo180Up.attach(SERVO_180Up_PIN);
  lefthand.attach(Lservo_gripper);
  righthand.attach(Rservo_gripper);

  servoRoll.setPeriodHertz(50); servoRoll.attach(ROLL_PIN, 500, 2400);
  servoPitch.setPeriodHertz(50); servoPitch.attach(PITCH_PIN, 500, 2400);

  lefthand.write(L_POS_A); 
  righthand.write(R_POS_A); 
  servo180Up.write(UP_POS_GRAB);
  servo180Down.write(DOWN_POS_GRAB);
  
  // Initialize Manual Trackers
  manualDownPos = DOWN_POS_GRAB;
  manualUpPos = UP_POS_GRAB;

  BLEDevice::init("ROBOT_MASTER"); 
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  pServer->getAdvertising()->start();

  last_time = millis();
}

// ==========================================
//               MAIN LOOP
// ==========================================
void loop() {
  unsigned long currentMillis = millis();

  // -----------------------------
  // 1. Gimbal Logic (Always Runs)
  // -----------------------------
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  dt = (currentMillis - last_time) / 1000.0; 
  last_time = currentMillis;

  float accel_roll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
  float accel_pitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180.0 / PI;
  float gyro_roll_rate = g.gyro.x * 180.0 / PI;
  float gyro_pitch_rate = g.gyro.y * 180.0 / PI;

  roll_angle = 0.98 * (roll_angle + gyro_roll_rate * dt) + 0.02 * accel_roll;
  pitch_angle = 0.98 * (pitch_angle + gyro_pitch_rate * dt) + 0.02 * accel_pitch;
  
  // Standard map gives 0-180 range (Center is 90)
  float raw_target_roll = map(roll_angle, -90, 90, 180, 0);
  float raw_target_pitch = map(pitch_angle, -90, 90, 0, 180);

  // *** CHANGE TO THIS ***
  // Apply offset: (NewCenter - 90) shifts the center point
  float target_roll = raw_target_roll + (ROLL_CENTER - 90);
  float target_pitch = raw_target_pitch + (PITCH_CENTER - 90);

  if (sequenceState == 0) { // Auto
      smooth_roll = (alpha * target_roll) + ((1.0 - alpha) * smooth_roll);
      smooth_pitch = (alpha * target_pitch) + ((1.0 - alpha) * smooth_pitch);
      animRoll = smooth_roll; 
  }
  else { // Animation
      smooth_pitch = 90; 
      if (sequenceState == 1) { // Rolling Back
          if (currentMillis - lastAnimStep > ANIM_SPEED_DELAY) {
              lastAnimStep = currentMillis;
              if (animRoll < TARGET_BACK_ANGLE) animRoll += 1.0; 
              else { sequenceState = 2; animTimer = currentMillis; sendLog("Seq: Holding"); }
          }
      }
      else if (sequenceState == 2) { // Holding
          if (currentMillis - animTimer > HOLD_TIME) { sequenceState = 3; sendLog("Seq: Returning"); }
      }
      else if (sequenceState == 3) { // Returning
          if (millis() - lastAnimStep > ANIM_SPEED_DELAY) {
              lastAnimStep = millis();
              // *** CHANGE THIS LOGIC ***
              // Calculate direction to NEW CENTER
              if (animRoll > ROLL_CENTER) {
                  animRoll -= 1.0; 
              } else {
                  sequenceState = 0; // SEQUENCE COMPLETE
                  Serial.println("SEQUENCE: DONE");
              }
          }
      }
      smooth_roll = animRoll;
  }
  servoRoll.write(smooth_roll);
  servoPitch.write(smooth_pitch);

  // -----------------------------
  // 2. Arm Logic & Manual Control
  // -----------------------------
  
  if (motionActive) updateServoPositions();
  updateSlowMove(slowMoveUp);
  updateSlowMove(slowMoveDown);
  handleArmState();

  // --- MANUAL CONTROL SECTION (Updated) ---
  // Only allow manual control if the automatic cycle is NOT running
  if (currentArmState == ARM_IDLE || currentArmState == ARM_CYCLE_COMPLETE) {
      static unsigned long lastManualMove = 0;
      
      // Update every 20ms for smooth movement
      if (currentMillis - lastManualMove > 20) { 
          lastManualMove = currentMillis;

          if (selectedServo == 1) { // Shoulder (INVERTED LOGIC)
              // Up Button DECREASES angle, Down Button INCREASES angle
              if (btnUpPressed && manualDownPos > 0) manualDownPos--; 
              if (btnDownPressed && manualDownPos < 180) manualDownPos++; 
              servo180Down.write(manualDownPos);
          }
          else if (selectedServo == 2) { // Elbow (Normal Logic)
              if (btnUpPressed && manualUpPos < 180) manualUpPos++;
              if (btnDownPressed && manualUpPos > 0) manualUpPos--;
              servo180Up.write(manualUpPos);
          }
      }
  }

  // -----------------------------
  // 3. BLE Reconnect
  // -----------------------------
  if (!deviceConnected && oldDeviceConnected) {
      delay(500);
      pServer->startAdvertising();
      oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
      oldDeviceConnected = deviceConnected;
      sendLog("Connected");
  }
  
  delay(5);
}