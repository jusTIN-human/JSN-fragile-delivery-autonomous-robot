#include<Arduino.h>
#include<BLEDevice.h>
#include<BLEServer.h>
#include<BLEUtils.h>
#include<BLE2902.h>

// --- MOTOR SETTINGS ---
#define MAX_PWM 130   
#define MIN_PWM 80
#define CALIBRATION_SPEED 120 // Speed during calibration spin

//Motor Driver 1
#define ain1 21
#define ain2 22
#define bin1 19
#define bin2 18
#define pwma 23
#define pwmb 5

//Motor Driver 2
#define cin1 27
#define cin2 26
#define din1 33
#define din2 12
#define pwmc 25
#define pwmd 13

//IR sensor
const int IR_PINS[5] = {36, 39, 34, 35, 32}; // Store pins in array for looping
int thresholds[5] = {2000, 2000, 2000, 2000, 2000}; // Default thresholds
int minValues[5];
int maxValues[5];

//PID Algorithm
float Kp = 25.0;
float Ki = 0.0;
float Kd = 15.0;
float error = 0, P = 0, I = 0, D = 0, PID_value = 0;
float previous_error = 0;

int BASE_SPEED = 80;    
int MANUAL_SPEED = 120;

//Ultrasonic
#define TRIG_PIN 4
#define ECHO_PIN 17
#define STOP_DISTANCE 20

//BLE UUIDs
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

//bluetooth
BLEServer *pServer = NULL;
BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;
int driveMode = 0; // 0=Manual, 1=Auto, 2=Calibration
char manualCmd = 'S';

// --- MOTOR CONTROL FUNCTIONS ---
void rotate_motor(int speedLeft, int speedRight) {
  // Clamp & Deadzone logic
  if (speedLeft > MAX_PWM) speedLeft = MAX_PWM;
  if (speedLeft < -MAX_PWM) speedLeft = -MAX_PWM;
  if (speedRight > MAX_PWM) speedRight = MAX_PWM;
  if (speedRight < -MAX_PWM) speedRight = -MAX_PWM;

  if (speedLeft > 0 && speedLeft < MIN_PWM) speedLeft = MIN_PWM;
  if (speedLeft < 0 && speedLeft > -MIN_PWM) speedLeft = -MIN_PWM;
  if (speedRight > 0 && speedRight < MIN_PWM) speedRight = MIN_PWM;
  if (speedRight < 0 && speedRight > -MIN_PWM) speedRight = -MIN_PWM;

  // Driver Logic
  if (speedLeft > 0) {
    digitalWrite(bin1, 0); digitalWrite(bin2, 1);
    digitalWrite(cin1, 1); digitalWrite(cin2, 0);
  } else {
    digitalWrite(bin1, 1); digitalWrite(bin2, 0);
    digitalWrite(cin1, 0); digitalWrite(cin2, 1);
    speedLeft = -speedLeft; 
  }

  if (speedRight > 0) {
    digitalWrite(ain1, 1); digitalWrite(ain2, 0);
    digitalWrite(din1, 1); digitalWrite(din2, 0);
  } else {
    digitalWrite(ain1, 0); digitalWrite(ain2, 1);
    digitalWrite(din1, 0); digitalWrite(din2, 1);
    speedRight = -speedRight; 
  }

  analogWrite(pwma, speedLeft);
  analogWrite(pwmc, speedLeft);
  analogWrite(pwmb, speedRight);
  analogWrite(pwmd, speedRight);
}

void stop_motors() {
  rotate_motor(0, 0);
}

// --- CALIBRATION FUNCTION ---
void calibrateSensors() {
  stop_motors();
  Serial.println(">>> CALIBRATION STARTED <<<");
  if(deviceConnected) {
     pTxCharacteristic->setValue("CALIBRATING... Place on Line\n");
     pTxCharacteristic->notify();
  }
  delay(1000);

  // Initialize min/max
  for (int i = 0; i < 5; i++) {
    minValues[i] = 4095;
    maxValues[i] = 0;
  }

  // Spin robot to scan line
  Serial.println("Scanning...");
  rotate_motor(CALIBRATION_SPEED, -CALIBRATION_SPEED); // Spin Left

  unsigned long startTime = millis();
  while (millis() - startTime < 2000) { // Spin for 3 seconds
    for (int i = 0; i < 5; i++) {
      int val = analogRead(IR_PINS[i]);
      if (val > maxValues[i]) maxValues[i] = val; // Found darker (line)
      if (val < minValues[i]) minValues[i] = val; // Found lighter (floor)
    }
    delay(5);
  }

  stop_motors();

  // Calculate Thresholds
  Serial.println("--- RESULT ---");
  for (int i = 0; i < 5; i++) {
    thresholds[i] = (minValues[i] + maxValues[i]) / 2;
    
    Serial.print("S"); Serial.print(i+1); 
    Serial.print(": Min="); Serial.print(minValues[i]);
    Serial.print(" Max="); Serial.print(maxValues[i]);
    Serial.print(" -> THRESHOLD="); Serial.println(thresholds[i]);
  }
  Serial.println(">>> CALIBRATION DONE <<<");
  
  if(deviceConnected) {
     pTxCharacteristic->setValue("DONE! Thresholds Updated.\n");
     pTxCharacteristic->notify();
  }
  driveMode = 0; // Go back to manual mode
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

// --- BLE CALLBACKS ---
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) { deviceConnected = true; };
    void onDisconnect(BLEServer* pServer) { deviceConnected = false; }
};

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String rxValue = String(pCharacteristic->getValue().c_str());
      if (rxValue.length() > 0) {
        
        // --- NEW COMMAND: "3" FOR CALIBRATION ---
        if (rxValue.indexOf("!B31") != -1) { 
            driveMode = 2; 
            Serial.println("CMD: CALIBRATE"); 
        }
        else if (rxValue.indexOf("!B11") != -1) { driveMode = 1; Serial.println("MODE: AUTO"); }
        else if (rxValue.indexOf("!B21") != -1) { driveMode = 0; stop_motors(); Serial.println("MODE: MANUAL"); }
        
        if (driveMode == 0) {
            if (rxValue.indexOf("!B51") != -1) manualCmd = 'F';
            else if (rxValue.indexOf("!B61") != -1) manualCmd = 'B';
            else if (rxValue.indexOf("!B71") != -1) manualCmd = 'L';
            else if (rxValue.indexOf("!B81") != -1) manualCmd = 'R';
            else if (rxValue.indexOf("!B50") != -1 || rxValue.indexOf("!B60") != -1 || 
                     rxValue.indexOf("!B70") != -1 || rxValue.indexOf("!B80") != -1) {
                manualCmd = 'S';
            }
        }
      }
    }
};

void setup() {
  Serial.begin(115200);

  pinMode(ain1, OUTPUT); pinMode(ain2, OUTPUT);
  pinMode(bin1, OUTPUT); pinMode(bin2, OUTPUT);
  pinMode(pwma, OUTPUT); pinMode(pwmb, OUTPUT);
  pinMode(cin1, OUTPUT); pinMode(cin2, OUTPUT);
  pinMode(din1, OUTPUT); pinMode(din2, OUTPUT);
  pinMode(pwmc, OUTPUT); pinMode(pwmd, OUTPUT);

  // Setup IR Pins
  for(int i=0; i<5; i++) pinMode(IR_PINS[i], INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  BLEDevice::init("TOYOTA HILUX");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  pServer->getAdvertising()->start();
}

void loop() {
  
  // CHECK FOR CALIBRATION MODE
  if (driveMode == 2) {
    calibrateSensors();
    return; // Exit loop after calibration
  }

  // --- READ SENSORS WITH NEW THRESHOLDS ---
  int s[5];
  for(int i=0; i<5; i++) {
      s[i] = (analogRead(IR_PINS[i]) > thresholds[i]) ? 1 : 0; 
  }
  // Map array to your old variables for compatibility
  int s1=s[0]; int s2=s[1]; int s3=s[2]; int s4=s[3]; int s5=s[4];

  float distance = getDistance();

  // AUTO MODE
  if (driveMode == 1) {
    if (distance > 0 && distance < STOP_DISTANCE) {
      stop_motors();
      if(deviceConnected) {
        pTxCharacteristic->setValue("OBSTACLE\n");
        pTxCharacteristic->notify();
      }
    }
    else {
      // Dynamic Speed Logic
      int currentBaseSpeed = BASE_SPEED;
      
      // Calculate Error
      if (s1==1 && s2==1 && s3==1 && s4==1 && s5==1) error = 0;
      else if (s1==0 && s2==0 && s3==1 && s4==0 && s5==0) error = 0;
      else if (s1==0 && s2==1 && s3==1 && s4==0 && s5==0) error = -1;
      else if (s1==0 && s2==1 && s3==0 && s4==0 && s5==0) error = -2;
      else if (s1==1 && s2==1 && s3==0 && s4==0 && s5==0) error = -3;
      else if (s1==1 && s2==0 && s3==0 && s4==0 && s5==0) error = -4;
      else if (s1==0 && s2==0 && s3==1 && s4==1 && s5==0) error = 1;
      else if (s1==0 && s2==0 && s3==0 && s4==1 && s5==0) error = 2;
      else if (s1==0 && s2==0 && s3==0 && s4==1 && s5==1) error = 3;
      else if (s1==0 && s2==0 && s3==0 && s4==0 && s5==1) error = 4;
      else if (s1==0 && s2==0 && s3==0 && s4==0 && s5==0) {
          if (previous_error > 0) error = 5;
          else if (previous_error < 0) error = -5;
      }

      // Brake on corners
      if (abs(error) >= 3) currentBaseSpeed = 50; 
      else currentBaseSpeed = 80;

      P = error;
      I = I + error;
      D = error - previous_error;
      PID_value = (Kp * P) + (Ki * I) + (Kd * D);
      previous_error = error;
 
      rotate_motor(currentBaseSpeed + PID_value, currentBaseSpeed - PID_value);
    }
  }
  // MANUAL MODE
  else {
    if (manualCmd == 'F') rotate_motor(MANUAL_SPEED, MANUAL_SPEED);
    else if (manualCmd == 'B') rotate_motor(-MANUAL_SPEED, -MANUAL_SPEED);
    else if (manualCmd == 'L') rotate_motor(-MANUAL_SPEED, MANUAL_SPEED);
    else if (manualCmd == 'R') rotate_motor(MANUAL_SPEED, -MANUAL_SPEED);
    else rotate_motor(0, 0);
  }

  // BLE Maintenance
  if (!deviceConnected && oldDeviceConnected) {
      delay(500);
      pServer->startAdvertising();
      oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
      oldDeviceConnected = deviceConnected;
  }
  
  delay(5);
}