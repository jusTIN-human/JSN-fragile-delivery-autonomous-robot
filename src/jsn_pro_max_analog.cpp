#include<Arduino.h>
#include<BLEDevice.h>
#include<BLEServer.h>
#include<BLEUtils.h>
#include<BLE2902.h>

// --- PIN DEFINITIONS ---
#define ain1 21 
#define ain2 22 
#define bin1 19 
#define bin2 18 
#define pwma 23 
#define pwmb 5 

#define cin1 27 
#define cin2 26 
#define din1 33 
#define din2 12 
#define pwmc 25 
#define pwmd 13 

// IR SENSORS (Must be connected to Analog Output Pin on sensor)
#define IR_1 36 
#define IR_2 39 
#define IR_3 34 
#define IR_4 35 
#define IR_5 32 

// *** NEW SETTING: SENSITIVITY ***
// Values are 0 to 4095. 
// White is usually LOW (<1000). Black is usually HIGH (>3000).
// 2000 is a good middle ground.
int THRESHOLD = 2000; 

// BLE UUIDs
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E" 
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// --- PID VARIABLES ---
float Kp = 25.0; 
float Ki = 0.0; 
float Kd = 15.0; 
float error = 0, P = 0, I = 0, D = 0, PID_value = 0;
float previous_error = 0;

int BASE_SPEED = 120;     // Calibrated Speed
int MANUAL_SPEED = 150; 

BLEServer *pServer = NULL;
BLECharacteristic *pTxCharacteristic; 
bool deviceConnected = false;
bool oldDeviceConnected = false;
int driveMode = 0; 
char manualCmd = 'S'; 

// --- MOTOR CONTROL ---
void rotate_motor(int speedLeft, int speedRight) {
  speedLeft = constrain(speedLeft, -255, 255);
  speedRight = constrain(speedRight, -255, 255);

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

// --- BLE CALLBACKS ---
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) { deviceConnected = true; };
    void onDisconnect(BLEServer* pServer) { deviceConnected = false; }
};

class MyCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String rxValue = String(pCharacteristic->getValue().c_str());
      if (rxValue.length() > 0) {
        if (rxValue.indexOf("!B11") != -1) { driveMode = 1; Serial.println("MODE: AUTO"); }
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
  
  // Note: analogRead doesn't strictly need pinMode, but INPUT is fine
  pinMode(IR_1, INPUT); pinMode(IR_2, INPUT); pinMode(IR_3, INPUT);
  pinMode(IR_4, INPUT); pinMode(IR_5, INPUT);

  BLEDevice::init("TOYOTA HILUX");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE);
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  pServer->getAdvertising()->addServiceUUID(SERVICE_UUID);
  pServer->getAdvertising()->start();
  
  Serial.println("System Ready.");
}

void loop() {
  
  // --- 1. READ SENSORS (ANALOG) ---
  int raw1 = analogRead(IR_1);
  int raw2 = analogRead(IR_2);
  int raw3 = analogRead(IR_3);
  int raw4 = analogRead(IR_4);
  int raw5 = analogRead(IR_5);

  // --- 2. CONVERT TO DIGITAL (1/0) USING THRESHOLD ---
  // If reading > 2000, it's Black (1). Else it's White (0).
  int s1 = (raw1 > THRESHOLD) ? 1 : 0;
  int s2 = (raw2 > THRESHOLD) ? 1 : 0;
  int s3 = (raw3 > THRESHOLD) ? 1 : 0;
  int s4 = (raw4 > THRESHOLD) ? 1 : 0;
  int s5 = (raw5 > THRESHOLD) ? 1 : 0;

  // --- DEBUG PRINT (To help you calibrate) ---
  // This shows the RAW numbers so you can adjust THRESHOLD
  Serial.print("Raw: ");
  Serial.print(raw1); Serial.print(" ");
  Serial.print(raw2); Serial.print(" ");
  Serial.print(raw3); Serial.print(" ");
  Serial.print(raw4); Serial.print(" ");
  Serial.print(raw5); Serial.print(" | Logic: ");
  Serial.print(s1); Serial.print(s2); Serial.print(s3); Serial.print(s4); Serial.println(s5);

  if (driveMode == 1) {
    if ((s1==1) && (s2==1) && (s3==1) && (s4==1) && (s5==1)) error = 0;
    else if ((s1==0) && (s2==0) && (s3==1) && (s4==0) && (s5==0)) error = 0;
    else if ((s1==0) && (s2==1) && (s3==1) && (s4==0) && (s5==0)) error = -1;
    else if ((s1==0) && (s2==1) && (s3==0) && (s4==0) && (s5==0)) error = -2;
    else if ((s1==1) && (s2==1) && (s3==0) && (s4==0) && (s5==0)) error = -3;
    else if ((s1==1) && (s2==0) && (s3==0) && (s4==0) && (s5==0)) error = -4;
    else if ((s1==0) && (s2==0) && (s3==1) && (s4==1) && (s5==0)) error = 1;
    else if ((s1==0) && (s2==0) && (s3==0) && (s4==1) && (s5==0)) error = 2;
    else if ((s1==0) && (s2==0) && (s3==0) && (s4==1) && (s5==1)) error = 3;
    else if ((s1==0) && (s2==0) && (s3==0) && (s4==0) && (s5==1)) error = 4;
    else if ((s1==0) && (s2==0) && (s3==0) && (s4==0) && (s5==0)) {
        if (previous_error > 0) error = 5;
        else if (previous_error < 0) error = -5;
    }

    P = error;
    I = I + error;
    D = error - previous_error;
    PID_value = (Kp * P) + (Ki * I) + (Kd * D);
    previous_error = error;

    int leftSpeed = BASE_SPEED + PID_value;
    int rightSpeed = BASE_SPEED - PID_value;
    rotate_motor(leftSpeed, rightSpeed);
  }
  else {
    if (manualCmd == 'F') rotate_motor(MANUAL_SPEED, MANUAL_SPEED);
    else if (manualCmd == 'B') rotate_motor(-MANUAL_SPEED, -MANUAL_SPEED);
    else if (manualCmd == 'L') rotate_motor(-MANUAL_SPEED, MANUAL_SPEED);
    else if (manualCmd == 'R') rotate_motor(MANUAL_SPEED, -MANUAL_SPEED);
    else rotate_motor(0, 0);
  }

  if (!deviceConnected && oldDeviceConnected) {
      delay(500); 
      pServer->startAdvertising(); 
      oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
      oldDeviceConnected = deviceConnected;
  }
  
  delay(50); 
}