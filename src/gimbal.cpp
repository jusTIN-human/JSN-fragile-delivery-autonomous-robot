#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <ESP32Servo.h>

Adafruit_MPU6050 mpu;

Servo servoRoll;
Servo servoPitch;

// Pins
const int ROLL_PIN = 18;
const int PITCH_PIN = 19;

// --- Filter Variables ---
float roll_angle = 0;
float pitch_angle = 0;
unsigned long last_time;
float dt; // Time step

void setup() {
  Serial.begin(115200);

  // Initialize MPU
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }
  
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ); // Hardware filter to reduce noise

  // Allocate Servo Timers
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  servoRoll.setPeriodHertz(50);
  servoPitch.setPeriodHertz(50);
  servoRoll.attach(ROLL_PIN, 500, 2400);
  servoPitch.attach(PITCH_PIN, 500, 2400);

  last_time = millis();
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // 1. Calculate Time Step (dt)
  // We need to know exactly how much time passed since the last loop
  // to integrate the gyro data correctly.
  unsigned long current_time = millis();
  dt = (current_time - last_time) / 1000.0; 
  last_time = current_time;

  // 2. Calculate Pitch & Roll from Accelerometer (The "Noisy" absolute value)
  // Added PI to adjust orientation if needed, tweak based on mounting
  float accel_roll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
  float accel_pitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) * 180.0 / PI;

  // 3. Get Gyroscope Rates (The "Smooth" speed)
  // MPU gives radians/second, convert to degrees/second
  float gyro_roll_rate = g.gyro.x * 180.0 / PI;
  float gyro_pitch_rate = g.gyro.y * 180.0 / PI;

  // 4. THE COMPLEMENTARY FILTER
  // Angle = (0.96 * (Angle + Gyro_Rate * dt)) + (0.04 * Accel_Angle)
  // 0.96 keeps it smooth, 0.04 corrects the drift.
  
  roll_angle = 0.96 * (roll_angle + gyro_roll_rate * dt) + 0.04 * accel_roll;
  pitch_angle = 0.96 * (pitch_angle + gyro_pitch_rate * dt) + 0.04 * accel_pitch;

  // 5. Map to Servo (Adjust offsets as needed)
  // Adding 90 to center the angle (since servo 0-180, center is 90)
  int servo_roll_val = map(roll_angle, -90, 90, 0, 180);
  int servo_pitch_val = map(pitch_angle, -90, 90, 0, 180);

  servoRoll.write(constrain(servo_roll_val, 0, 180));
  servoPitch.write(constrain(servo_pitch_val, 0, 180));

  // No delay() here! We want this loop to run as fast as possible.
}