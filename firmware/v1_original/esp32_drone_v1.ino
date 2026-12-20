#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

// Check if Bluetooth is available
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
  #error Bluetooth is not enabled! Please run `make menuconfig` to enable it
#endif

// ESC Pins
#define ESC1_PIN 18  // Front Left (CCW)
#define ESC2_PIN 19  // Front Right (CW)
#define ESC3_PIN 27  // Rear Left (CW)
#define ESC4_PIN 14  // Rear Right (CCW)

// LED Pin for status indication
#define LED_PIN 2

// Throttle settings
#define MIN_THROTTLE 1000
#define MAX_THROTTLE 2000
#define ARM_THROTTLE 1000

// PID Constants - start conservative
#define KP_ROLL 1.0
#define KI_ROLL 0.02
#define KD_ROLL 0.1

#define KP_PITCH 1.0
#define KI_PITCH 0.02
#define KD_PITCH 0.1

// Maximum angle for safety
#define MAX_ANGLE 15.0

// Objects
Servo esc1, esc2, esc3, esc4;
BluetoothSerial SerialBT;
Adafruit_MPU6050 mpu;

// Variables for orientation
float roll = 0, pitch = 0;
float gyroRollRate = 0, gyroPitchRate = 0, gyroYawRate = 0;
float accelRoll = 0, accelPitch = 0;
float targetRoll = 0, targetPitch = 0;
float gyroRollOffset = 0, gyroPitchOffset = 0, gyroYawOffset = 0;

// PID variables
float errorRoll = 0, errorPitch = 0;
float previousErrorRoll = 0, previousErrorPitch = 0;
float integralRoll = 0, integralPitch = 0;
float derivativeRoll = 0, derivativePitch = 0;
float outputRoll = 0, outputPitch = 0;

// Control variables
int baseThrottle = ARM_THROTTLE;
int throttle1 = ARM_THROTTLE, throttle2 = ARM_THROTTLE;
int throttle3 = ARM_THROTTLE, throttle4 = ARM_THROTTLE;

// State variables
bool isArmed = false;
bool isMpuConnected = false;
bool isCalibrated = false;
unsigned long lastReceiveTime = 0;
unsigned long currentTime = 0, previousTime = 0;
float deltaTime = 0;

void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  delay(500);
  Serial.println("\nESP32 Drone Controller Starting...");
  
  // Initialize LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  
  // Initialize Bluetooth
  SerialBT.begin("ESP32_Drone");
  Serial.println("Bluetooth initialized, device name: ESP32_Drone");
  
  // Initialize I2C and MPU6050
  Wire.begin();
  if (mpu.begin()) {
    Serial.println("MPU6050 initialized successfully");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    isMpuConnected = true;
    
    // Calibrate gyro
    calibrateGyro();
  } else {
    Serial.println("Failed to find MPU6050 chip");
    isMpuConnected = false;
    blinkLED(5); // Error indication
  }
  
  // Initialize ESCs
  initializeESCs();
  
  // Ready to go
  Serial.println("System Ready - DISARMED");
  blinkLED(3);  // 3 blinks indicate ready
}

void calibrateGyro() {
  if (!isMpuConnected) return;
  
  Serial.println("Calibrating gyro, keep drone still...");
  blinkLED(2);
  
  float gyroXsum = 0, gyroYsum = 0, gyroZsum = 0;
  int samples = 200;
  
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    gyroXsum += g.gyro.x;
    gyroYsum += g.gyro.y;
    gyroZsum += g.gyro.z;
    
    delay(5);
  }
  
  gyroRollOffset = gyroXsum / samples;
  gyroPitchOffset = gyroYsum / samples;
  gyroYawOffset = gyroZsum / samples;
  
  Serial.printf("Gyro calibration complete. Offsets - Roll: %.4f, Pitch: %.4f, Yaw: %.4f\n", 
                gyroRollOffset, gyroPitchOffset, gyroYawOffset);
  
  isCalibrated = true;
}

void initializeESCs() {
  Serial.println("Initializing ESCs...");
  
  // Attach ESCs
  esc1.attach(ESC1_PIN, MIN_THROTTLE, MAX_THROTTLE);
  esc2.attach(ESC2_PIN, MIN_THROTTLE, MAX_THROTTLE);
  esc3.attach(ESC3_PIN, MIN_THROTTLE, MAX_THROTTLE);
  esc4.attach(ESC4_PIN, MIN_THROTTLE, MAX_THROTTLE);
  
  // Set to minimum throttle
  esc1.writeMicroseconds(ARM_THROTTLE);
  esc2.writeMicroseconds(ARM_THROTTLE);
  esc3.writeMicroseconds(ARM_THROTTLE);
  esc4.writeMicroseconds(ARM_THROTTLE);
  
  Serial.println("ESCs initialized");
  delay(1000);
}

void blinkLED(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
}

void readMPU() {
  if (!isMpuConnected) return;
  
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  
  // Get gyro rates with offsets
  gyroRollRate = g.gyro.x - gyroRollOffset;
  gyroPitchRate = g.gyro.y - gyroPitchOffset;
  gyroYawRate = g.gyro.z - gyroYawOffset;
  
  // Calculate angles from accelerometer
  accelRoll = atan2(a.acceleration.y, a.acceleration.z) * 180.0 / PI;
  accelPitch = atan2(-a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + 
                     a.acceleration.z * a.acceleration.z)) * 180.0 / PI;
  
  // Complementary filter (98% gyro, 2% accelerometer)
  roll = 0.98 * (roll + gyroRollRate * deltaTime) + 0.02 * accelRoll;
  pitch = 0.98 * (pitch + gyroPitchRate * deltaTime) + 0.02 * accelPitch;
}

void calculatePID() {
  // Calculate errors
  errorRoll = targetRoll - roll;
  errorPitch = targetPitch - pitch;
  
  // Calculate integral (with anti-windup)
  integralRoll = constrain(integralRoll + errorRoll * deltaTime, -10, 10);
  integralPitch = constrain(integralPitch + errorPitch * deltaTime, -10, 10);
  
  // Calculate derivative
  derivativeRoll = (errorRoll - previousErrorRoll) / deltaTime;
  derivativePitch = (errorPitch - previousErrorPitch) / deltaTime;
  
  // Save current errors for next iteration
  previousErrorRoll = errorRoll;
  previousErrorPitch = errorPitch;
  
  // Calculate PID outputs
  outputRoll = KP_ROLL * errorRoll + KI_ROLL * integralRoll + KD_ROLL * derivativeRoll;
  outputPitch = KP_PITCH * errorPitch + KI_PITCH * integralPitch + KD_PITCH * derivativePitch;
  
  // Limit outputs for safety
  outputRoll = constrain(outputRoll, -100, 100);
  outputPitch = constrain(outputPitch, -100, 100);
}

void calculateMotorOutputs() {
  // Motor mixing algorithm
  // M1: Front Left (CCW)  - pitch-, roll+
  // M2: Front Right (CW)  - pitch-, roll-
  // M3: Rear Left (CW)    - pitch+, roll+
  // M4: Rear Right (CCW)  - pitch+, roll-
  
  throttle1 = baseThrottle - outputPitch + outputRoll;
  throttle2 = baseThrottle - outputPitch - outputRoll;
  throttle3 = baseThrottle + outputPitch + outputRoll;
  throttle4 = baseThrottle + outputPitch - outputRoll;
  
  // Constrain throttle values
  throttle1 = constrain(throttle1, ARM_THROTTLE, MAX_THROTTLE);
  throttle2 = constrain(throttle2, ARM_THROTTLE, MAX_THROTTLE);
  throttle3 = constrain(throttle3, ARM_THROTTLE, MAX_THROTTLE);
  throttle4 = constrain(throttle4, ARM_THROTTLE, MAX_THROTTLE);
}

void writeToESCs() {
  if (isArmed) {
    esc1.writeMicroseconds(throttle1);
    esc2.writeMicroseconds(throttle2);
    esc3.writeMicroseconds(throttle3);
    esc4.writeMicroseconds(throttle4);
  } else {
    esc1.writeMicroseconds(ARM_THROTTLE);
    esc2.writeMicroseconds(ARM_THROTTLE);
    esc3.writeMicroseconds(ARM_THROTTLE);
    esc4.writeMicroseconds(ARM_THROTTLE);
  }
}

void armDrone() {
  if (!isArmed) {
    Serial.println("Arming drone...");
    
    // Reset PID variables
    integralRoll = 0;
    integralPitch = 0;
    
    // Set minimum throttle
    baseThrottle = ARM_THROTTLE;
    
    // Set armed state
    isArmed = true;
    
    // Visual indication
    blinkLED(2);
    
    Serial.println("Drone ARMED");
    SerialBT.println("STATUS:ARMED");
  }
}

void disarmDrone() {
  if (isArmed) {
    Serial.println("Disarming drone...");
    
    // Set minimum throttle
    baseThrottle = ARM_THROTTLE;
    
    // Write to ESCs
    esc1.writeMicroseconds(ARM_THROTTLE);
    esc2.writeMicroseconds(ARM_THROTTLE);
    esc3.writeMicroseconds(ARM_THROTTLE);
    esc4.writeMicroseconds(ARM_THROTTLE);
    
    // Set armed state
    isArmed = false;
    
    // Visual indication
    blinkLED(3);
    
    Serial.println("Drone DISARMED");
    SerialBT.println("STATUS:DISARMED");
  }
}

void checkFailsafe() {
  // Check if we've lost communication
  if (millis() - lastReceiveTime > 500 && isArmed) {
    Serial.println("FAILSAFE: Communication lost!");
    
    // Gradually reduce throttle
    baseThrottle = constrain(baseThrottle - 5, ARM_THROTTLE, MAX_THROTTLE);
    
    // If throttle is at minimum, disarm
    if (baseThrottle <= ARM_THROTTLE + 50) {
      disarmDrone();
    }
  }
}

void processBluetoothCommand() {
  if (SerialBT.available()) {
    String data = SerialBT.readStringUntil('\n');
    data.trim();
    
    // Update last receive time
    lastReceiveTime = millis();
    
    Serial.print("Received: ");
    Serial.println(data);
    
    if (data == "ARM") {
      armDrone();
    } 
    else if (data == "DISARM") {
      disarmDrone();
    }
    else if (data == "CALIBRATE") {
      if (!isArmed) {
        calibrateGyro();
      } else {
        SerialBT.println("ERROR:Cannot calibrate while armed");
      }
    }
    else if (data.startsWith("THROTTLE:")) {
      if (isArmed) {
        int newThrottle = data.substring(9).toInt();
        baseThrottle = constrain(newThrottle, ARM_THROTTLE, MAX_THROTTLE);
        Serial.printf("Base throttle set to: %d\n", baseThrottle);
      }
    }
    else if (data.startsWith("JOYSTICK:")) {
      // Format: "JOYSTICK:Lx,Ly,Rx,Ry"
      data = data.substring(9); // Remove "JOYSTICK:"
      
      int firstComma = data.indexOf(',');
      int secondComma = data.indexOf(',', firstComma + 1);
      int thirdComma = data.indexOf(',', secondComma + 1);
      
      if (firstComma > 0 && secondComma > 0 && thirdComma > 0) {
        float lx = data.substring(0, firstComma).toFloat();
        float ly = data.substring(firstComma + 1, secondComma).toFloat();
        float rx = data.substring(secondComma + 1, thirdComma).toFloat();
        float ry = data.substring(thirdComma + 1).toFloat();
        
        // Map joystick values to drone controls
        if (isArmed) {
          // Left stick Y: throttle (inverted)
          baseThrottle = map(ly, 100, -100, ARM_THROTTLE, MAX_THROTTLE);
          
          // Right stick: pitch and roll targets
          targetRoll = map(rx, -100, 100, -MAX_ANGLE, MAX_ANGLE);
          targetPitch = map(ry, -100, 100, -MAX_ANGLE, MAX_ANGLE);
          
          Serial.printf("Controls: Throttle:%d, Target Roll:%.1f, Target Pitch:%.1f\n", 
                        baseThrottle, targetRoll, targetPitch);
        }
      }
    }
  }
}

void sendTelemetry() {
  static unsigned long lastTelemetryTime = 0;
  
  // Send telemetry every 200ms
  if (millis() - lastTelemetryTime > 200) {
    SerialBT.printf("TELEMETRY:%.2f,%.2f,%d,%d,%d,%d\n", 
                    roll, pitch, throttle1, throttle2, throttle3, throttle4);
    lastTelemetryTime = millis();
  }
}

void loop() {
  // Calculate delta time
  currentTime = millis();
  deltaTime = (currentTime - previousTime) / 1000.0; // Convert to seconds
  previousTime = currentTime;
  
  // Process Bluetooth commands
  processBluetoothCommand();
  
  // Read sensor data
  readMPU();
  
  // Check failsafe
  checkFailsafe();
  
  // Only run PID if armed and MPU is connected
  if (isArmed && isMpuConnected) {
    calculatePID();
    calculateMotorOutputs();
  } else {
    // Set all motors to minimum
    throttle1 = throttle2 = throttle3 = throttle4 = ARM_THROTTLE;
  }
  
  // Write to ESCs
  writeToESCs();
  
  // Send telemetry
  sendTelemetry();
  
  // Debug output
  static unsigned long lastDebugTime = 0;
  if (currentTime - lastDebugTime > 1000) {  // Print once per second
    Serial.printf("Roll:%.2f Pitch:%.2f\n", roll, pitch);
    Serial.printf("Throttle: %d Motors: %d %d %d %d\n", 
                  baseThrottle, throttle1, throttle2, throttle3, throttle4);
    lastDebugTime = currentTime;
  }
  
  // Status LED
  if (isArmed) {
    // Blink quickly when armed
    digitalWrite(LED_PIN, (currentTime % 500) < 250);
  } else {
    // Blink slowly when disarmed
    digitalWrite(LED_PIN, (currentTime % 2000) < 1000);
  }
  
  // Small delay to prevent CPU hogging
  delay(10);
}