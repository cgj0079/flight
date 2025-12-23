#include <Servo.h>
#include <Wire.h>
#include <MPU6050.h>

Servo aileron;
Servo elevator;
Servo rudder;
Servo throttle;

MPU6050 mpu;

#define CH1_PIN 2
#define CH2_PIN 3
#define CH3_PIN 4
#define CH4_PIN 5

#define AILERON_PIN 6
#define ELEVATOR_PIN 7
#define RUDDER_PIN 8
#define THROTTLE_PIN 9

volatile unsigned long ch1_start = 0;
volatile unsigned long ch2_start = 0;
volatile unsigned long ch3_start = 0;
volatile unsigned long ch4_start = 0;

volatile int ch1_value = 1500;
volatile int ch2_value = 1500;
volatile int ch3_value = 1000;
volatile int ch4_value = 1500;

float roll = 0;
float pitch = 0;
float yaw = 0;
float yaw_target = 0;

float kp_roll = 1.5;
float ki_roll = 0.01;
float kd_roll = 0.5;

float kp_pitch = 1.5;
float ki_pitch = 0.01;
float kd_pitch = 0.5;

float kp_yaw = 2.0;
float ki_yaw = 0.02;
float kd_yaw = 0.3;

float roll_error = 0, roll_prev_error = 0, roll_integral = 0;
float pitch_error = 0, pitch_prev_error = 0, pitch_integral = 0;
float yaw_error = 0, yaw_prev_error = 0, yaw_integral = 0;

#define MAX_BANK_ANGLE 45.0
#define MAX_PITCH_ANGLE 30.0
#define DEADBAND 50
#define YAW_RATE_LIMIT 30.0

unsigned long last_time = 0;

void setup() {
  Serial.begin(115200);
  
  aileron.attach(AILERON_PIN);
  elevator.attach(ELEVATOR_PIN);
  rudder.attach(RUDDER_PIN);
  throttle.attach(THROTTLE_PIN);
  
  pinMode(CH1_PIN, INPUT);
  pinMode(CH2_PIN, INPUT);
  pinMode(CH3_PIN, INPUT);
  pinMode(CH4_PIN, INPUT);
  
  attachInterrupt(digitalPinToInterrupt(CH1_PIN), ch1_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH2_PIN), ch2_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH3_PIN), ch3_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH4_PIN), ch4_isr, CHANGE);
  
  Wire.begin();
  mpu.initialize();
  
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 연결 실패!");
    while(1);
  }
  
  mpu.CalibrateAccel(6);
  mpu.CalibrateGyro(6);
  
  Serial.println("시스템 준비 완료");
  last_time = millis();
}

void loop() {
  unsigned long current_time = millis();
  float dt = (current_time - last_time) / 1000.0;
  last_time = current_time;
  
  readSensorData();
  
  int aileron_input = ch1_value;
  int elevator_input = ch2_value;
  int throttle_input = ch3_value;
  int rudder_input = ch4_value;
  
  int aileron_output;
  int elevator_output;
  int rudder_output;
  
  if (abs(aileron_input - 1500) < DEADBAND) {
    roll_error = 0 - roll;
    roll_integral += roll_error * dt;
    roll_integral = constrain(roll_integral, -100, 100);
    
    float roll_derivative = (roll_error - roll_prev_error) / dt;
    float roll_correction = kp_roll * roll_error + ki_roll * roll_integral + kd_roll * roll_derivative;
    
    aileron_output = 1500 + (int)roll_correction;
    roll_prev_error = roll_error;
  } else {
    float target_roll = map(aileron_input, 1000, 2000, -MAX_BANK_ANGLE, MAX_BANK_ANGLE);
    
    if ((roll > MAX_BANK_ANGLE && aileron_input > 1500) || 
        (roll < -MAX_BANK_ANGLE && aileron_input < 1500)) {
      roll_error = roll > 0 ? MAX_BANK_ANGLE - roll : -MAX_BANK_ANGLE - roll;
      roll_integral += roll_error * dt;
      roll_integral = constrain(roll_integral, -100, 100);
      
      float roll_derivative = (roll_error - roll_prev_error) / dt;
      float roll_correction = kp_roll * roll_error + ki_roll * roll_integral + kd_roll * roll_derivative;
      
      aileron_output = 1500 + (int)roll_correction;
      roll_prev_error = roll_error;
    } else {
      aileron_output = aileron_input;
      roll_integral = 0;
      roll_prev_error = 0;
    }
  }
  
  if (abs(elevator_input - 1500) < DEADBAND) {
    pitch_error = 0 - pitch;
    pitch_integral += pitch_error * dt;
    pitch_integral = constrain(pitch_integral, -100, 100);
    
    float pitch_derivative = (pitch_error - pitch_prev_error) / dt;
    float pitch_correction = kp_pitch * pitch_error + ki_pitch * pitch_integral + kd_pitch * pitch_derivative;
    
    elevator_output = 1500 + (int)pitch_correction;
    pitch_prev_error = pitch_error;
  } else {
    float target_pitch = map(elevator_input, 1000, 2000, -MAX_PITCH_ANGLE, MAX_PITCH_ANGLE);
    
    if ((pitch > MAX_PITCH_ANGLE && elevator_input > 1500) || 
        (pitch < -MAX_PITCH_ANGLE && elevator_input < 1500)) {
      pitch_error = pitch > 0 ? MAX_PITCH_ANGLE - pitch : -MAX_PITCH_ANGLE - pitch;
      pitch_integral += pitch_error * dt;
      pitch_integral = constrain(pitch_integral, -100, 100);
      
      float pitch_derivative = (pitch_error - pitch_prev_error) / dt;
      float pitch_correction = kp_pitch * pitch_error + ki_pitch * pitch_integral + kd_pitch * pitch_derivative;
      
      elevator_output = 1500 + (int)pitch_correction;
      pitch_prev_error = pitch_error;
    } else {
      elevator_output = elevator_input;
      pitch_integral = 0;
      pitch_prev_error = 0;
    }
  }
  
  if (abs(rudder_input - 1500) < DEADBAND) {
    yaw_error = yaw_target - yaw;
    
    while (yaw_error > 180) yaw_error -= 360;
    while (yaw_error < -180) yaw_error += 360;
    
    yaw_integral += yaw_error * dt;
    yaw_integral = constrain(yaw_integral, -100, 100);
    
    float yaw_derivative = (yaw_error - yaw_prev_error) / dt;
    float yaw_correction = kp_yaw * yaw_error + ki_yaw * yaw_integral + kd_yaw * yaw_derivative;
    
    rudder_output = 1500 + (int)yaw_correction;
    yaw_prev_error = yaw_error;
  } else {
    float yaw_rate_input = map(rudder_input, 1000, 2000, -YAW_RATE_LIMIT, YAW_RATE_LIMIT);
    
    yaw_target += yaw_rate_input * dt;
    
    while (yaw_target > 360) yaw_target -= 360;
    while (yaw_target < 0) yaw_target += 360;
    
    rudder_output = rudder_input;
    yaw_integral = 0;
    yaw_prev_error = 0;
  }
  
  aileron_output = constrain(aileron_output, 1000, 2000);
  elevator_output = constrain(elevator_output, 1000, 2000);
  rudder_output = constrain(rudder_output, 1000, 2000);
  
  aileron.writeMicroseconds(aileron_output);
  elevator.writeMicroseconds(elevator_output);
  rudder.writeMicroseconds(rudder_output);
  throttle.writeMicroseconds(throttle_input);
  
  if (current_time % 200 < 20) {
    Serial.print("Roll: "); Serial.print(roll);
    Serial.print(" | Pitch: "); Serial.print(pitch);
    Serial.print(" | Yaw: "); Serial.print(yaw);
    Serial.print(" | Yaw Target: "); Serial.println(yaw_target);
  }
  
  delay(10);
}

void readSensorData() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  
  float accel_roll = atan2(ay, az) * 180.0 / PI;
  float accel_pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0 / PI;
  
  float gyro_roll_rate = gx / 131.0;
  float gyro_pitch_rate = gy / 131.0;
  float gyro_yaw_rate = gz / 131.0;
  
  float alpha = 0.96;
  roll = alpha * (roll + gyro_roll_rate * 0.01) + (1 - alpha) * accel_roll;
  pitch = alpha * (pitch + gyro_pitch_rate * 0.01) + (1 - alpha) * accel_pitch;
  
  yaw += gyro_yaw_rate * 0.01;
  
  while (yaw > 360) yaw -= 360;
  while (yaw < 0) yaw += 360;
}

void ch1_isr() {
  if (digitalRead(CH1_PIN) == HIGH) {
    ch1_start = micros();
  } else {
    ch1_value = constrain(micros() - ch1_start, 1000, 2000);
  }
}

void ch2_isr() {
  if (digitalRead(CH2_PIN) == HIGH) {
    ch2_start = micros();
  } else {
    ch2_value = constrain(micros() - ch2_start, 1000, 2000);
  }
}

void ch3_isr() {
  if (digitalRead(CH3_PIN) == HIGH) {
    ch3_start = micros();
  } else {
    ch3_value = constrain(micros() - ch3_start, 1000, 2000);
  }
}

void ch4_isr() {
  if (digitalRead(CH4_PIN) == HIGH) {
    ch4_start = micros();
  } else {
    ch4_value = constrain(micros() - ch4_start, 1000, 2000);
  }
}