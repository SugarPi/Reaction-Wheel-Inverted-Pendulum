
#include <Wire.h>

const uint8_t MPU_ADDR = 0x68;


//dig pin for encoder A
const int encoderA = 2;
const int encoderB = 3;

//counting the # of pulses
volatile  long pulseCount = 0;
//variable to keep track of time past per reading of # of pulses

//tracking direction of motor spinning
const int dirtPin = 11;
//tracking brakes on motor
const int brakePin = 8;
//variable to control pwm of motor
const int pwmPin = 9;

unsigned long previousRPMTime = 0;

//function to add one to pulseCount every time we call it

void setupPWM() {
  //registers
  TCCR1A = 0;
  TCCR1B = 0;

  // Select Fast PWM mode 14
  //wgm11 -> waveform generation mode
  TCCR1A |= (1 << WGM11);
  TCCR1B |= (1 << WGM12) | (1 << WGM13);

  // Set D9 to inverting PWM
  TCCR1A |= (1 << COM1A1) | (1 << COM1A0);
  // Prescaler = 1
  TCCR1B |= (1 << CS10);

  // PWM frequency = 25 kHz
  ICR1 = 639;

  // Initially 0% duty cycle
  OCR1A = 0;
}

void setup() {


  Serial.begin(115200);
  Wire.begin();

  pinMode(dirtPin, OUTPUT);
  pinMode(brakePin, OUTPUT);
  pinMode(pwmPin, OUTPUT);

  //setting these all to low on startup
  digitalWrite(brakePin, HIGH);
  digitalWrite(pwmPin, LOW);
  digitalWrite(dirtPin, LOW);
  
  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);




  //start MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 failed");
    while (1);
  }

  delay(100);

  // Verify sensor 
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) {
    Serial.println("WHO_AM_I read failed");
    while (1);
  }

  byte identity = Wire.read();

  Serial.print("WHO_AM_I: 0x");
  Serial.println(identity, HEX);

  if (identity != 0x68) {
    Serial.println("Not MPU!");
    while (1);
  }

  // Set accelerometer range to +- 2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    Serial.println("Accelerometer failed");
    while (1);
  }

  // Set gyroscope range to +- 250 /s
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    Serial.println("Gyroscope failed");
    while (1);
  }

  // Enable all accelerometer and gyroscope axes
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6C);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    Serial.println("Axis enable failed");
    while (1);
  }

  Serial.println("MPU6050 ready!");


  //setting up the encoder

  attachInterrupt(digitalPinToInterrupt(encoderA), countPulse, RISING);
  previousRPMTime = millis();
  setupPWM();
}


void countPulse() {
  if(digitalRead(encoderB) == HIGH){
    pulseCount++;
  }
  else{
    pulseCount--;
  }
}


unsigned long previousTime = 0;
//used to take the virst value of acc, so we don't have to start from 0
bool initialized = false;

float filteredAngle = 0;

unsigned long oldPrintTime = 0;

//rotation of motor in rpm, measured every 0.1s
float rpm = 0;

float Kp = 60;
float Kd = 2.2;
//penalizes too fast wheel spin
float Kw = 0.3;
float targetAngle = 0;
//accumulates error in angle
float Ki = 0.1;
float angleErrorIntegral =0;

long motorCommand = 0;



void loop() {
  // Start reading from ACCEL_XOUT_H
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    Serial.println("Register selection failed");
    delay(100);
    return;
  }

  // Read 14 consecutive bytes
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) {
    Serial.println("Sensor read failed");
    delay(100);
    return;
  }

  // Accelerometer
  int16_t axRaw = (Wire.read() << 8) | Wire.read();
  int16_t ayRaw = (Wire.read() << 8) | Wire.read();
  int16_t azRaw = (Wire.read() << 8) | Wire.read();
  // Gyroscope
  int16_t temp = (Wire.read() << 8 | Wire.read());

  int16_t gxRaw = (Wire.read() << 8) | Wire.read();
  int16_t gyRaw = (Wire.read() << 8) | Wire.read();
  int16_t gzRaw = (Wire.read() << 8) | Wire.read();

  // Convert acceleration to g
  //using +- 2g, with 65536 different values,
  //65536 / 4g = 16384.0/g
  float ax = axRaw / 16384.0;
  float ay = ayRaw / 16384.0;
  float az = azRaw / 16384.0;

  // Convert angular velocity to degrees/second
  // +- 250/s
  // 65536 / 500/s = 131/s
  float gx = gxRaw / 131.0;
  float gy = gyRaw / 131.0;
  float gz = gzRaw / 131.0;

  // Print accelerometer
  float angleAcc = atan2(ax, ay) * 180.0 / PI;

  if (!initialized) {
    filteredAngle = angleAcc;
    previousTime = micros();
    initialized = true;
    return;
  }

 //calculating the angles using gyroscope reading
  unsigned long currentTime = micros();
  float dt = (currentTime - previousTime) / 1000000.0;
  float gyroAngleNew = filteredAngle + gz * dt;

  //complementary filter with a = 0.02
  filteredAngle = angleAcc *0.02 + gyroAngleNew *0.98;
  previousTime = currentTime;

  angleErrorIntegral = constrain(angleErrorIntegral, -20.0, 20.0);
  angleErrorIntegral += (targetAngle + 3.0 - filteredAngle) * dt;

  
  //print angle every 50ms 

  //controlling the motor
  unsigned long currentRPMTime = millis();

  if(currentRPMTime - previousRPMTime >= 100){
    //get exact difference in time
    unsigned long elapsed = currentRPMTime - previousRPMTime;
    noInterrupts();
    
    long pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    rpm = pulses * 60000 / (100.0 * elapsed); 
    
    
    previousRPMTime = currentRPMTime;
  }


  float pd = 0;
  pd = Kp *(targetAngle+3.0 - filteredAngle) - Kd * gz - rpm * Kw + Ki * angleErrorIntegral;

  motorCommand = min(abs(pd), 639);


  
  if (pd > 0) {
    digitalWrite(dirtPin, HIGH);
  } 
  else {
    digitalWrite(dirtPin, LOW);
  }
  if(motorCommand > 0.12 * 640){
    OCR1A = round(motorCommand);
    
  }
  else{
    OCR1A = 0;
  }


  
  

  if(micros() - oldPrintTime > 50000){
    // Serial.print("Angle: ");
    // Serial.println(filteredAngle-3.0);

    Serial.print("RPM: ");
    Serial.println(rpm);

    Serial.print(" pd: ");
    Serial.println(pd);

    

    Serial.print("Motor Command: ");
    Serial.println(motorCommand);
    oldPrintTime = micros();
  }
  
  



  
}
