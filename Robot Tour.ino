// i hope this works

#include <Adafruit_LSM6DSOX.h>
// #include <Arduino_LSM6DSOX.h>
#include <MadgwickAHRS.h>

Madgwick filter;
unsigned long microsPerReading, microsPrevious, actualMicrosPrevious;
float gxOffset = -0.17875366, gyOffset = -0.162644043, gzOffset = -0.431205466;


const int motorEncoders[][2] = {{16,15},{19,17}};

const int motorPins[][2] = {{10,11},{12,13}};

const int buttonPin = 7;

int counter0 = 0,  direction0 = 0, lut_index0 = 0;
int counter1 = 0,  direction1 = 0, lut_index1 = 0;

int aix, aiy, aiz;
int gix, giy, giz;
float ax, ay, az;
float gx, gy, gz;
float roll, pitch, heading;
float lastRoll, lastPitch, lastHeading;
float rollOffset, pitchOffset, headingOffset;
unsigned long microsNow;

float I[] = {0,0}, P[] = {0,0}, D[] = {0,0};
float lastPos[] = {0,0}, lastLastPos[] = {0,0};
float desiredMotorSpeed[] = {0,0};
float motorSpeed[] = {0,0};
float rotations[] = {0,0};
int step = -1;
float desiredAngle, desiredPos, desiredAngleDif, lastDesiredAngleDif, desiredPosDif;
float lastSpeedError[] = {0,0};
bool turning = false;
float motorPower[] = {0, 0};
float turningModifier[] = {0,0};
// 2.25, 0.95, 4.2
const float kP[] = {0.35, 0.65}, kI = 0.005, kD = 1.5;
const float wiggleOffset = 0.05;
const float MetersToRotations = 0.17;

const float angleStep[] = {0, 90, 0};
const float disStep[] = {-0.25, 0, -0.5};

// Adafruit_LSM6DS3TRC lsm6ds3trc;
Adafruit_LSM6DSOX sox;

void setup(void) {
  Serial.begin(115200);

  // while (!Serial)
  //     delay(10); // will pause Zero, Leonardo, etc until serial console opens

  encoderTest();

  printingThings();

  filter.begin(208);
  microsPerReading = 1000000 / 208;
  microsPrevious = micros();
  actualMicrosPrevious = micros();


  pinMode(motorEncoders[0][0], INPUT_PULLUP);
  pinMode(motorEncoders[0][1], INPUT_PULLUP);
  pinMode(motorEncoders[1][0], INPUT_PULLUP);
  pinMode(motorEncoders[1][1], INPUT_PULLUP);
  pinMode(buttonPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[0][0]), encoderInterrupt0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[0][1]), encoderInterrupt0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[1][0]), encoderInterrupt1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[1][1]), encoderInterrupt1, CHANGE);

  pinMode(motorPins[0][0], OUTPUT);
  pinMode(motorPins[0][1], OUTPUT);
  pinMode(motorPins[1][0], OUTPUT);
  pinMode(motorPins[1][1], OUTPUT);

  //lsm6ds3trc.configInt1(false, false, true); // accelerometer DRDY on INT1
  //lsm6ds3trc.configInt2(false, true, false); // gyro DRDY on INT2
  while (digitalRead(buttonPin) == HIGH) {
    delay(10);
  }
  delay(1000);
  normSensorEvent();
  normSensorEvent();
  normSensorEvent();
  desiredAngle = heading;
  nextStep();
  microsPrevious = micros();
}
bool motor1Dir = false;
void loop() {

  microsNow = micros();
    
  if (microsNow - microsPrevious >= microsPerReading) {
    normSensorEvent();

    motorSpeed[0] = ((rotations[0]-lastPos[0])+(lastPos[0]-lastLastPos[0]))/2*1000000/(micros()-actualMicrosPrevious);
    motorSpeed[1] = ((rotations[1]-lastPos[1])+(lastPos[1]-lastLastPos[1]))/2*1000000/(micros()-actualMicrosPrevious);
    lastLastPos[0] = lastPos[0];
    lastLastPos[1] = lastPos[1];
    lastPos[0] = rotations[0];
    lastPos[1] = rotations[1];
    actualMicrosPrevious = micros();
    
    serialPrint(6);

    const float kFinalTurningSpeed = 0.5;
    const float kFinalSpeedOffset = 0.4;
    const float kMovementSpeed = 0.8;

    desiredAngleDif = desiredAngle-heading;
    desiredPosDif = desiredPos-((rotations[0]+rotations[1])/2);

    if (turning) {
      if (desiredAngleDif > 40) {
        desiredMotorSpeed[0] = -0.7;
        desiredMotorSpeed[1] = 0.7;
      } else if (desiredAngleDif < -40) {
        desiredMotorSpeed[0] = 0.7;
        desiredMotorSpeed[1] = -0.7;
      } else if (abs(desiredAngleDif) < 2 && abs(motorSpeed[0] - motorSpeed[1])/2 < 0.00001) {
        nextStep();
      } else if (desiredAngleDif < 0) {
        desiredMotorSpeed[0] = -desiredAngleDif/40*kFinalTurningSpeed+kFinalSpeedOffset;
        desiredMotorSpeed[1] = desiredAngleDif/40*kFinalTurningSpeed-kFinalSpeedOffset;
      } else {
        desiredMotorSpeed[0] = -desiredAngleDif/40*kFinalTurningSpeed-kFinalSpeedOffset;
        desiredMotorSpeed[1] = desiredAngleDif/40*kFinalTurningSpeed+kFinalSpeedOffset;
      }
    } else {
      float desiredAngleDifModifier = 0.05;
      turningModifier[0] = -desiredAngleDif*desiredAngleDifModifier;
      turningModifier[1] = desiredAngleDif*desiredAngleDifModifier;
      if (desiredPosDif > 1) {
        desiredMotorSpeed[0] = kMovementSpeed;
        desiredMotorSpeed[1] = kMovementSpeed;
      } else if (desiredPosDif < -1) {
        desiredMotorSpeed[0] = -kMovementSpeed;
        desiredMotorSpeed[1] = -kMovementSpeed;
      } else if (desiredPosDif > 0.1) {
        desiredMotorSpeed[0] = desiredPosDif*(kMovementSpeed-kFinalSpeedOffset)+kFinalSpeedOffset;
        desiredMotorSpeed[1] = desiredPosDif*(kMovementSpeed-kFinalSpeedOffset)+kFinalSpeedOffset;
      } else if (desiredPosDif < -0.1) {
        desiredMotorSpeed[0] = desiredPosDif*(kMovementSpeed-kFinalSpeedOffset)-kFinalSpeedOffset;
        desiredMotorSpeed[1] = desiredPosDif*(kMovementSpeed-kFinalSpeedOffset)-kFinalSpeedOffset;
      } else {
        nextStep();
      }
      desiredMotorSpeed[0] += abs(desiredMotorSpeed[0])*turningModifier[0];
      desiredMotorSpeed[1] += abs(desiredMotorSpeed[1])*turningModifier[1];
    }

    motorDrive(0, desiredMotorSpeed[0], motorSpeed[0]);
    motorDrive(1, desiredMotorSpeed[1], motorSpeed[1]);
    
    microsPrevious = microsPrevious + microsPerReading;
  }
}

//Control
void nextStep(void) {
  step++;
  turning = (bool)(disStep[step] == 0);
  I[0] = 0;
  I[1] = 0;
  if (sizeof(disStep) / sizeof(disStep[0]) <= step) {
    while (1) {
      delay(10);
      runMotor(0,0);
      runMotor(1,0);
    }
  }
  desiredAngle -= angleStep[step];
  if (step >= 1 && disStep[step] > 0) {
    desiredPos = (rotations[0]+rotations[1])/2 + disStep[step]/MetersToRotations+wiggleOffset;
  } else if (step >= 1 && disStep[step] < 0) {
    desiredPos = (rotations[0]+rotations[1])/2 + disStep[step]/MetersToRotations-wiggleOffset;
  } else {
     desiredPos = (rotations[0]+rotations[1])/2 + disStep[step]/MetersToRotations;
  }
}

//Motor
void motorDrive(int motor, float desiredSpeed, float speed) {
  P[motor] = kP[motor]*(desiredSpeed);
  D[motor] = kD*(lastSpeedError[motor] - (desiredSpeed-speed));
  lastSpeedError[motor] = desiredSpeed-speed;
  I[motor]+= kI*(desiredSpeed-speed);
  motorPower[motor] = P[motor]+I[motor]+D[motor];
  runMotor(motor, motorPower[motor]);
}
void runMotor(int motor, float rawPower) {
  if (rawPower > 1) {rawPower = 1;}
  if (rawPower < -1) {rawPower = -1;}
  if (motor == 1 && rawPower > 0) {motor1Dir = true;} else {motor1Dir = false;}
  float power = rawPower*255;
  if(power >= 0) {
    analogWrite(motorPins[motor][0], power);
    analogWrite(motorPins[motor][1], 0);
  } else {
    analogWrite(motorPins[motor][0], 0);
    analogWrite(motorPins[motor][1],power*-1);
  }
}

//Encoder
int counter_lut[32] = {
        //Direction = 1
        0, // 00 to 00
       -1, // 00 to 01
       +1, // 00 to 10
       +2, // 00 to 11

       +1, // 01 to 00
        0, // 01 to 01
       +2, // 01 to 10
       -1, // 01 to 11

       -1, // 10 to 00
       +2, // 10 to 01
        0, // 10 to 10
       +1, // 10 to 11

       +2, // 11 to 00
       +1, // 11 to 01
       -1, // 11 to 10
        0, // 11 to 11

        //Direction = 0
        0, // 00 to 00
       -1, // 00 to 01
       +1, // 00 to 10
       -2, // 00 to 11

       +1, // 01 to 00
        0, // 01 to 01
       -2, // 01 to 10
       -1, // 01 to 11

       -1, // 10 to 00
       -2, // 10 to 01
        0, // 10 to 10
       +1, // 10 to 11

       -2, // 11 to 00
       +1, // 11 to 01
       -1, // 11 to 10
        0, // 11 to 11
};
void encoderInterrupt0(void){

    lut_index0 |= digitalRead(motorEncoders[0][0])<<1 | digitalRead(motorEncoders[0][1]);
    counter0 += counter_lut[lut_index0];
    rotations[0] = (float)counter0/(float)585;

    if (counter_lut[lut_index0] == 2 || counter_lut[lut_index0] == -2) {
      Serial.print("A");
    }
    if (counter_lut[lut_index0] != 0){
        direction0 = (counter_lut[lut_index0] > 0) ? 1 : 0;
    }

    //Prepare for next iteration by shifting current state
    //bits to old state bits and also the direction bit
    lut_index0 = ((lut_index0 << 2) & 0b1100) | (direction0<<4);
}
void encoderInterrupt1(void){
    lut_index1 |= digitalRead(motorEncoders[1][1])<<1 | digitalRead(motorEncoders[1][0]);
    counter1 += counter_lut[lut_index1];
    rotations[1] = (float)counter1/(float)585;

    if (counter_lut[lut_index1] == 2 || counter_lut[lut_index1] == -2) {
      Serial.print("A");
    }
    if (counter_lut[lut_index1] != 0){
        direction1 = (counter_lut[lut_index1] > 0) ? 1 : 0;
    }

    //Prepare for next iteration by shifting current state
    //bits to old state bits and also the direction bit
    lut_index1 = ((lut_index1 << 2) & 0b1100) | (direction1<<4);
}

//Gyro
void normSensorEvent() {
  // Get a new normalized sensor event
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;
  sox.getEvent(&accel, &gyro, &temp);
  ax = convertRawAcceleration(accel.acceleration.x);
  ay = convertRawAcceleration(accel.acceleration.y);
  az = convertRawAcceleration(accel.acceleration.z);
  gx = convertRawGyro(gyro.gyro.x) - gxOffset;
  gy = convertRawGyro(gyro.gyro.y) - gyOffset;
  gz = convertRawGyro(gyro.gyro.z) - gzOffset;
  filter.updateIMU(gx, gy, gz, ax, ay, az);

  rollOffset += angleRollover(filter.getRoll(), lastRoll);
  lastRoll = filter.getRoll();
  roll = filter.getRoll()+rollOffset;
  pitchOffset += angleRollover(filter.getPitch(), lastPitch);
  lastPitch = filter.getPitch();
  pitch = filter.getPitch()+pitchOffset;
  headingOffset += angleRollover(filter.getYaw(), lastHeading);
  heading = filter.getYaw()+headingOffset;
  lastHeading = filter.getYaw();
}
float angleRollover(float angle, float lastAngle) {
  float offset = 0;
  if (angle-lastAngle > 180) {
    offset = -360;
  } else if (angle-lastAngle < -180) {
    offset = 360;
  }
  return offset;
}
float convertRawGyro(float gRaw) {
  // converting to degrees
  
  float g = (gRaw * 180) / M_PI;
  return g;
}
float convertRawEncoder(float encoderRaw) {
  float rotations = encoderRaw/(float)585;
  return rotations;
}
float convertRawAcceleration(float aRaw) {
  // 1 g is 9.80665 m/s^2
  
  float a = aRaw / 9.80665;
  return a;
}

//Printing
void serialPrint(int x) {
  if (x == 0) {
    Serial.print(" ");
    Serial.print(gx,6);
    Serial.print(" ");
    Serial.print(gy,6);
    Serial.print(" ");
    Serial.println(gz,6);
    Serial.print(" ");
    Serial.print(ax,3);
    Serial.print(" ");
    Serial.print(ay,3);
    Serial.print(" ");
    Serial.println(az,3);
  } else if (x == 1) {
    Serial.print("Orientation: ");
    Serial.print(heading,1);
    Serial.print(" ");
    Serial.print(pitch,1);
    Serial.print(" ");
    Serial.println(roll,1);
    Serial.print("Wheel angles: ");
    Serial.print(counter0/(float)585, 3);
    Serial.print(" ");
    Serial.println(counter1/(float)585, 3);
  } else if (x == 2) {
    Serial.print(rotations[0]);
    Serial.print(" ");
    Serial.print(rotations[1]);
    Serial.print(" ");
    Serial.print(motorSpeed[0]);
    Serial.print(" ");
    Serial.println(motorSpeed[1]);
  } else if (x == 3) {
    Serial.print(desiredMotorSpeed[0]);
    Serial.print(" ");
    Serial.print(desiredMotorSpeed[1]);
    Serial.print(" ");
    Serial.print(desiredAngleDif);
    Serial.print(" ");
    Serial.print(motorSpeed[0]);
    Serial.print(" ");
    Serial.print(motorSpeed[1]);
    Serial.print(" ");    
    Serial.print(motorPower[0]);
    Serial.print(" ");
    Serial.println(motorPower[1]);
  } else if (x == 4) {
    Serial.print(P[0]);
    Serial.print(" ");
    Serial.print(I[0]);
    Serial.print(" ");
    Serial.print(D[0]);
    Serial.print(" ");
    Serial.println(motorSpeed[0]);
  } else if (x == 5) {
    Serial.println(microsNow-microsPrevious);
  } else if (x == 6) {
    Serial.print(heading);
    Serial.print(" ");
    Serial.print(desiredAngle);
    Serial.print(" ");
    Serial.print(desiredAngleDif);
    Serial.print(" ");
    Serial.print(desiredPosDif);
    Serial.print(" ");
    Serial.print(step);
    Serial.print(" ");
    Serial.println((sizeof(disStep)) / sizeof(disStep[0]));
  }

}
void printingThings(void) {
  sox.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  Serial.print("Accelerometer range set to: ");
  switch (sox.getAccelRange()) {
  case LSM6DS_ACCEL_RANGE_2_G:
    Serial.println("+-2G");
    break;
  case LSM6DS_ACCEL_RANGE_4_G:
    Serial.println("+-4G");
    break;
  case LSM6DS_ACCEL_RANGE_8_G:
    Serial.println("+-8G");
    break;
  case LSM6DS_ACCEL_RANGE_16_G:
    Serial.println("+-16G");
    break;
  }

  sox.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);
  Serial.print("Gyro range set to: ");
  switch (sox.getGyroRange()) {
  case LSM6DS_GYRO_RANGE_125_DPS:
    Serial.println("125 degrees/s");
    break;
  case LSM6DS_GYRO_RANGE_250_DPS:
    Serial.println("250 degrees/s");
    break;
  case LSM6DS_GYRO_RANGE_500_DPS:
    Serial.println("500 degrees/s");
    break;
  case LSM6DS_GYRO_RANGE_1000_DPS:
    Serial.println("1000 degrees/s");
    break;
  case LSM6DS_GYRO_RANGE_2000_DPS:
    Serial.println("2000 degrees/s");
    break;
  case ISM330DHCX_GYRO_RANGE_4000_DPS:
    break; // unsupported range for the DS33
  }

  // sox.setAccelDataRate(LSM6DS_RATE_208_HZ);
  Serial.print("Accelerometer data rate set to: ");
  switch (sox.getAccelDataRate()) {
  case LSM6DS_RATE_SHUTDOWN:
    Serial.println("0 Hz");
    break;
  case LSM6DS_RATE_12_5_HZ:
    Serial.println("12.5 Hz");
    break;
  case LSM6DS_RATE_26_HZ:
    Serial.println("26 Hz");
    break;
  case LSM6DS_RATE_52_HZ:
    Serial.println("52 Hz");
    break;
  case LSM6DS_RATE_104_HZ:
    Serial.println("104 Hz");
    break;
  case LSM6DS_RATE_208_HZ:
    Serial.println("208 Hz");
    break;
  case LSM6DS_RATE_416_HZ:
    Serial.println("416 Hz");
    break;
  case LSM6DS_RATE_833_HZ:
    Serial.println("833 Hz");
    break;
  case LSM6DS_RATE_1_66K_HZ:
    Serial.println("1.66 KHz");
    break;
  case LSM6DS_RATE_3_33K_HZ:
    Serial.println("3.33 KHz");
    break;
  case LSM6DS_RATE_6_66K_HZ:
    Serial.println("6.66 KHz");
    break;
  }

  // sox.setGyroDataRate(LSM6DS_RATE_208_HZ);
  Serial.print("Gyro data rate set to: ");
  switch (sox.getGyroDataRate()) {
  case LSM6DS_RATE_SHUTDOWN:
    Serial.println("0 Hz");
    break;
  case LSM6DS_RATE_12_5_HZ:
    Serial.println("12.5 Hz");
    break;
  case LSM6DS_RATE_26_HZ:
    Serial.println("26 Hz");
    break;
  case LSM6DS_RATE_52_HZ:
    Serial.println("52 Hz");
    break;
  case LSM6DS_RATE_104_HZ:
    Serial.println("104 Hz");
    break;
  case LSM6DS_RATE_208_HZ:
    Serial.println("208 Hz");
    break;
  case LSM6DS_RATE_416_HZ:
    Serial.println("416 Hz");
    break;
  case LSM6DS_RATE_833_HZ:
    Serial.println("833 Hz");
    break;
  case LSM6DS_RATE_1_66K_HZ:
    Serial.println("1.66 KHz");
    break;
  case LSM6DS_RATE_3_33K_HZ:
    Serial.println("3.33 KHz");
    break;
  case LSM6DS_RATE_6_66K_HZ:
    Serial.println("6.66 KHz");
    break;
  }
}
void encoderTest(void) {
  Serial.println("lsm6dsox test!");
  if (!sox.begin_I2C()) {
    Serial.println("Failed to initialize lsm6dsox");
    while (1) {
      delay(10);
    }
  }
  Serial.println("lsm6dsox Found!");
}
