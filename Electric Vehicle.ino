// i hope this works
unsigned long microsPerReading, microsPrevious;

const int motorEncoders[][2] = {{15,16}};

const int motorPins[][2] = {{10,11}};

const int buttonPin = 18;

int counter0 = 0,  direction0 = 0, lut_index0 = 0;
//rotations, meters
float rotations = 0, distanceTraveled = 0, distanceRemaining;

//meters
const float distanceDesired = 5;

float desiredPower = 0, power = 0, finalPower = 0;
//meters, meters, rotations
const float wheelDiameter = 0.092, wheelCircumference = wheelDiameter*3.141592, rotationsPerTick = 1.0/200.0;

void setup(void) {
  Serial.begin(9600);
/*
  while (!Serial)
    delay(10);
*/
  microsPerReading = 1000000 / 208;
  microsPrevious = micros();

  pinMode(buttonPin, INPUT_PULLUP);

  pinMode(motorEncoders[0][0], INPUT_PULLUP);
  pinMode(motorEncoders[0][1], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[0][0]), encoderInterrupt0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(motorEncoders[0][1]), encoderInterrupt0, CHANGE);

  pinMode(motorPins[0][0], OUTPUT);
  pinMode(motorPins[0][1], OUTPUT);
  while(digitalRead(A4)) {
    delay(10);
  }
  delay(1000);
}

void loop() {
  Serial.println("hahahaha");
  unsigned long microsNow;

  microsNow = micros();
  if (microsNow - microsPrevious >= microsPerReading) {
    rotations = (float)counter0*rotationsPerTick;
    distanceTraveled = rotations*wheelCircumference;
    distanceRemaining = distanceDesired - distanceTraveled;
    /*Serial.print(counter0);
    Serial.print(' ');
    Serial.print(rotations, 3);
    Serial.print(' ');
    Serial.print(distanceTraveled, 3);
    Serial.print(' ');*/

    if(distanceRemaining < 2) {
      desiredPower = 0.1;
    } else {
      desiredPower = 1;
    }
    if(distanceRemaining < 0.1) {
      power = distanceRemaining;
      desiredPower = distanceRemaining;
    }
    


    if(desiredPower>0.0002+power) {power+=0.0002;}
    else if(desiredPower<power-0.05) {power-=0.05;}
    if(power>0) {finalPower=0.8*power+0.2;}
    else if(power<0) {finalPower=0.8*power-0.2;}
    else if(power==0) {finalPower=0;}
    motorPower(0,finalPower);
    microsPrevious = microsPrevious + microsPerReading;
    // Serial.println(finalPower,3);
  }
}

void motorPower(int motor, float rawPower) {
  if (rawPower > 1) {rawPower = 1;}
  if (rawPower < -1) {rawPower = -1;}
  float power = rawPower*255;
  if(power >= 0) {
    analogWrite(motorPins[motor][0], power);
    analogWrite(motorPins[motor][1], 0);
  } else {
    analogWrite(motorPins[motor][0], 0);
    analogWrite(motorPins[motor][1],power*-1);
  }
}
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
