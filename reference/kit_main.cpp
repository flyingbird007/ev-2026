/**********************************************
REFERENCE ONLY - NOT BUILT (outside build_src_filter)
Original Unphayzed Electric Champion Kit code 2026-2027, as tested.
THIS CODE IS NOT LEGAL FOR COMPETITOR USE PER RULE 3.l
*********************************************/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

//FUNCTION DECLARATIONS FOR PLATFORMIO------------------------------------
void ai0();
void ai1();
double getEncoderValue(double TD, double WD);


//LCD SETUP------------------------------------
LiquidCrystal_I2C lcd(0x27, 16, 2);  // Set the LCD I2C address


//MOTOR DRIVER PINS+SETUP------------------------------------
#define IN1 9 // define in1 pin on DRV8833 
#define IN2 10 // define in2 pin on DRV8833 
#define POLARITY 1 //Switch to -1 if vehicle traveling in opposite direction as intended

//ENCODER PINS------------------------------------
#define ENCA 2
#define ENCB 3

//PUSH BUTTON PINS------------------------------------
#define StartButtonPin 6

//ENCODER VARIABLES------------------------------------
volatile long counter = 0;  //This variable will increase or decrease depending on the rotation of encoder
volatile unsigned long temp;

//MOVEMENT VARIABLES------------------------------------
double VehicleLength = 74.25; //Lend of vehicle from Bottle pusher to MP. This needs to be subtracted fro BL dist to get correct movements.
double BottleLineDist = 200.00 - VehicleLength; // Distance of the Bottle Line FROM the Target Distance in cm 3m = 300 cm, 5m = 100 cm
double TargetDistance = 660.00; // Target Distance in cm 9m = 900 cm, 5m = 500 cm
double wheelDiameter = 7.30; // Wheel Diameter is 2in which equals 5.08 cm (original kit wheel; updated wheel diameter is 7.30 cm)
double EncoderPPR = 1200; // Encoder Pulses Per Rev; Adjust as needed
double BottleLineSlowDownDistance = TargetDistance + BottleLineDist - 100.00; // Distance at which the vehicle begins to slow down; Adjust as needed
double TargetSlowDownDistance = TargetDistance + 50.00; // Distance at which the vehicle begins to slow down; Adjust as needed

double wheelCircumfrence = wheelDiameter * 3.14159;


//INITIAL SPEED VARIABLES------------------------------------
double BottleStartPosition = 200.0; // Initial bottle position from Start Point in cm
double BottleContactBuffer = 0.0; // Additional distance before accelerating after bottle contact
double BottleContactDistance = BottleStartPosition - VehicleLength + BottleContactBuffer;

double ApproachMotorSpeed = 150; // Constant motor PWM before reaching the bottle
double PushMotorSpeed = 250; // Original maximum forward motor PWM after reaching the bottle


bool SBpressed = false;
bool moved = false;
bool slowed = false;
bool reachedBottleLine = false;
bool revsersed = false;
bool slowed2 = false;
bool reachedTargetDistance = false;

double targetEncoderValue;
double bottleLineEncoderValue;
double slowDownEncoderValue1;
double slowDownEncoderValue2;
double TargetDistMult;
double rotations;
double motorSpeed;
double minSlowDownEncoderValue;
double maxSlowDownEncoderValue;

//TIME VARIABLES------------------------------------
double TimeDelaySec = 5.0; //Time delay after start button is pressed

unsigned long startTime;
unsigned long endTime;
double milisTime;
double runTime;


void setup() {

  Serial.begin(9600);
  Serial.println("Entered Setup");

  //MOTOR SETUP----------------------------------------------------
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  Serial.println("Motor Setup Complete");

  //LCD SETUP----------------------------------------------------

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0,0);
  lcd.print("Tgt Dst: ");
  lcd.setCursor(9, 0);
  lcd.print(TargetDistance/100.00);
  lcd.print("m");
  lcd.setCursor(0,1);
  lcd.print("BtLn Dst: ");
  lcd.setCursor(10, 1);
  lcd.print(BottleLineDist/100.00);
  lcd.print("m");


  Serial.println("LCD Setup Complete");

  //BUTTON SETUP----------------------------------------------------

  pinMode(StartButtonPin, INPUT);
  digitalWrite(StartButtonPin, HIGH); //enable pullups to make pin high

  Serial.println("Button Setup Complete");

  //ENCODER SETUP----------------------------------------------------

  pinMode(ENCA, INPUT);           // set pin to input
  pinMode(ENCB, INPUT);           // set pin to input

  digitalWrite(ENCA, HIGH);       // turn on pullup resistors
  digitalWrite(ENCB, HIGH);       // turn on pullup resistors

  //Setting up interrupt
  //A rising pulse from encodenren activated ai0(). AttachInterrupt 0 is DigitalPin nr 2 on moust Arduino.
  attachInterrupt(0, ai0, RISING);

  //B rising pulse from encodenren activated ai1(). AttachInterrupt 1 is DigitalPin nr 3 on moust Arduino.
  attachInterrupt(1, ai1, RISING);

  Serial.println("Encoder Setup Complete");

  //TARGET ENCODER VALUES SETUP----------------------------------------------------

  targetEncoderValue = getEncoderValue(TargetDistance, wheelDiameter);
  bottleLineEncoderValue = getEncoderValue((TargetDistance+BottleLineDist), wheelDiameter);
  slowDownEncoderValue1 = getEncoderValue(BottleLineSlowDownDistance, wheelDiameter); // forward: slow 100 cm before bottle line
  slowDownEncoderValue2 = getEncoderValue(TargetSlowDownDistance, wheelDiameter);     // reverse: slow 50 cm before target
  maxSlowDownEncoderValue = bottleLineEncoderValue * 1.5;
  minSlowDownEncoderValue = targetEncoderValue * 0.5;

  Serial.println(targetEncoderValue);
  Serial.println(bottleLineEncoderValue);
  Serial.println(maxSlowDownEncoderValue);

  Serial.println("Target Values Set");

  //VARIABLE SETUP----------------------------------------------------

  SBpressed = false;
  moved = false;
  slowed = false;
  reachedBottleLine = false;
  revsersed = false;
  slowed2 = false;
  reachedTargetDistance = false;

  Serial.println("Variable Reset Complete");

  Serial.println("Setup Complete");

}

void loop() {
  // put your main code here, to run repeatedly:

  if (digitalRead(StartButtonPin) == LOW){
    Serial.println("Start pressed");
    moved = false;
    slowed = false;
    reachedBottleLine = false;
    revsersed = false;
    slowed2 = false;
    reachedTargetDistance = false;

    counter = 0;
    SBpressed = true;
    delay(100);
  }

  if (SBpressed){

    double TimeDel = TimeDelaySec * 1000 - 100;
    delay (TimeDel);

    //Start at a constant motor PWM of ApproachMotorSpeed
    motorSpeed = ApproachMotorSpeed;

    //Start timing immediately before applying motor power
    startTime = millis();

    if(POLARITY == 1){
      analogWrite(IN1, 0);
      analogWrite(IN2, motorSpeed);
    }
    else{
      analogWrite(IN1, motorSpeed);
      analogWrite(IN2, 0);
    }

    moved = true;
    SBpressed = false;

  }

  if (moved){ 
    //This section of code keeps the motor running until the vehicle reaches the slow down dist

    //Read the encoder counter safely
    noInterrupts();
    long currentCount = counter;
    interrupts();

    //Calculate the current distance traveled in cm
    double currentDistance = (currentCount / EncoderPPR) * wheelCircumfrence;

    //Maintain constant motor speed until the vehicle reaches the bottle
    if(currentDistance < BottleContactDistance){

      motorSpeed = ApproachMotorSpeed;

    }

    //Immediately switch to original maximum speed after reaching the bottle
    else{

      motorSpeed = PushMotorSpeed;

    }

    //Slow down before reaching the bottle line
    if(currentCount >= slowDownEncoderValue1 && currentCount < maxSlowDownEncoderValue){
      Serial.println("Reached Decel Distance");

      motorSpeed = 100;

      slowed = true;
      moved = false;
    }

    //Ensure the PWM value is within the valid Arduino range
    motorSpeed = constrain(motorSpeed, 0, 255);

    //Apply the calculated motor speed
    if(POLARITY == 1){
      analogWrite(IN1, 0);
      analogWrite(IN2, motorSpeed);
    }
    else{
      analogWrite(IN1, motorSpeed);
      analogWrite(IN2, 0);
    }

  }

  if(slowed){
    if(counter >= bottleLineEncoderValue){

      analogWrite(IN1, 0);
      analogWrite(IN2, 0);

      if(POLARITY == 1){
        analogWrite(IN1, 100);
        analogWrite(IN2, 0);
      }
      else{
        analogWrite(IN1, 0);
        analogWrite(IN2, 100);
      }
      delay(200);
      analogWrite(IN1, 0);
      analogWrite(IN2, 0);
      delay(200);

      reachedBottleLine = true;
      slowed = false;
    }
  }

  if (reachedBottleLine){

    motorSpeed = 200;

    if(POLARITY == -1){
      analogWrite(IN1, 0);
      analogWrite(IN2, motorSpeed);
    }
    else{
      analogWrite(IN1, motorSpeed);
      analogWrite(IN2, 0);
    }

    revsersed = true;
    reachedBottleLine = false;

  }

  if (revsersed){ 
    //This section of code keeps the motor running until the vehicle reaches the slow down dist
    if(counter <= slowDownEncoderValue2 && counter > minSlowDownEncoderValue){
      Serial.println("Reached Decel Distance");

      motorSpeed = 100;

      if(POLARITY == -1){
        analogWrite(IN1, 0);
        analogWrite(IN2, motorSpeed);
      }
      else{
        analogWrite(IN1, motorSpeed);
        analogWrite(IN2, 0);
      }

      slowed2 = true;
      revsersed = false;
    }

  }

  if(slowed2){
    if(counter <= targetEncoderValue){

      analogWrite(IN1, 0);
      analogWrite(IN2, 0);

      if(POLARITY == -1){
        analogWrite(IN1, 100);
        analogWrite(IN2, 0);
      }
      else{
        analogWrite(IN1, 0);
        analogWrite(IN2, 100);
      }
      delay(200);
      analogWrite(IN1, 0);
      analogWrite(IN2, 0);
      delay(200);

      reachedTargetDistance = true;
      slowed2 = false;
    }
  }

  if(reachedTargetDistance){
    //This section of code records actual dist and time for debugging purposes

    //determine run time before the debugging and LCD recovery delays
    endTime = millis();
    milisTime = endTime - startTime;
    runTime = milisTime/1000.00;

    delay(1000); //wait 1 sec to make sure all movement has stopped

    //Read the final encoder counter safely
    noInterrupts();
    long finalCount = counter;
    interrupts();

    Serial.println("Reached Target Distance Loop");
    Serial.println(finalCount);

    //determine distance from run in meters using wheel circumference
    double finalDist = (finalCount/EncoderPPR)*wheelCircumfrence/100.0;

    Serial.println(endTime);
    Serial.println(finalDist, 3);
    Serial.println(runTime, 3);

    //Reinitialize the LCD after the motor stops to recover from possible electrical noise
    lcd.init();
    lcd.backlight();
    delay(200);
    lcd.clear();

    //print time/dist on LCD
    lcd.setCursor(0,0);
    lcd.print("Dist: ");
    lcd.print(finalDist,3);
    lcd.print("m");

    lcd.setCursor(0,1);
    lcd.print("Time: ");
    lcd.print(runTime,3);
    lcd.print("s");

    //reset all bools + counter
    SBpressed = false;
    moved = false;
    slowed = false;
    reachedBottleLine = false;
    revsersed = false;
    slowed2 = false;
    reachedTargetDistance = false;
    noInterrupts();
    counter = 0;
    interrupts();

  }

}


void ai0() {
  // ai0 is activated if DigitalPin nr 2 is going from LOW to HIGH
  // Check pin 3 to determine the direction
  if(digitalRead(3)==LOW) {
    counter++;
  }else{
    counter--;
  }
}

void ai1() {
  // ai0 is activated if DigitalPin nr 3 is going from LOW to HIGH
  // Check with pin 2 to determine the direction
  if(digitalRead(2)==LOW) {
    counter--;
  }else{
    counter++;
  }
}

double getEncoderValue (double TD, double WD){
    double WheelCircumfrence = 3.14159 * WD;
    double tgtENCval = (TD / WheelCircumfrence) * EncoderPPR;
    return tgtENCval;
  }