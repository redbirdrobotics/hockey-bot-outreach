#include "AS5600.h"
#include "Wire.h"
#include <DFRobot_TFmini.h>
#include <SoftwareSerial.h>
#include <Servo.h>

AS5600 as5600;
SoftwareSerial mySerial(12,13);
DFRobot_TFmini TFmini;
Servo catchServo;
float distance1[360];
#define pwm_left 6
#define pwm_right 5
#define left_fwrd 4
#define left_back A2
#define right_fwrd 10
#define right_back 11
#define left_line A1
#define right_line A0
#define catchIR 7
#define IN1_Pin 2
#define IN2_Pin 3 
#define ENA_Pin 5

int driveState [6] = {0, 1, 2, 3, 4, 5};
int pucksFired = 0;
const int color = 33;//threshold, above means not white.
bool delayingFinalPuck = false;
unsigned long finalPuckStartTime = 0;

enum GoalRange { SHORTY, SHORTG, MEDIUM, FARY, FARG };
GoalRange target;

void rotate(bool ccw, float speed) {
  if (ccw) { // Counter-clockwise rotation (left wheel backward, right wheel stopped)
    drive(0,1,speed,1,0,0);
  } else { // Clockwise rotation (left motor forward, right wheel stopped)
    drive(1,0,speed,0,1,0);
  }
}

bool sweepForGoal(bool ccw, int &startAngle, int &endAngle, int minDist, int maxDist, int strengthThreshold, float sweepSpeed) {
  int validCount = 0;
  int badDataCount = 0;
  const int validThreshold = 3;
  bool postDetected = false;
  as5600.resetCumulativePosition();
  unsigned long startTime = millis();
  while(millis()-startTime < 8000){
    rotate(ccw, sweepSpeed);
    int dist, str;
    if (TFmini.measure()) { // Successfully measured
      dist = TFmini.getDistance();
      str = TFmini.getStrength();
      Serial.print("Dist: ");
      Serial.print(dist);
      Serial.print(" | Str: ");
      Serial.println(str);
      if (postDetected) {
        if (dist < minDist || dist > maxDist || str < strengthThreshold) { //Bad Reading
          validCount++;
          if (validCount == 1){endAngle = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());}
          if (validCount >= 3) {
            postDetected = false;
            Serial.print("FOUND POST: ");
            Serial.println(endAngle);
            validCount = 0;
            drive(0,0,0,0,0,0);

            return true;
          }
        } else if (validCount > 0 && (dist >= minDist && dist <= maxDist && str >= strengthThreshold)) {//Previous data good, discard
          validCount = 0;
        }
      } else {//Not yet found post
        if(dist >= minDist && dist <= maxDist && str >= strengthThreshold) { //On post, count data
          validCount++;
          if (validCount == 1){startAngle = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());}
          if (validCount >= 3) {
            postDetected=true; 
            Serial.print("FOUND POST: ");
            Serial.println(startAngle);
            validCount=0;
          }
        } else if (validCount > 0 && (dist < minDist || dist > maxDist || str < strengthThreshold)) {//Previous data bad, discard
          validCount = 0;
        } 
      }
    }
    if (target == SHORTG){
      delay(0);
    }
    else{
    delay(15);
    }
  }
  drive(0,0,0,0,0,0);
  return false;
}

void aimSequence() {
  switch (pucksFired) {
    case 0: target = MEDIUM; break;
    case 1: target = SHORTG; break;
    case 2: target = FARY; break;
    case 3: target = FARG; break;
    case 4: target = SHORTY; break;
    default: return;
    }
  int minDist, maxDist, strengthThreshold;
  float sweepSpeed;

  switch (target) {
    case SHORTY: minDist = 40; maxDist = 80; strengthThreshold = 5000; sweepSpeed = 70; break;
    case SHORTG: minDist = 15; maxDist = 150; strengthThreshold = 2000; sweepSpeed = 65; break;
    case MEDIUM: minDist = 90; maxDist = 170; strengthThreshold = 2000; sweepSpeed = 70; break;
    case FARY: minDist = 180; maxDist = 220; strengthThreshold = 2000; sweepSpeed = 68; break;
    case FARG: minDist = 150; maxDist = 185; strengthThreshold = 2000; sweepSpeed = 68; break;
  }

  int start = -1, end = -1;
  
  bool found = sweepForGoal(false, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);

  if (!found) {
    found = sweepForGoal(true, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);
  }

  if (!found) {
    return;
  }

  // Calculate midpoint
  int midpoint = (start + end) / 2;
  Serial.print("Midpoint: ");
  Serial.println(midpoint);

  const int STOP_TOLERANCE_DEGREES = 2;
  const int MIN_RELIABLE_PWM = 60;

  while (true) {
    int current = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());
    Serial.println(current);
    int diff = midpoint - current;
    bool dir = 0;
    
    if (abs(diff) <= STOP_TOLERANCE_DEGREES) {
      if (pucksFired == 1) {
        if (dir == 0) {
          drive(1,0,100,0,1,100);
          delay(50);
        } else {
          drive(0,1,100,1,0,100);
          delay(50);
        } 
      }
      drive(0,0,0,0,0,0);
      break;
    } else {
      if (diff < 0) { //rotate CCW
        rotate(true, MIN_RELIABLE_PWM);
        dir = 0;
      } else {
        rotate(false, MIN_RELIABLE_PWM);
        dir = 1;
      }
    }
  }
  drive(0,0,0,0,0,0);
  delay(200);
  catchServo.write(115);
  Serial.print("Current Pos: ");
  Serial.println(4096*as5600.getRevolutions()+as5600.getCumulativePosition());
  shootPuck();
  pucksFired++;

  if(target == FARY){
    rotate(true, 60);
    delay(900);
  }
  if(target == FARG){
    rotate(true, 60);
    delay(2000);
  }
}

void shootPuck() {

  digitalWrite(IN1_Pin, LOW);
  digitalWrite(IN2_Pin, HIGH);
  delay(1400);

  digitalWrite(IN2_Pin, LOW);
  digitalWrite(IN1_Pin, HIGH);
  delay(100);
  digitalWrite(IN1_Pin,LOW);
}

void drive(int LF, int LB, int LP, int RF, int RB, int RP) {
  digitalWrite(left_fwrd, LF);
  digitalWrite(left_back, LB);
  analogWrite(pwm_left, LP);
  digitalWrite(right_fwrd, RF);
  digitalWrite(right_back, RB);
  analogWrite(pwm_right, RP);
}

void setup() {
  catchServo.attach(9);
  catchServo.write(135);
  delay(1000);
  TFmini.begin(mySerial);
  Serial.begin(115200);
  Wire.begin();

  pinMode(pwm_left, OUTPUT);
  pinMode(pwm_right, OUTPUT);
  pinMode(left_fwrd, OUTPUT);
  pinMode(left_back, OUTPUT);
  pinMode(right_fwrd, OUTPUT);
  pinMode(right_back, OUTPUT);
  pinMode(left_line, INPUT);
  pinMode(right_line, INPUT);
  pinMode(catchIR, INPUT);
  pinMode(IN1_Pin, OUTPUT);
  pinMode(IN2_Pin, OUTPUT);
  pinMode(ENA_Pin, OUTPUT);

  //Black Puck Code
  // drive(1,0,100,1,0,100);
  // delay(300);
  // drive(0,0,0,0,0,0);
  // catchServo.write(45); // Close servo to catch puck
  // delay(150); // Wait for servo to move
  // aimSequence();
  // catchServo.write(135);
  // rotate(true, 80);
  // delay(750);
  // drive(1,0,80,1,0,75);
  // while(digitalRead(left_line));
  // while(!digitalRead(left_line));
  // drive(1,0,80,0,1,90);
  // delay(150);
}

void loop() {
  int leftIR = digitalRead(left_line);
  int rightIR = digitalRead(right_line);

  // if (!digitalRead(catchIR)) {
  //   if (pucksFired == 4) {
  //     if (!delayingFinalPuck) {
  //       catchServo.write(45);
  //       finalPuckStartTime = millis(); 
  //       delayingFinalPuck = true;
  //     } else {
  //       if (millis() - finalPuckStartTime > 2050) {
  //         drive(0, 0, 0, 0, 0, 0);
  //         delay(250);
  //         aimSequence();
  //         for(int i = 0; i < 3; i++) {
  //           catchServo.write(135);
  //           delay(250);
  //           catchServo.write(45);
  //           delay(250);
  //         }
  //         delay(20000);
  //       }
  //     }
  //   } else if (pucksFired < 4) {
  //     catchServo.write(45);
  //     drive(0, 1, 100, 0, 1, 100);
  //     delay(50);
  //     drive(0, 0, 0, 0, 0, 0);
  //     delay(250);
  //     aimSequence();
  //     rotate(true, 65);
  //     while(digitalRead(left_line));
  //     while(!digitalRead(left_line));
  //     catchServo.write(135);
  //     delay(200);
  //   }
  // }
  // if (target == SHORTG){
  // if (leftIR == rightIR) { // Straight
  //   drive(1, 0, 80, 1, 0, 90);
  // } else if (rightIR) { // turn right
  //   drive(1, 0, 80, 0, 1, 36);
  // } else { // Turn Left
  //   drive(0, 1, 31, 1, 0, 81);
  // }}
  // else{
    if (leftIR == rightIR) { // Straight
    drive(1, 0, 80, 1, 0, 90);
  } else if (rightIR) { // turn right
    drive(1, 0, 80, 0, 1, 30);
  } else { // Turn Left
    drive(0, 1, 31, 1, 0, 30);
  // }
  }

}