#include <PID_v1.h>

// ----- 馬達 A (左輪) -----
int enA = 5;
int in1 = 8;
int in2 = 9;

// ----- 馬達 B (右輪) -----
int enB = 6;
int in3 = 10;
int in4 = 11;

// ----- 編碼器 -----
const byte encoderA_A = 2, encoderA_B = 4;
const byte encoderB_A = 3, encoderB_B = 7;

volatile long countA = 0, countB = 0;
volatile byte lastA = LOW, lastB = LOW;
boolean dirA = true, dirB = true;

// ----- PID -----
double SetpointA, InputA, OutputA;
double SetpointB, InputB, OutputB;
double Kp = 0.6, Ki = 5, Kd = 0;
PID pidA(&InputA, &OutputA, &SetpointA, Kp, Ki, Kd, DIRECT);
PID pidB(&InputB, &OutputB, &SetpointB, Kp, Ki, Kd, DIRECT);

// 狀態控制
unsigned long lastChange;
int state = 0;

void setup() {
  Serial.begin(9600);
  pinMode(enA, OUTPUT); pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT); pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);

  pinMode(encoderA_B, INPUT);
  pinMode(encoderB_B, INPUT);

  attachInterrupt(0, wheelSpeedA, CHANGE);
  attachInterrupt(1, wheelSpeedB, CHANGE);

  SetpointA = 150; SetpointB = 150;
  pidA.SetMode(AUTOMATIC); pidB.SetMode(AUTOMATIC);
  pidA.SetSampleTime(100); pidB.SetSampleTime(100);

  lastChange = millis();
}

void loop() {
  unsigned long now = millis();

  switch (state) {
    case 0: forward(); if (now - lastChange >= 10000) { state = 1; lastChange = now; } break;
    case 1: backward(); if (now - lastChange >= 10000) { state = 2; lastChange = now; } break;
    case 2: forward(); if (now - lastChange >= 2000) { state = 3; lastChange = now; } break;
    case 3: leftTurn(); if (now - lastChange >= 2000) { state = 4; lastChange = now; } break;
    case 4: forward(); if (now - lastChange >= 2000) { state = 5; lastChange = now; } break;
    case 5: rightTurn(); if (now - lastChange >= 2000) { state = 6; lastChange = now; } break;
    case 6: stopMotors(); while (true); // 結束
  }

  updatePID();
  delay(100);
}

// ----- 控制函式 -----
void forward() {
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW); digitalWrite(in4, HIGH);
}
void backward() {
  digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH); digitalWrite(in4, LOW);
}
void leftTurn() {
  digitalWrite(in1, HIGH); digitalWrite(in2, LOW);   // 左輪倒退
  digitalWrite(in3, LOW); digitalWrite(in4, HIGH);   // 右輪前進
}
void rightTurn() {
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH);   // 左輪前進
  digitalWrite(in3, HIGH); digitalWrite(in4, LOW);   // 右輪倒退
}
void stopMotors() {
  analogWrite(enA, 0); analogWrite(enB, 0);
}

// ----- 更新 PID -----
void updatePID() {
  long pulsesA, pulsesB;
  noInterrupts();
  pulsesA = countA; countA = 0;
  pulsesB = countB; countB = 0;
  interrupts();

  InputA = abs(pulsesA); InputB = abs(pulsesB);
  pidA.Compute(); pidB.Compute();
  analogWrite(enA, constrain(OutputA, 0, 255));
  analogWrite(enB, constrain(OutputB, 0, 255));
}

// ----- 編碼器 -----
void wheelSpeedA() {
  int state = digitalRead(encoderA_A);
  if ((lastA == LOW) && (state == HIGH)) {
    dirA = (digitalRead(encoderA_B) == HIGH);
  }
  lastA = state;
  if (!dirA) countA++; else countA--;
}
void wheelSpeedB() {
  int state = digitalRead(encoderB_A);
  if ((lastB == LOW) && (state == HIGH)) {
    dirB = (digitalRead(encoderB_B) == HIGH);
  }
  lastB = state;
  if (!dirB) countB++; else countB--;
}

