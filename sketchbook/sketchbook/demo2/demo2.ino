#include <PID_v1.h>

// ----- 馬達 A (左輪) -----
int enA = 5;   // PWM
int in1 = 8;
int in2 = 9;

// ----- 馬達 B (右輪) -----
int enB = 6;   // PWM
int in3 = 10;
int in4 = 11;

// ----- 編碼器 A (左輪) -----
const byte encoderA_A = 2;  // D2 → interrupt 0
const byte encoderA_B = 4;  // 方向

volatile long countA = 0;
volatile byte lastA = LOW;
boolean dirA = true;

// ----- 編碼器 B (右輪) -----
const byte encoderB_A = 3;  // D3 → interrupt 1
const byte encoderB_B = 7;  // 方向

volatile long countB = 0;
volatile byte lastB = LOW;
boolean dirB = true;

// ----- PID -----
double SetpointA, InputA, OutputA;
double SetpointB, InputB, OutputB;

double Kp = 0.6, Ki = 5, Kd = 0;

PID pidA(&InputA, &OutputA, &SetpointA, Kp, Ki, Kd, DIRECT);
PID pidB(&InputB, &OutputB, &SetpointB, Kp, Ki, Kd, DIRECT);

// ----- 控制 -----
unsigned long startTime;

void setup() {
  Serial.begin(9600);

  // 馬達腳位
  pinMode(enA, OUTPUT); pinMode(in1, OUTPUT); pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT); pinMode(in3, OUTPUT); pinMode(in4, OUTPUT);

  // 編碼器腳位
  pinMode(encoderA_B, INPUT);
  pinMode(encoderB_B, INPUT);

  attachInterrupt(0, wheelSpeedA, CHANGE); // 左輪 A 相 (D2)
  attachInterrupt(1, wheelSpeedB, CHANGE); // 右輪 A 相 (D3)

  // PID 初始化 (速度設快一點)
  SetpointA = 150;  // 左馬達目標速度
  SetpointB = 150;  // 右馬達目標速度

  pidA.SetMode(AUTOMATIC);
  pidB.SetMode(AUTOMATIC);
  pidA.SetSampleTime(100);
  pidB.SetSampleTime(100);

  // 記錄開始時間
  startTime = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - startTime <= 10000) {   // 前進 10 秒
    forward();

    // 取樣一次脈衝數
    long pulsesA, pulsesB;
    noInterrupts();
    pulsesA = countA; countA = 0;
    pulsesB = countB; countB = 0;
    interrupts();

    // 更新輸入
    InputA = abs(pulsesA);
    InputB = abs(pulsesB);

    // PID 計算
    pidA.Compute();
    pidB.Compute();

    // 輸出 PWM
    analogWrite(enA, constrain(OutputA, 0, 255));
    analogWrite(enB, constrain(OutputB, 0, 255));

    // 偵錯輸出
    Serial.print("Left: "); Serial.print(InputA);
    Serial.print(" PWM: "); Serial.print(OutputA);
    Serial.print(" | Right: "); Serial.print(InputB);
    Serial.print(" PWM: "); Serial.println(OutputB);
  } 
  else {  // 10 秒後停止
    stopMotors();
    while (true); // 卡住，不再繼續 loop
  }

  delay(100); // 與取樣時間一致
}

// ----- 控制函式 -----
void forward() {
  digitalWrite(in1, LOW); digitalWrite(in2, HIGH);  // 左輪 forward
  digitalWrite(in3, LOW); digitalWrite(in4, HIGH);  // 右輪 forward
}

void stopMotors() {
  analogWrite(enA, 0);
  analogWrite(enB, 0);
}

// ----- 左編碼器 -----
void wheelSpeedA() {
  int state = digitalRead(encoderA_A);
  if ((lastA == LOW) && (state == HIGH)) {
    int val = digitalRead(encoderA_B);
    if (val == LOW && dirA) dirA = false;
    else if (val == HIGH && !dirA) dirA = true;
  }
  lastA = state;
  if (!dirA) countA++;
  else countA--;
}

// ----- 右編碼器 -----
void wheelSpeedB() {
  int state = digitalRead(encoderB_A);
  if ((lastB == LOW) && (state == HIGH)) {
    int val = digitalRead(encoderB_B);
    if (val == LOW && dirB) dirB = false;
    else if (val == HIGH && !dirB) dirB = true;
  }
  lastB = state;
  if (!dirB) countB++;
  else countB--;
}

