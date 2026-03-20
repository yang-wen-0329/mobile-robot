#include <PID_v1.h>
#include <ros.h>
#include <std_msgs/String.h>

// ===== 動作控制型別 =====
enum Dir { STOP=0, FWD=1, BACK=2, LEFT=3, RIGHT=4 };
Dir current_dir = STOP;
unsigned long action_end_ms = 0;   // 0 = 無限期執行，直到收到 'p'

// ===== 馬達腳位 =====
int enA = 5;   // 左輪 PWM
int in1 = 8;   // 左輪方向
int in2 = 9;

int enB = 6;   // 右輪 PWM
int in3 = 10;  // 右輪方向
int in4 = 11;

// ===== 編碼器腳位 =====
const byte encoderA_A = 2, encoderA_B = 4;  // 左：D2中斷 + D4方向
const byte encoderB_A = 3, encoderB_B = 7;  // 右：D3中斷 + D7方向

volatile long countA = 0, countB = 0;
volatile byte lastA = LOW, lastB = LOW;
boolean dirA = true, dirB = true;

// ===== PID 參數與變數 =====
double SetpointA, InputA, OutputA;
double SetpointB, InputB, OutputB;
double Kp = 0.5, Ki = 5.0, Kd = 0.0;
PID pidA(&InputA, &OutputA, &SetpointA, Kp, Ki, Kd, DIRECT);
PID pidB(&InputB, &OutputB, &SetpointB, Kp, Ki, Kd, DIRECT);

// ===== 速度設定 =====
const int FWD_SETPOINT        = 100; // 直行
const int TURN_OUTER_SETPOINT = 200; // 轉向外側輪
const int TURN_INNER_SETPOINT = 150; // 轉向內側輪
const int BACK_SETPOINT       = 150; // 後退

// ===== ROS =====
ros::NodeHandle nh;

// 前置宣告
void applyDirection(Dir d);
void stopMotors();
void updatePID();
void wheelSpeedA();
void wheelSpeedB();
void cmdCallback(const std_msgs::String& msg);

// ===== 馬達控制 =====
void applyDirection(Dir d) {
  current_dir = d;

  switch (d) {
    case FWD:  // 前進
      digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
      digitalWrite(in3, LOW);  digitalWrite(in4, HIGH);
      SetpointA = FWD_SETPOINT;
      SetpointB = FWD_SETPOINT;
      break;

    case BACK: // 後退
      digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
      digitalWrite(in3, HIGH); digitalWrite(in4, LOW);
      SetpointA = BACK_SETPOINT;
      SetpointB = BACK_SETPOINT;
      break;

    case LEFT: // 左轉（差速）
      digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
      digitalWrite(in3, LOW);  digitalWrite(in4, HIGH);
      SetpointA = TURN_INNER_SETPOINT; 
      SetpointB = TURN_OUTER_SETPOINT;
      break;

    case RIGHT: // 右轉（差速）
      digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
      digitalWrite(in3, LOW);  digitalWrite(in4, HIGH);
      SetpointA = TURN_OUTER_SETPOINT;
      SetpointB = TURN_INNER_SETPOINT;
      break;

    case STOP:
    default:
      analogWrite(enA, 0);
      analogWrite(enB, 0);
      SetpointA = 0;
      SetpointB = 0;
      break;
  }
}

void stopMotors() {
  applyDirection(STOP);
  action_end_ms = 0;
}

// ===== PID 更新（含自動校正）=====
void updatePID() {
  long pulsesA, pulsesB;
  noInterrupts();
  pulsesA = countA; countA = 0;
  pulsesB = countB; countB = 0;
  interrupts();

  InputA = abs(pulsesA);
  InputB = abs(pulsesB);

  pidA.Compute();
  pidB.Compute();

  int pwmA = constrain((int)OutputA, 0, 255);
  int pwmB = constrain((int)OutputB, 0, 255);

  // --- 自動校正 ---
  int diff = InputA - InputB;  // 左 - 右
  int tol = 3;                 // 容許誤差（脈衝數）
  int adjust = 5;              // 校正幅度 (PWM)

  if (abs(diff) > tol) {
    if (diff < 0) {
      pwmA += adjust;  // 左輪慢 → 補強
    } else {
      pwmB += adjust;  // 右輪慢 → 補強
    }
  }

  analogWrite(enA, constrain(pwmA, 0, 255));
  analogWrite(enB, constrain(pwmB, 0, 255));
}

// ===== 編碼器中斷 =====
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

// ===== ROS 指令回呼 =====
void cmdCallback(const std_msgs::String& msg) {
  const char* s = msg.data;
  while (*s == ' ') s++;
  char c = tolower(*s);

  while (*s && *s != ' ') s++;
  while (*s == ' ') s++;

  if (c == 'p') { 
    stopMotors();
    return;
  }

  bool has_time = false;
  double sec = 0.0;
  if (*s) {
    sec = atof(s);
    if (sec > 0.0) has_time = true;
  }

  Dir d = STOP;
  if (c == 'w') d = FWD;
  else if (c == 'a') d = LEFT;
  else if (c == 's') d = BACK;
  else if (c == 'd') d = RIGHT;

  if (d == STOP) {
    stopMotors();
    return;
  }

  applyDirection(d);

  if (has_time) {
    action_end_ms = millis() + (unsigned long)(sec * 1000.0);
  } else {
    action_end_ms = 0; 
  }
}

ros::Subscriber<std_msgs::String> sub("/drive_cmd", &cmdCallback);

void setup() {
  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(enB, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  pinMode(encoderA_A, INPUT);
  pinMode(encoderA_B, INPUT);
  pinMode(encoderB_A, INPUT);
  pinMode(encoderB_B, INPUT);

  attachInterrupt(0, wheelSpeedA, CHANGE);
  attachInterrupt(1, wheelSpeedB, CHANGE);

  SetpointA = 0;
  SetpointB = 0;
  pidA.SetSampleTime(100);
  pidB.SetSampleTime(100);
  pidA.SetMode(AUTOMATIC);
  pidB.SetMode(AUTOMATIC);

  nh.getHardware()->setBaud(115200);
  nh.initNode();
  nh.subscribe(sub);

  stopMotors();
}

unsigned long last_pid_ms = 0;

void loop() {
  nh.spinOnce();

  unsigned long now = millis();
  if (now - last_pid_ms >= 100) {
    last_pid_ms = now;
    if (current_dir != STOP) updatePID();
  }

  if (action_end_ms && now >= action_end_ms) {
    stopMotors();
  }
}

