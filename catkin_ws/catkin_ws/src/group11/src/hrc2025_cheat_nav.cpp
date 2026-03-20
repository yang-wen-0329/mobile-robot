#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Float32.h>
#include <wiringPi.h>
#include <deque>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>
#include <limits>
#include <cstdlib>
#include <cmath>

/* ========== Pi 腳位（BCM） ========== */
static const int PIN_BUMP_R = 17; // 右碰=0
static const int PIN_BUMP_L = 27; // 左碰=0
static const int PIN_KILL   = 23; // 保留：強制進 beacon 模式

/* ========== 參數（光） ========== */
static const double PRECALIB_MS     = 8000.0;
static const double CALIB_MS        = 3000.0;
static const double BACK_MS         = 2000.0;

static       int    LIGHT_WIN      = 7;
static       int    LIGHT_BRIGHT_T = 800;
static       int    LIGHT_DARK_T   = 900;
static       double GLARE_FACTOR   = 0.80;

/* ===== 加速：巡航 / 追光 / 後退 ===== */
static const double V_CRUISE   = 0.65;   // 原 0.55 -> 0.65
static const double V_APPROACH = 0.95;   // 原 0.80 -> 0.95
static const double V_BACK     = 0.35;   // 原 0.30 -> 0.35

static const double W_SEARCH   = 0.38;   // 原 0.35 -> 0.38
static       double FWD_TRIM_LEFT = 0.05; // 保留直走修正（小角度、穩定，不會抖）

bool TURN_RIGHT_POSITIVE = true;
int  BUMP_PULL_PARAM     = 0;

/* ========== 抓到 puck 判定 ========== */
static const double CAPTURE_HOLD_MS = 750.0;   // 原 800 -> 750（更快進 beacon）
static const int    CAPTURE_BRIGHT_MARGIN = 10;
static const double PUCK_LOST_MS = 350.0;

/* ========== Beacon profile（1=600, 2=1500） ========== */
struct BeaconProfile {
  const char* name;
  double enter_min, enter_max;
  double exit_min,  exit_max;
};

static const BeaconProfile PROF_600  = {"BEACON1_600",  0.23, 0.32, 0.21, 0.35};
static const BeaconProfile PROF_1500 = {"BEACON2_1500", 0.38, 0.48, 0.37, 0.50};
static BeaconProfile g_prof = PROF_600;

static double BEACON_EXIT_HOLD_MS  = 1200.0;

/* ======= 抓到 puck 後直衝：速度加快 ======= */
static double V_BEACON_CHARGE      = 1.08;  // ★ 直衝速度（原先 V_BEACON_FWD=1.0）
static double V_BEACON_SEARCH_FWD  = 0.95;  // ★ SEARCH 狀態也直推（比 charge 稍慢一點）
static float  IR_NOISE_FLOOR       = 0.05f; // 低於此視為沒訊號

/* Pi 端再 EMA 一次（Arduino 不動） */
static const float IR_PI_ALPHA = 0.50f;

/* ========== 作弊路線（開場路徑） ========== */
enum RouteMode { ROUTE_NONE=0, ROUTE_A=1, ROUTE_B=2, ROUTE_C=3 };
static RouteMode g_route = ROUTE_NONE;

// Route A
static const double A_TURN_MS   = 650.0;  // 原 700 -> 650
static const double A_ARC_MS    = 3000.0; // 原 3200 -> 3000
static const double V_A_ARC     = 0.65;   // 原 0.55 -> 0.65
static const double W_A_RIGHT   = 0.65;   // 原 0.60 -> 0.65
static const double W_A_LEFTARC = 0.38;   // 原 0.35 -> 0.38

// Route B
static const double B_RUSH_MS = 3800.0;   // 原 4200 -> 3800（更快）
static const double V_B_RUSH  = 1.00;     // 原 0.90 -> 1.00

// Route C
static const double C_PRE_MS    = 2400.0; // 原 2600 -> 2400
static const double C_NUDGE_MS  = 400.0;  // 原 450  -> 400
static const double C_FINAL_MS  = 2000.0; // 原 2200 -> 2000
static const double V_C_FWD     = 0.88;   // 原 0.75 -> 0.88
static const double W_C_NUDGE_R = 0.22;   // 原 0.20 -> 0.22

/* ===== 無訊號 fallback（換位置） =====
   仍然不抖：用「固定方向弧線」換一條路，不 flip 不左右擺 */
static const double NO_SIGNAL_TIMEOUT_MS = 2500.0; // 原 4500 -> 2500（更快做換位）
static const double FALLBACK_DRIVE_MS    = 2000.0; // 原 2600 -> 2000
static const double V_FALLBACK           = 0.75;   // 原 0.35 -> 0.75（更快換位）
static const double W_FALLBACK           = 0.28;   // 固定弧線，不 flip

/* ========== 狀態機 ========== */
enum State {
  WAIT_INPUT=0, PRE_CALIB, CALIB,
  ROUTE_EXEC,
  CRUISE, BACK, SPIN_FIND,
  APPROACH, FINE_TUNE, FINAL_PUSH,
  BEACON_SEARCH, BEACON_FALLBACK, BEACON_APPROACH
};

static inline const char* stateName(State s){
  switch(s){
    case WAIT_INPUT: return "WAIT_INPUT";
    case PRE_CALIB: return "PRE_CALIB";
    case CALIB: return "CALIB";
    case ROUTE_EXEC: return "ROUTE_EXEC";
    case CRUISE: return "CRUISE";
    case BACK: return "BACK";
    case SPIN_FIND: return "SPIN_FIND";
    case APPROACH: return "APPROACH";
    case FINE_TUNE: return "FINE_TUNE";
    case FINAL_PUSH: return "FINAL_PUSH";
    case BEACON_SEARCH: return "BEACON_SEARCH";
    case BEACON_FALLBACK: return "BEACON_FALLBACK";
    case BEACON_APPROACH: return "BEACON_APPROACH";
    default: return "UNKNOWN";
  }
}

static inline void stopTwist(geometry_msgs::Twist &tw){
  tw.linear.x = 0.0; tw.angular.z = 0.0;
}

/* ========== 終端機非阻塞輸入 ========== */
static termios g_old_tio;
static bool g_raw_on=false;

void enableStdinRaw(){
  if (g_raw_on) return;
  termios new_tio{};
  tcgetattr(STDIN_FILENO, &g_old_tio);
  new_tio = g_old_tio;
  new_tio.c_lflag &= ~(ICANON | ECHO);
  new_tio.c_cc[VMIN]=0;
  new_tio.c_cc[VTIME]=0;
  tcsetattr(STDIN_FILENO, TCSANOW, &new_tio);
  g_raw_on = true;
}

void restoreStdin(){
  if (!g_raw_on) return;
  tcsetattr(STDIN_FILENO, TCSANOW, &g_old_tio);
  g_raw_on = false;
}

int readKeyNonBlock(){
  fd_set rfds; FD_ZERO(&rfds); FD_SET(STDIN_FILENO, &rfds);
  timeval tv{0,0};
  int r = select(STDIN_FILENO+1, &rfds, nullptr, nullptr, &tv);
  if (r>0 && FD_ISSET(STDIN_FILENO, &rfds)){
    unsigned char c;
    if (read(STDIN_FILENO, &c, 1)==1) return (int)c;
  }
  return -1;
}

/* ========== 亮度濾波（窗口平均 + 遲滯） ========== */
static int g_LIGHT_WIN_runtime = 7;
struct LightFilter {
  std::deque<int> win;
  int sum=0, avg=0;
  bool light_on=false;
  int consec_on=0, consec_off=0;

  void push(int v){
    win.push_back(v); sum += v;
    if ((int)win.size() > g_LIGHT_WIN_runtime){
      sum -= win.front(); win.pop_front();
    }
    int n = (int)win.size();
    avg = (n>0) ? (sum/n) : v;

    if (!light_on){
      if (avg <= LIGHT_BRIGHT_T){ consec_on++; consec_off=0; }
      else                      { consec_off++; consec_on=0; }
      if (consec_on >= 2) light_on = true;
    }else{
      if (avg >= LIGHT_DARK_T)  { consec_off++; consec_on=0; }
      else                      { consec_on++; consec_off=0; }
      if (consec_off >= 6) light_on = false;
    }
  }
} g_light;

volatile int   g_last_light = 0;
volatile float g_ir_ratio   = 0.0f;
void lightCb(const std_msgs::Int16::ConstPtr& msg){ g_last_light = msg->data; }
void irCb   (const std_msgs::Float32::ConstPtr& msg){ g_ir_ratio = msg->data; }

/* ========== Profile 套用 ========== */
static inline void applyProfileByDigit(int digit){
  if (digit == 1) g_prof = PROF_600;
  else            g_prof = PROF_1500;

  ROS_WARN("[BEACON] selected = %s enter=[%.2f~%.2f] exit=[%.2f~%.2f]",
           g_prof.name, g_prof.enter_min, g_prof.enter_max, g_prof.exit_min, g_prof.exit_max);
}

int main(int argc, char** argv){
  ros::init(argc, argv, "hrc2025_cheat_nav");
  ros::NodeHandle nh;

  nh.param("turn_right_positive", TURN_RIGHT_POSITIVE, true);
  nh.param("bump_pull", BUMP_PULL_PARAM, 0);
  nh.param("light_bright_thresh", LIGHT_BRIGHT_T, LIGHT_BRIGHT_T);
  nh.param("light_dark_thresh",   LIGHT_DARK_T,   LIGHT_DARK_T);
  nh.param("glare_factor",        GLARE_FACTOR,   GLARE_FACTOR);
  nh.param("fwd_trim_left",       FWD_TRIM_LEFT,  FWD_TRIM_LEFT);
  nh.param("light_win",           g_LIGHT_WIN_runtime, LIGHT_WIN);

  nh.param("beacon_exit_hold_ms", BEACON_EXIT_HOLD_MS, BEACON_EXIT_HOLD_MS);
  nh.param("v_beacon_charge",     V_BEACON_CHARGE,     V_BEACON_CHARGE);
  nh.param("v_beacon_search_fwd", V_BEACON_SEARCH_FWD, V_BEACON_SEARCH_FWD);
  nh.param("ir_noise_floor",      IR_NOISE_FLOOR,      IR_NOISE_FLOOR);

  setenv("WIRINGPI_GPIOMEM", "1", 1);
  if (wiringPiSetupGpio()!=0){
    ROS_ERROR("wiringPiSetupGpio() failed");
    return 1;
  }

  pinMode(PIN_BUMP_R, INPUT); pullUpDnControl(PIN_BUMP_R, (BUMP_PULL_PARAM==1)?PUD_UP:PUD_OFF);
  pinMode(PIN_BUMP_L, INPUT); pullUpDnControl(PIN_BUMP_L, (BUMP_PULL_PARAM==1)?PUD_UP:PUD_OFF);
  pinMode(PIN_KILL,   INPUT); pullUpDnControl(PIN_KILL,   (BUMP_PULL_PARAM==1)?PUD_UP:PUD_OFF);

  ros::Publisher  vel_pub = nh.advertise<geometry_msgs::Twist>("cmd_vel", 1);
  ros::Subscriber sub_lux = nh.subscribe<std_msgs::Int16>("light_data", 10, &lightCb);
  ros::Subscriber sub_ir  = nh.subscribe<std_msgs::Float32>("ir_ratio", 10, &irCb);

  ros::Rate rate(20.0);

  auto yaw_right = [&](double w){ return TURN_RIGHT_POSITIVE ? +w : -w; };

  State state = WAIT_INPUT;
  ros::Time t_state = ros::Time::now();
  ros::Time t_prev  = t_state;

  bool got_route=false;
  bool got_beacon=false;

  // IR EMA + best（保留 best，但直衝版本不拿來左右擺）
  float ir_pi_ema=0.0f;
  float ir_best=0.0f;
  ros::Time t_best = ros::Time(0);

  // 追光/抓到計時
  double capture_ms=0.0;
  double puck_lost_ms=0.0;

  // no-signal / fallback
  double beacon_no_sig_ms=0.0;

  // route 子階段
  int route_phase=0;

  // beacon exit hysteresis
  bool beacon_out_timing=false;
  ros::Time beacon_out_start;

  enableStdinRaw();
  ROS_INFO("[BOOT] Input two chars: route (a/b/c) then beacon (1=600, 2=1500). Example: a1");

  while (ros::ok()){
    ros::spinOnce();

    ros::Time now = ros::Time::now();
    double dt_ms = (now - t_prev).toSec()*1000.0;
    double elapsed_ms = (now - t_state).toSec()*1000.0;
    t_prev = now;

    // 更新亮度濾波
    g_light.push(g_last_light);
    bool glare = (g_light.avg <= (int)(LIGHT_DARK_T * GLARE_FACTOR));

    // bump
    bool bump_r = (digitalRead(PIN_BUMP_R)==0);
    bool bump_l = (digitalRead(PIN_BUMP_L)==0);
    bool bumped = bump_l || bump_r;

    // IR EMA
    float ir_raw = g_ir_ratio;
    ir_pi_ema = IR_PI_ALPHA * ir_raw + (1.0f - IR_PI_ALPHA) * ir_pi_ema;
    if (ir_pi_ema < 0.0f) ir_pi_ema = 0.0f;
    if (ir_pi_ema > 1.0f) ir_pi_ema = 1.0f;
    float ir = ir_pi_ema;

    if ((now - t_best).toSec() > 3.0) ir_best = 0.0f;
    if (ir > ir_best){ ir_best = ir; t_best = now; }

    auto inEnterWindow = [&](){
      return (ir >= (float)g_prof.enter_min && ir <= (float)g_prof.enter_max);
    };
    auto inExitWindow = [&](){
      return (ir >= (float)g_prof.exit_min && ir <= (float)g_prof.exit_max);
    };

    geometry_msgs::Twist cmd; stopTwist(cmd);

    // KILL：任何時刻可強制進 beacon（保留）
    if (digitalRead(PIN_KILL)==0){
      if (state != BEACON_SEARCH && state != BEACON_FALLBACK && state != BEACON_APPROACH){
        state = BEACON_SEARCH; t_state = now;
        beacon_no_sig_ms=0.0;
        puck_lost_ms=0.0; capture_ms=0.0;
        beacon_out_timing=false;
        ROS_ERROR("[KILL] force -> BEACON_SEARCH (STRAIGHT CHARGE MODE)");
      }
    }

    // Beacon 時 puck 丟失保護：掉光太久就回去找光
    auto puckLostProtection = [&]()->bool{
      if (state!=BEACON_SEARCH && state!=BEACON_FALLBACK && state!=BEACON_APPROACH) {
        puck_lost_ms = 0.0;
        return false;
      }
      if (!g_light.light_on) puck_lost_ms += dt_ms;
      else puck_lost_ms = 0.0;

      if (puck_lost_ms >= PUCK_LOST_MS){
        ROS_WARN("[PUCK] lost while beaconing -> SPIN_FIND");
        puck_lost_ms=0.0;
        state = SPIN_FIND; t_state = now;
        return true;
      }
      return false;
    };

    // 看到光就立刻追：但「一旦進 BEACON_* 就不要再 interrupt」(避免抖動/亂切狀態)
    auto interruptChaseLight = [&]()->bool{
      if (state==BACK) return false;
      if (state==BEACON_SEARCH || state==BEACON_FALLBACK || state==BEACON_APPROACH) return false;

      if (!glare && g_light.light_on){
        state = APPROACH; t_state = now;
        capture_ms=0.0;
        ROS_INFO("[PUCK] light detected -> APPROACH (avg=%d)", g_light.avg);
        return true;
      }
      return false;
    };

    (void)puckLostProtection(); // 先做一次（如果觸發會把 state 改 SPIN_FIND）

    switch(state){
      case WAIT_INPUT: {
        ROS_INFO_THROTTLE(1.0, "[WAIT] type route(a/b/c) then beacon(1/2). Current: route=%d beacon=%s",
                          (int)g_route, got_beacon ? g_prof.name : "NONE");

        int ch = readKeyNonBlock();
        if (ch < 0) break;

        if (!got_route){
          if (ch=='a' || ch=='A'){ g_route = ROUTE_A; got_route=true; ROS_WARN("[INPUT] route=A"); }
          else if (ch=='b' || ch=='B'){ g_route = ROUTE_B; got_route=true; ROS_WARN("[INPUT] route=B"); }
          else if (ch=='c' || ch=='C'){ g_route = ROUTE_C; got_route=true; ROS_WARN("[INPUT] route=C"); }
          break;
        }

        if (!got_beacon){
          if (ch=='1'){ applyProfileByDigit(1); got_beacon=true; }
          else if (ch=='2'){ applyProfileByDigit(2); got_beacon=true; }
          break;
        }

        route_phase=0;
        state = PRE_CALIB; t_state = now;
        ROS_WARN("[START] begin PRE_CALIB -> CALIB -> ROUTE_EXEC");
        break;
      }

      case PRE_CALIB:
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump precalib -> BACK"); break; }
        cmd.linear.x = V_CRUISE;
        cmd.angular.z = -FWD_TRIM_LEFT;
        if (elapsed_ms >= PRECALIB_MS){
          state = CALIB; t_state = now;
          ROS_INFO("[CALIB] sampling baseline...");
        }
        break;

      case CALIB: {
        static double sum=0.0; static int cnt=0;
        if (elapsed_ms < 50.0){ sum=0.0; cnt=0; }

        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump calib -> BACK"); break; }
        cmd.linear.x = V_CRUISE * 0.9;
        cmd.angular.z = -FWD_TRIM_LEFT;

        sum += g_last_light; cnt++;

        if (elapsed_ms >= CALIB_MS){
          double baseline = (cnt>0) ? (sum/cnt) : 900.0;
          LIGHT_BRIGHT_T = (int)(baseline * 0.92);
          LIGHT_DARK_T   = (int)(baseline * 1.00);
          ROS_WARN("[CALIB DONE] baseline=%.1f -> bright=%d dark=%d", baseline, LIGHT_BRIGHT_T, LIGHT_DARK_T);

          state = ROUTE_EXEC; t_state = now;
          route_phase=0;

          ir_best=0.0f; t_best = now;
          beacon_no_sig_ms=0.0;
          ROS_WARN("[ROUTE] start route=%d, beacon=%s", (int)g_route, g_prof.name);
        }
        break;
      }

      case ROUTE_EXEC: {
        if (interruptChaseLight()) break;

        bool enter = inEnterWindow();
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump route -> BACK"); break; }

        if (g_route == ROUTE_A){
          if (route_phase==0){
            cmd.angular.z = yaw_right(W_A_RIGHT);
            if (elapsed_ms >= A_TURN_MS){ route_phase=1; t_state=now; }
          } else {
            cmd.linear.x  = V_A_ARC;
            cmd.angular.z = yaw_right(-W_A_LEFTARC);
            if (elapsed_ms >= A_ARC_MS){
              state = CRUISE; t_state = now;
              ROS_WARN("[ROUTE_A] done -> CRUISE");
            }
          }
        } else if (g_route == ROUTE_B){
          cmd.linear.x  = V_B_RUSH;
          cmd.angular.z = -FWD_TRIM_LEFT;
          if (elapsed_ms >= B_RUSH_MS){
            state = CRUISE; t_state = now;
            ROS_WARN("[ROUTE_B] done -> CRUISE");
          }
        } else if (g_route == ROUTE_C){
          if (route_phase==0){
            cmd.linear.x  = V_C_FWD;
            cmd.angular.z = -FWD_TRIM_LEFT;
            if (enter || elapsed_ms >= C_PRE_MS){ route_phase = 1; t_state = now; }
          } else if (route_phase==1){
            cmd.linear.x  = V_C_FWD;
            cmd.angular.z = yaw_right(W_C_NUDGE_R);
            if (elapsed_ms >= C_NUDGE_MS){ route_phase = 2; t_state = now; }
          } else {
            cmd.linear.x  = V_C_FWD;
            cmd.angular.z = -FWD_TRIM_LEFT;
            if (elapsed_ms >= C_FINAL_MS){
              state = CRUISE; t_state = now;
              ROS_WARN("[ROUTE_C] done -> CRUISE");
            }
          }
        } else {
          state = CRUISE; t_state = now;
        }
        break;
      }

      case CRUISE:
        if (interruptChaseLight()) break;
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump cruise -> BACK"); break; }
        cmd.linear.x = V_CRUISE;
        cmd.angular.z = -FWD_TRIM_LEFT;
        break;

      case BACK:
        cmd.linear.x = -V_BACK;
        if (elapsed_ms >= BACK_MS){
          state = SPIN_FIND; t_state = now;
          ROS_INFO("[BACK] -> SPIN_FIND");
        }
        break;

      case SPIN_FIND:
        if (interruptChaseLight()) break;
        cmd.angular.z = yaw_right(W_SEARCH);
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump spin -> BACK"); }
        break;

      case APPROACH:
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump approach -> BACK"); break; }
        cmd.linear.x = V_APPROACH;
        if (elapsed_ms >= 1700.0){
          state = FINE_TUNE; t_state = now;
        }
        break;

      case FINE_TUNE:
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump fine -> BACK"); break; }
        cmd.angular.z = yaw_right(0.25);
        if (g_light.avg <= LIGHT_BRIGHT_T){
          state = FINAL_PUSH; t_state = now;
          capture_ms = 0.0;
          ROS_INFO("[PUCK] aligned -> FINAL_PUSH");
        }
        break;

      case FINAL_PUSH: {
        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump final -> BACK"); break; }

        // 更猛一點推進
        cmd.linear.x = V_APPROACH;

        if (!g_light.light_on){
          capture_ms=0.0;
          state = CRUISE; t_state = now;
          ROS_INFO("[PUCK] lost -> CRUISE");
          break;
        }

        bool glare_now = (g_light.avg <= (int)(LIGHT_DARK_T * GLARE_FACTOR));
        bool strong = (g_light.avg <= (LIGHT_BRIGHT_T - CAPTURE_BRIGHT_MARGIN));
        if (!glare_now && strong) capture_ms += dt_ms;
        else capture_ms = 0.0;

        // ★抓到 puck -> 進 BEACON_SEARCH（自動）
        if (capture_ms >= CAPTURE_HOLD_MS){
          capture_ms = 0.0;
          state = BEACON_SEARCH; t_state = now;
          beacon_no_sig_ms=0.0;
          beacon_out_timing=false;
          ROS_WARN("[CAPTURE] puck locked -> BEACON_SEARCH (STRAIGHT CHARGE) prof=%s", g_prof.name);
        }
        break;
      }

      /* ============================================================
         直衝版本：BEACON_SEARCH / BEACON_APPROACH 完全不 flip、不左右擺
         - 有無 IR 都直推（w 只留 trim）
         - 太久完全沒 IR -> BEACON_FALLBACK 用固定弧線換路
         ============================================================ */
      case BEACON_SEARCH: {
        if (puckLostProtection()) break;

        if (inEnterWindow()){
          state = BEACON_APPROACH; t_state = now;
          beacon_out_timing=false;
          ROS_WARN("[BEACON] enter window -> APPROACH IR=%.3f", (double)ir);
          break;
        }

        const bool ir_detected = (ir >= IR_NOISE_FLOOR);
        if (!ir_detected) beacon_no_sig_ms += dt_ms;
        else beacon_no_sig_ms = 0.0;

        if (beacon_no_sig_ms >= NO_SIGNAL_TIMEOUT_MS){
          state = BEACON_FALLBACK; t_state = now;
          beacon_no_sig_ms = 0.0;
          ROS_WARN("[BEACON] no signal too long -> FALLBACK (one-way arc, no jitter)");
          break;
        }

        // ★直衝：不擺動、不掃左右
        cmd.linear.x  = V_BEACON_SEARCH_FWD;
        cmd.angular.z = -FWD_TRIM_LEFT;

        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump beacon_search -> BACK"); }
        break;
      }

      case BEACON_FALLBACK: {
        if (puckLostProtection()) break;

        if (inEnterWindow()){
          state = BEACON_APPROACH; t_state = now;
          beacon_out_timing=false;
          ROS_WARN("[FALLBACK] enter -> APPROACH IR=%.3f", (double)ir);
          break;
        }

        // fallback：固定方向彎一下換路徑（不 flip）
        cmd.linear.x  = V_FALLBACK;
        cmd.angular.z = yaw_right(W_FALLBACK);

        // 若回收到 IR 就回 search（並且仍然直衝）
        if (ir >= IR_NOISE_FLOOR){
          state = BEACON_SEARCH; t_state = now;
          beacon_no_sig_ms=0.0;
          ROS_WARN("[FALLBACK] signal back -> SEARCH");
          break;
        }

        if (bumped){ state=BACK; t_state=now; ROS_WARN("[AVOID] bump fallback -> BACK"); break; }
        if (elapsed_ms >= FALLBACK_DRIVE_MS){
          state = BEACON_SEARCH; t_state = now;
          beacon_no_sig_ms=0.0;
          ROS_WARN("[FALLBACK] done -> SEARCH");
        }
        break;
      }

      case BEACON_APPROACH: {
        if (puckLostProtection()) break;

        // exit hysteresis
        if (!inExitWindow()){
          if (!beacon_out_timing){
            beacon_out_timing=true; beacon_out_start=now;
          } else {
            if ((now - beacon_out_start).toSec()*1000.0 >= BEACON_EXIT_HOLD_MS){
              state = BEACON_SEARCH; t_state = now;
              beacon_out_timing=false;
              ROS_WARN("[BEACON] lost ratio -> SEARCH");
              break;
            }
          }
        } else {
          beacon_out_timing=false;
        }

        // ★最終直衝：不靠 best、不左右掃
        cmd.linear.x  = V_BEACON_CHARGE;
        cmd.angular.z = -FWD_TRIM_LEFT;

        if (bumped){ state=BACK; t_state=now; beacon_out_timing=false; ROS_WARN("[AVOID] bump beacon_approach -> BACK"); }
        break;
      }

      default:
        state = CRUISE; t_state = now;
        break;
    }

    vel_pub.publish(cmd);

    ROS_INFO_THROTTLE(1.0,
      "[STAT] st=%s route=%d prof=%s lux=%d avg=%d thr(%d/%d) glare=%d light_on=%d IR(raw=%.3f ema=%.3f best=%.3f) cap=%.0fms puckLost=%.0fms noSig=%.0fms v=%.2f w=%.2f",
      stateName(state),
      (int)g_route, g_prof.name,
      g_last_light, g_light.avg, LIGHT_BRIGHT_T, LIGHT_DARK_T,
      glare?1:0, g_light.light_on?1:0,
      (double)ir_raw, (double)ir, (double)ir_best,
      capture_ms, puck_lost_ms, beacon_no_sig_ms,
      cmd.linear.x, cmd.angular.z
    );

    rate.sleep();
  }

  restoreStdin();
  return 0;
}

