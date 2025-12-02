#include "MultiTimer.h"
#include "Akerman_chassis.h"
#include "Mavlink_Link.h"
#include "Trajectory.h"

Timers controlTimer;

Akerman akerman;
MavlinkLink px4;
static ControllerGains gains = {0.5f, 0.20f, 1.0f}; // UNO+TT室内：lookahead(m), max v(m/s), max omega(rad/s)

static const uint32_t CONTROL_PERIOD_US = 20000; // 50 Hz

uint32_t ticksGetFunc(void)
{
  return micros();
}

/* 50Hz 控制回调：读取PX4速度指令，驱动底盘 */
void timerControlCallback(Timers *ptimer, const void *userdata)
{
  px4.update();
  CmdVel2D cmd;
  if(px4.getCmd(cmd) && cmd.valid) {
    akerman.move(MOTOR_TYPE_TT, cmd.v_mps * 1000.0f, cmd.omega_rad);
  } else {
    akerman.move(MOTOR_TYPE_TT, 0.0f, 0.0f);
  }
  timerStart(ptimer, CONTROL_PERIOD_US, timerControlCallback, userdata);
}

void setup() {
  ticksFuncSet(ticksGetFunc);
  akerman.begin();
  
  /* 配置与PX4的串口（根据硬件实际调整串口与波特率） */
  #if defined(HAVE_HWSERIAL1)
    Serial1.begin(57600);
    px4.begin(&Serial1, 57600);
  #else
    Serial.begin(57600); // UNO 使用与PX4同一硬串口
    px4.begin(&Serial, 57600);
  #endif

  timerStart(&controlTimer, CONTROL_PERIOD_US, timerControlCallback, "50Hz control");
}

void loop() {
  timersTaskRunning();
}

