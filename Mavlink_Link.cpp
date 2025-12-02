#include "Mavlink_Link.h"
#include <math.h>

// 轻量串口文本协议：
// POSE,x_m,y_m,yaw_rad\n
// TARGET,x_m,y_m\n
// CMD,v_mps,omega_rad\n

MavlinkLink::MavlinkLink()
  : io(NULL), have_pos(false), have_yaw(false), have_cmd(false)
{
  pose = {0, 0, 0, false};
  target = {0, 0, false};
  cmd = {0, 0, false};
}

void MavlinkLink::begin(Stream *serial_io, uint32_t baud)
{
  io = serial_io;
}

bool MavlinkLink::getPose(Pose2D &out) const
{
  if (!pose.valid) return false;
  out = pose;
  return true;
}

bool MavlinkLink::getTarget(Target2D &out) const
{
  if (!target.valid) return false;
  out = target;
  return true;
}

bool MavlinkLink::getCmd(CmdVel2D &out) const
{
  if (!cmd.valid) return false;
  out = cmd;
  return true;
}

float MavlinkLink::normalizeAngle(float a)
{
  while (a > PI) a -= 2.0f * PI;
  while (a < -PI) a += 2.0f * PI;
  return a;
}

static bool startsWith(const char *s, const char *prefix)
{
  while (*prefix) { if (*s++ != *prefix++) return false; }
  return true;
}

static bool parseCsv3f(const char *line, float &a, float &b, float &c)
{
  int c1=-1,c2=-1,c3=-1; for(int i=0; line[i]!='\0'; ++i){ if(line[i]==','){ if(c1<0) c1=i; else if(c2<0) c2=i; else { c3=i; break; } } }
  if(c1<0||c2<0) return false; a=atof(line+c1+1); b=atof(line+c2+1); c = (c3>0)? atof(line+c3+1):0; return true;
}

void MavlinkLink::update()
{
  if (!io) return;
  static char rx_buf[160];
  static size_t rx_len = 0;
  while (io->available()) {
    char ch = (char)io->read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      rx_buf[rx_len] = '\0';
      if (startsWith(rx_buf, "POSE")) {
        float x,y,yaw; if (parseCsv3f(rx_buf, x,y,yaw)) { pose.x_m=x; pose.y_m=y; pose.yaw_rad=normalizeAngle(yaw); have_pos=true; have_yaw=true; pose.valid=true; }
      } else if (startsWith(rx_buf, "TARGET")) {
        float x,y,d; if (parseCsv3f(rx_buf, x,y,d)) { target.x_m=x; target.y_m=y; target.valid=true; }
      } else if (startsWith(rx_buf, "CMD")) {
        float v,omega,d; if (parseCsv3f(rx_buf, v, omega, d)) { cmd.v_mps=v; cmd.omega_rad=omega; cmd.valid=true; have_cmd=true; }
      }
      rx_len = 0;
    } else {
      if (rx_len + 1 < sizeof(rx_buf)) rx_buf[rx_len++] = ch; else rx_len = 0;
    }
  }
}


