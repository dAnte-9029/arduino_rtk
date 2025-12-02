#ifndef __MAVLINK_LINK_H_
#define __MAVLINK_LINK_H_

#include <Arduino.h>

typedef struct
{
  float x_m;      // ENU: x East (m)
  float y_m;      // ENU: y North (m)
  float yaw_rad;  // yaw in radians, ENU frame (CCW positive)
  bool valid;
} Pose2D;

typedef struct
{
  float x_m;  // ENU target x (m)
  float y_m;  // ENU target y (m)
  bool valid;
} Target2D;

typedef struct
{
  float v_mps;      // forward velocity command (m/s)
  float omega_rad;  // yaw rate command (rad/s), CCW positive
  bool valid;
} CmdVel2D;

class MavlinkLink
{
public:
  MavlinkLink();
  void begin(Stream *serial_io, uint32_t baud);
  void update();

  bool getPose(Pose2D &out) const;
  bool getTarget(Target2D &out) const;
  bool getCmd(CmdVel2D &out) const;

private:
  Stream *io;

  Pose2D pose;
  Target2D target;
  CmdVel2D cmd;
  bool have_pos;
  bool have_yaw;
  bool have_cmd;

  static float normalizeAngle(float a);
};

#endif


