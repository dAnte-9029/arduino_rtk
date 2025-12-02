#ifndef __TRAJECTORY_H_
#define __TRAJECTORY_H_

#include <Arduino.h>
#include "Mavlink_Link.h"

typedef struct
{
  float lookahead_m;        // pure pursuit lookahead distance (m)
  float max_v_mps;          // max linear speed (m/s)
  float max_omega_radps;    // max angular speed (rad/s)
} ControllerGains;

bool computePurePursuit(const Pose2D &pose,
                        const Target2D &target,
                        const ControllerGains &gains,
                        float &cmd_v_mps,
                        float &cmd_omega_radps);

#endif


