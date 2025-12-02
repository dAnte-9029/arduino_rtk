#include "Trajectory.h"
#include <math.h>

static inline float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline float normalizeAngle(float a)
{
  while (a > PI) a -= 2.0f * PI;
  while (a < -PI) a += 2.0f * PI;
  return a;
}

bool computePurePursuit(const Pose2D &pose,
                        const Target2D &target,
                        const ControllerGains &gains,
                        float &cmd_v_mps,
                        float &cmd_omega_radps)
{
  if (!pose.valid || !target.valid) return false;

  const float dx = target.x_m - pose.x_m;  // ENU frame
  const float dy = target.y_m - pose.y_m;
  const float dist = sqrtf(dx * dx + dy * dy);
  if (dist < 0.05f) { // within 5 cm
    cmd_v_mps = 0.0f;
    cmd_omega_radps = 0.0f;
    return true;
  }

  // Transform target into vehicle frame (x forward, y left) using yaw (ENU, CCW+)
  const float c = cosf(pose.yaw_rad);
  const float s = sinf(pose.yaw_rad);
  const float x_vf =  c * dx + s * dy;
  const float y_vf = -s * dx + c * dy;

  const float Ld = gains.lookahead_m > 0.05f ? gains.lookahead_m : 0.3f;
  // Pure pursuit curvature kappa = 2*y / (Ld^2)
  const float kappa = 2.0f * y_vf / (Ld * Ld);

  // Speed scheduling: proportional to forward projection, limited
  float v = gains.max_v_mps * clampf(x_vf / (Ld + 1e-3f), 0.0f, 1.0f);
  float omega = clampf(kappa * v, -gains.max_omega_radps, gains.max_omega_radps);

  cmd_v_mps = clampf(v, -gains.max_v_mps, gains.max_v_mps);
  cmd_omega_radps = omega;
  return true;
}


