#include "Akerman_chassis.h"

#define PI 3.141592654f

static inline float linear_speed_to_rps(AkermanObjectTypeDef *self,  float speed)
{
    return speed / (PI * self->wheel_diameter);
}

/* 线速度以逆时针为正方向 */
static void chassis_object_init(AkermanObjectTypeDef *self)
{
  self->l = LR_WHEELBASE;
  self->d = HALF_FR_WHEELBASE;
  self->wheel_diameter = WHEEL_DIAMETER;
  self->vl = 0;
  self->vr = 0;
  self->theta = 0;
}

void Akerman::begin()
{
    chassis_object_init(&akerman);
    motor.begin();
    servos.begin();
}

/* v:mm/s omega:rad/s */
void Akerman::move(uint8_t motor_type, float v, float omega)
{
  float akerman_vr, akerman_vl, akerman_theta;

  if(v == 0.0f)
  {
      akerman_vr = v;
      akerman_vl = v;
      akerman_theta = 0;
  }
  else
  {
      akerman_vr = v + omega * akerman.d;
      akerman_vl = v - omega * akerman.d;
      akerman_theta = atan2(akerman.l * omega, v);
  }
  
  akerman_theta = omega == 0.0f ? 0.0f : akerman_theta;

  if(akerman_theta >= PI / 5.0f)
  {
      akerman_theta = PI / 5.0f;
  }
  else if(akerman_theta <= -PI / 5.0f)
  {
      akerman_theta = -PI / 5.0f;
  }

  akerman.theta = (2000 / PI) * akerman_theta + 1500; //求转向角
  akerman.vr = linear_speed_to_rps(&akerman,  akerman_vr);
  akerman.vl = linear_speed_to_rps(&akerman,  akerman_vl);

  servos.set_servo(4, (uint16_t)akerman.theta);
  motor.set_speed(motor_type, 1, 0, akerman.vr);
  motor.set_speed(motor_type, 2, 0, akerman.vl); 


}

float Akerman::get_right_wheel_speed_result()
{
    return motor.get_speed(1);
}

float Akerman::get_left_wheel_speed_result()
{
    return motor.get_speed(2);
}

float Akerman::cal_right_wheel_speed()
{
    return akerman.vr;
}

float Akerman::cal_left_wheel_speed()
{
    return akerman.vl;
}

float Akerman::cal_servo_angle_result()
{
    return akerman.theta;
}