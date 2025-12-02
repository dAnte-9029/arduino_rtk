#ifndef AKERMAN_CHASSIS_H
#define AKERMAN_CHASSIS_H

#include "HW_Motor.h"
#include "HW_Servos.h"

#define  LR_WHEELBASE       121.0f /* mm */
#define  HALF_FR_WHEELBASE   78.5f /* mm */
#define  WHEEL_DIAMETER      68.5f /* mm */

#ifdef __cplusplus
extern "C" 
{
#endif

typedef struct
{
  float l;
  float d;
  float wheel_diameter;
  float v;
  float omega;
  float vr;
  float vl;
  float theta;
}AkermanObjectTypeDef;



#ifdef __cplusplus
} // extern "C"
#endif



class Akerman
{
  private:
    AkermanObjectTypeDef akerman;
    Motor motor;
    Servos servos;

  public:
    void begin();
    /**
     * @brief 底盘运动函数
     * 
     * @param  motor_type
     *  @arg MOTOR_TYPE_TT
     *  @arg MOTOR_TYPE_JGB37_520R30
     * 
     * @param  v
     *  @arg 小车线速度，单位：mm/s
     *
     * @param  omega
     *  @arg 小车角速度，单位：rad/s   
     *  
     * @return NULL
     *         
     */
    void move(uint8_t motor_type, float v, float omega);
    float get_right_wheel_speed_result(void);
    float get_left_wheel_speed_result(void);
    float cal_right_wheel_speed(void);
    float cal_left_wheel_speed(void);
    float cal_servo_angle_result(void);
};

#endif