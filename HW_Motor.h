#ifndef HW_Motor_h
#define HW_Motor_h

#include "Arduino.h"
#include "inttypes.h"

#define DEV_ADDR 0x32

/* 电机速度控制寄存器 */
#define SET_SPEED_ADDR            0xC0

/* 电机速度获取寄存器 */
#define GET_SPEED_ADDR            0xC1

/* 获取编码器数值寄存器 */
#define GET_ENCODER_COUNT_ADDR    0xC2

/* 清除编码器数值寄存器 */
#define CLEAR_ENCODER_COUNT_ADDR  0xC3

/* 高速编码电机 减速比:1:48 */
#define MOTOR_TYPE_TT             0xCA

/* JGB37-520霍尔直流减速编码电机 减速比:1:30 */
#define MOTOR_TYPE_JGB37_520R30      0xCB



class Motor
{
  public:
    void begin();
    
    /**
     * @brief 电机速度设置函数
     * 
     * @param  motor_type 
     *  @arg  MOTOR_TYPE_TT
     *  @arg  MOTOR_TYPE_JGB37_520R30
     *
     * @param  id 
     *  @arg  电机id号 id为1或2
     * 
     * @param  mode 
     *  @arg  0-闭环控制
     *  @arg  1-开环控制
     * 
     * @param  velocity 
     *  @arg -电机开环运动时，速度可调节范围为-100 ~ 100 正负号代表运动方向
     *       -电机闭环运动时，速度可调节范围为-4.3~4.3，单位：rps/s
     * @return true  -设置成功
     *         false -设置失败
     */
    bool set_speed(uint8_t motor_type, uint8_t id, uint8_t mode, float velocity);

    /**
     * @brief 获取电机速度
     * 
     * @param  id 
     *  @arg 电机id号 id为1或2
     * 
     * @return 电机速度
     */
    float get_speed(uint8_t id);

    /**
     * @brief 获取电机编码器记录的数值
     * 
     * @param  id 
     *  @arg 电机id号 id为1或2
     * 
     * @return 电机编码器记录的数值 数值区间为:[0,65535]
     */
    uint16_t get_encoder_count(uint8_t id);

     /**
     * @brief 清除电机编码器记录的数值
     * 
     * @param  id 
     *  @arg 电机id号 id为1或2
     * 
     * @return true  -清除成功
     *         false -清除失败 
     */
    bool clear_encoder_count(uint8_t id);   
};

#endif