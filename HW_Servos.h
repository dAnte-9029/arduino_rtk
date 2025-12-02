#ifndef HW_Servos_h
#define HW_Servos_h

#include <inttypes.h>

#define DEV_ADDR  0x32
#define SERVOS_ADDR 0xB0

class Servos
{
  private:
    int8_t offset[4];  //该值用于set_offset函数
  public:
    void begin(void);
    
    /* 舵机偏差控制函数 */
    bool set_offset(uint8_t id, int8_t val);

    /**
     * @brief 舵机位置控制函数
     * 
     * @param  id
     *  @arg 电机id号 id为1或2 
     * @param  pwm
     *  @arg 舵机PWM设置 可调节范围为500~2500
     * 
     * @return true or flase
     */
    bool set_servo(uint8_t id, uint16_t pwm);
};

#endif
