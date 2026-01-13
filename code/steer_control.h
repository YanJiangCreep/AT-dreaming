#ifndef STEER_CONTROL_H_
#define STEER_CONTROL_H_
#include "zf_common_typedef.h"

typedef struct {
    pwm_channel_enum pwm_pin;       // 使用PWM枚举类型（而非uint16）
    uint16_t control_frequency;
    int16_t steer_dir;
    int16_t center_num;
    int16_t now_location;
} steer_control_struct;

extern steer_control_struct steer_1, steer_2, steer_3, steer_4;

void steer_control_init(void);
void steer_duty_set(steer_control_struct* control_data, int16_t duty);
void steer_control(steer_control_struct* control_data, int16_t move_num);
void steer_lift_init_position(void);  // 舵机抬起初始位置

#endif
