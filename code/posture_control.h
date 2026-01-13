#ifndef POSTURE_CONTROL_H_
#define POSTURE_CONTROL_H_
#include "zf_common_typedef.h"

extern vint16 tuibu_jiajian;
extern float TKd, TKp;
extern int pwm_out, target_speed;
extern float img_kp, img_kp2, img_kd, gkd;

void dynamic_steer_control(void);
void dynamic_motor_control(void);
void imu_data_get(void);
void dynamic_value_control(void);
void pit_isr_callback(void);

#endif
