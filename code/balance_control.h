#ifndef BALANCE_CONTROL_H_
#define BALANCE_CONTROL_H_
#include "zf_common_typedef.h"

typedef struct {
    float i_value;
    float i_value_pro;
    float i_value_max;
    float p_value_last;
    float out;
    float p, i, d;
    float out_max;
    float incremental_data[3];
} pid_cycle_struct;

typedef struct {
    int16 *gyro_raw_data;       // 陀螺仪原始数据
    int16 *acc_raw_data;        // 加速度原始数据
    float gyro_ration;          // 一阶互补滤波中陀螺仪滤波信任程度
    float acc_ration;           // 一阶互补滤波中的加速度滤波信任程度
    float call_cycle;           // 互补滤波函数的调用周期 单位s(秒)
    float angle_temp;           // 互补滤波中保存上一次计算量
    float mechanical_zero;      // 机械零点
    float filtering_angle;      // 滤波后的角度
} cascade_common_value_struct;

typedef struct {
    cascade_common_value_struct cascade_value;
    pid_cycle_struct angular_speed_cycle;
    pid_cycle_struct angle_cycle;
    pid_cycle_struct speed_cycle;
} cascade_value_struct;

extern cascade_value_struct balance_cascade;
extern cascade_value_struct balance_cascade_resave;
extern cascade_value_struct steer_balance_cascade;
extern cascade_value_struct steer_balance_cascade_resave;
extern vint16 left_motor_duty_outtt;
extern vint16 right_motor_duty_outtt;

void first_order_complementary_filtering(cascade_common_value_struct *filter_value, int16 gyro_raw_data, int16 acc_raw_data);
void pid_control(pid_cycle_struct *pid_cycle, float target, float real);
void pid_control_incremental(pid_cycle_struct *pid_cycle, float target, float real);
void balance_cascade_init(void);

#endif
