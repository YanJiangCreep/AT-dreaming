#include "zf_common_headfile.h"
#include "balance_control.h"

cascade_value_struct balance_cascade;
cascade_value_struct balance_cascade_resave;
cascade_value_struct steer_balance_cascade;
cascade_value_struct steer_balance_cascade_resave;
vint16 left_motor_duty_outtt;
vint16 right_motor_duty_outtt;

void first_order_complementary_filtering(cascade_common_value_struct *filter_value, int16 gyro_raw_data, int16 acc_raw_data)
{
    float gyro_temp = gyro_raw_data * filter_value->gyro_ration;
    float acc_temp = (acc_raw_data - filter_value->angle_temp) * filter_value->acc_ration;
    filter_value->angle_temp += ((gyro_temp + acc_temp) * filter_value->call_cycle);
    filter_value->filtering_angle = filter_value->angle_temp + filter_value->mechanical_zero;
}

void pid_control(pid_cycle_struct *pid_cycle, float target, float real)
{
    float proportion_value = target - real;
    pid_cycle->i_value += (proportion_value * pid_cycle->i_value_pro);
    pid_cycle->i_value = func_limit_ab(pid_cycle->i_value, -pid_cycle->i_value_max, pid_cycle->i_value_max);
    float differential_value = proportion_value - pid_cycle->p_value_last;
    pid_cycle->out = (int16)(pid_cycle->p * proportion_value + pid_cycle->i * pid_cycle->i_value + pid_cycle->d * differential_value);
    pid_cycle->out = func_limit_ab(pid_cycle->out, -pid_cycle->out_max, pid_cycle->out_max);
    pid_cycle->p_value_last = proportion_value;
}

void pid_control_incremental(pid_cycle_struct *pid_cycle, float target, float real)
{
    float proportion_value = 0;
    pid_cycle->i_value = target - real;
    float differential_value = proportion_value - 2 * pid_cycle->incremental_data[0] + pid_cycle->incremental_data[1];
    proportion_value = proportion_value - pid_cycle->incremental_data[0];
    pid_cycle->incremental_data[1] = pid_cycle->incremental_data[0];
    pid_cycle->incremental_data[0] = proportion_value;
    pid_cycle->out += (int16)(pid_cycle->p * proportion_value + pid_cycle->i * pid_cycle->i_value + pid_cycle->d * differential_value);
    pid_cycle->out = func_limit_ab(pid_cycle->out, -pid_cycle->out_max, pid_cycle->out_max);
}

//void first_order_complementary_filtering (cascade_common_value_struct *filter_value,int16 gyro_pitch_data,int16 acc_pitch_data)
//{
//    float gyro_temp;
//    float acc_temp;
//
//    gyro_temp=gyro_raw_data*filter_value->gyro_ration;
//    acc_temp=(acc_raw_data-filter_value->angle_temp)*filter_value->acc_ration;
//    filter_value->angle_temp +=((gyro_temp+acc_temp)*filter_value->call_cycle);
//    filter_value->filtering_angle=filter_value->angle_temp+filter_value->mechanical_zero;
//}

void balance_cascade_init(void)
{
    balance_cascade.cascade_value.gyro_raw_data = &imu660ra_gyro_y;
    balance_cascade.cascade_value.acc_raw_data = &imu660ra_acc_x;
    balance_cascade.cascade_value.gyro_ration = 4.0f;
    balance_cascade.cascade_value.acc_ration = 8.0f;
    balance_cascade.cascade_value.call_cycle = 0.005f;
    balance_cascade.cascade_value.mechanical_zero = -400;
    balance_cascade.cascade_value.filtering_angle = -balance_cascade.cascade_value.mechanical_zero;
    balance_cascade.cascade_value.angle_temp = -balance_cascade.cascade_value.mechanical_zero;

    balance_cascade.angular_speed_cycle.i_value_max = 1000;
    balance_cascade.angular_speed_cycle.i_value_pro = 0.1f;
    balance_cascade.angular_speed_cycle.out_max = 10000;
    balance_cascade.angular_speed_cycle.p = 0.5f;
    balance_cascade.angular_speed_cycle.i = 0.0f;
    balance_cascade.angular_speed_cycle.d = 0.0f;

    balance_cascade.angle_cycle.i_value_max = 4000;
    balance_cascade.angle_cycle.i_value_pro = 0.05f;
    balance_cascade.angle_cycle.out_max = 8000;
    balance_cascade.angle_cycle.p = 8.0f;
    balance_cascade.angle_cycle.i = 0.0f;
    balance_cascade.angle_cycle.d = 0.0f;

    balance_cascade.speed_cycle.i_value_max = 4000;
    balance_cascade.speed_cycle.i_value_pro = 0.5f;
    balance_cascade.speed_cycle.out_max = 1500;
    balance_cascade.speed_cycle.p = 7.0f;
    balance_cascade.speed_cycle.i = 0.0f;
    balance_cascade.speed_cycle.d = 0.0f;

    steer_balance_cascade.cascade_value.gyro_raw_data = &imu660ra_gyro_x;
    steer_balance_cascade.cascade_value.acc_raw_data = &imu660ra_acc_y;
    steer_balance_cascade.cascade_value.gyro_ration = 4.0f;
    steer_balance_cascade.cascade_value.acc_ration = 4.0f;
    steer_balance_cascade.cascade_value.call_cycle = 0.005f;
    steer_balance_cascade.cascade_value.mechanical_zero = 0;
    steer_balance_cascade.cascade_value.filtering_angle = 0;
    steer_balance_cascade.cascade_value.angle_temp = 0;

    steer_balance_cascade.angular_speed_cycle.i_value_max = 1000;
    steer_balance_cascade.angular_speed_cycle.i_value_pro = 0.1f;
    steer_balance_cascade.angular_speed_cycle.out_max = 10000;
    steer_balance_cascade.angular_speed_cycle.p = 0.0f;
    steer_balance_cascade.angular_speed_cycle.i = 0.0f;
    steer_balance_cascade.angular_speed_cycle.d = 0.0f;

    steer_balance_cascade.angle_cycle.i_value_max = 4000;
    steer_balance_cascade.angle_cycle.i_value_pro = 0.05f;
    steer_balance_cascade.angle_cycle.out_max = 300;
    steer_balance_cascade.angle_cycle.p = 0.0f;
    steer_balance_cascade.angle_cycle.i = 0.004f;  // 0.006f; 0.004是山东省比赛
    steer_balance_cascade.angle_cycle.d = 0.0f;

    steer_balance_cascade.speed_cycle.i_value_max = 4000;
    steer_balance_cascade.speed_cycle.i_value_pro = 0.05f;
    steer_balance_cascade.speed_cycle.out_max = 1500;
    steer_balance_cascade.speed_cycle.p = 0.0f;
    steer_balance_cascade.speed_cycle.i = 0.0f;
    steer_balance_cascade.speed_cycle.d = 0.0f;

    memcpy(&balance_cascade_resave, &balance_cascade, sizeof(balance_cascade_resave));
    memcpy(&steer_balance_cascade_resave, &steer_balance_cascade, sizeof(steer_balance_cascade_resave));
}
