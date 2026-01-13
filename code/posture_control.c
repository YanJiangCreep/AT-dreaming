#include "zf_common_headfile.h"

extern volatile SharedData_t *shared_ptr;//需要传参就加
vint16 tuibu_jiajian;
float TKd = 0.0, TKp = 0.0;
int pwm_out = 0, target_speed = 0;
float img_kp = 0.2, img_kp2 = 0.0, img_kd = 0.0, gkd = 0.05;

void dynamic_steer_control(void)
{
    int16_t steer_output_duty = 0;
    int16_t steer_location_offset[4] = {0};
    int16_t steer_target_offset[4] = {0};
    static float steer_balance_angle = 0;
    static float steer_output_duty_filter = 0;

    steer_output_duty = (int16_t)(-func_limit_ab(balance_cascade.speed_cycle.out / 7, -350, 350) * 6);
    steer_output_duty_filter = (steer_output_duty_filter * 19 + (float)steer_output_duty) / 20.0f;

    if(jump_flag == 0)
        steer_balance_angle = func_limit_ab(steer_balance_cascade.angle_cycle.out, -300, 300) * 6;
    else
        steer_balance_angle = 0;

    steer_location_offset[0] = (steer_1.now_location - steer_1.center_num) * steer_1.steer_dir;
    steer_location_offset[1] = (steer_2.now_location - steer_2.center_num) * steer_2.steer_dir;
    steer_location_offset[2] = (steer_3.now_location - steer_3.center_num) * steer_3.steer_dir;
    steer_location_offset[3] = (steer_4.now_location - steer_4.center_num) * steer_4.steer_dir;

    steer_target_offset[0] = (int16_t)(-steer_output_duty_filter + (steer_balance_angle < 0 ? 0 : steer_balance_angle));
    steer_target_offset[1] = (int16_t)(steer_output_duty_filter - (steer_balance_angle > 0 ? 0 : steer_balance_angle));
    steer_target_offset[2] = (int16_t)(steer_output_duty_filter + (steer_balance_angle < 0 ? 0 : steer_balance_angle));
    steer_target_offset[3] = (int16_t)(-steer_output_duty_filter - (steer_balance_angle > 0 ? 0 : steer_balance_angle));

    if(run_flag == 1)
    {
        if(jump_flag == 0)
        {
            steer_control(&steer_1, func_limit_ab(steer_target_offset[0] - steer_location_offset[0], -10, 10));
            steer_control(&steer_2, func_limit_ab(steer_target_offset[1] - steer_location_offset[1], -10, 10));
            steer_control(&steer_3, func_limit_ab(steer_target_offset[2] - steer_location_offset[2], -10, 10));
            steer_control(&steer_4, func_limit_ab(steer_target_offset[3] - steer_location_offset[3], -10, 10));
        }
    }
    else
    {
        steer_control(&steer_1, func_limit_ab(steer_1.center_num - steer_1.now_location, -1, 1) * steer_1.steer_dir);
        steer_control(&steer_2, func_limit_ab(steer_2.center_num - steer_2.now_location, -1, 1) * steer_2.steer_dir);
        steer_control(&steer_3, func_limit_ab(steer_3.center_num - steer_3.now_location, -1, 1) * steer_3.steer_dir);
        steer_control(&steer_4, func_limit_ab(steer_4.center_num - steer_4.now_location, -1, 1) * steer_4.steer_dir);
    }
    tuibu_jiajian = steer_location_offset[0];
}

void dynamic_motor_control(void)
{
//    int16 left_motor_duty, right_motor_duty;
//    if(run_flag)
//    {
//        if(func_abs(balance_cascade.cascade_value.filtering_angle) > 4000)
//            run_flag = 0;
//
//        left_motor_duty = (int16)func_limit_ab(balance_cascade.angular_speed_cycle.out, -5000, 5000);
//        right_motor_duty = (int16)func_limit_ab(balance_cascade.angular_speed_cycle.out, -5000, 5000);
//        small_driver_set_duty(left_motor_duty, right_motor_duty);
//        left_motor_duty_outtt = left_motor_duty;
//        right_motor_duty_outtt = right_motor_duty;
//    }
//    else
//        small_driver_set_duty(0, 0);
//  small_driver_set_duty(1000, 1000);
}

void imu_data_get(void)
{
    imu660ra_get_acc();
    imu660ra_get_gyro();
    imu660ra_gyro_x -= 1;
    imu660ra_gyro_y -= 1;
    imu660ra_gyro_z += 2;
    imu660ra_gyro_y = -imu660ra_gyro_y;
    if(func_abs(imu660ra_gyro_y) <= 5) imu660ra_gyro_y = 0;
    if(func_abs(imu660ra_gyro_x) <= 5) imu660ra_gyro_x = 0;
    if(func_abs(imu660ra_gyro_z) <= 5) imu660ra_gyro_z = 0;
}

void dynamic_value_control(void)
{
    if(jump_flag)
    {
        balance_cascade.angle_cycle.p = balance_cascade_resave.angle_cycle.p * 0.5f;
        balance_cascade.speed_cycle.p = balance_cascade_resave.speed_cycle.p * 0.5f;
    }
    else
    {
        balance_cascade.angle_cycle.p = balance_cascade_resave.angle_cycle.p;
        balance_cascade.speed_cycle.p = balance_cascade_resave.speed_cycle.p;
    }
}

void pit_isr_callback(void)
{
    system_count++;
    euler_get();
    if(shared_ptr != 0) 
    {
        shared_ptr->acc_x  = imu660ra_acc_x;
        shared_ptr->acc_y  = imu660ra_acc_y;
        shared_ptr->acc_z  = imu660ra_acc_z;
        
        shared_ptr->gyro_x = imu660ra_gyro_x;
        shared_ptr->gyro_y = imu660ra_gyro_y;
        shared_ptr->gyro_z = imu660ra_gyro_z;
    }
    
    if(shared_ptr != 0) // 安全检查
    {
        shared_ptr->acc_x  = imu660ra_acc_x;
        shared_ptr->acc_y  = imu660ra_acc_y;
        shared_ptr->acc_z  = imu660ra_acc_z;
        
        shared_ptr->gyro_x = imu660ra_gyro_x;
        shared_ptr->gyro_y = imu660ra_gyro_y;
        shared_ptr->gyro_z = imu660ra_gyro_z;
    }
//    if(system_count % 20 == 0)
//    {
//        car_speed = (motor_value.receive_left_speed_data + motor_value.receive_right_speed_data) / 2;
//        pid_control(&balance_cascade.speed_cycle, 0, car_speed);
//    }
//
//    if(system_count % 5 == 0)
//    {
//        first_order_complementary_filtering(&balance_cascade.cascade_value,
//            *balance_cascade.cascade_value.gyro_raw_data, *balance_cascade.cascade_value.acc_raw_data);
//        pid_control(&balance_cascade.angle_cycle, 0, balance_cascade.cascade_value.filtering_angle);
//        first_order_complementary_filtering(&steer_balance_cascade.cascade_value,
//            *steer_balance_cascade.cascade_value.gyro_raw_data, *steer_balance_cascade.cascade_value.acc_raw_data);
//        pid_control_incremental(&steer_balance_cascade.angle_cycle, 0, -steer_balance_cascade.cascade_value.filtering_angle);
//    }
//
//    pid_control(&balance_cascade.angular_speed_cycle, balance_cascade.angle_cycle.out, (*balance_cascade.cascade_value.gyro_raw_data));
    dynamic_steer_control();
//    dynamic_motor_control();
}
