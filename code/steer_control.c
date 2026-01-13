#include "zf_common_headfile.h"
#include "pin_config.h"
#include "steer_control.h"

steer_control_struct steer_1, steer_2, steer_3, steer_4;

void steer_control_init(void)
{
    steer_1.pwm_pin = STEER_1_PWM; steer_1.control_frequency = STEER_1_FRE;
    steer_1.steer_dir = STEER_1_DIR; steer_1.center_num = STEER_1_CENTER;
    steer_2.pwm_pin = STEER_2_PWM; steer_2.control_frequency = STEER_2_FRE;
    steer_2.steer_dir = STEER_2_DIR; steer_2.center_num = STEER_2_CENTER;
    steer_3.pwm_pin = STEER_3_PWM; steer_3.control_frequency = STEER_3_FRE;
    steer_3.steer_dir = STEER_3_DIR; steer_3.center_num = STEER_3_CENTER;
    steer_4.pwm_pin = STEER_4_PWM; steer_4.control_frequency = STEER_4_FRE;
    steer_4.steer_dir = STEER_4_DIR; steer_4.center_num = STEER_4_CENTER;

    steer_1.now_location = steer_1.center_num;
    steer_2.now_location = steer_2.center_num;
    steer_3.now_location = steer_3.center_num;
    steer_4.now_location = steer_4.center_num;

    pwm_init(steer_1.pwm_pin, steer_1.control_frequency, steer_1.now_location);
    pwm_init(steer_2.pwm_pin, steer_2.control_frequency, steer_2.now_location);
    pwm_init(steer_3.pwm_pin, steer_3.control_frequency, steer_3.now_location);
    pwm_init(steer_4.pwm_pin, steer_4.control_frequency, steer_4.now_location);
}

void steer_duty_set(steer_control_struct* control_data, int16_t duty)
{
    control_data->now_location = duty;
    duty = (duty > 10000) ? 10000 : ((duty < -10000) ? -10000 : duty);
    pwm_set_duty(control_data->pwm_pin, duty);
}

void steer_control(steer_control_struct* control_data, int16_t move_num)
{
    int16_t target_location = control_data->center_num + move_num * control_data->steer_dir;
    steer_duty_set(control_data, target_location);
}

void steer_lift_init_position(void)
{
    // 设置舵机到抬起初始位置（类似TC264的servo_set_pwm）
    steer_control(&steer_1, 0);      // 舵机1：中心+0
    steer_control(&steer_2, 0);      // 舵机2：中心+0
    steer_control(&steer_3, 0);      // 舵机3：中心+0
    steer_control(&steer_4, 0);      // 舵机4：中心+0
    // 注：如需调整初始角度，修改参数即可
}
