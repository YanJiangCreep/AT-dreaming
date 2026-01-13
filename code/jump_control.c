#include "zf_common_headfile.h"
#include "user_values.h"
#include "steer_control.h"
#include "jump_control.h"

void jump_step_a(int step_num)
{
    switch (step_num)
    {
        case 1:
            steer_duty_set(&steer_1, steer_1.center_num - 3800);
            steer_duty_set(&steer_2, steer_2.center_num - 3800);
            steer_duty_set(&steer_3, steer_3.center_num + 3800);
            steer_duty_set(&steer_4, steer_4.center_num + 3800);
            break;
        case 2:
            steer_duty_set(&steer_1, steer_1.center_num);
            steer_duty_set(&steer_2, steer_2.center_num);
            steer_duty_set(&steer_3, steer_3.center_num);
            steer_duty_set(&steer_4, steer_4.center_num);
            break;
        case 3:
            steer_duty_set(&steer_1, steer_1.center_num - 1400);
            steer_duty_set(&steer_2, steer_2.center_num - 1400);
            steer_duty_set(&steer_3, steer_3.center_num + 1400);
            steer_duty_set(&steer_4, steer_4.center_num + 1400);
            break;
        case 4:
            steer_control(&steer_1, -14);
            steer_control(&steer_2, -14);
            steer_control(&steer_3, -14);
            steer_control(&steer_4, -14);
            break;
    }
}

const jump_control_struct jump_control_config[] = {
    { 0, 108, jump_step_a },
    { 108, 250, jump_step_a },
    { 250, 350, jump_step_a },
    { 350, 450, jump_step_a },
};

const uint8_t jump_step = sizeof(jump_control_config) / sizeof(jump_control_struct);

void dynamic_jump_control(void)
{
    if (jump_flag && run_flag)
    {
        jump_time++;
        if (jump_time < jump_control_config[jump_step - 1].max)
        {
            for (int i = 0; i < jump_step; i++)
            {
                if (jump_time >= jump_control_config[i].min && jump_time <= jump_control_config[i].max)
                {
                    jump_control_config[i].handler(i + 1);
                    break;
                }
            }
        }
        else
        {
            jump_flag = 0;
            jump_time = 0;
        }
    }
}
