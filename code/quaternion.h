
#ifndef CODE_QUATERNION_H_
#define CODE_QUATERNION_H_

extern uint8 gyro_offset_flag;//陀螺仪标定完成标志位

//typedef struct
//{
//    float Xdata;
//    float Ydata;
//    float Zdata;
//
//}gyro_param_t;
// 定义四元数结构体
typedef struct {
    float q0;  // 四元数实部
    float q1;  // 四元数虚部 i
    float q2;  // 四元数虚部 j
    float q3;  // 四元数虚部 k
} Quaternion;

// 定义欧拉角结构体
typedef struct {
    float roll;   // 滚转角
    float pitch;  // 俯仰角
    float yaw;    // 偏航角
} EulerAngle;

// 声明全局变量
extern Quaternion quat;
extern EulerAngle euler;

// 函数声明
void quaternion_init(void);
void quaternion_update(void);
void quaternion_to_euler(void);
void euler_get(void);
void imu_init(void);


#endif /* CODE_QUATERNION_H_ */
