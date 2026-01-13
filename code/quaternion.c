

#include "zf_common_headfile.h"

// 全局变量定义
Quaternion quat = {1.0f, 0.0f, 0.0f, 0.0f};  // 初始化四元数
EulerAngle euler = {0.0f, 0.0f, 0.0f};       // 初始化欧拉角
gyro_param_t GyroOffset;               // 陀螺仪校准值
uint8 gyro_offset_flag=0;//陀螺仪零漂处理完成标定标志位

void gyroOffsetInit(void)
{
    gyro_offset_flag=0;
    GyroOffset.Xdata = 0;    //零漂定义
    GyroOffset.Ydata = 0;
    GyroOffset.Zdata = 0;
    for (uint16_t i = 0; i < 100; i++)
    {
        imu660ra_get_gyro();    // 获取陀螺仪角速度
        GyroOffset.Xdata += imu660ra_gyro_x;
        GyroOffset.Ydata += imu660ra_gyro_y;
        GyroOffset.Zdata += imu660ra_gyro_z;
        system_delay_ms (5);
    }

    GyroOffset.Xdata /= 100;
    GyroOffset.Ydata /= 100;
    GyroOffset.Zdata /= 100;
    gyro_offset_flag=1;

}

// 四元数初始化函数
void quaternion_init(void) {
    quat.q0 = 1.0f;
    quat.q1 = 0.0f;
    quat.q2 = 0.0f;
    quat.q3 = 0.0f;
}

// 四元数更新函数，基于陀螺仪角速度数据
void quaternion_update(void)
{
    // 获取陀螺仪数据并转换为弧度/秒
    // 获取原始角速度数据并去零偏
    imu660ra_get_gyro();

    float gx_raw = imu660ra_gyro_transition(imu660ra_gyro_x - GyroOffset.Xdata) * PI / 180.0f;
    float gy_raw = imu660ra_gyro_transition(imu660ra_gyro_y - GyroOffset.Ydata) * PI / 180.0f;
    float gz_raw = imu660ra_gyro_transition(imu660ra_gyro_z - GyroOffset.Zdata) * PI / 180.0f;

    // 对小角速度值置零（阈值滤波）
    if(fabsf(gx_raw) < 0.015f) gx_raw = 0;
    if(fabsf(gy_raw) < 0.015f) gy_raw = 0;
    if(fabsf(gz_raw) < 0.015f) gz_raw = 0;

    // 使用滤波后的角速度进行积分
    float gx = gx_raw;
    float gy = gy_raw;
    float gz = gz_raw;
    // 时间步长，1ms = 0.001s
    float dt = 0.001f;

    // 四元数微分方程
    float q0 = quat.q0;
    float q1 = quat.q1;
    float q2 = quat.q2;
    float q3 = quat.q3;
    //欧拉法求积分（一阶龙格库塔法）
    quat.q0 += (-q1 * gx - q2 * gy - q3 * gz) * 0.5f * dt;
    quat.q1 += ( q0 * gx + q2 * gz - q3 * gy) * 0.5f * dt;
    quat.q2 += ( q0 * gy - q1 * gz + q3 * gx) * 0.5f * dt;
    quat.q3 += ( q0 * gz + q1 * gy - q2 * gx) * 0.5f * dt;

    // 四元数归一化
    float norm = sqrtf(quat.q0 * quat.q0 + quat.q1 * quat.q1 + quat.q2 * quat.q2 + quat.q3 * quat.q3);
    quat.q0 /= norm;
    quat.q1 /= norm;
    quat.q2 /= norm;
    quat.q3 /= norm;
}

// 将四元数转换为欧拉角
void quaternion_to_euler(void) {
    // 计算欧拉角
    euler.roll  = atan2f(2.0f * (quat.q0 * quat.q1 + quat.q2 * quat.q3), 1.0f - 2.0f * (quat.q1 * quat.q1 + quat.q2 * quat.q2));
    euler.pitch = asinf(2.0f * (quat.q0 * quat.q2 - quat.q3 * quat.q1));
    euler.yaw   = atan2f(2.0f * (quat.q0 * quat.q3 + quat.q1 * quat.q2), 1.0f - 2.0f * (quat.q2 * quat.q2 + quat.q3 * quat.q3));

    // 将弧度转换为角度
    euler.roll  *= 180.0f / PI;
    euler.pitch *= 180.0f / PI;
    euler.yaw   *= 180.0f / PI;
}

void euler_get(void)
{
    if(gyro_offset_flag)
    {
        quaternion_update();
        quaternion_to_euler();
    }
}
void imu_init(void)
{   imu660ra_init();
    //pit_ms_init(CCU60_CH0, 1);
    gyroOffsetInit();
    quaternion_init();

}
