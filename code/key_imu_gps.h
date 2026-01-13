/*
 * key_imu_gps.h
 *
 *  Created on: 2025年7月2日
 *      Author: Administrator
 */

#ifndef CODE_KEY_CODE_KEY_IMU_GPS_H_
#define CODE_KEY_CODE_KEY_IMU_GPS_H_

typedef struct {
    float x;       // 位置x，单位：米（相对参考点）
    float y;       // 位置y，单位：米
    float theta;   // 航向角，单位：弧度
    float P[3][3]; // 协方差矩阵
    int initialized; // 标记是否已初始化

    float delta_x_accum; // 累积的x方向增量（米）
    float delta_y_accum; // 累积的y方向增量（米）
} EKF_State;

extern EKF_State Finally_Kalman;

void GPS_to_Local(float lat_now, float lon_now,
                  float lat_ref, float lon_ref,
                  float* x_out, float* y_out);
void EKF_Init(EKF_State* ekf, float gps_x, float gps_y, float imu_theta_rad);
void EKF_Accumulate(EKF_State* ekf, float delta_distance, float imu_theta_rad);
void EKF_Update_Pos(EKF_State* ekf,
                    float gps_lat, float gps_lon,
                    float lat_ref, float lon_ref,
                    float imu_theta_rad);

#endif /* CODE_KEY_CODE_KEY_IMU_GPS_H_ */
