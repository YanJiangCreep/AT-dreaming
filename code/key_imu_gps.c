#include "zf_common_headfile.h"
#include <math.h>
#include <string.h> // memset

#define DEG_TO_RAD (3.14159265358979 / 180.0)

EKF_State Finally_Kalman;

void GPS_to_Local(float lat_now, float lon_now,
                  float lat_ref, float lon_ref,
                  float* x_out, float* y_out)
{
    float lat_avg_rad = (lat_now + lat_ref) / 2.0f * DEG_TO_RAD;
    float dy = (lat_now - lat_ref) * 111000.0f;
    float dx = (lon_now - lon_ref) * 111000.0f * cosf(lat_avg_rad);

    *x_out = dx;
    *y_out = dy;
}


void EKF_Init(EKF_State* ekf, float gps_x, float gps_y, float imu_theta_rad) {
    ekf->x = gps_x;
    ekf->y = gps_y;
    ekf->theta = imu_theta_rad;

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            ekf->P[i][j] = (i == j) ? 0.1f : 0.0f;

    ekf->initialized = 1;
}

void EKF_Accumulate(EKF_State* ekf, float delta_distance, float imu_theta_rad)
{
    float dx = delta_distance * cosf(imu_theta_rad);
    float dy = delta_distance * sinf(imu_theta_rad);

    ekf->delta_x_accum += dx;
    ekf->delta_y_accum += dy;
}


void EKF_Update_Pos(EKF_State* ekf,
                    float gps_lat, float gps_lon,
                    float lat_ref, float lon_ref,
                    float imu_theta_rad)
{
    if (!ekf->initialized) {
        float gps_x, gps_y;
        GPS_to_Local(gps_lat, gps_lon, lat_ref, lon_ref, &gps_x, &gps_y);
        EKF_Init(ekf, gps_x, gps_y, imu_theta_rad);
        return;
    }

    float gps_x = 0, gps_y = 0;
    GPS_to_Local(gps_lat, gps_lon, lat_ref, lon_ref, &gps_x, &gps_y);

    float theta = imu_theta_rad;
    float x_pred = ekf->x + ekf->delta_x_accum;
    float y_pred = ekf->y + ekf->delta_y_accum;
    float theta_pred = theta;

    float Q[3][3] = {
        {0.5f, 0, 0},
        {0, 0.5f, 0},
        {0, 0, 0.08f}
    };

    float P_pred[3][3] = {{0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            P_pred[i][j] = ekf->P[i][j] + Q[i][j];

    float H[2][3] = {
        {1, 0, 0},
        {0, 1, 0}
    };

    float R[2][2] = {
        {0.1f, 0},
        {0, 0.1f}
    };

    float z[2] = {gps_x, gps_y};
    float hx[2] = {x_pred, y_pred};
    float y_res[2] = {z[0] - hx[0], z[1] - hx[1]};

    // º∆À„S = H * P_pred * H^T + R
    float temp[2][3] = {{0}};
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                temp[i][j] += H[i][k] * P_pred[k][j];

    float S[2][2] = {{0}};
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 3; ++k)
                S[i][j] += temp[i][k] * H[j][k];

    S[0][0] += R[0][0]; S[0][1] += R[0][1];
    S[1][0] += R[1][0]; S[1][1] += R[1][1];

    float detS = S[0][0]*S[1][1] - S[0][1]*S[1][0];
    if (fabs(detS) < 1e-6) return;

    float invS[2][2] = {
        { S[1][1]/detS, -S[0][1]/detS},
        {-S[1][0]/detS,  S[0][0]/detS}
    };

    // º∆À„K
    float PHt[3][2] = {{0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 3; ++k)
                PHt[i][j] += P_pred[i][k] * H[j][k];

    float K_final[3][2] = {{0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k)
                K_final[i][j] += PHt[i][k] * invS[k][j];

    ekf->x = x_pred + K_final[0][0]*y_res[0] + K_final[0][1]*y_res[1];
    ekf->y = y_pred + K_final[1][0]*y_res[0] + K_final[1][1]*y_res[1];
    ekf->theta = theta_pred;

    float KH[3][3] = {{0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 2; ++k)
                KH[i][j] += K_final[i][k] * H[k][j];

    float I_KH[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            I_KH[i][j] = (i == j ? 1.0f : 0.0f) - KH[i][j];

    float P_new[3][3] = {{0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                P_new[i][j] += I_KH[i][k] * P_pred[k][j];

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            ekf->P[i][j] = P_new[i][j];

    ekf->delta_x_accum = 0;
    ekf->delta_y_accum = 0;
}
