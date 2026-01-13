/*
 * menu.c
 */
#include "menu.h"

// ---------------- 外部变量引用 ----------------
// 需要读取 GPS.c 中的 gnss 结构体
extern gnss_info_struct gnss; 

// 需要读取 IMU.c 中的姿态角数据
extern float Daty_Z;       // 偏航角 (Yaw)
extern float Daty_X;       // 翻滚角 (Roll)
extern float Daty_Y;       // 俯仰角 (Pitch)
extern IMU_param_t IMU_Data; // 包含原始角速度

// ---------------- 全局变量定义 ----------------
volatile int current_page = PAGE_GPS; // 当前页面默认为 GPS 页

// ---------------- 函数定义 ----------------

// 菜单初始化（如果有需要初始化的静态变量放在这里）
void Menu_Init(void) {
    current_page = PAGE_GPS;
}

// 显示 GPS 详情页
void Show_Page_GPS(void)
{
    ips200_show_string(0, 0, "=== GPS INFO ===");
    
    // 显示定位状态
    ips200_show_string(0, 30, "State:");
    // 引用 gnss.state
    if(gnss.state) 
        ips200_show_string(60, 30, "FIXED "); //以此判断GPS是否锁定
    else           
        ips200_show_string(60, 30, "SEARCH");

    // 显示经纬度
    ips200_show_string(0, 50, "Lat:"); 
    ips200_show_float(40, 50, gnss.latitude, 3, 6);
    
    ips200_show_string(0, 70, "Lon:"); 
    ips200_show_float(40, 70, gnss.longitude, 3, 6);
    
    // 显示方向
    ips200_show_string(0, 90, "Dir:"); 
    ips200_show_float(40, 90, gnss.direction, 3, 2);
    
    // 底部按键提示
    ips200_show_string(0, 220, "[S3]Next [S4]Prev");
}

// 显示 IMU 详情页
void Show_Page_IMU(void)
{
    ips200_show_string(0, 0, "=== IMU INFO ===");

    // === 【修改】显示变量名为 euler.xxx ===
    ips200_show_string(0, 30, "Yaw(Z):");
    ips200_show_float(60, 30, euler.yaw, 4, 2); //

    ips200_show_string(0, 50, "Pit(Y):");
    ips200_show_float(60, 50, euler.pitch, 4, 2);

    ips200_show_string(0, 70, "Rol(X):");
    ips200_show_float(60, 70, euler.roll, 4, 2);
    
    // 显示原始角速度
//    ips200_show_string(0, 100, "Gyr_Z:");
//    ips200_show_float(60, 100, IMU_Data.gyro_z, 4, 3);

    ips200_show_string(0, 220, "[S5]Zero [S6]Func");
}

// 显示综合信息页
void Show_Page_Combined(void)
{
    ips200_show_string(0, 0, "=== SYSTEM ===");
    
    // 同时显示 GPS 方向和 IMU 方向，方便对比
    ips200_show_string(0, 40, "GPS Dir:");
    ips200_show_float(80, 40, gnss.direction, 3, 1);
    
    ips200_show_string(0, 60, "IMU Yaw:");
    ips200_show_float(80, 60, euler.yaw, 3, 1);
    
    // 可以在这里加一些逻辑判断显示
    if(gnss.state)
        ips200_show_string(0, 100, "GPS Ready");
    else
        ips200_show_string(0, 100, "GPS Wait...");
}

// 统一刷新入口，主函数只需要调用这个
void Menu_Refresh(void)
{
    switch(current_page)
    {
        case PAGE_GPS:
            Show_Page_GPS();
            break;
        case PAGE_IMU:
            Show_Page_IMU();
            break;
        case PAGE_COMBINED:
            Show_Page_Combined();
            break;
        default:
            current_page = PAGE_GPS;
            break;
    }
}