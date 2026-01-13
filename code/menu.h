/*
 * menu.h
 * 用于管理屏幕菜单显示逻辑
 */
#ifndef _MENU_H_
#define _MENU_H_

#include "zf_common_headfile.h" // 包含工程公共头文件，确保能访问 ips200 等函数

// 定义页面枚举，方便在 main 和 menu 中通用
typedef enum {
    PAGE_GPS = 0,    // GPS详情页
    PAGE_IMU,        // 陀螺仪详情页
    PAGE_COMBINED,   // 综合显示页
    PAGE_MAX         // 页面总数
} Page_State_t;

// 声明外部变量，让 main.c 可以访问和修改
extern volatile int current_page; 

// 函数声明
void Menu_Init(void);           // 菜单相关变量初始化
void Show_Page_GPS(void);       // 显示 GPS 页面
void Show_Page_IMU(void);       // 显示 IMU 页面
void Show_Page_Combined(void);  // 显示综合页面
void Menu_Refresh(void);        // 统一刷新入口

#endif