/*********************************************************************************************************************
* CYT4BB7 引脚配置（基于网表文件 Netlist_Schematic1_2026-01-02.tel 确认）
********************************************************************************************************************/
#ifndef PIN_CONFIG_H_
#define PIN_CONFIG_H_

//========== IMU660RA（H8接口-SPI2）==========
// 注意：IMU引脚已在 zf_device_imu660ra.h 中定义，默认使用SPI2: P15.0/1/2/3
// 如需修改，请直接修改 libraries/zf_device/zf_device_imu660ra.h 文件

//========== 舵机×4（J1/J2接口-PWM）==========
#define STEER_1_PWM      (TCPWM_CH09_P05_0)
#define STEER_1_FRE      (300)
#define STEER_1_DIR      (-1)
#define STEER_1_CENTER   (5000)

#define STEER_2_PWM      (TCPWM_CH10_P05_1)
#define STEER_2_FRE      (300)
#define STEER_2_DIR      (-1)
#define STEER_2_CENTER   (5000)

#define STEER_3_PWM      (TCPWM_CH11_P05_2)
#define STEER_3_FRE      (300)
#define STEER_3_DIR      (1)
#define STEER_3_CENTER   (4000)

#define STEER_4_PWM      (TCPWM_CH12_P05_3)
#define STEER_4_FRE      (300)
#define STEER_4_DIR      (1)
#define STEER_4_CENTER   (4000)

//========== 电机驱动小板（H19接口-无刷串口-UART0）==========
#define SMALL_DRIVER_UART      (UART_0)
#define SMALL_DRIVER_BAUDRATE  (460800)
#define SMALL_DRIVER_TX        (UART0_TX_P00_1)
#define SMALL_DRIVER_RX        (UART0_RX_P00_0)

//========== 蜂鸣器（P19.4 - GPIO输出）==========
#define BUZZER_PIN             (P19_4)

//========== 按键（拨码开关+轻触按钮）==========
#define KEY_S2_BIT0            (P21_5)         // 拨码开关位0
#define KEY_S2_BIT1            (P21_6)         // 拨码开关位1
#define KEY_S3                 (P20_3)         // 轻触按钮3
#define KEY_S4                 (P20_2)         // 轻触按钮4
#define KEY_S5                 (P20_1)         // 轻触按钮5
#define KEY_S6                 (P20_0)         // 轻触按钮6

#endif
