
#ifndef _EMPTY_H_
#define _EMPTY_H_

/* ========== 标准C库头文件 ========== */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>

/* ========== MSPM0 SDK头文件 ========== */
#include "ti_msp_dl_config.h"

/* ========== 驱动头文件 ========== */
#include "OLED.h"

#include "DC_Motor.h"
#include "Find_Line.h"
#include "Key.h"

/* 模块使能配置 - 不需要的模块改为0 */
#define ENABLE_MOTOR        1     /* 电机驱动 */
#define ENABLE_Find_Line     1      /*循迹模块*/

/* ========== 小车运行状态机 ========== */
typedef enum {
    CAR_STATE_STOPPED = 0,   /* 停止状态：等待启动 */
    CAR_STATE_RUNNING,       /* 运行状态：正常循迹 */
    CAR_STATE_FINISHED,      /* 完成状态：已检测到终点全黑，停止 */
    CAR_STATE_SIMPLE_TRACE,  /* 简单循迹状态：按键1触发，8秒加速，不检测终点 */
    CAR_STATE_LONG_PRESS_RUN /* 长按运行状态：按键1长按，30秒固定速度循迹 */
} CarState_t;

extern CarState_t Car_State;  /* 小车当前状态 */

/* ========== 启动保护时间配置 ========== */
#define START_PROTECT_TIME_MS   500     /* 启动保护时间：500ms，此期间检测到全黑不停止 */
extern uint16_t Start_Protect_Counter;   /* 启动保护计数器 */
extern uint8_t  Start_Protect_Flag;      /* 启动保护标志：1表示在保护期内 */

/* ========== 终点检测放宽时间配置 ========== */
#define FINISH_LINE_RELAX_TIME_MS   15000   /* 15秒后放宽终点检测条件 */
extern uint16_t Finish_Line_Relax_Counter;   /* 放宽倒计时计数器 */
extern uint8_t  Finish_Line_Relax_Flag;      /* 放宽标志：1表示已放宽条件 */
#define FINISH_LINE_THRESHOLD_STRICT  4     /* 严格条件：检测到4路 */
#define FINISH_LINE_THRESHOLD_RELAX   3     /* 放宽条件：检测到3路 */

/* ========== 分段速度配置 ========== */
#define AVE_SPEED_FAST          42      /* 前15秒快速速度 */
#define AVE_SPEED_RAMP_END      17     /* 减速结束后最低速度 */
#define SPEED_RAMP_START_TIME   15000   /* 15秒开始减速 (ms) */
#define SPEED_RAMP_DURATION     3000    /* 减速持续时间3秒 (ms)，15s-18s完成减速 */
#define SPEED_RAMP_STEP         ((AVE_SPEED_FAST - AVE_SPEED_RAMP_END) * 1000 / SPEED_RAMP_DURATION)  /* 每ms减速量 (放大1000倍用于整数计算) */

/* ========== 简单循迹模式配置 ========== */
#define SIMPLE_TRACE_TIME_MS    8000    /* 简单循迹加速时间：8秒 */
#define SIMPLE_TRACE_DECEL_TIME_MS  5000    /* 简单循迹减速时间：5秒 */
#define SIMPLE_TRACE_SPEED_START 5      /* 简单循迹初始速度 */
#define SIMPLE_TRACE_SPEED_MAX  40      /* 简单循迹最大速度 */
extern uint16_t Simple_Trace_Counter;   /* 简单循迹计时器 */
extern uint16_t Simple_Trace_Decel_Counter; /* 简单循迹减速计时器 */

/* ========== 按键0长按30秒运行模式配置 ========== */
#define LONG_PRESS_RUN_SPEED_START  8       /* 初始速度 */
#define LONG_PRESS_RUN_SPEED_END    35      /* 加速结束速度 */
#define LONG_PRESS_RUN_ACCEL_TIME   20.0f   /* 加速时间20秒 */
#define LONG_PRESS_RUN_TOTAL_TIME   30.0f   /* 总运行时间30秒 */

void Init_All(void);

void Init_All(void){
    /* ========== OLED初始化（必须最先） ========== */
    OLED_Init();
    
    /* OLED硬件稳定延时 */
    delay_cycles(CPUCLK_FREQ/100);
    
    /* ========== 基础外设初始化 ========== */
    #if ENABLE_MOTOR
    DC_Encoder_Motor_Init();
    #endif
    


    
    
    /* ========== 开启定时器中断 ========== */
    NVIC_EnableIRQ(TIMER_All_INST_INT_IRQN);

    /* ========== 初始化循迹数组 ========== */
    #if ENABLE_Find_Line
    Find_Line_Arr_Init();
    Find_Line_PID_Init();
    #endif




    Key_Init();
    delay_cycles(CPUCLK_FREQ/4);

}

#endif