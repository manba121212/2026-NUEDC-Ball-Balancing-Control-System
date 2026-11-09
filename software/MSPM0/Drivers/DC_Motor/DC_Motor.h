#ifndef __DC_MOTOR_H
#define __DC_MOTOR_H

#include "ti_msp_dl_config.h"

/*
*写这里的时候实际上定时器有点紧张了，毕竟主函数里面要有一个定时器做1ms的脉冲
*用于非阻塞按键扫描，PID定时调节，蓝牙、NRF24L01发送、OLED更新等标志位的处理
*超声波测距需要一个定时器做输入捕获，二维云台需要两个定时器控制两个步进电机
*所以TB6612的两路PWM就使用TIMG0定时器吧
*我使用的引脚是PA12、PA13    。AI说频率为20KHz比较好，这里就先使用了10khz
*如果想省去STBY引脚的话，直接可以 PCB 走线的时候直接连接单片机端的VCC即可
*/
/*
*配置流程：
*选择一个定时器，主频，分频都无所谓，谁便配置，然后对于这两个东西最好配置固定的东西
*PWM Period Count = 100  定时器的重装数值，给到100，方便后面调速
*Calculate PWM Frequency(Hz)  =   5000   这里先使用 5KHz
*/
/*
*调试发现就是关于一个PWM的Invert Channel问题
不勾选 Invert Channel：占空比 10% → 输出 10% 高电平 + 90% 低电平
勾选 Invert Channel：占空比 10% → 输出 10% 低电平 + 90% 高电平
这个极性可以自己根据实际情况来调试，我之前是速度
*/

extern int8_t Ave_Speed;  //基础速度声明
extern int8_t Speed1;    //轮子的最终速度
extern int8_t Speed2;    //轮子的最终速度

#define DC_Encoder_Motor_USE_TIMER                 PWM_Motor_INST               //TB6612使用的定时器
#define DC_Encoder_Motor_USE_TIMER_PWM1_INDX        GPIO_PWM_Motor_C0_IDX        //修改Timer定时器的PWM1
#define DC_Encoder_Motor_USE_TIMER_PWM2_INDX        GPIO_PWM_Motor_C1_IDX        //修改Timer定时器的PWM2

//PCB走线直接给STBY 5V电压了
// #define DC_Encoder_Motor_STBY_PORT      GPIO_DC_Motor_PIN_AIN1_PORT     //TB6612的STBY使能引脚端口
// #define DC_Encoder_Motor_STBY_PIN       GPIO_DC_Motor_PIN_STBY_PIN     //TB6612的STBY使能引脚

#define DC_Motor_AIN1_PORT         GPIO_Motor_PIN_A1_PORT          //TB6612的AIN1引脚端口 
#define DC_Motor_AIN2_PORT         GPIO_Motor_PIN_A2_PORT         //TB6612的AIN2引脚端口

#define DC_Motor_AIN1_PIN          GPIO_Motor_PIN_A1_PIN         //TB6612的AIN1引脚
#define DC_Motor_AIN2_PIN          GPIO_Motor_PIN_A2_PIN          //TB6612的AIN2引脚

#define DC_Motor_BIN1_PORT          GPIO_Motor_PIN_B1_PORT          //TB6612的BIN1引脚端口 
#define DC_Motor_BIN2_PORT          GPIO_Motor_PIN_B2_PORT         //TB6612的BIN2引脚端口

#define DC_Motor_BIN1_PIN           GPIO_Motor_PIN_B1_PIN          //TB6612的BIN1引脚
#define DC_Motor_BIN2_PIN           GPIO_Motor_PIN_B2_PIN          //TB6612的BIN2引脚

#define  ZERO_ADD     1      //这里面的ZERO_ADD是我自己写的电机死区驱动补偿


void DC_Encoder_Motor_Init(void);
void DC_Encoder_Motor_SetPWM(uint8_t n, int8_t PWM);  //最大速度100




#endif