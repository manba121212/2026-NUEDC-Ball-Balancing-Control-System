#include "DC_Motor.h"
#include "PID.h"


int8_t Ave_Speed = 0;  //基础速度定义，初始为0，按键启动后赋值
int8_t Speed1=0;    //轮子的最终速度
int8_t Speed2=0;    //轮子的最终速度

void DC_Encoder_Motor_Init(void)
{
//     // 打开 TB6612 的 STBY 引脚
// #if defined DC_Encoder_Motor_STBY_PORT
//     DL_GPIO_setPins(DC_Encoder_Motor_STBY_PORT, DC_Encoder_Motor_STBY_PIN);
// #endif
    // 电机 A 初始方向：AIN1=1, AIN2=0
    DL_GPIO_setPins(DC_Motor_AIN1_PORT, DC_Motor_AIN1_PIN);
    DL_GPIO_clearPins(DC_Motor_AIN2_PORT, DC_Motor_AIN2_PIN);

    // 电机 B 初始方向：BIN1=1, BIN2=0
    DL_GPIO_setPins(DC_Motor_BIN1_PORT, DC_Motor_BIN1_PIN);
    DL_GPIO_clearPins(DC_Motor_BIN2_PORT, DC_Motor_BIN2_PIN);
}

void DC_Encoder_Motor_SetPWM(uint8_t n, int8_t PWM)
{
    if (n == 1)
    {
        //这里在调极性的时候，不要为了省事，直接修改"PWM < 0",这样的话，会导致后面在(uint32_t)(-PWM + ZERO_ADD)
        //的时候，数据直接变化为无限大
        //调极性的时候，要修改方向引脚，别修改if的条件
        if (PWM < 0)
        {
            // 正转
            DL_GPIO_setPins(DC_Motor_AIN1_PORT, DC_Motor_AIN1_PIN);
            DL_GPIO_clearPins(DC_Motor_AIN2_PORT, DC_Motor_AIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                (uint32_t)(-PWM + ZERO_ADD), DC_Encoder_Motor_USE_TIMER_PWM1_INDX);
        }
        else if (PWM > 0)
        {
            // 反转
            DL_GPIO_clearPins(DC_Motor_AIN1_PORT, DC_Motor_AIN1_PIN);
            DL_GPIO_setPins(DC_Motor_AIN2_PORT, DC_Motor_AIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                (uint32_t)(PWM + ZERO_ADD), DC_Encoder_Motor_USE_TIMER_PWM1_INDX);
        }
        else
        {
            // 停止（短接制动）
            DL_GPIO_clearPins(DC_Motor_AIN1_PORT, DC_Motor_AIN1_PIN);
            DL_GPIO_clearPins(DC_Motor_AIN2_PORT, DC_Motor_AIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                0, DC_Encoder_Motor_USE_TIMER_PWM1_INDX);
        }
    }
    else if (n == 2)
    {
        if (PWM < 0)
        {
            // 正转
            DL_GPIO_clearPins(DC_Motor_BIN1_PORT, DC_Motor_BIN1_PIN);
            DL_GPIO_setPins(DC_Motor_BIN2_PORT, DC_Motor_BIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                (uint32_t)(-PWM + ZERO_ADD), DC_Encoder_Motor_USE_TIMER_PWM2_INDX);
        }
        else if (PWM > 0)
        {
            // 反转
            DL_GPIO_setPins(DC_Motor_BIN1_PORT, DC_Motor_BIN1_PIN);
            DL_GPIO_clearPins(DC_Motor_BIN2_PORT, DC_Motor_BIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                (uint32_t)(PWM + ZERO_ADD), DC_Encoder_Motor_USE_TIMER_PWM2_INDX);
        }
        else
        {
            // 停止（短接制动）
            DL_GPIO_clearPins(DC_Motor_BIN1_PORT, DC_Motor_BIN1_PIN);
            DL_GPIO_clearPins(DC_Motor_BIN2_PORT, DC_Motor_BIN2_PIN);
            DL_TimerG_setCaptureCompareValue(DC_Encoder_Motor_USE_TIMER,
                0, DC_Encoder_Motor_USE_TIMER_PWM2_INDX);
        }
    }
}