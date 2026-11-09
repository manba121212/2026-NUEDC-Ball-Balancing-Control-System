/*
AI在修改我的代码的时候，一定不要删除我的emptyc/h文件里面
各模块初始化之后的延时，这个很重要，涉及到时序稳定和复位正常
*/

#include "ti_msp_dl_config.h"
#include "empty.h"
uint8_t Find_Line_Flag=0;
uint8_t OLED_Update_Flag=0;
float time=0.0f;
/* ========== 小车状态机变量 ========== */
CarState_t Car_State = CAR_STATE_STOPPED;  /* 初始状态：停止等待启动 */
uint16_t Start_Protect_Counter = 0;        /* 启动保护计数器 */
uint8_t  Start_Protect_Flag = 0;           /* 启动保护标志 */

/* ========== 终点检测放宽变量 ========== */
uint16_t Finish_Line_Relax_Counter = 0;    /* 放宽倒计时计数器 */
uint8_t  Finish_Line_Relax_Flag = 0;       /* 放宽标志：1表示已放宽条件 */

/* ========== 速度斜坡减速变量 ========== */
uint16_t Speed_Ramp_Counter = 0;           /* 速度斜坡计数器 */
uint8_t  Speed_Ramp_Active = 0;            /* 斜坡减速激活标志 */

/* ========== 简单循迹模式变量 ========== */
uint16_t Simple_Trace_Counter = 0;         /* 简单循迹计时器 */
uint16_t Simple_Trace_Decel_Counter = 0;   /* 简单循迹减速计时器 */



int main(void)
{
    SYSCFG_DL_init();
    delay_cycles(CPUCLK_FREQ/200);//这个一定不要删
    Init_All();
    // DL_TimerA_startCounter(PWM_SM_Motor_INST);  // 步进电机定时器，暂不使用

    DL_GPIO_setPins(GPIO_LED_PORT, GPIO_LED_PIN_0_PIN);

    while (1) {

    if(Key_Check(0, KEY_SINGLE)){
        /* 按键0单击：启动小车（只有在停止状态才能启动） */
        if(Car_State == CAR_STATE_STOPPED){
            Car_State = CAR_STATE_RUNNING;
            All_In_Line_Flag = 0;
            /* 设置基础速度为35 */
            Ave_Speed = 35;
            /* 启动保护：开始500ms保护期，期间检测到全黑不停止 */
            Start_Protect_Counter = START_PROTECT_TIME_MS;
            Start_Protect_Flag = 1;
            /* 终点检测放宽：开始15秒倒计时，之后放宽检测条件 */
            Finish_Line_Relax_Counter = FINISH_LINE_RELAX_TIME_MS;
            Finish_Line_Relax_Flag = 0;
            /* 速度斜坡减速：15秒后开始，5秒内从40递减到20 */
            Speed_Ramp_Counter = SPEED_RAMP_DURATION;  /* 5秒减速时间 */
            Speed_Ramp_Active = 0;  /* 15秒内不激活，15秒后激活 */
            /* 初始速度 */
            Ave_Speed = AVE_SPEED_FAST;
        }
    }

    if(Key_Check(1, KEY_SINGLE)){
        /* 按键1单击：启动简单循迹模式（只有在停止状态才能启动） */
        if(Car_State == CAR_STATE_STOPPED){
            Car_State = CAR_STATE_SIMPLE_TRACE;
            /* 初始化简单循迹参数 */
            Simple_Trace_Counter = SIMPLE_TRACE_TIME_MS;  /* 8秒加速时间 */
            Simple_Trace_Decel_Counter = 0;               /* 减速计时器清零 */
            /* 初始速度为5 */
            Ave_Speed = SIMPLE_TRACE_SPEED_START;
            /* 重置计时 */
            time = 0.0f;
        }
    }

    if(Key_Check(2, KEY_SINGLE)){
        /* 按键0长按：启动30秒循迹模式（只有在停止状态才能启动） */
        if(Car_State == CAR_STATE_STOPPED){
            Car_State = CAR_STATE_LONG_PRESS_RUN;
            /* 初始速度5 */
            Ave_Speed = LONG_PRESS_RUN_SPEED_START;
            /* 重置计时 */
            time = 0.0f;
        }
    }


     

      
         #if ENABLE_Find_Line
         if(Find_Line_Flag){
             switch(Car_State){
                 case CAR_STATE_STOPPED:
                     /* 停止状态：电机不转，等待启动 */
                     Speed1 = 0;
                     Speed2 = 0;
                     break;
                     
                 case CAR_STATE_RUNNING:
                    /* 运行状态：正常循迹 */
                    /* 启动保护期内，检测到全黑也不停止 */
                    /* 终点检测条件：前15秒需4路，15秒后放宽为3路 */
                    {
                        uint8_t finish_threshold = Finish_Line_Relax_Flag ? 
                                                  FINISH_LINE_THRESHOLD_RELAX : 
                                                  FINISH_LINE_THRESHOLD_STRICT;
                        uint8_t is_finish_line = (Find_Line_Active_Count >= finish_threshold);
                        
                        if(is_finish_line && !Start_Protect_Flag){  
                            /* 检测到终点且保护期已过，切换到完成状态 */
                            Car_State = CAR_STATE_FINISHED;
                            Speed1 = 0;
                            Speed2 = 0;
                            /* 立即停车制动 */
                            DC_Encoder_Motor_SetPWM(1, 0);
                            DC_Encoder_Motor_SetPWM(2, 0);
                        }else{
                            /* 正常循迹，更新PID并计算速度 */
                            Find_Line_PID_Update();
                            Speed1 = Ave_Speed - Dis_Speed;
                            Speed2 = Ave_Speed + Dis_Speed;
                        }
                    }
                    break;
                     
                 case CAR_STATE_FINISHED:
                     /* 完成状态：保持停止 */
                     Speed1 = 0;
                     Speed2 = 0;
                     break;

                 case CAR_STATE_SIMPLE_TRACE:
                     /* 简单循迹状态：只循迹，不检测终点 */
                     /* 正常循迹，更新PID并计算速度 */
                     Find_Line_PID_Update();
                     Speed1 = Ave_Speed - Dis_Speed;
                     Speed2 = Ave_Speed + Dis_Speed;
                     break;

                 case CAR_STATE_LONG_PRESS_RUN:
                     /* 长按运行状态：固定速度30，正常循迹，不检测终点，30秒后自动停止 */
                     Find_Line_PID_Update();
                     Speed1 = Ave_Speed - Dis_Speed;
                     Speed2 = Ave_Speed + Dis_Speed;
                     break;
                     
                 default:
                     Speed1 = 0;
                     Speed2 = 0;
                     break;
             }

             DC_Encoder_Motor_SetPWM(1,Speed1);
             DC_Encoder_Motor_SetPWM(2,Speed2);
             Find_Line_Flag=0;
         }
         #endif


        OLED_Printf(0, 0, OLED_8X16, "speed1=%d   ", Speed1);
        OLED_Printf(0, 16, OLED_8X16, "speed2=%d   ", Speed2);
        OLED_Printf(0, 48, OLED_8X16, "time:%.1f", time);
        OLED_Update();

        /* 步进电机测试代码 - 已禁用，避免卡死 */
        // PWM_SM_Motor_INST->COUNTERREGS.LOAD = 100;
        // DL_TimerA_setCaptureCompareValue(PWM_SM_Motor_INST, 50, GPIO_PWM_SM_Motor_C0_IDX);
        // DL_GPIO_setPins(GPIO_SM_Motor_PORT, GPIO_SM_Motor_PIN_Dir_PIN);
    }
}

void TIMG12_IRQHandler(void)
{
    switch(DL_TimerG_getPendingInterrupt(TIMG12)) {
        static uint8_t find_line_count=0;

        case DL_TIMER_IIDX_LOAD:
        Key_Tick();//检测按键
        find_line_count++;

        if(find_line_count==20){
            Find_Line_Flag=1;
            find_line_count=0;

        }
        /* 只有在运行状态时才计时 */
        if(Car_State == CAR_STATE_RUNNING){
            time+=0.001;
            /* 启动保护倒计时 */
            if(Start_Protect_Flag){
                if(Start_Protect_Counter > 0){
                    Start_Protect_Counter--;
                }else{
                    Start_Protect_Flag = 0;  /* 保护期结束 */
                }
            }
            /* 终点检测放宽倒计时 */
            if(!Finish_Line_Relax_Flag){
                if(Finish_Line_Relax_Counter > 0){
                    Finish_Line_Relax_Counter--;
                }else{
                    Finish_Line_Relax_Flag = 1;  /* 15秒到，放宽检测条件 */
                    Speed_Ramp_Active = 1;       /* 激活速度斜坡减速 */
                }
            }
            /* 速度斜坡减速：15秒后开始，5秒内从40递减到20 */
            if(Speed_Ramp_Active && Speed_Ramp_Counter > 0){
                Speed_Ramp_Counter--;
                /* 每ms递减： SPEED_RAMP_STEP/1000，用整数计算避免浮点 */
                /* 当前已减速时间 = SPEED_RAMP_DURATION - Speed_Ramp_Counter */
                /* 当前速度 = 40 - (已减速时间 * 每ms减速量) */
                uint16_t elapsed = SPEED_RAMP_DURATION - Speed_Ramp_Counter;
                int16_t speed_reduction = (elapsed * SPEED_RAMP_STEP) / 1000;
                int16_t new_speed = AVE_SPEED_FAST - speed_reduction;
                if(new_speed < AVE_SPEED_RAMP_END){
                    new_speed = AVE_SPEED_RAMP_END;  /* 最低限速20 */
                }
                Ave_Speed = (int8_t)new_speed;
            }
        }
        
        /* 简单循迹模式计时和速度递增/减速 */
        if(Car_State == CAR_STATE_SIMPLE_TRACE){
            /* 8秒内计时，8秒后不再计时 */
            if(Simple_Trace_Counter > 0){
                time+=0.001;
                Simple_Trace_Counter--;
                /* 8秒内从5加速到40 */
                uint16_t elapsed = SIMPLE_TRACE_TIME_MS - Simple_Trace_Counter;
                int16_t speed_increment = (elapsed * (SIMPLE_TRACE_SPEED_MAX - SIMPLE_TRACE_SPEED_START)) / SIMPLE_TRACE_TIME_MS;
                int16_t new_speed = SIMPLE_TRACE_SPEED_START + speed_increment;
                if(new_speed > SIMPLE_TRACE_SPEED_MAX){
                    new_speed = SIMPLE_TRACE_SPEED_MAX;
                }
                Ave_Speed = (int8_t)new_speed;
            }else{
                /* 8秒后，开始5秒减速 */
                if(Simple_Trace_Decel_Counter < SIMPLE_TRACE_DECEL_TIME_MS){
                    Simple_Trace_Decel_Counter++;
                    /* 从40减速到0，用时5秒 */
                    uint16_t elapsed_decel = Simple_Trace_Decel_Counter;
                    int16_t speed_reduction = (elapsed_decel * SIMPLE_TRACE_SPEED_MAX) / SIMPLE_TRACE_DECEL_TIME_MS;
                    int16_t new_speed = SIMPLE_TRACE_SPEED_MAX - speed_reduction;
                    if(new_speed < 0){
                        new_speed = 0;
                    }
                    Ave_Speed = (int8_t)new_speed;
                }else{
                    /* 减速完成，切换到停止状态 */
                    Car_State = CAR_STATE_STOPPED;
                    Ave_Speed = 0;
                }
            }
        }

        /* 按键0长按30秒运行模式：使用time变量计时 */
        if(Car_State == CAR_STATE_LONG_PRESS_RUN){
            time+=0.001;
            if(time >= LONG_PRESS_RUN_TOTAL_TIME){
                /* 30秒到，切换到停止状态 */
                Car_State = CAR_STATE_STOPPED;
                Ave_Speed = 0;
                Speed1 = 0;
                Speed2 = 0;
                DC_Encoder_Motor_SetPWM(1, 0);
                DC_Encoder_Motor_SetPWM(2, 0);
            }else if(time < LONG_PRESS_RUN_ACCEL_TIME){
                /* 前20秒：从5加速到30 */
                float accel_ratio = time / LONG_PRESS_RUN_ACCEL_TIME;
                int16_t new_speed = LONG_PRESS_RUN_SPEED_START + 
                                    (int16_t)(accel_ratio * (LONG_PRESS_RUN_SPEED_END - LONG_PRESS_RUN_SPEED_START));
                if(new_speed > LONG_PRESS_RUN_SPEED_END){
                    new_speed = LONG_PRESS_RUN_SPEED_END;
                }
                Ave_Speed = (int8_t)new_speed;
            }else{
                /* 20-30秒：保持速度30 */
                Ave_Speed = LONG_PRESS_RUN_SPEED_END;
            }
        }
            break;
        default:
            break;
    }
}