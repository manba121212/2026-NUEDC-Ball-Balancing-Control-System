#ifndef __FIN_LINE_H
#define __FIN_LINE_H

#include "ti_msp_dl_config.h"
#include "PID.h"

//循迹映射数组，说起映射，其实要是内存够用的话，我们也可以像之前一维云台那样制定专属映射数组
extern int8_t Find_Line_Arr[8];  
//循迹引脚读取结果
extern int8_t Find_Line_Result_Sum;
extern uint8_t Find_Line_Active_Count;   //当前激活的传感器数量（用于丢线判断）

extern int8_t Dis_Speed;    //定义轮子1的差分速度

/* ========== 丢线处理相关变量 ========== */
extern int8_t Find_Line_Last_Result;     //记忆数值：上一次有效的循迹结果
extern uint8_t Find_Line_Lost_Flag;      //丢线标志位：1表示丢线，0表示正常
extern uint8_t All_In_Line_Flag;         //全入线标志位：1表示8路都检测到黑线（如十字路口），0表示正常

extern PID_t Find_Line_PID;


//循迹数组参数定义
extern uint8_t p_0 ;
extern uint8_t p_1 ;
extern uint8_t p_2 ;
extern uint8_t p_3 ;
extern uint8_t p_4 ;
extern uint8_t p_5 ;
extern uint8_t p_6 ;
extern uint8_t p_7 ;

/*循迹引脚宏定义*/
// p_0
#define my_Find_Line_p_0_PORT       GPIO_Find_Line_PIN_1_PORT
#define my_Find_Line_p_0_PIN        GPIO_Find_Line_PIN_1_PIN
// p_1
#define my_Find_Line_p_1_PORT       GPIO_Find_Line_PIN_2_PORT
#define my_Find_Line_p_1_PIN        GPIO_Find_Line_PIN_2_PIN
// p_2
#define my_Find_Line_p_2_PORT       GPIO_Find_Line_PIN_3_PORT
#define my_Find_Line_p_2_PIN        GPIO_Find_Line_PIN_3_PIN
// p_3
#define my_Find_Line_p_3_PORT       GPIO_Find_Line_PIN_4_PORT
#define my_Find_Line_p_3_PIN        GPIO_Find_Line_PIN_4_PIN
// p_4
#define my_Find_Line_p_4_PORT       GPIO_Find_Line_PIN_5_PORT
#define my_Find_Line_p_4_PIN        GPIO_Find_Line_PIN_5_PIN
// p_5
#define my_Find_Line_p_5_PORT       GPIO_Find_Line_PIN_6_PORT
#define my_Find_Line_p_5_PIN        GPIO_Find_Line_PIN_6_PIN
// p_6
#define my_Find_Line_p_6_PORT       GPIO_Find_Line_PIN_7_PORT
#define my_Find_Line_p_6_PIN        GPIO_Find_Line_PIN_7_PIN
// p_7
#define my_Find_Line_p_7_PORT       GPIO_Find_Line_PIN_8_PORT
#define my_Find_Line_p_7_PIN        GPIO_Find_Line_PIN_8_PIN


//初始化循迹数组
void Find_Line_Arr_Init(void);

//计算循迹数组的数值
void Find_Line_Check_All_Pin(void);

void Find_Line_PID_Init(void);

void Find_Line_PID_Update(void);





#endif