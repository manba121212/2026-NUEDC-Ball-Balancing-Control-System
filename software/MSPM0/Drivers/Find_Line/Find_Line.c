#include "Find_Line.h"

int8_t Find_Line_Arr[8]={0};     //定义循迹数组，先初始化一下
int8_t Find_Line_Result_Sum=0;         //定义循迹结果
uint8_t Find_Line_Active_Count=0;      //当前激活的传感器数量（用于丢线判断）

PID_t Find_Line_PID;

int8_t Dis_Speed=0;    

/* ========== 丢线处理相关变量 ========== */
int8_t Find_Line_Last_Result = 0;        //记忆数值：上一次有效的循迹结果，初始为0
uint8_t Find_Line_Lost_Flag = 0;         //丢线标志位：1表示丢线，0表示正常
uint8_t All_In_Line_Flag = 0;            //全入线标志位：1表示8路都检测到黑线（如十字路口），0表示正常

void Find_Line_PID_Init(void)
{
    PID_Init(&Find_Line_PID);
    Find_Line_PID.Kp = 1.0f;
    Find_Line_PID.Ki = 0.0f;
    Find_Line_PID.Kd = 0.0f;
    Find_Line_PID.OutMax = 30.0f;
    Find_Line_PID.OutMin = -30.0f;
    Find_Line_PID.OutOffset = 0.0f;
}


//定义初始化函数，从左往右依次为[p_0 , p_1 , p_2 , p_3 , p_4 , p_5 , p_6 , p_7]
uint8_t p_0 = 10;
uint8_t p_1 = 6;
uint8_t p_2 = 3;
uint8_t p_3 = 1;
uint8_t p_4 = 1;
uint8_t p_5 = 3;
uint8_t p_6 = 6;
uint8_t p_7 = 10;


//初始化循迹数组
void Find_Line_Arr_Init(void){
    Find_Line_Arr[0] =  -p_0;
    Find_Line_Arr[1] =  -p_1;
    Find_Line_Arr[2] =  -p_2;
    Find_Line_Arr[3] =  -p_3;
    Find_Line_Arr[4] = p_4;
    Find_Line_Arr[5] = p_5;
    Find_Line_Arr[6] = p_6;
    Find_Line_Arr[7] = p_7;
}


void Find_Line_Check_All_Pin(void)
{
    Find_Line_Result_Sum = 0;
    Find_Line_Active_Count = 0;     //清零激活计数器
    
    if(DL_GPIO_readPins(my_Find_Line_p_0_PORT, my_Find_Line_p_0_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[0];
        Find_Line_Active_Count++;   //传感器激活，计数+1
    }
    if(DL_GPIO_readPins(my_Find_Line_p_1_PORT, my_Find_Line_p_1_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[1];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_2_PORT, my_Find_Line_p_2_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[2];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_3_PORT, my_Find_Line_p_3_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[3];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_4_PORT, my_Find_Line_p_4_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[4];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_5_PORT, my_Find_Line_p_5_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[5];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_6_PORT, my_Find_Line_p_6_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[6];
        Find_Line_Active_Count++;
    }
    if(DL_GPIO_readPins(my_Find_Line_p_7_PORT, my_Find_Line_p_7_PIN) == 0){
        Find_Line_Result_Sum += Find_Line_Arr[7];
        Find_Line_Active_Count++;
    }
}

void Find_Line_PID_Update(void){
    int16_t result_temp;
    
    Find_Line_Check_All_Pin();
    
    //丢线判断：根据激活的传感器数量判断，而不是根据加权和
    //如果没有任何传感器检测到黑线，则认为丢线
    if(Find_Line_Active_Count == 0){
        Find_Line_Lost_Flag = 1;                    //置位丢线标志
        All_In_Line_Flag = 0;                       //清除全入线标志
        //丢线过程中不写入Find_Line_Last_Result，保留上一次的记忆
    }else if(Find_Line_Active_Count >= 4){
        //大于等于3路检测到黑线（终点/十字路口），也不更新记忆
        //因为此时Result_Sum可能为0（左右对称抵消），会覆盖有效记忆
        Find_Line_Lost_Flag = 0;                    //清除丢线标志
        All_In_Line_Flag = 1;                       //置位全入线标志
        //不更新Find_Line_Last_Result，保留上一次的有效记忆
    }else{
        Find_Line_Lost_Flag = 0;                    //清除丢线标志
        All_In_Line_Flag = 0;                       //清除全入线标志
        Find_Line_Last_Result = Find_Line_Result_Sum;  //更新记忆数值
    }
    
    //根据是否丢线选择输入的实际值
    if(Find_Line_Lost_Flag == 1){
        //丢线状态下，使用记忆的数值作为输入
        result_temp = Find_Line_Last_Result;
    }else{
        //正常状态下，使用当前检测值作为输入
        result_temp = Find_Line_Result_Sum;
    }
    
    //使用PID控制
    Find_Line_PID.Actual = result_temp;
    PID_Update(&Find_Line_PID);
    Dis_Speed = (int8_t)Find_Line_PID.Out;
}