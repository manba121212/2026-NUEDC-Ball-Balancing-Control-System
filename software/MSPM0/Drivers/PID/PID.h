#ifndef __PID_H
#define __PID_H

#include "ti_msp_dl_config.h"


/*
*这里想起来的就说一下，关于I项，要是要条件积分的话，就要
*定义一个之间值来保留之前蓝牙调参的数值，比如说
*if(AveSpeed_Filtered<=-B_Speed_Min_Limit||AveSpeed_Filtered>=B_Speed_Min_Limit) SpeedPID.Ki=0;  //速度过大时，我们不希望积分进行积累
*else SpeedPID.Ki= temp_BlueRX_SpeedPID_Ki;
*/


typedef struct {
	float Target;  //期望值
	float Actual;//当前实际值
	float Actual1;//上一次实际值
	float Out;//PID输出值
	
	float Kp;//比例系数
	float Ki;//积分系数
	float Kd;//微分系数
	
	float Error0;//本次误差Target-Actual
	float Error1;//上一次误差
	
	float POut;//比例项输出
	float IOut;//积分项输出
	float DOut;//微分项输出
	
	float OutMax;//输出上限
	float OutMin;//输出下限
	
	float OutOffset;//输出偏移量(死区补偿)
} PID_t;

void PID_Init(PID_t *p);
void PID_Update(PID_t *p);



#endif
