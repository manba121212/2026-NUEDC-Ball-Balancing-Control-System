#include "PID.h"


//初始化PID
void PID_Init(PID_t *p)
{
	p->Target = 0;               //这里就不要在问为什么没有传入角度的参数了，因为目标就是0
	p->Actual = 0;
	p->Actual1 = 0;
	p->Out = 0;
	p->Error0 = 0;
	p->Error1 = 0;
	p->POut = 0;
	p->IOut = 0;
	p->DOut = 0;		

}


 void PID_Update(PID_t *p)
{
	p->Error1 = p->Error0;//保存上一次的误差，
	p->Error0 = p->Target - p->Actual;//计算本次误差
	
	p->POut =  p->Kp * p->Error0;   //P项数值
	
	//这个判断非常有用，因为I项是累加的，假设这个时候用户设置Ki=0了
	//但是以前的结果还是会累加在上面
	if (p->Ki != 0)
	{
		p->IOut +=  p->Ki * p->Error0;//累加积分
	}
	else
	{
		p->IOut = 0;
	}
	
	//积分限幅
	if (p->IOut > p->OutMax) {p->IOut = p->OutMax;}
	if (p->IOut < p->OutMin) {p->IOut = p->OutMin;}
	
	p->DOut = - p->Kd * (p->Actual - p->Actual1);//微分项（这里是用了微分先行）微分先行保证目标在大幅度更改的时候不会抖动
	
	//整合输出项
	p->Out = p->POut + p->IOut + p->DOut;
	
//	//输出偏移量，用于克服电机输出很小时会被摩擦力抵消
//	if (p->Out > 0) {p->Out += p->OutOffset;}
//	if (p->Out < 0) {p->Out -= p->OutOffset;}
//	
	if (p->Out>0) {p->Out += p->OutOffset;}
	if (p->Out < 0) {p->Out -= p->OutOffset;}
	
	
	
	//限幅
	if (p->Out > p->OutMax) {p->Out = p->OutMax;}
	if (p->Out < p->OutMin) {p->Out = p->OutMin;}
	
	
	p->Actual1 = p->Actual;//保存实际值
}


