#include "stm32f10x.h"                  // Device header
#include "PID.h"

void PID_Init(PID_t *p)          //重新开始时，把之前的积分全部清零
{
	p->Target=0;
	p->Actual=0;
	p->Actual1=0;
	p->Out=0;
	p->Error0=0;
	p->Error1=0;
	p->ErrorInt=0;
}

void PID_Update(PID_t *p)
{
	p->Error1 = p->Error0;
	p->Error0 = p->Target - p->Actual;
	
	if (p->Ki != 0)
	{
		p->ErrorInt += p->Error0;
		
		if(p->ErrorInt > p->ErrorIntMax) {p->ErrorInt=p->ErrorIntMax;}   //积分限幅
		if(p->ErrorInt < p->ErrorIntMin) {p->ErrorInt=p->ErrorIntMin;}
	}
	else
	{
		p->ErrorInt = 0;
	}
	
	p->Out = p->Kp * p->Error0
		   + p->Ki * p->ErrorInt
//		   + p->Kd * (p->Error0 - p->Error1);
			- p->Kd * (p->Actual - p->Actual1);    //p->Actual为本次实际输出值，p->Actual1为上次实际输出值
	
	if(p->Out>0) {p->Out += p->OutOffset;}
	if(p->Out<0) {p->Out -= p->OutOffset;}
	
	if (p->Out > p->OutMax) {p->Out = p->OutMax;}
	if (p->Out < p->OutMin) {p->Out = p->OutMin;}
	
	p->Actual1=p->Actual;
}
