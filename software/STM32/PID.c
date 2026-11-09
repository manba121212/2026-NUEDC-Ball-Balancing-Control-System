#include "PID.h"


void PID_Init(PID_t *p)
{
    p->Target = 0.0f;
    p->Actual = 0.0f;
    p->Actual1 = 0.0f;
    p->Out = 0.0f;
    p->Error0 = 0.0f;
    p->Error1 = 0.0f;
    p->POut = 0.0f;
    p->IOut = 0.0f;
    p->DOut = 0.0f;
}


void PID_Update(PID_t *p)
{
    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;
    p->POut = p->Kp * p->Error0;

    if (p->Ki != 0.0f) {
        p->IOut += p->Ki * p->Error0;
    } else {
        p->IOut = 0.0f;
    }

    if (p->IOut > p->OutMax) {
        p->IOut = p->OutMax;
    }
    if (p->IOut < p->OutMin) {
        p->IOut = p->OutMin;
    }

    p->DOut = -p->Kd * (p->Actual - p->Actual1);
    p->Out = p->POut + p->IOut + p->DOut;

    if (p->Out > 0.0f) {
        p->Out += p->OutOffset;
    } else if (p->Out < 0.0f) {
        p->Out -= p->OutOffset;
    }

    if (p->Out > p->OutMax) {
        p->Out = p->OutMax;
    }
    if (p->Out < p->OutMin) {
        p->Out = p->OutMin;
    }

    p->Actual1 = p->Actual;
}
