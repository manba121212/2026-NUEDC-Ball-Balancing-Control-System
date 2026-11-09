#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "BlueSerial_Tune.h"
#include "StepperMotor_X.h"

#include <stdlib.h>
#include <string.h>


#define ENABLE_PLOT_OUTPUT  0U

static volatile uint8_t display_due = 0U;
static volatile uint8_t plot_due = 0U;
static volatile uint8_t k230_age_ticks = 255U;


/* Return 0=no packet, 1=valid coordinate, 2=target explicitly lost. */
static uint8_t ParseK230Position(float *position_X)
{
    char packet[BLUE_TUNE_RX_BUFFER_SIZE];
    char *tag;
    char *axis;
    char *value;

    if (BlueTune_GetLatestPacket(packet, sizeof(packet)) == 0U) {
        return 0U;
    }

    tag = strtok(packet, ",");
    axis = strtok(NULL, ",");
    value = strtok(NULL, ",");

    if (tag == NULL || axis == NULL || value == NULL) {
        return 0U;
    }
    if (strcmp(tag, "E") != 0 || strcmp(axis, "X") != 0) {
        return 0U;
    }
    if (strcmp(value, "None") == 0 || strcmp(value, "NONE") == 0) {
        return 2U;
    }

    *position_X = atof(value);
    return 1U;
}


static void ProcessParameterPacket(void)
{
    char packet[100];
    char *tag;
    char *name;
    char *value;
    uint16_t i = 0U;

    if (BlueSerial_RxFlag == 0U) {
        return;
    }

    __disable_irq();
    while (i + 1U < sizeof(packet) && BlueSerial_RxPacket[i] != '\0') {
        packet[i] = BlueSerial_RxPacket[i];
        i++;
    }
    packet[i] = '\0';
    BlueSerial_RxFlag = 0U;
    __enable_irq();

    tag = strtok(packet, ",");
    name = strtok(NULL, ",");
    value = strtok(NULL, ",");

    if (tag == NULL || name == NULL || value == NULL) {
        return;
    }
    if (strcmp(tag, "slider") != 0) {
        return;
    }

    if (strcmp(name, "Kp") == 0) {
        StepperPID_X.Kp = atof(value);
    } else if (strcmp(name, "Kd") == 0) {
        StepperPID_X.Kd = atof(value);
    }
}


static void UpdateDisplay(void)
{
       OLED_Printf(0, 0, OLED_8X16, "Error_X:%.2f", Error_X);
        OLED_Printf(0, 16, OLED_8X16, "Kp:%.2f", StepperPID_X.Kp);
        OLED_Printf(0, 32, OLED_8X16, "Kd:%.2f", StepperPID_X.Kd);
    OLED_Update();
}


int main(void)
{
    uint8_t position_timeout_handled = 1U;

    OLED_Init();
    BlueSerial_Init();
    BlueTune_Init();
    LED_Init();
    Serial_Init();
    Timer_Init();
    StepperMotor_X_Init();
	
	LED_ON();
	
	StepperPID_X.Kp=0.06;
	StepperPID_X.Kd=3.09;

    while (1) {
        float new_position_X;
        uint8_t position_status_X;

        position_status_X = ParseK230Position(&new_position_X);
        if (position_status_X == 1U) {
            k230_age_ticks = 0U;
            position_timeout_handled = 0U;
            Stepper_SetPosition_X(new_position_X);
        } else if (position_status_X == 2U) {
            k230_age_ticks = 0U;
            position_timeout_handled = 1U;
            Stepper_PositionLost_X();
        }

        if (k230_age_ticks >= 40U && position_timeout_handled == 0U) {
            position_timeout_handled = 1U;
            Stepper_PositionLost_X();
        }

        ProcessParameterPacket();

        if (display_due != 0U) {
            display_due = 0U;
            UpdateDisplay();
        }

#if ENABLE_PLOT_OUTPUT
        if (plot_due != 0U) {
            plot_due = 0U;
            BlueSerial_Printf("[plot,%f]", Error_X);
        }
#endif
    }
}


void TIM1_UP_IRQHandler(void)
{
    static uint8_t display_ticks = 0U;
    static uint8_t plot_ticks = 0U;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET) {
        display_ticks++;
        plot_ticks++;
        if (k230_age_ticks < 255U) {
            k230_age_ticks++;
        }

        if (display_ticks >= 40U) {
            display_ticks = 0U;
            display_due = 1U;
        }
        if (plot_ticks >= 20U) {
            plot_ticks = 0U;
            plot_due = 1U;
        }

        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}
