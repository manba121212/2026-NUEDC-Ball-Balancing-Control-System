#ifndef __STEPPER_MOTOR_X_H
#define __STEPPER_MOTOR_X_H

#include "stm32f10x.h"
#include "PID.h"

#define STEPPER_DIR_PORT          GPIOB
#define STEPPER_DIR_PIN           GPIO_Pin_12
#define STEPPER_DIR_CLK           RCC_APB2Periph_GPIOB

#define STEPPER_PWM_PORT          GPIOA
#define STEPPER_PWM_PIN           GPIO_Pin_0
#define STEPPER_PWM_CLK           RCC_APB2Periph_GPIOA

#define STEPPER_TIM               TIM2
#define STEPPER_TIM_CLK           RCC_APB1Periph_TIM2

/* 72 MHz / 7200 = 10 kHz timer count frequency. */
#define STEPPER_PWM_PRESCALER     7200U
#define STEPPER_TIMER_COUNT_FREQ  10000UL

#define STEPPER_PID_INDEX_MAX     300U
#define STEPPER_FREQ_MIN_HZ       37U
#define STEPPER_FREQ_MAX_HZ       420U
#define STEPPER_FREQ_TABLE_SIZE   (STEPPER_PID_INDEX_MAX + 1U)

/* K230 already sends its predicted coordinate; do not predict it twice. */
#define STEPPER_VELOCITY_FILTER_ALPHA  0.65f
#define STEPPER_VELOCITY_REVERSE_PX    1.00f
#define STEPPER_PREDICTION_GAIN        0.00f
#define STEPPER_VELOCITY_DEADBAND_PX   0.50f
#define STEPPER_MAX_VELOCITY_PX_SAMPLE 80.0f

/* Center handling and anti-chatter hysteresis. */
#define STEPPER_POSITION_STOP_PX       2.0f
#define STEPPER_OUTPUT_STOP            2.0f
#define STEPPER_DIRECTION_HOLD_PX      3.0f
#define STEPPER_DIRECTION_IMMEDIATE_OUTPUT  8.0f
#define STEPPER_DIRECTION_CONFIRM_UPDATES  2U

/* A real direction change gets enough pulses to start moving immediately. */
#define STEPPER_REVERSE_START_HZ       180U
#define STEPPER_REVERSE_BOOST_UPDATES  3U

#define STEPPER_PERIOD_MIN \
    ((STEPPER_TIMER_COUNT_FREQ + STEPPER_FREQ_MAX_HZ - 1U) / \
     STEPPER_FREQ_MAX_HZ)
#define STEPPER_PERIOD_MAX        65535U

#define STEPPER_REVERSE_PERIOD \
    ((STEPPER_TIMER_COUNT_FREQ + STEPPER_REVERSE_START_HZ - 1U) / \
     STEPPER_REVERSE_START_HZ)

#if (STEPPER_FREQ_MIN_HZ < 1U)
#error "STEPPER_FREQ_MIN_HZ must be at least 1"
#endif

#if (STEPPER_FREQ_MAX_HZ < STEPPER_FREQ_MIN_HZ)
#error "STEPPER_FREQ_MAX_HZ must be >= STEPPER_FREQ_MIN_HZ"
#endif

#if (STEPPER_FREQ_MAX_HZ > STEPPER_TIMER_COUNT_FREQ)
#error "STEPPER_FREQ_MAX_HZ exceeds the timer counter frequency"
#endif

#if (STEPPER_REVERSE_START_HZ > STEPPER_FREQ_MAX_HZ)
#error "STEPPER_REVERSE_START_HZ must not exceed STEPPER_FREQ_MAX_HZ"
#endif

extern PID_t StepperPID_X;
extern volatile float Error_X;
extern volatile float Velocity_X;
extern volatile float Predicted_X;
extern uint16_t period_table_X[STEPPER_FREQ_TABLE_SIZE];

void StepperMotor_X_Init(void);
void StepperMotor_X_SetPeriod(uint32_t period);
void StepperMotor_X_SetDirection(uint8_t dir);
void StepperMotor_X_Stop(void);

void StepperPID_X_Init(void);
void Stepper_Freq_Table_Init_X(void);
uint32_t Stepper_PID_Out_To_Period_X(float pid_out_X);

/* Call once for every newly parsed K230 coordinate packet. */
void Stepper_SetPosition_X(float position_X);
void Stepper_PositionLost_X(void);
void Stepper_Update_X(void);

#endif
