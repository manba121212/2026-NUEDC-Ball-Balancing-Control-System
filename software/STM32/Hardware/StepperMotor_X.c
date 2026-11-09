#include "stm32f10x.h"
#include "StepperMotor_X.h"


PID_t StepperPID_X;
volatile float Error_X = 0.0f;
volatile float Velocity_X = 0.0f;
volatile float Predicted_X = 0.0f;
uint16_t period_table_X[STEPPER_FREQ_TABLE_SIZE];

static uint8_t direction_initialized_X = 0U;
static uint8_t current_direction_X = 0U;
static uint8_t reverse_boost_updates_X = 0U;
static uint8_t measurement_initialized_X = 0U;
static uint8_t pending_direction_X = 0U;
static uint8_t pending_direction_updates_X = 0U;
static float previous_position_X = 0.0f;


static float Stepper_AbsFloat_X(float value_X)
{
    return (value_X < 0.0f) ? -value_X : value_X;
}


static float Stepper_ClampFloat_X(float value_X, float minimum_X,
                                  float maximum_X)
{
    if (value_X < minimum_X) {
        return minimum_X;
    }
    if (value_X > maximum_X) {
        return maximum_X;
    }
    return value_X;
}


static void StepperMotor_X_DirectionSetupDelay(void)
{
    volatile uint16_t i;

    for (i = 0U; i < 500U; i++) {
        __NOP();
    }
}


static void StepperMotor_X_ApplyPeriodNow(uint32_t period_X)
{
    uint32_t compare_X;

    if (period_X < STEPPER_PERIOD_MIN) {
        period_X = STEPPER_PERIOD_MIN;
    }
    if (period_X > STEPPER_PERIOD_MAX) {
        period_X = STEPPER_PERIOD_MAX;
    }

    compare_X = period_X / 2U;
    if (compare_X == 0U) {
        compare_X = 1U;
    }

    TIM_CCxCmd(STEPPER_TIM, TIM_Channel_1, TIM_CCx_Disable);
    TIM_SetCompare1(STEPPER_TIM, 0U);
    TIM_SetAutoreload(STEPPER_TIM, period_X - 1U);
    TIM_SetCompare1(STEPPER_TIM, compare_X);
    TIM_SetCounter(STEPPER_TIM, 0U);
    TIM_GenerateEvent(STEPPER_TIM, TIM_EventSource_Update);
    TIM_ClearFlag(STEPPER_TIM, TIM_FLAG_Update);
    TIM_CCxCmd(STEPPER_TIM, TIM_Channel_1, TIM_CCx_Enable);
}


static void StepperMotor_X_ChangeDirectionNow(uint8_t direction_X)
{
    TIM_CCxCmd(STEPPER_TIM, TIM_Channel_1, TIM_CCx_Disable);
    TIM_SetCompare1(STEPPER_TIM, 0U);
    TIM_SetCounter(STEPPER_TIM, 0U);

    StepperMotor_X_SetDirection(direction_X);
    current_direction_X = direction_X;
    direction_initialized_X = 1U;
    StepperMotor_X_DirectionSetupDelay();

    TIM_GenerateEvent(STEPPER_TIM, TIM_EventSource_Update);
    TIM_ClearFlag(STEPPER_TIM, TIM_FLAG_Update);
}


void StepperMotor_X_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef time_base;
    TIM_OCInitTypeDef output_compare;

    RCC_APB2PeriphClockCmd(STEPPER_DIR_CLK | STEPPER_PWM_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(STEPPER_TIM_CLK, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = STEPPER_DIR_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(STEPPER_DIR_PORT, &gpio);
    GPIO_ResetBits(STEPPER_DIR_PORT, STEPPER_DIR_PIN);

    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = STEPPER_PWM_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(STEPPER_PWM_PORT, &gpio);

    TIM_InternalClockConfig(STEPPER_TIM);

    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_Period = STEPPER_PERIOD_MIN - 1U;
    time_base.TIM_Prescaler = STEPPER_PWM_PRESCALER - 1U;
    time_base.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(STEPPER_TIM, &time_base);

    TIM_OCStructInit(&output_compare);
    output_compare.TIM_OCMode = TIM_OCMode_PWM1;
    output_compare.TIM_OCPolarity = TIM_OCPolarity_High;
    output_compare.TIM_OutputState = TIM_OutputState_Enable;
    output_compare.TIM_Pulse = 0U;
    TIM_OC1Init(STEPPER_TIM, &output_compare);

    TIM_OC1PreloadConfig(STEPPER_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(STEPPER_TIM, ENABLE);
    TIM_Cmd(STEPPER_TIM, ENABLE);

    Stepper_Freq_Table_Init_X();
    StepperPID_X_Init();
    StepperMotor_X_Stop();
}


void StepperMotor_X_SetPeriod(uint32_t period_X)
{
    StepperMotor_X_ApplyPeriodNow(period_X);
}


void StepperMotor_X_SetDirection(uint8_t direction_X)
{
    if (direction_X == 0U) {
        GPIO_ResetBits(STEPPER_DIR_PORT, STEPPER_DIR_PIN);
    } else {
        GPIO_SetBits(STEPPER_DIR_PORT, STEPPER_DIR_PIN);
    }
}


void StepperMotor_X_Stop(void)
{
    TIM_CCxCmd(STEPPER_TIM, TIM_Channel_1, TIM_CCx_Disable);
    TIM_SetCompare1(STEPPER_TIM, 0U);
    TIM_SetCounter(STEPPER_TIM, 0U);
    reverse_boost_updates_X = 0U;
    pending_direction_updates_X = 0U;
}


void StepperPID_X_Init(void)
{
    PID_Init(&StepperPID_X);

    /* K230 supplies predicted position; Kd damps its remaining motion. */
    StepperPID_X.Kp = 2.4f;
    StepperPID_X.Ki = 0.0f;
    StepperPID_X.Kd = 3.0f;
    StepperPID_X.OutMax = (float)STEPPER_PID_INDEX_MAX;
    StepperPID_X.OutMin = -(float)STEPPER_PID_INDEX_MAX;
    StepperPID_X.OutOffset = 0.0f;

    direction_initialized_X = 0U;
    current_direction_X = 0U;
    reverse_boost_updates_X = 0U;
    measurement_initialized_X = 0U;
    pending_direction_X = 0U;
    pending_direction_updates_X = 0U;
    previous_position_X = 0.0f;
    Error_X = 0.0f;
    Velocity_X = 0.0f;
    Predicted_X = 0.0f;
}


void Stepper_Freq_Table_Init_X(void)
{
    uint32_t i;

    period_table_X[0] = 0U;

    for (i = 1U; i < STEPPER_FREQ_TABLE_SIZE; i++) {
        uint32_t period_X;
        uint32_t frequency_X;

        /* Linear mapping gives useful motor authority for small errors. */
        frequency_X = STEPPER_FREQ_MIN_HZ +
            (uint32_t)(((uint64_t)(STEPPER_FREQ_MAX_HZ -
                                   STEPPER_FREQ_MIN_HZ) * i +
                        (STEPPER_PID_INDEX_MAX / 2U)) /
                       STEPPER_PID_INDEX_MAX);

        period_X = (STEPPER_TIMER_COUNT_FREQ + frequency_X / 2U) /
                   frequency_X;

        if (period_X > STEPPER_PERIOD_MAX) {
            period_X = STEPPER_PERIOD_MAX;
        }
        if (period_X < STEPPER_PERIOD_MIN) {
            period_X = STEPPER_PERIOD_MIN;
        }

        period_table_X[i] = (uint16_t)period_X;
    }
}


uint32_t Stepper_PID_Out_To_Period_X(float pid_out_X)
{
    float abs_out_X = Stepper_AbsFloat_X(pid_out_X);
    uint16_t index_X;

    if (abs_out_X <= STEPPER_OUTPUT_STOP) {
        return 0U;
    }
    if (abs_out_X > (float)STEPPER_PID_INDEX_MAX) {
        abs_out_X = (float)STEPPER_PID_INDEX_MAX;
    }

    index_X = (uint16_t)(abs_out_X + 0.5f);
    if (index_X == 0U) {
        index_X = 1U;
    }
    if (index_X > STEPPER_PID_INDEX_MAX) {
        index_X = STEPPER_PID_INDEX_MAX;
    }

    return period_table_X[index_X];
}


void Stepper_SetPosition_X(float position_X)
{
    float raw_velocity_X;

    Error_X = position_X;

    if (measurement_initialized_X == 0U) {
        previous_position_X = position_X;
        Velocity_X = 0.0f;
        measurement_initialized_X = 1U;
    } else {
        raw_velocity_X = position_X - previous_position_X;
        raw_velocity_X = Stepper_ClampFloat_X(
            raw_velocity_X,
            -STEPPER_MAX_VELOCITY_PX_SAMPLE,
            STEPPER_MAX_VELOCITY_PX_SAMPLE);

        if (Stepper_AbsFloat_X(raw_velocity_X) <
            STEPPER_VELOCITY_DEADBAND_PX) {
            raw_velocity_X = 0.0f;
        }

        if (Velocity_X * raw_velocity_X < 0.0f &&
            Stepper_AbsFloat_X(raw_velocity_X) >=
                STEPPER_VELOCITY_REVERSE_PX) {
            Velocity_X = raw_velocity_X;
        } else {
            Velocity_X =
                STEPPER_VELOCITY_FILTER_ALPHA * raw_velocity_X +
                (1.0f - STEPPER_VELOCITY_FILTER_ALPHA) * Velocity_X;
        }
        previous_position_X = position_X;
    }

    Predicted_X = position_X + STEPPER_PREDICTION_GAIN * Velocity_X;
    Predicted_X = Stepper_ClampFloat_X(
        Predicted_X,
        -(float)STEPPER_PID_INDEX_MAX,
        (float)STEPPER_PID_INDEX_MAX);

    Stepper_Update_X();
}


void Stepper_PositionLost_X(void)
{
    Error_X = 0.0f;
    Velocity_X = 0.0f;
    Predicted_X = 0.0f;
    previous_position_X = 0.0f;
    StepperPID_X.Actual = 0.0f;
    StepperPID_X.Actual1 = 0.0f;
    StepperPID_X.Error0 = 0.0f;
    StepperPID_X.Error1 = 0.0f;
    StepperPID_X.POut = 0.0f;
    StepperPID_X.IOut = 0.0f;
    StepperPID_X.DOut = 0.0f;
    StepperPID_X.Out = 0.0f;
    measurement_initialized_X = 0U;
    StepperMotor_X_Stop();
}


void Stepper_Update_X(void)
{
    uint32_t period_X;
    uint8_t requested_direction_X;
    uint8_t change_direction_X = 0U;
    uint8_t real_reversal_X = 0U;

    StepperPID_X.Actual = Predicted_X;
    /* Keep PID_Update while feeding its D term the filtered packet velocity. */
    StepperPID_X.Actual1 = StepperPID_X.Actual - Velocity_X;
    PID_Update(&StepperPID_X);

    if (Stepper_AbsFloat_X(Error_X) <= STEPPER_POSITION_STOP_PX &&
        Stepper_AbsFloat_X(Velocity_X) <= STEPPER_VELOCITY_DEADBAND_PX) {
        StepperMotor_X_Stop();
        return;
    }

    period_X = Stepper_PID_Out_To_Period_X(StepperPID_X.Out);
    if (period_X == 0U) {
        StepperMotor_X_Stop();
        return;
    }

    requested_direction_X = (StepperPID_X.Out > 0.0f) ? 0U : 1U;

    if (direction_initialized_X == 0U) {
        change_direction_X = 1U;
    } else if (requested_direction_X != current_direction_X) {
        if (Stepper_AbsFloat_X(StepperPID_X.Out) >=
                STEPPER_DIRECTION_IMMEDIATE_OUTPUT ||
            (Stepper_AbsFloat_X(Predicted_X) >= STEPPER_DIRECTION_HOLD_PX &&
             Stepper_AbsFloat_X(Velocity_X) >=
                STEPPER_VELOCITY_DEADBAND_PX)) {
            /* A meaningful braking request reverses without waiting two frames. */
            change_direction_X = 1U;
            real_reversal_X = 1U;
        } else {
            if (pending_direction_X == requested_direction_X) {
                if (pending_direction_updates_X < 255U) {
                    pending_direction_updates_X++;
                }
            } else {
                pending_direction_X = requested_direction_X;
                pending_direction_updates_X = 1U;
            }

            if (pending_direction_updates_X >=
                STEPPER_DIRECTION_CONFIRM_UPDATES) {
                change_direction_X = 1U;
                real_reversal_X = 1U;
            }
        }
    } else {
        pending_direction_updates_X = 0U;
    }

    if (change_direction_X != 0U) {
        StepperMotor_X_ChangeDirectionNow(requested_direction_X);
        if (real_reversal_X != 0U) {
            reverse_boost_updates_X = STEPPER_REVERSE_BOOST_UPDATES;
        }
        pending_direction_updates_X = 0U;
    }

    if (reverse_boost_updates_X > 0U) {
        if (period_X > STEPPER_REVERSE_PERIOD) {
            period_X = STEPPER_REVERSE_PERIOD;
        }
        reverse_boost_updates_X--;
    }

    StepperMotor_X_ApplyPeriodNow(period_X);
}
