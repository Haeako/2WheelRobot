/*
 * DCmotor.c
 *
 *  Created on: Dec 5, 2025
 *      Author: Haeako
 */

#include "DCmotor.h"

/**
 * @brief   Set PWM duty cycle for DC motor
 * @param   pMotor      Pointer to DCmotor structure
 * @param   duty_cycle  Duty cycle in percentage (0.0f - 100.0f)
 */
void DCmotor_setSpeed(DCmotor *pMotor, float duty_cycle)
{
    if (pMotor == NULL) return;

    /* Clamp duty cycle */
    if (duty_cycle > MAX_DUTY) duty_cycle = MAX_DUTY;
    if (duty_cycle < MIN_DUTY) duty_cycle = MIN_DUTY;

    uint32_t arr = pMotor->pwm_tim->Init.Period;

    uint32_t pulse_width = (uint32_t)((duty_cycle * arr) / 100.0f);

    __HAL_TIM_SET_COMPARE(pMotor->pwm_tim,
                          pMotor->pwm_channel,
                          pulse_width);
}


/**
 * @brief   Set motor direction
 * @param   pMotor  Pointer to DCmotor structure
 * @param   dir     Motor direction
 */
void DCmotor_setDir(DCmotor *pMotor, DC_Direction_t dir)
{
    if (pMotor == NULL) return;

    switch (dir)
    {
        case DC_FORWARD:
            HAL_GPIO_WritePin(pMotor->PORT_M1, pMotor->PIN_M1, GPIO_PIN_SET);
            HAL_GPIO_WritePin(pMotor->PORT_M2, pMotor->PIN_M2, GPIO_PIN_RESET);
            break;

        case DC_BACKWARD:
            HAL_GPIO_WritePin(pMotor->PORT_M1, pMotor->PIN_M1, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(pMotor->PORT_M2, pMotor->PIN_M2, GPIO_PIN_SET);
            break;

        case DC_STOP:
        default:
            HAL_GPIO_WritePin(pMotor->PORT_M1, pMotor->PIN_M1, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(pMotor->PORT_M2, pMotor->PIN_M2, GPIO_PIN_RESET);
            break;
    }
}


/**
 * @brief   Drive motor with signed PWM value
 * @param   pMotor      Pointer to DCmotor structure
 * @param   pwm_duty    Range: -100.0f to 100.0f
 */
void DCmotor_Drive(DCmotor *pMotor, float pwm_duty)
{
    if (pMotor == NULL) return;

    /* Clamp input */
    if (pwm_duty > MAX_DUTY)  pwm_duty = MAX_DUTY;
    if (pwm_duty < -MAX_DUTY) pwm_duty = -MAX_DUTY;

    if (pwm_duty == 0.0f)
    {
        DCmotor_setDir(pMotor, DC_STOP);
        DCmotor_setSpeed(pMotor, 0);
    }
    else if (pwm_duty > 0.0f)
    {
        DCmotor_setDir(pMotor, DC_FORWARD);
        DCmotor_setSpeed(pMotor, pwm_duty);
    }
    else
    {
        DCmotor_setDir(pMotor, DC_BACKWARD);
        DCmotor_setSpeed(pMotor, -pwm_duty);
    }
}


/**
 * @brief   Get incremental encoder count since last call
 * @param   pMotor  Pointer to DCmotor structure
 * @return  Encoder delta count
 */
int16_t DCmotor_getEncoder(DCmotor *pMotor)
{
    if (pMotor == NULL) return 0;

    int16_t current_cnt =
        (int16_t)__HAL_TIM_GET_COUNTER(pMotor->encoder_tim);

    int16_t delta =
        current_cnt - pMotor->last_counter_value;

    pMotor->last_counter_value = current_cnt;

    return delta;
}
