#ifndef __DCMOTOR_H
#define __DCMOTOR_H

#include "stm32f4xx_hal.h"

/* ===================== MACROS ===================== */

#define MAX_DUTY        100.0f
#define MIN_DUTY        0.0f
#define ZERO_DUTY       0.0f

// Motor characteristic macros
#define	GEAR_RATIO		45.0f
#define TICK_P_ROUND	11.0f
#define	DIAMETER		0.004
#define TICK_P_REV		1980

/* ===================== ENUM ===================== */

typedef enum
{
    DC_STOP = 0,
    DC_FORWARD,
    DC_BACKWARD

} DC_Direction_t;

/* ===================== STRUCT ===================== */

typedef struct
{
    TIM_HandleTypeDef *pwm_tim;
    uint32_t           pwm_channel;

    TIM_HandleTypeDef *encoder_tim;
    int16_t            last_counter_value;

    GPIO_TypeDef      *PORT_M1;
    uint16_t           PIN_M1;

    GPIO_TypeDef      *PORT_M2;
    uint16_t           PIN_M2;

} DCmotor;

/* ===================== API ===================== */

void     DCmotor_setSpeed(DCmotor *pMotor, float duty_cycle);
void     DCmotor_setDir(DCmotor *pMotor, DC_Direction_t dir);
void     DCmotor_Drive(DCmotor *pMotor, float pwm_duty);
int16_t  DCmotor_getEncoder(DCmotor *pMotor);

#endif
