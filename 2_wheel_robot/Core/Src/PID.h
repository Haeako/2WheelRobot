#ifndef PID_H
#define PID_H

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Kff;
} PIDParam;

typedef struct {
    float prevError;
    float integral;
} PIDError;

float PID_calculate(PIDParam *k, PIDError *err, float setpoint, float current, float dt);
float PID_motor_calculate(PIDParam *k, PIDError *err, float setpoint, float current, float dt);

#endif
