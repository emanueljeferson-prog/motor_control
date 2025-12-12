#include <stdio.h>
#include <stdlib.h>
#include <hardware/pwm.h>
#include <hardware/gpio.h>
#include "motor.h"

void initMotor(motor_t* motor)
{
    initDriver(&motor->driver);
    initEncoder(motor->encoder);
}

void stopMotor(motor_t* motor)
{
    stopDriver(&motor->driver);
}

void moveMotor(motor_t* motor, int16_t pwm)
{
    moveDriver(&motor->driver, pwm);
}

double getSpeedMotor(motor_t* motor)
{
    getSpeedEncoder(motor->encoder);
}

void speedControl(motor_t* motor, double ref)
{
    float dt = motor->controller.dt;
    double feedback = motor->encoder->filtered; 
    double err = ref - feedback; 

    float Kp = motor->controller.Kp;
    float Ki = motor->controller.Ki;
    float Kd = motor->controller.Kd;
    float u = motor->controller.u;
    float edt1 = motor->controller.edt;
    float u_prev = u;

    float err1 = motor->controller.err1;

    // PID discreto (forma incremental)
    //u = u + (Kp+Ki*dt) * err - Kp * err1;
    double ep = err;
    double edt = edt1 + err * dt;
    double de_dt = (err - err1) / dt; 

    u = Kp*ep + Ki*edt;//+ Kd*de_dt;
    // Anti-windup: se saturar, não acumula integral
    if (u > 1000.0f) {
        u = 1000.0f;
    }
    else if (u < -1000.0f) {
        u = -1000.0f;
    } else {}

    if ((u > 0.f) && (u < 250.f)) {
        u = 250.0f;
    } 
    else if ((u < 0.f) && (u > -250.f)) {
        u = -250.f;
    }

    motor->controller.err1 = err; 
    motor->controller.u = (int16_t)u; 
    motor->controller.edt = edt;
    moveMotor(motor, (int16_t)u);
}
