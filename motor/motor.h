#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "driver.h"
#include "encoder.h"
#include "controller.h"

typedef struct
{
    uint8_t id;
    encoder_t* encoder; 
    driver_t driver; 
    pid_t controller;
    // 
} motor_t; 

void initMotor(motor_t* motor);
void stopMotor(motor_t* motor);
void moveMotor(motor_t* motor, int16_t pwm);
double getSpeedMotor(motor_t* motor);
void speedControl(motor_t* motor, double ref);

#endif // MOTOR_H