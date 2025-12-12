#ifndef DRIVER_H
#define DRIVER_H

#include <stdint.h>

#define PWM_WRAP 1000

typedef struct
{
    uint8_t pin; 
    uint8_t slice_num; 
    uint8_t chann; 
} channel_t;

typedef struct
{
    channel_t channelA;
    channel_t channelB;
} driver_t;

void initDriver(driver_t* driver);
void moveFoward(driver_t* driver, uint16_t pwm);
void moveBackward(driver_t* driver, uint16_t pwm);
void stopDriver(driver_t* driver);
void moveDriver(driver_t* driver, int16_t pwm);


#endif // DRIVER_H