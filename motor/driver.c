#include <stdio.h>
#include <stdlib.h>
#include <hardware/pwm.h>
#include <hardware/gpio.h>
#include "driver.h"

void initDriver(driver_t* driver)
{
    gpio_set_function(driver->channelA.pin, GPIO_FUNC_PWM);
    gpio_set_function(driver->channelB.pin, GPIO_FUNC_PWM);

    driver->channelA.slice_num = pwm_gpio_to_slice_num(driver->channelA.pin);
    driver->channelB.slice_num = pwm_gpio_to_slice_num(driver->channelB.pin);

    driver->channelA.chann = pwm_gpio_to_channel(driver->channelA.pin);
    driver->channelB.chann = pwm_gpio_to_channel(driver->channelB.pin);

    pwm_set_wrap(driver->channelA.slice_num, PWM_WRAP); 
    pwm_set_wrap(driver->channelB.slice_num, PWM_WRAP); 

    pwm_set_chan_level(driver->channelA.slice_num, driver->channelA.chann, 0);
    pwm_set_chan_level(driver->channelB.slice_num, driver->channelB.chann, 0);

    pwm_set_enabled(driver->channelA.slice_num, true);
    pwm_set_enabled(driver->channelB.slice_num, true);
}

void moveFoward(driver_t* driver, uint16_t pwm)
{
    pwm_set_chan_level(driver->channelA.slice_num, driver->channelA.chann, pwm);
    pwm_set_chan_level(driver->channelB.slice_num, driver->channelB.chann, 0);
}

void moveBackward(driver_t* driver, uint16_t pwm)
{
    pwm_set_chan_level(driver->channelA.slice_num, driver->channelA.chann, 0);
    pwm_set_chan_level(driver->channelB.slice_num, driver->channelB.chann, pwm);
}

void stopDriver(driver_t* driver)
{
    pwm_set_chan_level(driver->channelA.slice_num, driver->channelA.chann, 0);
    pwm_set_chan_level(driver->channelB.slice_num, driver->channelB.chann, 0);
}

void moveDriver(driver_t* driver, int16_t pwm)
{
    if(pwm > 0) 
    {
        moveFoward(driver, (uint16_t)pwm); 
    }
    else
    {
        moveBackward(driver, (uint16_t)abs(pwm)); 
    }
}