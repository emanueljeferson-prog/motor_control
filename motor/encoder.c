#include <stdio.h>
#include <stdlib.h>
#include <hardware/gpio.h>
#include <hardware/irq.h>
#include "encoder.h"

encoder_t encoders[NUM_ENCODERS];

void pulse_callback(uint gpio, uint32_t events) 
{
    if(events & GPIO_IRQ_EDGE_RISE)
    {
        for(int enc = 0; enc < NUM_ENCODERS; enc++)
        {
            if(encoders[enc].pinA == (uint8_t)gpio)
            { 
                bool pinALevel = gpio_get(encoders[enc].pinA);
                bool pinBLevel = gpio_get(encoders[enc].pinB);
                    
                if(pinALevel == pinBLevel)
                {
                    encoders[enc].pulses++; 
                }
                else
                {
                    encoders[enc].pulses--; 
                }      
            }
        }
    }
}

void initEncoder(encoder_t* encoder)
{
    encoder->pulses = 0; 
    encoder->filtered = 0;
    gpio_init(encoder->pinA);
    gpio_init(encoder->pinB);

    gpio_set_dir(encoder->pinA, GPIO_IN);
    gpio_set_dir(encoder->pinB, GPIO_IN);

    gpio_pull_up(encoder->pinA);
    gpio_pull_up(encoder->pinB);
    
    gpio_set_irq_enabled_with_callback(encoder->pinA, GPIO_IRQ_EDGE_RISE, true, &pulse_callback);
}

void getSpeedEncoder(encoder_t* encoder)
{
    const double turns = (double)encoder->pulses / PULSES_PER_REV; 
    const double rpm = (turns * (60000.0 / SAMPLE_TIME_MS)) / (double)REDUCTION_FACTOR; 
    encoder->pulses = 0;  
    encoder->speed = rpm;
    //printf("Pulses: %d\n", encoder->pulses);
}   

void filterSpeedEncoder(encoder_t* encoder)
{
    float a = 0.98;
    encoder->filtered = a * encoder->filtered + (1.0 - a) * encoder->speed;
}

void movingAverageFilter(encoder_t* encoder)
{
    encoder->window[encoder->window_index] = encoder->speed;
    encoder->window_index = (encoder->window_index + 1) % MOVING_AVG_SIZE;

    double sum = 0;
    for(int i = 0; i < MOVING_AVG_SIZE; i++)
        sum += encoder->window[i];

    encoder->filtered = sum / MOVING_AVG_SIZE;
}