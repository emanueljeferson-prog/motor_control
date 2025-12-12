#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#define NUM_ENCODERS 2
#define PULSES_PER_REV 11
#define SAMPLE_TIME_MS 10
#define MOVING_AVG_SIZE 10
#define REDUCTION_FACTOR 496

typedef struct
{
    uint8_t pinA; 
    uint8_t pinB; 
    volatile int32_t pulses; 
    double speed; 
    double filtered;
    double dt; 
    double window[MOVING_AVG_SIZE]; // buffer da média móvel
    uint8_t window_index;           // índice atual do buffer
} encoder_t;

extern encoder_t encoders[NUM_ENCODERS]; 

void pulse_callback(uint gpio, uint32_t events); 
void initEncoder(encoder_t* encoder);
void getSpeedEncoder(encoder_t* encoder);
void filterSpeedEncoder(encoder_t* encoder);
void movingAverageFilter(encoder_t* encoder);

#endif // ENCODER_H