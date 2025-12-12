#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>

typedef struct 
{
    double wn;
    double xi;
    double gamma_p;
    double gamma_i;
    double lambda;
    double x1;
    double x2;
    double ym;  
    double vm;  
    double ef; 
    double rmy1;
} mrac_t;

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    double err1;
    double err2;
    double edt;
    double dt;
    int16_t u; 
    mrac_t mrac; 
} pid_t;

void mrac_step_filtered(pid_t* controller, double r, double y);
void mrac_reference_model_discrete(pid_t* controller, double r);

#endif // CONTROLLER_H