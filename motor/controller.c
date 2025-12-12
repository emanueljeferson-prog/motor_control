#include "controller.h"
#include <math.h>

double round1(double value)
{
    return floor(value * 10.0 + 0.5) / 10.0;  // arredonda para 1 casa decimal
}

void mrac_step_filtered(pid_t* controller, double r, double y)
{
    // 1. Atualiza o modelo de referência discretizado
    mrac_reference_model_discrete(controller, r);

    double ym = controller->mrac.ym;

    double wn = controller->mrac.wn;
    double xi = controller->mrac.xi;
    double gamma_p = controller->mrac.gamma_p;
    double gamma_i = controller->mrac.gamma_i;
    double lambda = controller->mrac.lambda;
    double dt = controller->dt;

    double x1 = controller->mrac.x1;
    double x2 = controller->mrac.x2;
    double rmy1 = controller->mrac.rmy1;

    // erro de rastreio
    double e = round1(y - ym);
    double ef = controller->mrac.ef;

    controller->mrac.ef = ef; 
    // filtro para MRAC
    double rmy = r - y;
    double x1_ = x1 + x2 * dt; 
    double x2_ = (1.0-dt*wn*wn)*x1 + (1.0-2.0*xi*wn*dt)*x2 + wn*wn*(rmy - rmy1); 
    controller->mrac.rmy1 = rmy; 

    // atualiza estados do filtro
    controller->mrac.x1 = x1_;
    controller->mrac.x2 = x2_;

    // leis de adaptação MIT diretamente nos campos da struct
    controller->Kp += -dt * (gamma_p * e * x2_ + lambda * controller->Kp);
    controller->Ki += -dt * (gamma_i * e * x1_ + lambda * controller->Ki);
}



void mrac_reference_model_discrete(pid_t* controller, double r)
{
    double dt = controller->dt;
    double wn = controller->mrac.wn;
    double xi = controller->mrac.xi;

    double ym = controller->mrac.ym;
    double vm = controller->mrac.vm;

    // Euler discretization
    double vdot = -2.0 * xi * wn * vm - (wn * wn) * ym + (wn * wn) * r;
    vm += dt * vdot;
    ym += dt * vm;

    controller->mrac.vm = vm;
    controller->mrac.ym = ym;
}
