#include "control_pi.h"

#include <math.h>

void controlPiIniciar(ControlPi *c, const ConfigControlPi *config)
{
    c->config = *config;
    controlPiReiniciar(c, 0.0f);
}

void controlPiAjustar(ControlPi *c, float Kp, float Ki, float omegaMax)
{
    c->config.Kp = Kp;
    c->config.Ki = Ki;
    c->config.omegaMax = omegaMax;
}

void controlPiReiniciar(ControlPi *c, float omegaActual)
{
    c->xi = 0.0f;
    c->omegaCmd = omegaActual;
}

// Limita x al intervalo [minimo, maximo]
static float limitar(float x, float minimo, float maximo)
{
    return fminf(fmaxf(x, minimo), maximo);
}

float controlPiPaso(ControlPi *c, float omegaRef, float omegaMed, bool activo)
{
    const ConfigControlPi *p = &c->config;

    float e = 0.0f;
    float omega = 0.0f;  // sin objetivo: frenar hasta detenerse
    if (activo) {
        e = omegaRef - omegaMed;  // error de VELOCIDAD
        c->xi += p->ts * e;
        omega = omegaRef + p->Kp * e + p->Ki * c->xi;
    } else {
        c->xi = 0.0f;
    }

    // Rampa de aceleración y saturación de velocidad
    float dMax = p->aMax * p->ts;
    float omegaSat = limitar(omega, c->omegaCmd - dMax, c->omegaCmd + dMax);
    omegaSat = limitar(omegaSat, -p->omegaMax, p->omegaMax);

    if (activo && omegaSat != omega) {
        c->xi -= p->ts * e;  // anti-windup: si satura, se deshace la integración de este paso
    }

    c->omegaCmd = omegaSat;
    return omegaSat;
}
