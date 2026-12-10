#include "velocidad_eje.h"

void velocidadEjeIniciar(VelocidadEje *v, const ConfigVelocidadEje *config)
{
    v->config = *config;
    velocidadEjeReiniciar(v);
}

void velocidadEjeReiniciar(VelocidadEje *v)
{
    v->iniciado = false;
    v->theta = 0.0f;
    v->omega = 0.0f;
}

float velocidadEjePaso(VelocidadEje *v, float angulo)
{
    const ConfigVelocidadEje *c = &v->config;

    if (!v->iniciado) {
        v->theta = angulo;
        v->omega = 0.0f;
        v->iniciado = true;
        return 0.0f;
    }

    float prediccion = v->theta + c->ts * v->omega;
    float residuo = angulo - prediccion;

    v->theta = prediccion + c->A * residuo;
    v->omega += (c->B / c->ts) * residuo;
    return v->omega;
}
