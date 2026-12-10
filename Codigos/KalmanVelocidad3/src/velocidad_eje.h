/*
 * Velocidad angular de un eje de la plataforma, estimada a partir del ángulo que mide su
 * encoder AS5600 (sensor de posición absoluta).
 *
 * Derivar el ángulo directamente da una velocidad muy ruidosa: con 12 bits y la reducción de
 * la correa, una cuenta del encoder es ~0.02° del eje, que a 50 Hz son ±0.08 rad/s de ruido (4 veces más con el lazo a 200 Hz: por eso A y B bajan).
 * Por eso se usa un filtro α-β (un observador de velocidad constante con ganancias fijas):
 *     predicción:  θp = θ + T·ω
 *     residuo:     r  = θmedido - θp
 *     corrección:  θ  = θp + A·r,    ω = ω + (B/T)·r
 * A y B más chicos dan una velocidad más suave pero con más retraso.
 *
 * Uso (una instancia por eje):
 *     static VelocidadEje vel;
 *     velocidadEjeIniciar(&vel, &config);
 *     float omega = velocidadEjePaso(&vel, angulo);   // una vez cada config.ts
 */

#pragma once

#include <stdbool.h>

typedef struct {
    float ts;  // período con que se llama a velocidadEjePaso [s]
    float A;   // ganancia de posición del filtro (0 a 1)
    float B;   // ganancia de velocidad del filtro (0 a 2, y menor que A para que sea suave)
} ConfigVelocidadEje;

typedef struct {
    ConfigVelocidadEje config;
    bool iniciado;  // false hasta la primera medición
    float theta;    // ángulo filtrado [rad]
    float omega;    // velocidad estimada [rad/s]
} VelocidadEje;

void velocidadEjeIniciar(VelocidadEje *v, const ConfigVelocidadEje *config);

// Olvida la estimación: la siguiente medición fija el ángulo y la velocidad parte en cero.
// Para cuando el ángulo salta (p. ej. al fijar un cero nuevo en la etapa Calibrar).
void velocidadEjeReiniciar(VelocidadEje *v);

// Un paso del filtro con el ángulo medido [rad]. Devuelve la velocidad estimada [rad/s].
float velocidadEjePaso(VelocidadEje *v, float angulo);
