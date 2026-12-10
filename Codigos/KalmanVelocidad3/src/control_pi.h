/*
 * Control PI de VELOCIDAD para un eje.
 *
 * Las variables del lazo son velocidades angulares [rad/s]:
 *     ωref  velocidad que debe tener el eje (la del objetivo, más una pequeña corrección de centrado)
 *     ωmed  velocidad del eje medida con su encoder AS5600 (ver velocidad_eje.h)
 * Con eω = ωref - ωmed y ξ = ∫eω dt:
 *     ωcmd = ωref + Kp·eω + Ki·ξ
 * El primer término es la prealimentación (feedforward): el motor parte a la velocidad pedida
 * sin esperar a que se acumule error. El PI corrige lo que el motor no hace solo (pasos perdidos,
 * resbalamiento de la correa, carga del cable).
 *
 * La velocidad comandada se satura a ±omegaMax y su cambio entre pasos a ±aMax·ts (rampa de
 * aceleración): los motores paso a paso no toleran saltos de velocidad, dan tirones y pierden pasos.
 * Si se satura, la integral de ese paso se deshace (anti-windup).
 *
 * Como los motores son paso a paso, ωcmd es directamente la velocidad que se le pide al motor.
 *
 * Uso (una instancia por eje):
 *     static ControlPi control;
 *     controlPiIniciar(&control, &config);
 *     float omega = controlPiPaso(&control, omegaRef, omegaMed, activo);   // una vez cada config.ts
 */

#pragma once

#include <stdbool.h>

typedef struct {
    float Kp;        // ganancia proporcional del error de velocidad [adimensional]
    float Ki;        // ganancia integral del error de velocidad [1/s]
    float omegaMax;  // saturación de la velocidad del eje [rad/s]
    float aMax;      // aceleración máxima del eje [rad/s²]
    float ts;        // período con que se llama a controlPiPaso [s]
} ConfigControlPi;

typedef struct {
    ConfigControlPi config;
    float xi;        // integral del error de velocidad [rad]
    float omegaCmd;  // última velocidad comandada [rad/s] (punto de partida de la rampa)
} ControlPi;

void controlPiIniciar(ControlPi *c, const ConfigControlPi *config);

// Cambia las ganancias y la saturación con el control andando
void controlPiAjustar(ControlPi *c, float Kp, float Ki, float omegaMax);

// Olvida la integral y fija la velocidad desde la que parte la rampa: la que tiene el eje al
// empezar a usar el PI (p. ej. la del barrido de búsqueda), para no dar un salto.
void controlPiReiniciar(ControlPi *c, float omegaActual);

// Un paso del PI. Devuelve la velocidad [rad/s] que debe tener el eje hasta el próximo paso.
// Con activo = false (no hay objetivo que seguir) la integral se olvida y el eje frena con la
// rampa de aceleración hasta detenerse.
float controlPiPaso(ControlPi *c, float omegaRef, float omegaMed, bool activo);
