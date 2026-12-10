# KalmanVelocidad3: corrige la posición más rápido y no tirita con el objetivo quieto

Parte de `KalmanVelocidad` (la del zip de Avance 100%). Lo de más abajo sigue valiendo, salvo esto:

| Qué | Antes | Ahora | Por qué |
|---|---|---|---|
| `K_THETA` (corrección de posición) | 1.5 1/s | 6.0 1/s | un desfase de 10° tardaba ~1.9 s en bajar de 1°; ahora ~0.55 s |
| `LATENCIA_CAMARA` | 0.05 s | 0.06 s | centrada en el rango probable (35 a 90 ms); estable con latencia real de 30 a 120 ms |
| PI de velocidad Kp / Ki | 0.3 / 1.0 (la página tenía 1 / 1) | 0.5 / 0.5 | con 1 / 1 oscila si la latencia real pasa de ~90 ms |
| `aMax` | 10 rad/s² | 15 rad/s² | reacciona antes a los movimientos bruscos |
| Modo quieto (nuevo, por eje) | no había | objetivo a menos de 3 px y a menos de 2°/s durante 0.1 s → velocidad 0 y PI apagado; sale si se aleja más de 8 px o pasa de 4°/s | la plataforma tiritaba con el objetivo quieto |

### Lazo de control a 5 ms (200 Hz)

La cámara sigue mandando un paquete cada 20 ms; lo que corre 4 veces más rápido es la ESP32:

| Qué | Antes (20 ms) | Ahora (5 ms) |
|---|---|---|
| `TS` | 1/50 s | 1/200 s |
| Encoders | tarea propia cada 10 ms (lectura de hasta 10 ms de antigüedad) | se leen dentro del lazo, en cada paso (`encoderAs5600Actualizar`); timeout I2C 2 ms |
| Espera del paquete de la cámara | hasta 20 ms (10 ms en promedio) | hasta 5 ms |
| Historial de ángulos | 16 muestras cada 20 ms | 64 muestras cada 5 ms (320 ms igual) |
| Filtro α-β (velocidad del encoder) | A 0.4, B 0.08 | A 0.1, B 0.01 (dependen del período) |
| Kalman `sigmaAceleracion` | 2 | 3 (sigue mejor al láser; el lazo a 5 ms tiene margen) |
| `K_THETA` | 5 | 6 |
| `QUIETO_PASOS` | 5 | 20 (sigue siendo 0.1 s) |

Simulación, 20 ms → 5 ms (latencia real 0.06 s): desfase de 10° 0.66 → 0.55 s; vuelve a centrarse
tras un movimiento brusco 0.56 → 0.51 s; vaivén rápido 4.7 → 5.0° RMS (casi igual); ruido de fondo sin
modo quieto 2.1 → 1.6°/s. Lo más importante: a 5 ms el lazo es estable con latencia real de 30 a
120 ms, y a 20 ms dependía de cómo coincidía la llegada del paquete con el paso del lazo (oscilaba
con algunas latencias de ese rango).

El monitor serie muestra `paso del lazo: max X us de 5000, perdidos N`: X debe quedar bien bajo
5000 µs y N en 0. Si N sube, el lazo no alcanza a correr a 5 ms (por ejemplo, por errores I2C).

Sobre la zona muerta: agrandar solo `ZONA_MUERTA` NO quita el tiriteo. Esa zona solo anula el término
de posición; la velocidad estimada del objetivo (ruidosa) y el PI siguen moviendo los motores todo el
tiempo, y con 10 px el desfase tarda ~6 s en corregirse. Por eso se dejó en 2 px y se agregó el modo
quieto, que frena el eje entero. El monitor serie muestra `quieto: pan SI/no tilt SI/no`.

**Importante:** Kp y Ki los manda la Raspberry: escribir 0.5 en los cuatro campos de "Control de los
motores" del dashboard (en Calibrar) y apretar "Guardar ganancias".

Simulación con latencia real de 40 a 80 ms, antes (Kp = Ki = 1, como en el video) → ahora:
- Desfase de 10° con el objetivo quieto: 1.9 a 2.2 s → 0.6 a 0.7 s para quedar bajo 1°.
- Movimiento brusco de 30° en 0.5 s y parada: vuelve a centrarse en 0.3 a 0.5 s (antes 0.7 a 1.7 s).
  El error máximo es parecido (6 a 9°) y el nuevo pasa un poco más de largo (~5° vs ~4°).
- Vaivén ±15° a 0.7 Hz: error RMS 3.6 a 3.8° → 4.4 a 4.7° (algo peor).
- Objetivo quieto: motores moviéndose el 100 % del tiempo (±2 a 5°/s) → 0 %.

Gráficos y scripts en `simulacion/`: los gráficos 1 a 4 (`python graficos.py`) comparan antes vs esta versión con el lazo a 20 ms y K_THETA 5; el 5 (`python graficos5ms.py`) muestra el paso a 5 ms; el 6 y el 7 (`python graficos_ab.py`) muestran el filtro α-β a 20 ms y a 5 ms (ruido 0.15 → 0.09°/s a 10°/s, ancho de banda 2.3 → 4.1 Hz). Usan numpy y matplotlib.
Probado solo en simulación, no en la plataforma.

---

# KalmanVelocidad: seguimiento por velocidad

Copia de `KalmanPlusController` en la que el lazo de Seguimiento pasa de **PI de posición** a
**PI de velocidad**. Las etapas Detenido, Calibrar y Búsqueda no cambian.

## Antes (seguimiento por posición)

```
e = θ̂obj − θeje                      (error de POSICIÓN)
ωcmd = Kp·e + Ki·∫e                    → motor paso a paso
```
El Kalman ya estimaba la velocidad del objetivo (ω̂obj), pero no se usaba.

## Ahora (seguimiento por velocidad)

```
ωref = ω̂obj + Kθ·zonaMuerta(θ̂obj − θeje)       referencia de VELOCIDAD (Kalman)
ωmed = filtro α-β del ángulo del AS5600          velocidad MEDIDA del eje
eω   = ωref − ωmed                               error de VELOCIDAD
ωcmd = ωref + Kp·eω + Ki·∫eω                     PI de velocidad + feedforward
       con rampa de aceleración (aMax) y saturación (omegaMax) → motor paso a paso
```

- **ω̂obj** es la velocidad angular *absoluta* del objetivo en el marco del gimbal (el Kalman
  trabaja con la dirección absoluta αobj, que ya incluye el ángulo del encoder).
- El término **Kθ·(θ̂obj − θeje)** solo corrige la deriva para mantener el objetivo centrado.
  Sin él, la plataforma igualaría la velocidad del avión pero lo dejaría descentrado.

## Archivos modificados

| Archivo | Cambio |
|---|---|
| `src/velocidad_eje.h/.c` | **Nuevo.** Estima la velocidad de cada eje a partir del ángulo del AS5600 con un filtro α-β (A = 0.4, B = 0.08). |
| `src/control_pi.h/.c` | **Reescrito** como PI de velocidad: entradas ωref y ωmed, feedforward, rampa de aceleración `aMax`, saturación y anti-windup. Sin objetivo frena con la rampa (ya no se detiene de golpe). |
| `src/main.c` | Nuevo `pasoSeguimiento()`, configuración, historial de ángulos, zona muerta y más datos en el monitor serie. |

## Mejoras extra

1. **Compensación de la latencia de la cámara** (`LATENCIA_CAMARA = 50 ms`):
   - Se guarda un historial con los ángulos de la plataforma (16 muestras, 320 ms) y la dirección
     del objetivo se calcula con los ángulos que tenía la plataforma **cuando se capturó la imagen**.
   - La estimación del Kalman se adelanta `LATENCIA_CAMARA · ω̂obj` para saber dónde está el objetivo *ahora*.
   - En la simulación, sin esta compensación el lazo **oscila** si la latencia real es mayor que la
     supuesta (80 ms en vez de 50); con ella se mantiene estable.
2. **Kalman afinado**: `sigmaAceleracion` 0.5 → **2.0 rad/s²** y `sigmaOmegaInicial` 0.5 → **1.0 rad/s**.
   Como ω̂obj ahora es la referencia del PI, tiene que seguir los cambios del avión en ~0.3 s (antes ~1 s).
3. **Zona muerta** de ±2 px (`ZONA_MUERTA`) en el error de posición: con el avión centrado solo se
   sigue su velocidad y la plataforma no tiembla con el ruido de la detección.
4. **Rampa de aceleración** (`aMax = 10 rad/s²`): los paso a paso no dan tirones ni pierden pasos.
   Al entrar a Seguimiento la rampa parte de la velocidad que traía el barrido.

## Parámetros (todos en `src/main.c`)

| Parámetro | Valor | Qué hace |
|---|---|---|
| `Kp` (pan y tilt) | 0.3 [adimensional] | Proporcional del error de velocidad |
| `Ki` (pan y tilt) | 1.0 [1/s] | Integral del error de velocidad |
| `K_THETA` | 1.5 [1/s] | Corrección de centrado |
| `aMax` | 10 [rad/s²] | Aceleración máxima del eje |
| `ZONA_MUERTA` | 2 px ≈ 0.0038 rad | Zona sin corrección de posición |
| `LATENCIA_CAMARA` | 0.050 s | Latencia cámara → ESP32 (medirla) |
| `CONFIG_VELOCIDAD_EJE` A, B | 0.4, 0.08 | Suavidad de la velocidad medida |
| Kalman `sigmaAceleracion` | 2.0 rad/s² | Rapidez de ω̂obj |

## ⚠️ Antes de probar: Kp y Ki del dashboard

La Raspberry envía **Kp y Ki** por UART y estos **reemplazan** a los de `main.c`. El protocolo no
cambió, pero ahora significan otra cosa (ganancias del error de velocidad). Los valores actuales del
dashboard (Kp = 2, Ki = 0.5) eran para el PI de posición y son **demasiado altos** para este lazo.
En la etapa Calibrar, pon en la página **Kp = 0.3 y Ki = 1.0** para pan y tilt, y ajusta desde ahí.

## Monitor serie

En Seguimiento se agrega:
```
| vel pan: ref X med Y cmd Z | vel tilt: ref X med Y cmd Z °/s
```
`ref` es la velocidad de referencia, `med` la medida por el encoder y `cmd` la comandada al motor.
Si `med` se separa mucho de `cmd`, el motor está perdiendo pasos.

## Cómo ajustar en la plataforma

1. Empezar con los valores por defecto y el avión moviéndose despacio.
2. Si la plataforma va **detrás** del avión: subir `sigmaAceleracion` (2 → 3) o `Ki`.
3. Si **tiembla o vibra**: bajar `Kp`, bajar `B` del filtro α-β (0.08 → 0.05) o subir `ZONA_MUERTA`.
4. Si se **descentra** lentamente: subir `K_THETA` (1.5 → 2.5).
5. Si da **tirones** o pierde pasos: bajar `aMax` (10 → 6).
6. Medir la latencia: con el avión quieto, mover la plataforma a mano en Seguimiento; con la latencia
   correcta, la estimación `kalman: pan …°` del monitor casi no cambia.

## Simulación de un eje (sin hardware)

Avión moviéndose ±30° cada 4 s y luego a velocidad constante, cámara a 50 Hz con ruido de 2 px,
50 ms de latencia y encoder cuantizado:

| Control | Error RMS | Error máximo |
|---|---|---|
| Anterior (PI de posición, Kp = 2, Ki = 0.5) | 14.3° | 25.8° |
| **Nuevo (PI de velocidad)** | **1.9°** | **3.5°** |
| Nuevo, perdiendo el 30 % de los cuadros | 2.1° | 3.4° |

La simulación supone que el motor sigue exactamente la velocidad pedida. Los valores reales
hay que confirmarlos en la plataforma.
