/*
 * Controlador pan-tilt: la Raspberry Pi le informa la etapa del programa y el error del objetivo
 * en la imagen, y este programa mueve los dos motores paso a paso según la etapa:
 *     Detenido     motores detenidos
 *     Calibrar     motores liberados: la plataforma se acomoda a mano y la posición en que
 *                  queda al salir de la etapa pasa a ser el ángulo cero de cada eje
 *     Búsqueda     barrido suave y periódico en pan y tilt, hasta que la cámara ve al objetivo
 *     Seguimiento  seguimiento por VELOCIDAD: un filtro de Kalman por eje estima la dirección y la
 *                  velocidad angular absoluta del objetivo, y un PI de velocidad hace que la
 *                  velocidad del eje (medida con su encoder) siga a la del objetivo:
 *                      ωref = ω̂obj + Kθ·zonaMuerta(θ̂obj - θeje)     referencia de velocidad
 *                      ωmed = derivada filtrada del ángulo del encoder  velocidad medida
 *                      ωcmd = ωref + Kp·(ωref - ωmed) + Ki·∫(ωref - ωmed), con rampa de aceleración
 *                  El término Kθ solo corrige la deriva para mantener al objetivo centrado.
 *
 * Módulos (cada uno con su header y sin depender de los demás):
 *     receptor_pi  recibe por UART la etapa, el error ex, ey [px] y los parámetros del control
 *     camara       convierte el error en píxeles a la dirección del objetivo respecto del gimbal
 *     Kalman       estima la posición y la velocidad angular del objetivo en un eje
 *     velocidad_eje  estima la velocidad de un eje con el ángulo de su encoder (filtro α-β)
 *     control_pi   PI de velocidad de un eje
 *     barrido      movimiento de búsqueda de un eje
 *     motor_pasos  genera los pasos de un motor con DRV8825
 *     encoder_as5600  lee el ángulo del eje de un motor
 * Este archivo los configura, crea una instancia de cada uno y los conecta en la tarea de control.
 *
 * La UART0 (USB) queda para el monitor a 115200.
 */

#include <inttypes.h>
#include <math.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "barrido.h"
#include "camara.h"
#include "control_pi.h"
#include "encoder_as5600.h"
#include "Kalman.h"
#include "motor_pasos.h"
#include "receptor_pi.h"
#include "velocidad_eje.h"

// ---------------- Configuración ----------------
#define ACTIVAR_CONTROL true  // false: solo recepción, los motores quedan sin habilitar
// Período del lazo de control [s]. La cámara manda un paquete cada 20 ms (50 FPS), pero el lazo corre
// 4 veces más rápido: el paquete se usa a lo más 5 ms después de llegar (antes esperaba hasta 20 ms),
// el PI de velocidad corrige antes con el encoder, que se lee en cada paso, y el historial para la
// latencia tiene una muestra cada 5 ms. En simulación el tiriteo sin modo quieto baja a la mitad y
// el lazo aguanta más latencia. Un paso debería tardar menos de 1 ms (sobre todo las dos lecturas
// I2C de los encoders); el monitor muestra el máximo medido y los pasos perdidos (deben ser 0).
#define TS (1.0f / 200.0f)
#define PERIODO_IMPRESION_MS 100
#define DOS_PI 6.28318531f
#define RAD_A_GRADOS (360.0f / DOS_PI)
#define GRADOS_A_RAD (DOS_PI / 360.0f)

#define ANCHO_IMG 640  // deben coincidir con interfaz.py
#define ALTO_IMG 480

static const ConfigReceptorPi CONFIG_RECEPTOR = {
    .puerto = UART_NUM_2,
    .pinRx = 16,
    .pinTx = 17,
    .baudios = 115200,
    .anchoImg = ANCHO_IMG,
    .altoImg = ALTO_IMG,
    .timeoutUs = 100 * 1000,  // ~5 frames a 50 FPS sin paquetes -> objetivo perdido
};

static const ConfigCamara CONFIG_CAMARA = {
    .ancho = ANCHO_IMG,
    .alto = ALTO_IMG,
    .fovH = 62.2f,  // Camera Module 2 con el sensor completo
    .fovV = 48.8f,
};

// El motor 1 mueve el pan y el motor 2 el tilt
static const ConfigMotorPasos CONFIG_MOTOR_PAN = {
    .pines = {.en = GPIO_NUM_23, .step = GPIO_NUM_2, .dir = GPIO_NUM_15,
              .m0 = GPIO_NUM_19, .m1 = GPIO_NUM_18, .m2 = GPIO_NUM_5},
    .micropasos = 4,
    .reduccion =4.3333f,
    .signo = -1.0f,
};

static const ConfigMotorPasos CONFIG_MOTOR_TILT = {
    .pines = {.en = GPIO_NUM_32, .step = GPIO_NUM_12, .dir = GPIO_NUM_13,
              .m0 = GPIO_NUM_26, .m1 = GPIO_NUM_27, .m2 = GPIO_NUM_14},
    .micropasos = 4,
    .reduccion = 3.5f,
    .signo = 1.0f,
};

// Un AS5600 por motor, cada uno en su bus I2C (pull-ups de 4.7 kΩ en la PCB)
static const ConfigEncoderAs5600 CONFIG_ENCODER_PAN = {
    .puerto = I2C_NUM_0,
    .sda = GPIO_NUM_21,
    .scl = GPIO_NUM_22,
    .reduccion = 4.3333f,  // la misma que la del motor del pan
    .signo = 1.0f,
};

static const ConfigEncoderAs5600 CONFIG_ENCODER_TILT = {
    .puerto = I2C_NUM_1,
    .sda = GPIO_NUM_25,
    .scl = GPIO_NUM_33,
    .reduccion = 3.5f,  // la misma que la del motor del tilt
    .signo = 1.0f,
};

// Sin mediciones el filtro de Kalman sigue prediciendo al objetivo durante este tiempo [s];
// después se olvida la estimación y los motores se detienen
#define T_PREDICCION 1.0f

// Ahora la velocidad que estima el filtro (ω̂obj) es la referencia del PI de velocidad, así que
// tiene que converger rápido a la del objetivo:
//   sigmaAceleracion: con 0.5 rad/s² el filtro suponía un objetivo casi a velocidad constante y
//     su ω̂ tardaba ~1 s en seguir un cambio de dirección. Un avión movido a mano acelera bastante
//     más: con 3 rad/s² ω̂ sigue los cambios en ~0.25 s sin dejar de filtrar el ruido de la cámara.
//     Subirlo: sigue más rápido pero ω̂ sale más ruidosa (motores más nerviosos). Bajarlo: lo contrario.
//     (Con el lazo a 20 ms se usaba 2; a 5 ms el lazo tiene más margen y 3 sigue mejor al láser.)
//   sigmaOmegaInicial: al ver al objetivo por primera vez no se sabe su velocidad; 1 rad/s (~57°/s)
//     cubre lo que se mueve a mano y deja que las primeras mediciones la fijen rápido.
static const ConfigKalman CONFIG_KALMAN_PAN = {
    .ts = TS,
    .sigmaMedicion = 0.004f,    // ~2 px de ruido en la detección (1 px ≈ 0.0019 rad)
    .sigmaAceleracion = 3.0f,
    .sigmaOmegaInicial = 1.0f,
};

static const ConfigKalman CONFIG_KALMAN_TILT = {
    .ts = TS,
    .sigmaMedicion = 0.004f,
    .sigmaAceleracion = 3.0f,
    .sigmaOmegaInicial = 1.0f,
};

// Velocidad de cada eje medida con su encoder (filtro α-β): A y B más chicos = más suave y más lento.
// A y B dependen del período: a 20 ms eran 0.4 y 0.08. A 5 ms, A = 0.1 y B = 0.01 dan una respuesta
// algo más rápida que antes; un paso de encoder (0.025° en el eje) son 5°/s entre dos lecturas,
// así que no conviene un B mayor (la velocidad medida saldría muy ruidosa).
static const ConfigVelocidadEje CONFIG_VELOCIDAD_EJE = {
    .ts = TS,
    .A = 0.1f,
    .B = 0.01f,
};

// Seguimiento por velocidad: ωref = ω̂obj + K_THETA·zonaMuerta(θ̂obj - θeje)
// K_THETA [1/s] corrige la deriva para mantener al objetivo centrado: con 6 un error de 10°
// pide 60°/s extra y el error cae a un 37 % cada 1/K_THETA ≈ 0.17 s (un desfase de 10° queda
// bajo 1° en ~0.55 s). Con 1.5 tardaba ~1.9 s. En simulación, con el lazo a 5 ms sigue estable
// mientras la latencia real de la cámara esté entre 0.03 y 0.12 s; más alto empieza a oscilar.
#define K_THETA 6.0f

// Zona muerta del error de posición [rad]: con el objetivo a menos de ~2 px del centro de la
// imagen (1 px ≈ 0.0019 rad) no se corrige la posición, solo se sigue su velocidad. Evita que la
// plataforma tiemble con el ruido de la detección cuando el objetivo está quieto y centrado.
#define ZONA_MUERTA (2.0f * 0.0019f)

// Modo quieto (por eje): con el objetivo centrado y sin moverse, la velocidad pedida al motor pasa a
// 0 y el PI se apaga, así la plataforma no tirita. Agrandar solo ZONA_MUERTA no basta: aunque el
// error de posición sea 0, la velocidad estimada del objetivo (ω̂obj, ruidosa) y el PI siguen
// moviendo los motores todo el tiempo (en simulación, el 100 % de los pasos del lazo).
// Se entra si |error| < QUIETO_ERROR_ENTRAR y |ω̂obj| < QUIETO_OMEGA_ENTRAR durante QUIETO_PASOS
// pasos seguidos; se sale si |error| > QUIETO_ERROR_SALIR o |ω̂obj| > QUIETO_OMEGA_SALIR. La
// diferencia entre entrar y salir (histéresis) evita que entre y salga con el ruido. Los drivers
// siguen habilitados: el motor queda frenado sujetando la plataforma.
#define QUIETO_ERROR_ENTRAR (3.0f * 0.0019f)   // 3 px ≈ 0.33°
#define QUIETO_ERROR_SALIR (8.0f * 0.0019f)    // 8 px ≈ 0.87°
#define QUIETO_OMEGA_ENTRAR (2.0f * GRADOS_A_RAD)  // 2°/s
#define QUIETO_OMEGA_SALIR (4.0f * GRADOS_A_RAD)   // 4°/s
#define QUIETO_PASOS ((int)(0.1f / TS + 0.5f))     // 0.1 s

// Latencia de la cámara [s]: desde que se captura la imagen hasta que su paquete llega a la ESP32
// (exposición + detección en la Raspberry + UART). La dirección del objetivo se calcula con el
// ángulo que tenía la plataforma en ese instante, no con el actual, y la estimación del Kalman se
// adelanta este tiempo para saber dónde está el objetivo ahora. Medirla en la plataforma real
// (p. ej. girándola con el objetivo quieto: con la latencia correcta θ̂obj no se mueve).
// 0.06 s queda al medio del rango probable: al menos ~35 ms (un cuadro de 20 ms + detección de
// ~10 ms + UART) y menos de ~90 ms (con más, el firmware anterior habría oscilado en el video).
// En simulación el lazo es estable si la latencia real está entre 0.03 y 0.12 s.
#define LATENCIA_CAMARA 0.060f

// Búsqueda: el pan recorre 180° (±90°) y el tilt 45° (±22.5°) alrededor del cero de cada eje.
// Los períodos son distintos para que el barrido vaya cubriendo toda la zona.
static const ConfigBarrido CONFIG_BARRIDO_PAN = {
    .amplitud = 90.0f * GRADOS_A_RAD,
    .periodo = 12.0f,
    .Kp = 2.0f,
    .tArranque = 1.0f,
    .ts = TS,
};

static const ConfigBarrido CONFIG_BARRIDO_TILT = {
    .amplitud = 22.5f * GRADOS_A_RAD,
    .periodo = 30.0f,
    .Kp = 2.0f,
    .tArranque = 1.0f,
    .ts = TS,
};

// En Búsqueda la Raspberry envía un paquete por frame: si pasa este tiempo [s] sin
// ninguno se asume que se cortó la comunicación y los motores se detienen
#define T_SIN_ENLACE 0.5f

// Al salir de Calibrar los drivers se vuelven a habilitar y cada motor se acomoda en su paso
// más cercano: se espera este tiempo [s] con los motores quietos antes de fijar el cero
#define T_ASENTAR 0.2f

// PI de velocidad. Ganancias iniciales: las reemplazan las que envía la Raspberry (se ajustan
// desde la página, campos Kp y Ki de pan y tilt). OJO: ahora Kp es adimensional y Ki [1/s];
// los valores del PI de posición anterior (Kp = 2) son demasiado altos para este lazo.
// La predicción sin objetivo la hace el filtro de Kalman (T_PREDICCION).
// aMax: aceleración máxima del eje [rad/s²]; con 15 pasa de 0 a 1 rad/s en 0.07 s (con 10, en
// 0.1 s): reacciona antes a los movimientos bruscos. Si un motor pierde pasos, bajarla.
// Kp = Ki = 0.5: con Kp = Ki = 1 (lo que tenía la página) el lazo oscila si la latencia real
// pasa de ~0.09 s; con 0.3 / 1.0 el integrador hace que el error tarde más en cerrarse.
static const ConfigControlPi CONFIG_CONTROL_PAN = {
    .Kp = 0.5f,
    .Ki = 0.5f,
    .omegaMax = 3.0f,
    .aMax = 15.0f,
    .ts = TS,
};

static const ConfigControlPi CONFIG_CONTROL_TILT = {
    .Kp = 0.5f,
    .Ki = 0.5f,
    .omegaMax = 3.0f,
    .aMax = 15.0f,
    .ts = TS,
};

// Historial de los ángulos de la plataforma, uno por paso del lazo, para saber dónde estaba
// cuando se capturó cada imagen (compensación de la latencia de la cámara)
#define LARGO_HISTORIAL 64  // 64 pasos de 5 ms = 320 ms, de sobra para la latencia (si cambia TS, ajustarlo)

// ---------------- Instancias ----------------
static ReceptorPi receptor;
static Camara camara;
static MotorPasos motorPan;
static MotorPasos motorTilt;
static EncoderAs5600 encoderPan;
static EncoderAs5600 encoderTilt;
static Kalman kalmanPan;
static Kalman kalmanTilt;
static ControlPi controlPan;
static ControlPi controlTilt;
static Barrido barridoPan;
static Barrido barridoTilt;
static VelocidadEje velocidadPan;
static VelocidadEje velocidadTilt;

// ---------------- Ángulos y velocidades ----------------
// Ángulo comandado a cada eje desde el cero [rad]: la integral de la velocidad pedida al motor
static float thetaCmdPan;
static float thetaCmdTilt;

// Última velocidad pedida a cada eje [rad/s]
static float omegaCmdPan;
static float omegaCmdTilt;

// Velocidad de cada eje medida con su encoder [rad/s] y la de referencia del PI en Seguimiento
// (las escribe la tarea de control; el monitor solo las lee)
static float omegaMedPan;
static float omegaMedTilt;
static float omegaRefPan;
static float omegaRefTilt;

// Fija la velocidad de los dos ejes [rad/s] hasta el próximo paso del lazo de control
static void moverEjes(float omegaPan, float omegaTilt)
{
    motorPasosFijarVelocidad(&motorPan, omegaPan);
    motorPasosFijarVelocidad(&motorTilt, omegaTilt);
    thetaCmdPan += omegaPan * TS;
    thetaCmdTilt += omegaTilt * TS;
    omegaCmdPan = omegaPan;
    omegaCmdTilt = omegaTilt;
}

// Historial circular de los ángulos de la plataforma (solo lo usa la tarea de control)
typedef struct {
    int64_t t_us;
    float alfa;
    float beta;
} MuestraAngulos;

static MuestraAngulos historial[LARGO_HISTORIAL];
static int historialSiguiente;  // posición donde se guarda la próxima muestra
static int historialCuenta;     // muestras guardadas (hasta LARGO_HISTORIAL)

static void historialGuardar(int64_t t_us, float alfa, float beta)
{
    historial[historialSiguiente] = (MuestraAngulos){t_us, alfa, beta};
    historialSiguiente = (historialSiguiente + 1) % LARGO_HISTORIAL;
    if (historialCuenta < LARGO_HISTORIAL) {
        historialCuenta++;
    }
}

// Ángulos que tenía la plataforma en el instante t_us: la muestra guardada más cercana.
// Si no hay ninguna, deja los valores que se le pasan (los actuales).
static void historialBuscar(int64_t t_us, float *alfa, float *beta)
{
    int64_t mejor = INT64_MAX;
    for (int i = 0; i < historialCuenta; i++) {
        int64_t d = historial[i].t_us - t_us;
        if (d < 0) {
            d = -d;
        }
        if (d < mejor) {
            mejor = d;
            *alfa = historial[i].alfa;
            *beta = historial[i].beta;
        }
    }
}

// Zona muerta: cero dentro de ±ancho, y fuera de ella el valor menos el ancho (sin salto en el borde)
// Estado del modo quieto de un eje
typedef struct {
    bool quieto;
    int cuenta;  // pasos seguidos cumpliendo las condiciones para entrar
} ModoQuieto;

static ModoQuieto quietoPan;
static ModoQuieto quietoTilt;

// Actualiza el modo quieto con el error de posición (sin zona muerta) y la velocidad estimada del
// objetivo. Devuelve true si el eje debe quedar quieto en este paso.
static bool modoQuietoPaso(ModoQuieto *q, float error, float omegaObj)
{
    if (q->quieto) {
        if (fabsf(error) > QUIETO_ERROR_SALIR || fabsf(omegaObj) > QUIETO_OMEGA_SALIR) {
            q->quieto = false;
            q->cuenta = 0;
        }
    } else if (fabsf(error) < QUIETO_ERROR_ENTRAR && fabsf(omegaObj) < QUIETO_OMEGA_ENTRAR) {
        if (++q->cuenta >= QUIETO_PASOS) {
            q->quieto = true;
        }
    } else {
        q->cuenta = 0;
    }
    return q->quieto;
}

static float zonaMuerta(float x, float ancho)
{
    if (x > ancho) {
        return x - ancho;
    }
    if (x < -ancho) {
        return x + ancho;
    }
    return 0.0f;
}

// Ángulo actual de un eje de la plataforma [rad]: el que mide el encoder o, si el sensor
// no está, el comandado. El cero (α = β = 0) es la posición de arranque o la que se dejó
// a mano en la etapa Calibrar.
static float anguloEje(EncoderAs5600 *enc, float thetaCmd)
{
    float angulo;
    if (encoderAs5600Leer(enc, &angulo)) {
        return angulo;
    }
    return thetaCmd;
}

// Tiempo que toma camaraDireccionObjetivo [µs], acumulado entre impresiones del monitor.
// Si una interrupción u otra tarea corta el cálculo, esa muestra sale más larga (se nota en el máximo).
static portMUX_TYPE muxTiempoCalculo = portMUX_INITIALIZER_UNLOCKED;
static uint32_t tiempoCalculoSuma;
static uint32_t tiempoCalculoMax;
static uint32_t tiempoCalculoN;

// Pan y tilt a los que está el objetivo respecto del gimbal, con la plataforma en (alfa, beta)
static void direccionObjetivo(const ErrorObjetivo *medicion, float alfa, float beta, float *alfaObj, float *betaObj)
{
    int64_t t0 = esp_timer_get_time();
    camaraDireccionObjetivo(&camara, medicion->ex, medicion->ey, alfa, beta, alfaObj, betaObj);
    uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);

    taskENTER_CRITICAL(&muxTiempoCalculo);
    tiempoCalculoSuma += dt;
    tiempoCalculoN++;
    if (dt > tiempoCalculoMax) {
        tiempoCalculoMax = dt;
    }
    taskEXIT_CRITICAL(&muxTiempoCalculo);
}

// ---------------- Lazo de control ----------------
static const char *TAG = "control";
static TaskHandle_t tareaControlHandle;

// Duración máxima de un paso del lazo [µs] desde la impresión anterior (debe quedar bien bajo TS)
// y pasos que se perdieron por durar más que TS desde el arranque (debe quedar en 0)
static uint32_t tiempoLazoMax;
static uint32_t pasosPerdidos;

// Aplica al PI los parámetros que envía la Raspberry y devuelve la velocidad máxima vigente [rad/s].
// Mientras no llegue ninguno valen los de CONFIG_CONTROL_PAN y CONFIG_CONTROL_TILT.
static float aplicarParametros(void)
{
    static ParametrosControl aplicados;
    static bool hayAplicados = false;

    ParametrosControl p;
    if (receptorPiParametros(&receptor, &p)) {
        bool cambio = !hayAplicados || p.omegaMax != aplicados.omegaMax ||
                      p.kpPan != aplicados.kpPan || p.kiPan != aplicados.kiPan ||
                      p.kpTilt != aplicados.kpTilt || p.kiTilt != aplicados.kiTilt;
        if (cambio) {
            controlPiAjustar(&controlPan, p.kpPan, p.kiPan, p.omegaMax);
            controlPiAjustar(&controlTilt, p.kpTilt, p.kiTilt, p.omegaMax);
            aplicados = p;
            hayAplicados = true;
            ESP_LOGI(TAG, "Parametros: omegaMax %.3f rad/s | pan Kp %.3f Ki %.3f | tilt Kp %.3f Ki %.3f",
                     p.omegaMax, p.kpPan, p.kiPan, p.kpTilt, p.kiTilt);
        }
    }

    return controlPan.config.omegaMax;
}

// Seguimiento por velocidad: el filtro de Kalman estima la dirección y la velocidad absoluta del
// objetivo, y el PI de velocidad hace que la velocidad de cada eje siga a la del objetivo
static void pasoSeguimiento(bool entrando, const ErrorObjetivo *medicion, bool visible, float alfa, float beta)
{
    static int64_t tMedicionUsada = -1;  // t_us del último paquete que se le entregó al filtro
    static float tSinMedicion = 0.0f;    // tiempo desde ese paquete [s]

    if (entrando) {
        kalmanReiniciar(&kalmanPan);
        kalmanReiniciar(&kalmanTilt);
        // La rampa parte de la velocidad que traen los ejes (la del barrido), sin saltos
        controlPiReiniciar(&controlPan, omegaCmdPan);
        controlPiReiniciar(&controlTilt, omegaCmdTilt);
        tSinMedicion = 0.0f;
        quietoPan = (ModoQuieto){0};
        quietoTilt = (ModoQuieto){0};
    }

    // El receptor entrega el último paquete mientras no caduque: al filtro solo se le
    // pasa una vez, cuando es nuevo
    bool nueva = visible && medicion->t_us != tMedicionUsada;

    float alfaObj = 0.0f;
    float betaObj = 0.0f;
    if (nueva) {
        // Compensación de la latencia: la imagen se capturó LATENCIA_CAMARA antes de que llegara
        // su paquete, así que la dirección del objetivo se calcula con los ángulos que tenía la
        // plataforma en ese momento (si se usaran los actuales, el giro de la plataforma durante
        // la latencia se confundiría con movimiento del objetivo)
        float alfaCaptura = alfa;
        float betaCaptura = beta;
        historialBuscar(medicion->t_us - (int64_t)(LATENCIA_CAMARA * 1e6f), &alfaCaptura, &betaCaptura);
        direccionObjetivo(medicion, alfaCaptura, betaCaptura, &alfaObj, &betaObj);
        tMedicionUsada = medicion->t_us;
        tSinMedicion = 0.0f;
    } else {
        tSinMedicion += TS;
    }

    // Tras mucho tiempo sin ver al objetivo no hay nada que estimar
    if (tSinMedicion > T_PREDICCION) {
        kalmanReiniciar(&kalmanPan);
        kalmanReiniciar(&kalmanTilt);
    }

    // Con medición nueva el filtro corrige; sin ella predice con la última velocidad estimada.
    // Como las mediciones llegan con LATENCIA_CAMARA de atraso, la estimación también: se
    // adelanta ese tiempo con la velocidad estimada para saber dónde está el objetivo ahora.
    float alfaEst = kalmanPaso(&kalmanPan, alfaObj, nueva) + LATENCIA_CAMARA * kalmanPan.omega;
    float betaEst = kalmanPaso(&kalmanTilt, betaObj, nueva) + LATENCIA_CAMARA * kalmanTilt.omega;
    bool estimado = kalmanPan.iniciado;

    // Error de posición de cada eje (objetivo estimado - plataforma), con zona muerta. El pan de
    // la plataforma acumula vueltas, así que se toma el camino más corto. Solo sirve para centrar.
    float ePanBruto = estimado ? remainderf(alfaEst - alfa, DOS_PI) : 0.0f;
    float eTiltBruto = estimado ? betaEst - beta : 0.0f;
    float ePan = zonaMuerta(ePanBruto, ZONA_MUERTA);
    float eTilt = zonaMuerta(eTiltBruto, ZONA_MUERTA);

    // Modo quieto: objetivo centrado y sin moverse -> ese eje se frena y no tirita
    bool quietoP = estimado && modoQuietoPaso(&quietoPan, ePanBruto, kalmanPan.omega);
    bool quietoT = estimado && modoQuietoPaso(&quietoTilt, eTiltBruto, kalmanTilt.omega);

    // Referencia de VELOCIDAD de cada eje: la velocidad absoluta del objetivo (feedforward)
    // más la corrección de centrado
    omegaRefPan = estimado ? kalmanPan.omega + K_THETA * ePan : 0.0f;
    omegaRefTilt = estimado ? kalmanTilt.omega + K_THETA * eTilt : 0.0f;

    // PI de velocidad: compara la referencia con la velocidad medida por el encoder. Un eje en modo
    // quieto se trata como sin objetivo: frena con la rampa hasta 0 y se borra el integrador.
    moverEjes(controlPiPaso(&controlPan, omegaRefPan, omegaMedPan, estimado && !quietoP),
              controlPiPaso(&controlTilt, omegaRefTilt, omegaMedTilt, estimado && !quietoT));
}

// Calibrar: los motores quedan liberados para acomodar la plataforma a mano, y la posición en
// que queda al salir de la etapa pasa a ser el cero (α = β = 0). Se llama en todos los pasos
// del lazo; devuelve true mientras la calibración no termina (el resto del control no corre).
static bool pasoCalibrar(EtapaPrograma etapa)
{
    static bool liberados = false;
    static int pasosAsentar = 0;  // pasos del lazo que faltan para fijar el cero

    if (etapa == ETAPA_CALIBRAR) {
        if (!liberados) {
            motorPasosHabilitar(&motorPan, false);
            motorPasosHabilitar(&motorTilt, false);
            liberados = true;
            ESP_LOGI(TAG, "Calibrar: motores liberados, acomodar la plataforma a mano");
        }
        return true;
    }

    if (liberados) {  // se salió de Calibrar: los motores vuelven a sujetar la plataforma
        motorPasosHabilitar(&motorPan, true);
        motorPasosHabilitar(&motorTilt, true);
        liberados = false;
        pasosAsentar = (int)(T_ASENTAR / TS);
    }

    if (pasosAsentar > 0) {
        moverEjes(0.0f, 0.0f);
        pasosAsentar--;
        if (pasosAsentar == 0) {
            encoderAs5600FijarCero(&encoderPan);
            encoderAs5600FijarCero(&encoderTilt);
            thetaCmdPan = 0.0f;
            thetaCmdTilt = 0.0f;
            ESP_LOGI(TAG, "Calibrar: esta posicion es el angulo cero de pan y tilt");
        }
        return true;
    }

    return false;
}

// Búsqueda: barrido suave y periódico de los dos ejes, partiendo desde donde está la plataforma
static void pasoBusqueda(bool entrando, float alfa, float beta, float omegaMax)
{
    if (entrando) {
        barridoReiniciar(&barridoPan, alfa);
        barridoReiniciar(&barridoTilt, beta);
    }

    moverEjes(barridoPaso(&barridoPan, alfa, omegaMax), barridoPaso(&barridoTilt, beta, omegaMax));
}

static void tareaControl(void *arg)
{
    EtapaPrograma etapaAnterior = ETAPA_DETENIDO;

    int64_t tDespierta = -1;  // cuándo empezó el paso anterior

    while (true) {
        // Duración del paso anterior: desde que despertó hasta volver aquí
        if (tDespierta >= 0) {
            uint32_t duracion = (uint32_t)(esp_timer_get_time() - tDespierta);
            taskENTER_CRITICAL(&muxTiempoCalculo);
            if (duracion > tiempoLazoMax) {
                tiempoLazoMax = duracion;
            }
            taskEXIT_CRITICAL(&muxTiempoCalculo);
        }

        // La despierta el temporizador cada TS. Si devuelve más de 1, el paso anterior duró más que
        // TS y se perdieron pasos.
        uint32_t avisos = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        tDespierta = esp_timer_get_time();
        if (avisos > 1) {
            taskENTER_CRITICAL(&muxTiempoCalculo);
            pasosPerdidos += avisos - 1;
            taskEXIT_CRITICAL(&muxTiempoCalculo);
        }

        // Los encoders se leen aquí, en cada paso, para que el ángulo sea el de este instante.
        // También en Calibrar: con la plataforma movida a mano hay que seguir contando las vueltas.
        encoderAs5600Actualizar(&encoderPan);
        encoderAs5600Actualizar(&encoderTilt);

        ErrorObjetivo medicion;
        bool visible = receptorPiLeer(&receptor, &medicion);
        EtapaPrograma etapa = receptorPiEtapa(&receptor);
        float omegaMax = aplicarParametros();

        // En Búsqueda llega un paquete por frame: sin paquetes recientes se cortó la comunicación.
        // (En Seguimiento no se puede saber así, pero ahí los motores paran solos tras T_PREDICCION.)
        if (etapa == ETAPA_BUSQUEDA && (esp_timer_get_time() - medicion.t_us) > (int64_t)(T_SIN_ENLACE * 1e6f)) {
            etapa = ETAPA_DETENIDO;
        }

        // Calibrar (y el momento en que se fija el cero al salir): el resto del control espera.
        // Los ángulos cambian de cero, así que se olvidan las velocidades medidas y el historial.
        if (pasoCalibrar(etapa)) {
            etapaAnterior = ETAPA_CALIBRAR;
            velocidadEjeReiniciar(&velocidadPan);
            velocidadEjeReiniciar(&velocidadTilt);
            historialCuenta = 0;
            historialSiguiente = 0;  // las muestras nuevas van desde el inicio: no se mezclan con las del cero anterior
            continue;
        }

        float alfa = anguloEje(&encoderPan, thetaCmdPan);
        float beta = anguloEje(&encoderTilt, thetaCmdTilt);
        bool entrando = etapa != etapaAnterior;
        etapaAnterior = etapa;

        // Velocidad de cada eje medida con su encoder, y los ángulos de este instante para la
        // compensación de latencia. Se actualizan en todas las etapas para que estén al día al
        // entrar a Seguimiento.
        omegaMedPan = velocidadEjePaso(&velocidadPan, alfa);
        omegaMedTilt = velocidadEjePaso(&velocidadTilt, beta);
        historialGuardar(esp_timer_get_time(), alfa, beta);

        // Lo que hace el control depende de la etapa en que está la interfaz
        switch (etapa) {

            case ETAPA_BUSQUEDA:
                pasoBusqueda(entrando, alfa, beta, omegaMax);
                break;

            case ETAPA_SEGUIMIENTO:
                pasoSeguimiento(entrando, &medicion, visible, alfa, beta);
                break;

            case ETAPA_DETENIDO:
            default:
                moverEjes(0.0f, 0.0f);
                break;
        }
    }
}

static void despertarControl(void *arg)
{
    xTaskNotifyGive(tareaControlHandle);
}

// Crea la tarea de control y el temporizador que la despierta cada TS
static void iniciarLazoControl(void)
{
    xTaskCreate(tareaControl, "control", 4096, NULL, 8, &tareaControlHandle);

    esp_timer_handle_t timer;
    esp_timer_create_args_t args = {
        .callback = despertarControl,
        .name = "control",
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, (uint64_t)(TS * 1e6f)));
}

// ---------------- Monitor ----------------
// Ángulo del encoder en grados, o "--" si el sensor no respondió al iniciar
static void textoEncoder(EncoderAs5600 *enc, char *texto, size_t largo)
{
    float angulo;
    if (encoderAs5600Leer(enc, &angulo)) {
        snprintf(texto, largo, "%.1f°", angulo * RAD_A_GRADOS);
    } else {
        snprintf(texto, largo, "--");
    }
}

// ---------------- Programa ----------------
void app_main(void)
{
    receptorPiIniciar(&receptor, &CONFIG_RECEPTOR);
    camaraIniciar(&camara, &CONFIG_CAMARA);
    encoderAs5600Iniciar(&encoderPan, &CONFIG_ENCODER_PAN);
    encoderAs5600Iniciar(&encoderTilt, &CONFIG_ENCODER_TILT);

    if (ACTIVAR_CONTROL) {
        motorPasosIniciar(&motorPan, &CONFIG_MOTOR_PAN);
        motorPasosIniciar(&motorTilt, &CONFIG_MOTOR_TILT);
        controlPiIniciar(&controlPan, &CONFIG_CONTROL_PAN);
        controlPiIniciar(&controlTilt, &CONFIG_CONTROL_TILT);
        kalmanIniciar(&kalmanPan, &CONFIG_KALMAN_PAN);
        kalmanIniciar(&kalmanTilt, &CONFIG_KALMAN_TILT);
        velocidadEjeIniciar(&velocidadPan, &CONFIG_VELOCIDAD_EJE);
        velocidadEjeIniciar(&velocidadTilt, &CONFIG_VELOCIDAD_EJE);
        barridoIniciar(&barridoPan, &CONFIG_BARRIDO_PAN);
        barridoIniciar(&barridoTilt, &CONFIG_BARRIDO_TILT);
        iniciarLazoControl();
    }

    // Impresión de depuración a 10 Hz
    uint32_t paquetesAntes = 0;
    int64_t tAntes = esp_timer_get_time();

    while (true) {

        vTaskDelay(pdMS_TO_TICKS(PERIODO_IMPRESION_MS));

        ErrorObjetivo e;
        bool visible = receptorPiLeer(&receptor, &e);

        uint32_t ok, descartados;
        receptorPiEstadisticas(&receptor, &ok, &descartados);

        int64_t ahora = esp_timer_get_time();
        float tasa = (ok - paquetesAntes) * 1e6f / (ahora - tAntes);
        paquetesAntes = ok;
        tAntes = ahora;

        static const char *const NOMBRES_ETAPA[] = {"?", "Detenido", "Calibrar", "Busqueda", "Seguimiento"};
        printf("%s | ", NOMBRES_ETAPA[receptorPiEtapa(&receptor)]);

        if (visible) {
            float alfaObj, betaObj;
            direccionObjetivo(&e, anguloEje(&encoderPan, thetaCmdPan), anguloEje(&encoderTilt, thetaCmdTilt),
                              &alfaObj, &betaObj);
            printf("ex: %d px | ey: %d px | objetivo: pan %.1f° tilt %.1f°", e.ex, e.ey,
                   alfaObj * RAD_A_GRADOS, betaObj * RAD_A_GRADOS);
        } else {
            printf("Sin objetivo");
        }

        // Estimación del filtro de Kalman (solo en Seguimiento y con el control activo): posición y velocidad
        if (receptorPiEtapa(&receptor) == ETAPA_SEGUIMIENTO && kalmanPan.iniciado) {
            printf(" | kalman: pan %.1f° (%.1f°/s) tilt %.1f° (%.1f°/s)",
                   kalmanPan.theta * RAD_A_GRADOS, kalmanPan.omega * RAD_A_GRADOS,
                   kalmanTilt.theta * RAD_A_GRADOS, kalmanTilt.omega * RAD_A_GRADOS);
            // Lazo de velocidad: referencia, medida por el encoder y comandada al motor [°/s]
            printf(" | vel pan: ref %.1f med %.1f cmd %.1f | vel tilt: ref %.1f med %.1f cmd %.1f °/s",
                   omegaRefPan * RAD_A_GRADOS, omegaMedPan * RAD_A_GRADOS, omegaCmdPan * RAD_A_GRADOS,
                   omegaRefTilt * RAD_A_GRADOS, omegaMedTilt * RAD_A_GRADOS, omegaCmdTilt * RAD_A_GRADOS);
            printf(" | quieto: pan %s tilt %s", quietoPan.quieto ? "SI" : "no", quietoTilt.quieto ? "SI" : "no");
        }
        printf(" | %.1f Hz | descartados: %" PRIu32, tasa, descartados);

        // Tiempo de camaraDireccionObjetivo desde la impresión anterior (solo se calcula con objetivo)
        taskENTER_CRITICAL(&muxTiempoCalculo);
        uint32_t suma = tiempoCalculoSuma, maximo = tiempoCalculoMax, n = tiempoCalculoN;
        tiempoCalculoSuma = 0;
        tiempoCalculoMax = 0;
        tiempoCalculoN = 0;
        taskEXIT_CRITICAL(&muxTiempoCalculo);

        if (n > 0) {
            printf(" | calculo: prom %.1f us max %" PRIu32 " us (n=%" PRIu32 ")", (float)suma / n, maximo, n);
        }
        taskENTER_CRITICAL(&muxTiempoCalculo);
        uint32_t lazoMax = tiempoLazoMax, perdidos = pasosPerdidos;
        tiempoLazoMax = 0;
        taskEXIT_CRITICAL(&muxTiempoCalculo);
        printf(" | paso del lazo: max %" PRIu32 " us de %d, perdidos %" PRIu32, lazoMax, (int)(TS * 1e6f + 0.5f), perdidos);

        // Ángulo comandado por el control y medido por el encoder: si se separan, el motor perdió pasos
        char encPan[16], encTilt[16];
        textoEncoder(&encoderPan, encPan, sizeof(encPan));
        textoEncoder(&encoderTilt, encTilt, sizeof(encTilt));
        uint32_t erroresI2c = encoderAs5600Errores(&encoderPan) + encoderAs5600Errores(&encoderTilt);

        printf(" | pan: cmd %.1f° enc %s | tilt: cmd %.1f° enc %s | errores I2C: %" PRIu32 "\n",
               thetaCmdPan * RAD_A_GRADOS, encPan, thetaCmdTilt * RAD_A_GRADOS, encTilt, erroresI2c);
    }
}
