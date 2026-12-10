#!/usr/bin/env python3
"""
Interfaz de seguimiento - Raspberry Pi 4 + Camera Module 2
Dashboard web con:
    1. Video en tiempo real con el objetivo detectado
    2. Error de posición del objetivo respecto al centro de la imagen (px y grados)
    3. Definición (resolución) de la imagen que se está recibiendo
    4. FPS del video

Instalación (Raspberry Pi OS Bookworm):
    sudo apt install -y python3-picamera2 python3-opencv python3-flask python3-serial

    5. Botones para cambiar la etapa del programa (Detenido, Calibrar, Búsqueda)

Etapas (la lógica de control la hace la ESP; aquí solo se le informa la etapa):
    1. Detenido     \
    2. Calibrar      > se eligen con los botones de la página
    3. Búsqueda     /
    4. Seguimiento  -> automática: desde Búsqueda, al detectar el objetivo por primera vez
El objetivo a seguir (la figura triangular o el círculo de un láser rojo) y los parámetros
de detección solo se pueden cambiar en la etapa Calibrar.

Instalación de la UART:
    sudo raspi-config -> Interface Options -> Serial Port
Paquete de error, 6 bytes: 0xAA | etapa (0x01..0x04) | ex (int16) | ey (int16), little-endian, en [px].
Paquete de parámetros del control, 13 bytes: 0xAA | 0x10 | 5 valores uint16 en milésimas | suma.
"""

import json
import re
import struct
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import serial
from flask import Flask, Response, jsonify, request

# ---------------- Parámetros ----------------
ANCHO, ALTO = 640, 480
FPS_CAMARA = 50
JPEG_CALIDAD = 40
# El video del dashboard se dibuja y codifica en un hilo aparte, a lo más a este ritmo, para
# que no le quite tiempo a la detección (que va al ritmo de la cámara).
VIDEO_FPS_MAX = 25
PUERTO = 5000


# (1640, 1232) = campo de visión completo con binning 2x2 (hasta 81 FPS).
MODO_SENSOR = (1640, 1232)

#FOV
FOV_H, FOV_V = 62.2, 48.8

# Color del objetivo. En OpenCV el tono (H) va de 0 a 179 y el rojo está en ambos extremos:
# se acepta desde TONO_ROJO_MIN hasta 179 y desde 0 hasta TONO_MAX.
# El tono es lo que separa al rojo de la piel: con esta cámara el rojo queda entre 175 y 2,
# y la cara y las manos entre 8 y 18 con una saturación parecida a la del rojo. Por eso
# TONO_MAX es bajo: si sube de ~7 empieza a entrar la piel.
# El brillo mínimo es bajo a propósito: a contraluz el objetivo se ve oscuro, pero conserva
# su tono y su saturación.
TONO_ROJO_MIN = 168
TONO_MAX = 5        # tono máximo que cuenta como rojo (0 a 15)
# La saturación separa al avión de los labios, que tienen su mismo tono: en la cámara el avión
# mide ~200 y los labios y la piel más rojiza no pasan de ~157.
SAT_MIN = 160       # saturación mínima (0 a 255): descarta grises, blancos, labios y piel
# En el borde del objetivo el color se mezcla con el fondo y la saturación baja. Para no
# recortarlo (importa cuando se ve chico), una mancha puede incluir píxeles hasta SAT_BORDE
# por debajo de SAT_MIN, siempre que al menos NUCLEO_FRAC de ella sí llegue a SAT_MIN.
SAT_BORDE = 50
NUCLEO_FRAC = 0.25
BRILLO_MIN = 40     # brillo mínimo (0 a 255): descarta lo casi negro, donde el tono es puro ruido

# Compensación de exposición de la cámara [EV]: positiva aclara la imagen. Sirve cuando el
# objetivo está a contraluz y queda tan oscuro que ya no se distingue su color.
EXPOSICION_EV = 0.0

VER_MASCARA = False  # pinta en el video los píxeles que cuentan como rojo, para calibrar

# Objetivo aproximado como triángulo isósceles: base 81.66 mm, altura 100 mm
TRI_BASE_MM = 81.66
TRI_ALTURA_MM = 100.0
PROPORCION = TRI_BASE_MM / TRI_ALTURA_MM  # base/altura esperada (≈ 0.82)
# ±25 %: con el avión real la proporción medida va de 0.77 a 1.0 según el tamaño y el giro
PROPORCION_TOL = 0.25   # desviación relativa aceptada en base/altura
ISOSCELES_TOL = 0.25    # diferencia relativa aceptada entre los dos lados largos
# El objetivo es la silueta de un avión: tiene entrantes entre las alas y el fuselaje, así que
# llena solo una parte del triángulo que la encierra. Por eso el relleno mínimo es bajo y no
# se exige que la forma sea convexa. Subirlo descarta más formas, pero también al avión.
RELLENO_MIN = 0.40      # área del contorno / área del triángulo que lo encierra
# El avión ocupa cerca de la mitad del rectángulo que lo encierra (0.51 a 0.54 medido); un
# óvalo (labios, una cara) ocupa 0.79 y un rectángulo 1.0
OCUPACION_MAX = 0.70    # área del contorno / área del rectángulo que lo encierra

AREA_MIN = 80         # px^2; con menos píxeles la forma no es confiable

# Objetivo alternativo: el círculo que produce un láser rojo.
# El centro del punto suele saturar el sensor y verse casi blanco
NUCLEO_BAJO = np.array([0, 0, 230])
NUCLEO_ALTO = np.array([179, 80, 255])
AREA_MIN_LASER = 1       # px^2, descarta ruido
CIRCULARIDAD_MIN = 0.6   # 1.0 = círculo perfecto

# Seguimiento por silueta: a contraluz el color puede perderse aunque el objetivo siga ahí,
# visto como una mancha más oscura que su entorno. Mientras se sigue un objetivo (nunca para
# encontrarlo por primera vez), si en un cuadro no aparece por color se busca una mancha
# oscura de la misma forma cerca de su última posición. Solo para el avión y la figura.
SILUETA_ACTIVA = True
SILUETA_CONTRASTE = 50   # cuánto más oscura que el promedio de su entorno debe ser (0 a 255)
SILUETA_ENTORNO = 41     # px; lado de la ventana con que se promedia el entorno
SILUETA_MAX_S = 2.0      # s; tiempo máximo siguiendo solo por forma sin ver el color
# Mientras se lo ve por color se mide también su silueta (cada SILUETA_REF_S), que suele ser más
# grande que la mancha de color: sin color, la silueta debe tener un área entre 1/RAZON y RAZON
# veces esa referencia y estar cerca, a menos de SILUETA_PUERTA veces su tamaño (√área)
SILUETA_REF_S = 0.2
SILUETA_AREA_RAZON = 2.0
SILUETA_PUERTA = 3.0
SILUETA_PUERTA_MIN = 20  # px

# Continuidad entre cuadros: evita saltar a otra cosa y las detecciones de un solo cuadro
FRAMES_CONFIRMAR = 3    # cuadros seguidos en que debe verse un objetivo nuevo antes de aceptarlo
MEMORIA_S = 0.3         # s; si el objetivo desaparece, durante este tiempo no se acepta otro lejos de él
PUERTA_BASE = 0.10      # distancia máxima entre cuadros, en anchos de imagen...
PUERTA_POR_S = 3.0      # ...más lo que puede moverse por segundo, también en anchos de imagen

# Objetivo desconocido: una figura de un color cualquiera, con forma de círculo, triángulo o
# cuadrado. Se elige en Calibrar (el color también se puede tomar tocando el objeto en el video).
# Una mancha del color vale si cubre al menos FIGURA_COBERTURA_MIN de la figura más chica de
# esa forma que la encierra. Eso mismo separa las formas: un círculo cubre 0.79 del cuadrado
# que lo encierra y 0.60 del triángulo, un cuadrado 0.64 del círculo y 0.50 del triángulo, y
# un triángulo 0.41 del círculo y 0.50 del rectángulo.
FORMAS = ("circulo", "triangulo", "cuadrado", "cualquiera")
FIGURA_FORMA = "circulo"
# Forma "cualquiera" (rostro, botella...): no se exige una figura geométrica. Al tocar el objeto
# se aprende su apariencia (MODELO): histograma de color (tono, saturación y brillo), área y
# proporción lado corto/lado largo. Cada mancha sobre el fondo se compara con él:
#   - "cobertura" = parecido de tamaño y proporción (pesa como la forma en el puntaje),
#   - "similitud_color" = parecido del histograma.
# Mientras se lo sigue con buen parecido, el modelo se actualiza de a poco (giros, luz).
# Objeto con luz roja intermitente (~2 Hz: ~0,25 s encendida y ~0,25 s apagada). Apagado se ve
# como la figura (p. ej. el triángulo); encendido, como una mancha roja brillante, a veces con el
# centro saturado a blanco. Se aceptan ambos en el mismo lugar: la puerta del seguidor los une.
LUZ_ROJA = False           # el objeto emite una luz roja intermitente
LUZ_SAT_MIN = 90           # saturación mínima del halo rojo de la luz (0 a 255)
LUZ_BRILLO_MIN = 150       # brillo mínimo de la luz (0 a 255): es más brillante que una pieza roja
LUZ_AREA_MIN = 6           # px²
LUZ_MEMORIA_S = 0.6        # s; se lo espera más que MEMORIA_S: más que una fase del parpadeo
LUZ_EXIGIR = True          # un objetivo nuevo solo se acepta si se vio su luz encendida
LUZ_VENTANA_S = 2.0        # s; ventana donde se mide la frecuencia del parpadeo
LUZ_CONTINUA_MAX_S = 0.6   # s; una luz roja vista más tiempo seguido no parpadea: no es el objeto
                           # (una pieza roja, algo rojo en la sala). A 2 Hz la luz dura ~0,25 s.

APARIENCIA_MIN = 0.35      # parecido mínimo del histograma para ser candidato (0 a 1)
APARIENCIA_PUNTAJE_MIN = 0.45  # y mínimo del promedio de parecido de tamaño y de histograma
TAMANO_RAZON_MAX = 2.5     # el área puede cambiar hasta este factor respecto del modelo
APARIENCIA_ADAPTA = 0.05   # cuánto se acerca el modelo a lo visto en cada cuadro seguido
APARIENCIA_BINS = (12, 4, 4)  # divisiones del histograma en tono, saturación y brillo
ARCHIVO_MODELO = Path(__file__).with_name("modelo_apariencia.json")
# Plantilla: la imagen del objeto seleccionado. Con forma "cualquiera" el objeto se busca
# comparando esa imagen con el video (correlación normalizada, en gris). Sirve aunque el objeto
# esté pegado a otra cosa (una cara al cuerpo), donde separarlo del fondo blanco no basta.
#   - Se busca cerca de la posición predicha (última posición + velocidad · tiempo sin verlo):
#     si algo lo tapa se lo sigue esperando PLANTILLA_MEMORIA_S por donde debería ir.
#   - Si la imagen entera no coincide, se compara por partes (grilla de 3 x 3): cada parte que
#     coincide vota por el centro; con PARTES_MIN votos de acuerdo vale (tapado en parte).
#   - La plantilla se actualiza de a poco solo cuando se lo ve entero y muy parecido; se guarda
#     también la original y se compara con ambas, para que no se aleje del objeto real.
#   - El costo depende de la zona de búsqueda, no del objeto: la zona se reduce a lo más
#     PLANTILLA_ZONA_PX píxeles y luego se afina la posición en un recorte a resolución completa.
#   - Perdido, se lo busca en toda la imagen uno de cada PLANTILLA_GLOBAL_CADA cuadros, con un
#     umbral más exigente y confirmando el color.
ARCHIVO_PLANTILLA = Path(__file__).with_name("plantilla.png")
PLANTILLA = None           # {"gris", "gris_original", "color", "escala", "id"}
PLANTILLA_MIN = 0.55       # parecido mínimo (correlación, -1 a 1) mientras se lo sigue cuadro a cuadro
PLANTILLA_REAPARECE = 0.65 # para aceptarlo cerca de la predicción tras no verlo (> 0,1 s)
PLANTILLA_ADQUIRIR = 0.8   # para encontrarlo en toda la imagen: no tomar otra cosa parecida
PLANTILLA_COLOR_MIN = 0.6  # parecido mínimo de colores (histograma) al encontrarlo en toda la imagen
PLANTILLA_MEMORIA_S = 1.5  # s; cuánto se lo espera tapado, buscándolo donde debería ir
PLANTILLA_RADIO = (0.06, 0.5, 0.35)  # radio de búsqueda: base + crecimiento por s, máximo (anchos)
PLANTILLA_ZONA_PX = 160 * 120  # píxeles máximos de la zona donde se busca (define el costo)
PLANTILLA_LADO = 28        # px; no hace falta que el lado corto de la plantilla mida más que esto
PLANTILLA_LADO_MIN = 8     # px; ni menos que esto (se baja menos la resolución)
PLANTILLA_GLOBAL_CADA = 3  # perdido, se busca en toda la imagen uno de cada estos cuadros
PLANTILLA_ESCALAS = (0.9, 1.0, 1.1)  # se prueba también un poco más chico y más grande (distancia)
PLANTILLA_ADAPTA = 0.05    # cuánto se acerca la plantilla a lo visto cuando se parece mucho
PARTE_MIN = 0.6            # parecido mínimo de una parte de la grilla para votar
PARTES_MIN = 3             # votos de acuerdo (de 9) para aceptar una posición tapada en parte
MODELO = None              # {"hist": array, "area": px², "razon": 0..1} o None si no se ha tocado
FIGURA_COLOR = "#1e64dc"     # color del objeto, en hexadecimal RGB
FIGURA_TONO_TOL = 10         # diferencia de tono aceptada (el tono de OpenCV va de 0 a 179)
FIGURA_SAT_MIN = 80          # saturación mínima de los píxeles del objeto (0 a 255)
FIGURA_COBERTURA_MIN = 0.85  # parte de la figura envolvente que debe tener el color
FIGURA_AREA_MIN = 350        # px^2; más chica, la forma no se distingue (círculo de 20 px ≈ 314)
CUADRADO_TOL = 0.25          # el cuadrado acepta lado corto / lado largo desde 1 - CUADRADO_TOL
# Bajo esta saturación el color elegido no tiene tono (blanco, gris o negro): entonces se
# aceptan los píxeles poco saturados con un brillo parecido al suyo
GRIS_SAT_MAX = 50
GRIS_BRILLO_TOL = 50

# Fondo blanco: el objeto desconocido se presenta sobre un fondo blanco, así que se lo separa
# como "lo que no es blanco" en vez de buscar un color. Es fondo lo poco saturado y con un brillo
# cercano al del blanco del propio cuadro (se mide en cada cuadro: la cámara se mueve y la luz
# cambia). Una mancha solo es candidata si está rodeada de blanco: así se descarta lo que queda
# fuera del fondo (bordes, la sala, personas). A ~2 m, 10 cm del objeto son ~26 px.
FONDO_BLANCO = True        # en el modo figura, separar los objetos del fondo blanco
FONDO_SAT_MAX = 50         # saturación máxima del fondo (0 a 255)
FONDO_BRILLO_TOL = 40      # cuánto más oscuro que el blanco de su alrededor puede ser el fondo
FONDO_BRILLO_REL = 0.5     # y nunca menos que esta fracción del blanco del cuadro (la sala no es fondo)
FONDO_VENTANA = 64         # px; alrededor donde se mide el blanco local (mayor que el objeto)
FONDO_RODEADO_MIN = 0.75   # parte mínima del entorno de la mancha que debe ser fondo blanco
FONDO_PERCENTIL = 90       # percentil del brillo de los píxeles poco saturados que se toma como blanco
FONDO_FRAC_MIN = 0.05      # si menos de esta parte del cuadro es poco saturada, no hay fondo blanco a la vista

# Al pasar a Seguimiento se fijan la exposición, la ganancia y el balance de blancos que tenía la
# cámara: el fondo blanco engaña a la exposición automática y un destello rojo la haría cambiar
# en cada parpadeo. Se liberan al salir de Seguimiento.
FIJAR_EXPOSICION = True

# Selección del objeto tocándolo en el video (etapa Calibrar): alrededor del punto tocado se
# rellena la zona de color parecido (en Lab, con tolerancias de la más estricta a la más amplia,
# mientras no se escape al fondo), se clasifica su forma y se toma su color. El seguidor parte
# desde esa posición, sin esperar la confirmación.
SELECCION_VENTANA = 241    # px; lado del cuadrado donde se busca el objeto tocado
SELECCION_TOL = ((12, 6, 6), (20, 9, 9), (30, 13, 13), (42, 18, 18))  # (L, a, b) de Lab
SELECCION_AREA_MIN = 30    # px^2; una zona más chica no se considera un objeto
# Selección con recuadro: el objeto es lo que contrasta con el fondo del recuadro (su borde).
# Contraste = distancia de color en Lab al fondo, con el brillo a la mitad de peso (para que la
# luz desigual sobre el blanco no cuente como objeto). Umbral: lo que varía el borde (mediana +
# 6 desviaciones), pero nunca menos que esto.
SELECCION_CONTRASTE_MIN = 18
# Al seguir con forma "cualquiera", la forma del contorno guardado (cv2.matchShapes) pesa junto
# al tamaño: una diferencia de FORMA_DIF_MAX o más ya no se parece nada.
FORMA_DIF_MAX = 0.6
SELECCION_FORMA_CLARA = 0.85  # bajo este llenado de su mejor figura no es una figura: forma "cualquiera"
# Al elegir entre varias figuras candidatas pesan más la forma y la cercanía que el color:
# puntaje = PESO_FORMA·cobertura + PESO_CERCANIA·(1 - distancia/puerta) + PESO_COLOR·similitud
PESO_FORMA, PESO_CERCANIA, PESO_COLOR = 0.4, 0.4, 0.2
COLOR_DIF_MAX = 30         # diferencia media de tono con la que la similitud de color llega a 0
ORIGEN_RADIO = 0.25        # anchos de imagen; sin objetivo, se prefieren las figuras a esta distancia
                           # de la última posición conocida (o la tocada) antes que la más grande

# Qué se sigue: "triangulo" (la figura triangular roja), "laser" (el círculo del láser) o
# "figura" (la figura de forma y color elegidos)
OBJETIVOS = ("triangulo", "laser", "figura")
OBJETIVO = "triangulo"

# Parámetros del control que corre en la ESP: se le envían por la UART
OMEGA_MAX = 3.0            # velocidad máxima de los ejes [rad/s]
KP_PAN, KI_PAN = 2.0, 0.5  # ganancias del PI de cada eje: Kp [1/s], Ki [1/s²]
KP_TILT, KI_TILT = 2.0, 0.5

# Todo lo anterior (OBJETIVO, los parámetros de detección y los del control) se cambia desde
# la página web: OMEGA_MAX en cualquier etapa y el resto solo en la etapa Calibrar. Los valores
# guardados ahí quedan en este archivo y reemplazan a los de arriba al iniciar.
ARCHIVO_AJUSTES = Path(__file__).with_name("ajustes.json")

HISTORIAL_MAX = 600     # muestras guardadas para los gráficos (~20 s a 30 FPS)

# UART: GPIO14 (TX, pin 8), GPIO15 (RX, pin 10), GND (pin 6)
UART_PUERTO = "/dev/serial0"
UART_BAUDIOS = 115200
UART_CABECERA = 0xAA    # primer byte; el segundo es la etapa o UART_TIPO_PARAMETROS
UART_TIPO_PARAMETROS = 0x10
PERIODO_PARAMETROS = 1.0  # s; los parámetros del control se reenvían por si la ESP se reinicia

# Etapas del programa: su número es el segundo byte de la cabecera UART
DETENIDO, CALIBRAR, BUSQUEDA, SEGUIMIENTO = 1, 2, 3, 4
ETAPAS = {DETENIDO: "Detenido", CALIBRAR: "Calibrar", BUSQUEDA: "Búsqueda", SEGUIMIENTO: "Seguimiento"}
ETAPAS_MANUALES = (DETENIDO, CALIBRAR, BUSQUEDA)  # las que se eligen con los botones

# ---------------- Estado compartido ----------------
etapa = DETENIDO  # se lee y se cambia siempre con `lock` tomado
parametros_cambiados = threading.Event()  # hay que enviar ya los parámetros del control a la ESP
lock = threading.Lock()
nuevo_frame = threading.Condition(lock)   # hay un JPEG nuevo para el video
ultimo_jpg = None
id_video = 0                               # cuenta los JPEG publicados
id_frame = 0                               # cuenta los cuadros procesados (detección)
info_video = {"jpg_kb": 0.0, "fps_video": 0.0, "video_ms": 0.0}
hay_cuadro = threading.Condition()         # la detección dejó un cuadro para el hilo del video
cuadro_video = None                        # (frame, objetivo, error, fps, mascara, descartes, puertas)
ultimo_frame = None                        # último cuadro de la cámara, sin dibujar (para tomar colores)
seleccion = None                           # (x, y) del objeto tocado en el video, para el seguidor
estado = None
historial = deque(maxlen=HISTORIAL_MAX)  # [id, t, detectado, ex, ey, fps]


# ---------------- Cámaras ----------------
def fov_recortado(frac_h, frac_v):
    """Campo de visión [°] de una ventana que ocupa frac_h x frac_v del sensor."""
    return (2 * np.degrees(np.arctan(frac_h * np.tan(np.radians(FOV_H / 2)))),
            2 * np.degrees(np.arctan(frac_v * np.tan(np.radians(FOV_V / 2)))))


class CamaraPi:
    """Camera Module 2 vía Picamera2."""

    def __init__(self):
        from picamera2 import Picamera2

        self.picam2 = Picamera2()
        extra = {"raw": {"size": MODO_SENSOR}} if MODO_SENSOR else {}
        # En Picamera2, "RGB888" entrega los píxeles en orden BGR (el que usa OpenCV)
        config = self.picam2.create_video_configuration(
            main={"size": (ANCHO, ALTO), "format": "RGB888"},
            controls={"FrameRate": FPS_CAMARA},
            **extra,
        )
        self.picam2.configure(config)
        self.picam2.start()
        time.sleep(1.0)
        self.ultima_meta = None

        props = self.picam2.camera_properties
        tamano = tuple(props.get("PixelArraySize", (0, 0)))
        areas = props.get("PixelArrayActiveAreas") or [(0, 0, *tamano)]
        self.activo = tuple(areas[0][2:4])  # zona útil del sensor (referencia del FOV)

        cfg = self.picam2.camera_configuration()
        modo = (cfg.get("sensor") or {}).get("output_size") or (cfg.get("raw") or {}).get("size")

        self.info = {
            "fuente": f"Picamera2 · {props.get('Model', '?')}",
            "sensor": list(self.activo),
            "modo_sensor": list(modo) if modo else None,
            "fov_supuesto": False,
        }

    def fijar_ev(self, ev):
        """Compensación de exposición [EV]: positiva aclara la imagen, negativa la oscurece."""
        try:
            self.picam2.set_controls({"ExposureValue": float(ev)})
        except Exception as e:  # la cámara sigue funcionando con la exposición que tenía
            print(f"No se pudo fijar la compensación de exposición ({e})")

    def fijar_exposicion(self, fijar):
        """
        fijar=True: deja fijas la exposición, la ganancia y el balance de blancos que tiene ahora
        la cámara (los del último cuadro). fijar=False: vuelven a ser automáticos.
        """
        try:
            if fijar:
                md = self.ultima_meta or {}
                controles = {"AeEnable": False, "AwbEnable": False}
                for k in ("ExposureTime", "AnalogueGain", "ColourGains"):
                    if md.get(k) is not None:
                        controles[k] = md[k]
                self.picam2.set_controls(controles)
            else:
                self.picam2.set_controls({"AeEnable": True, "AwbEnable": True})
            print(f"Exposición y balance de blancos {'fijos' if fijar else 'automáticos'}")
        except Exception as e:  # la cámara sigue con lo que tenía
            print(f"No se pudo {'fijar' if fijar else 'liberar'} la exposición ({e})")

    def leer(self):
        req = self.picam2.capture_request()
        try:
            frame = req.make_array("main")
            meta = req.get_metadata()
        finally:
            req.release()
        self.ultima_meta = meta

        duracion = meta.get("FrameDuration")  # µs
        recorte = meta.get("ScalerCrop")       # (x, y, ancho, alto) en píxeles del sensor
        if recorte:
            fov = fov_recortado(recorte[2] / self.activo[0], recorte[3] / self.activo[1])
        else:
            fov = (FOV_H, FOV_V)
        return frame, {
            "fps_nominal": 1e6 / duracion if duracion else None,
            "recorte": list(recorte[2:4]) if recorte else None,
            "fov": fov,
        }




# ---------------- Visión ----------------
def tono_rojo(hsv, sat_min):
    return cv2.bitwise_or(cv2.inRange(hsv, (0, sat_min, BRILLO_MIN), (TONO_MAX, 255, 255)),
                          cv2.inRange(hsv, (TONO_ROJO_MIN, sat_min, BRILLO_MIN), (179, 255, 255)))


def detectar_luz(hsv, descartes):
    """
    Candidatos a la luz roja encendida: manchas rojas brillantes (halo con LUZ_SAT_MIN y
    LUZ_BRILLO_MIN), con su centro saturado a blanco incluido (se rellenan los huecos).
    Devuelve (candidatos, mascara).
    """
    rojo = cv2.bitwise_or(cv2.inRange(hsv, (0, LUZ_SAT_MIN, LUZ_BRILLO_MIN), (TONO_MAX + 5, 255, 255)),
                          cv2.inRange(hsv, (TONO_ROJO_MIN - 5, LUZ_SAT_MIN, LUZ_BRILLO_MIN), (179, 255, 255)))
    x, y, w, h = cv2.boundingRect(rojo)
    if w == 0:
        return [], rojo
    zona = cv2.morphologyEx(rojo[y:y + h, x:x + w], cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contornos = cv2.findContours(zona, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE, offset=(x, y))[0]
    cv2.drawContours(rojo, contornos, -1, 255, -1)  # el centro blanco también es la luz
    candidatos = []
    for c in contornos:
        area = cv2.contourArea(c)
        if area < LUZ_AREA_MIN:
            continue
        (cx, cy), r = cv2.minEnclosingCircle(c)
        circular = area / (np.pi * r * r) if r > 0 else 0.0
        if circular < 0.4:  # una franja o un borde rojo no es una luz
            descartes.append((cx, cy, f"luz {circular:.2f}"))
            continue
        mom = cv2.moments(c)
        candidatos.append({
            "tipo": "figura", "forma": "luz", "luz": True,
            "x": mom["m10"] / mom["m00"] if mom["m00"] else cx,
            "y": mom["m01"] / mom["m00"] if mom["m00"] else cy,
            "area": float(area), "radio": float(r),
            "cobertura": 1.0, "similitud_color": 1.0,  # verla encendida es la mejor evidencia
        })
    return candidatos, rojo


def mascara_roja(hsv):
    """
    Píxeles que cuentan como rojo: tono cerca de 0, con saturación y brillo suficientes.
    Se arma en dos niveles: el rojo "fuerte" (saturación >= SAT_MIN) decide qué manchas
    valen, y cada una se completa con el rojo "débil" que la rodea (hasta SAT_BORDE menos).
    Una mancha solo de rojo débil, como los labios, queda fuera.
    """
    debil = tono_rojo(hsv, max(SAT_MIN - SAT_BORDE, 0))

    # El resto se hace solo en el rectángulo que contiene al rojo (suele ser una zona chica)
    x, y, w, h = cv2.boundingRect(debil)
    if w == 0:
        return debil
    zona = debil[y:y + h, x:x + w]
    # El área de cada mancha sale de OpenCV (contarla con numpy sobre toda la zona era lo más lento)
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(zona, connectivity=8)
    fuerte = (hsv[y:y + h, x:x + w, 1] >= SAT_MIN) & (zona > 0)
    nucleo = np.bincount(etiquetas[fuerte], minlength=n)
    vale = nucleo >= NUCLEO_FRAC * stats[:, cv2.CC_STAT_AREA]

    # Se borran solo las manchas que no valen, cada una dentro de su propio rectángulo
    # (la etiqueta 0 es el fondo)
    for e in np.flatnonzero(~vale[1:]) + 1:
        ex, ey, ew, eh = stats[e, :4]
        sub = zona[ey:ey + eh, ex:ex + ew]
        sub[etiquetas[ey:ey + eh, ex:ex + ew] == e] = 0
    return debil


def color_hsv(hexadecimal):
    """Color "#rrggbb" en el HSV de OpenCV: (tono 0..179, saturación 0..255, brillo 0..255)."""
    r, g, b = (int(hexadecimal[i:i + 2], 16) for i in (1, 3, 5))
    return tuple(int(v) for v in cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0])


def mascara_color(hsv):
    """Píxeles del color de la figura (FIGURA_COLOR)."""
    h, s, v = color_hsv(FIGURA_COLOR)
    if s < GRIS_SAT_MAX:  # sin tono: blanco, gris o negro
        return cv2.inRange(hsv, (0, 0, max(v - GRIS_BRILLO_TOL, 0)),
                           (179, GRIS_SAT_MAX, min(v + GRIS_BRILLO_TOL, 255)))

    # El tono es circular (179 es vecino de 0): si la banda pasa por un extremo, se parte en dos
    bajo, alto = h - FIGURA_TONO_TOL, h + FIGURA_TONO_TOL
    def banda(t0, t1):
        return cv2.inRange(hsv, (t0, FIGURA_SAT_MIN, BRILLO_MIN), (t1, 255, 255))
    if bajo < 0:
        return banda(0, alto) | banda(180 + bajo, 179)
    if alto > 179:
        return banda(bajo, 179) | banda(0, alto - 180)
    return banda(bajo, alto)


def mascara_fondo(hsv):
    """
    (fondo, objetos): fondo = blanco del cuadro (poco saturado y con brillo cercano al del
    blanco, medido en este cuadro); objetos = todo lo demás. Sin fondo blanco a la vista
    (muy poco del cuadro es poco saturado) ambos quedan vacíos.
    """
    muestra = hsv[::4, ::4].reshape(-1, 3)
    brillo = muestra[muestra[:, 1] <= FONDO_SAT_MAX, 2]
    if len(brillo) < FONDO_FRAC_MIN * len(muestra):
        vacia = np.zeros(hsv.shape[:2], np.uint8)
        return vacia, vacia.copy()
    blanco = float(np.percentile(brillo, FONDO_PERCENTIL))
    # Blanco local: el brillo del cuadro con los objetos oscuros rellenados por su alrededor
    # (cierre morfológico de ~64 px, más que el objeto a 2 m; a 1/4 de resolución). Así un lado
    # del fondo menos iluminado sigue siendo fondo y un objeto gris no se confunde con él. El
    # cierre no agranda las manchas brillantes (un reflejo o la luz encendida del objeto).
    alto, ancho = hsv.shape[:2]
    v = hsv[:, :, 2]
    local = cv2.morphologyEx(cv2.resize(v, (ancho // 4, alto // 4), interpolation=cv2.INTER_AREA),
                             cv2.MORPH_CLOSE, np.ones((FONDO_VENTANA // 4, FONDO_VENTANA // 4), np.uint8))
    local = cv2.resize(local, (ancho, alto), interpolation=cv2.INTER_LINEAR)
    fondo = cv2.inRange(hsv, (0, 0, int(blanco * FONDO_BRILLO_REL)), (179, FONDO_SAT_MAX, 255))
    fondo &= cv2.compare(v.astype(np.int16) + FONDO_BRILLO_TOL, local.astype(np.int16), cv2.CMP_GE)
    return fondo, cv2.bitwise_not(fondo)


def rodeado_de_blanco(contorno, fondo):
    """Parte de un anillo alrededor del contorno que es fondo blanco (0 a 1)."""
    alto, ancho = fondo.shape
    x, y, w, h = cv2.boundingRect(contorno)
    m = max(3, int(0.15 * max(w, h)))  # ancho del anillo, proporcional al tamaño de la mancha
    x0, y0, x1, y1 = max(x - m, 0), max(y - m, 0), min(x + w + m, ancho), min(y + h + m, alto)
    dentro = np.zeros((y1 - y0, x1 - x0), np.uint8)
    cv2.drawContours(dentro, [contorno], -1, 255, -1, offset=(-x0, -y0))
    anillo = cv2.subtract(cv2.dilate(dentro, np.ones((2 * m + 1, 2 * m + 1), np.uint8)), dentro)
    total = cv2.countNonZero(anillo)
    return cv2.countNonZero(cv2.bitwise_and(anillo, fondo[y0:y1, x0:x1])) / total if total else 0.0


def detectar(frame_bgr):
    """
    Busca en el cuadro los candidatos a ser el objetivo elegido en la etapa Calibrar (OBJETIVO):
    el triángulo rojo, el círculo del láser rojo o la figura de forma y color elegidos.
    Devuelve (candidatos, mascara, descartes):
      - candidatos: lista de dicts con al menos "tipo", "x", "y" [px] y "area" [px²]. Cuál de
        ellos es el objetivo lo decide SeguidorObjetivo.
      - mascara: los píxeles que cuentan como del color del objetivo.
      - descartes: manchas de ese color rechazadas por su forma, como (x, y, motivo), para
        mostrarlas en el video junto con la máscara y saber qué parámetro ajustar.
    """
    blur = cv2.GaussianBlur(frame_bgr, (7, 7), 0)
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)

    descartes = []
    if OBJETIVO == "figura":
        if FONDO_BLANCO:
            # Las candidatas son lo que no es blanco; su forma se mide en esa silueta y el color
            # solo suma al puntaje del seguidor
            fondo, mascara = mascara_fondo(hsv)
            candidatos = detectar_figura(mascara, descartes, hsv, fondo)
        else:
            mascara = mascara_color(hsv)
            candidatos = detectar_figura(mascara, descartes, hsv)
        if LUZ_ROJA:  # además, la luz encendida
            luces, rojo = detectar_luz(hsv, descartes)
            candidatos += luces
            mascara = cv2.bitwise_or(mascara, rojo)
        return candidatos, mascara, descartes

    rojo = mascara_roja(hsv)
    if OBJETIVO == "laser":
        return detectar_laser(hsv, rojo, descartes), rojo, descartes
    return detectar_triangulo(rojo, descartes), rojo, descartes


def limpiar(mascara):
    """Quita las motas de la máscara y cierra sus huecos chicos."""
    kernel = np.ones((5, 5), np.uint8)
    mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, kernel, iterations=1)
    return cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, kernel, iterations=2)


def contornos_de(mascara):
    """Limpia la máscara y devuelve sus contornos externos."""
    return cv2.findContours(limpiar(mascara), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]


def centro_de(contorno):
    x, y, w, h = cv2.boundingRect(contorno)
    return x + w // 2, y + h // 2


def detectar_laser(hsv, rojo, descartes):
    """
    Candidatos a punto del láser rojo: manchas rojas aproximadamente circulares.
    Cada uno es un dict con el centro (x, y), el radio [px], el área y la circularidad medida.
    """
    # Núcleo blanco saturado: solo se acepta si está rodeado de rojo
    kernel = np.ones((5, 5), np.uint8)
    nucleo = cv2.inRange(hsv, NUCLEO_BAJO, NUCLEO_ALTO) & cv2.dilate(rojo, kernel, iterations=2)

    candidatos = []
    for c in contornos_de(rojo | nucleo):
        area = cv2.contourArea(c)
        if area < AREA_MIN_LASER:
            continue
        perimetro = cv2.arcLength(c, True)
        if perimetro == 0:
            continue
        circularidad = 4 * np.pi * area / (perimetro ** 2)
        if circularidad < CIRCULARIDAD_MIN:
            descartes.append((*centro_de(c), f"circularidad {circularidad:.2f}"))
            continue

        (x, y), radio = cv2.minEnclosingCircle(c)
        candidatos.append({
            "tipo": "laser",
            "x": float(x),
            "y": float(y),
            "area": float(area),
            "radio": float(radio),
            "circularidad": float(circularidad),
        })

    return candidatos


def detectar_triangulo(rojo, descartes):
    """
    Candidatos a objetivo rojo con forma de triángulo (base/altura ≈ PROPORCION).
    Cada uno es un dict con el centroide (x, y), el área, el triángulo [3 vértices], el
    vértice de la punta, base y altura [px] y la proporción medida.
    """
    # La limpieza (apertura 5x5) decide qué manchas existen, pero no sirve para medir su forma:
    # con el avión lejos (~12 px) le corta la punta y la cola y lo deja como un bulto redondo.
    # La forma se mide en la máscara con solo sus huecos chicos cerrados.
    forma = cv2.morphologyEx(rojo, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    alto_img, ancho_img = rojo.shape

    candidatos = []
    for c in contornos_de(rojo):
        area = cv2.contourArea(c)
        if area < AREA_MIN:
            continue

        # Contorno de la misma mancha sin la apertura: el más grande cerca de ella
        x, y, w, h = cv2.boundingRect(c)
        x0, y0 = max(x - 6, 0), max(y - 6, 0)
        x1, y1 = min(x + w + 6, ancho_img), min(y + h + 6, alto_img)
        cercanos = cv2.findContours(forma[y0:y1, x0:x1], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                                    offset=(x0, y0))[0]
        if cercanos:
            c = max(cercanos, key=cv2.contourArea)
            area = cv2.contourArea(c)
            if area <= 0:
                continue

        area_tri, tri = cv2.minEnclosingTriangle(cv2.convexHull(c))
        if area_tri <= 0 or area / area_tri < RELLENO_MIN:
            descartes.append((*centro_de(c), f"relleno {area / area_tri:.2f}" if area_tri > 0 else "sin forma"))
            continue
        tri = tri.reshape(3, 2)

        # Proporción base/altura con el rectángulo más chico que encierra al contorno (en
        # cualquier giro): lado corto = base (envergadura), lado largo = altura (largo).
        # El triángulo envolvente no sirve para esto: con la silueta real del avión no queda
        # ajustado a la envergadura y al largo, y da proporciones cercanas a 1.
        ancho_rect, alto_rect = cv2.minAreaRect(c)[1]
        base, altura = min(ancho_rect, alto_rect), max(ancho_rect, alto_rect)
        proporcion = base / altura if altura > 0 else 0.0
        ocupacion = area / (base * altura) if base > 0 else 1.0
        if ocupacion > OCUPACION_MAX:
            descartes.append((*centro_de(c), f"rect {ocupacion:.2f}"))
            continue
        if abs(proporcion / PROPORCION - 1) > PROPORCION_TOL:
            descartes.append((*centro_de(c), f"b/h {proporcion:.2f}"))
            continue

        # lados[i] = lado opuesto al vértice i del triángulo envolvente. Su lado más corto
        # hace de base y el vértice opuesto es la punta.
        lados = [float(np.linalg.norm(tri[(i + 1) % 3] - tri[(i + 2) % 3])) for i in range(3)]
        i_punta = int(np.argmin(lados))
        largo1, largo2 = (lados[j] for j in range(3) if j != i_punta)
        if abs(largo1 - largo2) / max(largo1, largo2) > ISOSCELES_TOL:
            descartes.append((*centro_de(c), f"lados {min(largo1, largo2) / max(largo1, largo2):.2f}"))
            continue

        mom = cv2.moments(c)
        candidatos.append({
            "tipo": "triangulo",
            "x": mom["m10"] / mom["m00"],
            "y": mom["m01"] / mom["m00"],
            "area": float(area),
            "poligono": tri,
            "punta": tri[i_punta],
            "base": base,
            "altura": altura,
            "proporcion": proporcion,
        })

    return candidatos


def figura_envolvente(c):
    """
    La figura más chica de forma FIGURA_FORMA que encierra al contorno c. Devuelve
    (dibujar, datos): dibujar(imagen, desplazamiento) la pinta rellena, y datos va al
    candidato ("radio" del círculo o "poligono" del triángulo y del cuadrado). Si la mancha
    no puede tener esa forma devuelve (None, motivo).
    """
    if FIGURA_FORMA == "circulo":
        (x, y), r = cv2.minEnclosingCircle(c)
        def dibujar(img, d):
            cv2.circle(img, (int(round(x - d[0])), int(round(y - d[1]))), max(int(round(r)), 1), 255, -1)
        return dibujar, {"radio": float(r), "caja": (x - r, y - r, x + r, y + r)}

    if FIGURA_FORMA == "triangulo":
        area_tri, tri = cv2.minEnclosingTriangle(cv2.convexHull(c))
        if tri is None or area_tri <= 0:
            return None, "sin forma"
        poligono = tri.reshape(3, 2)
    else:
        rect = cv2.minAreaRect(c)
        lado1, lado2 = rect[1]
        razon = min(lado1, lado2) / max(lado1, lado2) if max(lado1, lado2) > 0 else 0.0
        if razon < 1 - CUADRADO_TOL:
            return None, f"lados {razon:.2f}"
        poligono = cv2.boxPoints(rect)

    def dibujar(img, d):
        cv2.fillPoly(img, [np.round(poligono - d).astype(np.int32)], 255)
    return dibujar, {"poligono": poligono, "caja": (*poligono.min(axis=0), *poligono.max(axis=0))}


def apariencia(hsv, contorno):
    """Modelo de apariencia de la mancha: histograma HSV normalizado, área y proporción."""
    x, y, w, h = cv2.boundingRect(contorno)
    zona = np.zeros((h, w), np.uint8)
    cv2.drawContours(zona, [contorno], -1, 255, -1, offset=(-x, -y))
    hist = cv2.calcHist([hsv[y:y + h, x:x + w]], [0, 1, 2], zona, list(APARIENCIA_BINS),
                        [0, 180, 0, 256, 0, 256]).ravel()
    hist /= max(float(hist.sum()), 1.0)
    lado1, lado2 = cv2.minAreaRect(contorno)[1]
    razon = min(lado1, lado2) / max(lado1, lado2) if max(lado1, lado2) > 0 else 1.0
    return {"hist": hist.astype(np.float32), "area": float(cv2.contourArea(contorno)), "razon": float(razon)}


def parecido_forma(contorno, modelo):
    """Parecido del contorno con la forma guardada en el modelo, de 0 a 1 (1 sin forma guardada)."""
    if modelo.get("contorno") is None:
        return 1.0
    dif = cv2.matchShapes(contorno, modelo["contorno"], cv2.CONTOURS_MATCH_I1, 0)
    return float(max(0.0, 1 - dif / FORMA_DIF_MAX))


def parecido_hist(h1, h2):
    """Parecido de dos histogramas normalizados, de 0 (nada) a 1 (iguales)."""
    return float(max(0.0, 1 - cv2.compareHist(h1, h2, cv2.HISTCMP_BHATTACHARYYA)))


def parecido_tamano(ap, modelo):
    """Parecido de área y proporción con el modelo, de 0 a 1 (0 si el área cambió demasiado)."""
    razon_area = max(ap["area"], 1) / max(modelo["area"], 1)
    if not 1 / TAMANO_RAZON_MAX <= razon_area <= TAMANO_RAZON_MAX:
        return 0.0
    area = 1 - abs(np.log(razon_area)) / np.log(TAMANO_RAZON_MAX)
    prop = 1 - min(abs(ap["razon"] - modelo["razon"]) / 0.5, 1.0)
    return float(0.6 * area + 0.4 * prop)


def hist_colores(bgr):
    """
    Histograma de colores (normalizado): qué colores tiene, sin importar dónde. Tono y
    saturación de los píxeles con color; los casi grises (su tono es ruido) van aparte, por brillo.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    con_color = cv2.inRange(hsv, (0, GRIS_SAT_MAX, 30), (179, 255, 255))
    tonos = cv2.calcHist([hsv], [0, 1], con_color, [18, 3], [0, 180, GRIS_SAT_MAX, 256]).ravel()
    grises = cv2.calcHist([hsv], [2], cv2.bitwise_not(con_color), [4], [0, 256]).ravel()
    hist = np.concatenate([tonos, grises])
    return (hist / max(float(hist.sum()), 1.0)).astype(np.float32)


def _nueva_plantilla(recorte_bgr):
    global PLANTILLA
    gris = cv2.cvtColor(recorte_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    PLANTILLA = {"gris": gris, "gris_original": gris.copy(), "hist": hist_colores(recorte_bgr),
                 "escala": 1.0, "id": (PLANTILLA["id"] + 1) if PLANTILLA else 1}


def fijar_plantilla(frame_bgr, contorno):
    """Guarda como plantilla el rectángulo del objeto y la deja en ARCHIVO_PLANTILLA."""
    global PLANTILLA
    x, y, w, h = cv2.boundingRect(contorno)
    if w < 6 or h < 6:
        PLANTILLA = None
        return
    recorte = frame_bgr[y:y + h, x:x + w].copy()
    _nueva_plantilla(recorte)
    try:
        cv2.imwrite(str(ARCHIVO_PLANTILLA), recorte)
    except cv2.error:
        pass


def cargar_plantilla():
    img = cv2.imread(str(ARCHIVO_PLANTILLA), cv2.IMREAD_COLOR) if ARCHIVO_PLANTILLA.exists() else None
    if img is not None and min(img.shape[:2]) >= 6:
        _nueva_plantilla(img)


def _mejor_coincidencia(zona, plantilla):
    """(parecido, x, y) de la mejor posición de plantilla en zona (esquina superior izquierda)."""
    res = cv2.matchTemplate(zona, plantilla, cv2.TM_CCOEFF_NORMED)
    _, valor, _, (mx, my) = cv2.minMaxLoc(res)
    return (valor if np.isfinite(valor) else -1.0), mx, my


def _votar_partes(zona, pl):
    """
    Compara cada parte de una grilla de 3 x 3 de la plantilla pl (ya a la escala de zona) y
    devuelve (x, y, votos) del centro en que coinciden más partes, o None. Las partes sin
    textura (de un solo tono) no votan: coinciden en cualquier lado.
    """
    h, w = pl.shape
    if w < 12 or h < 12:
        return None
    votos = []
    for i in range(3):
        for j in range(3):
            ys, ye, xs, xe = i * h // 3, (i + 1) * h // 3, j * w // 3, (j + 1) * w // 3
            parte = pl[ys:ye, xs:xe]
            if parte.std() < 4 or parte.shape[0] >= zona.shape[0] or parte.shape[1] >= zona.shape[1]:
                continue
            valor, mx, my = _mejor_coincidencia(zona, parte)
            if valor >= PARTE_MIN:
                # El centro de la plantilla queda a la misma distancia de la parte que en la plantilla
                votos.append((mx - xs + w / 2, my - ys + h / 2))
    if len(votos) < PARTES_MIN:
        return None
    # El centro con más votos cerca (las partes tapadas votan cada una por cualquier lado)
    votos = np.array(votos)
    cerca = np.hypot(votos[:, None, 0] - votos[None, :, 0], votos[:, None, 1] - votos[None, :, 1]) <= 0.12 * max(w, h)
    mejor = int(np.argmax(cerca.sum(axis=1)))
    deacuerdo = votos[cerca[mejor]]
    if len(deacuerdo) < PARTES_MIN:
        return None
    cx, cy = deacuerdo.mean(axis=0)
    return cx, cy, len(deacuerdo)


def buscar_plantilla(gris, color, centro=None, radio=None, minimo=PLANTILLA_MIN, partes=False, color_min=None):
    """
    Candidato donde el video (gris) se parece más a la plantilla: cerca de centro (a menos de
    radio) o, sin centro, en toda la imagen. Cerca del centro prueba PLANTILLA_ESCALAS y la
    plantilla original; con partes=True, si no coincide entera, compara por partes (marca el
    candidato "parcial"). Con color_min exige además ese parecido en color. Devuelve [candidato] o [].
    """
    if PLANTILLA is None:
        return []
    pl, plo = PLANTILLA["gris"], PLANTILLA["gris_original"]
    ph, pw = pl.shape
    esc0 = PLANTILLA["escala"]
    alto, ancho = gris.shape[:2]
    if centro is None:
        x0, y0, x1, y1 = 0, 0, ancho, alto
    else:
        m = radio + max(ph, pw) * esc0 * 0.6
        x0, y0 = max(int(centro[0] - m), 0), max(int(centro[1] - m), 0)
        x1, y1 = min(int(centro[0] + m), ancho), min(int(centro[1] + m), alto)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return []
    # Resolución de búsqueda: la zona a lo más PLANTILLA_ZONA_PX y la plantilla no más grande de
    # lo necesario, pero sin que quede de menos de PLANTILLA_LADO_MIN px
    lado = min(ph, pw) * esc0
    f = min(1.0, PLANTILLA_LADO / lado, np.sqrt(PLANTILLA_ZONA_PX / ((x1 - x0) * (y1 - y0))))
    f = max(f, min(1.0, PLANTILLA_LADO_MIN / lado))
    zona = gris[y0:y1, x0:x1].astype(np.float32)
    if f < 0.99:
        zona = cv2.resize(zona, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)

    mejor = None
    for k in (PLANTILLA_ESCALAS if centro is not None else (1.0,)):
        esc = min(max(esc0 * k, 0.3), 3.0)
        w, h = max(int(round(pw * esc * f)), 4), max(int(round(ph * esc * f)), 4)
        if w >= zona.shape[1] or h >= zona.shape[0]:
            continue
        for img in ((pl, plo) if k == 1.0 and centro is not None else (pl,)):
            valor, mx, my = _mejor_coincidencia(zona, cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA))
            if mejor is None or valor > mejor[0]:
                mejor = (valor, esc, mx + w / 2, my + h / 2, img)

    parcial = False
    if (mejor is None or mejor[0] < minimo) and partes:
        w, h = max(int(round(pw * esc0 * f)), 4), max(int(round(ph * esc0 * f)), 4)
        voto = _votar_partes(zona, cv2.resize(pl, (w, h), interpolation=cv2.INTER_AREA))
        if voto is None:
            return []
        # Las partes son evidencia débil: solo valen cerca de donde se espera al objeto
        cerca = 0.5 * max(pw, ph) * esc0 + ancho * PLANTILLA_RADIO[0]
        if centro is None or np.hypot(x0 + voto[0] / f - centro[0], y0 + voto[1] / f - centro[1]) > cerca:
            return []
        mejor = (voto[2] / 9, esc0, voto[0], voto[1], pl)
        parcial = True
    if mejor is None or (not parcial and mejor[0] < minimo):
        return []
    valor, esc, zx, zy, img = mejor
    cx, cy = x0 + zx / f, y0 + zy / f
    w, h = pw * esc, ph * esc

    # Afinar la posición a resolución completa en un recorte chico (la búsqueda fue a menor resolución)
    if f < 0.99 and not parcial:
        holgura = int(np.ceil(1.5 / f)) + 2
        rx0, ry0 = max(int(cx - w / 2) - holgura, 0), max(int(cy - h / 2) - holgura, 0)
        rx1, ry1 = min(int(cx + w / 2) + holgura + 1, ancho), min(int(cy + h / 2) + holgura + 1, alto)
        wi, hi = int(round(w)), int(round(h))
        if rx1 - rx0 > wi and ry1 - ry0 > hi and wi >= 4 and hi >= 4:
            v2, mx, my = _mejor_coincidencia(gris[ry0:ry1, rx0:rx1].astype(np.float32),
                                             cv2.resize(img, (wi, hi), interpolation=cv2.INTER_AREA))
            cx, cy, valor = rx0 + mx + wi / 2, ry0 + my + hi / 2, max(valor, v2)

    if color_min is not None and not parcial:  # confirmar el color (otra cosa parecida, otra persona)
        wi, hi = int(round(w)), int(round(h))
        xa, ya = int(round(cx - w / 2)), int(round(cy - h / 2))
        if xa < 0 or ya < 0 or xa + wi > ancho or ya + hi > alto or wi < 4 or hi < 4:
            return []
        if parecido_hist(hist_colores(color[ya:ya + hi, xa:xa + wi]), PLANTILLA["hist"]) < color_min:
            return []

    return [{
        "tipo": "figura", "forma": "cualquiera", "plantilla": True, "parcial": parcial,
        "x": float(cx), "y": float(cy), "area": float(w * h), "escala": esc,
        "cobertura": float(valor), "similitud_color": float(valor),
        "poligono": np.array([[cx - w / 2, cy - h / 2], [cx + w / 2, cy - h / 2],
                              [cx + w / 2, cy + h / 2], [cx - w / 2, cy + h / 2]], np.float32),
    }]


class RastreoPlantilla:
    """
    Dónde buscar la plantilla en cada cuadro y cómo actualizarla:
      - visto hace poco: cerca de la posición predicha con su velocidad, comparando por partes
        si no coincide entera;
      - perdido (más de PLANTILLA_MEMORIA_S): en toda la imagen, uno de cada
        PLANTILLA_GLOBAL_CADA cuadros; lo encontrado ahí se sigue confirmando cerca.
    """

    def __init__(self):
        self.reiniciar()

    def reiniciar(self, pos=None, t=0.0):
        self.id = PLANTILLA["id"] if PLANTILLA else None
        self.pos, self.t = (np.array(pos, float) if pos is not None else None), t
        self.vel = np.zeros(2)      # px/s, en la imagen
        self.tipico = None          # parecido típico mientras se lo ve entero
        self.cuadro = 0
        self.hallazgo = None        # (posición, t) de lo encontrado en toda la imagen, a confirmar
        self.prediccion = None      # (centro, radio) donde se buscó, para dibujarlo

    def buscar(self, frame, t, ancho, alto):
        if PLANTILLA is None:
            return []
        if self.id != PLANTILLA["id"]:  # se seleccionó otro objeto
            self.reiniciar()
        self.cuadro += 1
        self.prediccion = None
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.pos is not None and t - self.t <= PLANTILLA_MEMORIA_S:
            dt = t - self.t
            base, por_s, maximo = PLANTILLA_RADIO
            centro = self.pos + self.vel * dt
            centro = (min(max(centro[0], 0), ancho - 1), min(max(centro[1], 0), alto - 1))
            radio = ancho * min(base + por_s * dt, maximo)
            self.prediccion = (centro, radio)
            if dt <= 0.1:
                return buscar_plantilla(gris, frame, centro, radio, PLANTILLA_MIN, partes=True)
            # Tras no verlo: más exigente y con sus colores (no tomar otra cosa parecida cerca)
            return buscar_plantilla(gris, frame, centro, radio, PLANTILLA_REAPARECE, partes=True,
                                    color_min=PLANTILLA_COLOR_MIN)
        if self.hallazgo is not None and t - self.hallazgo[1] <= 0.15:
            # Encontrado hace poco en toda la imagen: se lo sigue buscando ahí para confirmarlo
            candidatos = buscar_plantilla(gris, frame, self.hallazgo[0], ancho * PLANTILLA_RADIO[0],
                                          PLANTILLA_ADQUIRIR, color_min=PLANTILLA_COLOR_MIN)
        elif self.cuadro % PLANTILLA_GLOBAL_CADA == 0:
            candidatos = buscar_plantilla(gris, frame, minimo=PLANTILLA_ADQUIRIR, color_min=PLANTILLA_COLOR_MIN)
        else:
            candidatos = []
        if candidatos:
            self.hallazgo = ((candidatos[0]["x"], candidatos[0]["y"]), t)
        return candidatos

    def actualizar(self, frame, objetivo, t):
        """Con el objetivo aceptado: velocidad, escala y (si se lo ve entero y claro) la plantilla."""
        if PLANTILLA is None or not objetivo.get("plantilla"):
            return
        pos = np.array([objetivo["x"], objetivo["y"]])
        if self.pos is not None and 0 < t - self.t <= 0.2:
            self.vel = 0.6 * self.vel + 0.4 * (pos - self.pos) / (t - self.t)
        elif self.pos is not None and t - self.t > 0.2:
            self.vel *= 0.5  # tras una oclusión la velocidad estimada es menos confiable
        else:
            self.vel = np.zeros(2)
        self.pos, self.t, self.hallazgo = pos, t, None
        if objetivo.get("parcial"):
            return  # tapado en parte: no se aprende lo que lo tapa
        valor = objetivo["cobertura"]
        PLANTILLA["escala"] = 0.7 * PLANTILLA["escala"] + 0.3 * objetivo["escala"]
        self.tipico = valor if self.tipico is None else 0.9 * self.tipico + 0.1 * valor
        if valor < max(0.8, 0.95 * self.tipico):
            return  # menos parecido que de costumbre: puede estar tapado en parte
        pl = PLANTILLA["gris"]
        w, h = pl.shape[1] * objetivo["escala"], pl.shape[0] * objetivo["escala"]
        x0, y0 = int(round(objetivo["x"] - w / 2)), int(round(objetivo["y"] - h / 2))
        x1, y1 = x0 + int(round(w)), y0 + int(round(h))
        if x0 < 0 or y0 < 0 or x1 > frame.shape[1] or y1 > frame.shape[0] or x1 - x0 < 4 or y1 - y0 < 4:
            return
        visto = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        visto = cv2.resize(visto, (pl.shape[1], pl.shape[0]), interpolation=cv2.INTER_AREA).astype(np.float32)
        PLANTILLA["gris"] = (1 - PLANTILLA_ADAPTA) * pl + PLANTILLA_ADAPTA * visto


def guardar_modelo():
    """Guarda MODELO en ARCHIVO_MODELO, para que siga al reiniciar."""
    if MODELO is None:
        return
    datos = {"hist": [round(float(v), 6) for v in MODELO["hist"]], "area": MODELO["area"],
             "razon": MODELO["razon"], "bins": list(APARIENCIA_BINS)}
    if MODELO.get("contorno") is not None:
        datos["contorno"] = MODELO["contorno"].reshape(-1, 2).tolist()
    ARCHIVO_MODELO.write_text(json.dumps(datos), encoding="utf-8")


def cargar_modelo():
    global MODELO
    try:
        d = json.loads(ARCHIVO_MODELO.read_text(encoding="utf-8"))
        if tuple(d["bins"]) == tuple(APARIENCIA_BINS):
            MODELO = {"hist": np.array(d["hist"], np.float32), "area": float(d["area"]), "razon": float(d["razon"]),
                      "contorno": np.array(d["contorno"], np.int32).reshape(-1, 1, 2) if d.get("contorno") else None}
    except (OSError, ValueError, KeyError, TypeError):
        pass


def actualizar_modelo(objetivo):
    """Acerca el modelo de a poco a la apariencia del objetivo seguido (si se parece bien)."""
    global MODELO
    ap = objetivo.get("apariencia")
    if MODELO is None or ap is None or objetivo.get("por_silueta") or objetivo.get("similitud_color", 0) < 0.6:
        return
    a = APARIENCIA_ADAPTA
    MODELO = {"hist": (1 - a) * MODELO["hist"] + a * ap["hist"],
              "area": (1 - a) * MODELO["area"] + a * ap["area"],
              "razon": (1 - a) * MODELO["razon"] + a * ap["razon"],
              "contorno": MODELO.get("contorno")}  # la forma guardada no cambia


def similitud_color(hsv, contorno):
    """
    Qué tanto se parece el color medio de la mancha a FIGURA_COLOR, de 0 a 1: por el tono o,
    si el color elegido no tiene tono, por el brillo.
    """
    x, y, w, h = cv2.boundingRect(contorno)
    zona = np.zeros((h, w), np.uint8)
    cv2.drawContours(zona, [contorno], -1, 255, -1, offset=(-x, -y))
    h0, s0, v0 = color_hsv(FIGURA_COLOR)
    pix = hsv[y:y + h, x:x + w][zona > 0]
    if not len(pix):
        return 0.0
    if s0 < GRIS_SAT_MAX:
        return float(max(0.0, 1 - abs(float(np.median(pix[:, 2])) - v0) / 100))
    dif = np.abs(pix[:, 0].astype(np.int16) - h0)
    dif = np.minimum(dif, 180 - dif)  # el tono es circular
    return float(max(0.0, 1 - float(np.median(dif)) / COLOR_DIF_MAX))


def detectar_figura(color, descartes, hsv=None, fondo=None):
    """
    Candidatos a figura de color FIGURA_COLOR y forma FIGURA_FORMA: manchas del color que
    cubren al menos FIGURA_COBERTURA_MIN de la figura envolvente de esa forma. Cada uno es un
    dict con el centroide (x, y), el área, la cobertura medida y la figura envolvente.
    Con `fondo` (fondo blanco), `color` son los objetos sobre él y además cada mancha debe estar
    rodeada de blanco en al menos FONDO_RODEADO_MIN.
    """
    limpia = limpiar(color)
    # La cobertura se cuenta en la máscara solo con los huecos cerrados: la apertura de
    # limpiar() redondea las esquinas y haría que un triángulo chico cubra menos de su figura
    cerrada = cv2.morphologyEx(color, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8), iterations=2)
    alto, ancho = limpia.shape
    candidatos = []
    if fondo is None:
        contornos = cv2.findContours(limpia, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    else:
        # Sobre fondo blanco los objetos quedan dentro de un hueco de lo que está fuera del fondo
        # (la sala rodea al blanco): se toman los bordes exteriores de todas las manchas, también
        # las que están dentro de un hueco, y se saltan las enormes (lo que rodea al fondo)
        contornos, jerarquia = cv2.findContours(limpia, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        contornos = [c for c, h in zip(contornos, jerarquia[0] if jerarquia is not None else [])
                     if h[3] < 0 and cv2.contourArea(c) < 0.3 * alto * ancho]
    for c in contornos:
        area = cv2.contourArea(c)
        if area < FIGURA_AREA_MIN:
            continue
        if fondo is not None:
            rodeado = rodeado_de_blanco(c, fondo)
            if rodeado < FONDO_RODEADO_MIN:
                descartes.append((*centro_de(c), f"rodeado {rodeado:.2f}"))
                continue

        if FIGURA_FORMA == "cualquiera":
            candidato = candidato_apariencia(c, hsv, descartes)
            if candidato:
                candidatos.append(candidato)
            continue

        dibujar_env, datos = figura_envolvente(c)
        if dibujar_env is None:
            descartes.append((*centro_de(c), datos))
            continue

        # Cobertura: píxeles del color dentro de la figura envolvente / píxeles de la figura.
        # Se cuenta solo en el rectángulo que la contiene (y dentro de la imagen).
        x0, y0, x1, y1 = datos.pop("caja")
        x0, y0 = max(int(np.floor(x0)), 0), max(int(np.floor(y0)), 0)
        x1, y1 = min(int(np.ceil(x1)) + 1, ancho), min(int(np.ceil(y1)) + 1, alto)
        figura = np.zeros((y1 - y0, x1 - x0), np.uint8)
        dibujar_env(figura, (x0, y0))
        total = cv2.countNonZero(figura)
        cubierto = cv2.countNonZero(figura & cerrada[y0:y1, x0:x1])
        cobertura = cubierto / total if total else 0.0
        if cobertura < FIGURA_COBERTURA_MIN:
            descartes.append((*centro_de(c), f"cobertura {cobertura:.2f}"))
            continue

        mom = cv2.moments(c)
        candidatos.append({
            "tipo": "figura",
            "similitud_color": similitud_color(hsv, c) if hsv is not None else 1.0,
            "forma": FIGURA_FORMA,
            "x": mom["m10"] / mom["m00"],
            "y": mom["m01"] / mom["m00"],
            "area": float(area),
            "cobertura": float(cobertura),
            **datos,
        })

    return candidatos


def candidato_apariencia(c, hsv, descartes):
    """
    Candidato de forma "cualquiera": la mancha se compara con el modelo de apariencia. Sin
    modelo (no se ha tocado el objeto) vale cualquier mancha y se compara solo su color.
    Sin hsv (la silueta oscura, sin color) solo se compara el tamaño y la proporción.
    """
    mom = cv2.moments(c)
    if not mom["m00"]:
        return None
    if hsv is None:
        lado1, lado2 = cv2.minAreaRect(c)[1]
        ap = {"area": float(cv2.contourArea(c)),
              "razon": min(lado1, lado2) / max(lado1, lado2) if max(lado1, lado2) > 0 else 1.0}
        tam = parecido_tamano(ap, MODELO) if MODELO is not None else 1.0
        if tam <= 0:
            return None
        if MODELO is not None and MODELO.get("contorno") is not None:
            tam = 0.5 * tam + 0.5 * parecido_forma(c, MODELO)
        return {"tipo": "figura", "forma": "cualquiera",
                "x": mom["m10"] / mom["m00"], "y": mom["m01"] / mom["m00"],
                "area": ap["area"], "cobertura": tam, "similitud_color": 1.0,
                "poligono": cv2.boxPoints(cv2.minAreaRect(c))}
    ap = apariencia(hsv, c)
    if MODELO is None:
        tam, col = 1.0, similitud_color(hsv, c)
    else:
        tam, col = parecido_tamano(ap, MODELO), parecido_hist(ap["hist"], MODELO["hist"])
        if tam <= 0:
            descartes.append((*centro_de(c), f"tam x{ap['area'] / max(MODELO['area'], 1):.1f}"))
            return None
        if MODELO.get("contorno") is not None:  # tamaño y forma del contorno guardado
            tam = 0.5 * tam + 0.5 * parecido_forma(c, MODELO)
        if col < APARIENCIA_MIN or (tam + col) / 2 < APARIENCIA_PUNTAJE_MIN:
            descartes.append((*centro_de(c), f"apariencia {col:.2f} tam {tam:.2f}"))
            return None
    return {
        "tipo": "figura", "forma": "cualquiera",
        "x": mom["m10"] / mom["m00"], "y": mom["m01"] / mom["m00"],
        "area": ap["area"], "cobertura": tam, "similitud_color": col,
        "poligono": cv2.boxPoints(cv2.minAreaRect(c)), "apariencia": ap,
    }


def desplazar(candidato, dx, dy):
    """Mueve un candidato detectado en un recorte a las coordenadas de la imagen completa."""
    candidato["x"] += dx
    candidato["y"] += dy
    for k in ("poligono", "punta"):
        if k in candidato:
            candidato[k] = candidato[k] + np.array([dx, dy], np.float32)
    return candidato


def detectar_silueta(frame_bgr, centro, radio):
    """
    Candidatos a objetivo por su forma, sin mirar el color: manchas al menos SILUETA_CONTRASTE
    más oscuras que el promedio de su entorno, con la forma del objetivo elegido. Solo se busca
    en un cuadrado de lado 2·radio alrededor de `centro` (x, y), que es la puerta del seguidor.
    """
    alto, ancho = frame_bgr.shape[:2]
    r = int(radio) + SILUETA_ENTORNO // 2 + 1  # margen para promediar el entorno en el borde
    x0, y0 = max(int(centro[0]) - r, 0), max(int(centro[1]) - r, 0)
    x1, y1 = min(int(centro[0]) + r + 1, ancho), min(int(centro[1]) + r + 1, alto)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return []

    b, g, r = cv2.split(cv2.GaussianBlur(frame_bgr[y0:y1, x0:x1], (5, 5), 0))
    brillo = cv2.max(cv2.max(b, g), r)  # el brillo (V) de HSV es el máximo de B, G y R
    entorno = cv2.blur(brillo, (SILUETA_ENTORNO, SILUETA_ENTORNO))
    # entorno - brillo, sin pasar bajo 0
    oscura = cv2.threshold(cv2.subtract(entorno, brillo), SILUETA_CONTRASTE - 1, 255, cv2.THRESH_BINARY)[1]

    candidatos = detectar_figura(oscura, []) if OBJETIVO == "figura" else detectar_triangulo(oscura, [])
    return [desplazar(c, x0, y0) for c in candidatos]


class SeguidorObjetivo:
    """
    Decide cuál de los candidatos de cada cuadro es el objetivo, usando lo visto antes:
      - Un objetivo nuevo solo se acepta tras verlo FRAMES_CONFIRMAR cuadros seguidos en
        (casi) el mismo lugar: una detección falsa de un solo cuadro no cuenta.
      - Mientras se sigue un objetivo solo se acepta el candidato más cercano a su última
        posición, dentro de una caja centrada en ella ("puerta", de lado 2·radio): no se salta
        a otra cosa aunque sea más grande. La caja se dibuja en el video. Si desaparece, se lo espera MEMORIA_S antes de buscar uno nuevo.
      - Si mientras se lo sigue no aparece por color, se lo busca por su silueta (ver
        detectar_silueta) muy cerca de su última posición y con un área parecida a la de su
        silueta medida mientras se lo veía por color. Así se lo sigue a lo más SILUETA_MAX_S
        sin ver el color; después se lo da por perdido.
    """

    def __init__(self):
        self.reiniciar()

    def reiniciar(self):
        self.pos = None        # última posición aceptada (x, y)
        self.t = 0.0           # instante de esa posición
        self.pendiente = None  # posición del candidato que se está confirmando
        self.cuenta = 0        # cuadros seguidos en que se vio
        self.t_color = 0.0     # último instante en que se lo vio por color
        self.area_sil = None   # área de su silueta, medida mientras se lo ve por color
        self.t_ref = -1e9      # instante de esa medición
        self.puertas = []      # cajas usadas en el último cuadro: (tipo, (x, y), radio), para dibujarlas
        self.origen = None     # última posición conocida o la tocada en el video: sin objetivo, se
                               # prefieren las figuras cercanas a ella
        self.t_pend = 0.0      # último instante en que se vio al candidato pendiente
        self.luz_pend = False  # si se vio su luz encendida mientras se lo confirmaba
        self.apagada_pend = False  # y si se lo vio (o esperó) con la luz apagada: un parpadeo
        self.luces = []        # luces rojas seguidas cuadro a cuadro: [x, y, desde cuándo se ven]
        self.luz = deque()     # (t, encendida) mientras se lo sigue: para medir el parpadeo

    def memoria(self):
        if OBJETIVO == "figura" and FIGURA_FORMA == "cualquiera" and PLANTILLA is not None:
            return max(MEMORIA_S, PLANTILLA_MEMORIA_S)  # se lo espera tapado (RastreoPlantilla)
        return max(MEMORIA_S, LUZ_MEMORIA_S) if LUZ_ROJA and OBJETIVO == "figura" else MEMORIA_S

    def filtrar_luces(self, candidatos, t):
        """
        Quita las luces que se ven encendidas sin parar más de LUZ_CONTINUA_MAX_S: no parpadean.
        Cada luz se asocia con la del cuadro anterior más cercana (a menos de 20 px).
        """
        nuevas, quedan = [], []
        for c in candidatos:
            if not c.get("luz"):
                quedan.append(c)
                continue
            previa = min(self.luces, key=lambda l: np.hypot(l[0] - c["x"], l[1] - c["y"]), default=None)
            desde = previa[2] if previa and np.hypot(previa[0] - c["x"], previa[1] - c["y"]) < 20 else t
            nuevas.append([c["x"], c["y"], desde])
            if t - desde <= LUZ_CONTINUA_MAX_S:
                quedan.append(c)
        self.luces = nuevas
        return quedan

    def registrar_luz(self, t, encendida):
        """Anota si en este cuadro se vio la luz del objetivo (para medir el parpadeo)."""
        self.luz.append((t, encendida))
        while self.luz and t - self.luz[0][0] > LUZ_VENTANA_S:
            self.luz.popleft()

    def parpadeo_hz(self):
        """Frecuencia del parpadeo medida en la ventana (encendidos por segundo), o None."""
        if len(self.luz) < 10 or self.luz[-1][0] - self.luz[0][0] < 0.5 * LUZ_VENTANA_S:
            return None
        estados = [e for _, e in self.luz]
        encendidos = sum(1 for a, b in zip(estados, estados[1:]) if b and not a)
        return encendidos / (self.luz[-1][0] - self.luz[0][0])

    def fijar(self, x, y, t):
        """Parte siguiendo al objeto en (x, y), elegido tocándolo en el video: sin confirmación."""
        self.pos, self.t, self.t_color = (x, y), t, t
        self.origen = (x, y)
        self.pendiente, self.cuenta = None, 0
        self.luz.clear()
        self.area_sil, self.t_ref = None, -1e9

    @staticmethod
    def _distancia(candidato, pos):
        return float(np.hypot(candidato["x"] - pos[0], candidato["y"] - pos[1]))

    @staticmethod
    def _en_caja(candidato, pos, radio):
        """True si el candidato está dentro de la caja de lado 2·radio centrada en pos."""
        return abs(candidato["x"] - pos[0]) <= radio and abs(candidato["y"] - pos[1]) <= radio

    def _mejor(self, candidatos, pos, radio):
        """
        El candidato que es el objetivo cerca de pos. Con figuras, el de mejor puntaje: la forma
        (cobertura) y la cercanía pesan más que el color; con los demás objetivos, el más cercano.
        """
        if all("cobertura" in c for c in candidatos):
            def puntaje(c):
                cercania = max(0.0, 1 - self._distancia(c, pos) / max(radio, 1.0))
                return (PESO_FORMA * min(c["cobertura"], 1.0) + PESO_CERCANIA * cercania
                        + PESO_COLOR * c.get("similitud_color", 1.0))
            return max(candidatos, key=puntaje)
        return min(candidatos, key=lambda c: self._distancia(c, pos))

    def _medir_silueta(self, silueta, elegido, t):
        """Mide (cada SILUETA_REF_S) el área de la silueta del objetivo visto por color."""
        if silueta is None or t - self.t_ref < SILUETA_REF_S:
            return
        self.t_ref = t
        radio = max(3 * np.sqrt(elegido["area"]), SILUETA_PUERTA_MIN)
        propias = [c for c in silueta((elegido["x"], elegido["y"]), radio)
                   if self._distancia(c, self.pos) <= max(np.sqrt(elegido["area"]), 6)]
        if propias:
            self.area_sil = min(propias, key=lambda c: self._distancia(c, self.pos))["area"]

    def _seguir_silueta(self, silueta, t):
        """Sin color: la silueta más cercana, con un tamaño parecido y por un tiempo limitado."""
        if silueta is None or self.area_sil is None or t - self.t_color > SILUETA_MAX_S:
            return None
        # Puerta proporcional al tamaño del objetivo, algo mayor si se perdió algún cuadro
        radio = max(SILUETA_PUERTA * np.sqrt(self.area_sil), SILUETA_PUERTA_MIN)
        radio *= min(1 + (t - self.t) / 0.1, 3)
        self.puertas.append(("silueta", self.pos, radio))
        cerca = [c for c in silueta(self.pos, radio)
                 if self._en_caja(c, self.pos, radio)
                 and 1 / SILUETA_AREA_RAZON <= c["area"] / self.area_sil <= SILUETA_AREA_RAZON]
        if not cerca:
            return None
        elegido = min(cerca, key=lambda c: self._distancia(c, self.pos))
        self.pos, self.t = (elegido["x"], elegido["y"]), t
        elegido["por_silueta"] = True
        return elegido

    def elegir(self, candidatos, t, ancho, silueta=None):
        """
        Devuelve el candidato que es el objetivo en el instante t [s], o None.
        silueta(centro, radio): si se entrega, busca candidatos por forma alrededor de centro;
        se usa solo mientras se sigue un objetivo y no aparece por color.
        """
        self.puertas = []
        if LUZ_ROJA and OBJETIVO == "figura":
            candidatos = self.filtrar_luces(candidatos, t)
        if self.pos is not None and t - self.t <= self.memoria():
            # La puerta crece con el tiempo sin verlo: pudo moverse más
            puerta = ancho * (PUERTA_BASE + PUERTA_POR_S * (t - self.t))
            self.puertas.append(("color", self.pos, puerta))
            cerca = [c for c in candidatos if self._en_caja(c, self.pos, puerta)]
            if cerca:
                elegido = self._mejor(cerca, self.pos, puerta)
                self.pos, self.t, self.t_color = (elegido["x"], elegido["y"]), t, t
                self.origen = self.pos
                self._medir_silueta(silueta, elegido, t)
                elegido["por_silueta"] = False
                return elegido
            return self._seguir_silueta(silueta, t)

        # No se sigue a nadie: confirmar al candidato más grande
        if self.pos is not None:
            self.luz.clear()
        self.pos = None
        if not candidatos:
            # Con la luz intermitente, un cuadro sin verlo no corta la confirmación
            if self.pendiente is None or t - self.t_pend > (self.memoria() if LUZ_ROJA and OBJETIVO == "figura" else 0):
                self.pendiente, self.cuenta, self.luz_pend, self.apagada_pend = None, 0, False, False
            elif self.luz_pend:
                self.apagada_pend = True  # no se ve nada donde estaba: la luz se apagó
            return None
        mayor = max(candidatos, key=lambda c: c["area"])
        if all("apariencia" in c for c in candidatos):
            # Forma cualquiera: sin otra pista, el que más se parece al modelo, no el más grande
            mayor = max(candidatos, key=lambda c: PESO_FORMA * c["cobertura"] + PESO_COLOR * c["similitud_color"])
        if self.origen is not None and all("cobertura" in c for c in candidatos):
            # Figura: se prefiere la de mejor forma cerca de donde se la vio o se la tocó
            radio = ancho * ORIGEN_RADIO
            cercanos = [c for c in candidatos if self._en_caja(c, self.origen, radio)]
            if cercanos:
                mayor = self._mejor(cercanos, self.origen, radio)
        luz_roja = LUZ_ROJA and OBJETIVO == "figura"
        if luz_roja and self.pendiente is not None:
            # Se sigue confirmando al pendiente si aparece cerca (encendido o apagado)
            radio = ancho * 2 * PUERTA_BASE
            cercanos = [c for c in candidatos if self._en_caja(c, self.pendiente, radio)]
            if cercanos:
                mayor = self._mejor(cercanos, self.pendiente, radio)
        cerca = self.pendiente is not None and self._distancia(mayor, self.pendiente) <= ancho * 2 * PUERTA_BASE
        self.cuenta = self.cuenta + 1 if cerca else 1
        if not cerca:
            self.luz_pend = self.apagada_pend = False
        if luz_roja:  # ¿se lo vio parpadear (encendido y apagado) mientras se lo confirmaba?
            r = max(np.sqrt(mayor["area"]), 0.05 * ancho)
            encendida = any(c.get("luz") and self._distancia(c, (mayor["x"], mayor["y"])) <= r for c in candidatos)
            self.luz_pend |= encendida
            self.apagada_pend |= not encendida
        self.pendiente, self.t_pend = (mayor["x"], mayor["y"]), t
        if self.cuenta < FRAMES_CONFIRMAR or (luz_roja and LUZ_EXIGIR and not (self.luz_pend and self.apagada_pend)):
            return None
        self.pos, self.t, self.t_color = self.pendiente, t, t
        self.area_sil, self.t_ref = None, -1e9  # objetivo nuevo: medir su silueta de nuevo
        self._medir_silueta(silueta, mayor, t)
        self.pendiente, self.cuenta, self.luz_pend, self.apagada_pend = None, 0, False, False
        self.luz.clear()
        mayor["por_silueta"] = False
        return mayor


def segmentar_en_caja(frame_bgr, x0, y0, x1, y1):
    """
    El objeto dentro del recuadro (x0, y0)-(x1, y1): lo que contrasta con el fondo, tomado
    como el color mediano del borde del recuadro. Se descartan las manchas cortadas por el
    borde (fondo que quedó dentro) si hay otras, y se unen las partes del objeto (p. ej. pelo
    y cara). Devuelve (contorno en coordenadas de la imagen, color BGR mediano) o None.
    """
    recorte = frame_bgr[y0:y1, x0:x1]
    h, w = recorte.shape[:2]
    if h < 8 or w < 8:
        return None
    lab = cv2.cvtColor(cv2.GaussianBlur(recorte, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    m = max(2, min(h, w) // 20)  # ancho del borde que se toma como fondo
    borde = np.concatenate([lab[:m].reshape(-1, 3), lab[-m:].reshape(-1, 3),
                            lab[:, :m].reshape(-1, 3), lab[:, -m:].reshape(-1, 3)])
    ref = np.median(borde, axis=0)
    def contraste_de(v):
        d = v - ref
        d[..., 0] *= 0.5
        return np.sqrt((d ** 2).sum(axis=-1))
    contraste = contraste_de(lab)
    # Umbral sobre lo que varía el propio fondo (ruido, luz desigual): así entra todo lo que se
    # distingue de él, también las partes de poco contraste (la piel junto al pelo). Se mide con
    # la mediana y su desviación, que no cambian si el objeto toca parte del borde.
    cb = contraste_de(borde)
    mediana = float(np.median(cb))
    umbral = max(SELECCION_CONTRASTE_MIN, mediana + 6 * float(np.median(np.abs(cb - mediana))))
    objeto = (contraste > umbral).astype(np.uint8) * 255
    objeto = cv2.morphologyEx(objeto, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    objeto = cv2.morphologyEx(objeto, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(objeto, connectivity=8)
    if n <= 1:
        return None
    partes = list(range(1, n))
    tocan = [e for e in partes if stats[e, 0] == 0 or stats[e, 1] == 0
             or stats[e, 0] + stats[e, 2] == w or stats[e, 1] + stats[e, 3] == h]
    toca_borde = len(tocan) == len(partes)  # el objeto (o lo único que hay) está cortado por el recuadro
    if not toca_borde:
        partes = [e for e in partes if e not in tocan]
    mayor = max(stats[e, cv2.CC_STAT_AREA] for e in partes)
    if mayor < SELECCION_AREA_MIN:
        return None
    partes = [e for e in partes if stats[e, cv2.CC_STAT_AREA] >= 0.1 * mayor]
    zona = np.isin(etiquetas, partes).astype(np.uint8) * 255
    if len(partes) > 1:  # unir las partes del objeto
        k = max(3, min(h, w) // 8) | 1
        zona = cv2.morphologyEx(zona, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    contornos = cv2.findContours(zona, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    contorno = max(contornos, key=cv2.contourArea)
    relleno = np.zeros((h, w), np.uint8)
    cv2.drawContours(relleno, [contorno], -1, 255, -1)
    b, g, r = (int(v) for v in np.median(recorte[relleno > 0], axis=0))
    return contorno + np.array([x0, y0], np.int32), (b, g, r), toca_borde


def segmentar_sobre_blanco(frame_bgr, x, y):
    """
    El objeto tocado sobre el fondo blanco: la mancha de "lo que no es blanco" que contiene al
    punto (o la más cercana a menos de 8 px), si está rodeada de blanco. Devuelve
    (contorno, color BGR mediano) o None.
    """
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (7, 7), 0), cv2.COLOR_BGR2HSV)
    fondo, objetos = mascara_fondo(hsv)
    objetos = cv2.morphologyEx(objetos, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(objetos, connectivity=8)
    alto, ancho = objetos.shape
    zona = etiquetas[max(y - 8, 0):y + 9, max(x - 8, 0):x + 9]
    if not zona.any():
        return None
    if etiquetas[y, x]:
        e = etiquetas[y, x]
    else:  # se tocó justo al lado: la mancha más cercana
        ys, xs = np.nonzero(zona)
        i = int(np.argmin((ys - min(y, 8)) ** 2 + (xs - min(x, 8)) ** 2))
        e = zona[ys[i], xs[i]]
    if stats[e, cv2.CC_STAT_AREA] < SELECCION_AREA_MIN or stats[e, cv2.CC_STAT_AREA] > 0.3 * alto * ancho:
        return None
    ex, ey, ew, eh = stats[e, :4]
    mancha = (etiquetas[ey:ey + eh, ex:ex + ew] == e).astype(np.uint8) * 255
    contorno = max(cv2.findContours(mancha, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                                    offset=(int(ex), int(ey)))[0], key=cv2.contourArea)
    if rodeado_de_blanco(contorno, fondo) < FONDO_RODEADO_MIN:
        return None
    b, g, r = (int(v) for v in np.median(frame_bgr[ey:ey + eh, ex:ex + ew][mancha > 0], axis=0))
    return contorno, (b, g, r)


def segmentar_objeto(frame_bgr, x, y):
    """
    Zona del objeto que contiene al punto (x, y): se rellena desde ahí el color parecido (Lab)
    con tolerancias cada vez más amplias y se queda la más amplia que no se escapa al fondo
    (no toca el borde del cuadrado de búsqueda, salvo donde coincide con el de la imagen).
    Devuelve (contorno en coordenadas de la imagen, color BGR mediano) o None.
    Con FONDO_BLANCO se intenta antes separar el objeto del fondo blanco.
    """
    if FONDO_BLANCO:
        objeto = segmentar_sobre_blanco(frame_bgr, x, y)
        if objeto is not None:
            return objeto
    alto, ancho = frame_bgr.shape[:2]
    m = SELECCION_VENTANA // 2
    x0, y0, x1, y1 = max(x - m, 0), max(y - m, 0), min(x + m + 1, ancho), min(y + m + 1, alto)
    recorte = frame_bgr[y0:y1, x0:x1]
    lab = cv2.medianBlur(cv2.cvtColor(cv2.GaussianBlur(recorte, (5, 5), 0), cv2.COLOR_BGR2LAB), 5)
    h, w = lab.shape[:2]
    bordes = [x0 > 0, x1 < ancho, y0 > 0, y1 < alto]  # izquierda, derecha, arriba, abajo interiores
    kernel = np.ones((5, 5), np.uint8)

    mejor = None
    for tol in SELECCION_TOL:
        relleno = np.zeros((h + 2, w + 2), np.uint8)
        cv2.floodFill(lab, relleno, (x - x0, y - y0), 0, tol, tol,
                      4 | cv2.FLOODFILL_FIXED_RANGE | cv2.FLOODFILL_MASK_ONLY | (255 << 8))
        zona = cv2.morphologyEx(relleno[1:-1, 1:-1], cv2.MORPH_CLOSE, kernel)
        se_escapa = ((bordes[0] and zona[:, 0].any()) or (bordes[1] and zona[:, -1].any())
                     or (bordes[2] and zona[0, :].any()) or (bordes[3] and zona[-1, :].any()))
        if se_escapa or cv2.countNonZero(zona) > 0.5 * h * w:
            break  # con esta tolerancia ya se mezcla con el fondo: vale la anterior
        if cv2.countNonZero(zona) >= SELECCION_AREA_MIN:
            mejor = zona
    if mejor is None:
        return None

    contornos = cv2.findContours(mejor, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    contorno = max(contornos, key=cv2.contourArea)
    b, g, r = (int(v) for v in np.median(recorte[mejor > 0], axis=0))
    return contorno + np.array([x0, y0], np.int32), (b, g, r)


def clasificar_forma(contorno):
    """
    Forma aproximada del contorno: la figura (círculo, triángulo o cuadrado) que mejor llena,
    medido como área del contorno / área de la figura más chica de esa forma que lo encierra.
    Devuelve (forma, {forma: llenado}).
    """
    area = cv2.contourArea(contorno)
    (_, _), r = cv2.minEnclosingCircle(contorno)
    area_tri, _ = cv2.minEnclosingTriangle(cv2.convexHull(contorno))
    lado1, lado2 = cv2.minAreaRect(contorno)[1]
    razon = min(lado1, lado2) / max(lado1, lado2) if max(lado1, lado2) > 0 else 0.0
    llenado = {
        "circulo": area / (np.pi * r * r) if r > 0 else 0.0,
        "triangulo": area / area_tri if area_tri > 0 else 0.0,
        # Un rectángulo alargado no es un cuadrado: se castiga según cuánto se aleja
        "cuadrado": area / (lado1 * lado2) * min(1.0, razon / (1 - CUADRADO_TOL)) if lado1 * lado2 > 0 else 0.0,
    }
    llenado = {k: round(float(min(v, 1.0)), 3) for k, v in llenado.items()}
    return max(llenado, key=llenado.get), llenado


def calcular_error(x, y, ancho, alto, fov):
    """
    Error del objetivo respecto al centro de la imagen, en px y en grados.
    Convención (igual que lqr_pan_tilt.py): ex + hacia la derecha, ey + hacia abajo.
    """
    ex = x - ancho / 2
    ey = y - alto / 2
    f_x = (ancho / 2) / np.tan(np.radians(fov[0] / 2))  # focal en píxeles
    f_y = (alto / 2) / np.tan(np.radians(fov[1] / 2))
    return ex, ey, float(np.degrees(np.arctan(ex / f_x))), float(np.degrees(np.arctan(ey / f_y)))


FUENTE = cv2.FONT_HERSHEY_SIMPLEX


def etiqueta(frame, texto, x, y, escala, grosor):
    """Texto blanco sobre un fondo oscurecido. (x, y) = esquina superior izquierda."""
    (tw, th), base = cv2.getTextSize(texto, FUENTE, escala, grosor)
    m = 3 * grosor
    alto, ancho = frame.shape[:2]
    x = int(min(max(x, 0), ancho - tw - 2 * m))
    y = int(min(max(y, 0), alto - th - base - 2 * m))
    frame[y:y + th + base + 2 * m, x:x + tw + 2 * m] //= 2
    cv2.putText(frame, texto, (x + m, y + m + th), FUENTE, escala, (255, 255, 255), grosor, cv2.LINE_AA)


def dibujar(frame, objetivo, error, fps, mascara=None, descartes=(), puertas=()):
    alto, ancho = frame.shape[:2]
    cx, cy = ancho // 2, alto // 2
    g = max(1, round(ancho / 640))  # grosor proporcional a la resolución

    if mascara is not None:
        # Píxeles que cuentan como del color del objetivo, en celeste: para ajustar tono, saturación y brillo
        rojos = mascara > 0
        frame[rojos] = frame[rojos] // 3 + np.array([170, 170, 0], np.uint8)
        # Manchas rechazadas por su forma, con el valor que no cumplió
        for x, y, motivo in descartes:
            etiqueta(frame, motivo, x + 8 * g, y - 8 * g, 0.4 * g, g)

    cv2.drawMarker(frame, (cx, cy), (220, 220, 220), cv2.MARKER_CROSS, 24 * g, g)

    # Puertas del seguidor: solo los candidatos dentro de la caja pueden ser el objetivo.
    # Verde: se lo encontró en este cuadro · amarillo: no se lo encontró y la caja crece
    # mientras se lo espera · naranjo: caja chica donde se busca su silueta.
    for tipo, (px, py), radio in puertas:
        if tipo == "silueta":
            color_caja = (0, 140, 255)
        elif tipo == "prediccion":  # objeto tapado: se lo busca donde debería ir
            color_caja = (255, 200, 0)
        else:
            color_caja = (120, 220, 120) if objetivo else (0, 220, 255)
        r = int(round(radio))
        p0 = (int(round(px)) - r, int(round(py)) - r)
        cv2.rectangle(frame, p0, (p0[0] + 2 * r, p0[1] + 2 * r), color_caja, g, cv2.LINE_AA)
        if tipo == "prediccion":
            cv2.putText(frame, "prediccion", (max(p0[0], 0) + 3 * g, max(p0[1], 0) + 12 * g), FUENTE,
                        0.4 * g, color_caja, g, cv2.LINE_AA)
        if tipo == "color":
            cv2.putText(frame, "puerta", (max(p0[0], 0) + 3 * g, max(p0[1], 0) + 12 * g), FUENTE,
                        0.4 * g, color_caja, g, cv2.LINE_AA)

    if objetivo:
        x, y = int(round(objetivo["x"])), int(round(objetivo["y"]))
        largo = max(np.hypot(x - cx, y - cy), 1)
        cv2.arrowedLine(frame, (cx, cy), (x, y), (0, 220, 255), g, cv2.LINE_AA,
                        tipLength=min(0.3, 12 * g / largo))
        # Magenta: visto por color · naranjo: seguido solo por su silueta
        color = (0, 140, 255) if objetivo.get("por_silueta") else (255, 0, 255)
        if "radio" in objetivo:  # láser o figura circular: su círculo envolvente
            r = int(round(objetivo["radio"]))
            cv2.circle(frame, (x, y), r, color, 2 * g, cv2.LINE_AA)
            x_min, x_max = x - r, x + r
        else:  # triángulo o cuadrado envolvente
            poli = np.round(objetivo["poligono"]).astype(np.int32)
            cv2.polylines(frame, [poli], True, color, 2 * g, cv2.LINE_AA)
            if "punta" in objetivo:
                px, py = (int(round(v)) for v in objetivo["punta"])
                cv2.circle(frame, (px, py), 4 * g, (255, 255, 0), -1)  # punta del triángulo
            x_min, x_max = int(poli[:, 0].min()), int(poli[:, 0].max())
        cv2.circle(frame, (x, y), 3 * g, color, -1)

        # El texto va a la derecha del objetivo, o a la izquierda si no cabe
        texto = f"({error[0]:+.0f}, {error[1]:+.0f}) px" + ("  silueta" if objetivo.get("por_silueta") else "")
        if objetivo.get("parcial"):
            texto += "  parcial"
        if objetivo.get("parpadeo_hz") is not None:
            texto += f"  luz {objetivo['parpadeo_hz']:.1f} Hz"
        tw = cv2.getTextSize(texto, FUENTE, 0.5 * g, g)[0][0] + 6 * g
        tx = x_max + 6 if x_max + 6 + tw < ancho else x_min - 6 - tw
        etiqueta(frame, texto, tx, y - 10 * g, 0.5 * g, g)

    etiqueta(frame, f"{ancho}x{alto}  {fps:.1f} FPS", 6, 6, 0.55 * g, g)


# ---------------- UART ----------------
def abrir_uart():
    """Abre el puerto serie. Si falla, la interfaz sigue funcionando sin enviar."""
    try:
        return serial.Serial(UART_PUERTO, UART_BAUDIOS, timeout=0, write_timeout=0.01)
    except serial.SerialException as e:
        print(f"UART no disponible ({e}): no se enviarán los errores")
        return None


def enviar_uart(uart, etapa, ex, ey):
    """
    Envía la etapa y la parte entera de ex y ey [px] en binario, en un paquete de 6 bytes:
        0xAA | etapa (0x01..0x04) | ex (int16) | ey (int16)   — little-endian, con signo
    El 0xAA permite al receptor sincronizarse con el inicio de cada paquete y el
    segundo byte de la cabecera le indica la etapa del programa.
    """
    escribir_uart(uart, struct.pack("<BBhh", UART_CABECERA, etapa, int(ex), int(ey)))


def paquete_parametros():
    """
    Paquete de 13 bytes con los parámetros del control:
        0xAA | 0x10 | omegaMax | KpPan | KiPan | KpTilt | KiTilt | suma
    Cada valor es un uint16 little-endian en milésimas (2500 = 2.5). `suma` es la suma, módulo
    256, de los 11 bytes anteriores (desde el 0x10): la ESP descarta el paquete si no coincide.
    """
    valores = [round(v * 1000) for v in (OMEGA_MAX, KP_PAN, KI_PAN, KP_TILT, KI_TILT)]
    cuerpo = struct.pack("<B5H", UART_TIPO_PARAMETROS, *valores)
    return bytes([UART_CABECERA]) + cuerpo + bytes([sum(cuerpo) & 0xFF])


def escribir_uart(uart, datos):
    if uart is None:
        return
    try:
        uart.write(datos)
    except serial.SerialTimeoutException:
        pass  # buffer lleno: se descarta este paquete para no frenar el video


def bucle_video():
    """
    Dibuja y codifica en JPEG el cuadro más reciente que dejó la detección. Va en su propio
    hilo: si no alcanza a procesar todos los cuadros se salta los intermedios, sin atrasar
    a la detección ni a la UART.
    """
    global ultimo_jpg, id_video, info_video, cuadro_video

    publicados = deque()  # instantes de publicación del último segundo
    while True:
        with hay_cuadro:
            hay_cuadro.wait_for(lambda: cuadro_video is not None)
            frame, objetivo, error, fps, mascara, descartes, puertas = cuadro_video
            cuadro_video = None

        t_ini = time.perf_counter()
        frame = frame.copy()  # el original queda sin dibujar en ultimo_frame
        dibujar(frame, objetivo, error, fps, mascara, descartes, puertas)
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_CALIDAD])
        t_fin = time.perf_counter()
        if ok:
            publicados.append(t_fin)
            while t_fin - publicados[0] > 1.0:
                publicados.popleft()
            fps_video = (len(publicados) - 1) / (t_fin - publicados[0]) if len(publicados) > 1 else 0.0
            with lock:
                ultimo_jpg = jpg.tobytes()
                id_video += 1
                info_video = {"jpg_kb": round(len(jpg) / 1024, 1), "fps_video": round(fps_video, 1),
                              "video_ms": round((t_fin - t_ini) * 1000, 1)}
                nuevo_frame.notify_all()

        # No más de VIDEO_FPS_MAX: el resto del tiempo queda libre para la detección
        espera = 1.0 / VIDEO_FPS_MAX - (time.perf_counter() - t_ini)
        if espera > 0:
            time.sleep(espera)


def bucle_camara():
    global id_frame, estado, etapa, cuadro_video, ultimo_frame, seleccion

    camara = CamaraPi()
    uart = abrir_uart()
    t0 = time.time()
    t_parametros = 0.0  # último envío de los parámetros del control
    seguidor = SeguidorObjetivo()
    rastreo = RastreoPlantilla()
    tipo_seguido = OBJETIVO
    ev_aplicado = 0.0
    exposicion_fija = False
    llegadas = deque()  # instantes de llegada del último segundo

    while True:
        frame, meta = camara.leer()
        t = time.time()
        t_ini = time.perf_counter()

        llegadas.append(t)
        while t - llegadas[0] > 1.0:
            llegadas.popleft()
        fps = (len(llegadas) - 1) / (t - llegadas[0]) if len(llegadas) > 1 else 0.0

        frame = np.ascontiguousarray(frame)
        alto, ancho = frame.shape[:2]

        if EXPOSICION_EV != ev_aplicado:
            ev_aplicado = EXPOSICION_EV
            camara.fijar_ev(ev_aplicado)
        if OBJETIVO != tipo_seguido:  # se eligió otro objetivo: se olvida al anterior
            tipo_seguido = OBJETIVO
            seguidor.reiniciar()
            rastreo.reiniciar()
        with lock:  # objeto tocado en el video: el seguimiento parte desde ahí
            elegido, seleccion = seleccion, None
        if elegido is not None:
            seguidor.fijar(*elegido, t)
            rastreo.reiniciar(elegido, t)

        gris = None
        if OBJETIVO == "figura" and FIGURA_FORMA == "cualquiera" and PLANTILLA is not None:
            # Forma libre con plantilla: se lo busca por su imagen, cerca de donde se lo sigue
            # (las manchas sobre el fondo no se usan: no hace falta calcularlas)
            gris = frame
            mascara, descartes = np.zeros(frame.shape[:2], np.uint8), []
            candidatos = rastreo.buscar(frame, t, ancho, alto)
        else:
            candidatos, mascara, descartes = detectar(frame)
        # La silueta sirve para el avión y la figura (el láser es más claro que su entorno, no más oscuro)
        silueta = None
        if SILUETA_ACTIVA and OBJETIVO != "laser" and gris is None:  # con plantilla no hace falta
            silueta = lambda centro, radio: detectar_silueta(frame, centro, radio)
        objetivo = seguidor.elegir(candidatos, t, ancho, silueta)
        if objetivo and OBJETIVO == "figura" and FIGURA_FORMA == "cualquiera":
            actualizar_modelo(objetivo)
            if gris is not None:
                rastreo.actualizar(frame, objetivo, t)
        if gris is not None and not objetivo and rastreo.prediccion is not None:
            seguidor.puertas.append(("prediccion", *rastreo.prediccion))  # dónde se lo espera tapado
        if not objetivo and seguidor.pos is not None and OBJETIVO == "figura" and LUZ_ROJA:
            seguidor.registrar_luz(t, False)  # se lo espera sin verlo: la luz está apagada
        if objetivo and OBJETIVO == "figura" and LUZ_ROJA:
            # Luz encendida si hay una luz cerca del objetivo (la figura y la luz pueden verse a la vez)
            r = max(np.sqrt(objetivo["area"]), 0.05 * ancho)
            seguidor.registrar_luz(t, any(c.get("luz") and seguidor._distancia(c, (objetivo["x"], objetivo["y"])) <= r
                                          for c in candidatos))
            objetivo["parpadeo_hz"] = seguidor.parpadeo_hz()
        error = calcular_error(objetivo["x"], objetivo["y"], ancho, alto, meta["fov"]) if objetivo else None

        # Búsqueda -> Seguimiento apenas aparece el objetivo (ya confirmado por el seguidor)
        with lock:
            if etapa == BUSQUEDA and objetivo:
                etapa = SEGUIMIENTO
                print("Objetivo detectado: Búsqueda -> Seguimiento")
            etapa_frame = etapa

        # Exposición y balance de blancos fijos mientras se sigue al objetivo (efecto desde el
        # próximo cuadro); automáticos en las demás etapas
        fijar = FIJAR_EXPOSICION and etapa_frame == SEGUIMIENTO
        if fijar != exposicion_fija and hasattr(camara, "fijar_exposicion"):
            camara.fijar_exposicion(fijar)
            exposicion_fija = fijar

        # La UART va antes de dibujar y codificar el JPEG, para no atrasar el control de la ESP
        ex, ey = (round(error[0], 1), round(error[1], 1)) if error else (None, None)
        # Parámetros del control: apenas cambian en la página y además cada PERIODO_PARAMETROS
        if parametros_cambiados.is_set() or t - t_parametros >= PERIODO_PARAMETROS:
            parametros_cambiados.clear()
            t_parametros = t
            escribir_uart(uart, paquete_parametros())

        if etapa_frame != SEGUIMIENTO:
            # Detenido, Calibrar y Búsqueda: se informa la etapa en cada frame, con error 0
            enviar_uart(uart, etapa_frame, 0, 0)
        elif error:
            # Seguimiento: solo con objetivo a la vista (la ESP detecta su pérdida por timeout)
            enviar_uart(uart, etapa_frame, ex, ey)

        # El dibujo y el JPEG los hace bucle_video con el cuadro más reciente
        ultimo_frame = frame
        with hay_cuadro:
            cuadro_video = (frame, objetivo, error, fps, mascara if VER_MASCARA else None,
                            descartes if VER_MASCARA else (), list(seguidor.puertas))
            hay_cuadro.notify()
        proc_ms = (time.perf_counter() - t_ini) * 1000

        nuevo_estado = {
            **camara.info,
            "etapa": etapa_frame,
            "detectado": objetivo is not None,
            "por_silueta": bool(objetivo and objetivo.get("por_silueta")),
            "parpadeo_hz": round(objetivo["parpadeo_hz"], 2) if objetivo and objetivo.get("parpadeo_hz") is not None else None,
            "x": round(objetivo["x"], 1) if objetivo else None,
            "y": round(objetivo["y"], 1) if objetivo else None,
            "objetivo": OBJETIVO,
            # Según el tipo de objetivo: base, altura y proporción (triángulo), radio y
            # circularidad (láser) o cobertura y radio (figura)
            **{k: round(objetivo[k], n) if objetivo and k in objetivo else None
               for k, n in (("base", 1), ("altura", 1), ("proporcion", 2), ("radio", 1),
                            ("circularidad", 2), ("cobertura", 2))},
            "ex": ex,
            "ey": ey,
            "ex_deg": round(error[2], 2) if error else None,
            "ey_deg": round(error[3], 2) if error else None,
            "e_mag": round(float(np.hypot(error[0], error[1])), 1) if error else None,
            "fps": round(fps, 1),
            "fps_nominal": round(meta["fps_nominal"], 1) if meta["fps_nominal"] else None,
            "proc_ms": round(proc_ms, 1),
            "ancho": ancho,
            "alto": alto,
            "recorte": meta["recorte"],
            "fov": [round(float(v), 1) for v in meta["fov"]],
            "jpeg_calidad": JPEG_CALIDAD,
        }

        with lock:
            id_frame += 1
            estado = {**nuevo_estado, **info_video}
            historial.append([id_frame, round(t - t0, 3), objetivo is not None, ex, ey, round(fps, 1)])


# ---------------- Servidor web ----------------
app = Flask(__name__)

PAGINA = r"""<!doctype html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Interfaz de seguimiento</title>
<style>
:root{
  color-scheme:dark;
  --bg:#0f0f0e; --surface:#1a1a19; --border:#2e2e2b; --grid:#2a2a28;
  --text:#f0efec; --text-2:#c3c2b7; --muted:#8b8a82;
  --s1:#3987e5; --s2:#d95926;
  --good:#0ca30c; --critical:#d03b3b;
}
@media (prefers-color-scheme: light){
  :root{
    color-scheme:light;
    --bg:#f3f3f1; --surface:#fcfcfb; --border:#dddcd7; --grid:#e8e7e3;
    --text:#0b0b0b; --text-2:#52514e; --muted:#7a7974;
    --s1:#2a78d6; --s2:#eb6834;
  }
}
*{box-sizing:border-box}
body{margin:0;padding:16px;background:var(--bg);color:var(--text);
     font:14px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:16px}
h1{font-size:18px;font-weight:600;margin:0 auto 0 0}
.pill{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;
      border:1px solid var(--border);background:var(--surface);font-size:13px;white-space:nowrap}
.dot{width:8px;height:8px;border-radius:50%;background:var(--muted)}
.ico{font-weight:700}
.ok{color:var(--good)} .no{color:var(--critical)}
.dot.ok{background:var(--good)} .dot.no{background:var(--critical)}
.grid{display:grid;grid-template-columns:minmax(0,1.6fr) minmax(300px,1fr);gap:16px;align-items:start}
.col{display:flex;flex-direction:column;gap:16px;min-width:0}
@media (max-width:900px){.grid{grid-template-columns:minmax(0,1fr)}}
.card{background:var(--surface);border:1px solid var(--border);border-radius:8px;padding:14px 16px;min-width:0}
.card h2{display:flex;justify-content:space-between;align-items:baseline;gap:8px;margin:0 0 12px;
         font-size:12px;font-weight:600;letter-spacing:.05em;text-transform:uppercase;color:var(--text-2)}
.card h2 span{font-weight:400;letter-spacing:0;text-transform:none;color:var(--muted)}
#video{display:block;width:100%;aspect-ratio:4/3;object-fit:contain;background:#000;border-radius:6px}
.num{font-variant-numeric:tabular-nums}
.kpis{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px;margin-bottom:12px}
.kpi .lbl{display:block;font-size:12px;color:var(--muted)}
.kpi b{display:block;font-size:20px;font-weight:600;font-variant-numeric:tabular-nums;white-space:nowrap}
.kpi small{color:var(--text-2);font-variant-numeric:tabular-nums}
.sw{display:inline-block;width:12px;height:3px;border-radius:2px;vertical-align:middle;margin-right:6px}
#mira{display:block;width:100%;aspect-ratio:4/3;max-height:280px}
.nota{margin:8px 0 0;font-size:12px;color:var(--muted)}
.hero{display:flex;align-items:baseline;gap:6px}
.hero b{font-size:40px;font-weight:600;line-height:1.1;font-variant-numeric:tabular-nums}
.hero span{color:var(--muted)}
.sub{color:var(--text-2);font-size:13px;margin:4px 0 10px}
.sub b{font-weight:600;color:var(--text);font-variant-numeric:tabular-nums}
.tabla{display:grid;grid-template-columns:auto 1fr;gap:6px 16px;margin:0}
.tabla dt{color:var(--muted)}
.tabla dd{margin:0;font-variant-numeric:tabular-nums}
.leyenda{display:flex;gap:16px;font-size:12px;color:var(--text-2);margin-bottom:6px}
.chart-wrap{position:relative}
.chart{display:block;width:100%;height:220px;touch-action:none}
.chart.small{height:110px}
.tip{position:absolute;top:4px;pointer-events:none;background:var(--surface);border:1px solid var(--border);
     border-radius:6px;padding:6px 8px;font-size:12px;white-space:nowrap;
     box-shadow:0 4px 12px rgba(0,0,0,.25);font-variant-numeric:tabular-nums}
.tip .t{color:var(--muted);margin-bottom:2px}
#ajustes{margin-top:16px}
.campos{display:flex;flex-wrap:wrap;gap:16px;align-items:flex-end}
.campo{display:flex;flex-direction:column;gap:4px;min-width:180px}
.campo span{font-size:12px;color:var(--muted)}
.campo input{font:inherit;font-variant-numeric:tabular-nums;color:var(--text);background:var(--bg);
             border:1px solid var(--border);border-radius:6px;padding:6px 8px;width:100%}
.campo small{font-size:12px;color:var(--text-2);font-variant-numeric:tabular-nums}
.botones{display:flex;gap:8px}
button{font:inherit;padding:6px 14px;border-radius:6px;border:1px solid var(--border);
       background:var(--surface);color:var(--text);cursor:pointer}
button.principal{background:var(--s1);border-color:var(--s1);color:#fff}
fieldset{border:0;padding:0;margin:0;min-width:0;display:flex;flex-direction:column;gap:16px}
fieldset:disabled{opacity:.55}
fieldset:disabled button,fieldset:disabled input{cursor:not-allowed}
.opciones{display:flex;flex-wrap:wrap;gap:8px}
.opciones button.activa{background:var(--s1);border-color:var(--s1);color:#fff;font-weight:600}
.campo input[type=color]{height:34px;padding:2px;cursor:pointer}
.grupo{margin:16px 0;padding:12px 16px 16px;border:1px solid var(--border);border-radius:8px}
.grupo[hidden]{display:none}
.grupo h3{font-size:14px;margin:0 0 12px}
.grupo .nota{margin:12px 0 0}
.grupo .campos + .campos{margin-top:12px}
.aviso{color:var(--critical)}
#video.muestrear{cursor:crosshair;touch-action:none}
.video-caja{position:relative}
#recuadro{position:absolute;border:2px dashed #ff3df5;background:rgba(255,61,245,.12);pointer-events:none;display:none}
#etapas{margin-bottom:16px}
#control{margin-top:16px}
.casilla{display:flex;align-items:center;gap:8px;margin-bottom:12px;font-size:13px;color:var(--text-2)}
#control fieldset{margin-top:16px}
.etapas{display:flex;flex-wrap:wrap;gap:8px}
.etapas button{padding:8px 18px}
.etapas button:disabled{cursor:default;opacity:.55}
.etapas button.activa{background:var(--s1);border-color:var(--s1);color:#fff;font-weight:600;opacity:1}
</style></head><body>
<header>
  <h1>Interfaz de seguimiento</h1>
  <span class="pill" id="estado"><span class="ico">…</span> Esperando datos</span>
  <span class="pill"><span class="dot" id="conn-dot"></span><span id="conn">Conectando</span></span>
</header>

<section class="card" id="etapas">
  <h2>Etapa del programa <span>Seguimiento se activa sola al detectar el objetivo durante la búsqueda</span></h2>
  <div class="etapas">
    <button type="button" data-etapa="1">1 · Detenido</button>
    <button type="button" data-etapa="2">2 · Calibrar</button>
    <button type="button" data-etapa="3">3 · Búsqueda</button>
    <button type="button" data-etapa="4" disabled title="Automática: no se elige a mano">4 · Seguimiento</button>
  </div>
  <p class="nota" id="etapa-msg"></p>
</section>

<div class="grid">
  <div class="col">
    <section class="card">
      <h2>Video en tiempo real <span class="num" id="tag-res">—</span></h2>
      <div class="video-caja">
        <img id="video" src="/video" alt="Video de la cámara con el objetivo detectado" draggable="false">
        <div id="recuadro"></div>
      </div>
      <p class="nota">Cruz = centro de la imagen · contorno magenta = objetivo · naranjo = seguido solo por su silueta ·
        caja «puerta» = zona alrededor de la posición anterior donde se acepta al objetivo
        (verde: encontrado · amarillo: se lo espera y crece · naranja: búsqueda por silueta) · flecha = error de posición · celeste = píxeles que cuentan como del color del objetivo (con la máscara activada)</p>
    </section>
    <section class="card">
      <h2>Error de posición vs tiempo <span>últimos 10 s</span></h2>
      <div class="leyenda">
        <span><i class="sw" style="background:var(--s1)"></i>e<sub>x</sub> horizontal</span>
        <span><i class="sw" style="background:var(--s2)"></i>e<sub>y</sub> vertical</span>
      </div>
      <div class="chart-wrap"><canvas id="g-error" class="chart"></canvas><div class="tip" hidden></div></div>
    </section>
  </div>

  <div class="col">
    <section class="card">
      <h2>Error de posición <span>respecto al centro</span></h2>
      <div class="kpis">
        <div class="kpi"><span class="lbl"><i class="sw" style="background:var(--s1)"></i>e<sub>x</sub></span>
          <b id="ex">—</b><small id="ex-deg">—</small></div>
        <div class="kpi"><span class="lbl"><i class="sw" style="background:var(--s2)"></i>e<sub>y</sub></span>
          <b id="ey">—</b><small id="ey-deg">—</small></div>
        <div class="kpi"><span class="lbl">|e|</span>
          <b id="em">—</b><small id="pos">—</small></div>
      </div>
      <canvas id="mira"></canvas>
      <p class="nota">x+ derecha, y+ abajo · grados según el campo de visión efectivo</p>
    </section>

    <section class="card">
      <h2>FPS de la detección</h2>
      <div class="hero"><b id="fps">—</b><span>FPS medidos</span></div>
      <div class="sub">Nominal cámara <b id="fps-nom">—</b> · Detección <b id="proc">—</b> ms/frame</div>
      <div class="sub">Video del dashboard <b id="fps-video">—</b> FPS · <b id="video-ms">—</b> ms/frame</div>
      <div class="chart-wrap"><canvas id="g-fps" class="chart small"></canvas><div class="tip" hidden></div></div>
    </section>

    <section class="card">
      <h2>Definición de la imagen</h2>
      <dl class="tabla">
        <dt>Resolución recibida</dt><dd id="res">—</dd>
        <dt>Píxeles</dt><dd id="mp">—</dd>
        <dt>Sensor</dt><dd id="sensor">—</dd>
        <dt>Modo del sensor</dt><dd id="modo">—</dd>
        <dt>Recorte del sensor</dt><dd id="recorte">—</dd>
        <dt>Campo de visión</dt><dd id="fov">—</dd>
        <dt>JPEG enviado</dt><dd id="jpg">—</dd>
        <dt>Fuente</dt><dd id="fuente">—</dd>
      </dl>
    </section>
  </div>
</div>

<section class="card" id="control">
  <h2>Control de los motores <span>se envían a la ESP al guardarlos</span></h2>
  <form id="form-omega" class="campos">
    <label class="campo"><span>Velocidad máxima (OMEGA_MAX) [rad/s]</span>
      <input type="number" id="omega-max" min="0.1" max="10" step="0.05" required>
      <small id="omega-grados">—</small></label>
    <div class="botones"><button type="submit" class="principal">Aplicar</button></div>
  </form>
  <p class="nota">La velocidad máxima se puede cambiar en cualquier etapa; las ganancias, solo en la etapa Calibrar.</p>
  <fieldset class="solo-calibrar" disabled>
    <form id="form-ganancias" class="campos">
      <label class="campo"><span>Pan · Kp [1/s]</span>
        <input type="number" id="kp-pan" min="0" max="50" step="0.01" required></label>
      <label class="campo"><span>Pan · Ki [1/s²]</span>
        <input type="number" id="ki-pan" min="0" max="50" step="0.01" required></label>
      <label class="campo"><span>Tilt · Kp [1/s]</span>
        <input type="number" id="kp-tilt" min="0" max="50" step="0.01" required></label>
      <label class="campo"><span>Tilt · Ki [1/s²]</span>
        <input type="number" id="ki-tilt" min="0" max="50" step="0.01" required></label>
      <div class="botones"><button type="submit" class="principal">Guardar ganancias</button></div>
    </form>
  </fieldset>
  <p class="nota" id="control-msg"></p>
</section>

<section class="card" id="ajustes">
  <h2>Calibración <span id="ajustes-estado">solo se puede modificar en la etapa Calibrar</span></h2>
  <label class="casilla"><input type="checkbox" id="ver-mascara">
    Ver en el video los píxeles que cuentan como del color del objetivo y por qué se descarta cada mancha
    (se puede activar en cualquier etapa)</label>
  <fieldset class="solo-calibrar" disabled>
    <div class="campo"><span>Objetivo a seguir</span>
      <div class="opciones" id="objetivos">
        <button type="button" data-objetivo="triangulo">Figura triangular</button>
        <button type="button" data-objetivo="laser">Círculo del láser</button>
        <button type="button" data-objetivo="figura">Figura de otro color</button>
      </div></div>
    <p class="nota">Solo se muestran los parámetros del objetivo elegido. Cada objetivo guarda su propia
      configuración (color, brillo, exposición, forma…): cambiar la de uno no afecta a los otros.</p>

    <form id="form-ajustes">
      <div class="grupo" data-objetivos="triangulo">
        <h3>Figura triangular (avión)</h3>
        <div class="campos">
          <label class="campo"><span>Área mínima (AREA_MIN) [px²]</span>
            <input type="number" id="area-min" min="1" step="1" required>
            <small>Manchas rojas más pequeñas se descartan</small></label>
          <label class="campo"><span>Tolerancia de proporción (PROPORCION_TOL)</span>
            <input type="number" id="prop-tol" min="0.01" max="1" step="0.01" required>
            <small id="rango-prop">—</small></label>
          <label class="campo"><span>Relleno mínimo (RELLENO_MIN)</span>
            <input type="number" id="relleno-min" min="0.3" max="1" step="0.01" required>
            <small>parte del triángulo envolvente que llena el objetivo · subirlo puede descartar al avión</small></label>
          <label class="campo"><span>Ocupación máxima (OCUPACION_MAX)</span>
            <input type="number" id="ocupacion-max" min="0.3" max="1" step="0.01" required>
            <small>parte del rectángulo envolvente · avión cerca ≈ 0,55, lejos (~15 px) hasta ≈ 0,80 · óvalos ≈ 0,79</small></label>
          <label class="campo"><span>Tolerancia de lados (ISOSCELES_TOL)</span>
            <input type="number" id="isosceles-tol" min="0.01" max="1" step="0.01" required>
            <small>diferencia aceptada entre los dos lados largos · subirla si el avión se ve chico</small></label>
        </div>
        <p class="nota">Etiquetas sobre una mancha roja descartada: «relleno» está bajo el relleno mínimo ·
          «rect» ocupa más que la ocupación máxima de su rectángulo (óvalos y rectángulos) ·
          «b/h» es su proporción base/altura, fuera de la tolerancia · «lados» son sus dos lados largos, muy distintos.
          Las manchas más chicas que el área mínima no llevan etiqueta.</p>
      </div>

      <div class="grupo" data-objetivos="laser">
        <h3>Círculo del láser</h3>
        <div class="campos">
          <label class="campo"><span>Área mínima (AREA_MIN_LASER) [px²]</span>
            <input type="number" id="area-min-laser" min="1" step="1" required>
            <small>Manchas rojas más pequeñas se descartan</small></label>
          <label class="campo"><span>Circularidad mínima (CIRCULARIDAD_MIN)</span>
            <input type="number" id="circ-min" min="0.01" max="1" step="0.01" required>
            <small>1 = círculo perfecto</small></label>
        </div>
        <p class="nota">Etiqueta sobre una mancha roja descartada: «circularidad» está bajo la mínima.</p>
      </div>

      <div class="grupo" data-objetivos="triangulo laser">
        <h3>Color rojo</h3>
        <div class="campos">
          <label class="campo"><span>Tono máximo (TONO_MAX)</span>
            <input type="number" id="tono-max" min="0" max="15" step="1" required>
            <small>0 a 15 · sobre ~7 empieza a entrar la piel</small></label>
          <label class="campo"><span>Saturación mínima (SAT_MIN)</span>
            <input type="number" id="sat-min" min="0" max="255" step="1" required>
            <small>0 a 255 · avión ≈ 200, labios y piel hasta ≈ 157 · los bordes aceptan hasta 50 menos</small></label>
        </div>
      </div>

      <div class="grupo" data-objetivos="figura">
        <h3>Figura de otro color</h3>
        <div class="campos">
          <div class="campo"><span>Forma</span>
            <div class="opciones" id="formas">
              <button type="button" data-forma="circulo">Círculo</button>
              <button type="button" data-forma="triangulo">Triángulo</button>
              <button type="button" data-forma="cuadrado">Cuadrado</button>
              <button type="button" data-forma="cualquiera">Cualquiera</button>
            </div></div>
          <label class="campo"><span>Color</span>
            <input type="color" id="figura-color">
            <small id="figura-hsv">—</small></label>
        </div>
        <p class="nota">Arrastrar sobre el video dibuja un recuadro alrededor del objeto (o tocarlo lo
          selecciona): dentro del recuadro se separa el objeto del fondo por contraste, se guardan su forma
          aproximada, su tamaño y su posición, se toma su color y el seguimiento parte desde ahí. Si no se parece a ninguna figura (un rostro, una
          botella) queda en «Cualquiera»: se guarda su imagen y se lo busca en el video comparándola, cerca
          de su última posición (sirve aunque esté pegado a otra cosa, como una cara al cuerpo). Si algo lo
          tapa se lo sigue buscando 1,5 s donde debería ir (caja celeste «prediccion») y basta con que se vea
          una parte («parcial»). Entre varias figuras pesan más la forma
          y la cercanía a la última posición que el color. Una mancha del color es el objetivo si cubre al menos la cobertura mínima de la figura más chica
          de esa forma que la encierra.</p>
        <div class="campos">
          <label class="campo"><span>Tolerancia de tono (FIGURA_TONO_TOL)</span>
            <input type="number" id="figura-tono-tol" min="1" max="90" step="1" required>
            <small>el tono va de 0 a 179 · subirlo si el objeto no se pinta entero en la máscara</small></label>
          <label class="campo"><span>Saturación mínima (FIGURA_SAT_MIN)</span>
            <input type="number" id="figura-sat-min" min="0" max="255" step="1" required>
            <small>0 a 255 · no se usa con colores sin tono (blanco, gris, negro)</small></label>
          <label class="campo"><span>Cobertura mínima (FIGURA_COBERTURA_MIN)</span>
            <input type="number" id="figura-cobertura-min" min="0.3" max="1" step="0.01" required>
            <small>un círculo cubre 0,79 de su cuadrado y un cuadrado 0,64 de su círculo</small></label>
          <label class="campo"><span>Área mínima (FIGURA_AREA_MIN) [px²]</span>
            <input type="number" id="figura-area-min" min="1" step="1" required>
            <small>Manchas del color más pequeñas se descartan</small></label>
        </div>
        <h3>Fondo blanco</h3>
        <label class="casilla"><input type="checkbox" id="fondo-blanco">
          El objeto está sobre un fondo blanco: buscarlo como lo que no es blanco (el color solo ayuda a elegir)</label>
        <div class="campos">
          <label class="campo"><span>Saturación máxima del fondo (FONDO_SAT_MAX)</span>
            <input type="number" id="fondo-sat-max" min="0" max="255" step="1" required>
            <small>0 a 255 · subirlo si partes del fondo se pintan como objeto</small></label>
          <label class="campo"><span>Sombra aceptada en el fondo (FONDO_BRILLO_TOL)</span>
            <input type="number" id="fondo-brillo-tol" min="5" max="255" step="1" required>
            <small>cuánto más oscuro que el blanco de su alrededor puede verse el fondo · subirlo si las sombras se pintan,
              bajarlo si un objeto claro no aparece</small></label>
          <label class="campo"><span>Rodeado de blanco (FONDO_RODEADO_MIN)</span>
            <input type="number" id="fondo-rodeado-min" min="0.3" max="1" step="0.01" required>
            <small>parte del entorno de la mancha que debe ser fondo · descarta lo que queda fuera del fondo</small></label>
        </div>
        <p class="nota">Etiquetas sobre una mancha descartada: «cobertura» es la parte de la figura envolvente
          que cubre la mancha, bajo la mínima · en el cuadrado, «lados» es lado corto/lado largo, muy distinto de 1 ·
          «rodeado» es la parte de su entorno que es fondo blanco, bajo la mínima.</p>
      </div>

      <div class="grupo" data-objetivos="figura">
        <h3>Luz roja intermitente</h3>
        <label class="casilla"><input type="checkbox" id="luz-roja">
          El objeto emite una luz roja que se prende y apaga: seguirlo tanto apagado (por su forma) como encendido (por la luz)</label>
        <label class="casilla"><input type="checkbox" id="luz-exigir">
          Aceptar un objetivo nuevo solo si se lo vio parpadear (encendido y apagado)</label>
        <div class="campos">
          <label class="campo"><span>Saturación mínima de la luz (LUZ_SAT_MIN)</span>
            <input type="number" id="luz-sat-min" min="0" max="255" step="1" required>
            <small>0 a 255 · del halo rojo; el centro blanco saturado se incluye igual</small></label>
          <label class="campo"><span>Brillo mínimo de la luz (LUZ_BRILLO_MIN)</span>
            <input type="number" id="luz-brillo-min" min="0" max="255" step="1" required>
            <small>0 a 255 · más alto que una pieza roja sin luz</small></label>
          <label class="campo"><span>Memoria (LUZ_MEMORIA_S) [s]</span>
            <input type="number" id="luz-memoria-s" min="0.1" max="5" step="0.05" required>
            <small>cuánto se lo espera sin verlo: más que una fase del parpadeo (0,25 s a 2 Hz)</small></label>
        </div>
        <p class="nota">Una luz roja que se ve encendida sin parar más de 0,6 s no parpadea y se ignora (algo
          rojo en la sala, una pieza roja). La frecuencia medida del parpadeo aparece junto al objetivo en el
          video («luz 2.0 Hz»).</p>
      </div>

      <div class="grupo" data-objetivos="triangulo figura">
        <h3>Seguimiento por silueta (contraluz)</h3>
        <label class="casilla"><input type="checkbox" id="silueta-activa">
          Si mientras se sigue al objetivo se deja de ver su color, seguirlo por su forma</label>
        <div class="campos">
          <label class="campo"><span>Contraste mínimo (SILUETA_CONTRASTE)</span>
            <input type="number" id="silueta-contraste" min="5" max="255" step="1" required>
            <small>cuánto más oscuro que su entorno se ve el objetivo (0 a 255)</small></label>
          <label class="campo"><span>Tiempo máximo sin color (SILUETA_MAX_S) [s]</span>
            <input type="number" id="silueta-max-s" min="0.1" max="10" step="0.1" required>
            <small>después se da por perdido y se vuelve a buscar por color</small></label>
        </div>
        <p class="nota">Solo se busca cerca de la última posición del objetivo y con un tamaño parecido:
          nunca sirve para encontrarlo por primera vez. En el video, el contorno se pinta naranjo.</p>
      </div>

      <div class="grupo">
        <h3>Cámara y brillo (todos los objetivos)</h3>
        <div class="campos">
          <label class="campo"><span>Brillo mínimo (BRILLO_MIN)</span>
            <input type="number" id="brillo-min" min="0" max="255" step="1" required>
            <small>0 a 255 · bajarlo si el objetivo está a contraluz · no se usa con colores sin tono</small></label>
          <label class="campo"><span>Compensación de exposición [EV]</span>
            <input type="number" id="exposicion-ev" min="-4" max="4" step="0.25" required>
            <small>positiva aclara: para objetivos a contraluz</small></label>
        </div>
        <label class="casilla"><input type="checkbox" id="fijar-exposicion">
          Fijar la exposición y el balance de blancos durante el Seguimiento (los que tenía la cámara al empezar)</label>
      </div>

      <div class="botones">
        <button type="submit" class="principal">Guardar</button>
        <button type="button" id="restablecer">Valores por defecto</button>
      </div>
    </form>
  </fieldset>
  <p class="nota" id="ajustes-msg"></p>
</section>

<script>
const $ = id => document.getElementById(id);
const VENTANA = 10;   // s mostrados en los gráficos
const ESTELA = 1.0;   // s de estela en la mira
let muestras = [];    // [id, t, detectado, ex, ey, fps]
let ultimoSeq = -1;
let actual = null;
let conectado = null;
let aspectoActual = '';

const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const firmado = (v, d = 1) => (v < 0 ? '−' : '+') + Math.abs(v).toFixed(d);
const par = a => a ? `${a[0]} × ${a[1]}` : '—';

function techoBonito(v) {   // 1, 2, 5 × 10^k
  if (!(v > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(v)));
  for (const m of [1, 2, 5, 10]) if (m * p >= v) return m * p;
}

function aspecto(w, h) {
  const mcd = (a, b) => b ? mcd(b, a % b) : a;
  const g = mcd(w, h);
  return (w / g <= 32) ? `${w / g}:${h / g}` : `${(w / h).toFixed(2)}:1`;
}

function prepararCanvas(cv) {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return {ctx, w, h};
}

// ---------- Gráfico de líneas con tooltip ----------
class GraficoLinea {
  constructor(id, cfg) {
    this.cv = $(id); this.cfg = cfg; this.hx = null;
    this.tip = this.cv.parentElement.querySelector('.tip');
    this.cv.addEventListener('pointermove', e => { this.hx = e.offsetX; this.dibujar(); });
    this.cv.addEventListener('pointerleave', () => { this.hx = null; this.dibujar(); });
  }

  dibujar() {
    const {ctx, w, h} = prepararCanvas(this.cv);
    const c = this.cfg;
    const M = {l: 44, r: c.etiquetas ? 28 : 10, t: 8, b: 20};
    const pw = w - M.l - M.r, ph = h - M.t - M.b;
    if (pw <= 0 || ph <= 0) return;

    const tFin = muestras.length ? muestras[muestras.length - 1][1] : 0;
    const tIni = tFin - VENTANA;
    const [y0, y1, ticks] = c.rango();
    const X = t => M.l + (t - tIni) / VENTANA * pw;
    const Y = v => M.t + (1 - (v - y0) / (y1 - y0)) * ph;
    const col = {grid: css('--grid'), muted: css('--muted'), text2: css('--text-2'), surf: css('--surface')};

    // Grilla y eje y
    ctx.font = '11px system-ui, sans-serif';
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (const v of ticks) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.strokeStyle = (v === 0 && y0 < 0) ? col.muted : col.grid;
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(M.l, y); ctx.lineTo(M.l + pw, y); ctx.stroke();
      ctx.fillStyle = col.muted; ctx.fillText(c.fmtTick(v), M.l - 6, y);
    }
    // Eje x
    ctx.textBaseline = 'top';
    [[VENTANA, 'left', `−${VENTANA} s`], [VENTANA / 2, 'center', `−${VENTANA / 2} s`], [0, 'right', 'ahora']]
      .forEach(([s, a, txt]) => { ctx.textAlign = a; ctx.fillText(txt, X(tFin - s), M.t + ph + 6); });

    // Líneas de referencia
    for (const r of (c.referencias ? c.referencias() : [])) {
      const y = Math.round(Y(r.v)) + 0.5;
      ctx.strokeStyle = col.muted; ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(M.l, y); ctx.lineTo(M.l + pw, y); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = col.muted; ctx.textAlign = 'left'; ctx.textBaseline = 'bottom';
      ctx.fillText(r.etiqueta, M.l + 4, y - 2);
    }

    // Series (se cortan donde no hubo detección)
    ctx.save();
    ctx.beginPath(); ctx.rect(M.l, M.t, pw, ph); ctx.clip();
    ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    for (const s of c.series) {
      ctx.strokeStyle = css(s.color);
      ctx.beginPath();
      let abierto = false;
      for (const m of muestras) {
        const v = m[s.i];
        if (v === null) { abierto = false; continue; }
        if (abierto) ctx.lineTo(X(m[1]), Y(v)); else { ctx.moveTo(X(m[1]), Y(v)); abierto = true; }
      }
      ctx.stroke();
    }
    ctx.restore();

    // Etiquetas directas al final de cada serie
    if (c.etiquetas && muestras.length) {
      const ult = muestras[muestras.length - 1];
      const etq = c.series.filter(s => ult[s.i] !== null).map(s => ({s, y: Y(ult[s.i])}));
      if (etq.length === 2 && Math.abs(etq[0].y - etq[1].y) < 12) {
        const mid = (etq[0].y + etq[1].y) / 2, arriba = etq[0].y <= etq[1].y ? 0 : 1;
        etq[arriba].y = mid - 6; etq[1 - arriba].y = mid + 6;
      }
      ctx.fillStyle = col.text2; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      for (const e of etq) ctx.fillText(e.s.nombre, M.l + pw + 6, e.y);
    }

    // Hover: cursor vertical + tooltip
    if (this.hx === null || !muestras.length || this.hx < M.l || this.hx > M.l + pw) {
      this.tip.hidden = true; return;
    }
    const tH = tIni + (this.hx - M.l) / pw * VENTANA;
    let m = muestras[0];
    for (const q of muestras) if (Math.abs(q[1] - tH) < Math.abs(m[1] - tH)) m = q;
    const px = X(m[1]);
    ctx.strokeStyle = col.muted; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(Math.round(px) + 0.5, M.t); ctx.lineTo(Math.round(px) + 0.5, M.t + ph); ctx.stroke();

    let html = `<div class="t">${(m[1] - tFin).toFixed(1)} s</div>`;
    for (const s of c.series) {
      const v = m[s.i];
      if (v === null) continue;
      ctx.beginPath(); ctx.arc(px, Y(v), 4, 0, 2 * Math.PI);
      ctx.fillStyle = css(s.color); ctx.fill();
      ctx.strokeStyle = col.surf; ctx.lineWidth = 2; ctx.stroke();
      html += `<div><i class="sw" style="background:var(${s.color})"></i>${s.nombre} <b>${c.fmt(v)}</b></div>`;
    }
    if (c.series.every(s => m[s.i] === null)) html += '<div>Sin objetivo</div>';
    this.tip.innerHTML = html;
    this.tip.hidden = false;
    const tw = this.tip.offsetWidth;
    this.tip.style.left = (px + 12 + tw > w ? px - 12 - tw : px + 12) + 'px';
  }
}

const gError = new GraficoLinea('g-error', {
  series: [{i: 3, nombre: 'ex', color: '--s1'}, {i: 4, nombre: 'ey', color: '--s2'}],
  etiquetas: true,
  rango() {
    let m = 10;
    for (const q of muestras) if (q[2]) m = Math.max(m, Math.abs(q[3]), Math.abs(q[4]));
    const t = techoBonito(m);
    return [-t, t, [-t, -t / 2, 0, t / 2, t]];
  },
  fmtTick: v => v === 0 ? '0' : firmado(v, Number.isInteger(v) ? 0 : 1),
  fmt: v => firmado(v) + ' px',
});

const gFps = new GraficoLinea('g-fps', {
  series: [{i: 5, nombre: 'FPS', color: '--s1'}],
  rango() {
    let m = (actual && actual.fps_nominal) || 0;
    for (const q of muestras) m = Math.max(m, q[5]);
    const t = techoBonito(Math.max(m * 1.1, 5));
    return [0, t, [0, t / 2, t]];
  },
  referencias: () => (actual && actual.fps_nominal) ? [{v: actual.fps_nominal, etiqueta: 'nominal'}] : [],
  fmtTick: v => String(v),
  fmt: v => v.toFixed(1) + ' FPS',
});

// ---------- Mira: posición del objetivo en el cuadro ----------
function dibujarMira() {
  const {ctx, w, h} = prepararCanvas($('mira'));
  if (!actual) return;
  const W = actual.ancho, H = actual.alto;
  const k = Math.min(w / W, h / H);
  const ox = (w - W * k) / 2, oy = (h - H * k) / 2;
  const P = (ex, ey) => [ox + (ex + W / 2) * k, oy + (ey + H / 2) * k];
  const [cx, cy] = P(0, 0);
  const col = {grid: css('--grid'), border: css('--border'), muted: css('--muted'),
               text: css('--text'), text2: css('--text-2'), surf: css('--surface')};

  ctx.strokeStyle = col.border; ctx.lineWidth = 1;
  ctx.strokeRect(ox + 0.5, oy + 0.5, W * k - 1, H * k - 1);
  ctx.strokeStyle = col.grid;
  for (const f of [0.25, 0.5, 0.75]) {
    ctx.beginPath(); ctx.arc(cx, cy, f * H / 2 * k, 0, 2 * Math.PI); ctx.stroke();
  }
  ctx.strokeStyle = col.muted;
  ctx.beginPath();
  ctx.moveTo(ox, Math.round(cy) + 0.5); ctx.lineTo(ox + W * k, Math.round(cy) + 0.5);
  ctx.moveTo(Math.round(cx) + 0.5, oy); ctx.lineTo(Math.round(cx) + 0.5, oy + H * k);
  ctx.stroke();

  // Estela del último segundo
  const tFin = muestras.length ? muestras[muestras.length - 1][1] : 0;
  ctx.fillStyle = col.text2;
  for (const q of muestras) {
    if (!q[2] || q[1] < tFin - ESTELA) continue;
    const [x, y] = P(q[3], q[4]);
    ctx.globalAlpha = 0.5 * (1 - (tFin - q[1]) / ESTELA);
    ctx.beginPath(); ctx.arc(x, y, 2.5, 0, 2 * Math.PI); ctx.fill();
  }
  ctx.globalAlpha = 1;

  if (!actual.detectado) return;
  const [px, py] = P(actual.ex, actual.ey);
  ctx.lineWidth = 2; ctx.setLineDash([4, 3]);
  ctx.strokeStyle = css('--s1');
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(px, cy); ctx.stroke();
  ctx.strokeStyle = css('--s2');
  ctx.beginPath(); ctx.moveTo(px, cy); ctx.lineTo(px, py); ctx.stroke();
  ctx.setLineDash([]);
  ctx.strokeStyle = col.text; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(px, py); ctx.stroke();
  ctx.beginPath(); ctx.arc(px, py, 5, 0, 2 * Math.PI);
  ctx.fillStyle = col.text; ctx.fill();
  ctx.strokeStyle = col.surf; ctx.lineWidth = 2; ctx.stroke();
}

// ---------- Paneles numéricos ----------
let etapaActual = null;
function pintarEtapa(n) {
  etapaActual = n;
  for (const b of document.querySelectorAll('#etapas button'))
    b.classList.toggle('activa', Number(b.dataset.etapa) === n);
  const calibrando = n === 2;
  marcarMuestreo();
  for (const f of document.querySelectorAll('fieldset.solo-calibrar')) f.disabled = !calibrando;
  $('ajustes-estado').textContent = calibrando
    ? 'los cambios se aplican al instante y quedan guardados'
    : 'solo se puede modificar en la etapa Calibrar';
}

async function cambiarEtapa(n) {
  const msg = $('etapa-msg');
  try {
    const r = await fetch('/etapa', {method: 'POST', headers: {'Content-Type': 'application/json'},
                                      body: JSON.stringify({etapa: n})});
    const d = await r.json();
    if (!r.ok) { msg.textContent = 'Error: ' + d.error; return; }
    pintarEtapa(d.etapa);
    msg.textContent = '';
  } catch (e) {
    msg.textContent = 'No se pudo cambiar la etapa: sin conexión con la Raspberry';
  }
}

for (const b of document.querySelectorAll('#etapas button:not(:disabled)'))
  b.addEventListener('click', () => cambiarEtapa(Number(b.dataset.etapa)));
fetch('/etapa').then(r => r.json()).then(d => pintarEtapa(d.etapa)).catch(() => {});

function pintarEstado(d) {
  pintarEtapa(d.etapa);
  const det = d.detectado;
  $('estado').innerHTML = det
    ? '<span class="ico ok">✓</span> Objetivo detectado' + (d.por_silueta ? ' · solo forma' : '')
    : '<span class="ico no">✕</span> Sin objetivo';

  $('ex').textContent = det ? firmado(d.ex) + ' px' : '—';
  $('ey').textContent = det ? firmado(d.ey) + ' px' : '—';
  $('em').textContent = det ? d.e_mag.toFixed(1) + ' px' : '—';
  $('ex-deg').textContent = det ? firmado(d.ex_deg, 2) + '°' : '—';
  $('ey-deg').textContent = det ? firmado(d.ey_deg, 2) + '°' : '—';
  const forma = d.proporcion != null ? ` b/h=${d.proporcion.toFixed(2)}`
              : d.cobertura != null ? ` cobertura=${d.cobertura.toFixed(2)}`
              : d.radio != null ? ` r=${d.radio.toFixed(0)} px` : '';
  $('pos').textContent = det ? `(${d.x.toFixed(0)}, ${d.y.toFixed(0)})${forma}` : '—';

  $('fps').textContent = d.fps.toFixed(1);
  $('fps-nom').textContent = d.fps_nominal ? d.fps_nominal.toFixed(1) : '—';
  $('proc').textContent = d.proc_ms.toFixed(1);
  $('fps-video').textContent = d.fps_video.toFixed(1);
  $('video-ms').textContent = d.video_ms.toFixed(1);

  $('tag-res').textContent = `${d.ancho}×${d.alto}`;
  $('res').textContent = `${d.ancho} × ${d.alto} px`;
  $('mp').textContent = `${(d.ancho * d.alto / 1e6).toFixed(2)} MP · ${aspecto(d.ancho, d.alto)}`;
  $('sensor').textContent = par(d.sensor);
  $('modo').textContent = par(d.modo_sensor);
  $('recorte').textContent = d.recorte && d.sensor
    ? `${par(d.recorte)} (${(100 * d.recorte[0] / d.sensor[0]).toFixed(0)} % del ancho)` : '—';
  $('fov').textContent = `${d.fov_supuesto ? '≈ ' : ''}${d.fov[0].toFixed(1)}° × ${d.fov[1].toFixed(1)}°`
    + (d.fov_supuesto ? ' (supuesto)' : '');
  $('jpg').textContent = `${d.jpg_kb.toFixed(1)} kB/frame · calidad ${d.jpeg_calidad} · ≈ ${(d.jpg_kb * d.fps_video / 1024).toFixed(2)} MB/s`;
  $('fuente').textContent = d.fuente;

  const ar = `${d.ancho} / ${d.alto}`;
  if (ar !== aspectoActual) {
    aspectoActual = ar;
    $('video').style.aspectRatio = ar;
    $('mira').style.aspectRatio = ar;
  }
}

function marcarConexion(ok) {
  if (ok === conectado) return;
  if (ok && conectado === false) $('video').src = '/video?' + Date.now();  // reabrir el stream
  conectado = ok;
  $('conn').textContent = ok ? 'En vivo' : 'Sin conexión';
  $('conn-dot').className = 'dot ' + (ok ? 'ok' : 'no');
}

function dibujarTodo() { gError.dibujar(); gFps.dibujar(); dibujarMira(); }

async function actualizar() {
  try {
    const r = await fetch('/datos?desde=' + ultimoSeq, {cache: 'no-store', signal: AbortSignal.timeout(2000)});
    const d = await r.json();
    if (d.seq < ultimoSeq) muestras = [];   // el servidor se reinició
    muestras.push(...d.muestras);
    ultimoSeq = d.seq;
    if (muestras.length) {
      const tFin = muestras[muestras.length - 1][1];
      const i = muestras.findIndex(m => m[1] >= tFin - VENTANA);
      if (i > 0) muestras.splice(0, i);
    }
    if (d.actual) { actual = d.actual; pintarEstado(actual); }
    dibujarTodo();
    marcarConexion(true);
  } catch (e) {
    marcarConexion(false);
  }
  setTimeout(actualizar, 200);  // 5 Hz: cada consulta le quita tiempo a la detección
}

// ---------- Parámetros de detección ----------
let ajustes = null;

function mostrarRango() {
  const tol = parseFloat($('prop-tol').value);
  if (!ajustes || !(tol > 0)) { $('rango-prop').textContent = '—'; return; }
  const p = ajustes.proporcion;
  $('rango-prop').textContent =
    `±${(tol * 100).toFixed(0)} % · acepta b/h entre ${(p * (1 - tol)).toFixed(2)} y ${(p * (1 + tol)).toFixed(2)}`;
}

function mostrarOmegaGrados() {
  const w = parseFloat($('omega-max').value);
  $('omega-grados').textContent = w > 0 ? `= ${(w * 180 / Math.PI).toFixed(0)} °/s` : '—';
}

function mostrarAjustes(a) {
  ajustes = a;
  $('area-min').value = a.area_min;
  $('prop-tol').value = a.proporcion_tol;
  $('area-min-laser').value = a.area_min_laser;
  $('circ-min').value = a.circularidad_min;
  $('tono-max').value = a.tono_max;
  $('sat-min').value = a.sat_min;
  $('brillo-min').value = a.brillo_min;
  $('relleno-min').value = a.relleno_min;
  $('ocupacion-max').value = a.ocupacion_max;
  $('silueta-activa').checked = a.silueta_activa;
  $('silueta-contraste').value = a.silueta_contraste;
  $('silueta-max-s').value = a.silueta_max_s;
  $('isosceles-tol').value = a.isosceles_tol;
  $('exposicion-ev').value = a.exposicion_ev;
  $('fijar-exposicion').checked = a.fijar_exposicion;
  $('fondo-blanco').checked = a.fondo_blanco;
  $('fondo-sat-max').value = a.fondo_sat_max;
  $('fondo-brillo-tol').value = a.fondo_brillo_tol;
  $('fondo-rodeado-min').value = a.fondo_rodeado_min;
  $('luz-roja').checked = a.luz_roja;
  $('luz-exigir').checked = a.luz_exigir;
  $('luz-sat-min').value = a.luz_sat_min;
  $('luz-brillo-min').value = a.luz_brillo_min;
  $('luz-memoria-s').value = a.luz_memoria_s;
  $('figura-color').value = a.figura_color;
  $('figura-tono-tol').value = a.figura_tono_tol;
  $('figura-sat-min').value = a.figura_sat_min;
  $('figura-cobertura-min').value = a.figura_cobertura_min;
  $('figura-area-min').value = a.figura_area_min;
  // Solo los grupos de parámetros del objetivo elegido (los sin data-objetivos son de todos)
  for (const g of document.querySelectorAll('#form-ajustes .grupo[data-objetivos]'))
    g.hidden = !g.dataset.objetivos.split(' ').includes(a.objetivo);
  for (const b of document.querySelectorAll('#formas button'))
    b.classList.toggle('activa', b.dataset.forma === a.figura_forma);
  mostrarHsv();
  marcarMuestreo();
  $('ver-mascara').checked = a.ver_mascara;
  $('omega-max').value = a.omega_max;
  $('kp-pan').value = a.kp_pan;
  $('ki-pan').value = a.ki_pan;
  $('kp-tilt').value = a.kp_tilt;
  $('ki-tilt').value = a.ki_tilt;
  mostrarOmegaGrados();
  for (const b of document.querySelectorAll('#objetivos button'))
    b.classList.toggle('activa', b.dataset.objetivo === a.objetivo);
  mostrarRango();
}

async function enviarAjustes(valores, idMsg = 'ajustes-msg') {
  const msg = $(idMsg);
  try {
    const r = await fetch('/ajustes', {method: 'POST', headers: {'Content-Type': 'application/json'},
                                        body: JSON.stringify(valores)});
    const d = await r.json();
    if (!r.ok) { msg.textContent = 'Error: ' + d.error; return; }
    mostrarAjustes(d);
    msg.textContent = `Guardado a las ${new Date().toLocaleTimeString()}`;
  } catch (e) {
    msg.textContent = 'No se pudo guardar: sin conexión con la Raspberry';
  }
}

// Tono, saturación y brillo del color elegido, y aviso si no pasa los umbrales
function mostrarHsv() {
  if (!ajustes) return;
  const [h, s, v] = ajustes.figura_hsv;
  const sinTono = s < ajustes.gris_sat_max;
  let texto = `tono ${h} · sat ${s} · brillo ${v}` + (sinTono ? ' · sin tono: se compara el brillo' : '');
  let aviso = '';
  if (!sinTono && s < ajustes.figura_sat_min) aviso = ' · menos saturado que la saturación mínima: no se detectará';
  else if (!sinTono && v < ajustes.brillo_min) aviso = ' · más oscuro que el brillo mínimo: no se detectará';
  $('figura-hsv').innerHTML = texto + (aviso ? `<span class="aviso">${aviso}</span>` : '');
}

// El color se puede tomar tocando el video, en Calibrar y con la figura elegida
function puedeMuestrear() { return etapaActual === 2 && ajustes && ajustes.objetivo === 'figura'; }
function marcarMuestreo() { $('video').classList.toggle('muestrear', !!puedeMuestrear()); }

// En Calibrar con «Figura de otro color»: arrastrar sobre el video dibuja un recuadro alrededor del
// objeto (se lo separa del fondo por contraste); un toque sin arrastrar selecciona el objeto tocado.
let arrastre = null;
function fraccion(e) {
  const r = $('video').getBoundingClientRect();
  return [Math.min(Math.max((e.clientX - r.left) / r.width, 0), 1), Math.min(Math.max((e.clientY - r.top) / r.height, 0), 1)];
}
function pintarRecuadro(a, b) {
  const q = $('recuadro'), img = $('video');
  q.style.left = (img.offsetLeft + Math.min(a[0], b[0]) * img.clientWidth) + 'px';
  q.style.top = (img.offsetTop + Math.min(a[1], b[1]) * img.clientHeight) + 'px';
  q.style.width = (Math.abs(b[0] - a[0]) * img.clientWidth) + 'px';
  q.style.height = (Math.abs(b[1] - a[1]) * img.clientHeight) + 'px';
  q.style.display = 'block';
}
$('video').addEventListener('pointerdown', e => {
  if (!puedeMuestrear()) return;
  e.preventDefault();
  $('video').setPointerCapture(e.pointerId);
  arrastre = {ini: fraccion(e), px: [e.clientX, e.clientY]};
});
$('video').addEventListener('pointermove', e => {
  if (arrastre) pintarRecuadro(arrastre.ini, fraccion(e));
});
$('video').addEventListener('pointerup', e => {
  if (!arrastre) return;
  const a = arrastre.ini, b = fraccion(e);
  const movido = Math.hypot(e.clientX - arrastre.px[0], e.clientY - arrastre.px[1]) > 8;
  arrastre = null;
  seleccionarObjeto(movido ? {caja: [a[0], a[1], b[0], b[1]]} : {x: b[0], y: b[1]});
});
$('video').addEventListener('pointercancel', () => { arrastre = null; $('recuadro').style.display = 'none'; });

async function seleccionarObjeto(cuerpo) {
  const msg = $('ajustes-msg');
  msg.textContent = 'Buscando el objeto…';
  try {
    const resp = await fetch('/muestrear_color', {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(cuerpo)});
    const d = await resp.json();
    if (!resp.ok) { msg.textContent = 'Error: ' + d.error; return; }
    mostrarAjustes(d);
    const nombres = {circulo: 'círculo', triangulo: 'triángulo', cuadrado: 'cuadrado', cualquiera: 'forma libre'};
    const sel = d.seleccion;
    msg.textContent = (sel
        ? `Objeto seleccionado: ${nombres[sel.forma]}`
          + (sel.forma === 'cualquiera' ? ' (se sigue por su apariencia y forma),' : ` (llena ${Math.round(sel.llenado[sel.forma] * 100)} %),`)
          + ` ${sel.ancho}×${sel.alto} px, ${sel.area} px² en (${sel.x}, ${sel.y})`
          + (sel.en_caja ? `, a (${sel.en_caja[0]}, ${sel.en_caja[1]}) px de la esquina del recuadro` : '')
          + ` · color ${d.figura_color}`
        : `Color tomado del video: ${d.figura_color}`) + (d.aviso ? ' · ' + d.aviso : '');
  } catch (err) {
    msg.textContent = 'No se pudo seleccionar el objeto: sin conexión con la Raspberry';
  } finally {
    setTimeout(() => { $('recuadro').style.display = 'none'; }, 1500);
  }
}
$('figura-color').addEventListener('change', e => enviarAjustes({figura_color: e.target.value}));
for (const b of document.querySelectorAll('#formas button'))
  b.addEventListener('click', () => enviarAjustes({figura_forma: b.dataset.forma}));
$('prop-tol').addEventListener('input', mostrarRango);
$('form-ajustes').addEventListener('submit', e => {
  e.preventDefault();
  enviarAjustes({area_min: Number($('area-min').value), proporcion_tol: Number($('prop-tol').value),
                 area_min_laser: Number($('area-min-laser').value), circularidad_min: Number($('circ-min').value),
                 tono_max: Number($('tono-max').value), sat_min: Number($('sat-min').value),
                 brillo_min: Number($('brillo-min').value), relleno_min: Number($('relleno-min').value),
                 ocupacion_max: Number($('ocupacion-max').value), isosceles_tol: Number($('isosceles-tol').value),
                 silueta_activa: $('silueta-activa').checked, silueta_contraste: Number($('silueta-contraste').value),
                 silueta_max_s: Number($('silueta-max-s').value),
                 exposicion_ev: Number($('exposicion-ev').value), fijar_exposicion: $('fijar-exposicion').checked,
                 fondo_blanco: $('fondo-blanco').checked, fondo_sat_max: Number($('fondo-sat-max').value),
                 fondo_brillo_tol: Number($('fondo-brillo-tol').value),
                 fondo_rodeado_min: Number($('fondo-rodeado-min').value),
                 luz_roja: $('luz-roja').checked, luz_exigir: $('luz-exigir').checked,
                 luz_sat_min: Number($('luz-sat-min').value), luz_brillo_min: Number($('luz-brillo-min').value),
                 luz_memoria_s: Number($('luz-memoria-s').value),
                 figura_tono_tol: Number($('figura-tono-tol').value), figura_sat_min: Number($('figura-sat-min').value),
                 figura_cobertura_min: Number($('figura-cobertura-min').value),
                 figura_area_min: Number($('figura-area-min').value)});
});
$('ver-mascara').addEventListener('change', e => enviarAjustes({ver_mascara: e.target.checked}));
for (const b of document.querySelectorAll('#objetivos button'))
  b.addEventListener('click', () => enviarAjustes({objetivo: b.dataset.objetivo}));
$('omega-max').addEventListener('input', mostrarOmegaGrados);
$('form-omega').addEventListener('submit', e => {
  e.preventDefault();
  enviarAjustes({omega_max: Number($('omega-max').value)}, 'control-msg');
});
$('form-ganancias').addEventListener('submit', e => {
  e.preventDefault();
  enviarAjustes({kp_pan: Number($('kp-pan').value), ki_pan: Number($('ki-pan').value),
                 kp_tilt: Number($('kp-tilt').value), ki_tilt: Number($('ki-tilt').value)}, 'control-msg');
});
$('restablecer').addEventListener('click', () => { if (ajustes) enviarAjustes(ajustes.defecto); });
fetch('/ajustes').then(r => r.json()).then(mostrarAjustes).catch(() => {});

new ResizeObserver(dibujarTodo).observe(document.body);
matchMedia('(prefers-color-scheme: light)').addEventListener('change', dibujarTodo);
actualizar();
</script></body></html>"""


@app.route("/")
def index():
    return PAGINA


@app.route("/datos")
def datos():
    desde = request.args.get("desde", -1, type=int)
    # Con el candado solo se copian las referencias: el bucle de la cámara también lo usa y
    # no debe esperar mientras se arma el JSON (estado se reemplaza entero en cada cuadro,
    # nunca se modifica, así que se puede leer fuera del candado)
    with lock:
        seq, actual = id_frame, estado
        if desde > seq:  # el servidor se reinició: enviar todo el historial
            desde = -1
        muestras = []
        for m in reversed(historial):  # las nuevas están al final: no se recorre todo
            if m[0] <= desde:
                break
            muestras.append(m)
    muestras.reverse()
    return jsonify(seq=seq, actual=actual, muestras=muestras)


def generador_mjpeg():
    visto = -1
    while True:
        with nuevo_frame:
            nuevo_frame.wait_for(lambda: id_video != visto, timeout=1.0)
            jpg, visto = ultimo_jpg, id_video
        if jpg is not None:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"


@app.route("/video")
def video():
    return Response(generador_mjpeg(),
                    mimetype="multipart/x-mixed-replace; boundary=frame")


# ---------------- Etapa del programa ----------------
@app.route("/etapa", methods=["GET", "POST"])
def ruta_etapa():
    """GET: etapa actual. POST {"etapa": 1|2|3}: cambia a Detenido, Calibrar o Búsqueda."""
    global etapa
    if request.method == "POST":
        nueva = (request.get_json(silent=True) or {}).get("etapa")
        if type(nueva) is not int or nueva not in ETAPAS_MANUALES:
            return jsonify(error="la etapa debe ser 1 (Detenido), 2 (Calibrar) o 3 (Búsqueda)"), 400
        with lock:
            anterior, etapa = etapa, nueva
        if anterior != nueva:
            print(f"Etapa: {ETAPAS[anterior]} -> {ETAPAS[nueva]}")
    with lock:
        return jsonify(etapa=etapa, nombre=ETAPAS[etapa])


# ---------------- Ajustes editables desde la página ----------------
# Ajustes numéricos: clave -> (mínimo, máximo, decimales)
AJUSTES_NUMERICOS = {
    "area_min": (1, ANCHO * ALTO, 0),
    "proporcion_tol": (0.01, 1, 3),
    "area_min_laser": (1, ANCHO * ALTO, 0),
    "circularidad_min": (0.01, 1, 3),
    "tono_max": (0, 15, 0),
    "sat_min": (0, 255, 0),
    "brillo_min": (0, 255, 0),
    "relleno_min": (0.3, 1, 3),
    "ocupacion_max": (0.3, 1, 3),
    "isosceles_tol": (0.01, 1, 3),
    "silueta_contraste": (5, 255, 0),
    "silueta_max_s": (0.1, 10, 2),
    "exposicion_ev": (-4, 4, 2),
    "fondo_sat_max": (0, 255, 0),
    "fondo_brillo_tol": (5, 255, 0),
    "fondo_rodeado_min": (0.3, 1, 3),
    "luz_sat_min": (0, 255, 0),
    "luz_brillo_min": (0, 255, 0),
    "luz_memoria_s": (0.1, 5, 2),
    "figura_tono_tol": (1, 90, 0),
    "figura_sat_min": (0, 255, 0),
    "figura_cobertura_min": (0.3, 1, 3),
    "figura_area_min": (1, ANCHO * ALTO, 0),
    "omega_max": (0.1, 10, 3),
    "kp_pan": (0, 50, 3),
    "ki_pan": (0, 50, 3),
    "kp_tilt": (0, 50, 3),
    "ki_tilt": (0, 50, 3),
}
AJUSTES_CONTROL = ("omega_max", "kp_pan", "ki_pan", "kp_tilt", "ki_tilt")  # los que se envían a la ESP
AJUSTES_LIBRES = ("omega_max", "ver_mascara")  # se pueden cambiar en cualquier etapa; el resto solo en Calibrar


def ajustes_actuales():
    return {"objetivo": OBJETIVO, "area_min": AREA_MIN, "proporcion_tol": PROPORCION_TOL,
            "area_min_laser": AREA_MIN_LASER, "circularidad_min": CIRCULARIDAD_MIN,
            "tono_max": TONO_MAX, "sat_min": SAT_MIN, "brillo_min": BRILLO_MIN,
            "relleno_min": RELLENO_MIN, "exposicion_ev": EXPOSICION_EV, "ver_mascara": VER_MASCARA,
            "ocupacion_max": OCUPACION_MAX, "isosceles_tol": ISOSCELES_TOL,
            "fijar_exposicion": FIJAR_EXPOSICION, "fondo_blanco": FONDO_BLANCO,
            "fondo_sat_max": FONDO_SAT_MAX, "fondo_brillo_tol": FONDO_BRILLO_TOL,
            "fondo_rodeado_min": FONDO_RODEADO_MIN,
            "luz_roja": LUZ_ROJA, "luz_exigir": LUZ_EXIGIR, "luz_sat_min": LUZ_SAT_MIN,
            "luz_brillo_min": LUZ_BRILLO_MIN, "luz_memoria_s": LUZ_MEMORIA_S,
            "silueta_activa": SILUETA_ACTIVA, "silueta_contraste": SILUETA_CONTRASTE, "silueta_max_s": SILUETA_MAX_S,
            "figura_forma": FIGURA_FORMA, "figura_color": FIGURA_COLOR, "figura_tono_tol": FIGURA_TONO_TOL,
            "figura_sat_min": FIGURA_SAT_MIN, "figura_cobertura_min": FIGURA_COBERTURA_MIN,
            "figura_area_min": FIGURA_AREA_MIN,
            "omega_max": OMEGA_MAX, "kp_pan": KP_PAN, "ki_pan": KI_PAN,
            "kp_tilt": KP_TILT, "ki_tilt": KI_TILT}


AJUSTES_DEFECTO = ajustes_actuales()

# Perfiles por objetivo: cada objetivo (triangulo, laser, figura) tiene su propia copia de TODOS
# los ajustes de detección y de la cámara (tono, saturación, brillo, exposición, forma, silueta…),
# así calibrar uno no cambia los otros. Solo son comunes el objetivo elegido, la vista de la
# máscara y los parámetros del control de los motores.
AJUSTES_COMUNES = ("objetivo", "ver_mascara") + AJUSTES_CONTROL
PERFILES = {}  # objetivo -> sus ajustes de detección (se llena al cargar y al cambiar de objetivo)


def ajustes_deteccion(a):
    """Los ajustes de `a` que son propios de cada objetivo."""
    return {k: v for k, v in a.items() if k in AJUSTES_DEFECTO and k not in AJUSTES_COMUNES}


def validar_ajustes(datos):
    """
    Completa `datos` con los valores actuales (se puede enviar solo lo que cambia) y
    devuelve el dict de ajustes validado; lanza ValueError si algo no es válido.
    """
    a = {**ajustes_actuales(), **{k: v for k, v in datos.items() if k in AJUSTES_DEFECTO}}

    if a["objetivo"] not in OBJETIVOS:
        raise ValueError('objetivo debe ser "triangulo", "laser" o "figura"')
    if a["figura_forma"] not in FORMAS:
        raise ValueError('figura_forma debe ser "circulo", "triangulo" o "cuadrado"')
    if not (isinstance(a["figura_color"], str) and re.fullmatch(r"#[0-9a-fA-F]{6}", a["figura_color"])):
        raise ValueError('figura_color debe ser un color "#rrggbb"')
    a["figura_color"] = a["figura_color"].lower()
    for k in ("silueta_activa", "fijar_exposicion", "fondo_blanco", "luz_roja", "luz_exigir"):
        if not isinstance(a[k], bool):
            raise ValueError(f"{k} debe ser true o false")
    if not isinstance(a["ver_mascara"], bool):
        raise ValueError("ver_mascara debe ser true o false")
    for k, (minimo, maximo, decimales) in AJUSTES_NUMERICOS.items():
        try:
            a[k] = float(a[k])
        except (TypeError, ValueError):
            raise ValueError(f"{k} no es un número")
        if not minimo <= a[k] <= maximo:
            raise ValueError(f"{k} debe estar entre {minimo} y {maximo}")
        a[k] = round(a[k], decimales) if decimales else round(a[k])
    return a


def aplicar_ajustes(datos, guardar, cambiar_perfil=True):
    """
    Aplica los ajustes de `datos` (basta con los que cambian). Si `datos` cambia el objetivo, antes
    se guarda el perfil del objetivo actual y se carga el del nuevo, y los demás ajustes que vengan
    en `datos` se aplican sobre el perfil nuevo. Con cambiar_perfil=False (al cargar el archivo)
    `datos` se aplica tal cual.
    """
    global OBJETIVO, AREA_MIN, PROPORCION_TOL, AREA_MIN_LASER, CIRCULARIDAD_MIN
    global OMEGA_MAX, KP_PAN, KI_PAN, KP_TILT, KI_TILT
    global TONO_MAX, SAT_MIN, BRILLO_MIN, RELLENO_MIN, EXPOSICION_EV, VER_MASCARA
    global OCUPACION_MAX, ISOSCELES_TOL, SILUETA_ACTIVA, SILUETA_CONTRASTE, SILUETA_MAX_S
    global FIJAR_EXPOSICION, FONDO_BLANCO, FONDO_SAT_MAX, FONDO_BRILLO_TOL, FONDO_RODEADO_MIN
    global LUZ_ROJA, LUZ_EXIGIR, LUZ_SAT_MIN, LUZ_BRILLO_MIN, LUZ_MEMORIA_S
    global FIGURA_FORMA, FIGURA_COLOR, FIGURA_TONO_TOL, FIGURA_SAT_MIN, FIGURA_COBERTURA_MIN, FIGURA_AREA_MIN
    nuevo = datos.get("objetivo", OBJETIVO)
    perfiles = dict(PERFILES)
    if cambiar_perfil and nuevo != OBJETIVO and nuevo in OBJETIVOS:
        perfiles[OBJETIVO] = ajustes_deteccion(ajustes_actuales())
        # Un objetivo sin perfil guardado parte de una copia de los ajustes actuales
        datos = {**perfiles.get(nuevo, ajustes_deteccion(ajustes_actuales())), **datos}
    a = validar_ajustes(datos)
    perfiles[a["objetivo"]] = ajustes_deteccion(a)
    FIGURA_FORMA, FIGURA_COLOR, FIGURA_TONO_TOL = a["figura_forma"], a["figura_color"], a["figura_tono_tol"]
    FIGURA_SAT_MIN, FIGURA_COBERTURA_MIN = a["figura_sat_min"], a["figura_cobertura_min"]
    FIGURA_AREA_MIN = a["figura_area_min"]
    TONO_MAX, SAT_MIN, BRILLO_MIN = a["tono_max"], a["sat_min"], a["brillo_min"]
    RELLENO_MIN, EXPOSICION_EV, VER_MASCARA = a["relleno_min"], a["exposicion_ev"], a["ver_mascara"]
    OCUPACION_MAX, ISOSCELES_TOL = a["ocupacion_max"], a["isosceles_tol"]
    SILUETA_ACTIVA, SILUETA_CONTRASTE = a["silueta_activa"], a["silueta_contraste"]
    FIJAR_EXPOSICION, FONDO_BLANCO = a["fijar_exposicion"], a["fondo_blanco"]
    FONDO_SAT_MAX, FONDO_BRILLO_TOL = a["fondo_sat_max"], a["fondo_brillo_tol"]
    FONDO_RODEADO_MIN = a["fondo_rodeado_min"]
    LUZ_ROJA, LUZ_EXIGIR = a["luz_roja"], a["luz_exigir"]
    LUZ_SAT_MIN, LUZ_BRILLO_MIN, LUZ_MEMORIA_S = a["luz_sat_min"], a["luz_brillo_min"], a["luz_memoria_s"]
    SILUETA_MAX_S = a["silueta_max_s"]
    OBJETIVO, AREA_MIN, PROPORCION_TOL = a["objetivo"], a["area_min"], a["proporcion_tol"]
    AREA_MIN_LASER, CIRCULARIDAD_MIN = a["area_min_laser"], a["circularidad_min"]
    OMEGA_MAX, KP_PAN, KI_PAN, KP_TILT, KI_TILT = (a[k] for k in AJUSTES_CONTROL)
    parametros_cambiados.set()  # el bucle de la cámara los envía a la ESP en el próximo frame
    PERFILES.clear()
    PERFILES.update(perfiles)
    if guardar:
        # Arriba, los ajustes vigentes (los del objetivo elegido); en "perfiles", los de cada objetivo
        ARCHIVO_AJUSTES.write_text(json.dumps({**a, "perfiles": PERFILES}, indent=2))


def cargar_ajustes():
    """
    Aplica los ajustes guardados desde la página, si existen. Acepta también el formato antiguo
    (sin "perfiles"): sus ajustes pasan a ser el perfil del objetivo que tenía elegido.
    """
    if not ARCHIVO_AJUSTES.exists():
        return
    try:
        datos = json.loads(ARCHIVO_AJUSTES.read_text())
        perfiles = datos.pop("perfiles", None) or {}
        for objetivo, perfil in perfiles.items():
            try:  # un perfil inválido se descarta sin perder los demás
                if objetivo in OBJETIVOS and isinstance(perfil, dict):
                    PERFILES[objetivo] = ajustes_deteccion(validar_ajustes({**perfil, "objetivo": objetivo}))
            except ValueError as e:
                print(f"Perfil de {objetivo} inválido en {ARCHIVO_AJUSTES.name} ({e}): se descarta")
        aplicar_ajustes(datos, guardar=False, cambiar_perfil=False)
        print(f"Ajustes cargados de {ARCHIVO_AJUSTES.name}: {ajustes_actuales()}")
        print(f"Perfiles guardados: {', '.join(sorted(PERFILES))}")
    except (OSError, ValueError, AttributeError) as e:
        print(f"No se pudo leer {ARCHIVO_AJUSTES.name} ({e}): se usan los valores del código")


@app.route("/ajustes", methods=["GET", "POST"])
def ajustes():
    """
    GET: ajustes actuales. POST: cambia los que se envíen. La velocidad máxima (omega_max)
    y la vista de la máscara (ver_mascara) se pueden cambiar en cualquier etapa; todos los
    demás, solo durante la etapa Calibrar.
    """
    if request.method == "POST":
        datos = request.get_json(silent=True)
        if not isinstance(datos, dict) or not any(k in AJUSTES_DEFECTO for k in datos):
            return jsonify(error="no se recibió ningún ajuste"), 400
        solo_calibrar = [k for k in datos if k in AJUSTES_DEFECTO and k not in AJUSTES_LIBRES]
        try:
            # Con `lock` tomado la etapa no puede cambiar entre la revisión y el cambio
            with lock:
                if solo_calibrar and etapa != CALIBRAR:
                    return jsonify(error="fuera de la etapa Calibrar solo se pueden cambiar la velocidad máxima y la vista de la máscara"), 409
                aplicar_ajustes(datos, guardar=True)
        except ValueError as e:
            return jsonify(error=str(e)), 400
        except OSError as e:
            return jsonify(error=f"se aplicó, pero no se pudo guardar ({e})"), 500
    return respuesta_ajustes()


def respuesta_ajustes(**extra):
    # "Valores por defecto" en la página restablece el perfil del objetivo elegido (sin cambiar de objetivo)
    defecto = {k: v for k, v in AJUSTES_DEFECTO.items() if k != "objetivo"}
    return jsonify(**ajustes_actuales(), proporcion=round(PROPORCION, 4), defecto=defecto,
                   figura_hsv=color_hsv(FIGURA_COLOR), gris_sat_max=GRIS_SAT_MAX, **extra)


@app.route("/muestrear_color", methods=["POST"])
def muestrear_color():
    """
    POST {"x": 0..1, "y": 0..1}: selecciona el objeto tocado en el video (fracción del ancho y
    del alto del último cuadro), o {"caja": [x0, y0, x1, y1]} (fracciones): el objeto dentro
    del recuadro, separado del fondo por contraste. Solo en la etapa Calibrar:
      - segmenta el objeto alrededor del punto y clasifica su forma aproximada;
      - toma su color (la mediana del objeto) y su forma como los de la figura;
      - el seguidor parte desde su posición, sin esperar la confirmación.
    Si no se distingue un objeto, solo toma el color de un cuadrado de 11 x 11 px.
    Baja la saturación mínima, la cobertura mínima o el área mínima si el objeto no las cumple.
    """
    global seleccion, MODELO
    datos = request.get_json(silent=True) or {}
    caja = None
    try:
        if "caja" in datos:
            caja = [float(v) for v in datos["caja"]]
            if len(caja) != 4:
                raise ValueError
            fx, fy = (caja[0] + caja[2]) / 2, (caja[1] + caja[3]) / 2
        else:
            fx, fy = float(datos["x"]), float(datos["y"])
    except (KeyError, TypeError, ValueError):
        return jsonify(error="se esperaba la posición x, y o el recuadro [x0, y0, x1, y1] como fracción de la imagen"), 400
    if not (0 <= fx <= 1 and 0 <= fy <= 1) or (caja and not all(0 <= v <= 1 for v in caja)):
        return jsonify(error="la posición debe estar dentro de la imagen"), 400

    frame = ultimo_frame
    if frame is None:
        return jsonify(error="todavía no hay imagen de la cámara"), 503
    alto, ancho = frame.shape[:2]
    x, y = min(int(fx * ancho), ancho - 1), min(int(fy * alto), alto - 1)

    avisos, elegido, info = [], None, None
    if caja:
        cx0, cx1 = sorted((int(caja[0] * ancho), int(caja[2] * ancho)))
        cy0, cy1 = sorted((int(caja[1] * alto), int(caja[3] * alto)))
        objeto = segmentar_en_caja(frame, cx0, cy0, cx1, cy1)
        if objeto is None:
            return jsonify(error="no se distingue un objeto dentro del recuadro: dibújalo un poco más grande que el objeto, con fondo alrededor"), 422
        objeto, toca_borde = objeto[:2], objeto[2]
        if toca_borde:
            avisos.append("lo seleccionado toca el borde del recuadro: si no es el objeto completo, dibuja el recuadro más grande")
    else:
        objeto = segmentar_objeto(frame, x, y)
    if objeto is not None:
        contorno, (b, g, r) = objeto
        forma, llenado = clasificar_forma(contorno)
        area = cv2.contourArea(contorno)
        mom = cv2.moments(contorno)
        cx, cy = (mom["m10"] / mom["m00"], mom["m01"] / mom["m00"]) if mom["m00"] else (x, y)
        elegido = (float(cx), float(cy))
        bx, by, bw, bh = cv2.boundingRect(contorno)
        info = {"forma": forma, "llenado": llenado, "area": round(float(area)), "x": round(cx), "y": round(cy),
                "ancho": int(bw), "alto": int(bh)}
        if caja:  # posición original del objeto dentro del recuadro
            info["caja"] = [cx0, cy0, cx1, cy1]
            info["en_caja"] = [round(cx - cx0), round(cy - cy0)]
    else:
        parche = frame[max(y - 5, 0):y + 6, max(x - 5, 0):x + 6].reshape(-1, 3)
        b, g, r = (int(v) for v in np.median(parche, axis=0))
        avisos.append("no se distingue un objeto: solo se tomó el color")
    color = f"#{r:02x}{g:02x}{b:02x}"

    cambios = {"figura_color": color}
    modelo = None
    if info:
        # Forma poco definida (rostro, botella...): se sigue por su apariencia, sin figura
        if llenado[info["forma"]] < SELECCION_FORMA_CLARA:
            info["forma"] = "cualquiera"
        cambios["figura_forma"] = info["forma"]
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (7, 7), 0), cv2.COLOR_BGR2HSV)
        modelo = apariencia(hsv, contorno)
        modelo["contorno"] = contorno  # forma aproximada del objeto, para compararla al seguir
        # Que el objeto elegido pase los filtros de la figura
        if info["forma"] != "cualquiera":
            cobertura = round(max(0.3, llenado[info["forma"]] * 0.9), 2)
            if cobertura < FIGURA_COBERTURA_MIN:
                cambios["figura_cobertura_min"] = cobertura
                avisos.append(f"cobertura mínima bajada a {cobertura}")
        if info["area"] * 0.5 < FIGURA_AREA_MIN:
            cambios["figura_area_min"] = max(1, round(info["area"] * 0.5))
            avisos.append(f"área mínima bajada a {cambios['figura_area_min']} px²")
    _, s, _ = color_hsv(color)
    if GRIS_SAT_MAX <= s and s * 0.7 < FIGURA_SAT_MIN:
        cambios["figura_sat_min"] = max(GRIS_SAT_MAX, round(s * 0.7))
        avisos.append(f"saturación mínima bajada a {cambios['figura_sat_min']}")
    try:
        with lock:
            if etapa != CALIBRAR:
                return jsonify(error="el objeto solo se puede elegir en la etapa Calibrar"), 409
            aplicar_ajustes(cambios, guardar=True)
            seleccion = elegido
            if modelo is not None:
                MODELO = modelo
                guardar_modelo()
                fijar_plantilla(frame, contorno)
    except OSError as e:
        return jsonify(error=f"se aplicó, pero no se pudo guardar ({e})"), 500
    print(f"Objeto tocado en ({x}, {y}): {info or 'sin objeto'} · color {color} (HSV {color_hsv(color)})")
    return respuesta_ajustes(aviso=" · ".join(avisos), seleccion=info)


if __name__ == "__main__":
    cargar_ajustes()
    cargar_modelo()
    cargar_plantilla()
    threading.Thread(target=bucle_camara, daemon=True).start()
    threading.Thread(target=bucle_video, daemon=True).start()
    app.run(host="0.0.0.0", port=PUERTO, threaded=True)
