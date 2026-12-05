# Firmware GRBL para el plotter — Grbl_Pen_Servo 1.1f

El Arduino UNO de este plotter corre **Grbl_Pen_Servo**, una versión
de GRBL 1.1f adaptada para plotters con servo de pluma.

- Repositorio original: https://github.com/bdring/Grbl_Pen_Servo
- Proyecto del autor: Buildlog.net, "The Polar Coaster"
  (https://www.buildlog.net/blog/2017/08/the-polar-coaster-a-drink-coaster-drawing-machine/)
- Generador de G-code que va con este firmware: **GRBL-Plotter**,
  https://grbl-plotter.de (convierte gráficos a G-code y traduce
  pluma arriba/abajo a movimientos en Z).

## Por qué este es el firmware

Lo que reporta el Arduino del usuario al conectar:

```
Grbl 1.1f ['$' for help]
[VER:1.1f.20170801:
```

Verificado por Muse en el código fuente original: este repositorio
es GRBL 1.1f con fecha de compilación **20170801** (`grbl/grbl.h:26`),
exactamente la que reporta el Arduino. El otro candidato,
cprezzi/grbl-servo, reporta `20170302` y mueve la pluma con `M3 S…`;
este mueve la pluma con **Z** (ver abajo). El servo del usuario funciona
con este firmware, y en su README está la imagen del portaplumas con
el servo (ver `plotter-bdring.jpg`).

## El archivo listo para flashear

`firmware/grbl_v1.1f_Pen_Servo.hex` — compilado por Muse desde el
código fuente original (bdring/Grbl_Pen_Servo, rama principal), con
avr-gcc para ATmega328P a 16 MHz. Verificado: el binario contiene el
saludo `Grbl 1.1f ['$' for help]` y `[VER:1.1f.20170801:`.

## Cómo mueve la pluma (importante: es con Z, no con M3)

En este firmware la pluma **no** se mueve con `M3 S…`. Se mueve con
la posición Z del G-code (`grbl/spindle_control.c`, función
`set_pen_pos()`, llamada desde el motor de pasos en cada movimiento):

- **Z mayor que 0** → pluma **arriba**
- **Z en 0 o menos** → pluma **abajo**

`M3`/`M5` solo encienden/apagan el pin de habilitado del husillo
(D12); no mueven la pluma. GRBL-Plotter genera el G-code así por
defecto para este firmware (traducción de pluma arriba/abajo a Z).

## Los dos parámetros del recorrido del servo

Son los que controlan cuánto sube y baja la pluma. Están en
`grbl/spindle_control.c:47-48` del código original:

```c
#define PEN_SERVO_DOWN     31
#define PEN_SERVO_UP       16
```

- `PEN_SERVO_UP = 16` → posición de pluma arriba.
- `PEN_SERVO_DOWN = 31` → posición de pluma abajo.

Para **aumentar o disminuir cuánto sube/baja el servo**, cambia esos
dos números y recompila. Si el servo gira al revés de lo que quieres,
intercámbialos (el propio código lo dice: "If your servo is going the
wrong way, swap them"). Ojo: no pongas valores que hagan tope al
servo contra su fin de carrera, se puede sobrecalentar y dañar.

La señal del servo sale por el pin **D11** (header Z+ del CNC Shield
V3), a 61 Hz. El modo servo se activa con `#define PEN_SERVO` en
`grbl/cpu_map.h:32` (ya viene activo en este repositorio).

## Cómo se usa con el puente ESP32 (v2.4)

- La señal del servo sale por el header **Z+ (D11)** del escudo.
- El G-code usa `G0 Z5` para subir la pluma y `G1 Z0` para bajarla.
  Ver `prueba-plotter.gcode`: un cuadrado de 20x20 mm de prueba.
- El remitente `enviar_gcode.py` pasa los movimientos Z tal cual
  (solo M0/M1 están prohibidos).
- Al arrancar, el puente envía `$X` (o `$H` si `USAR_HOMING = true`).

## Cómo flashearlo al UNO

Desconecta la ESP32 de los pines D0/D1 del UNO antes de flashear
(el USB del UNO usa esos mismos pines).

Con XLoader (Windows, viene con el instalador de GRBL-Plotter):

1. Device: `Uno(ATmega328)`, baudrate `115200`, puerto COM del UNO.
2. Selecciona `grbl_v1.1f_Pen_Servo.hex` y pulsa Upload.

Con avrdude (Linux / macOS / Windows):

```bash
avrdude -c arduino -p atmega328p -P /dev/ttyUSB0 -b 115200 \
  -U flash:w:firmware/grbl_v1.1f_Pen_Servo.hex:i
```

(En Windows el puerto es `COMx`, por ejemplo `-P COM3`.)

Al conectar por el monitor serie a 115200 debe saludar:

```
Grbl 1.1f ['$' for help]
```

Después, con `$$` revisa los ajustes (`$100`/`$101` pasos/mm, `$3`
dirección, `$22=1` si usas homing).

## Si quieres recompilarlo tú

```bash
git clone https://github.com/bdring/Grbl_Pen_Servo.git
cd Grbl_Pen_Servo
# edita grbl/spindle_control.c (PEN_SERVO_DOWN / PEN_SERVO_UP)
# Grbl se instala como librería de Arduino; copia estos archivos
# sobre los de Grbl como dice el README del repositorio.
```

## El otro candidato: cprezzi/grbl-servo

Existe otra variante parecida, https://github.com/cprezzi/grbl-servo
(la que distribuye GRBL-Plotter como `grbl_v1.1f_Servo.hex`):

- Reporta `[VER:1.1f.20170302:` (no coincide con el Arduino del usuario).
- Mueve la pluma con `M3 S…` / `M5`, no con Z.
- Sus dos parámetros son `SPINDLE_PWM_MIN_VALUE = 7` (0,5 ms) y
  `SPINDLE_PWM_MAX_VALUE = 38` (2,5 ms) en `grbl/cpu_map.h:127-130`,
  con `SPINDLE_IS_SERVO` en `grbl/config.h:377` y `$30=255`.
- Su `.hex` queda también en este repositorio como
  `firmware/grbl_v1.1f_Servo.hex`, por si algún día hace falta.

El saludo `Grbl 1.1f ['$' for help]` es igual en los tres (de serie,
bdring y cprezzi); lo que los distingue es la fecha de `$I` y cómo
mueven la pluma (Z contra `M3 S…`).
