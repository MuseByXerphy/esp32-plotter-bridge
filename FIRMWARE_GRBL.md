# Firmware GRBL para el plotter — grbl-servo 1.1f

El Arduino UNO de este plotter corre **grbl-servo**, una versión de GRBL
1.1f adaptada para plotters con servo de pluma.

- Repositorio original: https://github.com/cprezzi/grbl-servo
- Generador de G-code que va con este firmware: **GRBL-Plotter**,
  https://grbl-plotter.de (convierte gráficos a G-code y traduce
  pluma arriba/abajo a `M3 S…` / `M5`).

## El archivo listo para flashear

`firmware/grbl_v1.1f_Servo.hex` — compilado por Muse desde el código
fuente original (cprezzi/grbl-servo, rama principal), con avr-gcc 7.3.0
para ATmega328P a 16 MHz. Verificado: el binario contiene el saludo
`Grbl 1.1f ['$' for help]` y `[VER:1.1f.20170302:`.

## Cómo saber cuál tienes instalado

El saludo `Grbl 1.1f ['$' for help]` es **igual** en los dos, así que
no distingue nada. Lo que los distingue es la fecha de compilación,
que se ve con el comando `$I` (o al conectar):

| Lo que reporta | Qué es |
|---|---|
| `[VER:1.1f.20170302:` | **grbl-servo** (este): PWM a 61 Hz, rango 0,5–2,5 ms |
| `[VER:1.1f.20170801:` | **GRBL 1.1f de serie** (oficial gnea): PWM a 1 kHz |

Comprobado por Muse: el `.hex` de grbl-servo que distribuye
GRBL-Plotter y el compilado desde el fuente reportan `20170302`;
la versión oficial de serie es el tag `v1.1f.20170801` de gnea/grbl.

Prueba rápida con multímetro (con `$30=255`): `M3 S255` y mide el
pin D11 (header Z+ del escudo). Con el de serie marca **5 V fijos**;
con el de servo marca **~0,8 V** (pulsos de 2,5 ms a 61 Hz).

Si tu Arduino reporta `20170801`, tienes el de serie: el servo no se
mueve bien con `M3 S…` y hay que flashear el `.hex` de este
repositorio para usarlo como pluma.

## Qué lo hace distinto de GRBL de serie

En `grbl/config.h:377` está activo:

```c
#define SPINDLE_IS_SERVO
```

Con eso, el PWM del husillo (pin D11, header Z+ del CNC Shield V3)
pasa de 1 kHz a **61 Hz** (prescaler 1/1024) y su rango queda en
**0,5–2,5 ms**, que es lo que entiende un servo RC. Con GRBL de serie
el servo no se mueve.

## Los dos parámetros del recorrido del servo

Son los que controlan cuánto sube y baja la pluma. Están en
`grbl/cpu_map.h:127-130` del código original:

```c
#ifdef SPINDLE_IS_SERVO
  #define SPINDLE_PWM_MAX_VALUE     38  // set max pulse duration to 2.5ms
  #ifndef SPINDLE_PWM_MIN_VALUE
    #define SPINDLE_PWM_MIN_VALUE   7   // set min pulse duration to 0.5ms
  #endif
```

- `SPINDLE_PWM_MIN_VALUE = 7` → pulso de **0,5 ms** (un extremo del servo).
- `SPINDLE_PWM_MAX_VALUE = 38` → pulso de **2,5 ms** (el otro extremo).

Para **aumentar o disminuir cuánto sube/baja el servo**, cambia esos
dos números y recompila (el rango interno va de 7 a 38, unas 32
posiciones; en la práctica el servo usa 1–2 ms). Si el servo gira al
revés de lo que quieres, no toques estos valores: invierte el brazo o
los valores S en el G-code.

También se puede afinar con los ajustes de GRBL en EEPROM, sin
recompilar: `$30=255` para que el rango de S sea 0–255 (así cada
unidad de S mueve el servo un paso).

## Cómo se usa con el puente ESP32 (v2.4)

- La señal del servo sale por el header **Z+ (D11)** del escudo.
- El G-code lleva `M3S0` al principio (activa el servo) y `M5` al
  final (lo suelta). `M3 S…` mueve la pluma; `M5` la suelta.
- El remitente `enviar_gcode.py` **no bloquea M3/M5** (solo M0/M1
  están prohibidos), así que el G-code de GRBL-Plotter pasa tal cual.
- Al arrancar, el puente envía `$X` (o `$H` si `USAR_HOMING = true`).

## Cómo flashearlo al UNO

Desconecta la ESP32 de los pines D0/D1 del UNO antes de flashear
(el USB del UNO usa esos mismos pines).

Con XLoader (Windows, viene con el instalador de GRBL-Plotter):

1. Device: `Uno(ATmega328)`, baudrate `115200`, puerto COM del UNO.
2. Selecciona `grbl_v1.1f_Servo.hex` y pulsa Upload.

Con avrdude (Linux / macOS / Windows):

```bash
avrdude -c arduino -p atmega328p -P /dev/ttyUSB0 -b 115200 \
  -U flash:w:firmware/grbl_v1.1f_Servo.hex:i
```

(En Windows el puerto es `COMx`, por ejemplo `-P COM3`.)

Al conectar por el monitor serie a 115200 debe saludar:

```
Grbl 1.1f ['$' for help]
```

Después, con `$$` revisa los ajustes (`$100`/`$101` pasos/mm, `$3`
dirección, `$22=1` si usas homing, `$30=255` para el servo).

## Si quieres recompilarlo tú

```bash
git clone https://github.com/cprezzi/grbl-servo.git
cd grbl-servo
# edita grbl/cpu_map.h (SPINDLE_PWM_MIN_VALUE / SPINDLE_PWM_MAX_VALUE)
# o grbl/config.h (SPINDLE_IS_SERVO)
make        # genera grbl.hex con avr-gcc
```
