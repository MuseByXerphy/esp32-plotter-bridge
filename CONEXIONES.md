# Esquema de conexiones — CNC Shield V3

![Esquema de conexiones](esquema-conexiones.png)

Diagrama completo del plotter: ESP32 (puente) → Arduino UNO R3 con
GRBL 1.1f → CNC Shield V3 → motores X/Y y servo de pluma. La fuente del
diagrama es `esquema-conexiones.svg` (editable con cualquier editor de SVG).

## ESP32 ↔ Arduino UNO (por conversor de nivel)

| ESP32 | Conversor | UNO (borde del escudo) | Nota |
|---|---|---|---|
| TX2 · GPIO17 | LV1 → HV1 | D0 (RX) | 3,3 V → 5 V |
| RX2 · GPIO16 | LV2 → HV2 | D1 (TX) | 5 V → 3,3 V, **nunca directo** |
| 3V3 | LV | — | alimenta el lado LV del conversor |
| GND | GND (LV y HV) | GND | común con fuente, escudo y servo |

Alternativa al conversor en una sola dirección: divisor 1k/2k en
UNO TX → ESP32 RX (la otra dirección, 3,3 V → 5 V, funciona directa).
**D0/D1 son los mismos pines del USB-serie del UNO: desconecta el USB
del UNO mientras trazas**, o el USB y la ESP32 pelean por la línea.

## Alimentación

| Fuente | Destino |
|---|---|
| 12 V DC (12–24 V, 3 A mín.) + | Borne azul VMOT del escudo |
| 12 V DC − | Borne azul GND del escudo |
| USB 5 V propio | ESP32 (no del pin 3,3 V del UNO) |
| 5 V (pin 5V del UNO o fuente 5 V externa) | Servo SG90, cable rojo |

La fuente de 12 V alimenta drivers y motores **a través del escudo**,
pero **no alimenta al UNO**: el UNO se alimenta por su USB (solo para
programarlo) o por su jack de barril.

## CNC Shield V3 — drivers y motores

| Zócalo | Driver | Motor | STEP | DIR | EN |
|---|---|---|---|---|---|
| X | A4988 / DRV8825 | NEMA 17 X | D2 | D5 | D8 |
| Y | A4988 / DRV8825 | NEMA 17 Y | D3 | D6 | D8 |
| Z | vacío | — | D4 | D7 | — |
| A | vacío (o clon de Y) | — | D12 | D13 | — |

- Cada motor: 4 hilos, A+ A− B+ B−, al header de su eje.
- Microstepping: jumpers MS1/MS2/MS3 debajo de cada driver.
- **Ajusta el Vref de cada driver con multímetro antes de conectar el
  motor**. En A4988: `I = Vref / (8 × Rs)` (Rs suele ser 0,1 Ω o 0,05 Ω
  según el módulo). En DRV8825 con Rs típico de 0,1 Ω: `I = 2 × Vref`.
  La fórmula depende de Rs: verifica la hoja de datos de tu módulo.
  Un Vref mal puesto quema el motor o el driver.
- El zócalo Z queda vacío: la pluma es servo, no stepper Z. El zócalo A
  sirve para un segundo motor Y (clon, con los jumpers del escudo).

## Finales de carrera y servo de pluma

| Señal | Header del escudo | Pin UNO | Función en GRBL 1.1 |
|---|---|---|---|
| Final X− | X− | D9 | límite / homing X |
| Final Y− | Y− | D10 | límite / homing Y |
| Servo SG90, señal (naranja) | Z+ | D11 | PWM del husillo |
| Servo SG90, rojo / marrón | 5 V / GND | — | alimentación del servo |
| (si se usa límite Z) | SpnEn | D12 | límite Z |

**¡Ojo con los rótulos del escudo!** El escudo se diseñó antes de GRBL
1.1 y en 1.1 dos funciones cambiaron de pin: el header **Z+/Z− (D11) es
la salida PWM del husillo, no el límite Z**, y **SpnEn (D12) es el límite
Z**. Si conectas el final Z al header Z+ no funciona el homing, y si
conectas el servo a SpnEn tampoco se mueve.

## El servo y GRBL

GRBL 1.1 de serie genera el PWM del husillo a **1 kHz**; un servo RC
necesita **~50 Hz (pulsos de 1–2 ms)**. Con GRBL de serie el servo no
se mueve. El firmware instalado en este Arduino es **Grbl_Pen_Servo**
(https://github.com/bdring/Grbl_Pen_Servo), GRBL 1.1f con fecha de
compilación 20170801: el servo va al header Z+ (D11, 61 Hz) y la pluma
se mueve con **Z** (Z mayor que 0 arriba, Z en 0 o menos abajo); el
recorrido se ajusta con `PEN_SERVO_DOWN` (31) y `PEN_SERVO_UP` (16)
en `spindle_control.c:47-48`. `M3`/`M5` solo encienden el pin D12 y no
mueven la pluma. Otra opción, si algún día se cambia de firmware, es
**grbl-servo** (cprezzi/grbl-servo), que mueve la pluma con `M3 S…`,
o un convertidor PWM→servo entre el header Z+ y el servo. Detalle
completo en `FIRMWARE_GRBL.md`.

El remitente `enviar_gcode.py` **no bloquea M3/M5** (solo M0/M1 están
prohibidos), así que el G-code con la pluma pasa tal cual.

## Ajustes de GRBL que tocan este esquema

- `$22=1` para activar el homing (con los finales en X− e Y−). Si lo
  activas, pon `USAR_HOMING = true` en el sketch del puente para que
  envíe `$H` en vez de `$X` al arrancar.
- `$100` / `$101`: pasos/mm de X e Y, según tu mecánica
  (pasos por vuelta × microstepping / mm por vuelta). Hay que calibrarlos.
- `$3`: invierte la dirección de un eje si se mueve al revés.
- `$30` / `$31`: rango de velocidad del husillo; con Grbl_Pen_Servo no
  mueven la pluma (el recorrido del servo lo definen `PEN_SERVO_DOWN` y
  `PEN_SERVO_UP`).
- `$32=0`: modo láser apagado (es un plotter de pluma, no un láser).
