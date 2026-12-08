# Puente ESP32 → Arduino UNO con GRBL 1.1

Servidor (internet) → MQTT → ESP32 → Serial2 (115200) → Arduino UNO con GRBL 1.1.

## Qué es

Un puente para mandar G-code desde un servidor por internet hasta el Arduino
del plotter, pasando por una ESP32. Versión 2.6.5 (Claude; corrige D1 y D2
de la revisión de Claude de la v2.6.4). Verificado por Muse: el sketch
compila limpio con TLS=0 (1,043,469 bytes, 79% de flash; 60,600 bytes, 18%
de RAM) y con TLS=1 (1,159,313 bytes, 88% de flash; 61,176 bytes, 18% de
RAM), y la suite pasa 214/214. **APTO para pruebas reales supervisadas
solo sin pluma; NO APTO para uso desatendido. No probada en hardware
real.**

## Archivos

- `esp32_plotter_bridge/esp32_plotter_bridge.ino` — sketch para la ESP32
- `enviar_gcode.py` — remitente en Python (PC/servidor → MQTT → ESP32)
- `README.md` — este archivo

## Qué trae el puente

- **Panel con token.** Ya no hay rutas abiertas. Al primer arranque la ESP32
  genera un token por dispositivo, lo guarda en Preferences y lo imprime **una
  sola vez** por el monitor serie (también con el comando `token`). Todas las
  rutas POST y `/api/*` exigen la cabecera `X-Api-Token` (también valen
  `?token=` o el campo `tok` del formulario). La clave del AP también es
  aleatoria por dispositivo y se imprime al arrancar. Sin el token no se
  puede cambiar el WiFi ni controlar el plotter desde la red.
- **Sin `String` en páginas ni JSON.** Sin escaneo WiFi dentro de los handlers
  (ahora es asíncrono, con caché); ningún handler bloquea el loop; el reinicio
  se programa en `loop()`, nunca dentro del handler.
- **WiFi.mode nunca cambia en caliente.** El AP se apaga solo con
  `softAPdisconnect()`; el AP usa el canal de la STA para no dejarla sin red.
  Portal cautivo con endpoints de detección (`/generate_204`,
  `/hotspot-detect.html`, `/connecttest.txt`, `/ncsi.txt`, `/redirect`).
- **Cambiar el WiFi con trabajo en curso está prohibido** (409): por serie,
  por panel y por API. Un microcorte de WiFi/MQTT ya no aborta de inmediato:
  15 s de gracia con feed hold (`!`) y reanudación (`~`).
- **D1: con MQTT caído y WiFi activo, el trabajo ya aborta.** (v2.6.5) La
  pausa de red y su marca ya no se borran en cada vuelta: la gracia de 15 s
  acumula y al vencer aborta con motivo `sin-mqtt`; si el broker vuelve
  antes de la gracia, reanuda; si vuelve tarde, aborta en vez de reanudar.
- **D2: la alarma pendiente sobrevive al reinicio.** (v2.6.5) La marca se
  guarda en NVS (`plotteralm`/`pend`); al arrancar, si hay alarma
  pendiente no se envía `$X` ni se marca GRBL listo: solo el Reset del
  operador (panel o control) la borra.
- **Pausa/reanudar/reset se encolan y se procesan en orden**, también mientras
  se espera un `ok` (antes una pausa podía tardar 120 s en llegar durante un
  G4). Sin centinelas 0xFFFE/0xFFFF: hay tipos de mensaje propios.
- **La cola valida longitudes ANTES de copiar.** Nada de `strncpy` que trunca
  en silencio una línea o un `job`. Cola llena y mensajes MQTT largos se
  reportan con `error:<seq>:cola-llena`, no se pierden en silencio.
- **Endpoint `/api/md2gcode` para md2gcode.** El panel guarda los 15
  parámetros de md2gcode (fuente, orientación, tamaños, márgenes, jitter,
  texto ≤ 1024 B) en Preferences y los expone por `GET /api/md2gcode`; el
  puente de la computadora los lee, renderiza y manda el G-code (ese
  puente está en trabajo; ver el repo de md2gcode). Validación todo o
  nada, 400 con el campo, 409 si hay trabajo en curso.
- **Auth y JSON endurecidos.** La cookie del panel ya no acepta cualquier
  texto que contenga el token (comparación en tiempo constante del
  `panel_token=` extraído) y el parser JSON ya no corrompe los escapes
  (`\n`, `\u00e9`). El endpoint `/api/md2gcode` usa ArduinoJson, con
  tipos, duplicados y documento completo validados.
- **`/api/status` completo para agentes**: versión, WiFi (SSID, IP, RSSI,
  canal), MQTT, GRBL (listo, estado Idle/Run/Hold/Alarm), trabajo (id, total,
  siguiente seq, último ok, progreso %, en cola, esperando ok/idle, fin
  recibido), heap, uptime, contadores de descartes, último error, URL real
  del panel y lista de endpoints. Con CORS y `OPTIONS`, acepta formulario o
  JSON en `/api/control` y `/api/wifi`.
- **`?` de Idle cada 1 s.** El `fin` solo se publica tras ver `<Idle>` real;
  el `ok` de M2/M30 ya no publica `fin` por sí solo.
- **`limpiarGcode` respeta `;` dentro de paréntesis**; una línea que queda
  vacía tras limpiar se confirma sin enviarla a GRBL (antes abortaba).
- **`esperarLineaSetup` guarda una ALARM en el saludo** (la marca queda
  pendiente del operador y no se sigue hacia `$X`) y atiende el panel
  mientras espera, para que el portal no muera durante el arranque.
- **M_START idempotente** (reintento del mismo job) y valida `total > 0`;
  **M_ABORT valida el job**; `abortarTrabajo` resetea toda la secuencia.
- **Reconexión MQTT con backoff** (5 s → 60 s) y `socketTimeout` de 3 s.
- **`borrar` borra de verdad** la credencial (`WiFi.disconnect(true, true)`).

## El remitente (`enviar_gcode.py`)

Igual protocolo v2 que antes, con dos mejoras: comprueba `/api/status` antes
de enviar (con el token del panel) y, si el puente se reinicia a mitad del
trabajo (`ultimo-ok` vuelve a 0), **no reenvía desde 0**: aborta y sale con
error, para no duplicar trazos ya dibujados. Tampoco sigue redirecciones
HTTP: el token no se reenvía a otro destino.

```bash
pip install paho-mqtt
python3 enviar_gcode.py archivo.gcode --api-token TU_TOKEN
```

## Primer arranque

1. Sube el sketch a la ESP32 (Arduino IDE o `arduino-cli` con el core esp32
   3.3.13, PubSubClient 2.8.0 y ArduinoJson 7.4.3).
2. Abre el monitor serie a 115200 y **anota el token del panel y la clave del
   AP** que se imprimen al arrancar. Sin ellos no entras al panel.
3. Si la ESP32 no tiene WiFi guardado, crea la red `Plotter-ESP32`: conéctate
   con la clave del paso 2 y abre `http://192.168.4.1` para poner tu WiFi.
   También puedes ponerlo por serie con el comando `wifi`.
4. Ya conectada, el panel queda en su IP local y en
   `http://plotter-esp32.local` (mDNS). Comandos serie: `wifi | info |
   borrar | token | ayuda`.

## Firmware GRBL del UNO (Grbl_Pen_Servo 1.1f)

El UNO corre **Grbl_Pen_Servo**, GRBL 1.1f adaptado para plotters con servo
de pluma, del repositorio https://github.com/bdring/Grbl_Pen_Servo
(proyecto Buildlog.net, "The Polar Coaster"). Es el software instalado en
el Arduino de este plotter: reporta `Grbl 1.1f` con fecha de compilación
`20170801`. La pluma se mueve con **Z** (Z mayor que 0 arriba, Z en 0 o
menos abajo), no con `M3 S…`; el recorrido del servo se ajusta con dos
parámetros en `spindle_control.c:47-48`: `PEN_SERVO_DOWN` (31) y
`PEN_SERVO_UP` (16). El `.hex` listo para flashear está en
`firmware/grbl_v1.1f_Pen_Servo.hex`. Todo el detalle está en
`FIRMWARE_GRBL.md`, incluido el otro candidato (cprezzi/grbl-servo,
`firmware/grbl_v1.1f_Servo.hex`), que mueve la pluma con `M3 S…` y no
coincide con la fecha de este Arduino.

## Esquema de conexiones (CNC Shield V3)

![Esquema de conexiones](esquema-conexiones.png)

El esquema completo está en `CONEXIONES.md` y en `esquema-conexiones.svg`
(fuente editable). Resumen: la ESP32 habla por Serial2 (GPIO16/17) con el
UNO por D0/D1 a través de un conversor de nivel; el UNO lleva el CNC Shield
V3 con drivers A4988/DRV8825 en X e Y; la pluma es un servo SG90 en el
header Z+ (D11, PWM del husillo en GRBL 1.1); los finales de carrera van a
X− (D9) e Y− (D10). **El servo necesita Grbl_Pen_Servo** (el PWM de GRBL 1.1
es de 1 kHz y un servo RC necesita ~50 Hz): con GRBL de serie no se mueve.

## Hardware obligatorio (el sketch no lo corrige)

- UNO TX (pin 1, 5 V) → conversor de nivel o divisor 1k/2k → ESP32 RX2 (GPIO16).
  **Nunca 5 V directo a un GPIO de la ESP32.**
- ESP32 TX2 (GPIO17, 3,3 V) → conversor → UNO RX (pin 0). GND común.
- No alimentes la ESP32 desde el pin 3,3 V del UNO (picos de WiFi ~250 mA).
- GPIO16/17 son PSRAM en módulos ESP32-WROVER: verifica tu placa.
- No conectes el USB del UNO mientras trabaja el plotter (pelea por los
  pines 0/1 y reinicia el UNO).
- `USAR_HOMING=false` + `$X` deja las coordenadas sin referenciar: fija un
  origen conocido o activa homing si tienes finales de carrera.

## Límites conocidos

- Broker `test.mosquitto.org:1883` sin auth ni TLS, solo para pruebas. Para
  uso real, broker privado con usuario/clave y TLS (8883).
- La clave WiFi se guarda en claro en Preferences (NVS sin cifrado).
- Sin persistencia del trabajo entre reinicios: si la ESP32 se reinicia a
  mitad de un trabajo, hay que revisar la máquina y volver a empezar.
- Si una alarma se dispara con la ESP32 apagada, GRBL la transmite una
  sola vez y nadie la guarda: al arrancar se envía `$X` y se marca listo
  con coordenadas sin referenciar (solo con causas transitorias: ALARM:3,
  ALARM:2, final pulsado y soltado). Tras cualquier corte o reinicio,
  revisar la máquina antes de pulsar Reset y no fiarse del `listo` tras
  el arranque.
- No publicar `reset` retenido en el tópico de control: desbloquearía la
  alarma al reconectar; restringirlo con la ACL.
- La ESP32 no puede correr Tailscale: para entrar al panel desde fuera de
  casa hace falta un enrutador de subred Tailscale en tu red.
