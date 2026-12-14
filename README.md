# Puente ESP32 → Arduino UNO con GRBL 1.1

Servidor (internet) → MQTT → ESP32 → Serial2 (115200) → Arduino UNO con GRBL 1.1.

## Qué es

Un puente para mandar G-code desde un servidor por internet hasta el Arduino
UNO de un plotter casero con GRBL 1.1, pasando por una ESP32. La ESP32 recibe
el G-code por MQTT y lo reenvía al UNO por Serial2 a 115200 baudios.

## Aviso de seguridad: léelo antes de conectar nada

**No probado en hardware real. No apto para uso desatendido.**
Cuando se pruebe, que sea supervisado y sin pluma.

- Antes de cualquier prueba, **verifica el paro físico de la máquina**.
- Haz las pruebas **sin pluma** y con la máquina a la vista.
- No dejes el plotter funcionando sin supervisión.
- Este puente **aún no se ha probado en hardware real**: el sketch compila,
  pero eso no sustituye a una prueba física supervisada.
- La ESP32 **aún no se ha conectado a la CNC Shield V3**: la integración
  completa está sin probar en la máquina real. Tenlo en cuenta antes de
  montar la tuya.

## Qué necesitas (hardware)

El sketch no corrige el cableado; esto es obligatorio:

- **Conversor de nivel o divisor 1k/2k** entre el UNO y la ESP32:
  - UNO TX (pin 1, 5 V) → conversor de nivel o divisor 1k/2k → ESP32 RX2 (GPIO16).
  - ESP32 TX2 (GPIO17, 3,3 V) → conversor → UNO RX (pin 0).
  - **GND común.**
  - **Nunca 5 V directo a un GPIO de la ESP32.**
- **No alimentes la ESP32 desde el pin 3,3 V del UNO** (picos de WiFi ~250 mA).
- **GPIO16/17 son PSRAM en módulos ESP32-WROVER**: verifica tu placa.
- **No conectes el USB del UNO mientras trabaja el plotter** (pelea por los
  pines 0/1 y reinicia el UNO).
- Con `USAR_HOMING=false` + `$X` las coordenadas quedan sin referenciar: fija
  un origen conocido o activa homing si tienes finales de carrera.

## Conexiones (CNC Shield V3)

![Esquema de conexiones](esquema-conexiones.png)

El esquema completo está en `CONEXIONES.md` y en `esquema-conexiones.svg`
(fuente editable). Resumen: la ESP32 habla por Serial2 (GPIO16/17) con el
UNO por D0/D1 a través de un conversor de nivel; el UNO lleva el CNC Shield
V3 con drivers A4988/DRV8825 en X e Y; la pluma es un servo SG90 en el
header Z+ (D11, PWM del husillo en GRBL 1.1); los finales de carrera van a
X− (D9) e Y− (D10).

**El servo necesita Grbl_Pen_Servo** (el PWM de GRBL 1.1 es de 1 kHz y un
servo RC necesita ~50 Hz): con GRBL de serie no se mueve.

## Firmware GRBL del UNO (Grbl_Pen_Servo 1.1f)

El UNO corre **Grbl_Pen_Servo**, GRBL 1.1f adaptado para plotters con servo
de pluma, del repositorio https://github.com/bdring/Grbl_Pen_Servo
(proyecto Buildlog.net, "The Polar Coaster"). Es el software instalado en el
Arduino de este plotter: reporta `Grbl 1.1f` con fecha de compilación
`20170801`. La pluma se mueve con **Z** (Z mayor que 0 arriba, Z en 0 o
menos abajo), no con `M3 S...`; el recorrido del servo se ajusta con dos
parámetros en `spindle_control.c:47-48`: `PEN_SERVO_DOWN` (31) y
`PEN_SERVO_UP` (16). El `.hex` listo para flashear está en
`firmware/grbl_v1.1f_Pen_Servo.hex`. Todo el detalle está en
`FIRMWARE_GRBL.md`, incluido el otro candidato (cprezzi/grbl-servo,
`firmware/grbl_v1.1f_Servo.hex`), que mueve la pluma con `M3 S...` y no
coincide con la fecha de este Arduino.

## Configuración del broker MQTT

El broker viene vacío a propósito (`MQTT_BROKER = ""`): cada quien usa su
propio broker y los brokers públicos están bloqueados salvo que actives el
flag explícito de pruebas. TLS viene apagado por defecto
(`USAR_MQTT_TLS 0`). Para uso real, configura un broker privado con
usuario/clave y TLS (8883).

## Primer arranque

1. Sube el sketch a la ESP32 (Arduino IDE o `arduino-cli` con el core esp32
   3.3.13, PubSubClient 2.8.0 y ArduinoJson 7.4.3).
2. Abre el monitor serie a 115200 y **anota el token del panel y la clave del
   AP** que se imprimen al arrancar. Se imprimen **una sola vez** por el
   monitor serie. Sin ellos no entras al panel.
3. Si la ESP32 no tiene WiFi guardado, crea la red `Plotter-ESP32`: conéctate
   con la clave del paso 2 y abre `http://192.168.4.1` para poner tu WiFi.
   También puedes ponerlo por serie con el comando `wifi`.
4. Ya conectada, el panel queda en su IP local y en
   `http://plotter-esp32.local` (mDNS). Comandos serie: `wifi | info |
   borrar | token | ayuda`.

## Cómo enviar un trabajo

El remitente es `enviar_gcode.py` (PC/servidor → MQTT → ESP32). Comprueba
`/api/status` antes de enviar (con el token del panel) y, si el puente se
reinicia a mitad del trabajo (`ultimo-ok` vuelve a 0), **no reenvía desde 0**:
aborta y sale con error, para no duplicar trazos ya dibujados. Tampoco sigue
redirecciones HTTP: el token no se reenvía a otro destino.

```bash
pip install paho-mqtt
python3 enviar_gcode.py archivo.gcode --broker TU_BROKER --api-token TU_TOKEN
```

## Funciones del panel y de la API

- **Panel con token.** Al primer arranque la ESP32
  genera un token por dispositivo, lo guarda en Preferences y lo imprime por
  el monitor serie (también con el comando `token`). Todas las rutas POST y
  `/api/*` exigen la cabecera `X-Api-Token` o la cookie de sesión de
  `POST /login`; `?token=` y el campo `tok` no se aceptan. `/login`, el
  portal cautivo y `/` en modo AP responden sin token. La clave del AP también es aleatoria por
  dispositivo y se imprime al arrancar. Sin el token no se puede cambiar el
  WiFi ni controlar el plotter desde la red.
- **Portal cautivo** con endpoints de detección (`/generate_204`,
  `/hotspot-detect.html`, `/connecttest.txt`, `/ncsi.txt`, `/redirect`) para
  configurar el WiFi desde el punto de acceso propio (`Plotter-ESP32`,
  `http://192.168.4.1`).
- **Cambiar el WiFi con trabajo en curso está prohibido** (409): por serie,
  por panel y por API. Un microcorte de WiFi/MQTT da 15 s de gracia con feed
  hold (`!`) y reanudación (`~`); si el broker no vuelve antes de la gracia,
  el trabajo aborta con motivo `sin-mqtt`.
- **Alarma pendiente que sobrevive al reinicio.** La marca se guarda en NVS
  (`plotteralm`/`pend`); al arrancar, si hay alarma pendiente no se envía
  `$X` ni se marca GRBL listo: solo el Reset del operador (panel o control)
  la borra.
- **Pausa/reanudar/reset se encolan y se procesan en orden**, también
  mientras se espera un `ok`.
- **La cola valida longitudes antes de copiar.** Cola llena y mensajes MQTT
  largos se reportan con `error:<seq>:cola-llena`, no se pierden en silencio.
- **Endpoint `/api/md2gcode` para md2gcode.** El panel guarda los 15
  parámetros de md2gcode (fuente, orientación, tamaños, márgenes, jitter,
  texto ≤ 1024 B) en Preferences y los expone por `GET /api/md2gcode`; el
  puente de la computadora los lee, renderiza y manda el G-code. Validación
  todo o nada, 400 con el campo, 409 si hay trabajo en curso.
- **`/api/status` completo para agentes**: versión, WiFi (SSID, IP, RSSI,
  canal), MQTT, GRBL (listo, estado Idle/Run/Hold/Alarm), trabajo (id, total,
  siguiente seq, último ok, progreso %, en cola, esperando ok/idle, fin
  recibido), heap, uptime, contadores de descartes, último error, URL real
  del panel y lista de endpoints. Con CORS y `OPTIONS`, acepta formulario o
  JSON en `/api/control` y `/api/wifi`.
- **`?` de Idle cada 1 s.** El `fin` solo se publica tras ver `<Idle>` real;
  el `ok` de M2/M30 no publica `fin` por sí solo.
- **`limpiarGcode` respeta `;` dentro de paréntesis**; una línea que queda
  vacía tras limpiar se confirma sin enviarla a GRBL.
- **`esperarLineaSetup` guarda una ALARM en el saludo** (la marca queda
  pendiente del operador y no se sigue hacia `$X`) y atiende el panel
  mientras espera, para que el portal no muera durante el arranque.
- **M_START idempotente** (reintento del mismo job) y valida `total > 0`;
  **M_ABORT valida el job**; `abortarTrabajo` resetea toda la secuencia.
- **Reconexión MQTT con backoff** (5 s → 60 s) y `socketTimeout` de 3 s.
- **`borrar` borra de verdad** la credencial (`WiFi.disconnect(true, true)`).

## Archivos del repositorio

- `esp32_plotter_bridge/esp32_plotter_bridge.ino`: sketch para la ESP32
- `enviar_gcode.py`: remitente en Python (PC/servidor → MQTT → ESP32)
- `README.md`: este archivo
- `CONEXIONES.md` y `esquema-conexiones.svg`: esquema de conexiones
- `FIRMWARE_GRBL.md`: detalle del firmware GRBL del UNO
- `firmware/grbl_v1.1f_Pen_Servo.hex`: firmware listo para flashear

## Proyectos relacionados

Este proyecto y los demás de la familia (md2gcode y el expansor de glifos) se
pueden descargar desde la página https://musebyxerphy.github.io/ .

- [md2gcode](https://github.com/MuseByXerphy/md2gcode): proyecto relacionado
  (el endpoint `/api/md2gcode` de este puente está pensado para él).

## Dudas o errores

Si tienes una duda, si algo no te funciona o si encuentras un error en el
programa, abre un aviso (issue) en este repositorio:
https://github.com/MuseByXerphy/esp32-plotter-bridge/issues

Describe qué hiciste, qué esperabas y qué pasó. Así queda registrado y se
puede corregir.

## Hazlo crecer

Si modificas el programa, le añades una integración nueva o corriges algo,
no dudes en subirlo al repositorio principal con un pull request. El punto
es que esto vaya creciendo entre todos. Si no sabes si tu cambio encaja,
abre primero un aviso (issue) y lo platicamos.

## Límites conocidos

- El broker viene vacío y el público está bloqueado salvo flag explícito
  de pruebas; TLS viene apagado (`USAR_MQTT_TLS 0`). Para uso real, broker
  privado con usuario/clave y TLS (8883).
- Incompatibilidad conocida: el G-code de md2gcode trae `G92 X0 Y0 Z0` y
  `enviar_gcode.py` lo rechaza. No quites el `G92` sin revisar antes el
  origen de coordenadas de la máquina.
- La clave WiFi se guarda en claro en Preferences (NVS sin cifrado).
- Sin persistencia del trabajo entre reinicios: si la ESP32 se reinicia a
  mitad de un trabajo, hay que revisar la máquina y volver a empezar.
- Si una alarma se dispara con la ESP32 apagada, GRBL la transmite una sola
  vez y nadie la guarda: al arrancar se envía `$X` y se marca listo con
  coordenadas sin referenciar (solo con causas transitorias: ALARM:3,
  ALARM:2, final pulsado y soltado). Tras cualquier corte o reinicio, revisar
  la máquina antes de pulsar Reset y no fiarse del `listo` tras el arranque.
- No publicar `reset` retenido en el tópico de control: desbloquearía la
  alarma al reconectar; restringirlo con la ACL.
- La ESP32 no puede correr Tailscale: para entrar al panel desde fuera de
  casa hace falta un enrutador de subred Tailscale en tu red.