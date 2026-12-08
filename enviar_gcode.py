#!/usr/bin/env python3
"""enviar_gcode.py - remitente para el puente ESP32 -> GRBL 1.1 (v2.6.4).

Protocolo v2.1 (sin cambio de protocolo desde v2.6.1):
    gcode   -> START|job|total, LINE|seq|gcode, END|job, ABORT|job, PREGUNTA|seq
    ack     <- inicio:<job>, ok:<job>:<seq>, fin:<job>:<seq>,
               error:<job>:<seq>:<motivo>, abortado:<job>:<motivo>,
               ultimo-ok:<job>:<seq>
    estado  <- conectado | listo | desconectado (LWT, retenido)
    control -> reset | pausa | reanudar

LINE y PREGUNTA siguen SIN job (protocolo v2.1). Si en el futuro se les
añade job, el protocolo pasará a v2.2 y habrá que documentarlo aquí y en
la cabecera del sketch. No se implementan LINE|job ni PREGUNTA|job.

v2.6.4 parte de v2.6.3 y corrige los defectos de espera señalados por
Claude. Cambios respecto a v2.6.3:

- Defecto 6 (SIGTERM/SIGHUP durante esperas temporizadas): los intervalos
  de reenvío de LINE y de PREGUNTA durante la espera de fin ya no usan
  time.sleep(). Se usa una espera interrumpible que consulta las banderas
  en intervalos máximos de 1 s y lanza KeyboardInterrupt; main() publica
  ABORT fuera del handler. La señal ya no queda bloqueada hasta el final
  del intervalo de 5 o 35 s.
- Defecto 7 (G4 a mitad de línea): es_lento() identifica G4 recorriendo
  todas las palabras de la línea normalizada, no solo el primer comando.
  timeout_lento_ms() obtiene P mediante el mismo escaneo de toda la línea;
  por tanto G90G4P55 recibe P*1000+10 s, coherente con el sketch.
- Se conserva el protocolo v2.1: LINE|seq|gcode y PREGUNTA|seq sin job.
  START/END/ABORT mantienen su identificador de trabajo como en v2.1.

Cambios de v2.6.3 que se conservan:

- G2 (primero). Timeout de G4 mal por un factor de 1000 en v2.6.2:
  en GRBL 1.1, G4 P está en SEGUNDOS. v2.6.3 calcula
  timeout_lento_ms() = P*1000 + 10000 ms, con parseo de decimales
  (G4 P1.5) y saturación a TIMEOUT_G4_MAX_MS. validar() rechaza
  G4 P > TIMEOUT_G4_MAX_S (60 s). Mantiene OK_TIMEOUT_S = 65 (=
  TIMEOUT_OK_MS del puente 60 s + 5) como red para G4 dentro del rango.
- G1 (primero). SIGTERM y SIGHUP ya no son banderas muertas: esperar()
  las consulta en cada vuelta de su wait de 1 s y lanza
  KeyboardInterrupt. El ABORT sigue fuera del handler, en el except/
  finally de main().
- G3. Si se pierde una LINE, el remitente ya no se cuelga para siempre:
  tras un PREGUNTA que devuelva ultimo-ok == seq-1 se reenvía
  LINE|seq|g (seguro por el descarte de duplicada del sketch), como
  máximo una vez cada REENVIO_LINE_CADA_S (5 s), con tope total
  REENVIO_LINE_TOTAL_MAX_S (720 s = 12 min) > TIMEOUT_PAUSA_ABSOLUTO_MS
  del puente (600 s). Si el reenvío no desatasca, aborta con error.
- Menor. esperando_pregunta se apaga al terminar la espera de la
  respuesta, no al publicar; así un error::<seq>:sin-trabajo-activo que
  llegue por el hilo de red después del publish ya no se ignora.
- Menor. Documentado que _publicar() aborta ante cualquier
  rc != SUCCESS: un microcorte al publicar tumba el trabajo. Es
  intencionado; la red es el punto único de fallo del remitente.

Lo demás de v2.6.3 se conserva: lista blanca normalizada, sin reenvío
de LINE cuando el puente sigue pendiente de su ok (salvo el reenvío
controlado de G3), ABORT confirmado por el puente, espera de fin
consciente de pausa, SIGTERM/SIGHUP fuera del handler, contraseña MQTT
por PLOTTER_MQTT_PASSWORD, broker público solo con
--permitir-broker-publico, cookie/panel sin cambios en este lado.

Uso:
    pip install paho-mqtt
    python3 enviar_gcode.py archivo.gcode --broker mi-broker.local
        [--port 8883] [--user U] [--tls] [--tls-cafile CA.pem]
        [--job ID] [--api-url http://plotter-esp32.local]
        [--api-token TOKEN] [--permitir-broker-publico]

La contraseña MQTT se lee de PLOTTER_MQTT_PASSWORD (preferido) o de
--password (obsoleto: visible en ps y en el historial).

El --api-url es la base del panel (por defecto http://plotter-esp32.local);
revisar_api() añade /api/status si no está ya. Si el panel responde, se
comprueba antes de enviar que GRBL esté listo, MQTT conectado y no haya
trabajo activo. El token es el del panel (cabecera X-Api-Token): se
muestra por el monitor serie al arrancar la ESP32, o con el comando serie
"token". También vale la variable PLOTTER_TOKEN.

Límite: el trabajo puede tener hasta 4.000.000.000 líneas (seq de 32 bits
en el puente); por encima se rechaza antes de enviar.

Ante un reinicio del puente a mitad del trabajo (PREGUNTA responde error
sin-trabajo-activo o el ultimo-ok no cuadra), NO se reenvía desde 0: se
aborta y se sale con error, para no duplicar trazos ya dibujados. Hay que
revisar la máquina y volver a empezar.

Broker privado: --broker/--port/--user/--password/--tls [--tls-cafile].
El broker público (test.mosquitto.org:1883) solo se permite con
--permitir-broker-publico y es SOLO para pruebas.

REVISION DE CODIGO v2.6.4; no probada en hardware ni broker real.
"""

import argparse
import json
import os
import re
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid

import paho.mqtt.client as mqtt

# v2.6.2 (Claude 4, Gemini 1, ChatGPT 1): sin broker público por
# defecto. El usuario debe pasar --broker, o --permitir-broker-publico
# para usar test.mosquitto.org (solo pruebas).
BROKER_PUBLICO = "test.mosquitto.org"
TOPICO_GCODE = "xerphy/plotter/gcode"
TOPICO_ESTADO = "xerphy/plotter/estado"
TOPICO_ACK = "xerphy/plotter/ack"
TOPICO_CONTROL = "xerphy/plotter/control"
MAX_LINEA = 79  # GRBL: LINE_BUFFER_SIZE 80
# v2.6.2 (Claude 7): OK_TIMEOUT_S = TIMEOUT_OK_MS del puente (60 s) + 5.
OK_TIMEOUT_S = 65
# v2.6.3 (G2): tope duro de G4 P en segundos, y su valor en ms para
# saturación de timeout_lento_ms(). 60 s es el tope que pide el encargo.
TIMEOUT_G4_MAX_S = 60
TIMEOUT_G4_MAX_MS = TIMEOUT_G4_MAX_S * 1000  # 60000 ms
# Margen del timeout lento por encima de P*1000: 10 s, como en el sketch.
TIMEOUT_LENTO_MARGEN_MS = 10000
# $H usa este tope (el sketch usa TIMEOUT_LENTO_MS = 120 s).
OK_TIMEOUT_LENTO_S = 120
PREGUNTA_TIMEOUT_S = 5
FIN_TIMEOUT_S = 150
FIN_TOTAL_MAX_S = 1800  # 30 min tope total de espera de fin (Claude 8)
FIN_PREGUNTA_CADA_S = 35  # PREGUNTA|total cada 35 s mientras el puente responda
ABORT_CONFIRM_TIMEOUT_S = 5  # espera de abortado:<job>:<motivo> (ChatGPT 5)
# v2.6.3 (G3): reenvío controlado de LINE perdida.
REENVIO_LINE_CADA_S = 5      # máximo un reenvío cada N segundos
# Tope total del bucle de espera de ok con reenvíos: mayor que
# TIMEOUT_PAUSA_ABSOLUTO_MS del puente (600 s) para que el puente tenga
# la última palabra; 12 min.
REENVIO_LINE_TOTAL_MAX_S = 720

JOB_RE = re.compile(r"[A-Za-z0-9_-]{1,16}\Z")

# v2.6.2 (Claude 6): lista blanca de comandos y palabras. Se compara
# sobre la línea normalizada (mayúsculas, sin espacios).
COMANDOS_OK = {"G0", "G1", "G2", "G3", "G4", "G17", "G20", "G21",
               "G90", "G91", "G94", "M2", "M30", "M3", "M5"}
PALABRAS_OK = set("FSXYZIJKPRN")
COMANDOS_FIN = {"M2", "M30"}
COMANDOS_PROHIBIDOS = {"M0", "M1"}


def validar_job(job):
    """Job válido (v2.6.1, M6): 1-16 caracteres [A-Za-z0-9_-]."""
    if not isinstance(job, str) or not JOB_RE.match(job):
        raise ValueError(f"job no valido: {job!r} (1-16 caracteres [A-Za-z0-9_-])")
    return job


def normalizar(linea):
    """v2.6.2 (Claude 6): mayúsculas, sin espacios ni tabs. Devuelve la
    línea normalizada o lanza ValueError si hay carácter no imprimible."""
    out = []
    for c in linea:
        if c in " \t":
            continue
        if ord(c) < 0x20 or ord(c) > 0x7E:
            raise ValueError(f"caracter no imprimible: {linea!r}")
        out.append(c.upper() if "a" <= c <= "z" else c)
    return "".join(out)


def _palabras(norm):
    """Divide una línea normalizada en palabras letra-número. Devuelve
    una lista de (letra, numero_str, token_completo) para G/M, o
    (letra, numero_str, None) para el resto. Lanza ValueError si hay
    algo que no encaja."""
    palabras = []
    i, n = 0, len(norm)
    while i < n:
        c = norm[i]
        if not ("A" <= c <= "Z" or c == "$"):
            raise ValueError(f"caracter inesperado {c!r} en {norm!r}")
        i += 1
        if c == "$":
            if i < n and norm[i] == "H":
                i += 1
                palabras.append(("$H", "", "$H"))
                continue
            raise ValueError(f"comando $ no permitido en {norm!r}")
        ini = i
        while i < n and (norm[i].isdigit() or norm[i] in ".-+"):
            i += 1
        num = norm[ini:i]
        if not num and c != "N":
            raise ValueError(f"palabra {c!r} sin número en {norm!r}")
        if c in ("G", "M"):
            # Normalizar ceros iniciales: G04 -> G4, M03 -> M3, G0 -> G0.
            if num == "":
                token = c
            else:
                k = 0
                while k < len(num) and num[k] == "0":
                    k += 1
                token = c + (num[k:] if k < len(num) else "0")
            palabras.append((c, num, token))
        else:
            if c not in PALABRAS_OK and c != "N":
                raise ValueError(f"palabra {c!r} no permitida en {norm!r}")
            palabras.append((c, num, None))
    return palabras


def _contiene_g4(norm):
    """v2.6.4 (defecto 7): detecta G4 en cualquier posición de la línea.

    _palabras() tokeniza secuencias compactas como G90G4P55 en G90, G4,
    P55; recorrer todos sus tokens evita depender del primer comando.
    """
    try:
        return any(token == "G4" for _letra, _num, token in _palabras(norm))
    except ValueError:
        return False


def _g4_p_segundos(norm):
    """v2.6.3 (G2): si norm contiene G4 (G4, G04, G4P5), devuelve el
    valor de P en segundos (float) o None si no hay P. Lanza ValueError
    si el P no es numérico (p. ej. 'P.'). El P de G4 está en SEGUNDOS
    en GRBL 1.1."""
    try:
        palabras = _palabras(norm)
    except ValueError:
        return None
    # Escanear la línea completa: G4 puede ir después de G90/G21/etc.
    hay_g4 = any(token == "G4" for _letra, _num, token in palabras)
    if not hay_g4:
        return None
    p_str = next((num for letra, num, _token in palabras
                  if letra == "P" and num), None)
    if p_str is None:
        return None
    try:
        p = float(p_str)
    except ValueError as e:
        raise ValueError(f"P de G4 no numerico: {p_str!r}") from e
    if p < 0:
        raise ValueError(f"P de G4 negativo: {p}")
    return p


def validar(lineas):
    """v2.6.2 (Claude 6): lista blanca. Devuelve las líneas normalizadas
    listas para enviar. Lanza ValueError si algo no es válido.

    v2.6.3 (G2): además rechaza G4 P > TIMEOUT_G4_MAX_S (60 s). El
    puente también lo rechaza; esto evita que el remitente envíe algo
    que el puente va a abortar a mitad por timeout."""
    efectivas = []
    for i, cruda in enumerate(lineas, 1):
        s = limpiar(cruda)
        if not s:
            continue
        norm = normalizar(s)
        if len(norm) > MAX_LINEA:
            raise ValueError(f"linea {i}: mas de {MAX_LINEA} caracteres: {norm!r}")
        try:
            palabras = _palabras(norm)
            p_g4 = _g4_p_segundos(norm)
        except ValueError as e:
            raise ValueError(f"linea {i}: {e}")
        # Comandos G/M: comprobar lista blanca; M0/M1 prohibidos; M2/M30
        # solo al final (se comprueba después, contra la última efectiva).
        for letra, _num, token in palabras:
            if token is None:
                continue
            if token in COMANDOS_PROHIBIDOS:
                raise ValueError(f"linea {i}: {token} no permitido: {norm!r}")
            if token in COMANDOS_FIN:
                continue
            if token not in COMANDOS_OK and not token.startswith("$H"):
                raise ValueError(f"linea {i}: comando no permitido {token}: {norm!r}")
        # v2.6.3 (G2): tope duro de G4 P.
        if p_g4 is not None and p_g4 > TIMEOUT_G4_MAX_S:
            raise ValueError(
                f"linea {i}: G4 P={p_g4:g} > {TIMEOUT_G4_MAX_S}s no permitido "
                f"(el puente abortaria a mitad): {norm!r}"
            )
        efectivas.append((i, norm, palabras))
    if not efectivas:
        raise ValueError("archivo sin lineas G-code validas")
    # v2.6.2: M2/M30 solo en la última línea efectiva y como último
    # comando de esa línea.
    for idx, (i, norm, palabras) in enumerate(efectivas):
        fines = [k for k, (_l, _n, tok) in enumerate(palabras) if tok in COMANDOS_FIN]
        if not fines:
            continue
        if idx != len(efectivas) - 1:
            raise ValueError(f"linea {i}: M2/M30 solo al final: {norm!r}")
        if fines != [len(palabras) - 1]:
            raise ValueError(f"linea {i}: M2/M30 debe ser el ultimo comando: {norm!r}")
    return [norm for _i, norm, _p in efectivas]


def es_lento(linea):
    """v2.6.2 (Claude 7, DeepSeek A4, Gemini 8): G4 (G4, G04, G4P5) o
    $H como comando. Mismo criterio que esComandoLento() del puente."""
    try:
        palabras = _palabras(normalizar(linea))
    except ValueError:
        return False
    if any(token == "$H" for _letra, _num, token in palabras):
        return True
    # v2.6.4: el escaneo abarca toda la línea (p. ej. G90G4P55).
    return _contiene_g4(normalizar(linea))


def timeout_lento_ms(linea):
    """v2.6.3 (G2): timeout de G4 = P*1000 + 10 s, con P en SEGUNDOS
    (GRBL 1.1). Acepta decimales (G4 P1.5). Satura a
    TIMEOUT_G4_MAX_MS + TIMEOUT_LENTO_MARGEN_MS para no devolver algo
    mayor que el máximo permitido. $H usa OK_TIMEOUT_LENTO_S. Si no se
    reconoce, OK_TIMEOUT_LENTO_S (comportamiento v2.6.2)."""
    try:
        norm = normalizar(linea)
    except ValueError:
        return OK_TIMEOUT_LENTO_S * 1000
    # $H: tope alto.
    try:
        for _l, _n, token in _palabras(norm):
            if token == "$H":
                return OK_TIMEOUT_LENTO_S * 1000
    except ValueError:
        return OK_TIMEOUT_LENTO_S * 1000
    # G4: P*1000 + 10 s, con P en segundos. Si no hay P, tope alto.
    try:
        p = _g4_p_segundos(norm)
    except ValueError:
        return OK_TIMEOUT_LENTO_S * 1000
    if p is None:
        return OK_TIMEOUT_LENTO_S * 1000
    # Saturación por si alguien llama sin pasar por validar().
    if p > TIMEOUT_G4_MAX_S:
        p = TIMEOUT_G4_MAX_S
    ms = int(round(p * 1000.0)) + TIMEOUT_LENTO_MARGEN_MS
    if ms > TIMEOUT_G4_MAX_MS + TIMEOUT_LENTO_MARGEN_MS:
        ms = TIMEOUT_G4_MAX_MS + TIMEOUT_LENTO_MARGEN_MS
    return ms


def limpiar(linea):
    """Quita (comentarios) y '; comentario'. Un ';' dentro de paréntesis
    es parte del comentario."""
    out, en_par = [], False
    for c in linea:
        if c == "(":
            en_par = True
            continue
        if c == ")":
            en_par = False
            continue
        if en_par:
            continue
        if c == ";" and not en_par:
            break
        out.append(c)
    return "".join(out).strip()


class _SinRedireccion(urllib.request.HTTPRedirectHandler):
    """Rechaza cualquier redirección HTTP (3xx) para no reenviar el
    X-Api-Token a otro host."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise urllib.error.HTTPError(
            newurl, code,
            f"el panel redirigio (HTTP {code}) a {newurl}; no se sigue "
            "la redireccion para no reenviar el token X-Api-Token",
            headers, fp)


def _nuevo_cliente(user=None, password=None, tls=False, tls_cafile=None, client_id=None):
    """Cliente MQTT con auth/TLS opcionales."""
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    if user:
        c.username_pw_set(user, password)
    if tls:
        if tls_cafile:
            c.tls_set(ca_certs=tls_cafile)
        else:
            c.tls_set()
    return c


def revisar_api(url, token):
    """GET /api/status antes de enviar. Devuelve el JSON o lanza error."""
    base = url.rstrip("/")
    if not base.endswith("/api/status"):
        base += "/api/status"
    req = urllib.request.Request(
        base,
        headers={"X-Api-Token": token} if token else {},
    )
    opener = urllib.request.build_opener(_SinRedireccion())
    try:
        with opener.open(req, timeout=10) as r:
            st = json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        raise RuntimeError(f"/api/status devolvio HTTP {e.code} (revisa el token del panel)")
    except Exception as e:
        raise RuntimeError(f"/api/status no disponible: {e}")
    trabajo = st.get("trabajo") or {}
    if not (st.get("grbl") or {}).get("listo"):
        raise RuntimeError(f"GRBL no listo: {st}")
    if not (st.get("mqtt") or {}).get("conectado"):
        raise RuntimeError(f"puente sin MQTT: {st}")
    if trabajo.get("activo"):
        raise RuntimeError(f"ya hay un trabajo activo: {trabajo.get('id')}")
    print(f"API OK: version={st.get('version')} ip={(st.get('wifi') or {}).get('ip')} "
          f"heap={(st.get('sistema') or {}).get('heap_libre')}")
    return st


class Remitente:
    def __init__(self, broker, job, port=1883, user=None, password=None, tls=False, tls_cafile=None):
        self.job = validar_job(job)
        self.cond = threading.Condition()
        self.ok = {}
        self.ultimo_ok = 0
        self.ultimo_ok_ver = 0
        self.inicio = False
        self.fin = False
        self.error = None
        self.abortado = None
        self.listo = False
        # v2.6.2 (Claude 9): error: con job vacío solo se acepta mientras
        # el remitente espera la respuesta a su propia PREGUNTA.
        # v2.6.3 (menor): la bandera se apaga al terminar la espera, no
        # al publicar; lo controla _preguntar_y_esperar_respuesta().
        self.esperando_pregunta = False
        self.cliente = _nuevo_cliente(
            user, password, tls, tls_cafile, client_id=f"remitente-{uuid.uuid4().hex[:8]}"
        )
        self.cliente.on_connect = self._conectar
        self.cliente.on_message = self._mensaje
        # v2.6.2 (ChatGPT 10): connect puede lanzar OSError; se deja
        # subir al llamador (main lo captura y manda ABORT best-effort).
        self.cliente.connect(broker, port, 60)

    def _conectar(self, cli, userdata, flags, rc, props=None):
        if rc != 0:
            with self.cond:
                self.error = f"MQTT connect rc={rc}"
                self.cond.notify_all()
            return
        cli.subscribe([(TOPICO_ACK, 1), (TOPICO_ESTADO, 1)])

    def _mensaje(self, cli, userdata, msg):
        texto = msg.payload.decode("utf-8", "replace").strip()
        with self.cond:
            if msg.topic == TOPICO_ESTADO and texto == "listo":
                self.listo = True
            elif msg.topic == TOPICO_ACK:
                if texto.startswith("inicio:"):
                    if texto[7:] == self.job:
                        self.inicio = True
                elif texto.startswith("ok:"):
                    partes = texto.split(":", 2)
                    if len(partes) == 3 and partes[1] == self.job:
                        try:
                            seq = int(partes[2])
                            self.ok[seq] = True
                            self.ultimo_ok = max(self.ultimo_ok, seq)
                        except ValueError:
                            pass
                elif texto.startswith("fin:"):
                    partes = texto.split(":", 2)
                    if len(partes) == 3 and partes[1] == self.job:
                        self.fin = True
                elif texto.startswith("ultimo-ok:"):
                    partes = texto.split(":", 2)
                    if len(partes) == 3 and partes[1] == self.job:
                        try:
                            self.ultimo_ok = int(partes[2])
                            self.ultimo_ok_ver += 1
                        except ValueError:
                            pass
                elif texto.startswith("error:"):
                    partes = texto.split(":", 3)
                    if len(partes) >= 3:
                        # v2.6.2 (Claude 9): error con job vacío solo si
                        # estamos esperando PREGUNTA.
                        if partes[1] == self.job or (partes[1] == "" and self.esperando_pregunta):
                            self.error = texto
                elif texto.startswith("abortado:"):
                    partes = texto.split(":", 2)
                    if len(partes) >= 2 and partes[1] == self.job:
                        self.error = texto
                        self.abortado = texto
            self.cond.notify_all()

    def esperar(self, pred, timeout, que):
        """v2.6.3 (G1): además de la condición, en cada vuelta del wait
        de 1 s se consultan las banderas de SIGTERM/SIGHUP. Si alguna
        está puesta, se lanza KeyboardInterrupt; main() la captura y
        manda ABORT fuera del handler, como con SIGINT. Así kill <pid>
        (SIGTERM) y cierre de terminal (SIGHUP) sí paran el envío."""
        fin = time.monotonic() + timeout
        with self.cond:
            while not pred():
                if _Banderas.sigterm.is_set() or _Banderas.sighup.is_set():
                    raise KeyboardInterrupt(
                        "senal recibida (SIGTERM/SIGHUP); abortando"
                    )
                resto = fin - time.monotonic()
                if resto <= 0:
                    raise TimeoutError(f"timeout esperando {que} (ultimo-ok={self.ultimo_ok})")
                if self.error:
                    raise RuntimeError(f"puente reporto error: {self.error}")
                self.cond.wait(timeout=min(resto, 1.0))

    def _publicar(self, tema, payload, qos=1):
        """v2.6.2 (ChatGPT 10): comprueba el resultado de cada
        publicación. Devuelve el MQTTMessageInfo o lanza RuntimeError si
        el publish falla (p. ej. cliente desconectado).

        v2.6.3 (menor, documentado): _publicar() aborta ante CUALQUIER
        rc != SUCCESS. Un microcorte al publicar (p. ej. MQTT_ERR_NO_CONN
        transitorio) tumba el trabajo entero. Es intencionado: la red
        es el punto único de fallo del remitente y no hay reintento
        local; el ABORT best-effort lo intenta main()."""
        info = self.cliente.publish(tema, payload, qos=qos)
        if info is None:
            raise RuntimeError(f"publish {tema} devolvio None")
        rc = getattr(info, "rc", 0)
        if rc != mqtt.MQTT_ERR_SUCCESS:
            raise RuntimeError(f"publish {tema} fallo rc={rc}")
        return info

    def _preguntar_y_esperar_respuesta(self, seq, esperar_extra):
        """v2.6.2 (Claude 9) + v2.6.3 (menor): publica PREGUNTA|seq,
        activa esperando_pregunta para que error::<seq>:... se acepte, y
        ESPERA la respuesta (con esperar_extra como predicado) ANTES de
        apagar la bandera. Si la respuesta llega por el hilo de red
        después del publish (entrega asíncrona), la bandera ya está
        puesta y el error se acepta. Lanza TimeoutError si no hay
        respuesta dentro de PREGUNTA_TIMEOUT_S."""
        with self.cond:
            self.esperando_pregunta = True
        try:
            self._publicar(TOPICO_GCODE, f"PREGUNTA|{seq}", qos=1)
            # Esperar respuesta (ultimo_ok_ver cambia o error) mientras
            # la bandera está puesta. esperar_extra es un callable con
            # la condición adicional (p. ej. "o seq in self.ok").
            self.esperar(esperar_extra, PREGUNTA_TIMEOUT_S, f"respuesta a PREGUNTA|{seq}")
        finally:
            with self.cond:
                self.esperando_pregunta = False

    def _esperar_intervalo(self, segundos, que):
        """Espera un intervalo consultando SIGTERM/SIGHUP cada <=1 s.

        esperar() lanza TimeoutError al agotarse el intervalo; aquí ese
        timeout es el resultado normal. KeyboardInterrupt se propaga para
        que main() envíe ABORT fuera del handler de señal.
        """
        try:
            self.esperar(lambda: False, max(0.0, segundos), que)
        except TimeoutError:
            pass

    def _esperar_ok(self, seq, g):
        """v2.6.2 (Claude 7, Gemini 3) + v2.6.3 (G3): espera el ok de
        una línea. Si el puente responde a PREGUNTA con
        ultimo-ok == seq-1, la línea puede estar pendiente (pausa o G4
        largo) o perdida. En v2.6.2 se esperaba sin reenviar, lo que
        colgaba el remitente para siempre si la LINE se perdió. En
        v2.6.3 se reenvía LINE|seq|g tras un PREGUNTA con
        ultimo-ok == seq-1, como máximo una vez cada REENVIO_LINE_CADA_S
        y con tope total REENVIO_LINE_TOTAL_MAX_S. El reenvío es seguro
        por el descarte de duplicada del sketch (esperandoOk &&
        s == seqEnCurso)."""
        timeout_s = (timeout_lento_ms(g) / 1000.0) if es_lento(g) else OK_TIMEOUT_S
        inicio_bucle = time.monotonic()
        ultimo_reenvio = 0.0
        # El primer intento es un timeout normal: si vence, se empieza
        # a preguntar y, si procede, a reenviar.
        while True:
            try:
                self.esperar(lambda s=seq: s in self.ok, timeout_s, f"ok:{seq}")
                return
            except TimeoutError:
                pass
            # Tope total del bucle (G3).
            if time.monotonic() - inicio_bucle > REENVIO_LINE_TOTAL_MAX_S:
                raise RuntimeError(
                    f"ok:{seq} no llego tras {REENVIO_LINE_TOTAL_MAX_S}s "
                    f"(ultimo-ok={self.ultimo_ok}); trabajo abortado, "
                    "revisa la maquina"
                )
            ver_antes = self.ultimo_ok_ver
            # PREGUNTA + espera de respuesta con la bandera puesta
            # (v2.6.3 menor).
            try:
                self._preguntar_y_esperar_respuesta(
                    seq,
                    lambda s=seq, v=ver_antes: s in self.ok or self.ultimo_ok_ver != v,
                )
            except TimeoutError:
                raise RuntimeError(
                    f"sin respuesta a PREGUNTA|{seq}; trabajo abortado, "
                    "no se reenvia para no duplicar trazos"
                )
            if seq in self.ok:
                return
            ultimo = self.ultimo_ok
            if ultimo == seq:
                return
            if ultimo > seq:
                raise RuntimeError(
                    f"secuencia incoherente: ultimo-ok={ultimo} > {seq}; "
                    "trabajo abortado, no se reenvia para no duplicar trazos"
                )
            if ultimo != seq - 1:
                raise RuntimeError(
                    f"secuencia incoherente: ultimo-ok={ultimo}, se esperaba {seq}; "
                    "trabajo abortado"
                )
            # G3: ultimo-ok == seq-1. Puede ser pausa (no reenviar) o
            # LINE perdida (reenviar). Esperar REENVIO_LINE_CADA_S antes
            # de reenviar para no inundar al puente; el reenvío es
            # seguro por el descarte de duplicada.
            ahora = time.monotonic()
            if ahora - ultimo_reenvio < REENVIO_LINE_CADA_S:
                # Esperar un poco más el ok; el puente puede estar a
                # punto de contestar.
                self._esperar_intervalo(
                    REENVIO_LINE_CADA_S - (ahora - ultimo_reenvio),
                    f"intervalo antes de reenviar LINE|{seq}",
                )
                ultimo_reenvio = time.monotonic()
            else:
                ultimo_reenvio = ahora
            self._publicar(TOPICO_GCODE, f"LINE|{seq}|{g}", qos=1)
            # Tras reenviar, esperar el ok con el mismo timeout_s.

    def enviar(self, lineas):
        self.cliente.loop_start()
        try:
            self.esperar(lambda: self.listo, 15, "'listo' retenido en estado")
            total = len(lineas)
            self._publicar(TOPICO_GCODE, f"START|{self.job}|{total}", qos=1)
            self.esperar(lambda: self.inicio, 15, f"inicio:{self.job}")
            for seq, g in enumerate(lineas, 1):
                if seq in self.ok:
                    continue
                self._publicar(TOPICO_GCODE, f"LINE|{seq}|{g}", qos=1)
                self._esperar_ok(seq, g)
            self._publicar(TOPICO_GCODE, f"END|{self.job}", qos=1)
            self._esperar_fin(total)
            print(f"Trabajo {self.job} terminado: {total} lineas confirmadas.")
        finally:
            try:
                self.cliente.loop_stop()
            except Exception:
                pass
            try:
                self.cliente.disconnect()
            except Exception:
                pass

    def _esperar_fin(self, total):
        """v2.6.2 (Claude 8): espera de fin consciente de pausa. En vez
        de esperar FIN_TIMEOUT_S fijos, se pregunta PREGUNTA|total cada
        FIN_PREGUNTA_CADA_S mientras el puente responda ultimo-ok ==
        total (trabajo aún activo, p. ej. en pausa esperando Idle).
        Abortar solo si deja de responder, responde error o se supera
        FIN_TOTAL_MAX_S.

        v2.6.3 (menor): usa _preguntar_y_esperar_respuesta para que
        esperando_pregunta cubra la espera asíncrona de la respuesta.
        """
        inicio = time.monotonic()
        ultimo_pregunta = inicio
        try:
            self.esperar(lambda: self.fin, FIN_TIMEOUT_S, "fin (GRBL en Idle)")
            return
        except TimeoutError:
            pass
        # "fin" es QoS 0 y puede perderse: el puente recuerda el último
        # fin y lo reemite con PREGUNTA. Si el puente responde
        # ultimo-ok == total, sigue vivo y en pausa: se sigue
        # preguntando, sin abortar.
        while True:
            if time.monotonic() - inicio > FIN_TOTAL_MAX_S:
                raise RuntimeError(
                    f"fin no confirmado tras {FIN_TOTAL_MAX_S}s "
                    f"(ultimo-ok={self.ultimo_ok}); revisa la maquina"
                )
            ver_antes = self.ultimo_ok_ver
            try:
                self._preguntar_y_esperar_respuesta(
                    total,
                    lambda v=ver_antes: self.fin or self.ultimo_ok_ver != v,
                )
            except TimeoutError:
                raise RuntimeError(
                    "fin perdido y sin respuesta a PREGUNTA; el trabajo "
                    "puede haber terminado en el puente, revisa la maquina"
                )
            if self.fin:
                return
            if self.ultimo_ok != total:
                raise RuntimeError(
                    f"fin no confirmado (ultimo-ok={self.ultimo_ok}, "
                    f"se esperaba {total}); revisa la maquina"
                )
            # El puente sigue vivo con el trabajo activo (pausa
            # esperando Idle). Esperar FIN_PREGUNTA_CADA_S y volver a
            # preguntar.
            self._esperar_intervalo(
                FIN_PREGUNTA_CADA_S - (time.monotonic() - ultimo_pregunta),
                "intervalo entre PREGUNTA durante espera de fin",
            )
            ultimo_pregunta = time.monotonic()
            try:
                self.esperar(lambda: self.fin, 1.0, "fin (GRBL en Idle)")
                return
            except TimeoutError:
                pass


def enviar_abort(broker, job, port=1883, user=None, password=None, tls=False, tls_cafile=None):
    """v2.6.2 (ChatGPT 5): ABORT confirmado por el puente. Publica
    ABORT|job QoS 1, espera publicación y espera abortado:<job>:<motivo>
    del puente durante ABORT_CONFIRM_TIMEOUT_S. Devuelve True si el
    puente confirmó, False si solo se publicó (o no se pudo)."""
    c = _nuevo_cliente(user, password, tls, tls_cafile)
    confirmado = threading.Event()

    def _on_message(cli, userdata, msg):
        try:
            texto = msg.payload.decode("utf-8", "replace").strip()
        except Exception:
            return
        if msg.topic == TOPICO_ACK and texto.startswith("abortado:"):
            partes = texto.split(":", 2)
            if len(partes) >= 2 and partes[1] == job:
                confirmado.set()

    c.on_message = _on_message
    try:
        c.connect(broker, port, 10)
    except Exception:
        return False
    c.loop_start()
    try:
        c.subscribe([(TOPICO_ACK, 1)])
        info = c.publish(TOPICO_GCODE, f"ABORT|{job}", qos=1)
        if info is not None:
            try:
                info.wait_for_publish(timeout=5)
            except Exception:
                pass
        confirmado.wait(ABORT_CONFIRM_TIMEOUT_S)
    finally:
        try:
            c.loop_stop()
        except Exception:
            pass
        try:
            c.disconnect()
        except Exception:
            pass
    return confirmado.is_set()


# v2.6.2 (Gemini 4, Claude 16): SIGTERM/SIGHUP solo marcan bandera. La
# red (enviar_abort) va fuera del handler, en el flujo normal de main().
# v2.6.3 (G1): esperar() consulta sigterm/sighup en cada vuelta de su
# wait de 1 s y lanza KeyboardInterrupt; main() manda ABORT en su
# except/finally. v2.6.4 también reemplaza los time.sleep() de los
# intervalos de espera por _esperar_intervalo(), para no bloquear la
# detección de señales durante hasta 5/35 s.
class _Banderas:
    sigterm = threading.Event()
    sighup = threading.Event()
    sigint_extra = threading.Event()


def _instalar_handlers():
    def _h_sigterm(signum, frame):
        _Banderas.sigterm.set()
    def _h_sighup(signum, frame):
        _Banderas.sighup.set()
    def _h_sigint(signum, frame):
        # v2.6.2 (Claude 16): un segundo SIGINT mientras corre
        # enviar_abort se ignora (no matar a medias).
        if _Banderas.sigint_extra.is_set():
            return
        _Banderas.sigint_extra.set()
        raise KeyboardInterrupt
    try:
        signal.signal(signal.SIGTERM, _h_sigterm)
    except Exception:
        pass
    try:
        signal.signal(signal.SIGHUP, _h_sighup)
    except Exception:
        pass
    try:
        signal.signal(signal.SIGINT, _h_sigint)
    except Exception:
        pass


def _password_mqtt(args):
    """v2.6.2 (Gemini 8): contraseña MQTT por variable de entorno
    preferentemente. --password queda como obsoleto/inseguro."""
    pw = os.environ.get("PLOTTER_MQTT_PASSWORD")
    if pw:
        if args.password:
            print("AVISO: --password ignorado; se usa PLOTTER_MQTT_PASSWORD",
                  file=sys.stderr)
        return pw
    if args.password:
        print("AVISO: --password es obsoleto e inseguro (visible en ps). "
              "Usa PLOTTER_MQTT_PASSWORD.", file=sys.stderr)
    return args.password


def _validar_broker(args):
    """v2.6.2 (Claude 4, Gemini 1, ChatGPT 1): sin broker público por
    defecto. --broker es obligatorio salvo --permitir-broker-publico."""
    if args.broker:
        if args.broker == BROKER_PUBLICO and not args.permitir_broker_publico:
            raise SystemExit(
                f"ERROR: {BROKER_PUBLICO} es un broker publico de pruebas. "
                "Usa --broker con un broker privado, o --permitir-broker-publico "
                "si es una prueba."
            )
        return args.broker
    if args.permitir_broker_publico:
        return BROKER_PUBLICO
    raise SystemExit(
        "ERROR: falta --broker. El broker publico por defecto se elimino en "
        "v2.6.2: pasa --broker HOST o --permitir-broker-publico (solo pruebas)."
    )


def main():
    ap = argparse.ArgumentParser(description="Enviar G-code al puente ESP32/GRBL por MQTT")
    ap.add_argument("archivo")
    ap.add_argument("--broker", default=None,
                    help="Broker MQTT privado (obligatorio salvo --permitir-broker-publico)")
    ap.add_argument("--permitir-broker-publico", action="store_true",
                    help="Permitir test.mosquitto.org (SOLO pruebas)")
    ap.add_argument("--port", type=int, default=1883,
                    help="Puerto MQTT (1883, 8883 con --tls)")
    ap.add_argument("--user", default=None, help="Usuario MQTT (broker privado)")
    ap.add_argument("--password", default=None,
                    help="Clave MQTT (OBSOLETO: usa PLOTTER_MQTT_PASSWORD)")
    ap.add_argument("--tls", action="store_true",
                    help="MQTT con TLS (verifica con las CA del sistema)")
    ap.add_argument("--tls-cafile", default=None,
                    help="CA para verificar el broker TLS (certificado autofirmado)")
    ap.add_argument("--job", default=None)
    ap.add_argument("--api-url", default="http://plotter-esp32.local",
                    help="Base del panel; vacio para omitir")
    ap.add_argument("--api-token", default=None,
                    help="Token del panel (X-Api-Token, se muestra por serie)")
    args = ap.parse_args()
    broker = _validar_broker(args)
    password = _password_mqtt(args)
    if args.api_url == "":
        args.api_url = None
    if args.api_token is None:
        args.api_token = os.environ.get("PLOTTER_TOKEN")
    try:
        with open(args.archivo, encoding="utf-8") as f:
            lineas = validar(f.readlines())
    except (OSError, ValueError) as e:
        print(f"ERROR en el archivo: {e}", file=sys.stderr)
        return 2
    if len(lineas) > 4_000_000_000:
        print("ERROR en el archivo: mas de 4.000.000.000 lineas", file=sys.stderr)
        return 2
    if args.api_url:
        try:
            revisar_api(args.api_url, args.api_token or "")
        except Exception as e:
            print(f"ERROR en /api/status: {e}", file=sys.stderr)
            return 2
    job = args.job or f"job-{uuid.uuid4().hex[:8]}"
    try:
        validar_job(job)
    except ValueError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2
    print(f"Trabajo {job}: {len(lineas)} lineas -> {broker}:{args.port}")
    _instalar_handlers()
    try:
        Remitente(broker, job, args.port, args.user, password,
                  args.tls, args.tls_cafile).enviar(lineas)
    except (TimeoutError, RuntimeError, OSError, KeyboardInterrupt) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        # v2.6.2 (ChatGPT 5): ABORT confirmado por el puente (best-effort).
        confirmado = False
        try:
            confirmado = enviar_abort(broker, job, args.port, args.user, password,
                                      args.tls, args.tls_cafile)
        except Exception:
            pass
        if not confirmado:
            print("ABORT publicado pero NO confirmado por el puente; "
                  "revisa la maquina.", file=sys.stderr)
        return 130 if isinstance(e, KeyboardInterrupt) else 1
    finally:
        # v2.6.2 (Gemini 4): si llegó SIGTERM/SIGHUP, mandar ABORT aquí,
        # fuera del handler de señal. v2.6.3 (G1): esperar() ya lanzó
        # KeyboardInterrupt al verlas, así que el except de arriba ya
        # mandó ABORT; este finally sigue siendo la red para el caso en
        # que la señal llegue justo después de que enviar() termine bien.
        if _Banderas.sigterm.is_set() or _Banderas.sighup.is_set():
            try:
                enviar_abort(broker, job, args.port, args.user, password,
                             args.tls, args.tls_cafile)
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
