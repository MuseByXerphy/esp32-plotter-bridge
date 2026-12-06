#!/usr/bin/env python3
"""enviar_gcode.py - remitente para el puente ESP32 -> GRBL 1.1 (v2.4 final).

Protocolo v2 (sin cambios desde la v2):
    gcode   -> START|job|total, LINE|seq|gcode, END|job, ABORT|job, PREGUNTA|seq
    ack     <- inicio:<job>, ok:<seq>, fin:<seq>, error:<seq>:<motivo>,
               abortado:<job>:<motivo>, ultimo-ok:<seq>
    estado  <- conectado | listo | desconectado (LWT, retenido)
    control -> reset | pausa | reanudar

Uso:
    pip install paho-mqtt
    python3 enviar_gcode.py archivo.gcode [--broker test.mosquitto.org]
        [--job ID] [--api-url http://plotter-esp32.local/api/status]
        [--api-token TOKEN] [--timeout 35]

El --api-url es opcional: si el panel responde, se comprueba antes de
enviar que GRBL este listo, MQTT conectado y no haya trabajo activo.
El token es el del panel (cabecera X-Api-Token): se muestra por el
monitor serie al arrancar la ESP32, o con el comando serie "token".

Ante un reinicio del puente a mitad del trabajo (ultimo-ok vuelve a 0),
NO se reenvia desde 0: se aborta y se sale con error, para no duplicar
trazos ya dibujados. Hay que revisar la maquina y volver a empezar.

REVISION DE CODIGO, no probada en hardware.
"""

import argparse
import json
import re
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid

import paho.mqtt.client as mqtt

BROKER_DEF = "test.mosquitto.org"  # Solo pruebas: en produccion, broker privado con TLS/auth.
TOPICO_GCODE = "xerphy/plotter/gcode"
TOPICO_ESTADO = "xerphy/plotter/estado"
TOPICO_ACK = "xerphy/plotter/ack"
TOPICO_CONTROL = "xerphy/plotter/control"
MAX_LINEA = 79  # GRBL: LINE_BUFFER_SIZE 80


def limpiar(linea):
    """Quita (comentarios) y '; comentario' (GRBL no acepta ';' en linea).
    Un ';' dentro de parentesis es parte del comentario."""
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


def validar(lineas):
    out = []
    for i, cruda in enumerate(lineas, 1):
        s = limpiar(cruda)
        if not s:
            continue
        if len(s) > MAX_LINEA:
            raise ValueError(f"linea {i}: mas de {MAX_LINEA} caracteres: {s!r}")
        if any(ord(c) < 0x20 or ord(c) > 0x7E for c in s):
            raise ValueError(f"linea {i}: caracteres no ASCII/imprimibles: {s!r}")
        if s[0] in "$?!~%":
            raise ValueError(f"linea {i}: comando no permitido: {s!r}")
        tok = s.split()[0]
        if tok in ("M0", "M1"):
            raise ValueError(f"linea {i}: M0/M1 no permitidos (pausan GRBL sin ok): {s!r}")
        if tok in ("M2", "M30") and i != len(lineas):
            raise ValueError(f"linea {i}: M2/M30 solo al final: {s!r}")
        out.append(s)
    if not out:
        raise ValueError("archivo sin lineas G-code validas")
    return out


class _SinRedireccion(urllib.request.HTTPRedirectHandler):
    """Rechaza cualquier redireccion HTTP (3xx): urllib reenvia las
    cabeceras, incluida X-Api-Token, al destino de la redireccion,
    que podria ser otro host. Ante un 3xx se lanza HTTPError con el
    codigo y no se sigue la redireccion ni se reenvia el token."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise urllib.error.HTTPError(
            newurl, code,
            f"el panel redirigio (HTTP {code}) a {newurl}; no se sigue "
            "la redireccion para no reenviar el token X-Api-Token",
            headers, fp)


def revisar_api(url, token):
    """GET /api/status antes de enviar. Devuelve el JSON o lanza error.
    No sigue redirecciones (ver _SinRedireccion)."""
    req = urllib.request.Request(
        url.rstrip("/") + "/api/status",
        headers={"X-Api-Token": token} if token else {},
    )
    # Opener propio con el redirect handler que rechaza 3xx; el opener
    # por defecto de urlopen los seguiria reenviando el token.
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
    def __init__(self, broker, job):
        self.job = job
        self.cond = threading.Condition()
        self.ok = {}
        self.ultimo_ok = 0
        self.inicio = False
        self.fin = False
        self.error = None
        self.abortado = None
        self.listo = False
        self.cliente = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2, client_id=f"remitente-{uuid.uuid4().hex[:8]}"
        )
        self.cliente.on_connect = self._conectar
        self.cliente.on_message = self._mensaje
        self.cliente.connect(broker, 1883, 60)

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
                    try:
                        seq = int(texto[3:])
                        self.ok[seq] = True
                        self.ultimo_ok = max(self.ultimo_ok, seq)
                    except ValueError:
                        pass
                elif texto.startswith("fin:"):
                    self.fin = True
                elif texto.startswith("ultimo-ok:"):
                    try:
                        self.ultimo_ok = int(texto[len("ultimo-ok:"):])
                    except ValueError:
                        pass
                elif texto.startswith("error:") or texto.startswith("abortado:"):
                    self.error = texto
                    if texto.startswith("abortado:"):
                        self.abortado = texto
            self.cond.notify_all()

    def esperar(self, pred, timeout, que):
        fin = time.monotonic() + timeout
        with self.cond:
            while not pred():
                resto = fin - time.monotonic()
                if resto <= 0:
                    raise TimeoutError(f"timeout esperando {que} (ultimo-ok={self.ultimo_ok})")
                if self.error:
                    raise RuntimeError(f"puente reporto error: {self.error}")
                self.cond.wait(timeout=min(resto, 1.0))

    def enviar(self, lineas):
        self.cliente.loop_start()
        try:
            # El estado "listo" es retenido: al suscribirse llega enseguida si el puente ya inicio.
            self.esperar(lambda: self.listo, 15, "'listo' retenido en estado")
            total = len(lineas)
            self.cliente.publish(TOPICO_GCODE, f"START|{self.job}|{total}", qos=1)
            self.esperar(lambda: self.inicio, 15, f"inicio:{self.job}")
            for seq, g in enumerate(lineas, 1):
                if seq in self.ok:
                    continue
                self.cliente.publish(TOPICO_GCODE, f"LINE|{seq}|{g}", qos=1)
                try:
                    self.esperar(lambda s=seq: s in self.ok, 35, f"ok:{seq}")
                except TimeoutError:
                    # Puede haberse perdido el ack (QoS 0 en PubSubClient):
                    # preguntar antes de abortar.
                    antes = self.ultimo_ok
                    self.cliente.publish(TOPICO_GCODE, f"PREGUNTA|{seq}", qos=1)
                    time.sleep(1.0)
                    with self.cond:
                        ultimo = self.ultimo_ok
                    if ultimo == 0 and antes > 0:
                        # El puente se reinicio y perdio la secuencia: NO reenviar desde 0.
                        raise RuntimeError(
                            "el puente se reinicio a mitad del trabajo (ultimo-ok volvio a 0); "
                            "trabajo abortado, no se reenvia para no duplicar trazos"
                        )
                    if ultimo >= seq:
                        continue
                    if ultimo + 1 != seq:
                        raise RuntimeError(f"secuencia incoherente: ultimo-ok={ultimo}, se esperaba {seq}")
                    self.cliente.publish(TOPICO_GCODE, f"LINE|{seq}|{g}", qos=1)
                    self.esperar(lambda s=seq: s in self.ok, 35, f"ok:{seq} (reintento)")
            self.cliente.publish(TOPICO_GCODE, f"END|{self.job}", qos=1)
            self.esperar(lambda: self.fin, 150, "fin (GRBL en Idle)")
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


def main():
    ap = argparse.ArgumentParser(description="Enviar G-code al puente ESP32/GRBL por MQTT")
    ap.add_argument("archivo")
    ap.add_argument("--broker", default=BROKER_DEF)
    ap.add_argument("--job", default=None)
    ap.add_argument("--api-url", default="http://plotter-esp32.local/api/status",
                    help="GET /api/status; vacio para omitir")
    ap.add_argument("--api-token", default=None,
                    help="Token del panel (X-Api-Token, se muestra por serie)")
    args = ap.parse_args()
    if args.api_url == "":
        args.api_url = None
    try:
        with open(args.archivo, encoding="utf-8") as f:
            lineas = validar(f.readlines())
    except (OSError, ValueError) as e:
        print(f"ERROR en el archivo: {e}", file=sys.stderr)
        return 2
    if args.api_url:
        try:
            revisar_api(args.api_url, args.api_token or "")
        except Exception as e:
            print(f"ERROR en /api/status: {e}", file=sys.stderr)
            return 2
    job = args.job or f"job-{uuid.uuid4().hex[:8]}"
    print(f"Trabajo {job}: {len(lineas)} lineas -> {args.broker}")
    try:
        Remitente(args.broker, job).enviar(lineas)
    except (TimeoutError, RuntimeError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        try:
            c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
            c.connect(args.broker, 1883, 10)
            c.publish(TOPICO_GCODE, f"ABORT|{job}", qos=1)
            c.disconnect()
        except Exception:
            pass
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
