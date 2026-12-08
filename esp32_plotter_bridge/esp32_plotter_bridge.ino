// esp32_plotter_bridge.ino — v2.6.5
// Puente ESP32 -> Arduino UNO con GRBL 1.1. Protocolo MQTT v2.1.
// LINE|seq|gcode y PREGUNTA|seq siguen sin job; no se implementa v2.2.
// Configuración de compilación: estos defines preceden a los includes.
#ifndef USAR_MQTT_TLS
#define USAR_MQTT_TLS 0
#endif
#ifndef MQTT_PERMITIR_BROKER_PUBLICO
#define MQTT_PERMITIR_BROKER_PUBLICO 0
#endif
// v2.6.5 corrige solo D1 y D2 de la revisión de la v2.6.4:
// D1) La pausa por red y la gracia/aborto dependen de MQTT, no del WiFi.
// D2) La ALARM pendiente de operador se guarda en NVS y sobrevive al
//     reinicio. Solo la limpia un Reset (panel, API o control MQTT). No hay
//     un comando "$X manual" en este sketch, aunque comentarios antiguos
//     lo mencionen.
//
// v2.6.4 corrige los ocho defectos graves de la revisión Claude
// de v2.6.3, conservando la base y el protocolo v2.1:
// 1) USAR_MQTT_TLS se define antes de los includes; TLS usa setCACert.
// 2) PAUSA/REANUDAR/RESET HTTP actúan en apiControl sin depender de MQTT;
//    los controles MQTT ya encolados se procesan antes del retorno offline.
// 3) Reset del operador programa recuperación GRBL a 2,5 s; pulsaciones
//    repetidas no reinician el contador. Un ALARM posterior a Ctrl-X/
//    abort puede requerir Reset explícito (incluido ALARM:3); confirmarlo
//    en la prueba de hardware sin pluma.
// 4) El panel separa Pausa/Reanudar de Reset; cancelar Reset no envía POST.
// 5) Se elimina finPendiente: M_END espera en cola hasta que termine el ok.
// 6) El manejo de SIGTERM pertenece al remitente Python, no a este sketch.
// 7) esComandoLento usa g4PDeLinea sobre toda la línea (p. ej. G90G4P55).
// 8) ALARM publica estado retenido "no-listo" para invalidar "listo" previo.
// Broker privado y credenciales/CA deben configurarse abajo. Broker público
// solo se habilita explícitamente para pruebas. No se ha compilado ni probado
// este archivo en este entorno; la validación queda al usuario.
// 
// HARDWARE OBLIGATORIO (el sketch no lo puede corregir; ver
// correcciones-v2.6.4.md, pendientes de hardware):
// - UNO TX (5 V) -> RX ESP32 (3,3 V, GPIO16): divisor 1k/2k o
//   desplazador de nivel. NUNCA 5 V directo a un GPIO de la ESP32.
//   GND común.
// - ESP32 TX (3,3 V) -> UNO RX: mismo desplazador bidireccional.
// - No alimentar la ESP32 desde el pin 3,3 V del UNO (picos WiFi
//   ~250 mA).
// - GPIO16/17 son PSRAM en módulos ESP32-WROVER: verifica tu placa.
// - USAR_HOMING=false + $X deja las coordenadas sin referenciar.
// - Parada física de emergencia independiente de MQTT y del firmware
//   (Claude 10, ChatGPT 6): obligatoria antes de la primera prueba.
// - Ajustar $20/$21/$130–132 en GRBL y primera prueba sin pluma.
//
// Broker: la elección del broker privado con ACL queda pendiente del
// usuario. MQTT_BROKER está vacío por defecto: no se usa broker público.
// test.mosquitto.org solo se permite con el flag explícito de pruebas.
// La ACL del broker privado debe cubrir publicación en control y lectura
// de ack. TLS usa setCACert y rechaza la conexión si falta la CA.

#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#if USAR_MQTT_TLS
#include <WiFiClientSecure.h>
#endif
#include "esp_random.h"
#ifdef ESP_ARDUINO_VERSION_MAJOR
#endif
#include <esp_system.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#endif
#include "bootloader_random.h"

static const char* VERSION_FW = "2.6.5";

// ---------- Configuración MQTT (v2.6.4) ----------
// Configure aquí el broker privado, puerto, usuario, clave y CA.
// MQTT_BROKER vacío bloquea la conexión hasta que el usuario elija broker.
// El broker público SOLO se permite con MQTT_PERMITIR_BROKER_PUBLICO=1
// (pruebas explícitas). TLS valida el certificado con setCACert.
const char* MQTT_BROKER = "";

#if USAR_MQTT_TLS
const int   MQTT_PORT = 8883;
#else
const int   MQTT_PORT = 1883;
#endif
const char* MQTT_USUARIO = "";   // broker privado: usuario
const char* MQTT_CLAVE   = "";   // broker privado: clave
// CA raíz del broker (PEM). Obligatoria cuando USAR_MQTT_TLS=1.
// Sin CA, el sketch rechaza la conexión. No existe ruta setInsecure().
static const char* MQTT_CA_PEM = "";
// Prefijo de tópicos: no predecible como defensa adicional (Claude 4).
// En producción, cambiar por un prefijo aleatorio por instalación.
// v2.6.3 (menor): la ACL del broker debe cubrir también quién publica
// en control (reset/pausa/ABORT) y quién lee ack (el job viaja ahí).
const char* TOPICO_GCODE   = "xerphy/plotter/gcode";
const char* TOPICO_ESTADO  = "xerphy/plotter/estado";
const char* TOPICO_ACK     = "xerphy/plotter/ack";
const char* TOPICO_CONTROL = "xerphy/plotter/control";
static const bool USAR_HOMING = false;
#define GRBL_BAUD 115200
#define RXD2 16
#define TXD2 17
#define MAX_LINEA_GRBL 79
#define TAM_COLA 32
// v2.6.2 (Claude 7): timeout de ok a 60 s (antes 30) para dar margen
// al planner; el remitente usa OK_TIMEOUT_S = TIMEOUT_OK_MS + 5.
#define TIMEOUT_OK_MS 60000UL
// v2.6.2 (Claude 7): G4/$H tienen su propio timeout calculado.
// v2.6.3 (G2): G4 P está en SEGUNDOS en GRBL 1.1; el timeout es
// P*1000 + 10 s, con P saturado a TIMEOUT_G4_MAX_S. $H usa
// TIMEOUT_LENTO_MS. TIMEOUT_LENTO_MS es el máximo para $H.
#define TIMEOUT_LENTO_MS 120000UL
// v2.6.3 (G2): tope duro de G4 P en segundos. El remitente y el sketch
// lo imponen en validar()/gcodeProhibido(). 60 s cubre cualquier G4
// razonable y deja margen al timeout de silencio del remitente.
#define TIMEOUT_G4_MAX_S 60UL
#define TIMEOUT_G4_MAX_MS (TIMEOUT_G4_MAX_S * 1000UL)  // 60000 ms
#define TIMEOUT_G4_MARGEN_MS 10000UL  // 10 s de margen sobre P*1000
#define TIMEOUT_SALUDO_MS 3000UL
#define TIMEOUT_IDLE_MS 120000UL
// v2.6.3 (G2): el timeout de silencio debe cubrir el G4 máximo
// permitido (60 s) más margen. Con P=60 s, timeout = 60+10 = 70 s; se
// deja 150 s para no disparar con un G4 válido ni con pausas cortas.
// El remitente NO reenvía LINE durante una pausa; este timeout cubre
// el caso de un remitente que murió con trabajo activo.
#define TIMEOUT_SILENCIO_REMITENTE_MS 150000UL
// v2.6.2 (DeepSeek B2): timeout absoluto de pausa. Si el usuario pausa
// y el remitente muere (kill -9, red caída) sin REANUDAR/ABORT/
// PREGUNTA en este plazo, se aborta con "pausa-sin-remitente".
// v2.6.3 (menor): la condición incluye trabajoActivo, así una pausa de
// usuario sin trabajo no aborta ni reinicia GRBL sin motivo.
#define TIMEOUT_PAUSA_ABSOLUTO_MS 600000UL
#define REINTENTO_MS 5000UL
// v2.6.2 (Claude 3): tras un abort ordinario, reintento de GRBL a 2–3 s;
// tras crash/error real de GRBL o sin trabajo, 30 s.
// v2.6.3 (G5): tras un ALARM real NO se reintenta automáticamente; se
// exige acción del operador. El reintento de 30 s sigue para crash o
// error real de GRBL, pero si hay ALARM pendiente, el bucle no llama a
// inicializarGrbl().
#define REINTENTO_GRBL_MS 30000UL
#define REINTENTO_GRBL_ABORT_MS 2500UL
#define GRACIA_RED_MS 15000UL
#define BACKOFF_MQTT_MAX_MS 60000UL
#define MAX_CUERPO_MD2GCODE 8192

#if USAR_MQTT_TLS
WiFiClientSecure espClientTLS;
PubSubClient mqtt(espClientTLS);
#else
WiFiClient espClient;
PubSubClient mqtt(espClient);
#endif
void abortarTrabajo(const char* motivo);
void desbloquearAlarmOperador();
void solicitarReinicio();
void publicarEstado(const char* msg, bool retenido = false);

struct MdParams;

// ---------- Cola (el callback solo encola; loop() saca y envia) ----------
enum TipoMsg { M_START, M_LINE, M_END, M_ABORT, M_PREGUNTA, M_RESET, M_PAUSA, M_REANUDAR };
struct ItemCola { TipoMsg tipo; uint32_t seq; char texto[96]; char job[17]; };
ItemCola cola[TAM_COLA];
uint8_t colaCabeza = 0, colaCola = 0, colaN = 0;
uint32_t colaDescartada = 0, mensajesLargosDescartados = 0;
bool encolar(const ItemCola& it) {
  if (colaN >= TAM_COLA) { colaDescartada++; return false; }
  cola[colaCola] = it; colaCola = (colaCola + 1) % TAM_COLA; colaN++; return true;
}
bool desencolar(ItemCola& it) {
  if (colaN == 0) return false;
  it = cola[colaCabeza]; colaCabeza = (colaCabeza + 1) % TAM_COLA; colaN--; return true;
}
// v2.6.2 (Claude 2, DeepSeek A2, ChatGPT 8): extrae de la cola el
// primer elemento cuyo tipo esté en "tipos" (máscara de bits), sin
// importar su posición. Compacta el anillo. Devuelve true si extrajo.
// El orden relativo del resto se conserva.
static bool extraerDeColaPorTipo(const uint8_t* tipos, size_t nTipos, ItemCola& out) {
  if (colaN == 0) return false;
  for (uint8_t i = 0; i < colaN; i++) {
    uint8_t idx = (colaCabeza + i) % TAM_COLA;
    bool match = false;
    for (size_t t = 0; t < nTipos; t++) if (cola[idx].tipo == (TipoMsg)tipos[t]) { match = true; break; }
    if (!match) continue;
    out = cola[idx];
    // Compactar: mover los elementos siguientes una posición atrás.
    for (uint8_t j = i; j + 1 < colaN; j++) {
      uint8_t a = (colaCabeza + j) % TAM_COLA;
      uint8_t b = (colaCabeza + j + 1) % TAM_COLA;
      cola[a] = cola[b];
    }
    colaCola = (colaCola + TAM_COLA - 1) % TAM_COLA;
    colaN--;
    return true;
  }
  return false;
}

// ---------- Estado del trabajo ----------
char trabajoId[17] = "";
uint32_t totalEsperado = 0, siguienteSeq = 1, ultimoSeqOk = 0;
bool trabajoActivo = false, finRecibido = false, finPublicado = false;
// M_END permanece en cola hasta que termine el ok pendiente; no hace falta
// un estado finPendiente (la antigua rama era inalcanzable).
char ultimoFinJob[17] = "";
uint32_t ultimoFinSeq = 0;
bool ultimoFinValido = false;
// v2.6.2 (DeepSeek A1, Gemini 7): listoPendiente. Si publicarFinUnaVez()
// no puede publicar "listo" porque grblListo == false, se marca y se
// publica cuando GRBL vuelva a estar listo (en inicializarGrbl(), en la
// rama del banner y —v2.6.3 (menor)— también en la parte ociosa de
// loop()).
bool listoPendiente = false;
unsigned long ultimaActividadRemitente = 0;
// v2.6.2 (DeepSeek B2): instante en que se entró en pausa de usuario.
unsigned long pausaDesde = 0;
bool esperandoOk = false, esperandoIdle = false;
uint32_t seqEnCurso = 0;
unsigned long okDesde = 0, okTimeoutMs = TIMEOUT_OK_MS, idleDesde = 0, idleUltimaPregunta = 0;
bool grblListo = false;
char grblEstado[32] = "desconocido";
char ultimoError[64] = "";
unsigned long ultimoIntentoWifi = 0, ultimoIntentoMqtt = 0;
unsigned long backoffMqttMs = REINTENTO_MS;
bool necesitaReinicioGrbl = false;
// v2.6.3 (G5): si hay un ALARM real pendiente de acción del operador,
// necesitaReinicioGrbl sigue true (para el estado), pero el bucle de
// reintento NO llama a inicializarGrbl() hasta que el operador haga
// reset desde el panel o $X manual. alarmPendienteOperador lo marca.
bool alarmPendienteOperador = false;
// v2.6.5 (D2): copia en NVS de alarmPendienteOperador. Namespace propio
// para no interferir con el objeto prefs global. Solo escribe si cambia.
static const char* NVS_ALARMA_NS = "plotteralm";
static const char* NVS_ALARMA_CLAVE = "pend";
bool alarmaGuardada = false;
void persistirAlarma() {
  if (alarmPendienteOperador == alarmaGuardada) return;
  Preferences p;
  if (!p.begin(NVS_ALARMA_NS, false)) { Serial.println("NVS: no se pudo guardar el estado de ALARM"); return; }
  if (p.putBool(NVS_ALARMA_CLAVE, alarmPendienteOperador) != 0) alarmaGuardada = alarmPendienteOperador;
  else Serial.println("NVS: fallo al escribir el estado de ALARM");
  p.end();
}
void cargarAlarmaPendiente() {
  Preferences p;
  // Si NVS no se puede abrir no se sabe si había ALARM: se asume que sí.
  if (!p.begin(NVS_ALARMA_NS, false)) { alarmPendienteOperador = true; return; }
  alarmaGuardada = p.getBool(NVS_ALARMA_CLAVE, false);
  p.end();
  alarmPendienteOperador = alarmaGuardada;
}
unsigned long reinicioGrblDesde = 0;
unsigned long reinicioGrblMs = REINTENTO_GRBL_MS;
bool redEnPausa = false;
bool pausaUsuario = false;
unsigned long redCaidaDesde = 0;
char grblRx[128];
uint8_t grblRxLen = 0;
bool colaLlenaPendiente = false;
uint32_t colaLlenaSeq = 0;
uint32_t mensajesInvalidosDescartados = 0;

// ---------- WiFi / credenciales ----------
Preferences prefs;
char wifiSsid[33] = "";
char wifiPass[64] = "";
char panelToken[33] = "";
// v2.6.3 (menor): apClave[21] no cabía con la clave real de
// plotter- + 20 hex (8 + 20 + NUL = 29). Se amplía a 30, coherente
// con lo que ya generaba v2.6.2 (el reporte v2.6.2 decía 21 pero el
// código ya usaba 30; ahora el tamaño y el reporte coinciden).
char apClave[30] = "";

// ---------- Parametros md2gcode ----------
char mdFont[16] = "sans";
char mdOrient[16] = "portrait";
char mdTexto[1025] = "";
float mdCapBody = 9.0, mdCapH1 = 9.0, mdCapH2 = 7.5, mdCapH3 = 6.0, mdCapList = 5.0;
float mdLineGap = 0.2, mdMergeGap = 1.0;
float mdMarginL = 0, mdMarginR = 0, mdMarginT = 0, mdMarginB = 0;
bool mdJitter = false;
long mdJitterSeed = -1;
char lineaSerie[96];
uint8_t lineaSerieLen = 0;
bool reinicioPendiente = false;
unsigned long reinicioEn = 0;

WebServer servidorWeb(80);
DNSServer dns;
bool modoAP = false;
unsigned long sinWifiDesde = 0;
bool mdnsActivo = false;

// ---------- Utilidades ----------
static void copiarSeguro(char* dst, size_t n, const char* src) {
  if (n == 0) return;
  strncpy(dst, src ? src : "", n - 1);
  dst[n - 1] = '\0';
}
static void fijarError(const char* e) { copiarSeguro(ultimoError, sizeof ultimoError, e); }
static bool hayTrabajo() { return trabajoActivo || esperandoOk || esperandoIdle || finRecibido || colaN > 0; }
static void generarHex(char* dst, size_t nBytes) {
  static const char* H = "0123456789abcdef";
  for (size_t i = 0; i < nBytes; i++) { uint32_t r = esp_random(); dst[2*i] = H[(r >> 4) & 0xF]; dst[2*i+1] = H[r & 0xF]; }
  dst[2*nBytes] = '\0';
}
// v2.6.2 (Claude 11): entropía real para token y clave del AP. Antes
// de conectar WiFi, esp_random() puede devolver valores predecibles;
// bootloader_random_enable() añade entropía del hardware.
static void generarHexEntropia(char* dst, size_t nBytes) {
  bootloader_random_enable();
  static const char* H = "0123456789abcdef";
  for (size_t i = 0; i < nBytes; i++) { uint32_t r = esp_random(); dst[2*i] = H[(r >> 4) & 0xF]; dst[2*i+1] = H[r & 0xF]; }
  bootloader_random_disable();
  dst[2*nBytes] = '\0';
}
static size_t escaparHtml(char* dst, size_t n, const char* src) {
  size_t o = 0;
  for (size_t i = 0; src[i] && o + 1 < n; i++) {
    const char* r = nullptr;
    if (src[i] == '<') r = "&lt;"; else if (src[i] == '>') r = "&gt;";
    else if (src[i] == '&') r = "&amp;"; else if (src[i] == '"') r = "&quot;";
    else if (src[i] == '\'') r = "&#39;";
    if (r) { while (*r && o + 1 < n) dst[o++] = *r++; }
    else dst[o++] = src[i];
  }
  dst[o] = '\0'; return o;
}
static size_t escaparJson(char* dst, size_t n, const char* src) {
  size_t o = 0;
  for (size_t i = 0; src[i] && o + 1 < n; i++) {
    char c = src[i];
    if (c == '"' || c == '\\') { if (o + 2 < n) { dst[o++] = '\\'; dst[o++] = c; } }
    else if ((unsigned char)c < 0x20) { if (o + 6 < n) o += (size_t)snprintf(dst + o, n - o, "\\u%04x", c); }
    else dst[o++] = c;
  }
  dst[o] = '\0'; return o;
}
static long hex4Json(const char* p) {
  long v = 0;
  for (int i = 0; i < 4; i++) {
    char c = p[i]; v <<= 4;
    if (c >= '0' && c <= '9') v |= c - '0';
    else if (c >= 'a' && c <= 'f') v |= c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') v |= c - 'A' + 10;
    else return -1;
  }
  return v;
}
static size_t utf8DeCodePoint(char* dst, size_t n, long cp) {
  if (cp < 0 || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return 0;
  if (cp < 0x80) { if (n < 1) return 0; dst[0] = (char)cp; return 1; }
  if (cp < 0x800) { if (n < 2) return 0; dst[0] = (char)(0xC0 | (cp >> 6)); dst[1] = (char)(0x80 | (cp & 0x3F)); return 2; }
  if (cp < 0x10000) { if (n < 3) return 0; dst[0] = (char)(0xE0 | (cp >> 12)); dst[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); dst[2] = (char)(0x80 | (cp & 0x3F)); return 3; }
  if (n < 4) return 0; dst[0] = (char)(0xF0 | (cp >> 18)); dst[1] = (char)(0x80 | ((cp >> 12) & 0x3F)); dst[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); dst[3] = (char)(0x80 | (cp & 0x3F)); return 4;
}
static bool valorJson(const char* cuerpo, const char* clave, char* dst, size_t n) {
  char pat[40]; snprintf(pat, sizeof pat, "\"%s\"", clave);
  const char* p = strstr(cuerpo ? cuerpo : "", pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ' || *p == '\t') p++; if (*p != '"') return false; p++;
  size_t o = 0;
  while (*p && *p != '"') {
    if (*p != '\\') { if (o + 1 >= n) return false; dst[o++] = *p++; continue; }
    p++;
    char e = *p; if (!e) return false;
    if (e == 'u') {
      if (!p[1] || !p[2] || !p[3] || !p[4]) return false;
      long cp = hex4Json(p + 1); if (cp < 0) return false; p += 5;
      if (cp >= 0xD800 && cp <= 0xDBFF) {
        if (p[0] != '\\' || p[1] != 'u' || !p[2] || !p[3] || !p[4] || !p[5]) return false;
        long lo = hex4Json(p + 2); if (lo < 0xDC00 || lo > 0xDFFF) return false; p += 6;
        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
      } else if (cp >= 0xDC00 && cp <= 0xDFFF) return false;
      size_t w = utf8DeCodePoint(dst + o, n - o - 1, cp); if (w == 0) return false; o += w;
    } else {
      char c;
      if (e == '"') c = '"'; else if (e == '\\') c = '\\'; else if (e == '/') c = '/';
      else if (e == 'b') c = '\b'; else if (e == 'f') c = '\f'; else if (e == 'n') c = '\n';
      else if (e == 'r') c = '\r'; else if (e == 't') c = '\t'; else return false;
      if (o + 1 >= n) return false; dst[o++] = c; p++;
    }
  }
  if (*p != '"') return false;
  dst[o] = '\0'; return o > 0;
}
static bool campo(const char* nombre, char* dst, size_t n) {
  dst[0] = '\0';
  if (servidorWeb.hasArg(nombre)) { copiarSeguro(dst, n, servidorWeb.arg(nombre).c_str()); return dst[0] != '\0'; }
  if (servidorWeb.hasArg("plain")) {
    String cuerpoStr = servidorWeb.arg("plain");
    const char* cuerpo = cuerpoStr.c_str();
    if (cuerpo && cuerpo[0] == '{') return valorJson(cuerpo, nombre, dst, n);
  }
  return false;
}

// ---------- md2gcode: JSON con ArduinoJson ----------
static bool textoUtf8Valido(const char* s) {
  const unsigned char* p = (const unsigned char*)s;
  while (*p) {
    unsigned char c = *p;
    if (c < 0x20 && c != '\n' && c != '\r' && c != '\t') return false;
    if (c < 0x80) { p++; continue; }
    long cp; int extra;
    if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; extra = 1; if (cp < 2) return false; }
    else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; extra = 2; }
    else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; extra = 3; if (cp > 4) return false; }
    else return false;
    for (int i = 0; i < extra; i++) {
      unsigned char cc = *++p;
      if ((cc & 0xC0) != 0x80) return false;
      cp = (cp << 6) | (cc & 0x3F);
    }
    if (extra == 2 && cp < 0x800) return false;
    if (extra == 3 && cp < 0x10000) return false;
    if (cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return false;
    p++;
  }
  return true;
}
static void saltarEspJson(const char** pp) { while (**pp == ' ' || **pp == '\t' || **pp == '\n' || **pp == '\r') (*pp)++; }
static const char* saltarValorJson(const char* p, int prof) {
  if (prof > 10) return nullptr;
  saltarEspJson(&p);
  if (*p == '"') {
    p++;
    while (*p && *p != '"') { if (*p == '\\') { p++; if (!*p) return nullptr; } p++; }
    if (*p != '"') return nullptr;
    return p + 1;
  }
  if (*p == '{') {
    p++; saltarEspJson(&p);
    if (*p == '}') return p + 1;
    while (true) {
      saltarEspJson(&p);
      if (*p != '"') return nullptr;
      p = saltarValorJson(p, prof + 1); if (!p) return nullptr;
      saltarEspJson(&p);
      if (*p != ':') return nullptr;
      p = saltarValorJson(p + 1, prof + 1); if (!p) return nullptr;
      saltarEspJson(&p);
      if (*p == ',') { p++; continue; }
      if (*p == '}') return p + 1;
      return nullptr;
    }
  }
  if (*p == '[') {
    p++; saltarEspJson(&p);
    if (*p == ']') return p + 1;
    while (true) {
      p = saltarValorJson(p, prof + 1); if (!p) return nullptr;
      saltarEspJson(&p);
      if (*p == ',') { p++; continue; }
      if (*p == ']') return p + 1;
      return nullptr;
    }
  }
  if (strncmp(p, "true", 4) == 0) return p + 4;
  if (strncmp(p, "false", 5) == 0) return p + 5;
  if (strncmp(p, "null", 4) == 0) return p + 4;
  if (*p == '-' || (*p >= '0' && *p <= '9')) {
    if (*p == '-') p++;
    if (!(*p >= '0' && *p <= '9')) return nullptr;
    while (*p >= '0' && *p <= '9') p++;
    if (*p == '.') { p++; if (!(*p >= '0' && *p <= '9')) return nullptr; while (*p >= '0' && *p <= '9') p++; }
    if (*p == 'e' || *p == 'E') { p++; if (*p == '+' || *p == '-') p++; if (!(*p >= '0' && *p <= '9')) return nullptr; while (*p >= '0' && *p <= '9') p++; }
    return p;
  }
  return nullptr;
}
static bool extraerClaveJson(const char** pp, char* dst, size_t n) {
  const char* p = *pp;
  if (*p != '"') return false;
  p++;
  size_t o = 0;
  while (*p && *p != '"') {
    if (*p != '\\') { if (o + 1 >= n) return false; dst[o++] = *p++; continue; }
    p++;
    char e = *p; if (!e) return false;
    if (e == 'u') {
      if (!p[1] || !p[2] || !p[3] || !p[4]) return false;
      long cp = hex4Json(p + 1); if (cp < 0) return false; p += 5;
      if (cp >= 0xD800 && cp <= 0xDBFF) {
        if (p[0] != '\\' || p[1] != 'u' || !p[2] || !p[3] || !p[4] || !p[5]) return false;
        long lo = hex4Json(p + 2); if (lo < 0xDC00 || lo > 0xDFFF) return false; p += 6;
        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
      } else if (cp >= 0xDC00 && cp <= 0xDFFF) return false;
      size_t w = utf8DeCodePoint(dst + o, n - o - 1, cp); if (w == 0) return false; o += w;
    } else {
      char c;
      if (e == '"') c = '"'; else if (e == '\\') c = '\\'; else if (e == '/') c = '/';
      else if (e == 'b') c = '\b'; else if (e == 'f') c = '\f'; else if (e == 'n') c = '\n';
      else if (e == 'r') c = '\r'; else if (e == 't') c = '\t'; else return false;
      if (o + 1 >= n) return false; dst[o++] = c; p++;
    }
  }
  if (*p != '"') return false;
  dst[o] = '\0'; *pp = p + 1; return true;
}
// v2.6.2 (DeepSeek M3): rechaza explícitamente si nVistas >= 32 y aún
// hay claves, en vez de ignorar duplicados a partir de la 33.
static bool jsonObjetoSinDuplicados(const char* cuerpo, char* claveDup, size_t nDup) {
  if (claveDup && nDup) claveDup[0] = '\0';
  const char* p = cuerpo ? cuerpo : "";
  saltarEspJson(&p);
  if (*p != '{') return false;
  p++;
  char vistas[32][40]; size_t nVistas = 0;
  saltarEspJson(&p);
  if (*p == '}') { p++; saltarEspJson(&p); return *p == '\0'; }
  while (true) {
    saltarEspJson(&p);
    char clave[40];
    if (!extraerClaveJson(&p, clave, sizeof clave)) return false;
    for (size_t i = 0; i < nVistas; i++) {
      if (strcmp(vistas[i], clave) == 0) {
        if (claveDup && nDup) copiarSeguro(claveDup, nDup, clave);
        return false;
      }
    }
    if (nVistas >= 32) {
      if (claveDup && nDup) copiarSeguro(claveDup, nDup, "demasiadas-claves");
      return false;
    }
    copiarSeguro(vistas[nVistas++], sizeof vistas[0], clave);
    saltarEspJson(&p);
    if (*p != ':') return false;
    p = saltarValorJson(p + 1, 0); if (!p) return false;
    saltarEspJson(&p);
    if (*p == ',') { p++; continue; }
    if (*p == '}') { p++; saltarEspJson(&p); return *p == '\0'; }
    return false;
  }
}
struct MdParams {
  char font[16]; char orient[16]; char texto[1025];
  float capBody, capH1, capH2, capH3, capList, lineGap, mergeGap;
  float ml, mr, mt, mb; bool jitter; long seed;
};
static void mdParamsDesdeActuales(MdParams& p) {
  copiarSeguro(p.font, sizeof p.font, mdFont);
  copiarSeguro(p.orient, sizeof p.orient, mdOrient);
  copiarSeguro(p.texto, sizeof p.texto, mdTexto);
  p.capBody = mdCapBody; p.capH1 = mdCapH1; p.capH2 = mdCapH2; p.capH3 = mdCapH3; p.capList = mdCapList;
  p.lineGap = mdLineGap; p.mergeGap = mdMergeGap;
  p.ml = mdMarginL; p.mr = mdMarginR; p.mt = mdMarginT; p.mb = mdMarginB;
  p.jitter = mdJitter; p.seed = mdJitterSeed;
}
static void mdParamsAplicar(const MdParams& p) {
  copiarSeguro(mdFont, sizeof mdFont, p.font);
  copiarSeguro(mdOrient, sizeof mdOrient, p.orient);
  copiarSeguro(mdTexto, sizeof mdTexto, p.texto);
  mdCapBody = p.capBody; mdCapH1 = p.capH1; mdCapH2 = p.capH2; mdCapH3 = p.capH3; mdCapList = p.capList;
  mdLineGap = p.lineGap; mdMergeGap = p.mergeGap;
  mdMarginL = p.ml; mdMarginR = p.mr; mdMarginT = p.mt; mdMarginB = p.mb;
  mdJitter = p.jitter; mdJitterSeed = p.seed;
}
static bool jsonEsNumero(JsonVariantConst v) {
  return !v.is<bool>() && !v.isNull() && !v.is<const char*>() && !v.is<JsonArray>() && !v.is<JsonObject>();
}
static const char* validarMdJson(JsonObjectConst obj, MdParams& t) {
  if (obj.containsKey("texto")) {
    JsonVariantConst v = obj["texto"];
    if (!v.is<const char*>()) return "texto";
    const char* s = v.as<const char*>();
    if (strlen(s) > 1024 || !textoUtf8Valido(s)) return "texto";
    copiarSeguro(t.texto, sizeof t.texto, s);
  }
  if (obj.containsKey("font")) {
    JsonVariantConst v = obj["font"];
    if (!v.is<const char*>()) return "font";
    const char* s = v.as<const char*>();
    if (!esFuenteMd(s)) return "font";
    copiarSeguro(t.font, sizeof t.font, s);
  }
  if (obj.containsKey("orientation")) {
    JsonVariantConst v = obj["orientation"];
    if (!v.is<const char*>()) return "orientation";
    const char* s = v.as<const char*>();
    if (strcmp(s, "portrait") != 0 && strcmp(s, "landscape") != 0) return "orientation";
    copiarSeguro(t.orient, sizeof t.orient, s);
  }
  struct RangoJson { const char* nombre; float* dst; float min; float max; };
  RangoJson rangos[] = {
    {"cap_body", &t.capBody, 3.0f, 15.0f}, {"cap_h1", &t.capH1, 3.0f, 15.0f},
    {"cap_h2", &t.capH2, 3.0f, 15.0f}, {"cap_h3", &t.capH3, 3.0f, 15.0f},
    {"cap_list", &t.capList, 3.0f, 15.0f}, {"line_gap", &t.lineGap, 0.0f, 1.0f},
    {"margin_l", &t.ml, 0.0f, 30.0f}, {"margin_r", &t.mr, 0.0f, 30.0f},
    {"margin_t", &t.mt, 0.0f, 30.0f}, {"margin_b", &t.mb, 0.0f, 30.0f},
    {"merge_gap", &t.mergeGap, 0.0f, 5.0f},
  };
  for (size_t i = 0; i < sizeof rangos / sizeof rangos[0]; i++) {
    if (!obj.containsKey(rangos[i].nombre)) continue;
    JsonVariantConst v = obj[rangos[i].nombre];
    if (!jsonEsNumero(v)) return rangos[i].nombre;
    double d = v.as<double>();
    if (!isfinite(d) || d < rangos[i].min || d > rangos[i].max) return rangos[i].nombre;
    *rangos[i].dst = (float)d;
  }
  if (obj.containsKey("jitter")) {
    JsonVariantConst v = obj["jitter"];
    if (!v.is<bool>()) return "jitter";
    t.jitter = v.as<bool>();
  }
  if (obj.containsKey("jitter_seed")) {
    JsonVariantConst v = obj["jitter_seed"];
    if (v.isNull()) t.seed = -1;
    else {
      if (!jsonEsNumero(v)) return "jitter_seed";
      double d = v.as<double>();
      if (!isfinite(d) || d < 0 || d > 2147483647.0 || d != (double)(long)d) return "jitter_seed";
      t.seed = (long)d;
    }
  }
  return nullptr;
}
static bool campoNumForm(const char* nombre, double* out) {
  char buf[32];
  if (!campo(nombre, buf, sizeof buf)) return false;
  char* fin = nullptr;
  double v = strtod(buf, &fin);
  if (fin == buf || *fin != '\0') return false;
  *out = v; return true;
}
static bool campoBoolForm(const char* nombre, bool* out) {
  char buf[8];
  if (!campo(nombre, buf, sizeof buf)) return false;
  if (strcmp(buf, "true") == 0) { *out = true; return true; }
  if (strcmp(buf, "false") == 0) { *out = false; return true; }
  return false;
}
static const char* validarMdForm(MdParams& t) {
  if (servidorWeb.hasArg("texto")) {
    String s = servidorWeb.arg("texto");
    if (s.length() > 1024 || !textoUtf8Valido(s.c_str())) return "texto";
    copiarSeguro(t.texto, sizeof t.texto, s.c_str());
  }
  if (servidorWeb.hasArg("font")) {
    char f[16];
    if (!campo("font", f, sizeof f) || !esFuenteMd(f)) return "font";
    copiarSeguro(t.font, sizeof t.font, f);
  }
  if (servidorWeb.hasArg("orientation")) {
    char o[16];
    if (!campo("orientation", o, sizeof o) || (strcmp(o, "portrait") != 0 && strcmp(o, "landscape") != 0)) return "orientation";
    copiarSeguro(t.orient, sizeof t.orient, o);
  }
  struct RangoForm { const char* nombre; float* dst; float min; float max; };
  RangoForm rangos[] = {
    {"cap_body", &t.capBody, 3.0f, 15.0f}, {"cap_h1", &t.capH1, 3.0f, 15.0f},
    {"cap_h2", &t.capH2, 3.0f, 15.0f}, {"cap_h3", &t.capH3, 3.0f, 15.0f},
    {"cap_list", &t.capList, 3.0f, 15.0f}, {"line_gap", &t.lineGap, 0.0f, 1.0f},
    {"margin_l", &t.ml, 0.0f, 30.0f}, {"margin_r", &t.mr, 0.0f, 30.0f},
    {"margin_t", &t.mt, 0.0f, 30.0f}, {"margin_b", &t.mb, 0.0f, 30.0f},
    {"merge_gap", &t.mergeGap, 0.0f, 5.0f},
  };
  for (size_t i = 0; i < sizeof rangos / sizeof rangos[0]; i++) {
    if (!servidorWeb.hasArg(rangos[i].nombre)) continue;
    double v;
    if (!campoNumForm(rangos[i].nombre, &v) || !isfinite(v) || v < rangos[i].min || v > rangos[i].max) return rangos[i].nombre;
    *rangos[i].dst = (float)v;
  }
  if (servidorWeb.hasArg("jitter")) {
    bool b;
    if (!campoBoolForm("jitter", &b)) return "jitter";
    t.jitter = b;
  }
  if (servidorWeb.hasArg("jitter_seed")) {
    char s[16];
    if (!campo("jitter_seed", s, sizeof s)) return "jitter_seed";
    if (strcmp(s, "null") == 0) t.seed = -1;
    else {
      char* fin = nullptr;
      long sv = strtol(s, &fin, 10);
      if (fin == s || *fin != '\0' || sv < 0 || sv > 2147483647L) return "jitter_seed";
      t.seed = sv;
    }
  }
  return nullptr;
}
static const char* guardarMdParams(const MdParams& p) {
  prefs.begin("plotter", false);
  prefs.putBool("mdok", false);
  const char* fallo = nullptr;
  if (prefs.putString("mdfont", p.font) == 0 && p.font[0] != '\0') fallo = "font";
  else if (prefs.putString("mdorient", p.orient) == 0 && p.orient[0] != '\0') fallo = "orientation";
  else if (prefs.putString("mdtexto", p.texto) == 0 && p.texto[0] != '\0') fallo = "texto";
  else if (prefs.putFloat("mdcapb", p.capBody) == 0) fallo = "cap_body";
  else if (prefs.putFloat("mdcap1", p.capH1) == 0) fallo = "cap_h1";
  else if (prefs.putFloat("mdcap2", p.capH2) == 0) fallo = "cap_h2";
  else if (prefs.putFloat("mdcap3", p.capH3) == 0) fallo = "cap_h3";
  else if (prefs.putFloat("mdcapl", p.capList) == 0) fallo = "cap_list";
  else if (prefs.putFloat("mdgap", p.lineGap) == 0) fallo = "line_gap";
  else if (prefs.putFloat("mdmerge", p.mergeGap) == 0) fallo = "merge_gap";
  else if (prefs.putFloat("mdml", p.ml) == 0) fallo = "margin_l";
  else if (prefs.putFloat("mdmr", p.mr) == 0) fallo = "margin_r";
  else if (prefs.putFloat("mdmt", p.mt) == 0) fallo = "margin_t";
  else if (prefs.putFloat("mdmb", p.mb) == 0) fallo = "margin_b";
  else if (prefs.putBool("mdjit", p.jitter) == 0) fallo = "jitter";
  else if (prefs.putInt("mdseed", (int)p.seed) == 0) fallo = "jitter_seed";
  if (fallo) { prefs.end(); return fallo; }
  char vFont[16] = "", vOrient[16] = "", vTexto[1025] = "";
  prefs.getString("mdfont", vFont, sizeof vFont);
  prefs.getString("mdorient", vOrient, sizeof vOrient);
  prefs.getString("mdtexto", vTexto, sizeof vTexto);
  float vCapB = prefs.getFloat("mdcapb", -1.0f);
  float vCap1 = prefs.getFloat("mdcap1", -1.0f);
  float vCap2 = prefs.getFloat("mdcap2", -1.0f);
  float vCap3 = prefs.getFloat("mdcap3", -1.0f);
  float vCapL = prefs.getFloat("mdcapl", -1.0f);
  float vGap = prefs.getFloat("mdgap", -1.0f);
  float vMerge = prefs.getFloat("mdmerge", -1.0f);
  float vMl = prefs.getFloat("mdml", -1.0f);
  float vMr = prefs.getFloat("mdmr", -1.0f);
  float vMt = prefs.getFloat("mdmt", -1.0f);
  float vMb = prefs.getFloat("mdmb", -1.0f);
  bool vJit = prefs.getBool("mdjit", !p.jitter);
  long vSeed = prefs.getInt("mdseed", -2);
  if (strcmp(vFont, p.font) != 0) fallo = "font";
  else if (strcmp(vOrient, p.orient) != 0) fallo = "orientation";
  else if (strcmp(vTexto, p.texto) != 0) fallo = "texto";
  else if (vCapB != p.capBody) fallo = "cap_body";
  else if (vCap1 != p.capH1) fallo = "cap_h1";
  else if (vCap2 != p.capH2) fallo = "cap_h2";
  else if (vCap3 != p.capH3) fallo = "cap_h3";
  else if (vCapL != p.capList) fallo = "cap_list";
  else if (vGap != p.lineGap) fallo = "line_gap";
  else if (vMerge != p.mergeGap) fallo = "merge_gap";
  else if (vMl != p.ml) fallo = "margin_l";
  else if (vMr != p.mr) fallo = "margin_r";
  else if (vMt != p.mt) fallo = "margin_t";
  else if (vMb != p.mb) fallo = "margin_b";
  else if (vJit != p.jitter) fallo = "jitter";
  else if (vSeed != p.seed) fallo = "jitter_seed";
  if (!fallo) prefs.putBool("mdok", true);
  prefs.end();
  return fallo;
}
static bool esFuenteMd(const char* f) {
  static const char* F[] = {"sans", "sans-medium", "script", "script-bold", "serif", "serif-italic", "gothic", "classic", "classic-bold", "mi-letra"};
  for (size_t i = 0; i < sizeof F / sizeof F[0]; i++) if (strcmp(f, F[i]) == 0) return true;
  return false;
}
static uint32_t fnv1a32(const char* s) {
  uint32_t h = 2166136261u;
  for (const unsigned char* p = (const unsigned char*)s; *p; p++) { h ^= *p; h *= 16777619u; }
  return h;
}
static size_t longitudJsonEscapado(const char* src) {
  size_t n = 0;
  for (size_t i = 0; src[i]; i++) {
    char c = src[i];
    if (c == '"' || c == '\\') n += 2;
    else if ((unsigned char)c < 0x20) n += 6;
    else n += 1;
  }
  return n;
}
static void fmtNum(char* dst, size_t n, double v) {
  int l = snprintf(dst, n, "%g", v);
  if (l > 0 && strchr(dst, '.') == nullptr && strchr(dst, 'e') == nullptr && strchr(dst, 'E') == nullptr && (size_t)l + 2 < n) {
    dst[l++] = '.'; dst[l++] = '0'; dst[l] = '\0';
  }
}
void solicitarReinicio() {
  if (!reinicioPendiente) { reinicioPendiente = true; reinicioEn = millis() + 1200; }
}

// ---------- WiFi por monitor serie ----------
enum CfgWifi { CFG_NINGUNO, CFG_SSID, CFG_PASS };
CfgWifi cfgWifi = CFG_NINGUNO;
unsigned long cfgDesde = 0;
char cfgSsidTmp[33] = "";

static float flotanteNvsSano(float v, float def, float mn, float mx) {
  return (isfinite(v) && v >= mn && v <= mx) ? v : def;
}

void cargarWifiGuardado() {
  prefs.begin("plotter", false);
  prefs.getString("ssid", wifiSsid, sizeof wifiSsid);
  prefs.getString("pass", wifiPass, sizeof wifiPass);
  prefs.getString("ptok", panelToken, sizeof panelToken);
  prefs.getString("apclave", apClave, sizeof apClave);
  prefs.getString("mdfont", mdFont, sizeof mdFont);
  prefs.getString("mdorient", mdOrient, sizeof mdOrient);
  prefs.getString("mdtexto", mdTexto, sizeof mdTexto);
  mdCapBody = flotanteNvsSano(prefs.getFloat("mdcapb", 9.0), 9.0, 3.0, 15.0);
  mdCapH1 = flotanteNvsSano(prefs.getFloat("mdcap1", 9.0), 9.0, 3.0, 15.0);
  mdCapH2 = flotanteNvsSano(prefs.getFloat("mdcap2", 7.5), 7.5, 3.0, 15.0);
  mdCapH3 = flotanteNvsSano(prefs.getFloat("mdcap3", 6.0), 6.0, 3.0, 15.0);
  mdCapList = flotanteNvsSano(prefs.getFloat("mdcapl", 5.0), 5.0, 3.0, 15.0);
  mdLineGap = flotanteNvsSano(prefs.getFloat("mdgap", 0.2), 0.2, 0.0, 1.0);
  mdMergeGap = flotanteNvsSano(prefs.getFloat("mdmerge", 1.0), 1.0, 0.0, 5.0);
  mdMarginL = flotanteNvsSano(prefs.getFloat("mdml", 0.0), 0.0, 0.0, 30.0);
  mdMarginR = flotanteNvsSano(prefs.getFloat("mdmr", 0.0), 0.0, 0.0, 30.0);
  mdMarginT = flotanteNvsSano(prefs.getFloat("mdmt", 0.0), 0.0, 0.0, 30.0);
  mdMarginB = flotanteNvsSano(prefs.getFloat("mdmb", 0.0), 0.0, 0.0, 30.0);
  mdJitter = prefs.getBool("mdjit", false);
  { long s = prefs.getInt("mdseed", -1); mdJitterSeed = (s == -1 || (s >= 0 && s <= 2147483647L)) ? s : -1; }
  if (!prefs.getBool("mdok", false)) {
    copiarSeguro(mdFont, sizeof mdFont, "sans");
    copiarSeguro(mdOrient, sizeof mdOrient, "portrait");
    mdTexto[0] = '\0';
    mdCapBody = 9.0; mdCapH1 = 9.0; mdCapH2 = 7.5; mdCapH3 = 6.0; mdCapList = 5.0;
    mdLineGap = 0.2; mdMergeGap = 1.0;
    mdMarginL = 0; mdMarginR = 0; mdMarginT = 0; mdMarginB = 0;
    mdJitter = false; mdJitterSeed = -1;
  }
  if (!esFuenteMd(mdFont)) copiarSeguro(mdFont, sizeof mdFont, "sans");
  if (strcmp(mdOrient, "portrait") != 0 && strcmp(mdOrient, "landscape") != 0) copiarSeguro(mdOrient, sizeof mdOrient, "portrait");
  if (!textoUtf8Valido(mdTexto)) mdTexto[0] = '\0';
  // v2.6.2 (Claude 11): entropía real para token y clave del AP.
  if (panelToken[0] == '\0') { generarHexEntropia(panelToken, 16); prefs.putString("ptok", panelToken); }
  if (apClave[0] == '\0') {
    // v2.6.3 (menor): clave de 10 bytes (plotter- + 20 hex = 27 + NUL).
    // apClave[30] cabe; el reporte v2.6.2 decía 21 y ya no.
    char tmp[21]; generarHexEntropia(tmp, 10);
    snprintf(apClave, sizeof apClave, "plotter-%s", tmp);
    prefs.putString("apclave", apClave);
  }
  prefs.end();
  Serial.println("== Credenciales del panel (guardalas, no las compartas) ==");
  Serial.print("Token del panel (cabecera X-Api-Token): ");
  Serial.println(panelToken);
  Serial.print("Clave de la red AP Plotter-ESP32: ");
  Serial.println(apClave);
  Serial.println("Si las pierdes, escribe 'token' por el monitor serie.");
}

void mostrarInfoSerie() {
  Serial.println("== Estado ==");
  Serial.print("Version: "); Serial.println(VERSION_FW);
  Serial.print("WiFi guardado: "); Serial.println(wifiSsid[0] ? wifiSsid : "(ninguno)");
  Serial.print("WiFi conectado: "); Serial.println(WiFi.status() == WL_CONNECTED ? "si" : "no");
  if (WiFi.status() == WL_CONNECTED) { Serial.print("IP: "); Serial.println(WiFi.localIP()); Serial.print("RSSI: "); Serial.println(WiFi.RSSI()); }
  if (modoAP) Serial.println("AP activo: 192.168.4.1 (la clave se mostro al arrancar)");
  Serial.print("MQTT: "); Serial.println(mqtt.connected() ? "conectado" : "desconectado");
  Serial.print("GRBL: "); Serial.print(grblListo ? "listo" : "no listo"); Serial.print(" ("); Serial.print(grblEstado); Serial.println(")");
  Serial.print("Trabajo: "); Serial.println(trabajoActivo ? trabajoId : "ninguno");
  Serial.print("Heap libre: "); Serial.println(ESP.getFreeHeap());
  Serial.println("Comandos: wifi | info | borrar | token | ayuda");
}

void procesarComandosSerie() {
  if (cfgWifi != CFG_NINGUNO && millis() - cfgDesde > 120000UL) {
    cfgWifi = CFG_NINGUNO;
    Serial.println("\nConfiguracion WiFi cancelada por tiempo.");
  }
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      lineaSerie[lineaSerieLen] = '\0'; lineaSerieLen = 0;
      if (lineaSerie[0] == '\0') continue;
      if (cfgWifi == CFG_SSID) {
        copiarSeguro(cfgSsidTmp, sizeof cfgSsidTmp, lineaSerie);
        cfgWifi = CFG_PASS; cfgDesde = millis();
        Serial.print("Clave del WiFi (no se muestra): ");
      } else if (cfgWifi == CFG_PASS) {
        cfgWifi = CFG_NINGUNO;
        if (cfgSsidTmp[0] == '\0' || strlen(cfgSsidTmp) > 32 ||
            strlen(lineaSerie) > 63 || (lineaSerie[0] && strlen(lineaSerie) < 8)) {
          Serial.println("SSID/clave no validos (clave WPA2: 8-63 caracteres, vacia solo para red abierta).");
        } else {
          copiarSeguro(wifiSsid, sizeof wifiSsid, cfgSsidTmp);
          copiarSeguro(wifiPass, sizeof wifiPass, lineaSerie);
          prefs.begin("plotter", false);
          prefs.putString("ssid", wifiSsid); prefs.putString("pass", wifiPass); prefs.end();
          Serial.print("WiFi guardado: "); Serial.println(wifiSsid);
          Serial.println("Reiniciando...");
          solicitarReinicio();
        }
      } else if (strcmp(lineaSerie, "wifi") == 0) {
        if (hayTrabajo()) Serial.println("Hay un trabajo en curso: espera a que termine para cambiar el WiFi.");
        else { cfgWifi = CFG_SSID; cfgDesde = millis(); Serial.println(); Serial.println("== Configuracion de WiFi =="); Serial.print("Nombre del WiFi: "); }
      } else if (strcmp(lineaSerie, "info") == 0) mostrarInfoSerie();
      else if (strcmp(lineaSerie, "token") == 0) { Serial.print("Token del panel: "); Serial.println(panelToken); }
      else if (strcmp(lineaSerie, "borrar") == 0) {
        if (hayTrabajo()) Serial.println("Hay un trabajo en curso: no se puede borrar el WiFi ahora.");
        else {
          prefs.begin("plotter", false); prefs.remove("ssid"); prefs.remove("pass"); prefs.end();
          WiFi.disconnect(true, true);
          Serial.println("WiFi borrado. Reiniciando...");
          solicitarReinicio();
        }
      } else if (strcmp(lineaSerie, "ayuda") == 0) Serial.println("Comandos: wifi | info | borrar | token | ayuda");
      else Serial.println("Comando no reconocido. Escribe 'ayuda'.");
    } else if (c != '\r' && lineaSerieLen + 1 < sizeof lineaSerie) lineaSerie[lineaSerieLen++] = c;
  }
}

// ---------- Panel web ----------
static char paginaBuf[4096];
static const char* ESTILO = "<style>body{font-family:sans-serif;max-width:560px;margin:24px auto;padding:0 16px;color:#222}h1{font-size:22px}h2{font-size:17px}.tarjeta{border:1px solid #ccc;border-radius:10px;padding:14px;margin:12px 0}.ok{color:#0a7d2c}.mal{color:#b00020}input,select{font-size:16px;padding:8px;width:100%;box-sizing:border-box;margin:6px 0}button{font-size:16px;padding:10px 16px;margin:4px 4px 4px 0;cursor:pointer}small{color:#666}</style>";
struct RedWifi { char ssid[33]; int32_t rssi; };
RedWifi redes[16];
int numRedes = 0;
unsigned long redesEdad = 0;
bool escaneoEnCurso = false;

void iniciarEscaneo() {
  if (escaneoEnCurso) return;
  WiFi.scanDelete();
  if (WiFi.scanNetworks(true) < 0) escaneoEnCurso = false; else escaneoEnCurso = true;
}
void sondearEscaneo() {
  if (!escaneoEnCurso) return;
  int n = WiFi.scanComplete();
  if (n == -2) return;
  escaneoEnCurso = false;
  if (n <= 0) { WiFi.scanDelete(); return; }
  numRedes = 0;
  for (int i = 0; i < n && numRedes < 16; i++) {
    copiarSeguro(redes[numRedes].ssid, sizeof redes[numRedes].ssid, WiFi.SSID(i).c_str());
    redes[numRedes].rssi = WiFi.RSSI(i); numRedes++;
  }
  redesEdad = millis(); WiFi.scanDelete();
}

// v2.6.2 (Claude 13): comparación en tiempo constante para X-Api-Token.
static bool igualTiempoConstante(const char* a, const char* b) {
  if (!a || !b) return false;
  size_t na = strlen(a), nb = strlen(b);
  if (na != nb) return false;
  unsigned char diff = 0;
  for (size_t i = 0; i < na; i++) diff |= (unsigned char)(a[i] ^ b[i]);
  return diff == 0;
}
static bool cookiePanelTokenValida(const char* cookie) {
  if (!cookie || !panelToken[0]) return false;
  const char* p = cookie;
  while (*p) {
    while (*p == ' ' || *p == '\t') p++;
    if (strncmp(p, "panel_token=", 12) == 0) {
      const char* v = p + 12;
      char buf[40]; size_t o = 0;
      while (*v && *v != ';' && o + 1 < sizeof buf) buf[o++] = *v++;
      while (o && (buf[o - 1] == ' ' || buf[o - 1] == '\t')) buf[--o] = '\0';
      buf[o] = '\0';
      return buf[0] != '\0' && igualTiempoConstante(buf, panelToken);
    }
    const char* sep = strchr(p, ';');
    if (!sep) break;
    p = sep + 1;
  }
  return false;
}
bool autorizadoWeb() {
  char t[40];
  copiarSeguro(t, sizeof t, servidorWeb.header("X-Api-Token").c_str());
  if (t[0] && panelToken[0] && igualTiempoConstante(t, panelToken)) return true;
  String cookieStr = servidorWeb.header("Cookie");
  if (cookiePanelTokenValida(cookieStr.c_str())) return true;
  return false;
}
static bool hostPermitido(const char* host, size_t n) {
  char ipLocal[24], ipAp[24];
  snprintf(ipLocal, sizeof ipLocal, "%s", WiFi.localIP().toString().c_str());
  snprintf(ipAp, sizeof ipAp, "%s", WiFi.softAPIP().toString().c_str());
  const char* hosts[] = {"plotter-esp32.local", "plotter-esp32", "192.168.4.1", ipLocal, ipAp};
  for (size_t i = 0; i < sizeof hosts / sizeof hosts[0]; i++) {
    if (strlen(hosts[i]) == n && strncmp(host, hosts[i], n) == 0) return true;
  }
  return false;
}
bool origenOk() {
  if (!servidorWeb.hasHeader("Origin")) return true;
  String o = servidorWeb.header("Origin");
  const char* s = o.c_str();
  bool http = strncmp(s, "http://", 7) == 0;
  bool https = strncmp(s, "https://", 8) == 0;
  if (!http && !https) return false;
  const char* p = strstr(s, "://") + 3;
  const char* fin = p;
  while (*fin && *fin != '/' && *fin != ':' && *fin != '?' && *fin != '#') fin++;
  if (fin == p) return false;
  return hostPermitido(p, (size_t)(fin - p));
}
// v2.6.2 (Claude 13): postSeguro compara X-Api-Token con
// igualTiempoConstante contra panelToken, no acepta cualquier valor no
// vacío.
bool postSeguro() {
  if (servidorWeb.hasHeader("Origin")) return origenOk();
  String t = servidorWeb.header("X-Api-Token");
  return t.length() > 0 && igualTiempoConstante(t.c_str(), panelToken);
}
void cors() {
  servidorWeb.sendHeader("Access-Control-Allow-Origin", "*");
  servidorWeb.sendHeader("Access-Control-Allow-Headers", "X-Api-Token, Content-Type");
  servidorWeb.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
}
void responderOptions() { cors(); servidorWeb.send(204); }
void paginaLogin() {
  snprintf(paginaBuf, sizeof paginaBuf,
    "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Plotter ESP32</title>%s</head><body>"
    "<h1>Plotter ESP32</h1><div class='tarjeta'><h2>Acceso al panel</h2>"
    "<p>Introduce el token del panel (se muestra por el monitor serie al arrancar, o escribe 'token').</p>"
    "<form method='POST' action='/login'><input name='clave' type='password' placeholder='Token del panel'><button type='submit'>Entrar</button></form></div></body></html>", ESTILO);
  servidorWeb.send(401, "text/html", paginaBuf);
}
// v2.6.2 (Claude 12): cookie de sesión con Max-Age y endpoint de
// logout. El token se guarda tal cual (no hay backend de sesiones en
// el ESP32); Max-Age limita la vida de la cookie en el navegador.
#define COOKIE_MAX_AGE_S 28800
void procesarLogin() {
  // v2.6.2 (DeepSeek M4): postSeguro() también en /login.
  if (!postSeguro()) { servidorWeb.send(403, "text/plain", "Origen no permitido"); return; }
  char clave[40] = "";
  campo("clave", clave, sizeof clave);
  if (clave[0] && panelToken[0] && igualTiempoConstante(clave, panelToken)) {
    char ck[128];
    snprintf(ck, sizeof ck, "panel_token=%s; HttpOnly; SameSite=Strict; Path=/; Max-Age=%d", panelToken, COOKIE_MAX_AGE_S);
    servidorWeb.sendHeader("Set-Cookie", ck);
    servidorWeb.sendHeader("Location", "/", true);
    servidorWeb.send(302, "text/plain", "");
  } else {
    paginaLogin();
  }
}
void procesarLogout() {
  servidorWeb.sendHeader("Set-Cookie", "panel_token=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0");
  servidorWeb.sendHeader("Location", "/login", true);
  servidorWeb.send(302, "text/plain", "");
}
static size_t agregarPagina(size_t o, const char* fmt, ...) {
  if (o >= sizeof paginaBuf) return sizeof paginaBuf - 1;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(paginaBuf + o, sizeof paginaBuf - o, fmt, ap);
  va_end(ap);
  if (n < 0) return o;
  size_t resto = sizeof paginaBuf - o;
  size_t escrito = (size_t)n < resto ? (size_t)n : resto - 1;
  return o + escrito;
}
void paginaInicio() {
  if (!modoAP && !autorizadoWeb()) { paginaLogin(); return; }
  char ssidE[80], trabajoE[40], ip[24];
  escaparHtml(ssidE, sizeof ssidE, wifiSsid[0] ? wifiSsid : "(sin configurar)");
  escaparHtml(trabajoE, sizeof trabajoE, trabajoActivo ? trabajoId : "ninguno");
  snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  // v2.6.2 (Claude 14): progreso en 64 bits.
  uint64_t prog64 = totalEsperado ? ((uint64_t)100 * ultimoSeqOk / totalEsperado) : 0;
  int prog = (int)(prog64 > 100 ? 100 : prog64);
  // Los botones Pausa/Reanudar no muestran confirmación. Solo Reset
  // confirma la operación; cancelar devuelve false y no envía el POST.
  snprintf(paginaBuf, sizeof paginaBuf,
    "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Plotter ESP32</title>%s</head><body>"
    "<h1>Plotter ESP32</h1><div class='tarjeta'><h2>Estado</h2>"
    "<p>Modo: <b>%s</b></p><p>WiFi: <b>%s</b> - %s%s</p><p>MQTT: %s</p><p>GRBL: %s (%s)</p>"
    "<p>Trabajo: <b>%s</b> - %u/%u lineas (%d%%), en cola: %u</p>"
    "<p><small>Heap libre: %u bytes</small></p></div>"
    "<div class='tarjeta'><h2>Control</h2>"
    "<form method='POST' action='/control'>"
    "<button name='accion' value='pausa'>Pausa</button>"
    "<button name='accion' value='reanudar'>Reanudar</button></form>"
    "<form method='POST' action='/control' "
    "onsubmit='return confirm(\"¿Seguro? Reset GRBL aborta el trabajo actual.\");'>"
    "<input type='hidden' name='confirmar' value='true'>"
    "<button name='accion' value='reset'>Reset GRBL</button></form>"
    "<p><small><a href='/login'>Entrar con el token</a> | <a href='/logout'>Salir</a></small></p></div>"
    "<div class='tarjeta'><h2>WiFi</h2><p><a href='/wifi'>Cambiar la red WiFi</a></p>"
    "<p><small>API JSON: <a href='/api/status'>/api/status</a> (GET, cabecera X-Api-Token). POST /api/control y POST /api/wifi aceptan formulario o JSON.</small></p></div></body></html>",
    ESTILO, modoAP ? "punto de acceso (portal cautivo)" : "red local",
    ssidE, WiFi.status() == WL_CONNECTED ? "conectado" : "sin conexion",
    WiFi.status() == WL_CONNECTED ? ip : "",
    mqtt.connected() ? "conectado" : "desconectado",
    grblListo ? "listo" : "no listo", grblEstado, trabajoE, ultimoSeqOk, totalEsperado, prog, colaN,
    ESP.getFreeHeap());
  servidorWeb.send(200, "text/html", paginaBuf);
}
void paginaWifi() {
  if (!autorizadoWeb()) { paginaLogin(); return; }
  if (servidorWeb.hasArg("escanear")) iniciarEscaneo();
  size_t o = 0;
  o = agregarPagina(o,
    "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>WiFi - Plotter ESP32</title>%s</head><body>"
    "<h1>Configurar WiFi</h1><p><small>%s</small></p>"
    "<form method='POST' action='/guardar'><label>Red WiFi</label><select name='ssid'>",
    ESTILO, escaneoEnCurso ? "Escaneando... recarga en unos segundos." : (numRedes ? "Redes encontradas (puede tardar unos segundos en actualizarse)." : "Sin escaneo reciente. Pulsa Escanear."));
  for (int i = 0; i < numRedes; i++) {
    char s[80]; escaparHtml(s, sizeof s, redes[i].ssid);
    o = agregarPagina(o, "<option value='%s'%s>%s (%d dBm)</option>", s, strcmp(redes[i].ssid, wifiSsid) == 0 ? " selected" : "", s, (int)redes[i].rssi);
  }
  o = agregarPagina(o,
    "</select><label>O escribe el nombre si no aparece:</label><input name='ssid2' type='text' placeholder='Nombre de la red'>"
    "<label>Clave</label><input name='pass' type='password' placeholder='Clave del WiFi (min. 8 caracteres)'>"
    "<button type='submit'>Guardar y conectar</button></form>"
    "<p><a href='/wifi?escanear=1'>Escanear redes</a> | <a href='/'>Volver</a></p></body></html>");
  servidorWeb.send(200, "text/html", paginaBuf);
}
bool guardarWifiComun(char* ssidOut, size_t nS, char* passOut, size_t nP) {
  char ssid2[33] = "", pass[64] = "";
  campo("ssid2", ssid2, sizeof ssid2);
  if (ssid2[0] == '\0') campo("ssid", ssidOut, nS); else copiarSeguro(ssidOut, nS, ssid2);
  campo("pass", pass, nP); copiarSeguro(passOut, nP, pass);
  size_t ls = strlen(ssidOut), lp = strlen(passOut);
  return ls >= 1 && ls <= 32 && lp <= 63 && (lp == 0 || lp >= 8);
}
void guardarWifi() {
  if (!autorizadoWeb()) { servidorWeb.send(401, "text/html", "No autorizado"); return; }
  if (!postSeguro()) { servidorWeb.send(403, "text/plain", "Origen no permitido"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "text/html", "<html><body><h1>Hay un trabajo en curso.</h1><p>Espera a que termine para cambiar el WiFi.</p><p><a href='/wifi'>Volver</a></p></body></html>"); return; }
  char ssid[33] = "", pass[64] = "";
  if (!guardarWifiComun(ssid, sizeof ssid, pass, sizeof pass)) { servidorWeb.send(400, "text/html", "<html><body><h1>Datos invalidos.</h1><p>El SSID debe tener 1-32 caracteres y la clave 8-63 (vacia solo para red abierta).</p><p><a href='/wifi'>Volver</a></p></body></html>"); return; }
  copiarSeguro(wifiSsid, sizeof wifiSsid, ssid); copiarSeguro(wifiPass, sizeof wifiPass, pass);
  prefs.begin("plotter", false); prefs.putString("ssid", wifiSsid); prefs.putString("pass", wifiPass); prefs.end();
  char s[80]; escaparHtml(s, sizeof s, ssid);
  snprintf(paginaBuf, sizeof paginaBuf, "<html><body><h1>WiFi guardado.</h1><p>Red: %s</p><p>La ESP32 se reinicia y se conecta sola.</p></body></html>", s);
  servidorWeb.send(200, "text/html", paginaBuf);
  solicitarReinicio();
}
void apiStatus() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\",\"auth\":\"cabecera X-Api-Token o cookie de sesion (POST /login)\"}"); return; }
  char ssidJ[80], trabajoJ[40], grblJ[40], errJ[80], ip[24], apip[24], panelUrl[64];
  escaparJson(ssidJ, sizeof ssidJ, wifiSsid);
  escaparJson(trabajoJ, sizeof trabajoJ, trabajoActivo ? trabajoId : "");
  escaparJson(grblJ, sizeof grblJ, grblEstado);
  escaparJson(errJ, sizeof errJ, ultimoError);
  snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  snprintf(apip, sizeof apip, "%s", WiFi.softAPIP().toString().c_str());
  if (modoAP) copiarSeguro(panelUrl, sizeof panelUrl, "http://192.168.4.1/");
  else copiarSeguro(panelUrl, sizeof panelUrl, "http://plotter-esp32.local/");
  // v2.6.2 (Claude 14): progreso en 64 bits.
  uint64_t prog64 = totalEsperado ? ((uint64_t)100 * ultimoSeqOk / totalEsperado) : 0;
  int prog = (int)(prog64 > 100 ? 100 : prog64);
  snprintf(paginaBuf, sizeof paginaBuf,
    "{\"version\":\"%s\",\"wifi\":{\"ssid\":\"%s\",\"conectado\":%s,\"ip\":\"%s\",\"ap_ip\":\"%s\",\"rssi\":%d,\"canal\":%d},"
    "\"modo_ap\":%s,\"mqtt\":{\"conectado\":%s,\"broker\":\"%s:%d\"},\"grbl\":{\"listo\":%s,\"estado\":\"%s\"},"
    "\"trabajo\":{\"id\":\"%s\",\"activo\":%s,\"total\":%u,\"siguiente_seq\":%u,\"ultimo_ok\":%u,\"progreso_pct\":%d,\"en_cola\":%u,\"esperando_ok\":%s,\"esperando_idle\":%s,\"fin_recibido\":%s},"
    "\"sistema\":{\"uptime_ms\":%lu,\"heap_libre\":%u,\"heap_minimo\":%u},\"cola_descartada\":%lu,\"mensajes_largos_descartados\":%lu,\"mensajes_invalidos_descartados\":%lu,\"ultimo_error\":\"%s\","
    "\"panel\":\"%s\",\"endpoints\":[\"GET /api/status\",\"POST /login (token -> cookie de sesion)\",\"GET /logout\",\"POST /api/control {accion: pausa|reanudar|reset}\",\"POST /api/wifi {ssid, pass}\",\"GET/POST /api/md2gcode\"],"
    "\"api\":{\"auth\":\"cabecera X-Api-Token o cookie panel_token (POST /login)\",\"control\":\"POST /api/control con {\\\"accion\\\":\\\"pausa\\\"|\\\"reanudar\\\"|\\\"reset\\\"} o formulario\",\"wifi\":\"POST /api/wifi con {\\\"ssid\\\":\\\"...\\\",\\\"pass\\\":\\\"...\\\"} o formulario\"}}",
    VERSION_FW, ssidJ, WiFi.status() == WL_CONNECTED ? "true" : "false", ip, apip, (int)WiFi.RSSI(), WiFi.channel(),
    modoAP ? "true" : "false", mqtt.connected() ? "true" : "false", MQTT_BROKER, MQTT_PORT, grblListo ? "true" : "false", grblJ,
    trabajoJ, trabajoActivo ? "true" : "false", totalEsperado, siguienteSeq, ultimoSeqOk, prog, colaN,
    esperandoOk ? "true" : "false", esperandoIdle ? "true" : "false", finRecibido ? "true" : "false",
    millis(), ESP.getFreeHeap(), ESP.getMinFreeHeap(), (unsigned long)colaDescartada, (unsigned long)mensajesLargosDescartados, (unsigned long)mensajesInvalidosDescartados, errJ,
    panelUrl);
  servidorWeb.sendHeader("Cache-Control", "no-store");
  servidorWeb.send(200, "application/json", paginaBuf);
}
// v2.6.2 (DeepSeek B3): reset con trabajo activo exige confirmar:true;
// sin él, 409. El panel lo envía con <input type=hidden> + onsubmit
// (v2.6.3, G4); el remitente no lo usa.
void apiControl() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!postSeguro()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  char accion[16] = "";
  campo("accion", accion, sizeof accion);
  if (strcmp(accion, "pausa") == 0) {
    if (!grblListo) { servidorWeb.send(409, "application/json", "{\"error\":\"grbl no listo\"}"); return; }
    pausaUsuario = true; pausaDesde = millis(); Serial2.write('!');
  } else if (strcmp(accion, "reanudar") == 0) {
    if (!grblListo) { servidorWeb.send(409, "application/json", "{\"error\":\"grbl no listo\"}"); return; }
    pausaUsuario = false; pausaDesde = 0;
    if (!redEnPausa) Serial2.write('~');  // v2.6.5 (D1): sin MQTT sigue retenido
  } else if (strcmp(accion, "reset") == 0) {
    if (hayTrabajo()) {
      char conf[8] = "";
      campo("confirmar", conf, sizeof conf);
      if (strcmp(conf, "true") != 0) {
        servidorWeb.send(409, "application/json", "{\"error\":\"reset con trabajo activo: requiere confirmar:true\"}");
        return;
      }
      abortarTrabajo("reset-web");
    } else {
      desbloquearAlarmOperador();
      Serial2.write((uint8_t)0x18);
      grblListo = false;
      necesitaReinicioGrbl = true;
      publicarEstado("reseteando");
    }
  } else {
    servidorWeb.send(400, "application/json", "{\"error\":\"accion no valida: usa pausa, reanudar o reset\"}");
    return;
  }
  char r[96]; snprintf(r, sizeof r, "{\"ok\":true,\"accion\":\"%s\"}", accion);
  servidorWeb.send(200, "application/json", r);
}
void apiWifi() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!postSeguro()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "application/json", "{\"error\":\"hay un trabajo en curso\"}"); return; }
  char ssid[33] = "", pass[64] = "";
  if (!guardarWifiComun(ssid, sizeof ssid, pass, sizeof pass)) { servidorWeb.send(400, "application/json", "{\"error\":\"ssid 1-32 caracteres y clave 8-63 (vacia solo para red abierta)\"}"); return; }
  copiarSeguro(wifiSsid, sizeof wifiSsid, ssid); copiarSeguro(wifiPass, sizeof wifiPass, pass);
  prefs.begin("plotter", false); prefs.putString("ssid", wifiSsid); prefs.putString("pass", wifiPass); prefs.end();
  char s[80]; escaparJson(s, sizeof s, ssid);
  snprintf(paginaBuf, sizeof paginaBuf, "{\"ok\":true,\"ssid\":\"%s\",\"reinicio\":true}", s);
  servidorWeb.send(200, "application/json", paginaBuf);
  solicitarReinicio();
}
static void responderMd2gcode() {
  char fontJ[24], orientJ[24];
  escaparJson(fontJ, sizeof fontJ, mdFont);
  escaparJson(orientJ, sizeof orientJ, mdOrient);
  char bBody[16], bH1[16], bH2[16], bH3[16], bList[16], bGap[16];
  char bMl[16], bMr[16], bMt[16], bMb[16], bMerge[16], seedBuf[16];
  fmtNum(bBody, sizeof bBody, mdCapBody); fmtNum(bH1, sizeof bH1, mdCapH1);
  fmtNum(bH2, sizeof bH2, mdCapH2); fmtNum(bH3, sizeof bH3, mdCapH3);
  fmtNum(bList, sizeof bList, mdCapList); fmtNum(bGap, sizeof bGap, mdLineGap);
  fmtNum(bMl, sizeof bMl, mdMarginL); fmtNum(bMr, sizeof bMr, mdMarginR);
  fmtNum(bMt, sizeof bMt, mdMarginT); fmtNum(bMb, sizeof bMb, mdMarginB);
  fmtNum(bMerge, sizeof bMerge, mdMergeGap);
  if (mdJitterSeed < 0) copiarSeguro(seedBuf, sizeof seedBuf, "null");
  else snprintf(seedBuf, sizeof seedBuf, "%ld", mdJitterSeed);
  size_t o = (size_t)snprintf(paginaBuf, sizeof paginaBuf,
    "{\"ok\":true,\"md2gcode\":{\"font\":\"%s\",\"orientation\":\"%s\","
    "\"cap_body\":%s,\"cap_h1\":%s,\"cap_h2\":%s,\"cap_h3\":%s,\"cap_list\":%s,"
    "\"line_gap\":%s,\"margin_l\":%s,\"margin_r\":%s,\"margin_t\":%s,\"margin_b\":%s,"
    "\"merge_gap\":%s,\"jitter\":%s,\"jitter_seed\":%s,"
    "\"texto_bytes\":%u,\"texto_sha\":\"%08x\"",
    fontJ, orientJ, bBody, bH1, bH2, bH3, bList, bGap, bMl, bMr, bMt, bMb, bMerge,
    mdJitter ? "true" : "false", seedBuf,
    (unsigned)strlen(mdTexto), (unsigned)fnv1a32(mdTexto));
  bool textoIncluido = o > 0 && o + 22 + 11 + longitudJsonEscapado(mdTexto) + 2 < sizeof paginaBuf;
  o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, ",\"texto_incluido\":%s", textoIncluido ? "true" : "false");
  if (textoIncluido) {
    o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, ",\"texto\":\"");
    for (size_t i = 0; mdTexto[i] && o + 1 < sizeof paginaBuf; i++) {
      char c = mdTexto[i];
      if (c == '"' || c == '\\') { if (o + 2 < sizeof paginaBuf) { paginaBuf[o++] = '\\'; paginaBuf[o++] = c; } }
      else if ((unsigned char)c < 0x20) { o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, "\\u%04x", c); }
      else paginaBuf[o++] = c;
    }
    o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, "\"");
  }
  o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, "}}");
  paginaBuf[sizeof paginaBuf - 1] = '\0';
  servidorWeb.sendHeader("Cache-Control", "no-store");
  servidorWeb.send(200, "application/json", paginaBuf);
}
void apiMd2gcodeGet() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!origenOk()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "application/json", "{\"error\":\"hay un trabajo en curso\"}"); return; }
  responderMd2gcode();
}
void apiMd2gcodePost() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!postSeguro()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "application/json", "{\"error\":\"hay un trabajo en curso\"}"); return; }
  if (servidorWeb.hasHeader("Content-Length")) {
    long cl = atol(servidorWeb.header("Content-Length").c_str());
    if (cl < 0 || cl > MAX_CUERPO_MD2GCODE) { servidorWeb.send(413, "application/json", "{\"error\":\"cuerpo demasiado grande: maximo 8192 bytes\"}"); return; }
  }
  MdParams tmp;
  mdParamsDesdeActuales(tmp);
  const char* fallo = nullptr;
  char err[96];
  bool esJson = false;
  String cuerpoStr;
  if (servidorWeb.hasArg("plain")) {
    cuerpoStr = servidorWeb.arg("plain");
    const char* p = cuerpoStr.c_str();
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    if (*p == '{') esJson = true;
    else if (*p != '\0') { servidorWeb.send(400, "application/json", "{\"error\":\"cuerpo no valido: se esperaba json o formulario\"}"); return; }
  }
  if (ESP.getFreeHeap() < cuerpoStr.length() + 20480) { servidorWeb.send(503, "application/json", "{\"error\":\"memoria insuficiente, reintenta\"}"); return; }
  if (esJson) {
    const char* cuerpo = cuerpoStr.c_str();
    if (cuerpoStr.length() > MAX_CUERPO_MD2GCODE) { servidorWeb.send(413, "application/json", "{\"error\":\"cuerpo demasiado grande: maximo 8192 bytes\"}"); return; }
    char dup[40];
    if (!jsonObjetoSinDuplicados(cuerpo, dup, sizeof dup)) {
      if (dup[0]) snprintf(err, sizeof err, "{\"error\":\"clave duplicada: %s\"}", dup);
      else copiarSeguro(err, sizeof err, "{\"error\":\"cuerpo json invalido\"}");
      servidorWeb.send(400, "application/json", err); return;
    }
    JsonDocument doc;
    DeserializationError e = deserializeJson(doc, cuerpo);
    if (e) { servidorWeb.send(400, "application/json", "{\"error\":\"cuerpo json invalido\"}"); return; }
    if (!doc.is<JsonObject>()) { servidorWeb.send(400, "application/json", "{\"error\":\"se esperaba un objeto json\"}"); return; }
    JsonObject obj = doc.as<JsonObject>();
    fallo = validarMdJson(obj, tmp);
  } else {
    fallo = validarMdForm(tmp);
  }
  if (fallo) {
    snprintf(err, sizeof err, "{\"error\":\"parametro invalido: %s\"}", fallo);
    servidorWeb.send(400, "application/json", err); return;
  }
  fallo = guardarMdParams(tmp);
  if (fallo) {
    snprintf(err, sizeof err, "{\"error\":\"no se pudo guardar en NVS: %s\"}", fallo);
    servidorWeb.send(500, "application/json", err); return;
  }
  mdParamsAplicar(tmp);
  responderMd2gcode();
}
void sondaPortal() {
  if (modoAP) { servidorWeb.sendHeader("Location", "http://192.168.4.1/", true); servidorWeb.send(302, "text/plain", ""); }
  else servidorWeb.send(204, "text/plain", "");
}
void configurarServidorWeb() {
  const char* hdrs[] = {"Origin", "Referer", "X-Api-Token", "Cookie", "Content-Length"};
  servidorWeb.collectHeaders(hdrs, 5);
  servidorWeb.on("/", HTTP_GET, paginaInicio);
  servidorWeb.on("/login", HTTP_GET, paginaLogin);
  servidorWeb.on("/login", HTTP_POST, procesarLogin);
  servidorWeb.on("/logout", HTTP_GET, procesarLogout);
  servidorWeb.on("/wifi", HTTP_GET, paginaWifi);
  servidorWeb.on("/guardar", HTTP_POST, guardarWifi);
  servidorWeb.on("/control", HTTP_POST, apiControl);
  servidorWeb.on("/api/status", HTTP_GET, apiStatus);
  servidorWeb.on("/api/status", HTTP_OPTIONS, responderOptions);
  servidorWeb.on("/api/control", HTTP_POST, apiControl);
  servidorWeb.on("/api/control", HTTP_OPTIONS, responderOptions);
  servidorWeb.on("/api/wifi", HTTP_POST, apiWifi);
  servidorWeb.on("/api/wifi", HTTP_OPTIONS, responderOptions);
  servidorWeb.on("/api/md2gcode", HTTP_GET, apiMd2gcodeGet);
  servidorWeb.on("/api/md2gcode", HTTP_POST, apiMd2gcodePost);
  servidorWeb.on("/api/md2gcode", HTTP_OPTIONS, responderOptions);
  servidorWeb.on("/generate_204", HTTP_GET, sondaPortal);
  servidorWeb.on("/hotspot-detect.html", HTTP_GET, sondaPortal);
  servidorWeb.on("/connecttest.txt", HTTP_GET, sondaPortal);
  servidorWeb.on("/ncsi.txt", HTTP_GET, sondaPortal);
  servidorWeb.on("/redirect", HTTP_GET, sondaPortal);
  servidorWeb.on("/favicon.ico", HTTP_GET, []() { servidorWeb.send(204, "text/plain", ""); });
  servidorWeb.onNotFound([]() {
    char uri[64]; copiarSeguro(uri, sizeof uri, servidorWeb.uri().c_str());
    if (strncmp(uri, "/api/", 5) == 0) { cors(); servidorWeb.send(404, "application/json", "{\"error\":\"no existe\"}"); return; }
    if (modoAP) { servidorWeb.sendHeader("Location", "http://192.168.4.1/", true); servidorWeb.send(302, "text/plain", ""); }
    else servidorWeb.send(404, "text/plain", "No existe. Prueba / o /api/status");
  });
  servidorWeb.begin();
}
void iniciarAP() {
  if (modoAP || hayTrabajo()) return;
  WiFi.mode(WIFI_AP_STA);
  int canal = WiFi.channel(); if (canal < 1 || canal > 13) canal = 1;
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  if (!WiFi.softAP("Plotter-ESP32", apClave, canal)) { Serial.println("ERROR: no se pudo iniciar el AP"); return; }
  dns.setTTL(60);
  if (!dns.start(53, "*", WiFi.softAPIP())) { Serial.println("ERROR: no se pudo iniciar el DNS cautivo"); return; }
  modoAP = true;
  Serial.println("AP activo: Plotter-ESP32 en 192.168.4.1 (clave impresa al arrancar por serie)");
}
void detenerAP() {
  if (!modoAP) return;
  dns.stop();
  WiFi.softAPdisconnect(true);
  modoAP = false;
}

// ---------- Publicacion ----------
// v2.6.3 (menor): _publicar() aborta ante cualquier rc != SUCCESS. Un
// microcorte al publicar tumba el trabajo; es intencionado (no hay
// reintento local y el ABORT best-effort lo manda el remitente).
// Documentado en correcciones-v2.6.4.md.
void publicarEstado(const char* msg, bool retenido) { if (mqtt.connected()) mqtt.publish(TOPICO_ESTADO, msg, retenido); }
void publicarAck(const char* msg) { if (mqtt.connected()) mqtt.publish(TOPICO_ACK, msg, false); }
void publicarAckSeq(const char* prefijo, const char* job, uint32_t seq) { char b[48]; snprintf(b, sizeof b, "%s:%s:%lu", prefijo, job ? job : "", (unsigned long)seq); publicarAck(b); }
void publicarAckError(const char* job, uint32_t seq, const char* motivo) { char b[160]; snprintf(b, sizeof b, "error:%s:%lu:%s", job ? job : "", (unsigned long)seq, motivo); publicarAck(b); }

// v2.6.2 (Claude 6): filtro de G-code normalizado y con lista blanca.
// Se normaliza cada línea (mayúsculas, sin espacios ni tabs) y se
// divide en palabras letra-número (G1, X5, M0). Solo se permiten:
// G0, G1, G2, G3, G4, G17, G20, G21, G90, G91, G94, M2, M30, M3, M5
// y las palabras F, S, X, Y, Z, I, J, K, P, R, N.
// Todo lo demás se rechaza. M0, M1, M2 y M30 en cualquier posición (M2
// /M30 solo si es la última línea efectiva). El remitente hace lo
// mismo en validar().
static bool letraGcodePermitida(char c) {
  return c == 'F' || c == 'S' || c == 'X' || c == 'Y' || c == 'Z' ||
         c == 'I' || c == 'J' || c == 'K' || c == 'P' || c == 'R' || c == 'N';
}
static bool comandoGcodePermitido(const char* tok) {
  static const char* OK[] = {
    "G0", "G1", "G2", "G3", "G4", "G17", "G20", "G21",
    "G90", "G91", "G94", "M2", "M30", "M3", "M5"
  };
  for (size_t i = 0; i < sizeof OK / sizeof OK[0]; i++) if (strcmp(tok, OK[i]) == 0) return true;
  return false;
}
// Normaliza: mayúsculas, sin espacios/tabs. Devuelve false si hay
// carácter no imprimible.
static bool normalizarGcode(char* dst, size_t n, const char* src) {
  size_t o = 0;
  for (size_t i = 0; src[i] && o + 1 < n; i++) {
    char c = src[i];
    if (c == ' ' || c == '\t') continue;
    if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7E) return false;
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    dst[o++] = c;
  }
  dst[o] = '\0';
  return true;
}
// v2.6.3 (G2): extrae el P de un G4 normalizado, en SEGUNDOS. Devuelve
// false si no hay G4 o no hay P. El P puede ser decimal ("P1.5").
static bool g4PDeLinea(const char* norm, double* pSeg) {
  if (pSeg) *pSeg = 0;
  // ¿Hay G4 (o G04)?
  bool hayG4 = false;
  size_t i = 0, n = strlen(norm);
  while (i < n) {
    if (norm[i] == 'G') {
      size_t j = i + 1;
      while (j < n && norm[j] == '0') j++;
      if (j < n && norm[j] == '4') { hayG4 = true; break; }
    }
    i++;
  }
  if (!hayG4) return false;
  // Buscar P<num>.
  i = 0;
  while (i < n) {
    if (norm[i] == 'P') {
      i++;
      const char* ini = norm + i;
      while (i < n && ((norm[i] >= '0' && norm[i] <= '9') || norm[i] == '.')) i++;
      if (i == (size_t)(ini - norm)) return false;
      char buf[24];
      size_t ln = (size_t)(norm + i - ini);
      if (ln >= sizeof buf) ln = sizeof buf - 1;
      memcpy(buf, ini, ln); buf[ln] = '\0';
      char* fin = nullptr;
      double v = strtod(buf, &fin);
      if (fin == buf) return false;
      if (pSeg) *pSeg = v;
      return true;
    }
    i++;
  }
  return false;
}
// v2.6.3 (G2): G4 con P > TIMEOUT_G4_MAX_S se considera prohibido; el
// remitente lo rechaza en validar() y el sketch en gcodeProhibido().
static bool g4DemasiadoLargo(const char* norm) {
  double p = 0;
  if (!g4PDeLinea(norm, &p)) return false;
  return p > (double)TIMEOUT_G4_MAX_S;
}
// v2.6.2: analiza la línea normalizada. Devuelve true si es permitida.
// Si es M2/M30, deja *esFin = true (el llamador decide si es la última
// línea efectiva).
static bool analizarGcodeNormalizado(const char* l, bool* esFin) {
  if (esFin) *esFin = false;
  if (l[0] == '\0') return true;
  size_t n = strlen(l);
  size_t i = 0;
  bool vistos = false;
  while (i < n) {
    // palabra: letra + dígitos (o decimales para F/S)
    char letra = l[i++];
    if (!((letra >= 'A' && letra <= 'Z') || letra == '$')) return false;
    if (letra == '$') {
      // $H es lento y permitido; otros $ no (el remitente los rechaza).
      if (i < n && l[i] == 'H') { i++; vistos = true; continue; }
      return false;
    }
    size_t iniNum = i;
    while (i < n && ((l[i] >= '0' && l[i] <= '9') || l[i] == '.' || l[i] == '-' || l[i] == '+')) i++;
    if (i == iniNum && letra != 'N') {
      // letra sin número (p. ej. "G") no permitida salvo N que es opcional
      return false;
    }
    // Comando: G o M
    if (letra == 'G' || letra == 'M') {
      char tok[8];
      size_t ln = i - iniNum;
      if (ln + 1 >= sizeof tok) return false;
      tok[0] = letra;
      memcpy(tok + 1, l + iniNum, ln);
      tok[ln + 1] = '\0';
      // Normalizar ceros iniciales: G04 -> G4, M03 -> M3
      char norm[8]; size_t no = 1; norm[0] = letra;
      size_t k = 1;
      while (k < ln && l[iniNum + k] == '0') k++;
      if (k == ln) { norm[no++] = '0'; }  // G0 / M0
      else { for (; k < ln; k++) norm[no++] = l[iniNum + k]; }
      norm[no] = '\0';
      if (strcmp(norm, "M0") == 0 || strcmp(norm, "M1") == 0) return false;
      if (strcmp(norm, "M2") == 0 || strcmp(norm, "M30") == 0) {
        if (esFin) *esFin = true;
      } else if (!comandoGcodePermitido(norm)) {
        return false;
      }
      vistos = true;
    } else {
      if (!letraGcodePermitida(letra)) return false;
      vistos = true;
    }
  }
  return vistos;
}
// v2.6.2 (Claude 6): gcodeProhibido usa el analizador normalizado.
// v2.6.3 (G2): además rechaza G4 P > TIMEOUT_G4_MAX_S.
// Devuelve true si la línea (ya limpia) NO es permitida.
static bool gcodeProhibido(const char* l) {
  char norm[MAX_LINEA_GRBL + 1];
  if (!normalizarGcode(norm, sizeof norm, l)) return true;
  bool esFin = false;
  if (!analizarGcodeNormalizado(norm, &esFin)) return true;
  if (g4DemasiadoLargo(norm)) return true;
  return false;
}
bool limpiarGcode(char* dst, size_t n, const char* src) {
  size_t o = 0;
  bool enParentesis = false;
  for (size_t i = 0; src[i] && o + 1 < n; i++) {
    char c = src[i];
    if (c == ';' && !enParentesis) break;
    if (c == '(') { enParentesis = true; continue; }
    if (c == ')') { enParentesis = false; continue; }
    if (enParentesis) continue;
    if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7E) return false;
    dst[o++] = c;
  }
  dst[o] = '\0';
  while (o && (dst[o - 1] == ' ' || dst[o - 1] == '\t')) dst[--o] = '\0';
  size_t s = 0;
  while (dst[s] == ' ' || dst[s] == '\t') s++;
  if (s) memmove(dst, dst + s, strlen(dst + s) + 1);
  return true;
}
static bool tokenIgual(const char* l, const char* tok) {
  size_t n = strlen(tok);
  return strncmp(l, tok, n) == 0 && (l[n] == '\0' || l[n] == ' ' || l[n] == '\t');
}
// v2.6.2 (Claude 7, DeepSeek A4, Gemini 8): esComandoLento reconoce G4
// y $H por palabra, sin importar espacios ni mayúsculas. G4P5 también.
// v2.6.3 (G2): devuelve el timeout en ms calculado como
// P*1000 + 10 s, con P en SEGUNDOS (GRBL 1.1). P saturado a
// TIMEOUT_G4_MAX_S. Decimales aceptados (G4 P1.5). Sin P, no es lento: usa TIMEOUT_OK_MS (60 s).
static bool esComandoLento(const char* l, unsigned long* timeoutMs) {
  if (timeoutMs) *timeoutMs = TIMEOUT_OK_MS;
  char norm[MAX_LINEA_GRBL + 1];
  if (!normalizarGcode(norm, sizeof norm, l)) return false;
  if (strncmp(norm, "$H", 2) == 0) { if (timeoutMs) *timeoutMs = TIMEOUT_LENTO_MS; return true; }
  // G4 puede aparecer después de otros comandos modales en la misma
  // línea (por ejemplo G90G4P55); reutilizar el escáner de toda la línea.
  double p = 0;
  bool hayG4 = g4PDeLinea(norm, &p);
  if (hayG4) {
    if (timeoutMs) {
      if (p < 0) p = 0;
      if (p > (double)TIMEOUT_G4_MAX_S) p = (double)TIMEOUT_G4_MAX_S;
      double ms = p * 1000.0 + (double)TIMEOUT_G4_MARGEN_MS;
      if (ms > (double)(TIMEOUT_G4_MAX_MS + TIMEOUT_G4_MARGEN_MS))
        ms = (double)(TIMEOUT_G4_MAX_MS + TIMEOUT_G4_MARGEN_MS);
      *timeoutMs = (unsigned long)(ms + 0.5);
    }
    return true;
  }
  return false;
}
bool esFinPrograma(const char* l) {
  char norm[MAX_LINEA_GRBL + 1];
  if (!normalizarGcode(norm, sizeof norm, l)) return false;
  return strncmp(norm, "M2", 2) == 0 || strncmp(norm, "M30", 3) == 0;
}

// v2.6.2 (DeepSeek A1, Gemini 7): publica "listo" retenido; si GRBL no
// está listo, marca listoPendiente para publicarlo al recuperarse.
// v2.6.3 (menor): resolverListoPendiente() también se llama en la parte
// ociosa de loop(), no solo al conectar/inicializar/banner.
static void publicarListoSiProcede() {
  if (!mqtt.connected()) return;
  if (grblListo && !hayTrabajo()) { publicarEstado("listo", true); listoPendiente = false; }
  else listoPendiente = true;
}
// v2.6.2: al volver GRBL a listo, si hay listoPendiente, publicar.
static void resolverListoPendiente() {
  if (listoPendiente && grblListo && mqtt.connected() && !hayTrabajo()) {
    publicarEstado("listo", true);
    listoPendiente = false;
  }
}

void publicarFinUnaVez() {
  if (finPublicado) return;
  if (ultimoSeqOk != totalEsperado) { abortarTrabajo("fin-incompleto"); return; }
  finPublicado = true;
  char b[64]; snprintf(b, sizeof b, "fin:%s:%lu", trabajoId, (unsigned long)ultimoSeqOk); publicarAck(b);
  copiarSeguro(ultimoFinJob, sizeof ultimoFinJob, trabajoId);
  ultimoFinSeq = ultimoSeqOk;
  ultimoFinValido = true;
  trabajoActivo = false; finRecibido = false;
  // v2.6.2 (Claude 15): limpiar trabajoId tras el fin. Es seguro porque
  // responderPregunta() usa ultimoFinJob.
  trabajoId[0] = '\0';
  // v2.6.2 (DeepSeek A1): listoPendiente si no se puede publicar ahora.
  publicarListoSiProcede();
}
void responderPregunta(uint32_t seq) {
  if (trabajoActivo) { publicarAckSeq("ultimo-ok", trabajoId, ultimoSeqOk); return; }
  if (ultimoFinValido && seq <= ultimoFinSeq) {
    char b[64]; snprintf(b, sizeof b, "fin:%s:%lu", ultimoFinJob, (unsigned long)ultimoFinSeq); publicarAck(b);
    return;
  }
  publicarAckError("", seq, "sin-trabajo-activo");
}
// v2.6.3 (G5): si el motivo es un ALARM real, NO se hace reinicio
// automático; se deja alarmPendienteOperador y necesitaReinicioGrbl a
// true, y el bucle de reintento no llama a inicializarGrbl() hasta que
// el operador haga reset desde el panel o $X manual. Para el resto de
// motivos se conserva el comportamiento v2.6.2 (reintento a 2,5 s).
void abortarTrabajo(const char* motivo) {
  fijarError(motivo);
  // v2.6.2 (DeepSeek b2): sin delay(50). Enviar '!' y 0x18 seguidos;
  // GRBL los procesa igual.
  if (trabajoActivo || esperandoOk) { Serial2.write('!'); Serial2.write((uint8_t)0x18); }
  colaCabeza = colaCola = colaN = 0;
  esperandoOk = false; esperandoIdle = false;
  pausaUsuario = false;
  // v2.6.5 (D1): un trabajo abortado no deja pausa de red pendiente; así
  // la reconexión no envía '~' a un GRBL recién reseteado.
  redEnPausa = false; redCaidaDesde = 0;
  trabajoActivo = false; finRecibido = false; finPublicado = false;
  grblListo = false;
  necesitaReinicioGrbl = true; reinicioGrblDesde = millis();
  bool esAlarm = (strncmp(motivo, "ALARM", 5) == 0);
  if (esAlarm) {
    // v2.6.3 (G5): ALARM real. No reinicio automático. El operador
    // debe hacer reset desde el panel o $X manual. Se mantiene el
    // estado de "necesita reinicio" pero el bucle no desbloquea.
    alarmPendienteOperador = true;
    persistirAlarma();
    reinicioGrblMs = REINTENTO_GRBL_MS;  // no se usa mientras alarmPendienteOperador
  } else {
    // v2.6.2 (Claude 3): tras abort ordinario, reintento a 2–3 s.
    // v2.6.5 (D2): solo el Reset del operador limpia una ALARM pendiente;
    // los demás motivos de abort no la tocan.
    if (strcmp(motivo, "reset-web") == 0) { alarmPendienteOperador = false; persistirAlarma(); }
    reinicioGrblMs = REINTENTO_GRBL_ABORT_MS;
  }
  if (trabajoId[0]) { char b[96]; snprintf(b, sizeof b, "abortado:%s:%s", trabajoId, motivo); publicarAck(b); }
  // v2.6.2 (Gemini 6): limpiar el fin recordado al abortar.
  ultimoFinValido = false; ultimoFinSeq = 0; ultimoFinJob[0] = '\0';
  trabajoId[0] = '\0'; totalEsperado = 0; siguienteSeq = 1; ultimoSeqOk = 0;
}
// v2.6.4: el operador desbloquea un ALARM real con reset desde el
// panel o $X manual. Ambos caminos pasan por aquí: se limpia la marca
// y se deja que inicializarGrbl() (con $X) vuelva a poner GRBL listo.
void desbloquearAlarmOperador() {
  alarmPendienteOperador = false;
  persistirAlarma();
  // El primer Reset programa la recuperación en 2,5 s. Pulsaciones
  // repetidas no reinician el contador ni aplazan el desbloqueo.
  if (!necesitaReinicioGrbl || reinicioGrblMs != REINTENTO_GRBL_ABORT_MS) {
    necesitaReinicioGrbl = true;
    reinicioGrblDesde = millis();
    reinicioGrblMs = REINTENTO_GRBL_ABORT_MS;
  }
}
// ---------- jobValido / parsearUint32 ----------
static bool jobValido(const char* job) {
  if (!job) return false;
  size_t n = strlen(job);
  if (n < 1 || n > 16) return false;
  for (size_t i = 0; i < n; i++) {
    char c = job[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
  }
  return true;
}
static bool parsearUint32(const char* s, uint32_t* out) {
  if (!s || !*s) return false;
  for (const char* p = s; *p; p++) if (*p < '0' || *p > '9') return false;
  errno = 0;
  unsigned long v = strtoul(s, nullptr, 10);
  if (errno == ERANGE || v > 0xFFFFFFFFUL) return false;
  *out = (uint32_t)v;
  return true;
}

// ---------- Callback MQTT: SOLO encolar ----------
// v2.6.3 (G3, lado sketch): el remitente puede reenviar LINE|seq|g
// cuando un PREGUNTA devuelve ultimo-ok == seq-1 (LINE perdida). El
// descarte de duplicada de abajo (esperandoOk && s == seqEnCurso) hace
// seguro ese reenvío: si el puente ya tiene la LINE en curso, la
// duplicada se descarta; si no la recibió, la encola. Documentado en
// correcciones-v2.6.4.md.
void alRecibir(char* topic, byte* payload, unsigned int length) {
  if (length >= 128) { mensajesLargosDescartados++; return; }
  char msg[128];
  memcpy(msg, payload, length);
  msg[length] = '\0';
  if (strcmp(topic, TOPICO_CONTROL) == 0) {
    ItemCola it; it.tipo = M_ABORT; it.seq = 0; it.texto[0] = '\0'; it.job[0] = '\0';
    if (strcmp(msg, "reset") == 0) { it.tipo = M_RESET; }
    else if (strcmp(msg, "pausa") == 0) { it.tipo = M_PAUSA; }
    else if (strcmp(msg, "reanudar") == 0) { it.tipo = M_REANUDAR; }
    else return;
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
    return;
  }
  if (strcmp(topic, TOPICO_GCODE) != 0) return;
  char* sep1 = strchr(msg, '|'); if (!sep1) { mensajesInvalidosDescartados++; return; } *sep1 = '\0';
  ItemCola it; it.seq = 0; it.texto[0] = '\0'; it.job[0] = '\0';
  if (strcmp(msg, "START") == 0) {
    char* sep2 = strchr(sep1 + 1, '|'); if (!sep2) { mensajesInvalidosDescartados++; return; } *sep2 = '\0';
    if (!jobValido(sep1 + 1)) { mensajesInvalidosDescartados++; return; }
    uint32_t total;
    if (!parsearUint32(sep2 + 1, &total)) { mensajesInvalidosDescartados++; return; }
    it.tipo = M_START; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    it.seq = total;
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "LINE") == 0) {
    char* sep2 = strchr(sep1 + 1, '|'); if (!sep2) { mensajesInvalidosDescartados++; return; } *sep2 = '\0';
    uint32_t s;
    if (!parsearUint32(sep1 + 1, &s) || s == 0) { mensajesInvalidosDescartados++; return; }
    if (strlen(sep2 + 1) >= sizeof it.texto) { colaLlenaPendiente = true; colaLlenaSeq = s; return; }
    // v2.6.2 (Claude 1, Gemini 3): LINE duplicada mientras se espera su
    // ok: descartar sin encolar. El ok real llegará de GRBL. v2.6.3
    // (G3): esto es lo que hace seguro el reenvío de LINE perdida del
    // remitente.
    if (esperandoOk && s == seqEnCurso) return;
    it.tipo = M_LINE; it.seq = s; copiarSeguro(it.texto, sizeof it.texto, sep2 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = s; }
  } else if (strcmp(msg, "END") == 0) {
    it.tipo = M_END; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "ABORT") == 0) {
    if (!jobValido(sep1 + 1)) { mensajesInvalidosDescartados++; return; }
    it.tipo = M_ABORT; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "PREGUNTA") == 0) {
    uint32_t s;
    if (!parsearUint32(sep1 + 1, &s) || s == 0) { mensajesInvalidosDescartados++; return; }
    it.tipo = M_PREGUNTA; it.seq = s;
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = it.seq; }
  }
}

// ---------- GRBL: lectura por lineas ----------
void procesarLineaGrbl(const char* linea) {
  if (strncmp(linea, "Grbl", 4) == 0) {
    if (trabajoActivo) abortarTrabajo("grbl-reiniciado");
    else {
      // v2.6.2 (Claude 3): si necesitaReinicioGrbl está activo, no
      // marcar listo ni publicar "listo". Lo hará inicializarGrbl().
      if (necesitaReinicioGrbl) return;
      grblListo = true; copiarSeguro(grblEstado, sizeof grblEstado, "grbl");
      resolverListoPendiente();
      if (mqtt.connected() && !trabajoActivo) publicarEstado("listo", true);
    }
    return;
  }
  if (strncmp(linea, "ALARM:", 6) == 0) {
    copiarSeguro(grblEstado, sizeof grblEstado, linea); fijarError(linea);
    // Un ALARM exige acción explícita del operador. Tras abortar un
    // movimiento con '!' y Ctrl-X, GRBL 1.1 puede reportar ALARM:3;
    // el puente también lo trata como ALARM real. Confirmar este caso
    // en hardware durante la prueba supervisada sin pluma.
    alarmPendienteOperador = true;
    persistirAlarma();
    grblListo = false;
    necesitaReinicioGrbl = true;
    reinicioGrblDesde = millis();
    reinicioGrblMs = REINTENTO_GRBL_MS;
    if (trabajoActivo) abortarTrabajo(linea);
    // Sobrescribe el último "listo" retenido para que los suscriptores
    // tardíos no reciban un estado obsoleto.
    publicarEstado("no-listo", true);
    publicarEstado(linea);
    return;
  }
  if (linea[0] == '<') {
    size_t i = 1, o = 0;
    while (linea[i] && linea[i] != '|' && linea[i] != '>' && o + 1 < sizeof grblEstado) grblEstado[o++] = linea[i++];
    grblEstado[o] = '\0';
    if (esperandoIdle && strcmp(grblEstado, "Idle") == 0) { esperandoIdle = false; publicarFinUnaVez(); }
    return;
  }
  if (!esperandoOk) return;
  if (strcmp(linea, "ok") == 0) {
    esperandoOk = false; ultimoSeqOk = seqEnCurso;
    publicarAckSeq("ok", trabajoId, seqEnCurso);
  } else if (strncmp(linea, "error:", 6) == 0) {
    esperandoOk = false; publicarAckError(trabajoId, seqEnCurso, linea); abortarTrabajo(linea);
  }
}
void leerGrbl() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n') {
      grblRx[grblRxLen] = '\0';
      if (grblRxLen && grblRx[grblRxLen - 1] == '\r') grblRx[--grblRxLen] = '\0';
      if (grblRxLen) procesarLineaGrbl(grblRx);
      grblRxLen = 0;
    } else if (c != '\r' && grblRxLen + 1 < sizeof grblRx) grblRx[grblRxLen++] = c;
  }
}

bool esperarLineaSetup(unsigned long timeoutMs, bool soloOk) {
  unsigned long ini = millis();
  char linea[128];
  uint8_t n = 0;
  while (millis() - ini < timeoutMs) {
    while (Serial2.available()) {
      char c = (char)Serial2.read();
      if (c == '\n') {
        linea[n] = '\0';
        if (n && linea[n - 1] == '\r') linea[--n] = '\0';
        n = 0;
        if (strncmp(linea, "Grbl", 4) == 0) { grblListo = true; if (!soloOk) return true; }
        else if (soloOk && strcmp(linea, "ok") == 0) return true;
        else if (strncmp(linea, "ALARM:", 6) == 0) {
          // v2.6.5 (D2): una ALARM durante la inicialización no se da por
          // buena: se guarda y no se sigue hacia $X.
          grblListo = false;
          copiarSeguro(grblEstado, sizeof grblEstado, linea); fijarError(linea);
          alarmPendienteOperador = true;
          persistirAlarma();
          return false;
        }
        else if (strncmp(linea, "error:", 6) == 0) return false;
      } else if (c != '\r' && n + 1 < sizeof linea) linea[n++] = c;
    }
    servidorWeb.handleClient();
    if (modoAP) dns.processNextRequest();
    yield();
    delay(5);
  }
  return false;
}
// v2.6.3 (G5): inicializarGrbl() sigue mandando $X cuando
// USAR_HOMING=false, pero el bucle de reintento (loop) NO lo llama si
// alarmPendienteOperador está activo. El operador desbloquea con reset
// desde el panel o $X manual, que llama a desbloquearAlarmOperador() y
// permite que el bucle vuelva a inicializarGrbl().
bool inicializarGrbl() {
  // v2.6.5 (D2): con ALARM pendiente no se envía nada a GRBL.
  if (alarmPendienteOperador) { grblListo = false; return false; }
  while (Serial2.available()) Serial2.read();
  Serial2.write((uint8_t)0x18);
  if (!esperarLineaSetup(TIMEOUT_SALUDO_MS, false)) return false;
  if (USAR_HOMING) {
    Serial2.println("$H");
    if (!esperarLineaSetup(TIMEOUT_LENTO_MS, true)) return false;
  } else {
    Serial2.println("$X");
    if (!esperarLineaSetup(5000, true)) return false;
  }
  Serial2.println("G21 G90");
  if (!esperarLineaSetup(5000, true)) return false;
  grblListo = true; copiarSeguro(grblEstado, sizeof grblEstado, "Idle");
  resolverListoPendiente();
  return true;
}
bool conectarMqttUnaVez() {
  char id[48];
  snprintf(id, sizeof id, "esp32-plotter-%012llX", (unsigned long long)(ESP.getEfuseMac() & 0xFFFFFFFFFFFFULL));
  // v2.6.2 (Claude 4, Gemini 1-2, ChatGPT 1): si el broker es público
  // y no está permitido, no conectar. v2.6.3 (menor): se documenta que
  // el filtro solo bloquea test.mosquitto.org; la defensa real es la
  // ACL del broker privado (no se amplía la lista negra, sería
  // interminable y daría falsa seguridad).
  if (!MQTT_BROKER || MQTT_BROKER[0] == '\\0') {
    fijarError("broker-no-configurado");
    return false;
  }
  if (strcmp(MQTT_BROKER, "test.mosquitto.org") == 0 && !MQTT_PERMITIR_BROKER_PUBLICO) {
    fijarError("broker-publico-no-permitido");
    return false;
  }
  // v2.6.3 (menor): con TLS y sin CA, negarse a conectar. Nunca
  // setInsecure; no se depende del core para el fallo.
#if USAR_MQTT_TLS
  if (MQTT_CA_PEM[0] == '\0') {
    fijarError("tls-sin-ca");
    return false;
  }
#endif
  bool ok = MQTT_USUARIO[0]
    ? mqtt.connect(id, MQTT_USUARIO, MQTT_CLAVE, TOPICO_ESTADO, 1, true, "desconectado", true)
    : mqtt.connect(id, TOPICO_ESTADO, 1, true, "desconectado");
  if (!ok) return false;
  mqtt.subscribe(TOPICO_GCODE, 1);
  mqtt.subscribe(TOPICO_CONTROL, 1);
  publicarEstado("conectado", true);
  if (grblListo && !trabajoActivo) publicarEstado("listo", true);
  else if (listoPendiente && grblListo) resolverListoPendiente();
  backoffMqttMs = REINTENTO_MS;
  return true;
}
void setup() {
  Serial.begin(115200);
  Serial2.begin(GRBL_BAUD, SERIAL_8N1, RXD2, TXD2);
  delay(1500);
  Serial.println();
  Serial.println("ESP32-plotter v2.6.5 — escribe 'ayuda' para ver los comandos.");
  cargarWifiGuardado();
  cargarAlarmaPendiente();  // v2.6.5 (D2): antes de tocar GRBL
  if (alarmPendienteOperador) {
    copiarSeguro(grblEstado, sizeof grblEstado, "ALARM guardada");
    fijarError("alarm-pendiente-operador");
  }
  configurarServidorWeb();
  WiFi.persistent(false);
  WiFi.setHostname("plotter-esp32");
  WiFi.setAutoReconnect(true);
  if (wifiSsid[0] == '\0') { iniciarAP(); sinWifiDesde = millis(); }
  // v2.6.5 (D2): procesar lo que GRBL haya enviado durante el arranque
  // antes de que inicializarGrbl() vacíe el buffer (puede traer ALARM).
  leerGrbl();
  grblListo = inicializarGrbl();
  necesitaReinicioGrbl = !grblListo;
  if (!grblListo) reinicioGrblDesde = millis();
  Serial.println(grblListo ? "GRBL listo"
    : alarmPendienteOperador ? "GRBL con ALARM pendiente: revisa la maquina y pulsa Reset en el panel"
    : "GRBL NO listo (se reintentara en loop)");
  if (wifiSsid[0]) WiFi.begin(wifiSsid, wifiPass);
#if USAR_MQTT_TLS
  // v2.6.2 (Claude 4, Gemini 2, ChatGPT 1): setCACert si hay CA
  // configurada; nunca setInsecure en ruta real. v2.6.3 (menor):
  // conectarMqttUnaVez() se niega a conectar si USAR_MQTT_TLS=1 y
  // MQTT_CA_PEM está vacío (fijarError("tls-sin-ca")).
  if (MQTT_CA_PEM[0] != '\0') espClientTLS.setCACert(MQTT_CA_PEM);
#endif
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(alRecibir);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(3);
}
void loop() {
  procesarComandosSerie();
  servidorWeb.handleClient();
  if (modoAP) dns.processNextRequest();
  sondearEscaneo();
  leerGrbl();
  unsigned long ahora = millis();
  if (reinicioPendiente && ahora >= reinicioEn) {
    if (mqtt.connected()) mqtt.disconnect();
    delay(100);
    ESP.restart();
  }
  bool wifiOk = WiFi.status() == WL_CONNECTED;
  // v2.6.2 (ChatGPT 7): el reintento de GRBL corre aunque no haya WiFi
  // o MQTT. Si GRBL responde y MQTT está conectado, se publica listo.
  // v2.6.3 (G5): NO se reintenta si alarmPendienteOperador; un ALARM
  // real exige reset desde el panel o $X manual. El reintento de 30 s
  // sigue para crash/error real de GRBL, pero no para ALARM.
  if (necesitaReinicioGrbl && !alarmPendienteOperador
      && ahora - reinicioGrblDesde > reinicioGrblMs && !hayTrabajo()) {
    necesitaReinicioGrbl = false;
    if (inicializarGrbl()) {
      reinicioGrblMs = REINTENTO_GRBL_MS;
      if (mqtt.connected()) publicarEstado("listo", true);
    } else { necesitaReinicioGrbl = true; reinicioGrblDesde = ahora; }
  }
  if (wifiOk) {
    sinWifiDesde = 0;
    if (modoAP && !hayTrabajo()) detenerAP();
    if (!mdnsActivo && MDNS.begin("plotter-esp32")) { MDNS.addService("http", "tcp", 80); mdnsActivo = true; }
  } else {
    if (mdnsActivo) { MDNS.end(); mdnsActivo = false; }
    if (sinWifiDesde == 0) sinWifiDesde = ahora;
    if (!modoAP && !hayTrabajo() && ahora - sinWifiDesde > 30000) iniciarAP();
  }
  // v2.6.3 (menor): listoPendiente se resuelve también en la parte
  // ociosa de loop(), no solo al conectar/inicializar/banner. Así, si
  // al llegar <Idle> quedaba algo en la cola y el "listo" no se pudo
  // publicar, se publica en cuanto GRBL y MQTT estén listos y no haya
  // trabajo.
  if (listoPendiente && grblListo && mqtt.connected() && !hayTrabajo()) {
    resolverListoPendiente();
  }
  // Procesar controles ya encolados antes del retorno por falta de red.
  // El control HTTP, además, se ejecuta directamente en apiControl().
  // v2.6.2 (Claude 2, DeepSeek A2, ChatGPT 8): atender mensajes de
  // control en cualquier posición de la cola, no solo en la cabeza.
  // PAUSA/REANUDAR/RESET/PREGUNTA/ABORT se extraen y procesan fuera de
  // orden. ABORT se procesa aquí mismo con la comprobación de job.
  // v2.6.4: M_RESET MQTT llama a
  // desbloquearAlarmOperador(), que limpia alarmPendienteOperador y
  // permite que el bucle de reintento vuelva a inicializarGrbl().
  {
    static const uint8_t tiposControl[] = { M_ABORT, M_PAUSA, M_REANUDAR, M_RESET, M_PREGUNTA };
    ItemCola it;
    if (extraerDeColaPorTipo(tiposControl, sizeof tiposControl, it)) {
      if (it.tipo == M_PAUSA) { pausaUsuario = true; pausaDesde = ahora; Serial2.write('!'); }
      else if (it.tipo == M_REANUDAR) { pausaUsuario = false; pausaDesde = 0; if (!redEnPausa) Serial2.write('~'); }
      else if (it.tipo == M_RESET) {
        pausaUsuario = false; pausaDesde = 0;
        if (trabajoActivo) abortarTrabajo("reset-web");
        else {
          // Reset sin trabajo libera el bloqueo de ALARM y programa
          // la recuperación rápida, sin depender de MQTT.
          desbloquearAlarmOperador();
          Serial2.write((uint8_t)0x18);
          grblListo = false;
          necesitaReinicioGrbl = true;
          publicarEstado("reseteando");
        }
      } else if (it.tipo == M_ABORT) {
        if (trabajoActivo && (!it.job[0] || strcmp(trabajoId, it.job) == 0)) abortarTrabajo("abortado-por-remitente");
      } else if (it.tipo == M_PREGUNTA) {
        ultimaActividadRemitente = ahora;
        responderPregunta(it.seq);
      }
      return;
    }
  }
  bool mqttOk = wifiOk && mqtt.connected();
  if (!wifiOk || !mqttOk) {
    if (trabajoActivo && redCaidaDesde == 0) { redCaidaDesde = ahora; redEnPausa = true; Serial2.write('!'); }
    if (trabajoActivo && ahora - redCaidaDesde > GRACIA_RED_MS) {
      redCaidaDesde = 0; redEnPausa = false;
      abortarTrabajo(!wifiOk ? "sin-wifi" : "sin-mqtt");
    }
    if (redEnPausa) okDesde = ahora;
    leerGrbl();
    if (!wifiOk) {
      if (wifiSsid[0] && ahora - ultimoIntentoWifi > REINTENTO_MS) { ultimoIntentoWifi = ahora; if (!modoAP) WiFi.reconnect(); }
    } else if (ahora - ultimoIntentoMqtt > backoffMqttMs) {
      ultimoIntentoMqtt = ahora;
      if (!conectarMqttUnaVez() && backoffMqttMs < BACKOFF_MQTT_MAX_MS) backoffMqttMs *= 2;
    }
    delay(10);
    return;
  }
  // v2.6.5 (D1): solo aquí, con WiFi y MQTT activos, termina la pausa por
  // red. Si la reconexión llegó después de la gracia (connect() bloquea),
  // se aborta en vez de reanudar.
  if (redEnPausa) {
    if (trabajoActivo && ahora - redCaidaDesde > GRACIA_RED_MS) abortarTrabajo("sin-mqtt");
    else if (!pausaUsuario) Serial2.write('~');
  }
  redCaidaDesde = 0; redEnPausa = false;
  mqtt.loop();
  leerGrbl();
  if (colaLlenaPendiente) { colaLlenaPendiente = false; publicarAckError(trabajoId, colaLlenaSeq, "cola-llena"); }
  // v2.6.3 (G5): el reintento de GRBL no desbloquea un ALARM real. El
  // bloque de arriba ya cubre el caso sin red; este cubre el caso con
  // red. Si alarmPendienteOperador, no se llama a inicializarGrbl().
  if (necesitaReinicioGrbl && !alarmPendienteOperador
      && ahora - reinicioGrblDesde > reinicioGrblMs && !hayTrabajo()) {
    necesitaReinicioGrbl = false;
    if (inicializarGrbl()) { reinicioGrblMs = REINTENTO_GRBL_MS; publicarEstado("listo", true); }
    else { necesitaReinicioGrbl = true; reinicioGrblDesde = ahora; }
  }
  // v2.6.3 (G2): timeout de ok con margen; el remitente usa
  // OK_TIMEOUT_S = TIMEOUT_OK_MS + 5. okTimeoutMs ya viene calculado
  // por esComandoLento() con P*1000+10 s para G4 (P en segundos). Un
  // G4 válido (P <= 60 s) no dispara este timeout ni el de silencio.
  if (esperandoOk && !redEnPausa && !pausaUsuario && ahora - okDesde > okTimeoutMs) {
    esperandoOk = false;
    publicarAckError(trabajoId, seqEnCurso, "sin-respuesta-grbl");
    abortarTrabajo("sin-respuesta-grbl");
    return;
  }
  // v2.6.2 (DeepSeek A3): el timeout de silencio no corre en pausa de
  // usuario. B2 añade el timeout absoluto de pausa. v2.6.3 (G2): el
  // timeout de silencio (150 s) cubre el G4 máximo permitido (60 s +
  // margen); un G4 válido no lo dispara.
  if (trabajoActivo && !finRecibido && !pausaUsuario && ahora - ultimaActividadRemitente > TIMEOUT_SILENCIO_REMITENTE_MS) {
    abortarTrabajo("remitente-silencio");
    return;
  }
  // v2.6.2 (DeepSeek B2) + v2.6.3 (menor): la pausa absoluta solo
  // aborta si hay trabajo. Sin trabajo, una pausa de usuario no debe
  // abortar ni reiniciar GRBL sin motivo. Condición con trabajoActivo.
  if (trabajoActivo && pausaUsuario && ahora - pausaDesde > TIMEOUT_PAUSA_ABSOLUTO_MS) {
    abortarTrabajo("pausa-sin-remitente");
    return;
  }
  if (redEnPausa || pausaUsuario) okDesde = ahora;  if (!esperandoOk && colaN) {
    ItemCola it;
    desencolar(it);
    if (it.tipo == M_START || it.tipo == M_LINE || it.tipo == M_END || it.tipo == M_PREGUNTA) ultimaActividadRemitente = ahora;
    if (it.tipo == M_START) {
      if (trabajoActivo && strcmp(trabajoId, it.job) == 0) {
        char b[96]; snprintf(b, sizeof b, "inicio:%s", trabajoId); publicarAck(b);
      } else if (trabajoActivo) publicarAckError(it.job, 0, "trabajo-ocupado");
      else if (!grblListo) publicarAckError(it.job, 0, "grbl-no-listo");
      else if (it.seq == 0) publicarAckError(it.job, 0, "total-invalido");
      else {
        copiarSeguro(trabajoId, sizeof trabajoId, it.job);
        totalEsperado = it.seq; siguienteSeq = 1; ultimoSeqOk = 0; finPublicado = false;
        trabajoActivo = true; finRecibido = false; pausaUsuario = false; pausaDesde = 0;
        ultimoFinValido = false;
        char b[96]; snprintf(b, sizeof b, "inicio:%s", trabajoId); publicarAck(b);
      }
    } else if (it.tipo == M_LINE) {
      if (!trabajoActivo) publicarAckError(trabajoId, it.seq, "sin-trabajo-activo");
      else if (it.seq < siguienteSeq) publicarAckSeq("ok", trabajoId, it.seq);
      else if (it.seq != siguienteSeq) abortarTrabajo("salto-de-secuencia");
      else {
        char limpio[MAX_LINEA_GRBL + 1];
        if (strlen(it.texto) > MAX_LINEA_GRBL || !limpiarGcode(limpio, sizeof limpio, it.texto)) {
          abortarTrabajo("linea-invalida-o-larga");
        } else if (limpio[0] == '\0') {
          ultimoSeqOk = it.seq;
          publicarAckSeq("ok", trabajoId, it.seq);
          siguienteSeq++;
        } else if (gcodeProhibido(limpio)) {
          // v2.6.3 (G2): gcodeProhibido rechaza además G4 P > 60 s.
          abortarTrabajo("comando-no-permitido");
        } else {
          // v2.6.2 (Claude 6): enviar la línea ya normalizada a GRBL.
          char norm[MAX_LINEA_GRBL + 1];
          normalizarGcode(norm, sizeof norm, limpio);
          Serial2.println(norm);
          seqEnCurso = it.seq;
          esperandoOk = true; okDesde = ahora;
          // v2.6.3 (G2): esComandoLento devuelve P*1000+10 s (P en
          // segundos) para G4 válidos (P <= 60 s); $H usa
          // TIMEOUT_LENTO_MS; el resto, TIMEOUT_OK_MS.
          unsigned long t = TIMEOUT_OK_MS;
          esComandoLento(norm, &t);
          okTimeoutMs = t;
          siguienteSeq++;
        }
      }
    } else if (it.tipo == M_END) {
      if (trabajoActivo && strcmp(trabajoId, it.job) == 0) {
        // v2.6.3 (menor): el sketch impone que M2/M30 sea el último
        // comando de la última línea efectiva, no solo el remitente.
        // Si la última LINE enviada no terminó en M2/M30, END sigue
        // aceptándose (el remitente lo garantiza), pero se deja un
        // error explícito si el END llega con total esperado aún
        // incompleto (fin-incompleto). Además, si la última línea
        // efectiva fue M2/M30, ya se envió; no hay nada extra que
        // hacer aquí salvo la espera de Idle.
        if (ultimoSeqOk == totalEsperado) finRecibido = true;
        else abortarTrabajo("fin-incompleto");
      }
    } else if (it.tipo == M_ABORT) {
      if (trabajoActivo && (!it.job[0] || strcmp(trabajoId, it.job) == 0)) abortarTrabajo("abortado-por-remitente");
    } else if (it.tipo == M_RESET) {
      if (trabajoActivo) abortarTrabajo("reset-web");
      else {
        // Reset sin trabajo libera el bloqueo de ALARM y programa
        // la recuperación rápida.
        desbloquearAlarmOperador();
        Serial2.write((uint8_t)0x18);
        grblListo = false;
        necesitaReinicioGrbl = true;
        publicarEstado("reseteando");
      }
    } else if (it.tipo == M_PREGUNTA) {
      responderPregunta(it.seq);
    }
    return;
  }
  // v2.6.2 (DeepSeek M1): la espera de Idle separa preguntar y
  // comprobar timeout en dos if independientes (antes un else if
  // saltaba el timeout un ciclo).
  if (trabajoActivo && finRecibido && colaN == 0 && !esperandoOk) {
    if (!esperandoIdle) { esperandoIdle = true; idleDesde = ahora; idleUltimaPregunta = 0; }
    if (pausaUsuario) idleDesde = ahora;
    if (ahora - idleUltimaPregunta >= 1000) { idleUltimaPregunta = ahora; Serial2.write('?'); }
    if (ahora - idleDesde > TIMEOUT_IDLE_MS) {
      esperandoIdle = false;
      abortarTrabajo("sin-idle");
    }
  }
}
// FIN DE ARCHIVO COMPLETO
