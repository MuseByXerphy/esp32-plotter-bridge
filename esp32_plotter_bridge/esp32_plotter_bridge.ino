// esp32_plotter_bridge.ino — v2.4 FINAL
// Puente ESP32 -> Arduino UNO con GRBL 1.1. Protocolo MQTT v2.
// Version definitiva armada por Muse fusionando las tres revisiones de la
// v2.3 (Claude, DeepSeek y Gemini, las tres dijeron NO APTO) y verificada
// por Muse: compila limpio con arduino-cli (ver README). REVISION DE
// CODIGO, no probada en hardware real.
//
// Cambios frente a la v2.3 (resumen; el detalle esta en el README):
// - Panel con token por dispositivo (X-Api-Token), generado en el primer
//   arranque, guardado en Preferences e impreso UNA vez por el monitor
//   serie; sin el no se puede usar /api/* ni cambiar el WiFi. La clave del
//   AP tambien es aleatoria por dispositivo y se imprime al arrancar.
// - Sin String en paginas ni JSON; escaneo WiFi asincrono con cache;
//   ningun handler bloquea el loop; el reinicio se programa en loop().
// - Nunca se cambia WiFi.mode() en caliente: el AP se apaga solo con
//   softAPdisconnect(); el AP usa el canal de la STA para no dejarla
//   sin conexion. Portal cautivo con endpoints de deteccion.
// - guardarWifi/apiWifi/borrar/wifipor serie rechazan el cambio con
//   trabajo en curso (409). Un microcorte de WiFi/MQTT ya no aborta de
//   inmediato: 15 s de gracia con feed hold ('!') y reanudacion ('~').
// - Pausa/reanudar/reset del panel y de MQTT se encolan y se procesan en
//   orden, tambien mientras se espera un ok (antes una pausa podia tardar
//   120 s en llegar durante un G4). Sin centinelas 0xFFFE/0xFFFF.
// - La cola valida longitudes ANTES de copiar (nada de strncpy que trunca
//   en silencio); cola llena y mensajes largos se reportan, no se pierden
//   en silencio. /api/status completo, con CORS, JSON escapado y campos
//   para agentes. '?' de Idle cada 1 s; fin solo tras <Idle> real.
// - limpiarGcode respeta ';' dentro de parentesis; una linea que queda
//   vacia tras limpiar se confirma sin enviarla a GRBL.
// - esperarLineaSetup tolera una ALARM en el saludo (la desbloquea $X
//   despues) y atiende el panel mientras espera.
// - M_START idempotente (reintento del mismo job) y valida total>0;
//   M_ABORT valida el job. abortarTrabajo resetea toda la secuencia.
//
// HARDWARE OBLIGATORIO (el sketch no lo puede corregir):
// - UNO TX (5 V) -> RX ESP32 (3,3 V, GPIO16): divisor 1k/2k o desplazador
//   de nivel. NUNCA 5 V directo a un GPIO de la ESP32. GND comun.
// - ESP32 TX (3,3 V) -> UNO RX: mismo desplazador bidireccional.
// - No alimentar la ESP32 desde el pin 3,3 V del UNO (picos WiFi ~250 mA).
// - GPIO16/17 son PSRAM en modulos ESP32-WROVER: verifica tu placa.
// - USAR_HOMING=false + $X deja las coordenadas sin referenciar.
// - SOLO PARA PRUEBAS: test.mosquitto.org:1883 sin auth ni TLS, topico
//   predecible. Para uso real, broker privado con usuario/clave y TLS.

#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

static const char* VERSION_FW = "2.4";
const char* MQTT_BROKER = "test.mosquitto.org";  // SOLO pruebas
const int   MQTT_PORT = 1883;
const char* MQTT_USUARIO = "";
const char* MQTT_CLAVE   = "";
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
#define TIMEOUT_OK_MS 30000UL
#define TIMEOUT_LENTO_MS 120000UL
#define TIMEOUT_SALUDO_MS 3000UL
#define TIMEOUT_IDLE_MS 120000UL
#define REINTENTO_MS 5000UL
#define REINTENTO_GRBL_MS 30000UL
#define GRACIA_RED_MS 15000UL
#define BACKOFF_MQTT_MAX_MS 60000UL
// Límite del cuerpo HTTP completo en POST /api/md2gcode (M2): 8192 B
// bastan para los 15 parámetros + texto de 1024 B UTF-8 con escapes
// JSON; por encima se responde 413 antes de procesarlo. (El WebServer
// ya recibió el cuerpo en RAM al responder, pero el límite evita
// parsear y guardar cuerpos desproporcionados.)
#define MAX_CUERPO_MD2GCODE 8192

WiFiClient espClient;
PubSubClient mqtt(espClient);
void abortarTrabajo(const char* motivo);
void solicitarReinicio();

// Declaración adelantada: Arduino genera los prototipos de las
// funciones antes de la primera función, y validarMdJson() usa
// MdParams en su firma; el struct se define más abajo.
struct MdParams;

// ---------- Cola (el callback solo encola; loop() saca y envia) ----------
enum TipoMsg { M_START, M_LINE, M_END, M_ABORT, M_PREGUNTA, M_RESET, M_PAUSA, M_REANUDAR };
struct ItemCola { TipoMsg tipo; uint16_t seq; char texto[96]; char job[17]; };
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

// ---------- Estado del trabajo ----------
char trabajoId[17] = "";
uint16_t totalEsperado = 0, siguienteSeq = 1, ultimoSeqOk = 0;
bool trabajoActivo = false, finRecibido = false, finPublicado = false;
bool esperandoOk = false, esperandoIdle = false;
uint16_t seqEnCurso = 0;
unsigned long okDesde = 0, okTimeoutMs = TIMEOUT_OK_MS, idleDesde = 0, idleUltimaPregunta = 0;
bool grblListo = false;
char grblEstado[32] = "desconocido";
char ultimoError[64] = "";
unsigned long ultimoIntentoWifi = 0, ultimoIntentoMqtt = 0;
unsigned long backoffMqttMs = REINTENTO_MS;
bool necesitaReinicioGrbl = false;
unsigned long reinicioGrblDesde = 0;
bool redEnPausa = false;
unsigned long redCaidaDesde = 0;
char grblRx[128];
uint8_t grblRxLen = 0;
bool colaLlenaPendiente = false;
uint16_t colaLlenaSeq = 0;

// ---------- WiFi / credenciales ----------
Preferences prefs;
char wifiSsid[33] = "";
char wifiPass[64] = "";
char panelToken[33] = "";
char apClave[20] = "";

// ---------- Parametros md2gcode (panel /api/md2gcode, diseno §2.3) ----------
// El panel solo guarda parametros; el render Markdown -> G-code corre en
// la computadora (md2gcode_puente.py). mdJitterSeed -1 = null (aleatorio).
char mdFont[16] = "sans";
char mdOrient[16] = "portrait";
char mdTexto[1025] = "";          // 1024 bytes UTF-8 + NUL
float mdCapBody = 9.0, mdCapH1 = 9.0, mdCapH2 = 7.5, mdCapH3 = 6.0, mdCapList = 5.0;
float mdLineGap = 0.2, mdMergeGap = 1.0;
float mdMarginL = 0, mdMarginR = 0, mdMarginT = 0, mdMarginB = 0;
bool mdJitter = false;
long mdJitterSeed = -1;
char lineaSerie[96];
uint8_t lineaSerieLen = 0;
bool reinicioPendiente = false;
unsigned long reinicioEn = 0;

// El servidor web y el modo AP se declaran ANTES de las funciones que los
// usan: Arduino genera los prototipos antes de la primera funcion, y si un
// global se declara despues, el sketch no compila.
WebServer servidorWeb(80);
DNSServer dns;
bool modoAP = false;
unsigned long sinWifiDesde = 0;
bool mdnsActivo = false;

// ---------- Utilidades (sin String en rutas calientes) ----------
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
// Decodifica 4 dígitos hex a valor (0-0xFFFF) o -1 si no son hex.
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
// Escribe el code point Unicode cp como UTF-8 en dst (capacidad n);
// devuelve los bytes escritos o 0 si no cabe o cp no es válido.
static size_t utf8DeCodePoint(char* dst, size_t n, long cp) {
  if (cp < 0 || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return 0;
  if (cp < 0x80) { if (n < 1) return 0; dst[0] = (char)cp; return 1; }
  if (cp < 0x800) { if (n < 2) return 0; dst[0] = (char)(0xC0 | (cp >> 6)); dst[1] = (char)(0x80 | (cp & 0x3F)); return 2; }
  if (cp < 0x10000) { if (n < 3) return 0; dst[0] = (char)(0xE0 | (cp >> 12)); dst[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); dst[2] = (char)(0x80 | (cp & 0x3F)); return 3; }
  if (n < 4) return 0; dst[0] = (char)(0xF0 | (cp >> 18)); dst[1] = (char)(0x80 | ((cp >> 12) & 0x3F)); dst[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); dst[3] = (char)(0x80 | (cp & 0x3F)); return 4;
}
// Extrae el valor string JSON de "clave" desescapado de verdad
// (\" \\ \/ \b \f \n \r \t y \uXXXX con pares sustitutos).
// La versión v2.4 solo quitaba la barra: "\n" quedaba como 'n' y
// "\u00e9" como "u00e9", corrompiendo el texto en silencio. Si el
// escape es inválido o el valor no cabe en dst, devuelve false sin
// truncar en silencio. (md2gcode ya no usa campo()/valorJson: usa
// ArduinoJson, que desescapa solo; esto queda para /api/control y
// /api/wifi, que siguen aceptando JSON con campo().)
static bool valorJson(const char* cuerpo, const char* clave, char* dst, size_t n) {
  char pat[40]; snprintf(pat, sizeof pat, "\"%s\"", clave);
  const char* p = strstr(cuerpo ? cuerpo : "", pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ' || *p == '\t') p++; if (*p != '"') return false; p++;
  size_t o = 0;
  while (*p && *p != '"') {
    if (*p != '\\') { if (o + 1 >= n) return false; dst[o++] = *p++; continue; }
    p++;  // barra
    char e = *p; if (!e) return false;
    if (e == 'u') {
      if (!p[1] || !p[2] || !p[3] || !p[4]) return false;
      long cp = hex4Json(p + 1); if (cp < 0) return false; p += 5;
      if (cp >= 0xD800 && cp <= 0xDBFF) {  // sustituto alto: exige \uDC00-\uDFFF
        if (p[0] != '\\' || p[1] != 'u' || !p[2] || !p[3] || !p[4] || !p[5]) return false;
        long lo = hex4Json(p + 2); if (lo < 0xDC00 || lo > 0xDFFF) return false; p += 6;
        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
      } else if (cp >= 0xDC00 && cp <= 0xDFFF) return false;  // sustituto bajo solo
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
    // El String temporal de arg() muere al final de la sentencia: hay
    // que guardarlo en una variable para que c_str() siga siendo válido
    // al usarlo en valorJson() (core ESP32 3.3.13: arg() devuelve
    // String por valor, WebServer.h:257). Guardar el puntero del
    // temporal directamente es un puntero colgante (Claude §6 hall. 6).
    String cuerpoStr = servidorWeb.arg("plain");
    const char* cuerpo = cuerpoStr.c_str();
    if (cuerpo && cuerpo[0] == '{') return valorJson(cuerpo, nombre, dst, n);
  }
  return false;
}

// ---------- md2gcode: JSON con ArduinoJson (A1) ----------
// El parser artesanal (buscarClaveJson/valorJsonNum/jsonStrLen/
// campoPresente/esCuerpoJson/campoNum/campoBool) se sustituyó por
// ArduinoJson 7: el cuerpo se deserializa una vez, se comprueba que la
// raíz sea un objeto, el tipo de cada propiedad y que el documento se
// haya consumido íntegro y sin claves duplicadas (ArduinoJson no
// rechaza duplicados por defecto: gana la última, así que se comprueba
// explícito con jsonObjetoSinDuplicados()). La validación es todo o
// nada sobre temporales (MdParams) y solo entonces se guarda.
// El formulario (application/x-www-form-urlencoded) sigue existiendo
// con campoNumForm()/campoBoolForm().

// Valida UTF-8 estricto (N2/M1): secuencias bien formadas, sin
// sobre-largas, sin sustitutos UTF-16 codificados como UTF-8 ni
// code points > U+10FFFF. Además rechaza caracteres de control
// < 0x20 salvo \n, \r y \t (\r se acepta: el motor trata CRLF como
// salto de línea, y un texto pegado desde Windows llega con \r\n).
// Con ArduinoJson el texto ya viene decodificado, así que strlen()
// es la longitud real en bytes UTF-8 y jsonStrLen() (que contaba
// \uXXXX como 1 byte) ya no hace falta.
static bool textoUtf8Valido(const char* s) {
  const unsigned char* p = (const unsigned char*)s;
  while (*p) {
    unsigned char c = *p;
    if (c < 0x20 && c != '\n' && c != '\r' && c != '\t') return false;
    if (c < 0x80) { p++; continue; }
    long cp; int extra;
    if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; extra = 1; if (cp < 2) return false; }  // C0/C1: sobre-larga
    else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; extra = 2; }
    else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; extra = 3; if (cp > 4) return false; }  // F5-F7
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
// Salta un valor JSON cualquiera; nullptr si está malformado.
// Profundidad máxima 10: el cuerpo md2gcode es plano (15 escalares),
// así que un anidado mayor es inválido para este endpoint y sin el
// tope un cuerpo "[[[[..." recursaría hasta agotar la pila.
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
// Extrae una clave string JSON (con escapes decodificados a UTF-8) y
// deja *pp tras la comilla de cierre. false si malformada o no cabe.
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
// Comprueba que el cuerpo sea exactamente UN objeto JSON (nada tras la
// llave de cierre salvo espacios) y sin claves duplicadas en el nivel
// superior. Si hay duplicada, la escribe en claveDup (si cabe).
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
    if (nVistas < 32) copiarSeguro(vistas[nVistas++], sizeof vistas[0], clave);
    saltarEspJson(&p);
    if (*p != ':') return false;
    p = saltarValorJson(p + 1, 0); if (!p) return false;
    saltarEspJson(&p);
    if (*p == ',') { p++; continue; }
    if (*p == '}') { p++; saltarEspJson(&p); return *p == '\0'; }
    return false;
  }
}
// Parámetros md2gcode validados en temporales (todo o nada).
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
// true si el variant JSON es un número (entero o decimal). Los
// booleanos, null, strings, arrays y objetos no lo son. (No se usa
// is<int>/is<float>: el almacenamiento interno entero/flotante de
// ArduinoJson no es el contrato; basta excluir los demás tipos.)
static bool jsonEsNumero(JsonVariantConst v) {
  return !v.is<bool>() && !v.isNull() && !v.is<const char*>() && !v.is<JsonArray>() && !v.is<JsonObject>();
}
// Valida el objeto JSON sobre los temporales. Devuelve el nombre del
// campo que falla o nullptr si todo es válido. Campos ausentes = PATCH
// parcial (se dejan como están). Claves desconocidas se ignoran, como
// antes. Mismos rangos que el diseño §2.2, con isfinite para NaN/Inf.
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
// Lee un número de formulario (clave=9.0). false si no viene o no es número.
static bool campoNumForm(const char* nombre, double* out) {
  char buf[32];
  if (!campo(nombre, buf, sizeof buf)) return false;
  char* fin = nullptr;
  double v = strtod(buf, &fin);
  if (fin == buf || *fin != '\0') return false;
  *out = v; return true;
}
// Lee un booleano de formulario ("true"/"false").
static bool campoBoolForm(const char* nombre, bool* out) {
  char buf[8];
  if (!campo(nombre, buf, sizeof buf)) return false;
  if (strcmp(buf, "true") == 0) { *out = true; return true; }
  if (strcmp(buf, "false") == 0) { *out = false; return true; }
  return false;
}
// Valida el POST de formulario sobre los temporales. Mismo contrato
// que validarMdJson (mismos rangos, 400 con el campo que falla).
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
// Guarda los parámetros en NVS (M3/M10): comprueba el resultado de
// cada put y relee para verificar antes de confirmar. Devuelve el
// nombre del campo que falló o nullptr si todo quedó guardado.
// OJO: Preferences::putString devuelve strlen(valor) (core ESP32
// 3.3.13): para texto vacío devuelve 0 aun con éxito, así que ese
// caso no se trata como fallo; la relectura es la que lo confirma.
// Si un put falla a mitad, los anteriores ya quedaron confirmados en
// NVS (cada put hace commit) y la RAM no se toca: el GET seguirá
// mostrando los valores viejos hasta el siguiente POST válido.
static const char* guardarMdParams(const MdParams& p) {
  prefs.begin("plotter", false);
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
  prefs.end();
  if (fallo) return fallo;
  // Lectura de verificación: relee de NVS y compara valores
  // representativos (font, texto completo, una altura, jitter y seed)
  // antes de confirmar. Si algo no coincide, 500 con el campo.
  prefs.begin("plotter", true);
  char vFont[16], vTexto[1025];
  prefs.getString("mdfont", vFont, sizeof vFont);
  prefs.getString("mdtexto", vTexto, sizeof vTexto);
  float vCap = prefs.getFloat("mdcapb", -1.0f);
  bool vJit = prefs.getBool("mdjit", !p.jitter);
  long vSeed = prefs.getInt("mdseed", -2);
  prefs.end();
  if (strcmp(vFont, p.font) != 0) return "font";
  if (strcmp(vTexto, p.texto) != 0) return "texto";
  if (vCap != p.capBody) return "cap_body";
  if (vJit != p.jitter) return "jitter";
  if (vSeed != p.seed) return "jitter_seed";
  return nullptr;
}
static bool esFuenteMd(const char* f) {
  static const char* F[] = {"sans", "sans-medium", "script", "script-bold", "serif", "serif-italic", "gothic", "classic", "classic-bold", "mi-letra"};
  for (size_t i = 0; i < sizeof F / sizeof F[0]; i++) if (strcmp(f, F[i]) == 0) return true;
  return false;
}
// FNV-1a de 32 bits, para texto_sha (diseno §2.5).
static uint32_t fnv1a32(const char* s) {
  uint32_t h = 2166136261u;
  for (const unsigned char* p = (const unsigned char*)s; *p; p++) { h ^= *p; h *= 16777619u; }
  return h;
}
// Longitud que ocuparia src escapado a JSON (sin escribirlo).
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
// Formatea un numero como en el diseno (9.0, no 9): %g + ".0" si hace falta.
static void fmtNum(char* dst, size_t n, double v) {
  int l = snprintf(dst, n, "%g", v);
  if (l > 0 && strchr(dst, '.') == nullptr && strchr(dst, 'e') == nullptr && strchr(dst, 'E') == nullptr && (size_t)l + 2 < n) {
    dst[l++] = '.'; dst[l++] = '0'; dst[l] = '\0';
  }
}
void solicitarReinicio() {
  if (!reinicioPendiente) { reinicioPendiente = true; reinicioEn = millis() + 1200; }
}

// ---------- WiFi por monitor serie: MAQUINA DE ESTADOS, sin bloquear loop ----------
// El prompt anterior bloqueaba hasta 120 s; ahora cada caracter se procesa
// en loop() y hay un timeout total de 120 s. El SSID nuevo solo se guarda
// en RAM cuando la clave ya se leyo bien.
enum CfgWifi { CFG_NINGUNO, CFG_SSID, CFG_PASS };
CfgWifi cfgWifi = CFG_NINGUNO;
unsigned long cfgDesde = 0;
char cfgSsidTmp[33] = "";

// Devuelve v si es finito y está en [mn, mx]; si no, el defecto.
static float flotanteNvsSano(float v, float def, float mn, float mx) {
  return (isfinite(v) && v >= mn && v <= mx) ? v : def;
}

void cargarWifiGuardado() {
  prefs.begin("plotter", false);
  prefs.getString("ssid", wifiSsid, sizeof wifiSsid);
  prefs.getString("pass", wifiPass, sizeof wifiPass);
  prefs.getString("ptok", panelToken, sizeof panelToken);
  prefs.getString("apclave", apClave, sizeof apClave);
  // Parametros md2gcode (diseno §2.4): los defectos ya estan en los
  // globales; getString no toca el buffer si la clave no existe.
  prefs.getString("mdfont", mdFont, sizeof mdFont);
  prefs.getString("mdorient", mdOrient, sizeof mdOrient);
  prefs.getString("mdtexto", mdTexto, sizeof mdTexto);
  // Si la NVS está corrupta, un float puede leerse como NaN/Inf o
  // fuera de rango: se restaura el valor por defecto en vez de usarlo.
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
  if (!esFuenteMd(mdFont)) copiarSeguro(mdFont, sizeof mdFont, "sans");
  if (strcmp(mdOrient, "portrait") != 0 && strcmp(mdOrient, "landscape") != 0) copiarSeguro(mdOrient, sizeof mdOrient, "portrait");
  // La NVS puede traer un texto guardado por un firmware anterior a la
  // validación UTF-8 (v2.4 lo guardaba tal cual): si es inválido se
  // descarta en RAM para no devolverlo roto en el GET.
  if (!textoUtf8Valido(mdTexto)) mdTexto[0] = '\0';
  if (panelToken[0] == '\0') { generarHex(panelToken, 16); prefs.putString("ptok", panelToken); }
  if (apClave[0] == '\0') {
    char tmp[13]; generarHex(tmp, 6);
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
          prefs.begin("plotter", false); prefs.clear(); prefs.end();
          WiFi.disconnect(true, true);  // prefs.clear() solo no borra la credencial del NVS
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
  if (n == -2) return;  // aun escaneando
  escaneoEnCurso = false;
  if (n <= 0) { WiFi.scanDelete(); return; }
  numRedes = 0;
  for (int i = 0; i < n && numRedes < 16; i++) {
    copiarSeguro(redes[numRedes].ssid, sizeof redes[numRedes].ssid, WiFi.SSID(i).c_str());
    redes[numRedes].rssi = WiFi.RSSI(i); numRedes++;
  }
  redesEdad = millis(); WiFi.scanDelete();
}

// Token por dispositivo: cabecera X-Api-Token, ?token=, campo tok del
// formulario o cookie panel_token=. En modo AP tambien vale la clave del
// AP (quien entro a la red ya la conoce). La pagina principal en modo AP
// es abierta; todo POST y /api/* exigen token.
// Comparación en tiempo constante: recorre todos los bytes y acumula
// diferencias sin salir antes, para no filtrar por timing cuántos
// caracteres iniciales coinciden. La longitud distinta se rechaza
// (la longitud del token no es secreta: son siempre 32 hex).
static bool igualTiempoConstante(const char* a, const char* b) {
  if (!a || !b) return false;
  size_t na = strlen(a), nb = strlen(b);
  if (na != nb) return false;
  unsigned char diff = 0;
  for (size_t i = 0; i < na; i++) diff |= (unsigned char)(a[i] ^ b[i]);
  return diff == 0;
}
// Extrae el valor de la cookie panel_token= y lo compara en tiempo
// constante. La versión v2.4 usaba strstr(cookie, token): cualquier
// cookie que CONTUVIERA el token como subcadena pasaba.
static bool cookiePanelTokenValida(const char* cookie) {
  if (!cookie || !panelToken[0]) return false;
  const char* p = strstr(cookie, "panel_token=");
  if (!p) return false;
  p += 12;
  while (*p == ' ') p++;
  char v[40]; size_t o = 0;
  while (*p && *p != ';' && o + 1 < sizeof v) v[o++] = *p++;
  while (o && v[o - 1] == ' ') v[--o] = '\0';
  v[o] = '\0';
  return v[0] != '\0' && igualTiempoConstante(v, panelToken);
}
bool autorizadoWeb() {
  char t[40];
  copiarSeguro(t, sizeof t, servidorWeb.header("X-Api-Token").c_str());
  if (t[0] && panelToken[0] && igualTiempoConstante(t, panelToken)) return true;
  if (servidorWeb.hasArg("token")) { copiarSeguro(t, sizeof t, servidorWeb.arg("token").c_str()); if (t[0] && igualTiempoConstante(t, panelToken)) return true; }
  if (servidorWeb.hasArg("tok")) { copiarSeguro(t, sizeof t, servidorWeb.arg("tok").c_str()); if (t[0] && igualTiempoConstante(t, panelToken)) return true; }
  copiarSeguro(t, sizeof t, servidorWeb.header("Cookie").c_str());
  if (cookiePanelTokenValida(t)) return true;
  if (modoAP && apClave[0]) {
    copiarSeguro(t, sizeof t, servidorWeb.header("X-Api-Token").c_str());
    if (t[0] && igualTiempoConstante(t, apClave)) return true;
    if (servidorWeb.hasArg("token")) { copiarSeguro(t, sizeof t, servidorWeb.arg("token").c_str()); if (t[0] && igualTiempoConstante(t, apClave)) return true; }
    if (servidorWeb.hasArg("tok")) { copiarSeguro(t, sizeof t, servidorWeb.arg("tok").c_str()); if (t[0] && igualTiempoConstante(t, apClave)) return true; }
  }
  return false;
}
bool origenOk() {
  if (!servidorWeb.hasHeader("Origin")) return true;
  char o[128]; copiarSeguro(o, sizeof o, servidorWeb.header("Origin").c_str());
  char ip[24]; snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  return strstr(o, "plotter-esp32") != nullptr || strstr(o, "192.168.4.1") != nullptr || strstr(o, ip) != nullptr;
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
    "<p>Introduce el token del panel (se muestra por el monitor serie al arrancar, o escribe 'token'). En modo AP tambien vale la clave del AP.</p>"
    "<form method='GET' action='/'><input name='token' type='password' placeholder='Token del panel'><button type='submit'>Entrar</button></form></div></body></html>", ESTILO);
  servidorWeb.send(401, "text/html", paginaBuf);
}
void paginaInicio() {
  if (!modoAP && !autorizadoWeb()) { paginaLogin(); return; }
  char ssidE[80], trabajoE[40], ip[24];
  escaparHtml(ssidE, sizeof ssidE, wifiSsid[0] ? wifiSsid : "(sin configurar)");
  escaparHtml(trabajoE, sizeof trabajoE, trabajoActivo ? trabajoId : "ninguno");
  snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  int prog = totalEsperado ? (int)(100UL * ultimoSeqOk / totalEsperado) : 0;
  snprintf(paginaBuf, sizeof paginaBuf,
    "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Plotter ESP32</title>%s</head><body>"
    "<h1>Plotter ESP32</h1><div class='tarjeta'><h2>Estado</h2>"
    "<p>Modo: <b>%s</b></p><p>WiFi: <b>%s</b> - %s%s</p><p>MQTT: %s</p><p>GRBL: %s (%s)</p>"
    "<p>Trabajo: <b>%s</b> - %u/%u lineas (%d%%), en cola: %u</p>"
    "<p><small>Heap libre: %u bytes</small></p></div>"
    "<div class='tarjeta'><h2>Control</h2><form method='POST' action='/control'>"
    "<input type='hidden' name='tok' value='%s'>"
    "<button name='accion' value='pausa'>Pausa</button><button name='accion' value='reanudar'>Reanudar</button><button name='accion' value='reset'>Reset GRBL</button></form></div>"
    "<div class='tarjeta'><h2>WiFi</h2><p><a href='/wifi'>Cambiar la red WiFi</a></p>"
    "<p><small>API JSON: <a href='/api/status'>/api/status</a> (GET, cabecera X-Api-Token). POST /api/control y POST /api/wifi aceptan formulario o JSON.</small></p></div></body></html>",
    ESTILO, modoAP ? "punto de acceso (portal cautivo)" : "red local",
    ssidE, WiFi.status() == WL_CONNECTED ? "conectado" : "sin conexion",
    WiFi.status() == WL_CONNECTED ? ip : "",
    mqtt.connected() ? "conectado" : "desconectado",
    grblListo ? "listo" : "no listo", grblEstado, trabajoE, ultimoSeqOk, totalEsperado, prog, colaN,
    ESP.getFreeHeap(), panelToken);
  servidorWeb.send(200, "text/html", paginaBuf);
}
void paginaWifi() {
  if (!autorizadoWeb()) { paginaLogin(); return; }
  if (servidorWeb.hasArg("escanear")) iniciarEscaneo();
  size_t o = 0;
  o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o,
    "<html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>WiFi - Plotter ESP32</title>%s</head><body>"
    "<h1>Configurar WiFi</h1><p><small>%s</small></p>"
    "<form method='POST' action='/guardar'><input type='hidden' name='tok' value='%s'><label>Red WiFi</label><select name='ssid'>",
    ESTILO, escaneoEnCurso ? "Escaneando... recarga en unos segundos." : (numRedes ? "Redes encontradas (puede tardar unos segundos en actualizarse)." : "Sin escaneo reciente. Pulsa Escanear."),
    panelToken);
  for (int i = 0; i < numRedes; i++) {
    char s[80]; escaparHtml(s, sizeof s, redes[i].ssid);
    o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o, "<option value='%s'%s>%s (%d dBm)</option>", s, strcmp(redes[i].ssid, wifiSsid) == 0 ? " selected" : "", s, (int)redes[i].rssi);
    if (o >= sizeof paginaBuf - 200) break;
  }
  o += (size_t)snprintf(paginaBuf + o, sizeof paginaBuf - o,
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
  if (!origenOk()) { servidorWeb.send(403, "text/plain", "Origen no permitido"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "text/html", "<html><body><h1>Hay un trabajo en curso.</h1><p>Espera a que termine para cambiar el WiFi.</p><p><a href='/wifi'>Volver</a></p></body></html>"); return; }
  char ssid[33] = "", pass[64] = "";
  if (!guardarWifiComun(ssid, sizeof ssid, pass, sizeof pass)) { servidorWeb.send(400, "text/html", "<html><body><h1>Datos invalidos.</h1><p>El SSID debe tener 1-32 caracteres y la clave 8-63 (vacia solo para red abierta).</p><p><a href='/wifi'>Volver</a></p></body></html>"); return; }
  copiarSeguro(wifiSsid, sizeof wifiSsid, ssid); copiarSeguro(wifiPass, sizeof wifiPass, pass);
  prefs.begin("plotter", false); prefs.putString("ssid", wifiSsid); prefs.putString("pass", wifiPass); prefs.end();
  char s[80]; escaparHtml(s, sizeof s, ssid);
  snprintf(paginaBuf, sizeof paginaBuf, "<html><body><h1>WiFi guardado.</h1><p>Red: %s</p><p>La ESP32 se reinicia y se conecta sola.</p></body></html>", s);
  servidorWeb.send(200, "text/html", paginaBuf);
  solicitarReinicio();  // el reinicio se hace en loop(), nunca dentro del handler
}
void apiStatus() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\",\"auth\":\"cabecera X-Api-Token\"}"); return; }
  char ssidJ[80], trabajoJ[40], grblJ[40], errJ[80], ip[24], apip[24], panelUrl[64];
  escaparJson(ssidJ, sizeof ssidJ, wifiSsid);
  escaparJson(trabajoJ, sizeof trabajoJ, trabajoActivo ? trabajoId : "");
  escaparJson(grblJ, sizeof grblJ, grblEstado);
  escaparJson(errJ, sizeof errJ, ultimoError);
  snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  snprintf(apip, sizeof apip, "%s", WiFi.softAPIP().toString().c_str());
  if (modoAP) copiarSeguro(panelUrl, sizeof panelUrl, "http://192.168.4.1/");
  else copiarSeguro(panelUrl, sizeof panelUrl, "http://plotter-esp32.local/");
  int prog = totalEsperado ? (int)(100UL * ultimoSeqOk / totalEsperado) : 0;
  snprintf(paginaBuf, sizeof paginaBuf,
    "{\"version\":\"%s\",\"wifi\":{\"ssid\":\"%s\",\"conectado\":%s,\"ip\":\"%s\",\"ap_ip\":\"%s\",\"rssi\":%d,\"canal\":%d},"
    "\"modo_ap\":%s,\"mqtt\":{\"conectado\":%s,\"broker\":\"%s:%d\"},\"grbl\":{\"listo\":%s,\"estado\":\"%s\"},"
    "\"trabajo\":{\"id\":\"%s\",\"activo\":%s,\"total\":%u,\"siguiente_seq\":%u,\"ultimo_ok\":%u,\"progreso_pct\":%d,\"en_cola\":%u,\"esperando_ok\":%s,\"esperando_idle\":%s,\"fin_recibido\":%s},"
    "\"sistema\":{\"uptime_ms\":%lu,\"heap_libre\":%u,\"heap_minimo\":%u},\"cola_descartada\":%lu,\"mensajes_largos_descartados\":%lu,\"ultimo_error\":\"%s\","
    "\"panel\":\"%s\",\"endpoints\":[\"GET /api/status\",\"POST /api/control {accion: pausa|reanudar|reset}\",\"POST /api/wifi {ssid, pass}\",\"GET/POST /api/md2gcode\"],"
    "\"api\":{\"auth\":\"cabecera X-Api-Token (en modo AP tambien vale la clave del AP)\",\"control\":\"POST /api/control con {\\\"accion\\\":\\\"pausa\\\"|\\\"reanudar\\\"|\\\"reset\\\"} o formulario\",\"wifi\":\"POST /api/wifi con {\\\"ssid\\\":\\\"...\\\",\\\"pass\\\":\\\"...\\\"} o formulario\"}}",
    VERSION_FW, ssidJ, WiFi.status() == WL_CONNECTED ? "true" : "false", ip, apip, (int)WiFi.RSSI(), WiFi.channel(),
    modoAP ? "true" : "false", mqtt.connected() ? "true" : "false", MQTT_BROKER, MQTT_PORT, grblListo ? "true" : "false", grblJ,
    trabajoJ, trabajoActivo ? "true" : "false", totalEsperado, siguienteSeq, ultimoSeqOk, prog, colaN,
    esperandoOk ? "true" : "false", esperandoIdle ? "true" : "false", finRecibido ? "true" : "false",
    millis(), ESP.getFreeHeap(), ESP.getMinFreeHeap(), (unsigned long)colaDescartada, (unsigned long)mensajesLargosDescartados, errJ,
    panelUrl);
  servidorWeb.sendHeader("Cache-Control", "no-store");
  servidorWeb.send(200, "application/json", paginaBuf);
}
void apiControl() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!origenOk()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  char accion[16] = "";
  campo("accion", accion, sizeof accion);
  ItemCola it; it.seq = 0; it.texto[0] = '\0'; it.job[0] = '\0';
  if (strcmp(accion, "pausa") == 0) { if (!grblListo) { servidorWeb.send(409, "application/json", "{\"error\":\"grbl no listo\"}"); return; } it.tipo = M_PAUSA; }
  else if (strcmp(accion, "reanudar") == 0) { if (!grblListo) { servidorWeb.send(409, "application/json", "{\"error\":\"grbl no listo\"}"); return; } it.tipo = M_REANUDAR; }
  else if (strcmp(accion, "reset") == 0) { it.tipo = M_RESET; }
  else { servidorWeb.send(400, "application/json", "{\"error\":\"accion no valida: usa pausa, reanudar o reset\"}"); return; }
  // Se encola: lo procesa loop() en orden, sin escribir a Serial2 desde el handler.
  if (!encolar(it)) { servidorWeb.send(503, "application/json", "{\"error\":\"cola llena, reintenta\"}"); return; }
  char r[96]; snprintf(r, sizeof r, "{\"ok\":true,\"accion\":\"%s\",\"en_cola\":%u}", accion, colaN);
  servidorWeb.send(202, "application/json", r);
}
void apiWifi() {
  cors();
  if (!autorizadoWeb()) { servidorWeb.send(401, "application/json", "{\"error\":\"no autorizado\"}"); return; }
  if (!origenOk()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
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
// ---------- md2gcode: GET/POST /api/md2gcode (diseno §2) ----------
// Respuesta 200 de GET y de POST (refleja lo guardado). El texto solo se
// incluye si cabe escapado en paginaBuf (diseno §2.5/§3.1); si no, el GET
// sigue devolviendo texto_bytes y texto_sha.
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
  // ,"texto":"..." + cierre }} : 11 + escapado + 2 bytes mas.
  if (o > 0 && o + 11 + longitudJsonEscapado(mdTexto) + 2 < sizeof paginaBuf) {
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
  if (!origenOk()) { servidorWeb.send(403, "application/json", "{\"error\":\"origen no permitido\"}"); return; }
  if (hayTrabajo()) { servidorWeb.send(409, "application/json", "{\"error\":\"hay un trabajo en curso\"}"); return; }
  // M2: límite del cuerpo HTTP completo (8192 B, ver MAX_CUERPO_MD2GCODE).
  if (servidorWeb.hasHeader("Content-Length")) {
    long cl = atol(servidorWeb.header("Content-Length").c_str());
    if (cl > MAX_CUERPO_MD2GCODE) { servidorWeb.send(413, "application/json", "{\"error\":\"cuerpo demasiado grande: maximo 8192 bytes\"}"); return; }
  }
  // Todo o nada: validar en temporales y guardar solo si todo es válido.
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
    // Cuerpo "plain" vacío: se trata como formulario sin campos (sin cambios).
  }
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
  // Guardar en NVS (con comprobación de cada put + relectura) y solo
  // entonces aplicar en RAM. Sin reinicio.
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
// NUNCA se cambia WiFi.mode() en caliente: apagar el AP no toca el modo
// ni la STA ni MQTT. El AP usa el canal de la STA para no dejarla sin red.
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
  WiFi.softAPdisconnect(true);  // se mantiene WIFI_AP_STA: la STA y MQTT no se tocan
  modoAP = false;
}

// ---------- Publicacion (solo desde loop(), nunca desde el callback) ----------
void publicarEstado(const char* msg, bool retenido = false) { if (mqtt.connected()) mqtt.publish(TOPICO_ESTADO, msg, retenido); }
void publicarAck(const char* msg) { if (mqtt.connected()) mqtt.publish(TOPICO_ACK, msg, false); }
void publicarAckSeq(const char* prefijo, uint16_t seq) { char b[32]; snprintf(b, sizeof b, "%s:%u", prefijo, seq); publicarAck(b); }
void publicarAckError(uint16_t seq, const char* motivo) { char b[128]; snprintf(b, sizeof b, "error:%u:%s", seq, motivo); publicarAck(b); }

// Quita ";..." y "(...)". Un ';' DENTRO de parentesis es parte del
// comentario, no el fin de la linea. Devuelve false solo si hay un
// caracter no imprimible; si no queda nada, dst="" y el llamador decide.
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
bool esComandoLento(const char* l) { return tokenIgual(l, "$H") || tokenIgual(l, "G4") || tokenIgual(l, "M0") || tokenIgual(l, "M1"); }
bool esFinPrograma(const char* l) { return tokenIgual(l, "M2") || tokenIgual(l, "M30"); }

void publicarFinUnaVez() {
  if (finPublicado) return;
  finPublicado = true;
  char b[64]; snprintf(b, sizeof b, "fin:%u", seqEnCurso); publicarAck(b);
  trabajoActivo = false; finRecibido = false;
}
void abortarTrabajo(const char* motivo) {
  fijarError(motivo);
  if (trabajoActivo || esperandoOk) { Serial2.write('!'); delay(50); Serial2.write((uint8_t)0x18); }
  colaCabeza = colaCola = colaN = 0;
  esperandoOk = false; esperandoIdle = false;
  trabajoActivo = false; finRecibido = false; finPublicado = false;
  grblListo = false;
  necesitaReinicioGrbl = true; reinicioGrblDesde = millis();
  if (trabajoId[0]) { char b[96]; snprintf(b, sizeof b, "abortado:%s:%s", trabajoId, motivo); publicarAck(b); }
  trabajoId[0] = '\0'; totalEsperado = 0; siguienteSeq = 1; ultimoSeqOk = 0;
}

// ---------- Callback MQTT: SOLO encolar (y contar lo descartado) ----------
// Las longitudes se validan ANTES de copiar: nada de strncpy que trunca
// en silencio una linea o un job. Lo que no cabe se reporta en loop().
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
  char* sep1 = strchr(msg, '|'); if (!sep1) return; *sep1 = '\0';
  ItemCola it; it.seq = 0; it.texto[0] = '\0'; it.job[0] = '\0';
  if (strcmp(msg, "START") == 0) {
    char* sep2 = strchr(sep1 + 1, '|'); if (!sep2) return; *sep2 = '\0';
    if (strlen(sep1 + 1) > 16) { colaLlenaPendiente = true; colaLlenaSeq = 0; return; }
    it.tipo = M_START; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    it.seq = (uint16_t)atoi(sep2 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "LINE") == 0) {
    char* sep2 = strchr(sep1 + 1, '|'); if (!sep2) return; *sep2 = '\0';
    uint16_t s = (uint16_t)atoi(sep1 + 1);
    if (strlen(sep2 + 1) >= sizeof it.texto) { colaLlenaPendiente = true; colaLlenaSeq = s; return; }
    it.tipo = M_LINE; it.seq = s; copiarSeguro(it.texto, sizeof it.texto, sep2 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = s; }
  } else if (strcmp(msg, "END") == 0) {
    if (strlen(sep1 + 1) > 16) return;
    it.tipo = M_END; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "ABORT") == 0) {
    if (strlen(sep1 + 1) > 16) return;
    it.tipo = M_ABORT; copiarSeguro(it.job, sizeof it.job, sep1 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = 0; }
  } else if (strcmp(msg, "PREGUNTA") == 0) {
    it.tipo = M_PREGUNTA; it.seq = (uint16_t)atoi(sep1 + 1);
    if (!encolar(it)) { colaLlenaPendiente = true; colaLlenaSeq = it.seq; }
  }
}

// ---------- GRBL: lectura por lineas, solo desde loop() ----------
void procesarLineaGrbl(const char* linea) {
  if (strncmp(linea, "Grbl", 4) == 0) {
    if (trabajoActivo) abortarTrabajo("grbl-reiniciado");
    else { grblListo = true; copiarSeguro(grblEstado, sizeof grblEstado, "grbl"); }
    return;
  }
  if (strncmp(linea, "ALARM:", 6) == 0) {
    copiarSeguro(grblEstado, sizeof grblEstado, linea); fijarError(linea);
    if (trabajoActivo) abortarTrabajo(linea); else publicarEstado(linea);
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
    // ok = linea aceptada, NO movimiento terminado. El fin solo llega
    // por la via END + <Idle>: el ok de M2/M30 no publica fin.
    esperandoOk = false; ultimoSeqOk = seqEnCurso;
    publicarAckSeq("ok", seqEnCurso);
  } else if (strncmp(linea, "error:", 6) == 0) {
    esperandoOk = false; publicarAckError(seqEnCurso, linea); abortarTrabajo(linea);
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

// Espera una linea "ok" o el saludo. Solo en setup()/reinicio. Atiende el
// panel mientras espera, para que el portal no muera durante el arranque.
// Una ALARM en el saludo no es un fallo: la desbloquea $X despues.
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
        else if (strncmp(linea, "ALARM:", 6) == 0) { if (!soloOk) return true; return false; }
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
bool inicializarGrbl() {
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
  return true;
}
bool conectarMqttUnaVez() {
  char id[48];
  snprintf(id, sizeof id, "esp32-plotter-%012llX", (unsigned long long)(ESP.getEfuseMac() & 0xFFFFFFFFFFFFULL));
  bool ok = MQTT_USUARIO[0]
    ? mqtt.connect(id, MQTT_USUARIO, MQTT_CLAVE, TOPICO_ESTADO, 1, true, "desconectado", true)
    : mqtt.connect(id, TOPICO_ESTADO, 1, true, "desconectado");
  if (!ok) return false;
  mqtt.subscribe(TOPICO_GCODE, 1);
  mqtt.subscribe(TOPICO_CONTROL, 1);
  publicarEstado("conectado", true);
  backoffMqttMs = REINTENTO_MS;
  return true;
}
void setup() {
  Serial.begin(115200);
  Serial2.begin(GRBL_BAUD, SERIAL_8N1, RXD2, TXD2);
  delay(1500);
  Serial.println();
  Serial.println("ESP32-plotter v2.4 — escribe 'ayuda' para ver los comandos.");
  cargarWifiGuardado();
  configurarServidorWeb();
  WiFi.persistent(false);
  WiFi.setHostname("plotter-esp32");
  WiFi.setAutoReconnect(true);
  if (wifiSsid[0] == '\0') { iniciarAP(); sinWifiDesde = millis(); }
  grblListo = inicializarGrbl();
  Serial.println(grblListo ? "GRBL listo" : "GRBL NO listo (se reintentara en loop)");
  if (wifiSsid[0]) WiFi.begin(wifiSsid, wifiPass);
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
  leerGrbl();  // siempre, tambien sin WiFi/MQTT: si no, se pierde la respuesta de GRBL
  unsigned long ahora = millis();
  if (reinicioPendiente && ahora >= reinicioEn) {
    if (mqtt.connected()) mqtt.disconnect();
    delay(100);
    ESP.restart();
  }
  if (WiFi.status() == WL_CONNECTED) {
    sinWifiDesde = 0;
    if (redEnPausa) { redEnPausa = false; redCaidaDesde = 0; Serial2.write('~'); }  // reanudar tras la gracia
    if (modoAP && !hayTrabajo()) detenerAP();
    if (!mdnsActivo && MDNS.begin("plotter-esp32")) { MDNS.addService("http", "tcp", 80); mdnsActivo = true; }
  } else {
    if (mdnsActivo) { MDNS.end(); mdnsActivo = false; }
    if (sinWifiDesde == 0) sinWifiDesde = ahora;
    if (!modoAP && !hayTrabajo() && ahora - sinWifiDesde > 30000) iniciarAP();
  }
  bool wifiOk = WiFi.status() == WL_CONNECTED;
  bool mqttOk = wifiOk && mqtt.connected();
  if (!wifiOk || !mqttOk) {
    // Gracia de 15 s con feed hold antes de abortar: un microcorte del
    // router no arruina el trazado. El timeout de ok no corre en la gracia.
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
  redCaidaDesde = 0; redEnPausa = false;
  mqtt.loop();
  leerGrbl();
  if (colaLlenaPendiente) { colaLlenaPendiente = false; publicarAckError(colaLlenaSeq, "cola-llena"); }
  if (necesitaReinicioGrbl && ahora - reinicioGrblDesde > REINTENTO_GRBL_MS) {
    necesitaReinicioGrbl = false;
    if (inicializarGrbl()) publicarEstado("listo", true);
    else { necesitaReinicioGrbl = true; reinicioGrblDesde = ahora; }
  }
  if (esperandoOk && !redEnPausa && ahora - okDesde > okTimeoutMs) {
    esperandoOk = false;
    publicarAckError(seqEnCurso, "sin-respuesta-grbl");
    abortarTrabajo("sin-respuesta-grbl");
    return;
  }
  if (redEnPausa) okDesde = ahora;
  // Pausa/reanudar/reset se procesan de inmediato, tambien esperando un ok:
  // una pausa no puede esperar 120 s a que termine un G4.
  if (colaN) {
    ItemCola cabeza = cola[colaCabeza];
    if (cabeza.tipo == M_PAUSA || cabeza.tipo == M_REANUDAR || cabeza.tipo == M_RESET) {
      ItemCola it; desencolar(it);
      if (it.tipo == M_PAUSA) Serial2.write('!');
      else if (it.tipo == M_REANUDAR) Serial2.write('~');
      else if (it.tipo == M_RESET) {
        if (trabajoActivo) abortarTrabajo("reset-web");
        else { Serial2.write((uint8_t)0x18); grblListo = false; necesitaReinicioGrbl = true; reinicioGrblDesde = millis(); }
      }
      return;
    }
  }
  if (!esperandoOk && colaN) {
    ItemCola it;
    desencolar(it);
    if (it.tipo == M_START) {
      if (trabajoActivo && strcmp(trabajoId, it.job) == 0) {
        char b[96]; snprintf(b, sizeof b, "inicio:%s", trabajoId); publicarAck(b);  // reintento idempotente
      } else if (trabajoActivo) publicarAckError(0, "trabajo-ocupado");
      else if (!grblListo) publicarAckError(0, "grbl-no-listo");
      else if (it.seq == 0) publicarAckError(0, "total-invalido");
      else {
        copiarSeguro(trabajoId, sizeof trabajoId, it.job);
        totalEsperado = it.seq; siguienteSeq = 1; ultimoSeqOk = 0; finPublicado = false;
        trabajoActivo = true; finRecibido = false;
        char b[96]; snprintf(b, sizeof b, "inicio:%s", trabajoId); publicarAck(b);
      }
    } else if (it.tipo == M_LINE) {
      if (!trabajoActivo) publicarAckError(it.seq, "sin-trabajo-activo");
      else if (it.seq < siguienteSeq) publicarAckSeq("ok", it.seq);  // duplicado: re-confirmar sin ejecutar
      else if (it.seq != siguienteSeq) abortarTrabajo("salto-de-secuencia");
      else {
        char limpio[MAX_LINEA_GRBL + 1];
        if (strlen(it.texto) > MAX_LINEA_GRBL || !limpiarGcode(limpio, sizeof limpio, it.texto)) {
          abortarTrabajo("linea-invalida-o-larga");
        } else if (limpio[0] == '\0') {
          publicarAckSeq("ok", it.seq);  // solo comentarios: nada que enviar a GRBL
          siguienteSeq++;
        } else if (limpio[0] == '$' || limpio[0] == '?' || limpio[0] == '!' || limpio[0] == '~' || limpio[0] == '%') {
          abortarTrabajo("comando-no-permitido");
        } else {
          Serial2.println(limpio);  // sin vaciar el buffer antes: un ok podria perderse
          seqEnCurso = it.seq;
          esperandoOk = true; okDesde = ahora;
          okTimeoutMs = esComandoLento(limpio) ? TIMEOUT_LENTO_MS : TIMEOUT_OK_MS;
          siguienteSeq++;
        }
      }
    } else if (it.tipo == M_END) {
      if (trabajoActivo && strcmp(trabajoId, it.job) == 0) finRecibido = true;
    } else if (it.tipo == M_ABORT) {
      if (trabajoActivo && (!it.job[0] || strcmp(trabajoId, it.job) == 0)) abortarTrabajo("abortado-por-remitente");
    } else if (it.tipo == M_RESET) {
      if (trabajoActivo) abortarTrabajo("reset-web");
      else { Serial2.write((uint8_t)0x18); grblListo = false; necesitaReinicioGrbl = true; reinicioGrblDesde = millis(); }
    } else if (it.tipo == M_PREGUNTA) {
      char b[32]; snprintf(b, sizeof b, "ultimo-ok:%u", ultimoSeqOk); publicarAck(b);
    }
    return;
  }
  // Fin de trabajo: preguntar '?' cada 1 s hasta ver <Idle> real.
  if (trabajoActivo && finRecibido && colaN == 0 && !esperandoOk) {
    if (!esperandoIdle) { esperandoIdle = true; idleDesde = ahora; idleUltimaPregunta = 0; }
    if (ahora - idleUltimaPregunta >= 1000) { idleUltimaPregunta = ahora; Serial2.write('?'); }
    else if (ahora - idleDesde > TIMEOUT_IDLE_MS) { esperandoIdle = false; publicarFinUnaVez(); }
  }
}
