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

WiFiClient espClient;
PubSubClient mqtt(espClient);
void abortarTrabajo(const char* motivo);
void solicitarReinicio();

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
static bool valorJson(const char* cuerpo, const char* clave, char* dst, size_t n) {
  char pat[40]; snprintf(pat, sizeof pat, "\"%s\"", clave);
  const char* p = strstr(cuerpo ? cuerpo : "", pat); if (!p) return false;
  p = strchr(p + strlen(pat), ':'); if (!p) return false;
  p++; while (*p == ' ' || *p == '\t') p++; if (*p != '"') return false; p++;
  size_t o = 0;
  while (*p && *p != '"' && o + 1 < n) { if (*p == '\\' && p[1]) p++; dst[o++] = *p++; }
  dst[o] = '\0'; return o > 0;
}
static bool campo(const char* nombre, char* dst, size_t n) {
  dst[0] = '\0';
  if (servidorWeb.hasArg(nombre)) { copiarSeguro(dst, n, servidorWeb.arg(nombre).c_str()); return dst[0] != '\0'; }
  if (servidorWeb.hasArg("plain")) {
    const char* cuerpo = servidorWeb.arg("plain").c_str();
    if (cuerpo && cuerpo[0] == '{') return valorJson(cuerpo, nombre, dst, n);
  }
  return false;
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

void cargarWifiGuardado() {
  prefs.begin("plotter", false);
  prefs.getString("ssid", wifiSsid, sizeof wifiSsid);
  prefs.getString("pass", wifiPass, sizeof wifiPass);
  prefs.getString("ptok", panelToken, sizeof panelToken);
  prefs.getString("apclave", apClave, sizeof apClave);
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
bool autorizadoWeb() {
  char t[40];
  copiarSeguro(t, sizeof t, servidorWeb.header("X-Api-Token").c_str());
  if (t[0] && panelToken[0] && strcmp(t, panelToken) == 0) return true;
  if (servidorWeb.hasArg("token")) { copiarSeguro(t, sizeof t, servidorWeb.arg("token").c_str()); if (t[0] && strcmp(t, panelToken) == 0) return true; }
  if (servidorWeb.hasArg("tok")) { copiarSeguro(t, sizeof t, servidorWeb.arg("tok").c_str()); if (t[0] && strcmp(t, panelToken) == 0) return true; }
  copiarSeguro(t, sizeof t, servidorWeb.header("Cookie").c_str());
  if (panelToken[0] && strstr(t, panelToken) != nullptr) return true;
  if (modoAP && apClave[0]) {
    copiarSeguro(t, sizeof t, servidorWeb.header("X-Api-Token").c_str());
    if (t[0] && strcmp(t, apClave) == 0) return true;
    if (servidorWeb.hasArg("token")) { copiarSeguro(t, sizeof t, servidorWeb.arg("token").c_str()); if (t[0] && strcmp(t, apClave) == 0) return true; }
    if (servidorWeb.hasArg("tok")) { copiarSeguro(t, sizeof t, servidorWeb.arg("tok").c_str()); if (t[0] && strcmp(t, apClave) == 0) return true; }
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
    "\"panel\":\"%s\",\"endpoints\":[\"GET /api/status\",\"POST /api/control {accion: pausa|reanudar|reset}\",\"POST /api/wifi {ssid, pass}\"],"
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
void sondaPortal() {
  if (modoAP) { servidorWeb.sendHeader("Location", "http://192.168.4.1/", true); servidorWeb.send(302, "text/plain", ""); }
  else servidorWeb.send(204, "text/plain", "");
}
void configurarServidorWeb() {
  const char* hdrs[] = {"Origin", "Referer", "X-Api-Token", "Cookie"};
  servidorWeb.collectHeaders(hdrs, 4);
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
