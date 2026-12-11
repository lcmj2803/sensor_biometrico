// =====================================================================
// sensor_rf  v0.1  (2026-11-10)
// ESP32 + ADF4351 + x2 + AD8317 + ADS1115
// Instrumento experimental: mide cambios de potencia de RF recibida.
// Un cambio de amplitud NO demuestra por si solo que haya una muestra
// biologica: solo dice que cambio la potencia que llega al detector.
//
// Paso 1 del firmware: todo por USB (serie, 115200). Wi-Fi viene despues.
// Escribe "help" en el monitor serie para ver los comandos.
// =====================================================================
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Preferences.h>

// ---------- Pines (los mismos del montaje de junio) ----------
const int PIN_ADF_CLK  = 18;
const int PIN_ADF_DATA = 23;
const int PIN_ADF_LE   = 5;
const int PIN_ADF_MUX  = 27;   // MUXOUT = lock detect digital
const int PIN_SDA      = 21;
const int PIN_SCL      = 22;

// ---------- ADF4351 (todo en kHz y con enteros: sin errores de redondeo) ----------
const uint32_t REF_KHZ     = 25000;    // referencia de 25 MHz. POR VERIFICAR en la placa.
const uint32_t MOD         = 1000;     // paso = REF/MOD = 25 kHz en el VCO
const uint32_t VCO_MIN_KHZ = 2200000;
const uint32_t VCO_MAX_KHZ = 4400000;
const uint32_t OUT_MIN_KHZ = 34375;    // 2200 MHz / 64
const uint32_t MULTIPLICADOR = 2;      // doblador externo despues del ADF
const bool     USAR_MTLD   = true;     // "mute till lock detect": salida muda hasta enganchar

// ---------- ADS1115 ----------
// GAIN_TWO = +/-2,048 V. LSB = 2,048 / 32768 = 62,5 uV.
const float LSB_V = 2.048f / 32768.0f;
// El AD8317 solo puede entregar aprox. 0,2 a 1,8 V. Fuera de eso, algo esta mal
// conectado (entrada flotante, cable flojo, modulo sin alimentacion).
const float V_MIN_OK = 0.15f;
const float V_MAX_OK = 1.90f;

Adafruit_ADS1115 ads;
Preferences prefs;

// ---------- Estado ----------
uint32_t fKhz     = 4200000;  // frecuencia programada en el ADF (antes del x2)
bool     txOn     = false;
bool     falla    = false;
uint8_t  potencia = 3;        // 0..3 = -4, -1, +2, +5 dBm (nominal del ADF)
uint16_t nProm    = 16;       // muestras por lectura
uint32_t periodoMs = 500;     // periodo del modo "stream"
bool     streamOn = false;
uint32_t tUltimo  = 0;

bool  haySLinea = false;      // linea base a frecuencia fija
float vBase     = 0;
uint32_t fBaseKhz = 0;

bool  calOk  = false;         // calibracion del detector
float calS   = -0.022f;       // pendiente en V/dB
float calPint = 14.0f;        // intercepto en dBm

const int MAX_PUNTOS = 64;    // linea base del barrido, punto por punto
float vBaseBarrido[MAX_PUNTOS];
int   nBaseBarrido = 0;
uint32_t bIni = 0, bPaso = 0;

// =====================================================================
// ADF4351
// =====================================================================
void adfEscribir(uint32_t palabra) {
  digitalWrite(PIN_ADF_LE, LOW);
  for (int i = 31; i >= 0; i--) {              // bit mas significativo primero
    digitalWrite(PIN_ADF_CLK, LOW);
    digitalWrite(PIN_ADF_DATA, (palabra >> i) & 1);
    delayMicroseconds(1);
    digitalWrite(PIN_ADF_CLK, HIGH);           // el ADF lee DATA en el flanco de subida
    delayMicroseconds(1);
  }
  digitalWrite(PIN_ADF_CLK, LOW);
  digitalWrite(PIN_ADF_LE, HIGH);              // LE carga la palabra en el registro
  delayMicroseconds(5);
  digitalWrite(PIN_ADF_LE, LOW);
}

// Programa los 6 registros. rfOn = salida de RF activa. apagar = power-down total.
bool adfProgramar(uint32_t f, bool rfOn, bool apagar) {
  if (f < OUT_MIN_KHZ || f > VCO_MAX_KHZ) return false;

  uint32_t fvco = f, div = 0;
  while (fvco < VCO_MIN_KHZ && div < 6) { fvco *= 2; div++; }   // divisor = 2^div

  uint32_t INT  = fvco / REF_KHZ;                      // parte entera de N
  uint32_t FRAC = ((fvco % REF_KHZ) * MOD) / REF_KHZ;  // parte fraccionaria * MOD

  uint32_t R0 = (INT << 15) | (FRAC << 3) | 0;
  uint32_t R1 = (1UL << 27) | (1UL << 15) | (MOD << 3) | 1;       // prescaler 8/9, fase 1
  uint32_t R2 = (6UL << 26) | (1UL << 14) | (7UL << 9) | (1UL << 6)
              | ((apagar ? 1UL : 0UL) << 5) | 2;                  // MUXOUT = lock detect, R = 1
  uint32_t R3 = 3;
  uint32_t R4 = (1UL << 23) | (div << 20) | (200UL << 12)
              | ((USAR_MTLD ? 1UL : 0UL) << 10)
              | ((rfOn ? 1UL : 0UL) << 5) | ((uint32_t)potencia << 3) | 4;
  uint32_t R5 = 0x00580005;

  adfEscribir(R5); adfEscribir(R4); adfEscribir(R3);   // de R5 a R0:
  adfEscribir(R2); adfEscribir(R1); adfEscribir(R0);   // R0 al final aplica el nuevo N
  return true;
}

// Espera el enganche: MUXOUT debe quedar en alto 10 lecturas seguidas (20 ms).
bool adfEsperarLock(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  int seguidas = 0;
  while (millis() - t0 < timeoutMs) {
    seguidas = digitalRead(PIN_ADF_MUX) ? seguidas + 1 : 0;
    if (seguidas >= 10) return true;
    delay(2);
  }
  return false;
}

void txApagarTotal() {             // arranque y fallas: salida muda y chip en power-down
  adfProgramar(fKhz, false, true);
  txOn = false;
}

// Enciende o silencia el transmisor. Si no engancha, lo apaga y marca la falla.
bool txPoner(bool encender) {
  if (!encender) {
    adfProgramar(fKhz, false, false);   // silencia la salida; el VCO sigue caliente
    txOn = false;
    return true;
  }
  if (!adfProgramar(fKhz, true, false)) { Serial.println("# ERROR: frecuencia fuera de rango"); return false; }
  if (!adfEsperarLock(500)) {
    txApagarTotal();
    falla = true;
    Serial.println("# FALLA: el PLL no engancho. TX apagado.");
    return false;
  }
  falla = false;
  txOn = true;
  delay(50);                            // deja asentar el detector
  return true;
}

// =====================================================================
// Medicion
// =====================================================================
// Promedia n lecturas del canal 0. Devuelve voltios y, por referencia, el promedio crudo.
float medir(uint16_t n, float &crudo) {
  int32_t suma = 0;
  for (uint16_t i = 0; i < n; i++) suma += ads.readADC_SingleEnded(0);
  crudo = (float)suma / n;
  return crudo * LSB_V;
}

void imprimirEncabezado() {
  Serial.println("t_ms,f_adf_MHz,f_out_MHz,tx,lock,raw,V,dV,abs_dV,P_dBm,estado");
}

// Una fila CSV. Si hayBase es falso, dV y abs_dV quedan vacios.
// dV = V - Vbase, con signo. Con pendiente negativa: dV > 0 significa MENOS potencia recibida.
void imprimirFila(float v, float crudo, bool hayBase, float base) {
  int lock = digitalRead(PIN_ADF_MUX);
  Serial.print(millis());                 Serial.print(',');
  Serial.print(fKhz / 1000.0, 3);         Serial.print(',');
  Serial.print(fKhz * MULTIPLICADOR / 1000.0, 3); Serial.print(',');
  Serial.print(txOn ? 1 : 0);             Serial.print(',');
  Serial.print(lock);                     Serial.print(',');
  Serial.print(crudo, 1);                 Serial.print(',');
  Serial.print(v, 6);                     Serial.print(',');
  if (hayBase) { Serial.print(v - base, 6); Serial.print(','); Serial.print(fabsf(v - base), 6); }
  else         { Serial.print(','); }
  Serial.print(',');
  if (calOk) Serial.print(calPint + v / calS, 2);   // solo con calibracion guardada
  Serial.print(',');
  if (txOn && !lock)                    Serial.println("SIN_LOCK");
  else if (v < V_MIN_OK || v > V_MAX_OK) Serial.println("FUERA_DE_RANGO");
  else                                  Serial.println("OK");
}

void leerUnaVez() {
  float crudo;
  float v = medir(nProm, crudo);
  bool base = haySLinea && fBaseKhz == fKhz;   // la linea base solo vale a su frecuencia
  imprimirFila(v, crudo, base, vBase);
}

// Barrido de ini a fin (kHz). Si guardarBase, guarda la linea base punto por punto.
void barrer(uint32_t ini, uint32_t fin, uint32_t paso, bool guardarBase) {
  if (paso == 0 || fin < ini || (fin - ini) / paso + 1 > MAX_PUNTOS) {
    Serial.println("# ERROR: barrido invalido (maximo 64 puntos)"); return;
  }
  bool comparar = !guardarBase && nBaseBarrido > 0 && bIni == ini && bPaso == paso;
  uint32_t fAntes = fKhz;
  bool txAntes = txOn;
  imprimirEncabezado();
  int i = 0;
  for (uint32_t f = ini; f <= fin; f += paso, i++) {
    fKhz = f;
    if (!txPoner(true)) break;
    float crudo;
    float v = medir(nProm, crudo);
    if (guardarBase) vBaseBarrido[i] = v;
    imprimirFila(v, crudo, comparar && i < nBaseBarrido, vBaseBarrido[i]);
  }
  if (guardarBase) { nBaseBarrido = i; bIni = ini; bPaso = paso; Serial.println("# linea base del barrido guardada (en RAM)"); }
  fKhz = fAntes;
  if (!falla) txPoner(txAntes);          // vuelve al estado anterior
}

// =====================================================================
// Ajustes guardados en la flash (NVS)
// =====================================================================
void cargarAjustes() {
  prefs.begin("sensorrf", false);
  nProm     = prefs.getUShort("nprom", 16);
  periodoMs = prefs.getULong("periodo", 500);
  potencia  = prefs.getUChar("pot", 3);
  calOk     = prefs.getBool("calok", false);
  calS      = prefs.getFloat("cals", -0.022f);
  calPint   = prefs.getFloat("calp", 14.0f);
}

void imprimirEstado() {
  Serial.print("# f_adf=");  Serial.print(fKhz / 1000.0, 3);
  Serial.print(" MHz  f_out="); Serial.print(fKhz * MULTIPLICADOR / 1000.0, 3);
  Serial.print(" MHz  tx=");  Serial.print(txOn);
  Serial.print("  lock=");    Serial.print(digitalRead(PIN_ADF_MUX));
  Serial.print("  falla=");   Serial.print(falla);
  Serial.print("  pot=");     Serial.print(potencia);
  Serial.print("  prom=");    Serial.print(nProm);
  Serial.print("  periodo_ms="); Serial.println(periodoMs);
  Serial.print("# linea base: ");
  if (haySLinea) { Serial.print(vBase, 6); Serial.print(" V a "); Serial.print(fBaseKhz / 1000.0, 3); Serial.println(" MHz"); }
  else Serial.println("no hay");
  Serial.print("# calibracion: ");
  if (calOk) { Serial.print(calS * 1000, 3); Serial.print(" mV/dB, intercepto "); Serial.print(calPint, 2); Serial.println(" dBm"); }
  else Serial.println("no hay (P_dBm queda vacio)");
}

void ayuda() {
  Serial.println("# Comandos:");
  Serial.println("#  status              estado actual");
  Serial.println("#  freq <MHz>          frecuencia del ADF (la salida es el doble)");
  Serial.println("#  tx on | tx off      enciende (verifica lock) o silencia el transmisor");
  Serial.println("#  pot <0..3>          potencia del ADF: -4, -1, +2, +5 dBm");
  Serial.println("#  read                una lectura promediada");
  Serial.println("#  base                guarda la lectura actual como linea base");
  Serial.println("#  stream on | off     lecturas periodicas");
  Serial.println("#  rate <ms>           periodo del stream");
  Serial.println("#  avg <n>             muestras por lectura (1..512)");
  Serial.println("#  sweepbase <ini> <fin> <paso>   barrido en MHz, guarda linea base");
  Serial.println("#  sweep <ini> <fin> <paso>       barrido en MHz, compara con la base");
  Serial.println("#  cal <mV/dB> <dBm>   guarda pendiente e intercepto (ej: cal -22 14)");
  Serial.println("#  calclr              borra la calibracion");
}

void ejecutar(String linea) {
  linea.trim();
  if (linea.length() == 0) return;
  int esp = linea.indexOf(' ');
  String cmd = esp < 0 ? linea : linea.substring(0, esp);
  String arg = esp < 0 ? "" : linea.substring(esp + 1);
  arg.trim();
  float a = 0, b = 0, c = 0;
  int n = sscanf(arg.c_str(), "%f %f %f", &a, &b, &c);

  if (cmd == "help") ayuda();
  else if (cmd == "status") imprimirEstado();
  else if (cmd == "freq" && n >= 1) {
    uint32_t f = (uint32_t)(a * 1000.0f + 0.5f);
    if (f < OUT_MIN_KHZ || f > VCO_MAX_KHZ) { Serial.println("# ERROR: 34.375 a 4400 MHz"); return; }
    fKhz = f;
    txPoner(txOn);                       // reprograma conservando el estado del TX
    imprimirEstado();
  }
  else if (cmd == "tx") { if (arg == "on") txPoner(true); else if (arg == "off") txPoner(false); imprimirEstado(); }
  else if (cmd == "pot" && n >= 1 && a >= 0 && a <= 3) { potencia = (uint8_t)a; prefs.putUChar("pot", potencia); txPoner(txOn); imprimirEstado(); }
  else if (cmd == "read") { imprimirEncabezado(); leerUnaVez(); }
  else if (cmd == "base") {
    float crudo;
    vBase = medir(nProm * 4, crudo);     // la base se promedia 4 veces mas
    fBaseKhz = fKhz; haySLinea = true;
    Serial.print("# linea base = "); Serial.print(vBase, 6);
    Serial.print(" V con tx="); Serial.println(txOn);
  }
  else if (cmd == "stream") { streamOn = (arg == "on"); if (streamOn) imprimirEncabezado(); }
  else if (cmd == "rate" && n >= 1 && a >= 20) { periodoMs = (uint32_t)a; prefs.putULong("periodo", periodoMs); }
  else if (cmd == "avg" && n >= 1 && a >= 1 && a <= 512) { nProm = (uint16_t)a; prefs.putUShort("nprom", nProm); }
  else if ((cmd == "sweep" || cmd == "sweepbase") && n == 3)
    barrer((uint32_t)(a * 1000 + 0.5f), (uint32_t)(b * 1000 + 0.5f), (uint32_t)(c * 1000 + 0.5f), cmd == "sweepbase");
  else if (cmd == "cal" && n >= 2 && a != 0) {
    calS = a / 1000.0f; calPint = b; calOk = true;
    prefs.putFloat("cals", calS); prefs.putFloat("calp", calPint); prefs.putBool("calok", true);
    imprimirEstado();
  }
  else if (cmd == "calclr") { calOk = false; prefs.putBool("calok", false); }
  else Serial.println("# No entendi. Escribe: help");
}

// =====================================================================
void setup() {
  // Lo primero: pines del ADF en bajo y transmisor apagado.
  pinMode(PIN_ADF_CLK, OUTPUT);  digitalWrite(PIN_ADF_CLK, LOW);
  pinMode(PIN_ADF_DATA, OUTPUT); digitalWrite(PIN_ADF_DATA, LOW);
  pinMode(PIN_ADF_LE, OUTPUT);   digitalWrite(PIN_ADF_LE, LOW);
  pinMode(PIN_ADF_MUX, INPUT);
  cargarAjustes();
  delay(50);
  txApagarTotal();

  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(500);
  Serial.println("\n# sensor_rf v0.1 - TX apagado al arrancar");

  Wire.begin(PIN_SDA, PIN_SCL);
  if (!ads.begin()) {
    falla = true;
    Serial.println("# FALLA: no responde el ADS1115 (VDD, GND, SDA=21, SCL=22). TX queda apagado.");
  } else {
    ads.setGain(GAIN_TWO);
  }
  imprimirEstado();
  Serial.println("# Escribe: help");
}

void loop() {
  if (Serial.available()) ejecutar(Serial.readStringUntil('\n'));

  if (streamOn && millis() - tUltimo >= periodoMs) {
    tUltimo = millis();
    if (txOn && !digitalRead(PIN_ADF_MUX)) {     // perdio el enganche en marcha
      txApagarTotal(); falla = true; streamOn = false;
      Serial.println("# FALLA: se perdio el lock. TX apagado, stream detenido.");
      return;
    }
    leerUnaVez();
  }
}
