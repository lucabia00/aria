// ============================================================
//  Monitor aria - LaskaKit ESPink v3.6 (ESP32-S3)
//  Sensori: SHT45 (temperatura, umidita') e SCD41 (CO2)
//  Schermo e-ink 4.2" 400x300 (GDEQ042T81 / GDEY042T81)
//  Le impostazioni sono in config.h
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <string>
#include <algorithm>
#include <time.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <esp_partition.h>
#include <nvs_flash.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <SensirionI2cScd4x.h>
#include <GxEPD2_BW.h>
#include "config.h"
#include "caratteri.h"
#include "spento.h"

#define VERSIONE "1.5"                    // da cambiare a ogni pubblicazione: il monitor offre quella diversa dalla sua

// ---------- Collegamenti ----------
constexpr int PIN_SDA = 42, PIN_SCL = 2;
constexpr int PIN_SCK = 12, PIN_MOSI = 11;
constexpr int PIN_CS = 10, PIN_DC = 48, PIN_RST = 45, PIN_BUSY = 38;
constexpr int PIN_ALIM = 47;     // alimenta schermo E sensore: deve restare acceso
constexpr int PIN_TASTO = 14;    // uSup SPI, filo giallo (SCK); l'altro filo e' il nero (GND)
constexpr int PIN_BATT = 9;
constexpr float PARTITORE = 1.769388f;
constexpr uint8_t ADDR_SCD41 = 0x62;

GxEPD2_BW<GxEPD2_420_GDEY042T81, GxEPD2_420_GDEY042T81::HEIGHT>
    display(GxEPD2_420_GDEY042T81(PIN_CS, PIN_DC, PIN_RST, PIN_BUSY));
SensirionI2cScd4x scd41;
BYPASS_SPIRAM_TEST(true)                 // senza, a ogni risveglio si proverebbero tutti gli 8 MB di memoria esterna, che qui non si usa
SET_LOOP_TASK_STACK_SIZE(16 * 1024);     // le connessioni cifrate usano molta memoria: margine doppio
WiFiClient rete;
PubSubClient mqtt(rete);

// ---------- Memoria che resta durante il sonno ----------
constexpr uint32_t FIRMA = 0xA1A20013;
constexpr int N_GIORNO = 288;             // 24 ore, un punto ogni 5 minuti
constexpr int N_SETT = 168;               // 7 giorni, un punto ogni ora
constexpr int PAGINE = 5, PIOGGIA = 1, FONTI = 4;   // principale, pioggia, 48 ore, aria dentro, aria fuori
constexpr int STATO = 5;                  // si apre dal menu, fuori dal giro delle schermate
constexpr int STORICO = 6, STORICI = 6;    // dal menu, voce History: temperatura, umidita' e CO2, ognuna a 24 ore e a 7 giorni
// co2 = 0 significa "dato mancante" (monitor spento)
// ur = SENZA_CLIMA: temperatura e umidita' escluse, falsate dal calore della ricarica
constexpr uint8_t SENZA_CLIMA = 255;     // vale anche per "ue": dato esterno mancante
struct Punto { uint16_t co2; int16_t t10, te10; uint8_t ur, ue; };   // te10, ue = esterno
struct Ora { uint16_t media, picco; int16_t t10, te10; uint8_t ur, ue; };
constexpr int ORE = 48;                   // durata delle previsioni
struct Meteo {
  int64_t quando, quandoPm, inizio;       // ultimo dato valido, ultime polveri, inizio delle previsioni
  float t, ur, scarto, fonte[FONTI];
  float max, min, pm25, pm10, press; int64_t quandoPress;   // press: pressione al suolo, hPa
  int16_t prev[ORE]; uint8_t mm10[ORE], vento2[ORE], dir2[ORE];   // prossime 48 ore: decimi di grado, decimi di mm, m/s x 2, gradi / 2
  int16_t bassa[ORE], alta[ORE]; int64_t oraFascia;               // tra quali valori stanno i modelli; ora (dal 1970) del primo valore
  uint8_t mmh10[24], nPioggia; int64_t inizioPioggia, quandoPioggia;   // decimi di mm/h ogni 5 minuti
  float no2, o3;
  uint8_t nFonti, nPrev, codice, ora0; bool giorno;
};
struct Stato {
  uint32_t firma, ciclo;
  uint16_t co2;
  float temp, umid, batt, battCarica;
  bool scdOk, climaOk, shtOk, oraOk, reteOk, spento, avvio, vuota, bloccato, dovEro;   // dovEro: forse e' stato spostato
  Punto giorno[N_GIORNO]; uint16_t nGiorno, iGiorno;   // buffer circolari
  Ora sett[N_SETT]; uint16_t nSett, iSett;
  uint32_t somma; int32_t sommaT, sommaU; uint16_t picco; uint8_t nSomma, nClima, nCo2;
  uint32_t cicloAria;                                   // ultimo ricambio d'aria
  uint32_t cicloCarica;
  float battRif, battMax; uint8_t inCarica, attesaCalore, pcInizio;   // ricarica: calore e percentuale di partenza
  uint8_t avvisi;                                       // consigli attivi, un bit ciascuno
  uint8_t pagina, cicliPagina, vista;                   // vista: 0 = 24 ore, 1 = 7 giorni
  uint8_t parziali, cicliDaDisegno;
  uint16_t mostratoCo2; float mostratoTemp;
  uint16_t pressInviata;                                // pressione data allo SCD41, 0 = ancora nessuna
  Meteo m;
  int64_t prossimo;                                     // istante della prossima misura
  bool fusoFisso; int32_t fuso;                         // fuori dall'Europa centrale: secondi da UTC
  int64_t salvato;                                      // ora dell'ultimo salvataggio, 0 = ignota
};
RTC_DATA_ATTR Stato s;
// Scelte fatte dal telefono: restano nella memoria della scheda anche senza batteria
struct Impostazioni {
  uint32_t firma; char ssid[33], pass[64], stanza[25], email[65];
  float lat, lon, quota;                  // dove si trova il monitor
  char citta[32], stazione[32], aeroporto[5], aria[8];   // fonti meteo vicine, vuoto = nessuna
  bool manuale;                           // citta' scritta da te: non si cambia per un errore di pochi km
  uint8_t cerca;                          // ancora da trovare: 1 = altitudine, 2 = stazione, 4 = aeroporto
};
constexpr uint32_t FIRMA_IMP = 0xC0F10003;
RTC_DATA_ATTR Impostazioni imp;
// Resta anche se il programma si blocca e riparte: dice che cosa stava facendo
struct Salute { uint32_t firma; uint8_t blocchi, reteKo; bool inRete; uint8_t pause; };   // blocchi: ripartenze di fila senza arrivare al sonno; reteKo: collegamenti falliti di fila
constexpr uint32_t FIRMA_SALUTE = 0x5A1E0002;
RTC_NOINIT_ATTR Salute salute;
constexpr int64_t ORA_MINIMA = 1790000000;   // settembre 2026: prima di questa data l'orologio non e' stato regolato
static_assert(sizeof(Stato) < 7000, "troppo grande per la memoria RTC");

Punto pg(int i) { return s.giorno[(s.iGiorno + N_GIORNO - s.nGiorno + i) % N_GIORNO]; }  // 0 = piu' vecchio
Ora   ps(int i) { return s.sett[(s.iSett + N_SETT - s.nSett + i) % N_SETT]; }
int64_t adesso() { timeval tv; gettimeofday(&tv, nullptr); return tv.tv_sec; }

#if DIAGNOSTICA
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...) do {} while (0)
#endif

// ---------- Pulsante: nessun tocco va perso ----------
// Un orologio interno legge il pulsante ogni 10 ms, anche mentre lo schermo si aggiorna o la rete lavora
bool premuto() { return digitalRead(PIN_TASTO) == LOW; }
bool inUso = false;                       // qualcuno sta usando il pulsante
bool guida = false;                       // prima schermata dopo l'accensione: mostra anche lei che cosa fa il pulsante
bool dietroMenu = false;                  // la pagina fa da sfondo al menu
volatile uint8_t tocchi = 0;              // pressioni non ancora gestite
volatile bool giu = true;                 // chi sveglia la scheda e' gia' premuto: non va contato due volte
portMUX_TYPE lucchetto = portMUX_INITIALIZER_UNLOCKED;
void campionaTasto(void* = nullptr) {     // la chiamano l'orologio e attendi(), su due processori diversi: uno alla volta, o un tocco varrebbe due
  static uint32_t ultimo = 0;
  portENTER_CRITICAL(&lucchetto);
  uint32_t adessoMs = millis();
  if (adessoMs - ultimo >= 8) {           // piu' vicini di cosi' sarebbero i rimbalzi del contatto
    ultimo = adessoMs;
    bool ora = premuto();
    if (ora && !giu && tocchi < 20) tocchi = tocchi + 1;
    giu = ora;
  }
  portEXIT_CRITICAL(&lucchetto);
}
void ascoltaTasto() {
  static esp_timer_handle_t timer = nullptr;
  esp_timer_create_args_t a = {};
  a.callback = campionaTasto;
  a.name = "tasto";
  a.skip_unhandled_events = true;
  if (!timer && esp_timer_create(&a, &timer) == ESP_OK) esp_timer_start_periodic(timer, 10000);
}
bool rilascia() {                         // aspetta il rilascio; false = qualcosa tiene premuto il pulsante
  uint32_t t0 = millis();
  while (premuto()) { if (millis() - t0 > 10000) { s.bloccato = true; return false; } delay(15); }
  return true;
}
void gestisciTasto(bool sveglia = false);
void riposaSchermo();
bool cede = false;                        // la rete lascia il passo a chi preme il pulsante
bool interrotto() { return cede && (tocchi || premuto()); }

// Attesa a basso consumo (la CPU dorme, i sensori lavorano), a passi brevi per sentire il pulsante
void attendi(uint32_t ms) {
  riposaSchermo();                        // nel sonno i collegamenti dello schermo restano liberi: prima va spento
#if DIAGNOSTICA
  delay(ms);
#else
  for (uint32_t t0 = millis(); millis() - t0 < ms;) {
    uint32_t resto = ms - (millis() - t0);
    esp_sleep_enable_timer_wakeup((resto < 50 ? resto : 50) * 1000ULL);
    // Nel sonno leggero questo chip lascia andare le uscite: senza blocco il sensore resterebbe senza corrente a meta' misura
    gpio_hold_en((gpio_num_t)PIN_ALIM);
    esp_light_sleep_start();
    gpio_hold_dis((gpio_num_t)PIN_ALIM);
    campionaTasto();
  }
#endif
}

// ---------- Processore ----------
// Per misurare e disegnare da solo basta un terzo della velocita', che consuma meno.
// La rete e chi usa il pulsante lo hanno al massimo. Da cambiare solo con il Wi-Fi spento.
constexpr uint32_t LENTO = 80, VELOCE = 240;
void velocita(uint32_t mhz) { if (getCpuFrequencyMhz() != mhz) setCpuFrequencyMhz(mhz); }

// ---------- Guardiano ----------
// Se il programma non arriva al sonno entro il tempo previsto, la scheda riparte da sola
void guardiano(uint32_t secondi) {
  static esp_timer_handle_t timer = nullptr;
  if (!timer) {
    esp_timer_create_args_t a = {};
    a.callback = [](void*) { abort(); };   // esp_restart() prima chiuderebbe il Wi-Fi: se e' lui a essersi bloccato, resterebbe li'
    a.name = "guardiano";
    if (esp_timer_create(&a, &timer) != ESP_OK) return;
  }
  esp_timer_stop(timer);
  esp_timer_start_once(timer, secondi * 1000000ULL);
}

// ---------- Batteria ----------
float leggiBatteria() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BATT);
  return mv / 16.0f * PARTITORE / 1000.0f;
}

int percentuale(float v) {
  static const float V[] = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f, 3.90f, 4.00f, 4.10f, 4.18f};
  static const int   P[] = {0, 5, 12, 25, 38, 50, 68, 81, 93, 100};
  if (v <= V[0]) return 0;
  for (int i = 1; i < 10; i++)
    if (v < V[i]) return P[i-1] + (int)((v - V[i-1]) / (V[i] - V[i-1]) * (P[i] - P[i-1]));
  return 100;
}

// In carica la tensione e' piu' alta del vero: si parte dalla percentuale letta prima di collegare il cavo e si
// somma la corrente di ricarica, che la scheda tiene costante fino all'80% circa e poi riduce.
constexpr float PC_ORA = 95.0f * RICARICA_MA / BATTERIA_MAH;   // punti all'ora, con il 5% di perdite
float oreCarica(float pc) { return pc < 80 ? pc / PC_ORA : 80 / PC_ORA + 20 / PC_ORA * logf(20 / (100 - fminf(pc, 98.5f))); }
int livello() {
  int v = percentuale(s.batt);
  if (!s.inCarica) return v;
  float ore = oreCarica(s.pcInizio) + s.inCarica * CICLO_SECONDI / 3600.0f, o80 = 80 / PC_ORA;
  float pc = ore < o80 ? ore * PC_ORA : 100 - 20 * expf(-(ore - o80) * PC_ORA / 20);
  int k = pc >= 98.5f ? 100 : (int)pc;
  return k < v ? k : v;                   // la tensione e' comunque un limite massimo
}

// ---------- SHT45: temperatura e umidita' ----------
// Sta in basso, lontano dal calore della scheda, e misura prima che lo SCD41 si scaldi
uint8_t crcSensirion(uint8_t a, uint8_t b) {
  uint8_t c = 0xFF;
  for (uint8_t v : {a, b}) { c ^= v; for (int i = 0; i < 8; i++) c = c & 0x80 ? (c << 1) ^ 0x31 : c << 1; }
  return c;
}
bool leggiSht45(float& t, float& h) {
  for (int prova = 0; prova < 2; prova++)
    for (uint8_t dove : {0x44, 0x45}) {     // l'indirizzo dipende dalla versione del chip
      Wire.beginTransmission(dove);
      Wire.write(0xFD);                     // misura alla massima precisione
      if (Wire.endTransmission() != 0) continue;
      delay(12);
      if (Wire.requestFrom(dove, (size_t)6) != 6) continue;
      uint8_t d[6];
      for (uint8_t& v : d) v = (uint8_t)Wire.read();
      if (crcSensirion(d[0], d[1]) != d[2] || crcSensirion(d[3], d[4]) != d[5]) continue;
      t = -45 + 175 * ((d[0] << 8 | d[1]) / 65535.0f) - OFFSET_SHT45_C;
      h = -6 + 125 * ((d[3] << 8 | d[4]) / 65535.0f);
      h = h < 0 ? 0 : h > 100 ? 100 : h;
      return t > -40 && t < 85;
    }
  return false;
}

// ---------- SCD41 ----------
// Riserva, se lo SHT45 non risponde: temperatura e umidita' dello SCD41, 50 ms, prima che la CO2 lo scaldi
bool misuraClima(float& t, float& h) {
  s.shtOk = leggiSht45(t, h);
  if (s.shtOk) return true;
  Wire.beginTransmission(ADDR_SCD41);     // measure_single_shot_rht_only
  Wire.write(0x21); Wire.write(0x96);
  if (Wire.endTransmission() != 0) return false;
  delay(60);
  uint16_t c = 0;
  return scd41.readMeasurement(c, t, h) == 0 && (t != 0 || h != 0);
}

// La CO2 misurata dipende dalla pressione: circa 1% ogni 10 hPa. Vale quella del meteo; se manca, quella tipica per l'altitudine
void aggiornaPressione() {
  bool vera = s.m.press > 500 && adesso() - s.m.quandoPress < 6 * 3600;
  float p = vera ? s.m.press : 1013.25f * powf(1 - 2.25577e-5f * fmaxf(imp.quota, 0), 5.25588f);
  uint16_t hpa = (uint16_t)lroundf(p);
  if (hpa < 700 || hpa > 1200) return;    // limiti del sensore
  if (s.pressInviata && abs((int)hpa - (int)s.pressInviata) < 2) return;
  if (scd41.setAmbientPressure((uint32_t)hpa * 100) == 0) s.pressInviata = hpa;
}

bool inMisura = false;
bool misuraScd41() {
  float tf = 0, hf = 0;
  bool fresco = misuraClima(tf, hf);
  s.climaOk = fresco;                     // temperatura e umidita' valgono anche se la CO2 poi non arriva
  if (fresco) { s.temp = tf; s.umid = hf; }
  aggiornaPressione();
  Wire.beginTransmission(ADDR_SCD41);     // measure_single_shot
  Wire.write(0x21); Wire.write(0x9D);
  if (Wire.endTransmission() != 0) return false;
  for (uint32_t t0 = millis(); millis() - t0 < 5100;) {
    attendi(50);                          // se si preme il pulsante si risponde subito: il sensore intanto lavora da solo
    if ((tocchi || premuto()) && !s.avvio && !s.bloccato) { inMisura = true; gestisciTasto(); inMisura = false; }
  }
  uint16_t c = 0; float t = 0, h = 0;
  if (scd41.readMeasurement(c, t, h) != 0 || c < 200 || c > 40000) return false;   // fuori scala: lettura sbagliata
  s.co2 = c;
  if (!fresco) { s.temp = t; s.umid = h; s.climaOk = true; }
  return true;
}

bool preparaScd41() {                     // solo alla prima accensione
  scd41.stopPeriodicMeasurement();
  delay(500);
  scd41.setTemperatureOffset(OFFSET_TEMP_C);
  scd41.setAutomaticSelfCalibrationEnabled(1);
  scd41.setAutomaticSelfCalibrationTarget(CO2_ESTERNA_PPM);
  s.pressInviata = 0;                     // il sensore riparte senza pressione: va ridata
  return misuraScd41();                   // la prima lettura si scarta, ma dice se il sensore risponde
}

void avviaSensori() {
  Wire.begin(PIN_SDA, PIN_SCL, 100000);   // lo SCD41 accetta al massimo 100 kHz
  scd41.begin(Wire, ADDR_SCD41);
}
// Un sensore che non risponde piu' spesso e' solo rimasto a meta' di una comunicazione: togliere e ridare corrente lo sblocca
RTC_DATA_ATTR uint16_t sensoriKo = 0;     // misure di fila con un sensore muto
// Toglie corrente a schermo e sensori. Prima si abbassano i loro collegamenti: un piedino rimasto alto li alimenterebbe
// di nascosto, e il monitor "spento" scaricherebbe la batteria
void togliCorrente() {
  riposaSchermo();
  SPI.end();
  Wire.end();
  for (int p : {PIN_CS, PIN_DC, PIN_RST, PIN_SCK, PIN_MOSI}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(PIN_SDA, INPUT); pinMode(PIN_SCL, INPUT);
  digitalWrite(PIN_ALIM, LOW);
}
void riavviaSensori() {
  togliCorrente(); delay(600);
  digitalWrite(PIN_ALIM, HIGH); delay(1100);
  avviaSensori();
  s.parziali = 0;                         // anche lo schermo riparte da zero
  preparaScd41();
}

const char* giudizioCo2() {
  if (s.co2 < 800)  return "Good";
  if (s.co2 < 1000) return "Fair";
  if (s.co2 < 1400) return "Air out";
  return "Open now";
}

// ---------- Meteo esterno ----------
// Quattro fonti indipendenti: si fa la media di quelle in accordo, e si scarta quella che si
// allontana piu' di 3 gradi dal valore centrale. La stazione KNMI conta il doppio.
//   0 = stazione KNMI vicina, via Buienradar (misura vera, ogni 10 minuti)
//   1 = aeroporto (misura vera, ogni 30 minuti, gradi interi)
//   2 = Open-Meteo, 3 = MET Norway (modelli)
// Polveri sottili: centralina Luchtmeetnet; se manca, Open-Meteo Air Quality (modello CAMS)
float vapore(float t, float ur) { return ur / 100.0f * 6.112f * expf(17.62f * t / (243.12f + t)); }        // hPa
float umiditaDa(float t, float e) { float u = 100 * e / vapore(t, 100); return u < 1 ? 1 : u > 100 ? 100 : u; }
float grammi(float t, float ur) { return 216.7f * vapore(t, ur) / (273.15f + t); }                          // g d'acqua per m3
float rugiadaDa(float t, float ur) { float g = logf(vapore(t, ur) / 6.112f); return 243.12f * g / (17.62f - g); }

char risposta[7000];
bool scarica(const char* url, size_t massimo, const char* da = nullptr, const char* corpo = nullptr);
long giorni(int a, int m, int g);
RTC_DATA_ATTR bool regolaOra = false;     // l'orologio va corretto alla prossima connessione
bool oraVista = false;                    // gia' regolato in questa connessione
// Ogni risposta porta scritta l'ora del sito, per esempio "Sun, 27 Dec 2026 16:40:12 GMT": l'orologio si corregge da li',
// senza una richiesta a parte. E' preciso al secondo, che qui basta
void oraDaRisposta(const char* t) {
  int g, a, h, m, sec; char mese[4];
  if (!t || sscanf(t, "%*3s, %d %3s %d %d:%d:%d", &g, mese, &a, &h, &m, &sec) != 6) return;
  static const char MESI[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  const char* p = strstr(MESI, mese);
  if (strlen(mese) != 3 || !p || (p - MESI) % 3 || g < 1 || g > 31 || h > 23 || m > 59 || sec > 60 || h < 0 || m < 0 || sec < 0) return;
  int64_t vera = (int64_t)giorni(a, (int)(p - MESI) / 3 + 1, g) * 86400 + h * 3600 + m * 60 + sec, diff = vera - adesso();
  if (vera < ORA_MINIMA || vera > ORA_MINIMA + 20LL * 366 * 86400) return;
  oraVista = true;
  s.oraOk = true; regolaOra = false;
  if (diff > -2 && diff < 2) return;
  timeval tv = {(time_t)vera, 0};
  settimeofday(&tv, nullptr);
  s.prossimo += diff;                     // la prossima misura si sposta insieme all'orologio
}
// Una connessione ferma non deve tenere accesa la radio: dopo 3 collegamenti falliti di fila, o 2 minuti in tutto, si rinuncia
uint32_t inizioRete = 0; uint8_t muti = 0; bool ferma = false;   // ferma: risposta interrotta a meta'
bool reteInutile() { return muti >= 3 || millis() - inizioRete > 120000; }
void esitoRete(int cod) { if (cod > 0 && !ferma) muti = 0; else if (muti < 250) muti++; ferma = false; }
// Legge fino a "vuoi" caratteri e si ferma appena la risposta e' finita. readBytes() a fine risposta aspetterebbe
// comunque 5 secondi, con la radio accesa. "manca" = caratteri ancora da arrivare, -1 = non dichiarati
size_t leggi(HTTPClient& h, char* d, size_t vuoi, int& manca, uint32_t pazienza = 5000) {
  WiFiClient* f = h.getStreamPtr();
  if (!f) return 0;
  if (manca >= 0 && (size_t)manca < vuoi) vuoi = manca;
  size_t k = 0;
  for (uint32_t t0 = millis(); k < vuoi && !interrotto();) {
    if (millis() - t0 >= pazienza) { ferma = true; break; }
    int a = f->available();
    if (a > 0) {
      int r = f->read((uint8_t*)d + k, vuoi - k < (size_t)a ? vuoi - k : (size_t)a);
      if (r > 0) { k += r; t0 = millis(); continue; }
    } else if (!f->connected() && f->available() <= 0) break;   // chiusa dal sito: e' arrivato tutto
    delay(2);
  }
  if (manca >= 0) manca -= (int)k;
  return k;
}

// Mette in "risposta" al piu' "massimo" caratteri. Con "da" salta tutto fino a quella parola:
// serve per le risposte lunghe, di cui interessa un solo pezzo.
bool scarica(const char* url, size_t massimo, const char* da, const char* corpo) {
  risposta[0] = 0;
  if (interrotto() || reteInutile()) return false;
  WiFiClientSecure c;
  c.setInsecure();                        // dati pubblici: nessuna password viaggia qui
  c.setHandshakeTimeout(8);               // secondi: di fabbrica sono 120
  HTTPClient h;
  h.useHTTP10(true);                      // risposta semplice, senza blocchi
  h.setConnectTimeout(5000);
  h.setTimeout(5000);
  char ua[90]; snprintf(ua, sizeof ua, "MonitorAria/2.0 %s", imp.email);
  h.setUserAgent(ua);
  if (!h.begin(c, url)) return false;
  if (corpo) h.addHeader("Content-Type", "application/json");
  bool ora = !oraVista && strstr(url, "//api.open-meteo.com/");
  static const char* TESTATE[] = {"Date"};
  if (ora) h.collectHeaders(TESTATE, 1);
  int cod = corpo ? h.POST((uint8_t*)corpo, strlen(corpo)) : h.GET();
  if (ora && cod > 0) oraDaRisposta(h.header("Date").c_str());
  ferma = false;
  size_t n = 0;
  if (cod == 200) {
    if (massimo > sizeof risposta - 1) massimo = sizeof risposta - 1;
    int manca = h.getSize();
    uint32_t t0 = millis();
    size_t limite = da ? 1024 : massimo;
    while (n < limite && millis() - t0 < 10000 && !interrotto()) {
      size_t k = leggi(h, risposta + n, limite - n < 512 ? limite - n : 512, manca);
      if (!k) break;
      n += k;
      if (!da) continue;
      risposta[n] = 0;
      size_t resto = strlen(da);          // si tiene la coda, se la parola e' a cavallo di due blocchi
      if (const char* q = strstr(risposta, da)) { n -= q - risposta; memmove(risposta, q, n); da = nullptr; limite = massimo; }
      else if (n > resto) { memmove(risposta, risposta + n - resto, resto); n = resto; }
    }
    if (da) n = 0;                        // parola non trovata
  }
  risposta[n] = 0;
  esitoRete(cod);
  h.end();
  LOG("%d, %u byte: %.60s\n", cod, (unsigned)n, url);
  return n > 20;
}

// Legge una risposta lunga un elemento alla volta: ogni elemento comincia con "segno" e viene
// passato a "esamina" all'inizio di "risposta". Serve per scegliere la stazione piu' vicina.
bool perOgni(const char* url, const char* segno, void (*esamina)()) {
  risposta[0] = 0;
  if (reteInutile()) return false;
  WiFiClientSecure c;
  c.setInsecure();
  c.setHandshakeTimeout(8);
  HTTPClient h;
  h.useHTTP10(true);
  h.setConnectTimeout(5000);
  h.setTimeout(5000);
  h.setUserAgent("MonitorAria/2.0");
  if (!h.begin(c, url)) return false;
  const size_t L = strlen(segno);
  size_t n = 0; int trovati = 0;
  int cod = h.GET();
  ferma = false;
  if (cod == 200) {
    int manca = h.getSize();
    uint32_t t0 = millis();
    bool fine = false;
    while (!fine && millis() - t0 < 20000) {
      size_t k = n < 6000 ? leggi(h, risposta + n, 512, manca) : 0;
      if (!k && n < 6000) fine = true;
      n += k; risposta[n] = 0;
      char* q = strstr(risposta, segno);
      if (!q) { size_t resto = n < L ? n : L; memmove(risposta, risposta + n - resto, resto + 1); n = resto; continue; }
      if (q != risposta) { n -= q - risposta; memmove(risposta, q, n + 1); }
      while (true) {
        char* poi = strstr(risposta + L, segno);
        if (!poi && !fine && n < 6000) break;               // l'elemento non e' ancora completo
        char x = 0; if (poi) { x = *poi; *poi = 0; }
        esamina(); trovati++;
        if (!poi) { n = 0; risposta[0] = 0; break; }
        *poi = x; n -= poi - risposta; memmove(risposta, poi, n + 1);
      }
    }
  }
  esitoRete(cod);
  h.end();
  LOG("%d elementi: %.60s\n", trovati, url);
  return trovati > 0;
}

// Cerca la chiave dopo l'inizio della sezione e ne legge il numero
const char* dopo(const char* sezione, const char* chiave) {
  const char* p = strstr(risposta, sezione);
  if (p) p = strstr(p + strlen(sezione), chiave);
  return p ? p + strlen(chiave) : nullptr;
}
bool numero(const char* p, float mi, float ma, float& v) {
  if (!p) return false;
  while (*p == ' ' || *p == '\n' || *p == '[') p++;
  char* fine;
  float x = strtof(p, &fine);
  if (fine == p || !(x >= mi && x <= ma)) return false;
  v = x;
  return true;
}
int elenco(const char* p, int n, float mi, float ma, float* v) {   // legge fino a n numeri separati da virgole
  int k = 0;
  while (p && k < n && numero(p, mi, ma, v[k])) {
    k++;
    p = strpbrk(p, ",]");
    if (!p || *p == ']') break;
    p++;
  }
  return k;
}

// Minuti passati da un'ora scritta come 2026-12-24T14:00:00, locale oppure UTC
long giorni(int a, int m, int g) {        // giorni dal 1970
  a -= m <= 2; long era = a / 400; int ae = a - era * 400, ag = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + g - 1;
  return era * 146097 + ae * 365 + ae / 4 - ae / 100 + ag - 719468;
}
long minutiFa(const char* p, bool utc) {
  int a, m, g, h, mi;
  while (p && (*p == ' ' || *p == '"')) p++;
  if (!p || sscanf(p, "%d-%d-%dT%d:%d", &a, &m, &g, &h, &mi) != 5) return 99999;
  time_t ora = (time_t)adesso(); struct tm t;
  if (utc) gmtime_r(&ora, &t); else localtime_r(&ora, &t);
  return (giorni(t.tm_year + 1900, t.tm_mon + 1, t.tm_mday) - giorni(a, m, g)) * 1440 + (t.tm_hour - h) * 60 + t.tm_min - mi;
}

// ---------- Zona: fonti meteo vicine al monitor ----------
float distanza(float la, float lo, float lb, float lp) {   // chilometri, buona per distanze brevi
  float y = (lb - la) * 111.2f, x = (lp - lo) * 111.2f * cosf((la + lb) / 2 * 0.0174533f);
  return sqrtf(x * x + y * y);
}
float vicina; char nomeVicina[32];        // la migliore trovata finora
void copiaFinoA(char* d, size_t n, const char* p, char fine) {
  size_t i = 0;
  while (p && *p && *p != fine && i < n - 1) d[i++] = *p++;
  d[i] = 0;
}
void provaStazione() {
  const char* I = "\"stationid\"";
  float la, lo, t, u;
  if (!numero(dopo(I, "\"lat\":"), 45, 60, la) || !numero(dopo(I, "\"lon\":"), 0, 10, lo) ||
      !numero(dopo(I, "\"temperature\":"), -40, 50, t) || !numero(dopo(I, "\"humidity\":"), 1, 100, u)) return;
  float d = distanza(imp.lat, imp.lon, la, lo);
  if (d < vicina) { vicina = d; copiaFinoA(nomeVicina, sizeof nomeVicina, dopo(I, "Meetstation "), '"'); }
}
void provaAeroporto() {
  const char* I = "\"icaoId\":";
  float la, lo, q, t, r;
  if (!numero(dopo(I, "\"lat\":"), -90, 90, la) || !numero(dopo(I, "\"lon\":"), -180, 180, lo) ||
      !numero(dopo(I, "\"temp\":"), -60, 60, t) || !numero(dopo(I, "\"dewp\":"), -80, 40, r)) return;
  if (!(imp.cerca & 1) && numero(dopo(I, "\"elev\":"), -500, 6000, q) && fabsf(q - imp.quota) > 300) return;   // altro clima
  float d = distanza(imp.lat, imp.lon, la, lo);
  if (d < vicina) { vicina = d; copiaFinoA(nomeVicina, 5, strchr(dopo(I, ""), '"') + 1, '"'); }
}
// Centraline olandesi con polveri sottili PM2.5 (Luchtmeetnet), lette dal servizio il 24 dicembre 2026
struct Centralina { const char* id; float lat, lon; };
const Centralina CENTRALINE[] = {
  {"NL10404", 52.0771f, 4.2892f}, {"NL10444", 52.2966f, 4.5108f}, {"NL10448", 51.9271f, 4.4613f}, {"NL10418", 51.9142f, 4.4799f},
  {"NL01494", 51.9214f, 4.4014f}, {"NL49012", 52.3900f, 4.8878f}, {"NL10636", 52.1051f, 5.1244f}, {"NL10240", 51.5935f, 4.8250f},
  {"NL10742", 51.8382f, 5.8569f}, {"NL54004", 51.9783f, 5.9695f}, {"NL50007", 50.8521f, 5.6758f}, {"NL10938", 53.2465f, 6.6090f}};
void salvaImpostazioni();
void trovaZona() {                        // con il Wi-Fi acceso; quello che non riesce si ritenta al meteo successivo
  uint8_t prima = imp.cerca;
  if (imp.cerca & 2) {
    bool olanda = imp.lat > 50.7f && imp.lat < 53.6f && imp.lon > 3.2f && imp.lon < 7.3f;
    vicina = 40; nomeVicina[0] = 0;
    if (!olanda || perOgni("https://data.buienradar.nl/2.0/feed/json", "\"stationid\"", provaStazione)) {
      copiaFinoA(imp.stazione, sizeof imp.stazione, nomeVicina, 0); imp.cerca &= ~2;
    }
  }
  if (imp.cerca & 4) {
    char url[150];
    snprintf(url, sizeof url, "https://aviationweather.gov/api/data/metar?bbox=%.2f,%.2f,%.2f,%.2f&format=json",
             imp.lat - 0.55f, imp.lon - 0.9f, imp.lat + 0.55f, imp.lon + 0.9f);
    vicina = 60; nomeVicina[0] = 0;
    if (perOgni(url, "\"icaoId\":", provaAeroporto)) { copiaFinoA(imp.aeroporto, sizeof imp.aeroporto, nomeVicina, 0); imp.cerca &= ~4; }
  }
  if (imp.cerca != prima) salvaImpostazioni();
}
void scordaFuori(float lat, float lon) {  // da chiamare prima di cambiare posto
  if (distanza(imp.lat, imp.lon, lat, lon) > 30) {          // altra citta': il vecchio "fuori" non c'entra piu'
    for (auto& p : s.giorno) p.ue = SENZA_CLIMA;
    for (auto& o : s.sett) o.ue = SENZA_CLIMA;
  }
  memset(&s.m, 0, sizeof s.m);
}
void nuovaPosizione(float lat, float lon, float quota, bool quotaNota) {
  scordaFuori(lat, lon);
  imp.lat = lat; imp.lon = lon; imp.quota = quota;
  imp.cerca = quotaNota ? 6 : 7;
  imp.stazione[0] = imp.aeroporto[0] = imp.aria[0] = 0;
  float d = 20;
  for (auto& c : CENTRALINE) if (distanza(lat, lon, c.lat, c.lon) < d) { d = distanza(lat, lon, c.lat, c.lon); strcpy(imp.aria, c.id); }
}

// Ora locale. In Italia, Olanda e dintorni vale la regola europea; altrove si usa lo scarto dato da Open-Meteo
const char* const FUSO_CET = "CET-1CEST,M3.5.0,M10.5.0/3";
char fusoTesto[32];
void applicaFuso() {                      // dopo il sonno profondo la scheda lo dimentica: va ripetuto
  int m = abs((int)s.fuso) / 60;
  if (s.fusoFisso) snprintf(fusoTesto, sizeof fusoTesto, "LOC%s%d:%02d", s.fuso > 0 ? "-" : "+", m / 60, m % 60);
  else strcpy(fusoTesto, FUSO_CET);
  setenv("TZ", fusoTesto, 1);
  tzset();
}
void controllaFuso(float scarto) {
  if (!s.oraOk) return;
  s.fusoFisso = false; applicaFuso();
  time_t o = (time_t)adesso(); struct tm l, g;
  localtime_r(&o, &l); gmtime_r(&o, &g);
  long cet = (giorni(l.tm_year + 1900, l.tm_mon + 1, l.tm_mday) - giorni(g.tm_year + 1900, g.tm_mon + 1, g.tm_mday)) * 86400L +
             (l.tm_hour - g.tm_hour) * 3600L + (l.tm_min - g.tm_min) * 60L;
  if (cet != lroundf(scarto)) { s.fusoFisso = true; s.fuso = lroundf(scarto); applicaFuso(); }
}

struct Lettura { bool ok; float t, e; };

Lettura leggiStazione() {
  if (strlen(imp.stazione) == 0) return {false, 0, 0};
  float t, u;
  char nome[50]; snprintf(nome, sizeof nome, "Meetstation %s\"", imp.stazione);
  if (!scarica("https://data.buienradar.nl/2.0/feed/json", 1400, nome)) return {false, 0, 0};
  if (char* q = strstr(risposta, "\"stationid\"")) *q = 0;       // da qui comincia un'altra stazione
  const char* I = "Meetstation ";
  if (s.oraOk && minutiFa(dopo(I, "\"timestamp\":"), false) > 120) return {false, 0, 0};
  if (!numero(dopo(I, "\"temperature\":"), -40, 50, t) || !numero(dopo(I, "\"humidity\":"), 1, 100, u)) return {false, 0, 0};
  return {true, t, vapore(t, u)};
}

Lettura leggiAeroporto() {
  if (strlen(imp.aeroporto) == 0) return {false, 0, 0};
  char url[120];
  snprintf(url, sizeof url, "https://aviationweather.gov/api/data/metar?ids=%s&format=json", imp.aeroporto);
  float t, r, quando;
  if (!scarica(url, 1500) || !numero(dopo("{", "\"temp\":"), -40, 50, t) || !numero(dopo("{", "\"dewp\":"), -50, 40, r)) return {false, 0, 0};
  const char* p = dopo("{", "\"obsTime\":");
  if (s.oraOk && p) { quando = adesso() - (int64_t)strtoll(p, nullptr, 10); if (quando > 7200) return {false, 0, 0}; }
  return {true, t, vapore(r, 100)};
}

Lettura leggiOpenMeteo() {
  char url[480];
  snprintf(url, sizeof url,
    "https://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f&timezone=auto&forecast_days=2&forecast_hours=48&wind_speed_unit=ms"
    "&current=temperature_2m,relative_humidity_2m,weather_code,is_day,surface_pressure"
    "&hourly=temperature_2m,precipitation,wind_speed_10m,wind_direction_10m&daily=temperature_2m_max,temperature_2m_min", imp.lat, imp.lon);
  const char* A = "\"current\":{"; const char* O = "\"hourly\":{"; const char* D = "\"daily\":{";
  float t, u, v[ORE];
  if (!scarica(url, 6900) || !numero(dopo(A, "\"temperature_2m\":"), -40, 50, t) ||
      !numero(dopo(A, "\"relative_humidity_2m\":"), 1, 100, u)) return {false, 0, 0};
  if (numero(dopo("{", "\"utc_offset_seconds\":"), -50400, 50400, v[0])) controllaFuso(v[0]);
  if ((imp.cerca & 1) && numero(dopo("{", "\"elevation\":"), -500, 6000, v[0])) {
    imp.quota = v[0]; imp.cerca &= ~1; salvaImpostazioni();
  }
  if (numero(dopo(A, "\"weather_code\":"), 0, 99, v[0])) s.m.codice = (uint8_t)v[0];
  if (numero(dopo(A, "\"is_day\":"), 0, 1, v[0])) s.m.giorno = v[0] > 0;
  if (numero(dopo(A, "\"surface_pressure\":"), 500, 1100, v[0])) { s.m.press = v[0]; s.m.quandoPress = adesso(); }
  if (numero(dopo(D, "\"temperature_2m_max\":"), -40, 55, v[0])) s.m.max = v[0];
  if (numero(dopo(D, "\"temperature_2m_min\":"), -50, 50, v[0])) s.m.min = v[0];
  if (elenco(dopo(O, "\"temperature_2m\":"), ORE, -40, 55, v) == ORE) {
    for (int i = 0; i < ORE; i++) s.m.prev[i] = (int16_t)lroundf(v[i] * 10);
    int n = elenco(dopo(O, "\"precipitation\":"), ORE, 0, 200, v);
    for (int i = 0; i < ORE; i++) s.m.mm10[i] = i < n ? (uint8_t)fminf(lroundf(v[i] * 10), 255) : 0;
    n = elenco(dopo(O, "\"wind_speed_10m\":"), ORE, 0, 120, v);
    for (int i = 0; i < ORE; i++) s.m.vento2[i] = i < n ? (uint8_t)lroundf(v[i] * 2) : 0;
    n = elenco(dopo(O, "\"wind_direction_10m\":"), ORE, 0, 360, v);
    for (int i = 0; i < ORE; i++) s.m.dir2[i] = i < n ? (uint8_t)(lroundf(v[i] / 2) % 180) : 0;
    const char* p = dopo(O, "\"time\":[\"");
    s.m.ora0 = p && strlen(p) > 13 ? atoi(p + 11) : 0;
    s.m.inizio = adesso();
    s.m.nPrev = ORE;
  }
  return {true, t, vapore(t, u)};
}

// La stessa previsione secondo quattro servizi meteo: dove non sono d'accordo la fascia si allarga. Ogni 3 ore
void leggiModelli() {
  char url[260];
  snprintf(url, sizeof url,
    "https://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f&timeformat=unixtime&forecast_hours=48"
    "&hourly=temperature_2m&models=ecmwf_ifs025,icon_seamless,gfs_seamless,meteofrance_seamless", imp.lat, imp.lon);
  if (!scarica(url, 6900)) return;
  float v[ORE];
  static int16_t bassa[ORE], alta[ORE];
  int k = 0;
  for (const char* p = risposta; (p = strstr(p, "\"temperature_2m_")); ) {
    p = strstr(p, "\":"); if (!p) break;
    p += 2;
    if (*p != '[' || elenco(p + 1, ORE, -40, 55, v) < ORE) continue;       // unita' di misura, oppure serie incompleta
    for (int i = 0; i < ORE; i++) {
      int16_t d = (int16_t)lroundf(v[i] * 10);
      if (!k || d < bassa[i]) bassa[i] = d;
      if (!k || d > alta[i]) alta[i] = d;
    }
    k++;
  }
  if (k < 2) return;                      // da soli non dicono niente sull'incertezza: resta la fascia di prima
  memcpy(s.m.bassa, bassa, sizeof bassa); memcpy(s.m.alta, alta, sizeof alta);
  s.m.oraFascia = adesso() / 3600;
}

Lettura leggiMetNorway() {                // chiede un contatto a chi usa il servizio: senza email si salta
  if (strlen(imp.email) == 0) return {false, 0, 0};
  char url[120];
  snprintf(url, sizeof url, "https://api.met.no/weatherapi/locationforecast/2.0/compact?lat=%.2f&lon=%.2f", imp.lat, imp.lon);
  float t, u;
  const char* I = "\"timeseries\":";
  if (!scarica(url, 3500) || !numero(dopo(I, "\"air_temperature\":"), -40, 50, t) ||
      !numero(dopo(I, "\"relative_humidity\":"), 1, 100, u)) return {false, 0, 0};
  return {true, t, vapore(t, u)};
}

// Una richiesta sola: le ultime 50 misure della centralina, dalla piu' recente. Di ogni sostanza vale la prima che si incontra
void centralina(const char* const* sostanze, float* v) {
  char url[150];
  snprintf(url, sizeof url, "https://api.luchtmeetnet.nl/open_api/stations/%s/measurements?page=1&order=timestamp_measured&order_direction=desc", imp.aria);
  if (!scarica(url, 6900)) return;
  char* p = strstr(risposta, "\"data\":");
  while (p && (p = strchr(p, '{'))) {
    char* fine = strchr(p, '}');
    if (!fine) break;                     // ultima misura arrivata a meta'
    *fine = 0;
    const char* f = strstr(p, "\"formula\":"); const char* q = strstr(p, "\"value\":"); const char* t = strstr(p, "\"timestamp_measured\":");
    char nome[8]; float x;
    if (f && (f = strchr(f + 10, '"'))) {
      copiaFinoA(nome, sizeof nome, f + 1, '"');
      for (int i = 0; i < 4; i++)
        if (v[i] != v[i] && !strcmp(nome, sostanze[i]) && q && numero(q + 8, -20, 2000, x) && (!s.oraOk || (t && minutiFa(t + 21, true) <= 360)))
          v[i] = x < 0 ? 0 : x;           // vicino allo zero lo strumento puo' dare valori negativi
    }
    p = fine + 1;
  }
}
void leggiPolveri() {                     // misure della centralina; quello che non misura lo da' il modello europeo CAMS
  static const char* const F[] = {"PM25", "PM10", "NO2", "O3"};
  static const char* const K[] = {"\"pm2_5\":", "\"pm10\":", "\"nitrogen_dioxide\":", "\"ozone\":"};
  float v[4] = {NAN, NAN, NAN, NAN};
  if (strlen(imp.aria)) centralina(F, v);
  bool tutti = true;
  for (float x : v) if (x != x) tutti = false;
  if (!tutti && !interrotto()) {
    char url[210];
    snprintf(url, sizeof url, "https://air-quality-api.open-meteo.com/v1/air-quality?latitude=%.2f&longitude=%.2f&current=pm2_5,pm10,nitrogen_dioxide,ozone", imp.lat, imp.lon);
    if (scarica(url, 1500)) for (int i = 0; i < 4; i++) { float x; if (v[i] != v[i] && numero(dopo("\"current\":{", K[i]), 0, 2000, x)) v[i] = x; }
  }
  if (v[0] != v[0]) return;
  s.m.pm25 = v[0]; s.m.pm10 = v[1]; s.m.no2 = v[2]; s.m.o3 = v[3]; s.m.quandoPm = adesso();
}

// Pioggia delle prossime 2 ore. In Olanda e dintorni il radar di Buienradar, ogni 5 minuti: righe "077|15:05", con
// mm/h = 10^((valore - 109) / 32). Altrove, o se non risponde, Open-Meteo ogni 15 minuti, meno preciso
bool leggiRadar() {
  if (imp.lat < 49.6f || imp.lat > 54.7f || imp.lon < 1 || imp.lon > 9.9f || !s.oraOk) return false;
  char url[110];
  snprintf(url, sizeof url, "https://gpsgadget.buienradar.nl/data/raintext/?lat=%.2f&lon=%.2f", imp.lat, imp.lon);
  if (!scarica(url, 600)) return false;
  uint8_t mm[24] = {0}; int n = 0, primo = 0;
  for (const char* p = risposta; p && *p && n < 24;) {
    char* f;
    long v = strtol(p, &f, 10); if (f == p || *f != '|' || v < 0 || v > 255) break;
    p = f + 1;
    long h = strtol(p, &f, 10); if (f == p || *f != ':' || h < 0 || h > 23) break;
    p = f + 1;
    long m = strtol(p, &f, 10); if (f == p || m < 0 || m > 59) break;
    if (!n) primo = h * 60 + m;
    float x = v ? powf(10, (v - 109) / 32.0f) : 0;
    mm[n++] = x < 0.05f ? 0 : (uint8_t)fminf(lroundf(x * 10), 255);
    p = strchr(f, '\n'); if (p) p++;
  }
  if (n < 18) return false;
  time_t o = (time_t)adesso(); struct tm l;
  localtime_r(&o, &l);
  int d = primo - (l.tm_hour * 60 + l.tm_min);     // minuti da adesso alla prima barra, anche a cavallo della mezzanotte
  if (d > 720) d -= 1440;
  if (d < -720) d += 1440;
  if (d < -30 || d > 15) return false;
  memcpy(s.m.mmh10, mm, sizeof mm);
  s.m.nPioggia = n;
  s.m.inizioPioggia = (adesso() / 60 + (d > 0 ? 0 : d)) * 60;
  return true;
}
bool leggiQuarti() {
  char url[190];
  snprintf(url, sizeof url, "https://api.open-meteo.com/v1/forecast?latitude=%.2f&longitude=%.2f&timeformat=unixtime&minutely_15=precipitation&forecast_minutely_15=9", imp.lat, imp.lon);
  const char* Q = "\"minutely_15\":{";
  float v[9];
  if (!scarica(url, 1500)) return false;
  const char* p = dopo(Q, "\"time\":[");
  if (!p || elenco(dopo(Q, "\"precipitation\":"), 9, 0, 100, v) < 9) return false;
  int64_t t0 = strtoul(p, nullptr, 10);
  if (t0 > adesso() + 1800 || t0 < adesso() - 1800) return false;
  for (int i = 0; i < 24; i++) s.m.mmh10[i] = (uint8_t)fminf(lroundf(v[i / 3 + 1] * 40), 255);   // ogni valore e' la somma del quarto d'ora prima
  s.m.nPioggia = 24;
  s.m.inizioPioggia = t0;
  return true;
}
bool leggiPioggia() {
  if (!leggiRadar() && (interrotto() || !leggiQuarti())) return false;
  s.m.quandoPioggia = adesso();
  return true;
}

float centrale(float* v, int n) {
  for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) if (v[j] < v[i]) { float x = v[i]; v[i] = v[j]; v[j] = x; }
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

void aggiornaMeteo() {                    // con il Wi-Fi gia' acceso
  Lettura om = leggiOpenMeteo();          // per prima: da' anche altitudine e fuso orario
  if (imp.cerca) trovaZona();
  Lettura l[FONTI] = {leggiStazione(), leggiAeroporto(), om, leggiMetNorway()};
  static const float PESO[FONTI] = {2, 1, 1, 1};
  float v[FONTI]; int n = 0;
  for (int i = 0; i < FONTI; i++) { s.m.fonte[i] = l[i].ok ? l[i].t : NAN; if (l[i].ok) v[n++] = l[i].t; }
  if (n) {
    float c = centrale(v, n), st = 0, se = 0, sp = 0, mi = 99, ma = -99; int k = 0;
    for (int i = 0; i < FONTI; i++) if (l[i].ok && (n < 3 || fabsf(l[i].t - c) <= 3)) {
      st += PESO[i] * l[i].t; se += PESO[i] * l[i].e; sp += PESO[i]; k++;
      mi = fminf(mi, l[i].t); ma = fmaxf(ma, l[i].t);
    }
    if (k) {
      s.m.t = st / sp;
      s.m.ur = umiditaDa(s.m.t, se / sp);
      s.m.scarto = (ma - mi) / 2;
      s.m.nFonti = k;
      s.m.quando = adesso();
    }
  }
  leggiPioggia();                         // per la principale: una volta all'ora, insieme al resto
  if (om.ok && adesso() / 3600 - s.m.oraFascia >= 3) leggiModelli();
  if (!s.m.quandoPm || adesso() - s.m.quandoPm > 3 * 3600 - 300) leggiPolveri();
}

bool esterno() { return s.m.nFonti && adesso() - s.m.quando < 4 * 3600; }        // valido per 4 ore
// Temperatura esterna per il grafico: se il dato e' vecchio (di notte) si segue l'andamento delle previsioni orarie
float fuoriOra() {
  float da = (s.m.quando - s.m.inizio) / 3600.0f, a = (adesso() - s.m.inizio) / 3600.0f;
  if (!s.m.nPrev || a - da < 1.25f || da < 0 || a > 22) return s.m.t;
  auto prev = [](float h) { int i = (int)h; return (s.m.prev[i] + (s.m.prev[i + 1] - s.m.prev[i]) * (h - i)) / 10.0f; };
  return s.m.t + prev(a) - prev(da);
}

// ---------- Notte ----------
// Nessuno guarda: lo schermo resta fermo e il meteo si legge una volta sola. Le misure continuano ogni 5 minuti
// Un tocco la sospende per mezz'ora: chi usa il monitor lo trova come di giorno
RTC_DATA_ATTR bool eraNotte = false;
RTC_DATA_ATTR int64_t svegliFino = 0;
bool notte() {
  if (!s.oraOk || NOTTE_DALLE == NOTTE_ALLE) return false;
  time_t o = (time_t)adesso(); struct tm t;
  localtime_r(&o, &t);
  return NOTTE_DALLE < NOTTE_ALLE ? t.tm_hour >= NOTTE_DALLE && t.tm_hour < NOTTE_ALLE
                                  : t.tm_hour >= NOTTE_DALLE || t.tm_hour < NOTTE_ALLE;
}
bool tuttiDormono() { return notte() && (adesso() >= svegliFino || svegliFino - adesso() > 1800); }
bool polveri() { return s.m.quandoPm && adesso() - s.m.quandoPm < 8 * 3600; }

// ---------- Rete ----------
void copia(char* d, size_t n, const char* f) { snprintf(d, n, "%s", f); }
// Le ultime reti usate, la piu' recente per prima: ognuna con la sua stanza, posizione e stazioni meteo
constexpr int N_RETI = 5;
Impostazioni note[N_RETI]; int nNote = 0;
void leggiReti() {
  Preferences p;
  nNote = 0;
  if (!p.begin("impost", true)) return;
  size_t n = p.getBytesLength("reti");
  if (n && n <= sizeof note && n % sizeof(Impostazioni) == 0 && p.getBytes("reti", note, sizeof note) == n) nNote = n / sizeof(Impostazioni);
  p.end();
  for (int i = 0; i < nNote; i++) if (note[i].firma != FIRMA_IMP) nNote = 0;
}
int cercaNota(const char* ssid) { for (int i = 0; i < nNote; i++) if (!strcmp(note[i].ssid, ssid)) return i; return -1; }
void salvaImpostazioni() {
  leggiReti();
  if (strlen(imp.ssid)) {
    int k = cercaNota(imp.ssid);
    if (k < 0) k = nNote < N_RETI ? nNote++ : N_RETI - 1;   // piena: esce la meno usata
    for (; k > 0; k--) note[k] = note[k - 1];
    note[0] = imp;
  }
  Preferences p;
  if (!p.begin("impost", false)) return;
  p.putBytes("scelte", &imp, sizeof imp);
  if (nNote) p.putBytes("reti", note, nNote * sizeof(Impostazioni));
  p.end();
}
void caricaImpostazioni() {               // se non c'e' nulla di salvato valgono i valori di config.h
  Preferences p;
  bool ok = false;
  if (p.begin("impost", true)) {
    ok = p.getBytesLength("scelte") == sizeof imp && p.getBytes("scelte", &imp, sizeof imp) == sizeof imp && imp.firma == FIRMA_IMP;
    p.end();
  }
  if (ok) return;
  memset(&imp, 0, sizeof imp);
  imp.firma = FIRMA_IMP;
  copia(imp.ssid, sizeof imp.ssid, WIFI_SSID);
  copia(imp.pass, sizeof imp.pass, WIFI_PASSWORD);
  copia(imp.stanza, sizeof imp.stanza, NOME_STANZA);
  copia(imp.email, sizeof imp.email, CONTATTO_EMAIL);
  copia(imp.citta, sizeof imp.citta, NOME_CITTA);
  copia(imp.stazione, sizeof imp.stazione, STAZIONE_METEO);
  copia(imp.aeroporto, sizeof imp.aeroporto, AEROPORTO);
  copia(imp.aria, sizeof imp.aria, STAZIONE_ARIA);
  imp.lat = LATITUDINE; imp.lon = LONGITUDINE; imp.quota = ALTITUDINE_M;
}

// Il router usato l'ultima volta: cercarlo subito sul suo canale evita di ascoltarli tutti
RTC_DATA_ATTR struct { char ssid[33]; uint8_t mac[6], canale; } router = {};
bool aspettaRete(uint32_t ms) {
  for (uint32_t t0 = millis(); WiFi.status() != WL_CONNECTED && millis() - t0 < ms && !interrotto();) delay(20);
  return WiFi.status() == WL_CONNECTED;
}
bool connetti() {
  inizioRete = millis(); muti = 0; oraVista = false;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  if (router.canale && !strcmp(router.ssid, imp.ssid)) {
    WiFi.begin(imp.ssid, imp.pass, router.canale, router.mac);
    if (aspettaRete(4000)) return true;
    if (interrotto()) return false;
    router.canale = 0;                    // spento, spostato o su un altro canale: ricerca normale
    WiFi.disconnect(true);
    WiFi.mode(WIFI_STA);
  }
  WiFi.begin(imp.ssid, imp.pass);
  if (!aspettaRete(12000)) return false;
  const uint8_t* mac = WiFi.BSSID();
  if (mac) {
    snprintf(router.ssid, sizeof router.ssid, "%s", imp.ssid);
    memcpy(router.mac, mac, sizeof router.mac);
    router.canale = (uint8_t)WiFi.channel();
  }
  return true;
}
void ricordaVicine(int n);
void trovaPosizione(bool muto = false);
// La rete di prima non risponde: se intorno ce n'e' un'altra gia' usata si passa a quella, con la sua stanza e il suo meteo
bool cambiaRete() {
  leggiReti();
  if (nNote < 2) return false;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks(), prove = 0;
  const Impostazioni prima = imp;
  for (int i = 0; i < n && prove < 2; i++) {                // gia' in ordine di segnale
    int k = cercaNota(WiFi.SSID(i).c_str());
    if (k < 0 || !strcmp(note[k].ssid, prima.ssid) || !strcmp(note[k].ssid, imp.ssid)) continue;
    ricordaVicine(n);
    imp = note[k];
    if (strlen(prima.email)) copia(imp.email, sizeof imp.email, prima.email);
    prove++;
    if (connetti()) {
      const Impostazioni nuova = imp;
      imp = prima; scordaFuori(nuova.lat, nuova.lon); imp = nuova;
      s.dovEro = true;
      salvaImpostazioni();
      return true;
    }
    WiFi.disconnect(true);
    n = WiFi.scanNetworks();
  }
  imp = prima;
  return false;
}

void sincronizzaOra() {                   // solo se Open-Meteo non l'ha data
  int64_t prima = adesso();
  uint32_t t0 = millis();
  sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
  configTzTime(fusoTesto, "europe.pool.ntp.org", "pool.ntp.org");
  // Si aspetta la risposta vera: guardare solo se l'ora e' plausibile direbbe di si' anche con l'orologio che va avanti da ieri
  while (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) { if (millis() - t0 > 9000) return; delay(20); }   // prima di chiedere aspetta da solo fino a 5 secondi
  if (adesso() < ORA_MINIMA) return;
  s.prossimo += adesso() - prima - (millis() - t0) / 1000;   // la prossima misura si sposta insieme all'orologio
  s.oraOk = true; regolaOra = false;
}

void annuncia(const char* id, const char* nome, const char* unita, const char* classe) {
  char tema[96], msg[420], cls[48] = "";
  if (classe[0]) snprintf(cls, sizeof cls, "\"dev_cla\":\"%s\",", classe);
  snprintf(tema, sizeof tema, "homeassistant/sensor/monitor_aria/%s/config", id);
  snprintf(msg, sizeof msg,
    "{\"name\":\"%s\",\"uniq_id\":\"monitor_aria_%s\",\"stat_t\":\"monitor_aria/stato\","
    "\"val_tpl\":\"{{ value_json.%s }}\",\"unit_of_meas\":\"%s\",%s\"stat_cla\":\"measurement\","
    "\"exp_aft\":5400,\"dev\":{\"ids\":[\"monitor_aria\"],\"name\":\"Air monitor\"}}",
    nome, id, id, unita, cls);
  mqtt.publish(tema, msg, true);
}

void inviaMqtt() {
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(700);
  if (!mqtt.connect("monitor_aria", MQTT_USER, MQTT_PASSWORD)) { LOG("MQTT: errore\n"); return; }
  if (s.ciclo % (WIFI_OGNI_CICLI * 48) == 0) {
    annuncia("co2",   "CO2",         "ppm",        "carbon_dioxide");
    annuncia("temp",  "Temperature", "\\u00b0C",   "temperature");
    annuncia("umid",  "Humidity",     "%",          "humidity");
    annuncia("batt",  "Battery",    "%",          "battery");
  }
  char msg[160];
  snprintf(msg, sizeof msg, "{\"co2\":%u,\"temp\":%.1f,\"umid\":%.0f,\"batt\":%d}",
    s.co2, s.temp, s.umid, livello());
  mqtt.publish("monitor_aria/stato", msg, true);
  mqtt.loop(); delay(50);
  mqtt.disconnect();
}

// Router spento o senza internet: ogni tentativo costa quasi come un'ora di misure, quindi si diradano: 30 minuti, poi 1 ora, poi 2
bool retePausa() {
  int passo = salute.reteKo < 2 ? 1 : salute.reteKo < 5 ? 2 : 4;
  return s.ciclo / WIFI_OGNI_CICLI % passo != 0;
}
bool radioRischiosa() { return !s.inCarica && s.batt > 2.5f && s.batt < 3.45f; }   // quasi scarica: il Wi-Fi potrebbe spegnere la scheda
void usaRete(bool subito = false) {       // subito: non conta la pausa dopo i tentativi falliti
  if (strlen(imp.ssid) == 0 || radioRischiosa()) return;
  // Senza Home Assistant la mezz'ora serve solo a ritentare un meteo mancato: se il dato e' fresco si risparmia batteria
  if (!s.dovEro && !strlen(MQTT_HOST) && s.reteOk && s.oraOk && s.ciclo % METEO_OGNI_CICLI && s.m.nFonti && adesso() - s.m.quando < 45 * 60) return;
  if (!s.dovEro && !strlen(MQTT_HOST) && tuttiDormono() && s.m.nFonti && adesso() - s.m.quando < 225 * 60) return;
  if (!subito && retePausa()) return;
  velocita(VELOCE);
  salute.inRete = true;
  s.reteOk = connetti() || cambiaRete();
  if (s.reteOk) {
    if (s.dovEro) {                       // riacceso o passato a un'altra rete: il posto puo' essere cambiato
      ricordaVicine(WiFi.scanNetworks());
      trovaPosizione(true);
      salvaImpostazioni();
      s.dovEro = false;
    }
    if (s.ciclo % METEO_OGNI_CICLI == 0 || !esterno() || adesso() - s.m.quando >= 45 * 60) aggiornaMeteo();
    if (!oraVista && (!s.oraOk || regolaOra || s.ciclo % 288 == 0)) sincronizzaOra();
    if (strlen(MQTT_HOST)) inviaMqtt();
  } else LOG("Wi-Fi: non connesso\n");
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  salute.inRete = false;
  if (s.reteOk && (strlen(MQTT_HOST) || adesso() - s.m.quando < 3600)) salute.reteKo = 0;
  else if (salute.reteKo < 250) salute.reteKo++;
  if (!inUso) velocita(LENTO);
}

// Di notte il meteo riposa: se qualcuno tocca il pulsante e il dato ha piu' di un'ora, si aggiorna in quel momento.
// Se intanto arriva un altro tocco ci si ferma, si risponde e si riprova alla prossima pausa
bool meteoVecchio() { return notte() && !radioRischiosa() && strlen(imp.ssid) && !imp.cerca && adesso() - s.m.quando > 3600; }
bool alTocco(bool soloPioggia) {           // true = dati nuovi
  riposaSchermo();
  velocita(VELOCE);
  const Meteo prima = s.m;
  cede = true;
  salute.inRete = true;
  bool ok = connetti();
  if (ok) salute.reteKo = 0; else if (!soloPioggia && !interrotto() && salute.reteKo < 250) salute.reteKo++;
  if (ok) { if (soloPioggia) ok = leggiPioggia(); else aggiornaMeteo(); }
  if (interrotto()) { s.m = prima; ok = false; }   // letto a meta': si tiene quello di prima
  cede = false;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  salute.inRete = false;
  if (!inUso) velocita(LENTO);
  return ok && (soloPioggia || s.m.quando != prima.quando);
}
bool pioggiaVecchia() { return strlen(imp.ssid) && adesso() - s.m.quandoPioggia > 240; }

// ---------- Schermo ----------
uint16_t leggiUtf8(const char*& p) {
  uint8_t c = *p++;
  if (c < 0x80) return c;
  if ((c & 0xE0) == 0xC0) { uint16_t v = (c & 0x1F) << 6; if (*p) v |= *p++ & 0x3F; return v; }
  uint16_t v = (c & 0x0F) << 12; if (*p) v |= (*p++ & 0x3F) << 6; if (*p) v |= *p++ & 0x3F; return v;
}
const Glifo* glifo(const Font& f, uint16_t cod) {
  for (int i = 0; i < f.n; i++) if (f.g[i].cod == cod) return &f.g[i];
  return nullptr;
}
int larghezza(const Font& f, const char* t) {
  int w = 0;
  while (*t) if (const Glifo* g = glifo(f, leggiUtf8(t))) w += g->passo;
  return w;
}
int scrivi(int x, int y, const Font& f, const char* t, bool bianco = false) {   // y = linea di base
  while (*t) {
    const Glifo* g = glifo(f, leggiUtf8(t));
    if (!g) continue;
    if (g->w) display.drawBitmap(x + g->x, y + g->y, f.bit + g->dove, g->w, g->h, bianco ? GxEPD_WHITE : GxEPD_BLACK);
    x += g->passo;
  }
  return x;
}
void scriviDx(int x, int y, const Font& f, const char* t, bool bianco = false) { scrivi(x - larghezza(f, t), y, f, t, bianco); }
void scriviC(int x, int y, const Font& f, const char* t, bool bianco = false) { scrivi(x - larghezza(f, t) / 2, y, f, t, bianco); }

// ---------- Memoria permanente ----------
// Lo storico ha una zona sua, separata dalle impostazioni: li' c'e' sempre posto, e se si rovina si perde solo lui
bool apriStorico(Preferences& p, bool sola) {
  const char* Z = "storia";
  if (!esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, Z)) return p.begin("aria", sola);
  if (p.begin("aria", sola, Z)) return true;
  return !sola && nvs_flash_erase_partition(Z) == ESP_OK && p.begin("aria", false, Z);   // illeggibile: si ricomincia da vuota
}
void salvaStorico() {                     // flash interna: resta anche senza batteria
  s.salvato = s.oraOk ? adesso() : 0;
  Preferences p;
  if (!apriStorico(p, false)) return;
  if (p.putBytes("stato", &s, sizeof s) != sizeof s) LOG("Salvataggio non riuscito\n");
  p.end();
}

void aggiungiPunto(Punto v) {
  s.giorno[s.iGiorno] = v;
  s.iGiorno = (s.iGiorno + 1) % N_GIORNO; if (s.nGiorno < N_GIORNO) s.nGiorno++;
}
void aggiungiOra(Ora v) {
  s.sett[s.iSett] = v;
  s.iSett = (s.iSett + 1) % N_SETT; if (s.nSett < N_SETT) s.nSett++;
}

bool recuperaStorico() {                  // solo dopo un'accensione da zero
  Preferences p;
  if (!apriStorico(p, true)) return false;
  bool ok = p.getBytesLength("stato") == sizeof s && p.getBytes("stato", &s, sizeof s) == sizeof s && s.firma == FIRMA;
  p.end();
  if (!ok || s.iGiorno >= N_GIORNO || s.nGiorno > N_GIORNO || s.iSett >= N_SETT || s.nSett > N_SETT || s.nSomma >= 12) return false;
  s.reteOk = false;
  s.pagina = s.cicliPagina = s.parziali = s.cicliDaDisegno = 0;
  s.prossimo = 0;
  return true;
}

void segnaInterruzione() {                // lascia nel grafico il vuoto giusto
  int64_t fermo = s.salvato > 0 && s.oraOk ? adesso() - s.salvato : CICLO_SECONDI;
  if (fermo < CICLO_SECONDI) fermo = CICLO_SECONDI;
  uint32_t punti = (uint32_t)(fermo / CICLO_SECONDI), ore = (uint32_t)(fermo / 3600);
  for (uint32_t i = 0; i < punti && i < (uint32_t)N_GIORNO; i++) aggiungiPunto({0, 0, 0, 0, SENZA_CLIMA});
  for (uint32_t i = 0; i < ore && i < (uint32_t)N_SETT; i++) aggiungiOra({0, 0, 0, 0, 0, SENZA_CLIMA});
  s.ciclo += punti;
}

// ---------- Analisi ----------
struct Riassunto { uint16_t mi, ma, media; int oltre; int tMin, tMax, uMin, uMax; };
Riassunto riassumi() {                    // sulle ultime 24 ore
  Riassunto r = {65535, 0, 0, 0, 9999, -9999, 100, 0};
  uint32_t somma = 0; int alti = 0, n = 0;
  for (int i = 0; i < s.nGiorno; i++) {
    Punto p = pg(i);
    if (!p.co2) continue;
    n++;
    somma += p.co2; if (p.co2 >= 1000) alti++;
    if (p.co2 < r.mi) r.mi = p.co2;
    if (p.co2 > r.ma) r.ma = p.co2;
    if (p.ur == SENZA_CLIMA) continue;
    if (p.t10 < r.tMin) r.tMin = p.t10;
    if (p.t10 > r.tMax) r.tMax = p.t10;
    if (p.ur < r.uMin) r.uMin = p.ur;
    if (p.ur > r.uMax) r.uMax = p.ur;
  }
  if (n) { r.media = somma / n; r.oltre = alti * 100 / n; }
  else r = {0, 0, 0, 0, 0, 0, 0, 0};
  return r;
}

float pendenza() {                        // ppm all'ora, sugli ultimi 30 minuti
  if (s.nGiorno < 7) return 0;
  float sx = 0, sy = 0, sxy = 0, sxx = 0;
  for (int k = 0; k < 7; k++) {
    float x = k / 12.0f, y = pg(s.nGiorno - 7 + k).co2;
    if (y == 0) return 0;
    sx += x; sy += y; sxy += x * y; sxx += x * x;
  }
  return (7 * sxy - sx * sy) / (7 * sxx - sx * sx);
}

bool cE(int i, int cap) { return cap == N_SETT ? ps(i).media > 0 : pg(i).co2 > 0; }

bool climaE(int i, int cap) { return cE(i, cap) && (cap == N_SETT ? ps(i).ur : pg(i).ur) != SENZA_CLIMA; }
bool fuoriE(int i, int cap) { return cE(i, cap) && (cap == N_SETT ? ps(i).ue : pg(i).ue) != SENZA_CLIMA; }

int minutiA(int soglia) {                 // -1 = non prevedibile
  float p = pendenza();
  if (s.co2 >= soglia || p < 40) return -1;
  float m = (soglia - s.co2) / p * 60;
  return m <= 240 ? (int)m : -1;
}

void cercaRicambio() {                    // calo rapido = finestra aperta
  if (s.nGiorno < 4) return;
  int prima = pg(s.nGiorno - 4).co2, ora = s.co2;
  if (!prima || prima - ora < 150) return;
  s.cicloAria = s.ciclo;
}



void durata(char* b, size_t n, uint32_t cicli) {
  uint32_t m = cicli * CICLO_SECONDI / 60;
  if (m < 60) snprintf(b, n, "%u min", (unsigned)m);
  else if (m < 2880) snprintf(b, n, "%u h", (unsigned)(m / 60));
  else snprintf(b, n, "%u days", (unsigned)(m / 1440));
}

void tempo(char* b, size_t n, int minuti) {
  if (minuti < 60) snprintf(b, n, "%d min", minuti);
  else snprintf(b, n, "%d h %02d min", minuti / 60, minuti % 60);
}

// ---------- Grafici ----------
constexpr int SX = 16, DX = 384;          // margini

// Grigio ottenuto con puntini regolari: 1 pixel nero su 8
void grigio(int x, int y0, int y1) { for (int y = y0; y < y1; y++) if ((x % 4 == 0 && y % 4 == 0) || (x % 4 == 2 && y % 4 == 2)) display.drawPixel(x, y, GxEPD_BLACK); }
void retino(int x, int y, int w, int h) {  // piu' scuro: 1 pixel su 4
  for (int j = y; j < y + h; j++) for (int i = x; i < x + w; i++) if (j % 2 == 0 && (i + j) % 4 == 0) display.drawPixel(i, j, GxEPD_BLACK);
}
void puntini(int x, int y, int w) { for (int i = 0; i < w; i += 5) display.drawPixel(x + i, y, GxEPD_BLACK); }

struct Riquadro { int x, y, w, h, mi, ma; };
int altezza(const Riquadro& q, float v) {
  v = v < q.mi ? q.mi : v > q.ma ? q.ma : v;
  return q.y + q.h - 1 - (int)lroundf((v - q.mi) * (q.h - 1) / (q.ma - q.mi));
}

// Curva continua, con spessore costante e ombra sotto; dove mancano dati resta vuota
template <class F>
void curva(const Riquadro& q, int n, int cap, F val, int spessore, bool ombra, bool (*valido)(int, int) = cE) {
  int prima = -1;
  for (int px = 0; px < q.w; px++) {
    float i = (float)px * (cap - 1) / (q.w - 1) - (cap - n);
    int a = (int)floorf(i), b = a + 1;
    if (a < 0 || a >= n || !valido(a, cap)) { prima = -1; continue; }
    float v = val(a), k = i - a;
    if (k > 0.01f) { if (b >= n || !valido(b, cap)) { prima = -1; continue; } v += (val(b) - v) * k; }
    int y = altezza(q, v), y0 = y, y1 = y;
    if (prima >= 0) { if (prima < y) y0 = prima + 1; else if (prima > y) y1 = prima - 1; }
    if (ombra) grigio(q.x + px, y1 + spessore, q.y + q.h);
    display.drawFastVLine(q.x + px, y0 - spessore / 2, y1 - y0 + spessore, GxEPD_BLACK);
    prima = y;
  }
}

void pillola(int x, int y, const char* t, bool piena = true) {
  int w = larghezza(F_T, t) + 24;
  display.fillRoundRect(x, y, w, 28, 14, GxEPD_BLACK);
  if (!piena) display.fillRoundRect(x + 2, y + 2, w - 4, 24, 12, GxEPD_WHITE);
  scrivi(x + 12, y + 20, F_T, t, piena);
}

void batteria(int x, int y, int pc, bool carica) {   // il numero sta nel simbolo: pieno, oppure solo contorno quando e' da ricaricare
  bool piena = carica || pc > BATTERIA_AVVISO;
  int w = carica ? 44 : 34; x += 34 - w;  // in carica si allarga a sinistra per il fulmine
  display.fillRoundRect(x, y, w, 17, 5, GxEPD_BLACK);
  display.fillRect(x + w + 1, y + 5, 2, 7, GxEPD_BLACK);
  if (!piena) display.fillRoundRect(x + 2, y + 2, w - 4, 13, 3, GxEPD_WHITE);
  if (carica) {
    for (int i = 0; i < 5; i++) { display.drawFastHLine(x + 10 - i, y + 3 + i, 2, GxEPD_WHITE); display.drawFastHLine(x + 9 - i, y + 9 + i, 2, GxEPD_WHITE); }
    display.fillRect(x + 5, y + 7, 7, 2, GxEPD_WHITE);
  }
  char b[8]; snprintf(b, sizeof b, "%d", pc);
  scriviC(carica ? x + 27 : x + 17, y + 13, F_XS, b, piena);
}

void testata(const char* titolo, const char* periodo = nullptr) {
  int x = scrivi(SX, 28, F_T, titolo);
  if (periodo) scrivi(x + 9, 28, F_S, periodo);
  // Sulla principale la batteria compare solo quando conta; la percentuale e' sempre in Status
  bool conBatteria = s.pagina != 0 || s.inCarica || livello() <= 20;
  if (conBatteria) batteria(DX - 37, 13, livello(), s.inCarica);
  struct tm t;
  if (s.oraOk && getLocalTime(&t, 10)) {
    char ora[24]; snprintf(ora, sizeof ora, "Updated %02d:%02d", t.tm_hour % 24, t.tm_min % 60);
    int dx = !conBatteria ? DX : DX - (s.inCarica ? 60 : 50);
    bool intera = s.pagina == 0 && dx - larghezza(F_S, ora) > x + 14;   // con un nome lungo, o nelle altre schermate, solo l'ora
    scriviDx(dx, 28, F_S, intera ? ora : ora + 8);
  }
  if (dietroMenu) return;                 // in basso il menu scrive come si usa
  int quante = s.pagina < PAGINE ? PAGINE : s.pagina >= STORICO ? STORICI : 0, questa = s.pagina < PAGINE ? s.pagina : s.pagina - STORICO;
  for (int i = 0, px = 200 - (quante * 11 + 9) / 2; i < quante; i++) {   // indicatore di pagina
    if (i == questa) { display.fillRoundRect(px, 287, 16, 5, 2, GxEPD_BLACK); px += 22; }
    else { display.fillCircle(px + 2, 289, 2, GxEPD_BLACK); px += 11; }
  }
  // Che cosa fa qui la pressione lunga. Compare solo mentre qualcuno usa il pulsante: a riposo la schermata resta pulita
  if (s.pagina >= STORICO) scrivi(SX, 293, F_XS, "History");
  if (inUso || guida) scriviDx(DX, 293, F_XS, s.pagina >= STORICO ? "Hold 1 s: main page" : "Hold 1 s: menu");
}

void voce(int x, int y, const char* nome, const char* valore) {
  scrivi(x, y, F_S, nome);
  scrivi(x, y + 27, F_M, valore);
}

int giorniRimasti() {                     // stima dal consumo dopo l'ultima ricarica, 0 = non ancora nota
  int pc = percentuale(s.batt), usata = percentuale(s.battCarica) - pc;
  uint32_t cicli = s.ciclo - s.cicloCarica;
  return usata >= 5 && cicli > 576 ? std::max(1, (int)(cicli / 288.0f * pc / usata)) : 0;
}

struct Consiglio { const char* titolo; char motivo[56]; };
bool daFare(const char* titolo) {          // questi informano soltanto: etichetta leggera
  for (const char* c : {"All good", "Warm", "Cool", "Dry air", "Humid"}) if (!strcmp(titolo, c)) return false;
  return true;
}
// Un consiglio entra a una soglia ed esce a un'altra: sul confine l'etichetta non va avanti e indietro
bool soglia(int bit, float v, float entra, float esce) {
  bool era = s.avvisi >> bit & 1, sopra = entra > esce, ora = sopra ? v >= (era ? esce : entra) : v <= (era ? esce : entra);
  s.avvisi = ora ? s.avvisi | 1 << bit : s.avvisi & ~(1 << bit);
  return ora;
}
// Muffa: nasce dove l'aria a contatto con la parete piu' fredda resta sopra l'80% di umidita'.
// La temperatura della parete si stima con il fattore 0,65, quello chiesto in Olanda alle case nuove: una casa vecchia puo' stare peggio.
// Si usa la media di 24 ore, perche' la muffa vuole tempo: una doccia o la cucina non contano. -1 = dati insufficienti
constexpr float FATTORE_PARETE = 0.65f;
float pareti(float t, float ur, float te) { return umiditaDa(te + FATTORE_PARETE * (t - te), vapore(t, ur)); }
float paretiMedia(float& te) {
  float st = 0, se = 0, sf = 0; int n = 0, nf = 0;
  for (int i = 0; i < s.nGiorno; i++) {
    Punto p = pg(i);
    if (p.co2 && p.ue != SENZA_CLIMA) { sf += p.te10 / 10.0f; nf++; }
    if (!p.co2 || p.ur == SENZA_CLIMA) continue;
    st += p.t10 / 10.0f; se += vapore(p.t10 / 10.0f, p.ur); n++;
  }
  if (n < 144 || nf < 6) return -1;       // almeno mezza giornata dentro e qualche ora fuori
  te = sf / nf;
  return umiditaDa(te + FATTORE_PARETE * (st / n - te), se / n);
}
// Mette insieme CO2, temperatura, umidita' e aria esterna
Consiglio consiglia() {
  Consiglio c = {"All good", ""};
  auto di = [&](const char* t, const char* f, float v = 0) { c.titolo = t; snprintf(c.motivo, sizeof c.motivo, f, v); };
  if (!s.scdOk) { di("Check sensor", s.climaOk ? "No CO₂ reading" : "No reading inside"); return c; }
  int pc = percentuale(s.batt), gg = giorniRimasti();
  if (pc <= BATTERIA_AVVISO && !s.inCarica && s.co2 < 1000) {   // l'aria viziata ha la precedenza
    if (gg > 0) snprintf(c.motivo, sizeof c.motivo, gg == 1 ? "About %d day left" : "About %d days left", gg);
    else snprintf(c.motivo, sizeof c.motivo, "Battery at %d%%", pc);
    c.titolo = "Charge soon";
    return c;
  }
  bool est = esterno(), smog = polveri() && s.m.pm25 > 35;
  float gi = grammi(s.temp, s.umid), ge = est ? grammi(s.m.t, s.m.ur) : 0, d = est ? s.m.t - s.temp : 0;
  bool moltaCo2 = soglia(0, s.co2, 1400, 1300), troppaCo2 = soglia(1, s.co2, 1000, 930), 
       tantaAcqua = soglia(2, s.umid, 70, 67),
       caldo = soglia(3, s.temp, 25.5f, 25), secco = soglia(4, s.umid, 34, 37), freddo = soglia(5, s.temp, 17.9f, 18.4f);
  float teMedia = 0, medie = paretiMedia(teMedia), ora = medie < 0 ? 0 : pareti(s.temp, s.umid, teMedia);
  // Serve la media alta, ma anche l'aria di adesso: appena arieggi l'avviso sparisce
  bool muffa = medie < 0 ? soglia(6, s.umid, 65, 62) : soglia(6, fminf(medie, ora), 80, 77), umido = muffa || tantaAcqua;
  if (moltaCo2) di("Open now", smog ? "Stale air, smog outside: 5 min" : "Very stale air");
  else if (troppaCo2) di("Air out", smog ? "Smog outside: 5 min are enough" : "5-10 minutes are enough");
  else if (muffa && medie >= 0) {
    bool aiuta = est && ge < gi - 1;
    di(aiuta ? "Mould risk" : "Humid", aiuta && smog ? "Cold walls near %.0f%%, but smog" : aiuta ? "Cold walls near %.0f%%: air out" : "Cold walls near %.0f%%", fminf(ora, 99));
  } else if (est && umido) {
    if (ge < gi - 1 && !smog) di("Open to dry", "Drier outside");
    else if (ge < gi - 1) di("Humid", "Drier outside, but smog: keep it short");
    else di("Humid", "It is no drier outside");
  } else if (umido) di("Humid", muffa ? "Mould risk above 65%%" : "Above 70%%");
  else if (est && caldo) {
    int fresca = -1, salto = s.m.nPrev ? std::max(0, (int)((adesso() - s.m.inizio) / 3600)) : 24;   // prima ora con almeno 2 gradi in meno
    for (int i = salto + 1; i < 24 && fresca < 0; i++) if (s.m.prev[i] / 10.0f < s.temp - 2) fresca = (s.m.ora0 + i) % 24;
    if (d >= -1.5f && fresca >= 0) di(d > 0.5f ? "Keep closed" : "Warm", "Open to cool from %02.0f:00", fresca);
    else if (d < -1.5f && !smog) di("Open to cool", "%.1f° cooler outside", -d);
    else if (d < -1.5f) di("Warm", "Cooler outside, but smog");
    else if (d > 0.5f) di("Keep closed", "%.1f° warmer outside", d);
    else di("Warm", "Outside is no cooler");
  } else if (secco) {
    if (est && ge < gi + 0.5f) di("Dry air", "Opening would dry it further"); else di("Dry air", "Below 35%%");
  } else if (freddo) {
    if (est && d > 1.5f) di("Open to warm", "%.1f° warmer outside", d); else di("Cool", "Below 18°");
  } else if (est) di("All good", d < 0 ? "%.1f° colder outside" : "%.1f° warmer outside", fabsf(d));
  else di("All good", strlen(imp.ssid) ? "Waiting for outdoor data" : "No Wi-Fi, no outdoor data");
  return c;
}

const char* cielo(int c) {
  return c == 0 ? "Clear" : c <= 2 ? "Partly cloudy" : c == 3 ? "Cloudy" : c <= 48 ? "Fog" : c <= 57 ? "Drizzle" : c <= 67 ? "Rain"
       : c <= 77 ? "Snow" : c <= 82 ? "Showers" : c <= 86 ? "Snow" : "Storm";
}
void tratto(int x0, int y0, int x1, int y1) { for (int i = 0; i < 2; i++) { display.drawLine(x0 + i, y0, x1 + i, y1, GxEPD_BLACK); display.drawLine(x0, y0 + i, x1, y1 + i, GxEPD_BLACK); } }
void nuvola(int x, int y, int r, int colore) {   // centro della nuvola, "r" allarga o stringe il contorno
  display.fillCircle(x - 9, y + 3, 7 + r, colore); display.fillCircle(x + 1, y - 3, 10 + r, colore); display.fillCircle(x + 11, y + 3, 7 + r, colore);
  display.fillRect(x - 9, y + 3, 21, 8 + r, colore);
}
void icona(int x, int y, int c, bool giorno) {   // 44 x 40 pixel, x e y sono il centro
  bool coperto = c >= 3, poco = c == 1 || c == 2;
  if (!coperto) {
    int sx = poco ? x + 9 : x, sy = poco ? y - 8 : y, r = poco ? 8 : 10;
    if (giorno) {
      display.fillCircle(sx, sy, r, GxEPD_BLACK); display.fillCircle(sx, sy, r - 3, GxEPD_WHITE);
      for (int k = 0; k < 8; k++) { float a = k * 0.7854f; tratto(sx + lroundf(cosf(a) * (r + 3)), sy + lroundf(sinf(a) * (r + 3)), sx + lroundf(cosf(a) * (r + 7)), sy + lroundf(sinf(a) * (r + 7))); }
    } else { display.fillCircle(sx, sy, r + 3, GxEPD_BLACK); display.fillCircle(sx + 6, sy - 4, r + 1, GxEPD_WHITE); }
  }
  if (!coperto && !poco) return;
  if (c == 45 || c == 48) { for (int k = 0; k < 4; k++) display.fillRoundRect(x - 18 + (k % 2) * 5, y - 12 + k * 8, 31, 3, 1, GxEPD_BLACK); return; }
  int ny = poco ? y + 5 : c > 3 ? y - 6 : y;
  nuvola(x - 1, ny, 2, GxEPD_WHITE); nuvola(x - 1, ny, 0, GxEPD_BLACK); nuvola(x - 1, ny, -3, GxEPD_WHITE);
  if (c > 50 && (c <= 67 || (c >= 80 && c <= 82))) for (int k = 0; k < 3; k++) tratto(x - 9 + k * 9, y + 10, x - 12 + k * 9, y + 17);
  else if ((c >= 71 && c <= 77) || c == 85 || c == 86) for (int k = 0; k < 3; k++) display.fillCircle(x - 10 + k * 9, y + 12 + (k % 2) * 4, 2, GxEPD_BLACK);
  else if (c >= 95) { tratto(x + 2, y + 6, x - 4, y + 13); tratto(x - 4, y + 13, x + 3, y + 13); tratto(x + 3, y + 13, x - 2, y + 20); }
}

void intervallo(char* b, size_t n, float a, float z) { snprintf(b, n, a <= -9.5f ? "%ld/%ld°" : "%ld / %ld°", lroundf(a), lroundf(z)); }
float decimi(float v) { return roundf(v * 10) / 10 + 0.0f; }   // niente "-0.0"

// Il sensore sbaglia di decine di ppm: si mostrano le decine, per difetto, cosi' 999 non diventa 1000 prima dell'avviso
unsigned decine(int ppm) { return ppm / 10 * 10; }

int gradi(int x, int y, float t) {        // intero grande, decimale piccolo
  char b[12];
  float a = roundf(fabsf(t) * 10) / 10;
  snprintf(b, sizeof b, "%s%d", t < 0 && a > 0 ? "-" : "", (int)a);
  x = scrivi(x, y, F_H, b);
  if (t > -9.95f) { snprintf(b, sizeof b, ".%d", (int)lroundf(a * 10) % 10); x = scrivi(x, y, F_L, b); }
  scrivi(t > -9.95f ? x - 27 : x, y - 33, F_L, "°");
  return x;
}

// ---------- Pagine ----------
// Stessa scala della pagina "Outdoor air": conta il peggiore dei quattro. "Good" = tutti sotto la linea dell'OMS
struct { const char *n, *cosa; float Meteo::*v; float lim; } const INQUINANTI[] = {{"PM2.5", "fine dust", &Meteo::pm25, 15}, {"PM10", "coarse dust", &Meteo::pm10, 45},
                                                                                   {"NO₂", "traffic", &Meteo::no2, 25}, {"Ozone", "sun, traffic", &Meteo::o3, 100}};
const char* qualitaFuori() {
  float q = 0;
  for (auto& i : INQUINANTI) if (float v = s.m.*i.v; v == v) q = fmaxf(q, v / i.lim);
  return q > 3.3f ? "Very poor" : q > 2 ? "Poor" : q > 1 ? "Moderate" : "Good";
}
int etaPioggia() { return s.m.nPioggia ? (int)((adesso() - s.m.inizioPioggia) / 300) : 99; }   // quante barre sono gia' passate
bool quandoPiove(char* b, size_t n, bool& piove) {   // prima pioggia nelle ore lette: quando inizia o, se piove gia', quando smette
  int e = etaPioggia(), i = e;
  if (e < 0 || e > 18 || s.m.nPioggia - e < 4) return false;   // letta da piu' di un'ora e mezza: non vale piu'
  while (i < s.m.nPioggia && !s.m.mmh10[i]) i++;
  if (i == s.m.nPioggia) return false;
  piove = i == e;
  if (piove) while (i < s.m.nPioggia && (s.m.mmh10[i] || (i + 1 < s.m.nPioggia && s.m.mmh10[i + 1]))) i++;   // 5 minuti asciutti non sono una fine
  if (i == s.m.nPioggia) { snprintf(b, n, "later"); return true; }
  time_t z = (time_t)(s.m.inizioPioggia + i * 300); struct tm l; localtime_r(&z, &l);
  snprintf(b, n, "%02d:%02d", l.tm_hour, l.tm_min);
  return true;
}
void paginaPrincipale() {
  char b[40];
  testata(imp.stanza);
  bool est = esterno();
  scrivi(SX, 58, F_S, s.inCarica ? "Inside, charging" : s.attesaCalore ? "Inside, settling" : "Inside");
  scrivi(212, 58, F_S, est || !s.scdOk ? "Outside" : "CO₂");
  display.drawFastVLine(199, 48, 130, GxEPD_BLACK);
  if (s.climaOk) gradi(SX - 3, 134, s.temp); else scrivi(SX, 134, F_H, "--");
  if (est) { gradi(209, 134, s.m.t); if (s.m.nPrev) icona(362, 161, s.m.codice, s.m.giorno); }
  else if (s.scdOk) { snprintf(b, sizeof b, "%u", decine(s.co2)); scrivi(209, 134, s.co2 < 1000 ? F_H : F_L, b); }
  else scrivi(212, 134, F_H, "--");
  int x;
  if (s.climaOk) snprintf(b, sizeof b, "%.0f%%", s.umid); else snprintf(b, sizeof b, "--");
  x = scrivi(SX, 172, F_M, b); scrivi(x + 7, 172, F_S, "humidity");
  if (est) snprintf(b, sizeof b, "%.0f%%", s.m.ur); else snprintf(b, sizeof b, "--");
  if (est || !s.scdOk) { x = scrivi(212, 172, F_M, b); scrivi(x + 7, 172, F_S, "humidity"); }
  else { x = scrivi(212, 172, F_M, "ppm"); scrivi(x + 7, 172, F_S, "max 1000"); }

  Consiglio c = consiglia();
  if (daFare(c.titolo) && !dietroMenu) {  // c'e' qualcosa da fare: fascia nera, si nota da lontano
    display.fillRect(0, 186, 400, 44, GxEPD_BLACK);
    scrivi(SX, 218, F_M, c.titolo, true);
    scriviDx(DX, 214, F_S, c.motivo, true);
  } else {
    pillola(SX, 190, c.titolo, dietroMenu && daFare(c.titolo));
    scriviDx(DX, 210, F_S, c.motivo);
    display.drawFastHLine(SX, 230, DX - SX, GxEPD_BLACK);
  }

  if (s.scdOk) snprintf(b, sizeof b, "%u", decine(s.co2)); else snprintf(b, sizeof b, "--");
  if (!est && s.scdOk) snprintf(b, sizeof b, "--");
  scrivi(SX, 248, F_S, est || !s.scdOk ? "CO₂" : "Outside");
  x = scrivi(SX, 275, F_M, b); if (s.scdOk && est) scrivi(x + 6, 275, F_S, "ppm");
  scrivi(136, 248, F_S, "Air outside");
  scrivi(136, 275, F_M, polveri() ? qualitaFuori() : "--");
  bool piove;
  if (quandoPiove(b, sizeof b, piove)) {
    scrivi(280, 248, F_S, piove ? "Rain until" : "Rain from");
    scrivi(280, 275, F_M, b);
    return;
  }
  scrivi(280, 248, F_S, "Today");
  if (est && s.m.nPrev) intervallo(b, sizeof b, s.m.min, s.m.max); else snprintf(b, sizeof b, "--");
  scrivi(280, 275, F_M, b);
}

// I dati esterni arrivano una volta l'ora: sulle 24 ore si raccordano, invece di disegnare gradini
template <class V>
float raccordo(int i, V v) {
  float somma = 0; int k = 0;
  for (int j = i - 6; j <= i + 6; j++) if (j >= 0 && j < s.nGiorno && fuoriE(j, N_GIORNO)) { somma += v(j); k++; }
  return k ? somma / k : 0;
}

// Dentro (linea spessa) e fuori (linea sottile con ombra) sullo stesso asse
void scriviSu(int x, int y, const Font& f, const char* t, int modo = 0) {   // cancella quello che c'e' sotto. modo: 0 sinistra, 1 centro, 2 destra
  int w = larghezza(f, t);
  x -= modo == 1 ? w / 2 : modo == 2 ? w : 0;
  display.fillRect(x - 3, y - (&f == &F_XS ? 11 : 14), w + 6, &f == &F_XS ? 15 : 18, GxEPD_WHITE);
  scrivi(x, y, f, t);
}
void disco(float x, float y, float r) {   // cerchio pieno, anche con raggio non intero
  for (int j = (int)floorf(y - r); j <= (int)ceilf(y + r); j++) for (int i = (int)floorf(x - r); i <= (int)ceilf(x + r); i++)
    if ((i - x) * (i - x) + (j - y) * (j - y) <= r * r) display.drawPixel(i, j, GxEPD_BLACK);
}
void barra(int x, int y, int w, int h, float quota) {   // si riempie da sinistra
  display.fillRoundRect(x, y, w, h, h / 2, GxEPD_BLACK);
  display.fillRoundRect(x + 2, y + 2, w - 4, h - 4, h / 2 - 2, GxEPD_WHITE);
  if (quota > 0) { int k = lroundf(w * fminf(quota, 1)); display.fillRoundRect(x, y, k < h ? h : k, h, h / 2, GxEPD_BLACK); }
}
void indice(int x, int y) { for (int k = 0; k < 9; k++) display.drawFastHLine(x - k * 2 / 3, y + k, k * 2 / 3 * 2 + 1, GxEPD_BLACK); }   // punta in alto
void capsula(int x, int y0, int y1, int y) {            // da massima a minima, con il punto su adesso
  display.fillRoundRect(x - 6, y0 - 6, 13, y1 - y0 + 13, 6, GxEPD_BLACK);
  display.fillRoundRect(x - 4, y0 - 4, 9, y1 - y0 + 9, 4, GxEPD_WHITE);
  display.fillCircle(x, y, 4, GxEPD_BLACK);
}
void valore(int y, const char* adesso, const char* alto, const char* basso) {   // tre righe attorno a y
  scrivi(302, y - 15, F_XS, alto);
  scrivi(302, y + 10, F_M, adesso);
  scrivi(302, y + 26, F_XS, basso);
}

// Temperatura e umidita': a sinistra le due curve, a destra adesso, massima e minima sulla stessa scala
struct Coppia { bool ok; Riquadro q; int yd, yf, xd, da, a; bool larga; };   // yd, yf: altezza dei due valori scritti; da, a: spazio libero tra le due capsule
template <class D, class E2>
Coppia coppia(D dentro, E2 fuori, float oraD, float oraF, int minimo, const char* unita, bool decimali) {
  int n = s.vista ? s.nSett : s.nGiorno, cap = s.vista ? N_SETT : N_GIORNO;
  float dmi = 999, dma = -999, emi = 999, ema = -999;
  for (int i = 0; i < n; i++) {
    if (climaE(i, cap)) { dmi = fminf(dmi, dentro(i)); dma = fmaxf(dma, dentro(i)); }
    if (fuoriE(i, cap)) { emi = fminf(emi, fuori(i)); ema = fmaxf(ema, fuori(i)); }
  }
  Coppia c = {false, {SX + 32, 52, 208, 190, 0, 1}, 0, 0, 0, 0, 0, false};
  bool d = dmi <= dma && s.climaOk, f = emi <= ema && esterno();
  if (n < 3 || (dmi > dma && emi > ema)) { scriviC(200, 150, F_S, "The chart starts after 15 minutes"); return c; }
  if (d) { dmi = fminf(dmi, oraD); dma = fmaxf(dma, oraD); }
  if (f) { emi = fminf(emi, oraF); ema = fmaxf(ema, oraF); }
  float mi = fminf(dmi, emi), ma = fmaxf(dma, ema);
  static const int P[] = {2, 5, 10, 20};
  int k = 0; while (P[k] < minimo) k++;
  while (k < 3 && (int)ceilf(ma / P[k]) - (int)floorf(mi / P[k]) > 6) k++;
  int passo = P[k], a = (int)floorf(mi / passo) * passo, z = (int)ceilf(ma / passo) * passo;
  if (z - a < 2 * passo) z = a + 2 * passo;
  c.q.mi = a; c.q.ma = z; c.ok = true;
  const Riquadro& q = c.q;
  char b[16], h[24], l[24];
  if (*unita == '%') for (int y = altezza(q, 60); y <= altezza(q, 40); y += 4) if (q.ma > 40 && q.mi < 60) puntini(q.x + (y / 4 % 2) * 2, y, q.w);
  for (int v = a; v <= z; v += passo) {
    snprintf(b, sizeof b, "%d%s", v, unita);
    scriviDx(q.x - 7, altezza(q, v) + 5, F_XS, b);
    puntini(q.x, altezza(q, v), q.w);
  }
  curva(q, n, cap, fuori, 2, false, fuoriE);
  curva(q, n, cap, dentro, 4, false, climaE);
  scrivi(q.x, 264, F_XS, s.vista ? "7 days ago" : "24 hours ago");
  scriviDx(q.x + q.w, 264, F_XS, "now");
  // nomi sulle curve: quella piu' alta ha il nome sopra, l'altra sotto se sono vicine
  float md = 0, mf = 0; int nd = 0, nf = 0, altoD = 999, bassoD = 0, altoF = 999, bassoF = 0;
  for (int i = 0; i < n; i++) {
    bool vicino = i + cap - n < cap * 2 / 5 || i < cap / 6;
    if (climaE(i, cap)) { int y = altezza(q, dentro(i)); md += y; nd++; if (vicino) { if (y < altoD) altoD = y; if (y > bassoD) bassoD = y; } }
    if (fuoriE(i, cap)) { int y = altezza(q, fuori(i)); mf += y; nf++; if (vicino) { if (y < altoF) altoF = y; if (y > bassoF) bassoF = y; } }
  }
  int x0 = q.x + q.w - (int)((float)n / cap * q.w) + 4; if (x0 > q.x + q.w - 60) x0 = q.x + q.w - 60;
  bool dSopra = !nf || (nd && md / nd <= mf / nf);
  auto nome = [&](const char* t, int alto, int basso, bool sopra) {
    int y = sopra ? alto - 9 : basso + 20;
    if (y < 56) y = basso + 20;
    if (y > 240) y = alto - 9;
    scriviSu(x0, y, F_S, t);
  };
  if (nd && altoD < 999) nome("Inside", altoD, bassoD, dSopra);
  if (nf && altoF < 999) nome("Outside", altoF, bassoF, !dSopra || (nd && altoF - bassoD > 44));
  if (*unita == '%' && q.ma >= 60 && q.mi <= 40) {          // "comfort" dove le curve sono lontane
    int meglio = -1, dove = 0, y = altezza(q, 60) + 13;
    for (int k = 1; k < 8; k++) {
      int x = q.x + q.w * k / 8, d = 999;
      for (int j = -30; j <= 30; j += 6) {
        int i = (x + j - q.x) * (cap - 1) / (q.w - 1) - (cap - n);
        if (i < 0 || i >= n) continue;
        if (climaE(i, cap)) { int z = abs(altezza(q, dentro(i)) - y + 5); if (z < d) d = z; }
        if (fuoriE(i, cap)) { int z = abs(altezza(q, fuori(i)) - y + 5); if (z < d) d = z; }
      }
      if (d > meglio) { meglio = d; dove = x; }
    }
    if (meglio > 11) scriviSu(dove, y, F_XS, "comfort", 1);
  }
  // a destra
  int yd = altezza(q, oraD), yf = altezza(q, oraF), d0 = altezza(q, dma), d1 = altezza(q, dmi), f0 = altezza(q, ema), f1 = altezza(q, emi);
  bool insieme = d && f && d0 - 16 < f1 && f0 - 16 < d1;            // le capsule si toccherebbero: una accanto all'altra
  int xd = insieme ? 270 : 280, xf = insieme ? 287 : 280;
  c.yd = yd; c.yf = yf; c.xd = xd;
  c.da = yd <= yf ? d1 : f1; c.a = yd <= yf ? f0 : d0;
  if (d && f) {
    int &su = yd <= yf ? c.yd : c.yf, &giu = yd <= yf ? c.yf : c.yd;
    if (giu - su < 64) { int m = (su + giu) / 2; su = m - 32; giu = m + 32; }
    if (su < 66) { giu += giu - su < 65 ? 66 - su : 0; su = 66; }
    if (giu > 212) { su -= giu - su < 65 ? giu - 212 : 0; giu = 212; }
    c.larga = giu - su >= 92 && !insieme;
  } else { int& y = d ? c.yd : c.yf; y = y < 66 ? 66 : y > 212 ? 212 : y; }
  auto scritte = [&](int y, float ora, float alto, float basso, const char* chi) {   // con le capsule vicine serve il nome
    snprintf(b, sizeof b, decimali ? "%.1f%s" : "%.0f%s", decimi(ora), unita);
    snprintf(h, sizeof h, "%smax %ld%s", insieme ? chi : "", lroundf(alto), unita);
    snprintf(l, sizeof l, "min %ld%s", lroundf(basso), unita);
    valore(y, b, h, l);
  };
  if (d) { capsula(xd, d0, d1, yd); scritte(c.yd, oraD, dma, dmi, "in, "); }
  if (f) { capsula(xf, f0, f1, yf); scritte(c.yf, oraF, ema, emi, "out, "); }
  return c;
}
void settimanaTemperatura();
void settimanaUmidita();
void paginaTemperatura() {
  if (s.vista) { settimanaTemperatura(); return; }
  testata("Temperature", s.vista ? "7 days" : "24 hours");
  Coppia c = coppia([](int i) { return s.vista ? ps(i).t10 / 10.0f : pg(i).t10 / 10.0f; },
                    [](int i) { return s.vista ? ps(i).te10 / 10.0f : raccordo(i, [](int j) { return pg(j).te10 / 10.0f; }); }, s.temp, s.m.t, 2, "°", true);
  if (!c.ok || !esterno() || !s.climaOk) return;
  char b[32];
  float diff = fabsf(decimi(s.m.t) - decimi(s.temp));
  if (c.larga) {                          // la freccia misura la distanza tra i due
    int a = (c.yd < c.yf ? c.yd : c.yf) + 34, z = (c.yd < c.yf ? c.yf : c.yd) - 34, m = (a + z) / 2;
    if (a < c.da + 14) a = c.da + 14;
    if (z > c.a - 14) z = c.a - 14;
    snprintf(b, sizeof b, "%.1f°", diff);
    if (z - a >= 14) display.drawFastVLine(280, a, z - a + 1, GxEPD_BLACK);
    for (int k = 1; k < 5 && z - a >= 14; k++) { display.drawPixel(280 - k, a + k, GxEPD_BLACK); display.drawPixel(280 + k, a + k, GxEPD_BLACK);
                                  display.drawPixel(280 - k, z - k, GxEPD_BLACK); display.drawPixel(280 + k, z - k, GxEPD_BLACK); }
    scrivi(302, m + 6, F_S, b);
  } else { snprintf(b, sizeof b, "difference %.1f°", diff); scriviDx(DX, 264, F_XS, b); }
}
void paginaUmidita() {
  if (s.vista) { settimanaUmidita(); return; }
  testata("Humidity", s.vista ? "7 days" : "24 hours");
  Coppia c = coppia([](int i) { return (float)(s.vista ? ps(i).ur : pg(i).ur); },
                    [](int i) { return s.vista ? (float)ps(i).ue : raccordo(i, [](int j) { return (float)pg(j).ue; }); }, s.umid, s.m.ur, 10, "%", false);
  if (!c.ok) return;
  char b[32];
  if (!s.climaOk) return;
  if (esterno()) {                        // dove arriverebbe l'umidita' interna aprendo la finestra
    float u = umiditaDa(s.temp, vapore(s.m.t, s.m.ur));
    snprintf(b, sizeof b, "if open %.0f%%", u); scriviDx(DX, 257, F_XS, b);
    int x = DX - larghezza(F_XS, b) - 9, y = altezza(c.q, u);
    display.fillCircle(x, 252, 4, GxEPD_BLACK); display.fillCircle(x, 252, 2, GxEPD_WHITE);
    display.fillCircle(c.xd, y, 4, GxEPD_BLACK); display.fillCircle(c.xd, y, 2, GxEPD_WHITE);
  }
  snprintf(b, sizeof b, "dew point %.1f°", decimi(rugiadaDa(s.temp, s.umid))); scriviDx(DX, 272, F_XS, b);
}
void paginaFuori() {                      // prossime 48 ore: temperatura con la sua incertezza, pioggia, vento
  char b[40];
  testata("Next 48 hours");
  int salto = s.m.nPrev ? std::max(0, (int)(adesso() / 3600 - s.m.inizio / 3600)) : ORE, n = ORE - salto;
  if (!esterno() || n < 12) { scriviC(200, 150, F_S, strlen(imp.ssid) ? "Waiting for outdoor data" : "Set up Wi-Fi: hold 1 s, then Wi-Fi setup"); return; }
  const int x0 = SX + 28, w = DX - x0, y0 = 50, h = 84, base = 172;
  int df = (int)(adesso() / 3600 - s.m.oraFascia), nf = df >= 0 && df < 12 ? ORE - df : 0;      // fascia: quante ore restano
  if (nf > n) nf = n;
  auto T = [&](int i) { return s.m.prev[salto + i] / 10.0f; };
  auto B = [&](int i) { return fminf(s.m.bassa[df + i] / 10.0f, T(i)); };
  auto A = [&](int i) { return fmaxf(s.m.alta[df + i] / 10.0f, T(i)); };
  float mi = 99, ma = -99;
  for (int i = 0; i < n; i++) { mi = fminf(mi, i < nf ? B(i) : T(i)); ma = fmaxf(ma, i < nf ? A(i) : T(i)); }
  if (ma - mi < 4) { float m = (ma + mi) / 2; mi = m - 2; ma = m + 2; }
  auto X = [&](float i) { return x0 + (int)lroundf(i * (w - 1) / (n - 1)); };
  auto Y = [&](float v) { return y0 + h - (int)lroundf((v - mi) * h / (ma - mi)); };
  static const int P[] = {2, 5, 10};
  int k = 0; while (k < 2 && (ma - mi) / P[k] > 4) k++;
  for (int v = (int)ceilf(mi / P[k]) * P[k]; v <= ma; v += P[k]) {
    snprintf(b, sizeof b, "%d°", v); scriviDx(x0 - 7, Y(v) + 5, F_XS, b);
    puntini(x0, Y(v), w);
  }
  int prima = -1;
  for (int px = 0; px < w; px++) {
    float f = (float)px * (n - 1) / (w - 1); int i = (int)f; if (i > n - 2) i = n - 2; f -= i;
    if (i + 1 < nf) for (int y = Y(A(i) + (A(i + 1) - A(i)) * f), z = Y(B(i) + (B(i + 1) - B(i)) * f); y <= z; y++)
      if (y % 2 == 0 && (px + y) % 4 == 0) display.drawPixel(x0 + px, y, GxEPD_BLACK);
    int y = Y(T(i) + (T(i + 1) - T(i)) * f), a = y, z = y;
    if (prima >= 0) { if (prima < y) a = prima + 1; else if (prima > y) z = prima - 1; }
    display.drawFastVLine(x0 + px, a - 1, z - a + 3, GxEPD_BLACK);
    prima = y;
  }
  int mm = 0, mmax = 16, vento = 0;
  for (int i = 0; i < n; i++) {
    mm += s.m.mm10[salto + i];
    if (s.m.mm10[salto + i] > mmax) mmax = s.m.mm10[salto + i];
    if (s.m.vento2[salto + i] > vento) vento = s.m.vento2[salto + i];
  }
  for (int i = 0; i < n; i++) if (int p = s.m.mm10[salto + i]) { int a = p * 24 / mmax; if (a < 2) a = 2; display.fillRect(X(i) - 2, base - a, 5, a, GxEPD_BLACK); }
  display.drawFastHLine(x0, base, w, GxEPD_BLACK);
  scriviDx(x0 - 7, base + 1, F_XS, "mm"); scriviDx(x0 - 7, 199, F_XS, "m/s");
  for (int i = 1; i < n; i += 4) {        // la freccia va dove va il vento, piu' e' lunga piu' e' forte
    float v = s.m.vento2[salto + i] / 2.0f, g = s.m.dir2[salto + i] * 2 * 0.0174533f, l = 3 + (v > 20 ? 20 : v) * 0.7f;
    float dx = -sinf(g), dy = cosf(g); int cx = X(i), cy = 194;
    if (cx > DX - 14) cx = DX - 14;
    if (v < 0.5f) { display.fillCircle(cx, cy, 2, GxEPD_BLACK); continue; }
    int ax = cx - lroundf(dx * l), ay = cy - lroundf(dy * l), bx = cx + lroundf(dx * l), by = cy + lroundf(dy * l);
    tratto(ax, ay, bx, by);
    for (int q = -1; q <= 1; q += 2) { float z = atan2f(dy, dx) + q * 2.55f; tratto(bx, by, bx + lroundf(6 * cosf(z)), by + lroundf(6 * sinf(z))); }
  }
  for (int i = 0; i < n; i++) {
    int o = (s.m.ora0 + salto + i) % 24;
    if (o % 12) continue;
    for (int y = y0; y < base; y += 4) display.drawPixel(X(i), y, GxEPD_BLACK);
    if (X(i) < x0 + 44 || X(i) > DX - 8) continue;
    snprintf(b, sizeof b, "%02d", o); scriviC(X(i), 222, F_XS, b);
  }
  scrivi(x0, 222, F_XS, "now");
  snprintf(b, sizeof b, "%.1f mm", mm / 10.0f); voce(SX, 243, "Rain", b);
  snprintf(b, sizeof b, "%.0f m/s", vento / 2.0f); voce(142, 243, "Peak wind", b);
  float tmi = 99, tma = -99;
  int domani = 24 - (s.m.ora0 + salto) % 24;      // tra quante ore e' mezzanotte
  for (int i = domani; i < n && i < domani + 24; i++) { tmi = fminf(tmi, T(i)); tma = fmaxf(tma, T(i)); }
  if (tma < tmi) snprintf(b, sizeof b, "--"); else intervallo(b, sizeof b, tmi, tma);
  voce(268, 243, "Tomorrow", b);
}
// Un punto per ogni ora degli ultimi 7 giorni: piu' e' grande, piu' il valore e' alto. "prende" lo legge, falso = manca
struct Settimana { int n; float mediana, mi, ma; };
template <class P, class R>
Settimana settimana(const char* titolo, const char* sotto, P prende, R raggio) {
  Settimana w = {0, 0, 9999, -9999};
  testata(titolo, sotto);
  if (!s.oraOk || !s.nSett) { scriviC(200, 150, F_S, s.oraOk ? "The first dot appears after one hour" : "Set up Wi-Fi: this page needs the time"); return w; }
  const int x0 = 62, y0 = 58;
  static const char* const G[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
  time_t fine = (time_t)adesso() - s.nSomma * CICLO_SECONDI; struct tm l;
  localtime_r(&fine, &l);
  long oggi = giorni(l.tm_year + 1900, l.tm_mon + 1, l.tm_mday);
  for (int r = 0; r < 7; r++) scrivi(SX, y0 + r * 23 + 5, F_XS, G[(l.tm_wday + 1 + r) % 7]);
  static float v[N_SETT];
  for (int i = 0; i < s.nSett; i++) {     // in ordine, per la mediana
    float x;
    if (!ps(i).media || !prende(ps(i), x)) continue;
    int k = w.n++; while (k && v[k - 1] > x) { v[k] = v[k - 1]; k--; }
    v[k] = x;
  }
  if (w.n) { w.mediana = v[w.n / 2]; w.mi = v[0]; w.ma = v[w.n - 1]; }
  for (int i = 0; i < s.nSett; i++) {
    float x;
    if (!ps(i).media || !prende(ps(i), x)) continue;
    time_t q = fine - (time_t)(s.nSett - 1 - i) * 3600 - 1800;        // a meta' dell'ora misurata
    localtime_r(&q, &l);
    int r = 6 - (int)(oggi - giorni(l.tm_year + 1900, l.tm_mon + 1, l.tm_mday));
    if (r < 0) continue;
    float g = raggio(x, w);
    disco(x0 + l.tm_hour * 13.6f, y0 + r * 23, g < 0.6f ? 0.6f : g > 6.4f ? 6.4f : g);
  }
  char b[8];
  for (int o = 0; o < 24; o += 6) { snprintf(b, sizeof b, "%02d", o); scriviC(x0 + o * 13.6f, 220, F_XS, b); }
  scriviC(x0 + 23 * 13.6f, 220, F_XS, "23");
  return w;
}
float traEstremi(float v, const Settimana& w, float minimo) {   // dal piu' basso al piu' alto della settimana, almeno "minimo" di differenza
  float d = w.ma - w.mi, m = w.mi;
  if (d < minimo) { m -= (minimo - d) / 2; d = minimo; }
  return 1 + (v - m) / d * 5.2f;
}
void paginaSettimana() {
  char b[24];
  Settimana w = settimana("CO₂", "7 days", [](const Ora& o, float& x) { x = o.media; return true; },
                          [](float v, const Settimana&) { return sqrtf((v > 420 ? v - 420 : 0) / 1000) * 6.6f; });
  if (!w.n) return;
  int oltre = 0, picco = 0;
  for (int i = 0; i < s.nSett; i++) { if (ps(i).media >= 1000) oltre++; if (ps(i).picco > picco) picco = ps(i).picco; }
  snprintf(b, sizeof b, "%u ppm", decine((int)w.mediana)); voce(SX, 243, "Median", b);
  snprintf(b, sizeof b, "%u ppm", decine(picco)); voce(150, 243, "Highest", b);
  snprintf(b, sizeof b, "%d h", oltre); voce(290, 243, "Over 1000", b);
}
void settimanaTemperatura() {
  char b[24];
  Settimana w = settimana("Temperature", "inside, 7 days", [](const Ora& o, float& x) { x = o.t10 / 10.0f; return o.ur != SENZA_CLIMA; },
                          [](float v, const Settimana& w) { return traEstremi(v, w, 3); });
  if (!w.n) return;
  snprintf(b, sizeof b, "%.1f°", decimi(w.mi)); voce(SX, 243, "Lowest", b);
  snprintf(b, sizeof b, "%.1f°", decimi(w.mediana)); voce(150, 243, "Median", b);
  snprintf(b, sizeof b, "%.1f°", decimi(w.ma)); voce(290, 243, "Highest", b);
}
void settimanaUmidita() {
  char b[24];
  Settimana w = settimana("Humidity", "inside, 7 days", [](const Ora& o, float& x) { x = o.ur; return o.ur != SENZA_CLIMA; },
                          [](float v, const Settimana& w) { return traEstremi(v, w, 15); });
  if (!w.n) return;
  int oltre = 0;
  for (int i = 0; i < s.nSett; i++) if (ps(i).media && ps(i).ur != SENZA_CLIMA && ps(i).ur > 60) oltre++;
  snprintf(b, sizeof b, "%.0f%%", w.mi); voce(SX, 243, "Lowest", b);
  snprintf(b, sizeof b, "%.0f%%", w.ma); voce(150, 243, "Highest", b);
  snprintf(b, sizeof b, "%d h", oltre); voce(290, 243, "Over 60%", b);
}
void paginaAria() {
  if (s.vista) { paginaSettimana(); return; }
  char b[40];
  testata("CO₂", "24 hours");
  int alto = riassumi().ma;
  auto Xp = [](float v) { return SX + (int)lroundf((v < 400 ? 0 : v > 2000 ? 1600 : v - 400) * (DX - SX) / 1600); };
  if (s.co2) snprintf(b, sizeof b, "%u", decine(s.co2)); else snprintf(b, sizeof b, "--");
  scrivi(scrivi(SX - 2, 90, F_L, b) + 8, 90, F_T, "ppm");
  barra(SX, 100, DX - SX, 18, (s.co2 - 400) / 1600.0f);
  if (alto) {                             // il massimo del giorno resta segnato, come nei vecchi strumenti
    int x = Xp(alto); if (x < SX + 9) x = SX + 9; if (x > DX - 9) x = DX - 9;
    if (alto > s.co2 + 40) display.fillRect(x - 1, 100, 2, 18, GxEPD_BLACK);
    indice(x, 121);
    snprintf(b, sizeof b, "highest %u", decine(alto)); scriviDx(DX, 90, F_S, b);
    indice(DX - larghezza(F_S, b) - 12, 80);
  }
  int xm = Xp(1000);
  if (s.co2 >= 1000) display.fillRect(xm - 2, 102, 5, 14, GxEPD_WHITE);
  display.fillRect(xm - 1, 95, 3, 28, GxEPD_BLACK);
  int xt = xm; if (alto && abs(Xp(alto) - xm) < 30) xt = Xp(alto) >= xm ? xm - 24 : xm + 24;
  scriviC(xt, 138, F_S, "1000");

  int ma = alto > 1150 ? (alto / 200 + 1) * 200 : 1200;
  Riquadro q = {SX, 158, 284, 82, 400, ma};
  curva(q, s.nGiorno, N_GIORNO, [](int i) { return (float)pg(i).co2; }, 3, true);
  int ym = altezza(q, 1000), fine = q.x + q.w;
  for (int x = SX; x < DX; x += 8) display.drawFastHLine(x, ym, 4, GxEPD_BLACK);
  display.drawFastHLine(SX, q.y + q.h, DX - SX, GxEPD_BLACK);
  int m = minutiA(1000);
  if (m >= 0) {                           // la curva prosegue tratteggiata fino a 1000
    int x = fine + 6 + m * q.w / 1440, y = altezza(q, s.co2);
    for (int k = 0; k < 11; k += 2) tratto(fine + (x - fine) * k / 11, y + (ym - y) * k / 11, fine + (x - fine) * (k + 1) / 11, y + (ym - y) * (k + 1) / 11);
    display.fillCircle(x, ym, 4, GxEPD_BLACK); display.fillCircle(x, ym, 2, GxEPD_WHITE);
    char d[24]; tempo(d, sizeof d, m); snprintf(b, sizeof b, "1000 in %s", d);
    scriviSu(DX, ym - 9, F_S, b, 2);
  } else scriviSu(DX, ym - 9, F_XS, "1000", 2);
  int fa = s.cicloAria ? (int)(s.ciclo - s.cicloAria) : N_GIORNO;
  if (fa < N_GIORNO - 1) {                // ultimo ricambio d'aria
    int x = fine - 1 - fa * (q.w - 1) / (N_GIORNO - 1);
    char d[20]; durata(d, sizeof d, fa); snprintf(b, sizeof b, "aired %s ago", d);
    indice(x, 243);
    if (x - 12 - larghezza(F_XS, b) > SX) scriviDx(x - 12, 257, F_XS, b); else scrivi(x + 12, 257, F_XS, b);
    if (fine - x > 26) scriviC(fine, 257, F_XS, "now");
  } else { scriviC(fine, 257, F_XS, "now"); scrivi(SX, 257, F_XS, "24 hours ago"); }
}

// ---------- Pagine su adesso ----------
void riga(int y, const char* nome, const char* valore, float quota) {
  scrivi(SX, y, F_S, nome); scriviDx(DX, y, F_T, valore);
  barra(SX, y + 9, DX - SX, 16, quota);
}
void paginaStanza() {                     // quello che non si sente, e quanto manca al limite
  char b[40], d[24];
  testata("Indoor air", "now");
  auto X = [](float q) { return SX + (int)lroundf((q < 0 ? 0 : q > 1 ? 1 : q) * (DX - SX)); };
  auto limite = [&](int y, float q, const char* t, bool pieno) {   // sulla parte piena la tacca resta visibile
    int x = X(q);
    if (pieno) display.fillRect(x - 3, y + 11, 7, 12, GxEPD_WHITE);
    display.fillRect(x - 1, y + 4, 3, 26, GxEPD_BLACK);
    int w = larghezza(F_XS, t) / 2; if (x + w > DX) x = DX - w;
    scriviC(x, y + 44, F_XS, t);
  };
  int y = 66;
  if (s.co2) snprintf(b, sizeof b, "%u ppm", decine(s.co2)); else snprintf(b, sizeof b, "--");
  riga(y, "CO₂", b, s.co2 ? (s.co2 - 400) / 1600.0f : 0);
  int m = minutiA(1000);
  if (m >= 0) { tempo(d, sizeof d, m); snprintf(b, sizeof b, "1000 in %s", d); } else snprintf(b, sizeof b, "1000");
  limite(y, 0.375f, b, s.co2 >= 1000);

  y = 138;
  if (s.climaOk) snprintf(b, sizeof b, "%.0f%%", s.umid); else snprintf(b, sizeof b, "--");
  riga(y, "Humidity", b, s.climaOk ? s.umid / 100 : 0);
  display.fillRect(X(0.4f), y + 29, X(0.6f) - X(0.4f) + 1, 2, GxEPD_BLACK);
  display.fillRect(X(0.4f), y + 26, 2, 5, GxEPD_BLACK); display.fillRect(X(0.6f) - 1, y + 26, 2, 5, GxEPD_BLACK);
  scriviC(X(0.5f), y + 44, F_XS, "comfort");
  bool est = esterno() && s.climaOk;
  if (est) {                              // dove arriverebbe aprendo la finestra
    float u = umiditaDa(s.temp, vapore(s.m.t, s.m.ur));
    int x = X(u / 100); if (x < SX + 9) x = SX + 9; if (x > DX - 9) x = DX - 9;
    display.fillCircle(x, y + 17, 5, GxEPD_BLACK); display.fillCircle(x, y + 17, 3, GxEPD_WHITE);
    int xt = x; if (abs(xt - X(0.5f)) < 52) xt = x < X(0.5f) ? X(0.5f) - 52 : X(0.5f) + 52;
    if (xt < SX + 20) xt = SX + 20;
    if (xt > DX - 20) xt = DX - 20;
    scriviC(xt, y + 44, F_XS, "if open");
  }

  y = 210;                                // la parete non si misura: si stima dalle temperature dentro e fuori
  float u = est ? pareti(s.temp, s.umid, s.m.t) : 0;
  if (est) snprintf(b, sizeof b, "%.0f%%", u); else snprintf(b, sizeof b, "--");
  riga(y, "Humidity on a cold wall, estimated", b, u / 100);
  limite(y, 0.8f, "mould from 80%", u >= 79);
}
bool pioggiaNo = false;                   // ultima lettura non riuscita
void paginaPioggia() {                    // prossime 2 ore, una barra ogni 5 minuti
  char b[24];
  testata("Rain", "next 2 hours");
  int e = etaPioggia(), n = s.m.nPioggia - e;
  if (!strlen(imp.ssid)) { scriviC(200, 150, F_S, "Set up Wi-Fi: hold 1 s, then Wi-Fi setup"); return; }
  if (e < 0 || n < 12) { scriviC(200, 150, F_S, pioggiaNo ? "No answer from the rain radar" : "Reading the rain radar"); return; }
  const int x0 = 44, w = DX - x0, base = 192, h = 128;
  int ma = 0, prima = -1, dopo = -1, somma = 0;
  for (int i = 0; i < n; i++) if (int v = s.m.mmh10[e + i]) { if (v > ma) ma = v; if (prima < 0) prima = i; dopo = i; somma += v; }
  static const int TACCHE[][2] = {{10, 25}, {25, 50}, {50, 100}, {100, 250}};
  int k = 0; while (k < 3 && ma > TACCHE[k][1] * 13 / 10) k++;
  float scala = h / (TACCHE[k][1] * 1.3f);
  if (ma) scrivi(SX, 58, F_XS, "mm/h"); else scriviC(x0 + w / 2, 124, F_M, "No rain");
  if (ma) for (int t : TACCHE[k]) {
    int y = base - (int)lroundf(t * scala);
    puntini(x0, y, w);
    snprintf(b, sizeof b, t % 10 ? "%.1f" : "%.0f", t / 10.0f); scriviDx(x0 - 7, y + 5, F_XS, b);
  }
  auto X = [&](int i) { return x0 + i * w / n; };
  time_t q = (time_t)(s.m.inizioPioggia + e * 300); struct tm l;
  for (int i = 0; i < n; i++) {
    int a = (int)lroundf(s.m.mmh10[e + i] * scala); if (a > h) a = h; if (a < 2) a = 2;
    display.fillRect(X(i) + 1, base - a, X(i + 1) - X(i) - 3, a, GxEPD_BLACK);
    time_t z = q + i * 300; localtime_r(&z, &l);
    if (i && (l.tm_min % 30 || i < 3 || i > n - 2)) continue;
    snprintf(b, sizeof b, "%02d:%02d", l.tm_hour, l.tm_min); scriviC(i ? X(i) + 5 : x0 + 16, 212, F_XS, b);
  }
  auto ora = [&](int i) { time_t z = q + i * 300; localtime_r(&z, &l); snprintf(b, sizeof b, "%02d:%02d", l.tm_hour, l.tm_min); };
  if (ma) {
  if (!prima) snprintf(b, sizeof b, "now"); else ora(prima);
  voce(SX, 243, "Starts", b);
  if (dopo == n - 1) snprintf(b, sizeof b, "later"); else ora(dopo + 1);
  voce(108, 243, "Ends", b);
  snprintf(b, sizeof b, !somma || somma > 1190 ? "%.0f mm" : "%.1f mm", somma / 120.0f); voce(200, 243, "Total", b);
  }
  int o = (int)(adesso() / 3600 - s.m.inizio / 3600);
  if (s.m.nPrev && o >= 0 && o < ORE) snprintf(b, sizeof b, "%.0f m/s", s.m.vento2[o] / 2.0f); else snprintf(b, sizeof b, "--");
  voce(ma ? 302 : SX, 243, "Wind", b);
}
void paginaInquinanti() {                 // la stessa linea e' il limite giornaliero dell'OMS per tutti e quattro
  testata("Outdoor air", "now");
  if (!polveri()) { scriviC(200, 150, F_S, strlen(imp.ssid) ? "Waiting for outdoor data" : "Set up Wi-Fi: hold 1 s, then Wi-Fi setup"); return; }
  const int xb = 104, wb = 220, lim = xb + wb * 3 / 4;
  scriviC(lim, 57, F_XS, "WHO limit"); scriviDx(DX, 57, F_XS, "µg/m³");
  for (int i = 0; i < 4; i++) {
    int y = 74 + i * 48; char b[12];
    auto& r = INQUINANTI[i]; float v = s.m.*r.v; bool c = v == v;
    scrivi(SX, y + 8, F_T, r.n); scrivi(SX, y + 24, F_XS, r.cosa);
    barra(xb, y, wb, 18, c ? v / r.lim * 0.75f : 0);
    if (c && v >= r.lim * 0.98f) display.fillRect(lim - 3, y + 2, 7, 14, GxEPD_WHITE);
    if (c) snprintf(b, sizeof b, "%.0f", v); else snprintf(b, sizeof b, "--");
    scriviDx(DX, y + 16, F_M, b);
  }
  display.fillRect(lim - 1, 63, 3, 180, GxEPD_BLACK);
}

void paginaStato() {
  char b[40], d[32];
  testata("Status", "version " VERSIONE);
  int pc = livello(), gg = giorniRimasti();
  snprintf(b, sizeof b, "%d%%", pc);
  int x = scrivi(SX - 2, 90, F_L, b);
  float mancano = s.inCarica ? oreCarica(98.5f) - oreCarica(pc) : 0;
  if (s.inCarica && pc >= 99) snprintf(d, sizeof d, "Fully charged");
  else if (mancano >= 1) snprintf(d, sizeof d, "Full in about %.0f h", mancano);
  else if (s.inCarica) snprintf(d, sizeof d, "Full in under 1 h");
  else if (gg > 0) snprintf(d, sizeof d, gg == 1 ? "About %d day left" : "About %d days left", gg);
  else snprintf(d, sizeof d, "Battery");
  scrivi(x + 14, 70, F_T, d);
  snprintf(b, sizeof b, "%.2f V", s.batt); scrivi(x + 14, 90, F_S, b);
  display.fillRoundRect(SX, 104, DX - SX, 10, 5, GxEPD_BLACK);
  display.fillRoundRect(SX + 2, 106, DX - SX - 4, 6, 3, GxEPD_WHITE);
  if (pc > 2) display.fillRoundRect(SX, 104, (DX - SX) * pc / 100, 10, 5, GxEPD_BLACK);
  auto riga = [&](int y, const char* n, const char* v) {
    puntini(SX, y - 18, DX - SX);
    scrivi(SX, y, F_S, n); scriviDx(DX, y, F_T, v);
  };
  scrivi(SX, 138, F_S, "Wi-Fi");
  scriviDx(DX, 138, F_T, strlen(imp.ssid) == 0 ? "Not set up" : s.reteOk ? "Connected" : "Unreachable");
  riga(164, "Sensors", s.scdOk && s.shtOk ? "All working" : s.scdOk ? "Check temperature sensor" : s.shtOk ? "Check CO₂ sensor" : "Not responding");
  riga(190, "Location", strlen(imp.citta) ? imp.citta : "Unknown");
  int attive = 1 + (strlen(imp.stazione) > 0) + (strlen(imp.aeroporto) > 0) + (strlen(imp.email) > 0);
  if (esterno()) snprintf(b, sizeof b, "%d of %d sources, ±%.1f°", s.m.nFonti, attive, s.m.scarto); else snprintf(b, sizeof b, "None");
  riga(216, "Outdoor data", b);
  display.drawFastHLine(SX, 228, DX - SX, GxEPD_BLACK);
  scrivi(SX, 250, F_XS, "Tap: main page");
  scrivi(SX, 268, F_XS, "Hold 4 s: turn off");
}

void paginaAvviso(const char* avviso) {
  scriviC(200, 128, F_M, imp.stanza);
  display.fillRoundRect(184, 146, 32, 4, 2, GxEPD_BLACK);
  scriviC(200, 180, F_S, avviso);
}

void contenuto() {
  s.vista = s.pagina >= STORICO && (s.pagina - STORICO) % 2;
  switch (s.pagina) {
    case PIOGGIA: paginaPioggia(); break;
    case 2: paginaFuori(); break;
    case 3: paginaStanza(); break;
    case 4: paginaInquinanti(); break;
    case STORICO: case STORICO + 1: paginaTemperatura(); break;
    case STORICO + 2: case STORICO + 3: paginaUmidita(); break;
    case STORICO + 4: case STORICO + 5: paginaAria(); break;
    case STATO: paginaStato(); break;
    default: paginaPrincipale();
  }
}
// Tra due tocchi ravvicinati lo schermo resta acceso: spegnerlo e riaccenderlo ogni volta costa quasi mezzo secondo
bool schermoAcceso = false;
void riposaSchermo() {
  if (schermoAcceso) display.hibernate();
  schermoAcceso = false;
}
void preparaSchermo(bool pieno) {
  if (!schermoAcceso) {
    SPI.begin(PIN_SCK, -1, PIN_MOSI, PIN_CS);
    display.init(0, pieno, 10, false);
    display.setRotation(0);
    schermoAcceso = true;
  }
  if (pieno) display.setFullWindow();
  else display.setPartialWindow(0, 0, display.width(), display.height());
}
void disegna(const char* avviso = nullptr) {
  // La pulizia completa lampeggia per qualche secondo: si fa nei cicli automatici, non mentre qualcuno usa il pulsante
  bool pieno = s.parziali == 0 || s.parziali >= (inUso || avviso ? 60 : REFRESH_PIENO);
  preparaSchermo(pieno);
  display.firstPage();
  do {
    display.fillScreen(GxEPD_WHITE);
    if (avviso) { paginaAvviso(avviso); continue; }
    contenuto();
  } while (display.nextPage());
  if (!inUso || avviso) riposaSchermo();

  s.parziali = pieno ? 1 : s.parziali + 1;
  if (avviso && s.parziali < REFRESH_PIENO) s.parziali = REFRESH_PIENO;   // pulizia al prossimo ciclo automatico
  s.mostratoCo2 = s.co2; s.mostratoTemp = s.temp; s.cicliDaDisegno = 0;
}

void mostra(void (*pagina)(), bool pieno = true) {   // schermate speciali: menu, configurazione, spento
  bool resta = inUso && !pieno;           // solo il menu si scorre: le altre restano a lungo
  if (s.parziali == 0) pieno = true;
  preparaSchermo(pieno);
  display.firstPage();
  do { display.fillScreen(GxEPD_WHITE); pagina(); } while (display.nextPage());
  if (!resta) riposaSchermo();
  s.parziali = REFRESH_PIENO;             // pulizia al prossimo ciclo automatico
}

// ---------- Calibrazione manuale all'aperto ----------
// Se il pulsante e' bloccato non puo' svegliare la scheda: la terrebbe accesa fino a scaricare la batteria
void svegliaColTasto() { if (!premuto()) esp_sleep_enable_ext1_wakeup(1ULL << PIN_TASTO, ESP_EXT1_WAKEUP_ANY_LOW); }

void calibra() {
  rilascia();
  guardiano(600);
  if (inMisura) delay(5200);              // lascia finire la misura in corso
  tocchi = 0;
  disegna("Calibrating: 4 min outdoors. Tap to stop");
  if (scd41.startPeriodicMeasurement() != 0) { disegna("CO2 sensor not found"); delay(4000); return; }
  for (int i = 0; i < 240; i++) {
    attendi(1000);
    if (!tocchi && !premuto()) continue;
    scd41.stopPeriodicMeasurement();
    disegna("Calibration stopped");
    rilascia();
    delay(1500);
    return;
  }
  uint16_t aria = 0; float ta = 0, ha = 0;
  bool letta = scd41.readMeasurement(aria, ta, ha) == 0;
  scd41.stopPeriodicMeasurement();
  delay(500);
  if (letta && aria > 800) {              // in casa la calibrazione rovinerebbe tutte le misure successive
    disegna("Not outdoor air: nothing was changed");
    delay(5000);
    return;
  }
  uint16_t corr = 0xFFFF;
  int16_t err = scd41.performForcedRecalibration(CO2_ESTERNA_PPM, corr);
  disegna(err == 0 && corr != 0xFFFF ? "Calibration done" : "Calibration failed: try again");
  delay(4000);
}

// ---------- Storico ----------
void aggiornaStorico() {
  int16_t t10 = (int16_t)lroundf(s.temp * 10); uint8_t ur = (uint8_t)lroundf(s.umid);
  bool caldo = s.inCarica || s.attesaCalore;   // in carica e nell'ora dopo il clima non si registra
  if (caldo) { t10 = 0; ur = SENZA_CLIMA; }
  bool est = esterno();
  float te = est ? fuoriOra() : 0;
  int16_t te10 = (int16_t)lroundf(te * 10); uint8_t ue = est ? (uint8_t)lroundf(umiditaDa(te, vapore(s.m.t, s.m.ur))) : SENZA_CLIMA;
  if (!s.scdOk) aggiungiPunto({0, 0, 0, 0, SENZA_CLIMA});   // misura mancata: resta un buco, senza spostare il resto del grafico
  else {
    aggiungiPunto({s.co2, t10, te10, ur, ue});
    cercaRicambio();
    s.somma += s.co2; s.nCo2++;
    if (!caldo) { s.sommaT += t10; s.sommaU += ur; s.nClima++; }
    if (s.co2 > s.picco) s.picco = s.co2;
  }
  if (++s.nSomma < 12) return;            // ogni ora
  int k = s.nClima;                       // bastano 6 misure buone su 12
  bool ok = k >= 6;
  aggiungiOra({(uint16_t)(s.nCo2 ? s.somma / s.nCo2 : 0), s.picco, (int16_t)(ok ? s.sommaT / k : 0), te10,
               ok ? (uint8_t)(s.sommaU / k) : SENZA_CLIMA, ue});
  s.somma = 0; s.sommaT = s.sommaU = 0; s.picco = 0; s.nSomma = s.nClima = s.nCo2 = 0;
  salvaStorico();
}

void controllaCarica() {                  // tensione risalita = batteria ricaricata
  if (s.battCarica == 0 || s.batt > s.battCarica + 0.03f) { s.battCarica = s.batt; s.cicloCarica = s.ciclo; }

  // Mentre carica la scheda scalda: la tensione sale di colpo e scende quando si stacca il cavo
  if (s.battRif == 0) s.battRif = s.batt;
  if (s.inCarica) {
    s.battMax = fmaxf(s.battMax, s.batt);
    s.inCarica++;
    if (s.batt < s.battMax - 0.02f || s.inCarica > 120) {   // staccato, oppure 10 ore: carica finita
      s.inCarica = 0; s.attesaCalore = 12; s.battRif = s.batt;
      s.battCarica = s.batt; s.cicloCarica = s.ciclo;       // i giorni rimasti si contano da qui, anche dopo una ricarica parziale
    }
  } else if (s.batt > s.battRif + 0.04f) {
    s.inCarica = 1; s.battMax = s.batt; s.attesaCalore = 0; s.pcInizio = percentuale(s.battRif);
  } else {
    if (s.attesaCalore) s.attesaCalore--;                   // un'ora per raffreddarsi
    s.battRif = fminf(s.batt, s.battRif + 0.001f);
  }
}

// ---------- Tasto ----------

// ---------- Configurazione dal telefono ----------
#define AP_NOME "Air-Monitor"
#define AP_PASS "freshair"
// Codice QR gia' pronto per: WIFI:T:WPA;S:Air-Monitor;P:freshair;;
// Se cambi nome o password della rete di configurazione va rifatto.
constexpr int QR_LATO = 29;
const uint64_t QR[QR_LATO] = {0x1FC9CF7FULL,0x104CB841ULL,0x175C415DULL,0x175B195DULL,0x1750835DULL,0x1050ED41ULL,0x1FD5557FULL,0x1D8400ULL,0x17CD7E7CULL,0x10931B56ULL,0xEEF3CE8ULL,0xE9763D3ULL,0x1258023CULL,0xF1BD3B6ULL,0x1DCEF5A4ULL,0x1A96A708ULL,0x1C666E2BULL,0x14AA1BDAULL,0x14C72DF0ULL,0x123F6511ULL,0x1E7B0BFCULL,0x1AD514ULL,0x1FCEF954ULL,0x105A8718ULL,0x175679F8ULL,0x175E121BULL,0x1755FF7EULL,0x1048759AULL,0x1FD968D8ULL};
int retiTrovate = 0;
char reti[12][33];
bool inviato = false;

void testoHtml(std::string& o, const char* t) {
  for (; *t; t++) { if (*t == '&') o += "&amp;"; else if (*t == '<') o += "&lt;"; else if (*t == '"') o += "&quot;"; else if (*t == '\'') o += "&#39;"; else o += *t; }
}
std::string paginaWeb() {
  std::string o = "<!DOCTYPE html><html lang=en><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>Air monitor</title><style>"
    "*{box-sizing:border-box}body{margin:0;background:#f1ece2;color:#1c1c1a;font:17px/1.4 -apple-system,system-ui,Roboto,sans-serif}"
    "main{max-width:420px;margin:auto;padding:36px 22px}h1{font-size:30px;margin:0 0 4px;letter-spacing:-.02em}p{margin:0 0 26px;color:#6b675e}"
    "label{display:block;font-weight:600;font-size:15px;margin:18px 0 6px}input,select{width:100%;height:50px;border:1px solid #cfc9bc;border-radius:12px;background:#fff;color:inherit;font:inherit;padding:0 14px}"
    "small{display:block;color:#6b675e;margin-top:6px;font-size:14px}button{width:100%;height:54px;margin-top:30px;border:0;border-radius:27px;background:#1c1c1a;color:#fff;font:600 17px system-ui}"
    "</style></head><body><main><h1>Air monitor</h1><p>Connect it to your Wi-Fi. It takes a minute.</p><form method=post action=/save>"
    "<label for=s>Wi-Fi network</label><select id=s name=s onchange=\"o.hidden=this.value!=''\">";
  for (int i = 0; i < retiTrovate; i++) {
    o += "<option value=\""; testoHtml(o, reti[i]); o += strcmp(reti[i], imp.ssid) ? "\">" : "\" selected>"; testoHtml(o, reti[i]); o += "</option>";
  }
  o += "<option value=''>Other network</option></select><div id=o";
  if (retiTrovate) o += " hidden";
  o += "><label for=n>Network name</label><input id=n name=n maxlength=32 autocapitalize=none autocomplete=off></div>"
    "<label for=p>Password</label><input id=p name=p type=password maxlength=63 autocomplete=off><small>Only 2.4 GHz networks are supported."
    ;
  if (strlen(imp.ssid)) o += " For a network you have used before, you can leave the password empty. The last 5 are remembered, each with its room name and weather.";
  o += "</small><label for=r>Room name</label><input id=r name=r maxlength=24 value=\"";
  testoHtml(o, imp.stanza);
  o += "\"><label for=c>City, optional</label><input id=c name=c maxlength=40 autocomplete=off><small>Leave it empty and the monitor finds it from the Wi&#8209;Fi networks nearby, using beaconDB.</small>"
    "<label for=e>Email, optional</label><input id=e name=e type=email maxlength=64 value=\"";
  testoHtml(o, imp.email);
  o += "\"><small>Adds a fourth weather source, MET Norway, which asks its users for a contact.</small>"
    "<button>Save and connect</button></form></main><script>var o=document.getElementById('o')</script></body></html>";
  return o;
}


void ripulisci(char* testo, int largo) {   // toglie gli accenti e accorcia il testo se non entra
  static const char* const PIANE = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
  char* d = testo;
  for (const char* p = testo; *p; p++) {
    uint8_t c = *p;
    if (c < 0x80) *d++ = c;
    else if (c == 0xC3 && p[1]) *d++ = PIANE[(uint8_t)*++p & 63];
  }
  *d = 0;
  for (size_t n = strlen(testo); n > 1 && larghezza(F_T, testo) > largo; ) testo[--n] = 0;
}

// ---------- Posizione ----------
char vicine[12][18]; int8_t segnali[12]; int nVicine = 0;    // reti Wi-Fi intorno, per capire dove ci si trova
char cittaScritta[41] = "";

void ricordaVicina(const char* nome, const char* mac, int segnale) {
  size_t n = strlen(nome);
  if (nVicine >= 12 || strlen(mac) != 17) return;
  if (n >= 6 && !strcmp(nome + n - 6, "_nomap")) return;     // il proprietario chiede di non usarla
  if (strtol(mac, nullptr, 16) & 2) return;                  // indirizzo casuale, come i telefoni
  strcpy(vicine[nVicine], mac); segnali[nVicine++] = segnale;
}
void ricordaVicine(int n) {
  nVicine = 0;
  for (int i = 0; i < n; i++) ricordaVicina(WiFi.SSID(i).c_str(), WiFi.BSSIDstr(i).c_str(), WiFi.RSSI(i));
}
// beaconDB: riconosce la zona dalle reti vicine; se non le conosce usa la connessione, meno precisa
bool rileva(float& la, float& lo, bool& precisa) {
  char corpo[900]; int n = snprintf(corpo, sizeof corpo, "{\"considerIp\":true,\"wifiAccessPoints\":[");
  for (int i = 0; i < nVicine; i++)
    n += snprintf(corpo + n, sizeof corpo - n, "%s{\"macAddress\":\"%s\",\"signalStrength\":%d}", i ? "," : "", vicine[i], segnali[i]);
  snprintf(corpo + n, sizeof corpo - n, "]}");
  float raggio = 1e6f;
  if (!scarica("https://api.beacondb.net/v1/geolocate", 600, nullptr, corpo) ||
      !numero(dopo("\"location\"", "\"lat\":"), -90, 90, la) || !numero(dopo("\"location\"", "\"lng\":"), -180, 180, lo)) return false;
  numero(dopo("{", "\"accuracy\":"), 0, 1e7f, raggio);
  precisa = !strstr(risposta, "\"fallback\"") && raggio <= 5000;
  return true;
}
// Citta' scritta sul telefono. Ci sono omonimi: si sceglie quella vicina alla posizione rilevata, altrimenti la piu' grande
bool cercaCitta(const char* testo, bool rilevata, float la, float lo, float& lat, float& lon, float& quota, char* nome, size_t nn) {
  char cod[125]; int k = 0;
  for (const char* p = testo; *p && k < 120; p++)
    if (isalnum((uint8_t)*p)) cod[k++] = *p; else k += snprintf(cod + k, 4, "%%%02X", (uint8_t)*p);
  cod[k] = 0;
  float meglio = -1;
  for (const char* lingua : {"en", "nl", "it", "de", "fr"}) {
    char url[260];
    snprintf(url, sizeof url, "https://geocoding-api.open-meteo.com/v1/search?name=%s&count=10&language=%s&format=json", cod, lingua);
    if (!scarica(url, 6900)) continue;
    char* p = strstr(risposta, "\"name\":\"");
    while (p) {
      char* poi = strstr(p + 8, "\"name\":\"");
      if (poi) *poi = 0;
      auto campo = [&](const char* c, float mi, float ma, float& v) { const char* q = strstr(p, c); return q && numero(q + strlen(c), mi, ma, v); };
      float a, o, q = 0, abitanti = 0;
      if (campo("\"latitude\":", -90, 90, a) && campo("\"longitude\":", -180, 180, o)) {
        campo("\"elevation\":", -500, 6000, q); campo("\"population\":", 0, 1e9f, abitanti);
        float d = rilevata ? distanza(la, lo, a, o) : 1e6f;
        float voto = d < 150 ? 1e10f - d * 1e7f : abitanti;
        if (voto > meglio) { meglio = voto; lat = a; lon = o; quota = q; copiaFinoA(nome, nn, p + 8, '"'); }
      }
      if (!poi) break;
      *poi = '"'; p = poi;
    }
    if (meglio > 1e9f || (!rilevata && meglio > 50000)) break;
  }
  return meglio >= 0;
}
void trovaPosizione(bool muto) {          // con il Wi-Fi acceso: dopo la configurazione, oppure in silenzio se il posto puo' essere cambiato
  if (!muto) disegna("Connected. Finding your location...");
  char avviso[90], nome[32] = "";
  float la = 0, lo = 0, lat, lon, quota = 0; bool precisa = false;
  bool rilevata = rileva(la, lo, precisa);
  if (muto) cittaScritta[0] = 0;
  if (strlen(cittaScritta) && cercaCitta(cittaScritta, rilevata, la, lo, lat, lon, quota, nome, sizeof nome)) {
    ripulisci(nome, 180);
    if (distanza(imp.lat, imp.lon, lat, lon) > 3) nuovaPosizione(lat, lon, quota, true);
    strcpy(imp.citta, nome);
    imp.manuale = true;
    snprintf(avviso, sizeof avviso, "Weather for %s", imp.citta);
  } else if (rilevata && distanza(imp.lat, imp.lon, la, lo) > (precisa && !(muto && imp.manuale) ? 5 : 80)) {
    nuovaPosizione(la, lo, 0, false);
    char url[150];
    snprintf(url, sizeof url, "https://nominatim.openstreetmap.org/reverse?lat=%.2f&lon=%.2f&zoom=10&format=jsonv2&accept-language=en", la, lo);
    if (scarica(url, 3000)) copiaFinoA(nome, sizeof nome, dopo("{", "\"name\":\""), '"');
    ripulisci(nome, 180);
    if (!nome[0]) snprintf(nome, sizeof nome, "%.2f, %.2f", la, lo);
    strcpy(imp.citta, nome);
    imp.manuale = false;
    snprintf(avviso, sizeof avviso, precisa ? "Weather for %s" : "Weather near %s, approximate", imp.citta);
  } else snprintf(avviso, sizeof avviso, strlen(cittaScritta) ? "City not found. Using %s" : "Weather for %s", imp.citta);
  if (muto) return;
  disegna(avviso);
  delay(4000);
}

void paginaPortale() {
  const int m = 6, x0 = SX + 4, y0 = 56;
  scrivi(SX, 32, F_T, "Wi-Fi setup");
  for (int r = 0; r < QR_LATO; r++) for (int c = 0; c < QR_LATO; c++)
    if (QR[r] >> (QR_LATO - 1 - c) & 1) display.fillRect(x0 + c * m, y0 + r * m, m, m, GxEPD_BLACK);
  int x = x0 + QR_LATO * m + 24;
  scrivi(x, 74, F_T, "Scan the code");
  scrivi(x, 95, F_S, "with your phone");
  scrivi(x, 128, F_T, "Join the network");
  scrivi(x, 149, F_S, AP_NOME);
  scrivi(x, 182, F_T, "Choose Wi-Fi");
  scrivi(x, 203, F_S, "on the page");
  scrivi(SX, 262, F_XS, "No page? Open 192.168.4.1 · Password: " AP_PASS);
  scrivi(SX, 282, F_XS, "Tap the button to skip");
}

// Apre una rete propria e aspetta i dati dal telefono, al massimo 10 minuti. Torna true se si e' collegato.
bool portale() {
  static WebServer web(80);
  static DNSServer dns;
  static bool pronto = false;
  velocita(VELOCE);
  rilascia();
  const Impostazioni vecchie = imp;       // se si esce senza collegarsi si torna a queste
  while (true) {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    int n = WiFi.scanNetworks();
    retiTrovate = 0;
    ricordaVicine(n);
    for (int i = 0; i < n && retiTrovate < 12; i++) {        // gia' in ordine di segnale
      bool nuova = WiFi.SSID(i).length() > 0;
      for (int j = 0; j < retiTrovate; j++) if (!strcmp(reti[j], WiFi.SSID(i).c_str())) nuova = false;
      if (nuova) copia(reti[retiTrovate++], 33, WiFi.SSID(i).c_str());
    }
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_NOME, AP_PASS);
    delay(200);
    dns.start(53, "*", WiFi.softAPIP());
    if (!pronto) {
      pronto = true;
      web.on("/", []() { web.send(200, "text/html", paginaWeb().c_str()); });
      web.on("/save", HTTP_POST, []() {
        const char* v = web.arg("s").length() ? "s" : "n";
        if (!web.arg(v).length()) { web.sendHeader("Location", "http://192.168.4.1/"); web.send(302, "text/plain", ""); return; }
        bool stessa = strcmp(imp.ssid, web.arg(v).c_str()) == 0;
        leggiReti();
        int k = cercaNota(web.arg(v).c_str());
        copia(imp.ssid, sizeof imp.ssid, web.arg(v).c_str());
        if (web.arg("p").length()) copia(imp.pass, sizeof imp.pass, web.arg("p").c_str());
        else if (k >= 0) copia(imp.pass, sizeof imp.pass, note[k].pass);   // rete gia' usata: vale la password salvata
        else if (!stessa) imp.pass[0] = 0;
        if (web.arg("r").length()) { copia(imp.stanza, sizeof imp.stanza, web.arg("r").c_str()); ripulisci(imp.stanza, 250); }
        copia(imp.email, sizeof imp.email, web.arg("e").c_str());
        copia(cittaScritta, sizeof cittaScritta, web.arg("c").c_str());
        web.send(200, "text/html", "<!DOCTYPE html><meta charset=utf-8><meta name=viewport content='width=device-width'><body style='background:#f1ece2;color:#1c1c1a;font:17px system-ui;text-align:center;padding:30vh 24px'><h1>Saved</h1>Now look at the monitor.");
        inviato = true;
      });
      web.onNotFound([]() { web.sendHeader("Location", "http://192.168.4.1/"); web.send(302, "text/plain", ""); });   // cosi' il telefono apre la pagina da solo
    }
    web.begin();
    inviato = false;
    mostra(paginaPortale);
    uint32_t t0 = millis();
    guardiano(900);
    bool esci = false;
    while (!inviato && !esci && millis() - t0 < 600000) {
      dns.processNextRequest();
      web.handleClient();
      if (premuto()) { rilascia(); esci = true; }
      delay(5);
    }
    if (inviato) for (uint32_t t1 = millis(); millis() - t1 < 1500; delay(5)) web.handleClient();   // lascia arrivare la risposta
    web.stop();
    dns.stop();
    WiFi.softAPdisconnect(true);
    if (!inviato) { imp = vecchie; WiFi.mode(WIFI_OFF); return false; }
    guardiano(300);
    disegna("Connecting to your Wi-Fi...");
    s.reteOk = connetti();
    if (s.reteOk) { salvaImpostazioni(); trovaPosizione(); salvaImpostazioni(); }
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    if (s.reteOk) return true;
    disegna("Could not connect. Check the password");
    delay(5000);
  }
}

// ---------- Aggiornamento da internet ----------
// GitHub compila il programma e lo mette su una pagina pubblica (AGGIORNAMENTI in config.h). Dal menu il monitor guarda
// se c'e' una versione diversa dalla sua e la installa solo se glielo dici, con il pulsante.
// Il file va nella meta' libera della memoria: se arriva a pezzi, danneggiato o e' di un altro programma, non cambia niente.
// Se la versione nuova si blocca prima di addormentarsi la prima volta, al riavvio la scheda torna da sola a quella di prima.
const char MARCA[] = "@aria-espink36";    // riconosce i nostri file. La chiocciola compare solo all'inizio
char aggVersione[12] = "", aggMd5[33] = "", aggNovita[64] = "";
uint32_t aggByte = 0;
bool aggFatto = false;
RTC_DATA_ATTR bool confermato = false;    // resta durante il sonno, si azzera a ogni riavvio
bool aggiornato = false;
extern "C" bool verifyRollbackLater() { return true; }   // la conferma la da' conferma(), non l'avvio
void conferma() {                         // il primo giro e' arrivato in fondo: questa versione va bene
  if (confermato) return;
  confermato = true;
  esp_ota_mark_app_valid_cancel_rollback();
  Preferences p;
  if (aggiornato && p.begin("aria", false)) { p.remove("agg"); p.end(); }
}
uint32_t parteInUso() { const esp_partition_t* q = esp_ota_get_running_partition(); return q ? q->address : 0; }
int esitoAggiornamento() {                // 1 = versione nuova al primo avvio, -1 = e' tornata quella di prima, 0 = niente
  uint32_t vecchia = 0;
  Preferences p;
  if (!p.begin("aria", true)) return 0;
  bool c = p.getBytesLength("agg") == sizeof vecchia && p.getBytes("agg", &vecchia, sizeof vecchia) == sizeof vecchia;
  p.end();
  if (!c) return 0;
  aggiornato = vecchia != parteInUso();
  if (!aggiornato && p.begin("aria", false)) { p.remove("agg"); p.end(); }
  return aggiornato ? 1 : -1;
}
void paginaNuova() {
  scrivi(SX, 32, F_T, "Update");
  scriviDx(DX, 32, F_S, "Installed: " VERSIONE);
  int x = scrivi(SX - 2, 112, F_L, aggVersione);
  scrivi(x + 14, 112, F_M, "is ready");
  scrivi(SX, 146, F_S, aggNovita);
  display.fillRect(0, 186, 400, 44, GxEPD_BLACK);
  scrivi(SX, 218, F_M, "Hold 1 s to install", true);
  scrivi(SX, 262, F_S, "Tap: not now");
}
void paginaInstalla() {
  char b[32];
  snprintf(b, sizeof b, "Installing %s", aggVersione);
  scriviC(200, 128, F_M, aggFatto ? "Restarting" : b);
  display.fillRoundRect(184, 146, 32, 4, 2, GxEPD_BLACK);
  scriviC(200, 180, F_S, aggFatto ? "Back in less than a minute" : "Do not turn it off");
}
// Qui il sito deve dimostrare di essere davvero GitHub: da li' arriva un programma, non un dato pubblico
bool apri(HTTPClient& h, WiFiClientSecure& c, const char* file) {
  char url[120];
  snprintf(url, sizeof url, "%s%s", AGGIORNAMENTI, file);
  c.useBuiltinCACertBundle();
  c.setHandshakeTimeout(15);
  h.useHTTP10(true);
  h.setConnectTimeout(8000);
  h.setTimeout(8000);
  h.setUserAgent("MonitorAria/" VERSIONE);
  return h.begin(c, url) && h.GET() == 200;
}
void riga(const char*& p, char* d, size_t n) {   // copia una riga e passa alla successiva
  copiaFinoA(d, n, p, '\n');
  p = strchr(p, '\n');
  p = p ? p + 1 : "";
}
bool leggiVersione() {                    // versione.txt: aria, versione, byte, impronta MD5, novita'
  WiFiClientSecure c;
  HTTPClient h;
  char b[12] = "";
  if (!apri(h, c, "versione.txt")) { h.end(); return false; }
  int n = h.getSize();
  size_t k = n > 0 ? leggi(h, risposta, 300, n) : 0;
  risposta[k] = 0;
  h.end();
  const char* p = risposta;
  riga(p, b, sizeof b);
  if (strcmp(b, "aria")) return false;
  riga(p, aggVersione, sizeof aggVersione);
  riga(p, b, sizeof b);
  aggByte = strtoul(b, nullptr, 10);
  riga(p, aggMd5, sizeof aggMd5);
  riga(p, aggNovita, sizeof aggNovita);
  while (larghezza(F_S, aggNovita) > DX - SX) aggNovita[strlen(aggNovita) - 1] = 0;
  return strlen(aggVersione) && aggByte > 100000 && strlen(aggMd5) == 32;
}
// Solo il programma principale: comincia come un'immagine per ESP32-S3 e subito dopo ha la scheda descrittiva
bool fileGiusto(const uint8_t* d, size_t n) {
  static const uint8_t DESCRITTIVA[] = {0x32, 0x54, 0xCD, 0xAB};
  return n >= 48 && d[0] == 0xE9 && d[12] == 9 && d[13] == 0 && !memcmp(d + 32, DESCRITTIVA, 4);
}
const char* installa() {                  // nullptr = riuscito, altrimenti il motivo
  static uint8_t pezzo[4096];
  WiFiClientSecure c;
  HTTPClient h;
  char file[32];
  snprintf(file, sizeof file, "aria-%s.bin", aggVersione);
  if (!apri(h, c, file) || h.getSize() != (int)aggByte) { h.end(); return "Download failed. Try again later"; }
  if (!Update.begin(aggByte)) { h.end(); return "No room for the update"; }
  Update.setMD5(aggMd5);
  const char* errore = nullptr;
  size_t fatti = 0, marca = 0;
  uint32_t t0 = millis();
  int resta = (int)aggByte;
  while (fatti < aggByte && !errore) {
    size_t manca = aggByte - fatti;
    size_t n = leggi(h, (char*)pezzo, manca < sizeof pezzo ? manca : sizeof pezzo, resta, 10000);
    if (!n || millis() - t0 > 200000) errore = "Download interrupted. Try again";
    else if (!fatti && !fileGiusto(pezzo, n)) errore = "The update is not valid";
    else if (Update.write(pezzo, n) != n) errore = "Could not save the update";
    for (size_t i = 0; i < n && marca < sizeof MARCA - 1; i++) marca = pezzo[i] == (uint8_t)MARCA[marca] ? marca + 1 : pezzo[i] == (uint8_t)MARCA[0];
    fatti += n;
  }
  h.end();
  if (!errore && marca < sizeof MARCA - 1) errore = "The update is not valid";
  if (!errore && !Update.end()) errore = "The update was damaged. Try again";   // controlla l'impronta, poi la rende attiva
  if (errore) Update.abort();
  return errore;
}
void aspettaTocco(uint32_t fermoDa);
void aggiorna() {
  auto rinuncia = [](const char* perche) { WiFi.disconnect(true); WiFi.mode(WIFI_OFF); disegna(perche); delay(4000); };
  rilascia();
  if (!strlen(imp.ssid)) { rinuncia("Set up Wi-Fi first"); return; }
  if (!s.inCarica && livello() < 30) { rinuncia("Charge the battery first: 30% is needed"); return; }
  guardiano(300);
  velocita(VELOCE);
  disegna("Looking for a new version...");
  if (!connetti()) { rinuncia("Wi-Fi not reachable"); return; }
  if (!leggiVersione()) { rinuncia("Could not check. Try again later"); return; }
  if (!strcmp(aggVersione, VERSIONE)) { rinuncia("Up to date: version " VERSIONE); return; }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  aggFatto = false;
  tocchi = 0;
  mostra(paginaNuova);
  bool si = false;
  for (uint32_t t0 = millis(); millis() - t0 < 60000;) {   // come nel menu: un tocco e' no, 1 secondo e' si'
    if (!premuto() && !tocchi) { aspettaTocco(millis() - t0); continue; }
    uint32_t t1 = millis();
    while (premuto() && millis() - t1 < 900) delay(15);
    si = premuto();
    break;
  }
  if (!si) return;
  guardiano(300);
  mostra(paginaInstalla);
  rilascia();
  const char* errore = connetti() ? installa() : "Wi-Fi not reachable";
  if (errore) { rinuncia(errore); return; }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  aggFatto = true;
  mostra(paginaInstalla);
  salvaStorico();
  Preferences p;
  uint32_t qui = parteInUso();
  if (p.begin("aria", false)) { p.putBytes("agg", &qui, sizeof qui); p.end(); }
  riposaSchermo();
  salute.firma = 0;                       // riavvio voluto: non e' un blocco
  gpio_hold_en((gpio_num_t)PIN_ALIM);     // il sensore resta alimentato anche durante il riavvio
  esp_restart();
}

// ---------- Accensione e spegnimento ----------
// Lo schermo sembra un vetro: i componenti dietro, a grandezza reale e al loro posto.
// Un pezzo sveglio e' nero. La batteria lo e' sempre, anche da spento
void interno(const char* titolo, const char* riga1, const char* riga2, bool aria, bool rete) {
  display.drawBitmap(0, 0, DISEGNO_SPENTO, 400, 300, GxEPD_BLACK);
  if (rete) display.fillRoundRect(107, 24, 78, 70, 3, GxEPD_BLACK);
  scriviC(146, 64, F_S, "Wi-Fi", rete);
  scriviC(27, 148, F_XS, "CO₂");
  if (aria) {
    display.fillRoundRect(20, 156, 40, 40, 6, GxEPD_BLACK);
    display.fillRoundRect(29, 165, 22, 22, 2, GxEPD_WHITE);
    for (int y = 167; y < 185; y++) for (int x = 31; x < 49; x++) if ((x + y) % 2 == 0) display.drawPixel(x, y, GxEPD_BLACK);
  }
  scrivi(172, 250, F_M, titolo, true);    // in chiaro sulla batteria
  scrivi(172, 274, F_S, riga1, true);
  scrivi(172, 291, F_S, riga2, true);
}
void paginaSpento() { interno("Off", "Hold the button for 3 seconds", "to turn on", false, false); }

// Accensione: la stessa immagine dello spegnimento, e i pezzi si svegliano man mano che rispondono davvero
bool svegliaAria = false, svegliaRete = false;
const char* svegliaFrase = "";
void paginaSveglia() { interno("Hello", svegliaFrase, "", svegliaAria, svegliaRete); }
void sveglia(const char* frase, bool pieno = false) { svegliaFrase = frase; mostra(paginaSveglia, pieno); }
// Spegnimento: l'accensione al contrario. Si addormenta solo cio' che era sveglio
void paginaSaluto() { interno("Goodbye", svegliaFrase, "", svegliaAria, svegliaRete); }
void saluta() {
  svegliaAria = s.scdOk;
  svegliaRete = strlen(imp.ssid) && s.reteOk;
  if (svegliaRete) {
    svegliaFrase = "Closing Wi-Fi"; mostra(paginaSaluto, false); delay(350);
    svegliaRete = false;
  }
  if (svegliaAria) { svegliaFrase = "Closing sensors"; mostra(paginaSaluto, false); delay(350); }
}
void restaSpento() {                      // solo il pulsante puo' svegliarlo
  conferma();
  salute.blocchi = salute.pause = 0;
  togliCorrente();
  gpio_hold_en((gpio_num_t)PIN_ALIM);
  gpio_deep_sleep_hold_en();
  rtc_gpio_pullup_en((gpio_num_t)PIN_TASTO);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_TASTO);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  if (premuto()) esp_sleep_enable_timer_wakeup(CICLO_SECONDI * 1000000ULL);   // bloccato: ricontrolla fra 5 minuti
  else esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  svegliaColTasto();
  esp_deep_sleep_start();
}
void spegni() {
  salvaStorico();
  saluta();                               // risponde subito, prima della pagina definitiva
  mostra(paginaSpento);                   // resta a lungo: va disegnata pulita
  if (!rilascia()) return;                // non e' un dito: resta acceso e continua a misurare
  delay(50);
  s.spento = true;
  s.pagina = s.cicliPagina = s.parziali = 0;
  restaSpento();
}

// ---------- Attesa del prossimo tocco ----------
constexpr uint32_t SCHERMO_PRONTO = 3000, RESTA_PRONTO = 20000;   // millisecondi dopo l'ultimo tocco
void aspettaTocco(uint32_t fermoDa) {     // un passo di 15-20 ms: prima tutto acceso, poi in sonno leggero
  if (fermoDa < SCHERMO_PRONTO) delay(15); else attendi(20);
}

// ---------- Menu ----------
// Scende dal pulsante lungo un filo: il punto pieno e' la voce scelta. La pagina sotto si dissolve, senza bordi
struct { const char* const* voci; int n, scelta, sotto; const char* nota[2]; } filo = {};
void paginaFilo() {
  uint8_t prima = s.pagina;
  s.pagina = (uint8_t)filo.sotto;
  dietroMenu = true;
  contenuto();
  dietroMenu = false;
  s.pagina = prima;
  static const uint8_t TRAMA[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  display.fillRect(0, 0, 186, 300, GxEPD_WHITE);
  for (int y = 0; y < 300; y++) for (int x = 186; x < 400; x++) {
    float t = (x - 185) / 95.0f;
    if (TRAMA[y & 3][x & 3] >= (t > 1 ? 8 : t * 8)) display.drawPixel(x, y, GxEPD_WHITE);
  }
  constexpr int FX = 26, PASSO = 34;      // FX = centro del pulsante, visto da davanti
  display.fillRect(FX - 1, 0, 2, 36 + (filo.n - 1) * PASSO, GxEPD_BLACK);
  int y = 36;
  for (int i = 0; i < filo.n; i++, y += PASSO) {
    bool qui = i == filo.scelta;
    display.fillCircle(FX, y, qui ? 8 : 5, GxEPD_BLACK);
    if (!qui) display.fillCircle(FX, y, 3, GxEPD_WHITE);
    const Font& f = qui ? F_M : F_T;
    display.fillRect(44, y - 14, larghezza(f, filo.voci[i]) + 10, 28, GxEPD_WHITE);
    scrivi(48, y + 7, f, filo.voci[i]);
  }
  for (const char* n : filo.nota) if (n) {
    display.fillRect(44, y - 23, larghezza(F_XS, n) + 10, 16, GxEPD_WHITE);
    scrivi(48, y - 11, F_XS, n);
    y += 16;
  }
  const char* come = "Tap: next · Hold 1 s: select";
  display.fillRect(0, 280, SX + larghezza(F_XS, come) + 8, 20, GxEPD_WHITE);
  scrivi(SX, 293, F_XS, come);
}
int scegli() {                            // tocco: voce dopo; 1 secondo: sceglie; -1 = nessuna scelta per 25 secondi
  tocchi = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 25000) {
    if (!premuto() && !tocchi) { aspettaTocco(millis() - t0); continue; }
    guardiano(300);
    uint32_t t1 = millis();
    while (premuto() && millis() - t1 < 900) delay(15);
    if (premuto()) return filo.scelta;
    uint8_t n = tocchi; tocchi = 0;
    filo.scelta = (filo.scelta + (n ? n : 1)) % filo.n;
    mostra(paginaFilo, false);
    t0 = millis();
  }
  return -1;
}
bool reteNuova = false;
void menu(uint32_t t0, int sotto) {       // t0 = inizio della pressione che lo ha aperto, sotto = pagina che resta dietro
  static const char* const VOCI[] = {"History", "Status", "Wi-Fi setup", "Turn off", "Calibrate", "Update", "Back"};
  static const char* const CONFERMA[] = {"Back", "Start"};
  filo = {VOCI, 7, 0, sotto, {nullptr, nullptr}};
  mostra(paginaFilo, false);
  while (premuto() && millis() - t0 < 4000) delay(15);
  if (premuto()) { spegni(); return; }    // 4 secondi: spegne, come nelle altre schermate
  enum { M_STORICO, M_STATO, M_RETE, M_SPEGNI, M_CALIBRA, M_AGGIORNA, M_INDIETRO };   // nell'ordine di VOCI
  int v = scegli();
  if (v == M_CALIBRA) {                   // la calibrazione va fatta solo all'aperto: si chiede conferma
    filo = {CONFERMA, 2, 0, sotto, {"Take it outdoors first.", "It needs 4 minutes there."}};
    mostra(paginaFilo, false);
    rilascia();
    v = scegli();
    if (v >= 0) v = v == 1 ? M_CALIBRA : M_INDIETRO;
  }
  if (v < 0 || v == M_INDIETRO) s.pagina = sotto < PAGINE ? sotto : 0;   // si torna dove si era
  if (v < 0) return;
  if (v == M_STORICO || v == M_STATO) { s.pagina = v == M_STATO ? STATO : STORICO; disegna(); }
  else if (v == M_RETE) { rilascia(); reteNuova = portale(); }
  else if (v == M_SPEGNI) spegni();
  else if (v == M_CALIBRA) calibra();
  else if (v == M_AGGIORNA) aggiorna();
  rilascia();
  tocchi = 0;
}

void gestisciTasto(bool sveglia) {        // resta attento per 20 secondi; sveglia = la pressione ha acceso la scheda
  uint32_t ultimo = millis();
  bool primo = true, provato = false;     // primo: la pressione che ha svegliato la scheda; provato: rete assente
  inUso = true;
  velocita(VELOCE);
  svegliFino = adesso() + 1800;
  while (millis() - ultimo < RESTA_PRONTO) {
    if (!primo && !premuto() && !tocchi) {
      if (millis() - ultimo > 4000 && adesso() >= s.prossimo) break;   // e' ora di misurare
      if (s.pagina == PIOGGIA && millis() - ultimo > 700 && !pioggiaNo && !inMisura && pioggiaVecchia()) {   // il radar si legge aprendo la pagina
        bool ok = alTocco(true);
        if (tocchi || premuto()) continue;
        pioggiaNo = !ok;
        disegna();
        ultimo = millis();
        continue;
      }
      if (millis() - ultimo > SCHERMO_PRONTO && !provato && !inMisura && meteoVecchio()) {
        if (alTocco(false)) disegna();
        else if (!tocchi && !premuto()) provato = true;
        continue;
      }
      aspettaTocco(millis() - ultimo);
      continue;
    }
    guardiano(300);
    uint32_t t0 = millis();
    while (premuto() && millis() - t0 < 800) delay(15);
    uint8_t n = tocchi; tocchi = 0;       // tocchi arrivati mentre lo schermo si aggiornava: si contano tutti
    if (primo && sveglia) n++;
    primo = false;
    pioggiaNo = false;
    if (!premuto()) {
      if (!n) n = 1;
      if (s.pagina >= STORICO) { int k = s.pagina - STORICO + n; s.pagina = k < STORICI ? STORICO + k : 0; }   // dopo l'ultima si torna alla principale
      else s.pagina = s.pagina == STATO ? 0 : (s.pagina + n) % PAGINE;
    }
    else if (s.pagina < STORICO) {
      int sotto = s.pagina;
      s.pagina = 0;
      menu(t0, sotto);
      if (s.pagina >= STATO) { s.cicliPagina = 0; ultimo = millis(); continue; }   // gia' disegnata
    }
    else {                                // si vede subito, senza aspettare il rilascio
      s.pagina = 0; s.cicliPagina = 0; disegna();
      while (premuto() && millis() - t0 < 4000) delay(15);
      if (premuto()) { spegni(); s.pagina = 0; }   // se torna, il pulsante e' bloccato da qualcosa
      else { tocchi = 0; ultimo = millis(); continue; }
    }
    s.cicliPagina = 0;
    if (reteNuova) { reteNuova = false; salute.reteKo = 0; riposaSchermo(); usaRete(true); }        // rete appena configurata
    disegna();
    if (s.bloccato) break;
    ultimo = millis();
  }
  inUso = false;
  riposaSchermo();
  velocita(LENTO);
}

void sonnoProfondo(uint64_t secondi) {
  conferma();
  salute.blocchi = salute.pause = 0;      // arrivato in fondo
  // Il sensore resta alimentato: serve alla sua autocalibrazione
  gpio_hold_en((gpio_num_t)PIN_ALIM);
  gpio_deep_sleep_hold_en();
  rtc_gpio_pullup_en((gpio_num_t)PIN_TASTO);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_TASTO);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);   // tiene attivo il pull-up
  esp_sleep_enable_timer_wakeup(secondi * 1000000ULL);
  svegliaColTasto();
  esp_deep_sleep_start();
}

void dormi() {
  if (!premuto()) s.bloccato = false;
  while (!s.bloccato && (tocchi || premuto())) gestisciTasto();   // premuto durante la misura o la rete
  int64_t manca = s.prossimo - adesso();
  uint32_t resto = manca < 5 ? 5 : manca > CICLO_SECONDI ? CICLO_SECONDI : (uint32_t)manca;
#if DIAGNOSTICA
  guardiano(600);
  conferma();
  LOG("Pausa %lu s\n", (unsigned long)resto); delay(resto * 1000UL); ESP.restart();
#else
  sonnoProfondo(resto);
#endif
}

void setup() {
  // Va letto subito: attendi() usa il sonno e ne cambia la causa
  bool daTasto = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT1;
  if (!daTasto) velocita(LENTO);
  rtc_gpio_deinit((gpio_num_t)PIN_TASTO);
  pinMode(PIN_TASTO, INPUT_PULLUP);
  guardiano(300);
  ascoltaTasto();
  bool riacceso = s.firma == FIRMA && s.spento;
  if (riacceso) {                         // era spento: servono circa 3 secondi, cosi' in borsa non si accende da solo
    uint32_t t0 = millis();
    while (daTasto && premuto() && millis() - t0 < 2700) delay(10);
    if (millis() - t0 < 2700) { pinMode(PIN_ALIM, OUTPUT); restaSpento(); }
    s.spento = false;
    s.avvio = s.dovEro = true;
    daTasto = false;
  }
#if !DIAGNOSTICA
  pinMode(43, INPUT); pinMode(44, INPUT);   // seriale: va al convertitore USB, che a batteria e' spento e non deve ricevere corrente da qui
#endif
  pinMode(PIN_ALIM, OUTPUT);
#if !DIAGNOSTICA
  if (s.firma == FIRMA && s.vuota) {      // ancora scarica: si guarda la tensione senza accendere schermo e sensori
    s.batt = leggiBatteria();
    if (s.batt > 2.5f && s.batt < 3.6f) { digitalWrite(PIN_ALIM, LOW); sonnoProfondo(900); }
  }
#endif
  digitalWrite(PIN_ALIM, HIGH);           // prima si imposta, poi si sblocca il piedino
  gpio_hold_dis((gpio_num_t)PIN_ALIM);
  gpio_deep_sleep_hold_dis();
#if DIAGNOSTICA
  Serial.begin(115200); delay(1500);
#endif
  avviaSensori();

  bool prima = s.firma != FIRMA;
  bool recuperato = false, bloccata = false;
  if (prima) {                            // accensione vera, oppure ripartenza dopo un blocco
    int perche = esp_reset_reason();
    if (salute.firma != FIRMA_SALUTE || perche == ESP_RST_POWERON) salute = {FIRMA_SALUTE, 0, 0, false, 0};
    else bloccata = perche == ESP_RST_SW || perche == ESP_RST_PANIC || perche == ESP_RST_INT_WDT || perche == ESP_RST_TASK_WDT ||
                    perche == ESP_RST_WDT || perche == ESP_RST_BROWNOUT;
    if (bloccata) { salute.blocchi++; if (salute.inRete && salute.reteKo < 240) salute.reteKo += 2; }   // si e' fermato durante la rete: piu' cautela
    salute.inRete = false;
#if !DIAGNOSTICA
    if (salute.blocchi >= 6) {            // non riesce a ripartire: pause di 1, 6 e poi 24 ore, invece di scaricare la batteria riprovando
      uint32_t ore = salute.pause == 0 ? 1 : salute.pause == 1 ? 6 : 24;
      salute.blocchi = 3; if (salute.pause < 2) salute.pause++;
      togliCorrente();
      gpio_hold_en((gpio_num_t)PIN_ALIM);
      gpio_deep_sleep_hold_en();
      esp_sleep_enable_timer_wakeup(ore * 3600 * 1000000ULL);
      esp_deep_sleep_start();
    }
#endif
  }
  if (prima) {
    caricaImpostazioni();
    recuperato = (salute.blocchi < 3 || esp_reset_reason() == ESP_RST_BROWNOUT) && recuperaStorico();   // dopo 3 blocchi di fila la causa potrebbe essere lo storico: si riparte senza
    if (!recuperato) { memset(&s, 0, sizeof s); s.firma = FIRMA; }
    s.oraOk = adesso() > ORA_MINIMA;      // dopo un blocco l'orologio e' ancora giusto
    s.spento = false;
    s.avvio = true;
  }
  int esito = prima ? esitoAggiornamento() : 0;
  applicaFuso();
  s.batt = leggiBatteria();
  if (s.batt < 3.4f) { delay(30); s.batt = fmaxf(s.batt, leggiBatteria()); }   // una lettura sola non basta per fermare tutto

  // Batteria quasi scarica: si avvisa una volta, poi si controlla ogni 15 minuti. A riposo la tensione risale da sola:
  // si riparte solo quando e' stata ricaricata davvero, altrimenti si accenderebbe e spegnerebbe di continuo
  if (s.batt > 2.5f && s.batt < (s.vuota ? 3.6f : 3.35f)) {
    if (!s.vuota) {
      if (!prima) salvaStorico();
      s.parziali = 0;                     // resta a lungo: disegno completo
      disegna("Battery low: charge via USB-C");
      s.vuota = s.avvio = true;           // quando riparte, il sensore va preparato come alla prima accensione
    }
#if !DIAGNOSTICA
    togliCorrente();                      // il sensore spento lascia alla batteria la poca carica rimasta
    sonnoProfondo(900);
#endif
  }
  bool ricaricato = s.vuota;
  if (ricaricato) s.battRif = 3.4f;       // risalita da scarica: e' in carica
  s.vuota = false;
  bool avvio = s.avvio;                   // appena acceso, oppure ricaricato dopo la batteria scarica
  if (avvio) {
    delay(1000);                          // tempo di accensione dello SCD41
    if (!riacceso && !ricaricato && strlen(imp.ssid) == 0) { portale(); velocita(LENTO); }   // prima accensione: si configura dal telefono
    sveglia(esito > 0 ? "Update installed" : esito < 0 ? "Old version restored" : "Waking up", true);
    if (esito) delay(2500);
    svegliaAria = preparaScd41();         // ha risposto: da qui in poi e' nero
    sveglia(!svegliaAria ? "CO₂ sensor not responding" : strlen(imp.ssid) ? "Reading air and weather" : "Reading the air");
    if (!svegliaAria) delay(2000);
#if CALIBRA_ALL_AVVIO
    calibra();
#endif
    s.avvio = false;
    rilascia();
    tocchi = 0;                           // la pressione che ha acceso il monitor non cambia schermata
    if (riacceso || ricaricato) segnaInterruzione();
    if (recuperato) {
      if (!s.oraOk && strlen(imp.ssid) && connetti()) {   // serve per sapere quanto e' stato spento
        scarica("https://api.open-meteo.com/v1/forecast?latitude=52&longitude=5&current=is_day", 600);
        if (!oraVista) sincronizzaOra();
      }
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      segnaInterruzione();
    }
  }

  if (daTasto && !avvio) {                // solo navigazione: nessuna misura
    gestisciTasto(true);
    if (s.prossimo - adesso() > 5) dormi();
  }

  s.prossimo = adesso() + CICLO_SECONDI;
  s.scdOk = misuraScd41();
  if (s.scdOk && s.shtOk) sensoriKo = 0;
  else if (++sensoriKo == 3 || sensoriKo % (s.scdOk ? 576 : 36) == 0) { riavviaSensori(); s.scdOk = misuraScd41(); }   // dopo 15 minuti, poi ogni 3 ore. Se manca solo lo SHT45 ogni 2 giorni: senza corrente lo SCD41 perde la sua taratura
  controllaCarica();
  LOG("CO2 %u  T %.1f  UR %.0f  batt %.2f\n", s.co2, s.temp, s.umid, s.batt);
  aggiornaStorico();

  bool dopoBlocco = avvio && !esito && bloccata;   // la rete aspetta il giro successivo: potrebbe essere la causa
  bool mattina = eraNotte && !notte();    // si ricomincia con ora e meteo freschi
  if (mattina) regolaOra = true;
  if ((avvio && !dopoBlocco) || (!avvio && (mattina || s.ciclo % WIFI_OGNI_CICLI == 0))) usaRete(avvio || mattina);
  if (avvio && !dopoBlocco && strlen(imp.ssid)) {
    svegliaAria = s.scdOk;
    svegliaRete = s.reteOk;
    sveglia(!s.scdOk ? "CO₂ sensor not responding" : s.reteOk ? "Ready" : "Wi-Fi not reachable");
    delay(s.reteOk ? 700 : 2000);
  }
  if (!tuttiDormono() && meteoVecchio() && !retePausa()) alTocco(false);   // tocco arrivato durante la misura, o rete assente poco fa
  eraNotte = notte();
  bool buio = tuttiDormono();
  if (mattina) s.parziali = 0;            // schermo ripulito prima che qualcuno lo guardi

  s.cicliDaDisegno++;
  bool torna = s.pagina != 0 && ++s.cicliPagina >= RITORNO_CICLI;   // torna alla principale
  if (torna) { s.pagina = 0; s.cicliPagina = 0; }
  guida = avvio;
  if (avvio || torna || mattina) disegna();
  else if (!buio && (s.oraOk || s.cicliDaDisegno >= 6 || abs((int)s.co2 - (int)s.mostratoCo2) >= 15 ||
      fabsf(s.temp - s.mostratoTemp) >= 0.2f || !s.scdOk)) disegna();

  s.ciclo++;
  dormi();
}

void loop() {}
