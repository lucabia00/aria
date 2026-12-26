// ============================================================
//  config.h - l'unico file da modificare
// ============================================================
#pragma once

// --- Wi-Fi -----------------------------------------------------
// Puoi lasciare vuoto: alla prima accensione si imposta dal telefono,
// insieme al nome della stanza e all'email per MET Norway.
#define WIFI_SSID         ""
#define WIFI_PASSWORD     ""

// --- Meteo esterno (serve il Wi-Fi) ----------------------------
// Valori di partenza. Quando imposti il Wi-Fi dal telefono il monitor trova da solo
// posizione e stazioni vicine, quindi non serve cambiarli.
#define NOME_CITTA        "The Hague"
#define LATITUDINE        52.08f // L'Aia. Bastano due decimali
#define LONGITUDINE       4.31f
#define STAZIONE_METEO    "Voorschoten" // stazione KNMI, nome come su buienradar.nl. Fuori dall'Olanda: ""
#define AEROPORTO         "EHRD" // Rotterdam The Hague Airport
#define STAZIONE_ARIA     "NL10404" // Luchtmeetnet, Den Haag-Rebecquestraat. Fuori dall'Olanda: ""
// La quarta fonte, MET Norway, chiede un contatto a chi usa il servizio:
// scrivi la tua email tra le virgolette, oppure lascia vuoto per usarne tre.
#define CONTATTO_EMAIL    ""
#define METEO_OGNI_CICLI  12     // 12 x 5 min = ogni ora

// --- Home Assistant via MQTT (facoltativo) ---------------------
// Lascia vuoto MQTT_HOST se non lo usi. Serve il Wi-Fi.
#define MQTT_HOST         ""
#define MQTT_PORT         1883
#define MQTT_USER         ""
#define MQTT_PASSWORD     ""

// --- Aggiornamenti ---------------------------------------------
// Pagina pubblica da cui il menu Update scarica le versioni nuove. Finisce con la barra.
#define AGGIORNAMENTI     "https://lucabia00.github.io/aria/"

// --- Aspetto ---------------------------------------------------
#define NOME_STANZA       "Living room"

// --- Tempi -----------------------------------------------------
// NON cambiare 300: l'autocalibrazione dello SCD41 presuppone 5 minuti.
#define CICLO_SECONDI     300
#define WIFI_OGNI_CICLI   6      // 6 x 5 min = ogni 30 minuti
#define NOTTE_DALLE       0      // di notte lo schermo non si aggiorna da solo e il meteo si legge
#define NOTTE_ALLE        6      // una volta sola. Stesso numero in tutti e due = mai
#define RITORNO_CICLI     3      // dopo 15 minuti torna alla pagina principale
#define BATTERIA_MAH      2000   // capacita' della batteria, serve per la percentuale durante la ricarica
#define RICARICA_MA       400    // corrente di ricarica della ESPink, impostazione di fabbrica
#define BATTERIA_AVVISO   15     // sotto questa percentuale la schermata principale avvisa
#define REFRESH_PIENO     24     // pulizia completa dello schermo ogni 24 aggiornamenti, circa 2 ore

// --- Calibrazione ----------------------------------------------
// Lo SHT45 e' gia' tarato in fabbrica: lascia 0. Se dopo 2 ore a batteria, lontano dal sole,
// un buon termometro li' accanto dice altro, scrivi qui monitor - termometro.
#define OFFSET_SHT45_C    0.0f
// Lo stesso per lo SCD41, che misura la temperatura solo se lo SHT45 non risponde. Minimo 0.
#define OFFSET_TEMP_C     0.5f
#define CO2_ESTERNA_PPM   425    // CO2 dell'aria aperta
#define ALTITUDINE_M      5      // L'Aia. Conta per la CO2 quando manca la pressione dal meteo. Si aggiorna da sola
// 1 = all'accensione esegue la calibrazione: solo ALL'APERTO, poi rimettere 0
#define CALIBRA_ALL_AVVIO 0

// --- Diagnostica -----------------------------------------------
// 1 = messaggi sulla seriale e niente sonno profondo (consuma molto)
#define DIAGNOSTICA       0
