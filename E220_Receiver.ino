// =============================================================================
//  E220_Receiver.ino  —  ESP32-S3
//  EBYTE E220-900T22D  —  comunicazione raw senza libreria
//
//  Mappa registri (da datasheet v1.2, pag.14-16):
//    00H = ADDH
//    01H = ADDL
//    02H = REG0: UART_BPS[7:5] | PARITY[4:3] | AIR_RATE[2:0]
//    03H = REG1: SUBPACKET[7:6] | RSSI_NOISE[5] | rsvd[4:2] | TX_PWR[1:0]
//    04H = REG2: CHANNEL (0-80, byte intero)
//    05H = REG3: RSSI_BYTE[7] | TX_MODE[6] | rsvd[5] | LBT[4] | rsvd[3] | WOR_CYCLE[2:0]
//    06H = CRYPT_H (write-only, lettura restituisce sempre 0)
//    07H = CRYPT_L (write-only, lettura restituisce sempre 0)
//
//  Connessioni:
//    ESP32-S3 GPIO17 → E220 RXD (pin 3)  [TX2]
//    ESP32-S3 GPIO18 → E220 TXD (pin 4)  [RX2]
//    ESP32-S3 GPIO4  → E220 M0  (pin 1)
//    ESP32-S3 GPIO5  → E220 M1  (pin 2)
//    ESP32-S3 GPIO6  → E220 AUX (pin 5)
//    ESP32-S3 3.3V   → E220 VCC (pin 6)
//    ESP32-S3 GND    → E220 GND (pin 7)
//
//  Richiede secrets.h nella cartella dello sketch (identico a quello del TX).
// =============================================================================

#include <Preferences.h>
#include "mbedtls/aes.h"
#include "mbedtls/md.h"
#include "secrets.h"        // AES_KEY, MAC_KEY, LORA_CRYPT_HIGH/LOW

#ifdef SECRETS_EXAMPLE
  #error "secrets.h contiene ancora le chiavi di esempio: generane di nuove e rimuovi SECRETS_EXAMPLE"
#endif

// Payload in chiaro — DEVE essere identico al trasmettitore.
struct SensorPayload {
    uint8_t  nodeId;
    uint16_t batteria_mv;        // tensione cella in mV (MAX17048), 0 = gauge assente
    uint8_t  batteria_soc;       // 0-100 % (MAX17048)
    int16_t  batteria_crate;     // decimi di %/h, +carica / -scarica (MAX17048)
    uint32_t timestamp_ms;
} __attribute__((packed));
static_assert(sizeof(SensorPayload) == 10, "SensorPayload deve essere 10 byte (uguale al TX)");

// Struttura dati ESP-NOW — DEVE essere identica nel CYD
struct ESPNowData {
    uint16_t batteria_mv;
    uint8_t  batteria_soc;
    int16_t  batteria_crate;     // decimi di %/h
    uint8_t  nodeId;
    int8_t   rssi;
    uint32_t packetCount;
    uint8_t  errorRate;
} __attribute__((packed));
static_assert(sizeof(ESPNowData) == 12, "ESPNowData deve essere 12 byte (uguale al CYD)");

struct RxStats {
    uint32_t ok = 0, errori = 0, saltati = 0;
    int      last_rssi  = 0;
    uint32_t last_rx_ms = 0;
    uint32_t last_nonce = 0;     // protezione replay: il nonce deve crescere
    bool     have_nonce = false;
};
static RxStats stats;

// Formatta un valore in decimi con segno: -5 → "-0.5", 12 → "+1.2"
void fmtTenths(char *out, size_t n, int16_t v) {
    int a = v < 0 ? -(int)v : v;
    snprintf(out, n, "%c%d.%d", v < 0 ? '-' : '+', a / 10, a % 10);
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    ESP-NOW → CYD                                         ║
// ║  Inserisci la MAC del CYD (stampata sul suo monitor seriale al boot).    ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#include <esp_now.h>
#include <WiFi.h>

// MAC address del CYD — leggila dal monitor seriale del CYD al primo avvio
static const uint8_t CYD_MAC[6] = { 0x88, 0x13, 0xBF, 0x24, 0xB4, 0x14 };

static bool espnowReady = false;

void espnow_send_cb(const wifi_tx_info_t *info, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) Serial.println("[ESP-NOW] Invio OK");
    else Serial.println("[ESP-NOW] Invio FALLITO");
}

void initEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);
    Serial.print("[ESP-NOW] MAC: "); Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERRORE] ESP-NOW init fallito");
        return;
    }
    esp_now_register_send_cb(espnow_send_cb);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, CYD_MAC, 6);
    peer.channel = 0;  // 0 = usa canale corrente
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("[ERRORE] ESP-NOW add peer fallito");
        return;
    }
    espnowReady = true;
    Serial.println("[OK] ESP-NOW pronto");
}

void sendToDisplay(const SensorPayload &p, int rssi) {
    if (!espnowReady) return;
    ESPNowData d;
    d.batteria_mv    = p.batteria_mv;
    d.batteria_soc   = p.batteria_soc;
    d.batteria_crate = p.batteria_crate;
    d.nodeId         = p.nodeId;
    d.rssi           = (int8_t)constrain(rssi, -128, 127);
    d.packetCount    = stats.ok;
    uint32_t tot     = stats.ok + stats.errori;
    d.errorRate      = tot > 0 ? (uint8_t)((float)stats.errori / tot * 100.0f) : 0;
    esp_err_t result = esp_now_send(CYD_MAC, (uint8_t*)&d, sizeof(ESPNowData));
    if (result != ESP_OK) { Serial.print("[ESP-NOW] Send error: "); Serial.println(result); }
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                      PIN — ESP32-S3                                      ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#define PIN_M0          4
#define PIN_M1          5
#define PIN_AUX         6
#define PIN_RX2         18
#define PIN_TX2         17

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    PARAMETRI MODULO LORA                                 ║
// ║  Devono essere identici al trasmettitore per comunicare.                 ║
// ╚═══════════════════════════════════════════════════════════════════════════╝

// ── Indirizzo di questo nodo (0x0000–0xFFFF) ──────────────────────────────────
#define LORA_ADDR_HIGH      0x00
#define LORA_ADDR_LOW       0x02    // indirizzo RX

// ── Canale (addr 04H) — 0 fino a 80 ──────────────────────────────────────────
//    Frequenza effettiva = 850.125 + CHANNEL MHz
//    18 = 868.125 MHz (sotto-banda UE 868.0-868.6 MHz) — vedi note nel TX
#define LORA_CHANNEL        18

// ── UART baud rate (addr 02H bit[7:5]) ───────────────────────────────────────
//    DEVONO corrispondere tra loro (verificato a compile time)
//    0x00=1200  0x01=2400  0x02=4800  0x03=9600 (default)
//    0x04=19200  0x05=38400  0x06=57600  0x07=115200
//    Nota: in config mode l'E220 usa sempre 9600 8N1, indipendentemente da qui.
#define LORA_UART_BAUD      9600
#define LORA_UART_BPS       0x03

// ── UART parità (addr 02H bit[4:3]) ──────────────────────────────────────────
//    0x00=8N1 (default)  0x01=8O1  0x02=8E1
#define LORA_UART_PARITY    0x00

// ── Air data rate (addr 02H bit[2:0]) ────────────────────────────────────────
//    0x00=2.4k (default)  0x01=2.4k  0x02=2.4k  0x03=4.8k
//    0x04=9.6k  0x05=19.2k  0x06=38.4k  0x07=62.5k
#define LORA_AIR_DATA_RATE  0x02

// ── Sub-packet size (addr 03H bit[7:6]) ──────────────────────────────────────
//    0x00=200B (default)  0x01=128B  0x02=64B  0x03=32B
#define LORA_SUBPACKET_SIZE 0x00

// ── RSSI ambient noise (addr 03H bit[5]) ─────────────────────────────────────
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_RSSI_NOISE     0x00

// ── Potenza TX (addr 03H bit[1:0]) ───────────────────────────────────────────
//    0x00=22dBm (default)  0x01=17dBm  0x02=13dBm  0x03=10dBm
#define LORA_TX_POWER       0x02

// ── RSSI byte in coda al payload ricevuto (addr 05H bit[7]) ──────────────────
//    Se abilitato: RX vede [frame][1 byte RSSI]
//    PACKET_SIZE viene aggiornato automaticamente.
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_RSSI_BYTE      0x01

// ── Modalità trasmissione (addr 05H bit[6]) ───────────────────────────────────
//    0x00=trasparente (default)  0x01=fixed
#define LORA_TX_MODE        0x01    // fixed mode

// ── LBT Listen Before Talk (addr 05H bit[4]) ─────────────────────────────────
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_LBT            0x00

// ── WOR cycle (addr 05H bit[2:0]) ────────────────────────────────────────────
//    0x00=500ms (default)  0x01=1s  0x02=1.5s  ...  0x07=4s
#define LORA_WOR_CYCLE      0x00

// ── Chiave cifratura hardware (addr 06H-07H) ─────────────────────────────────
//    LORA_CRYPT_HIGH / LORA_CRYPT_LOW sono definiti in secrets.h

// ── Timing ────────────────────────────────────────────────────────────────────
#define AUX_TIMEOUT_MS      5000
#define RX_PACKET_WAIT_MS   300
#define STATS_INTERVAL_MS   30000

// ── Build registri ────────────────────────────────────────────────────────────
#define BUILD_REG0  (((LORA_UART_BPS       & 0x07) << 5) | \
                     ((LORA_UART_PARITY    & 0x03) << 3) | \
                      (LORA_AIR_DATA_RATE  & 0x07))
#define BUILD_REG1  (((LORA_SUBPACKET_SIZE & 0x03) << 6) | \
                     ((LORA_RSSI_NOISE     & 0x01) << 5) | \
                      (LORA_TX_POWER       & 0x03))
#define BUILD_REG3  (((LORA_RSSI_BYTE  & 0x01) << 7) | \
                     ((LORA_TX_MODE    & 0x01) << 6) | \
                     ((LORA_LBT        & 0x01) << 4) | \
                      (LORA_WOR_CYCLE  & 0x07))

// Configurazione seriale coerente con LORA_UART_PARITY (modo normale)
#if   LORA_UART_PARITY == 0x01
  #define LORA_SERIAL_CFG   SERIAL_8O1
#elif LORA_UART_PARITY == 0x02
  #define LORA_SERIAL_CFG   SERIAL_8E1
#else
  #define LORA_SERIAL_CFG   SERIAL_8N1
#endif

// In config mode (M0=M1=HIGH) l'E220 comunica sempre a 9600 8N1
#define E220_CONFIG_BAUD    9600

static constexpr uint32_t E220_BAUD_TABLE[8] =
    { 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200 };
static_assert(E220_BAUD_TABLE[LORA_UART_BPS & 0x07] == LORA_UART_BAUD,
              "LORA_UART_BAUD e LORA_UART_BPS non corrispondono");


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║            DECIFRATURA AES-128 CTR + VERIFICA HMAC-SHA256                ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
void aesCtr(uint8_t* data, size_t len, uint32_t nonce) {
    mbedtls_aes_context ctx;
    mbedtls_aes_init(&ctx);
    mbedtls_aes_setkey_enc(&ctx, AES_KEY, 128);
    uint8_t nonceBlock[16] = {0};
    memcpy(nonceBlock, &nonce, 4);
    uint8_t streamBlock[16] = {0};
    size_t ncOff = 0;
    mbedtls_aes_crypt_ctr(&ctx, len, &ncOff, nonceBlock, streamBlock, data, data);
    mbedtls_aes_free(&ctx);
}

// MAC = primi MAC_SIZE byte di HMAC-SHA256(MAC_KEY, nonce || ciphertext)
#define MAC_SIZE        4
void computeMac(const uint8_t *data, size_t len, uint8_t *out) {
    uint8_t full[32];
    mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                    MAC_KEY, sizeof(MAC_KEY), data, len, full);
    memcpy(out, full, MAC_SIZE);
}

// Confronto a tempo costante (non rivela quanti byte coincidono)
bool macEqual(const uint8_t *a, const uint8_t *b) {
    uint8_t diff = 0;
    for (int i = 0; i < MAC_SIZE; i++) diff |= a[i] ^ b[i];
    return diff == 0;
}

// Pacchetto ricevuto (header fixed mode già consumato dal modulo):
//   [nonce 4B][payload cifrato 10B][MAC 4B][RSSI 1B se abilitato] = 19 byte
#define NONCE_SIZE      4
#define PAYLOAD_SIZE    sizeof(SensorPayload)
#define FRAME_SIZE      (NONCE_SIZE + PAYLOAD_SIZE + MAC_SIZE)
#define PACKET_SIZE     (FRAME_SIZE + LORA_RSSI_BYTE)

bool configureModule();
bool readRegisters(uint8_t reg[8]);
void exitConfigMode();
bool waitAux(uint32_t timeoutMs = AUX_TIMEOUT_MS);
void uartFlushRx();
void printPayload(const SensorPayload &p, int rssi);
void printStats();

// =============================================================================
void setup() {
    Serial.begin(115200);
    // Con "USB CDC On Boot" attivo, !Serial resta vero finché un PC non apre
    // la porta: senza timeout l'RX alimentato da solo non partirebbe mai.
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 2000) delay(10);
    Serial.println("\n=== E220 Ricevitore ===");
    Serial.printf("Payload: %d byte  Pacchetto: %d byte  |  CHAN=%d (%.3fMHz)\n",
                  (int)PAYLOAD_SIZE, (int)PACKET_SIZE, LORA_CHANNEL, 850.125f + LORA_CHANNEL);
    Serial.printf("REG0=0x%02X  REG1=0x%02X  REG3=0x%02X  mode=%s\n",
                  BUILD_REG0, BUILD_REG1, BUILD_REG3,
                  LORA_TX_MODE ? "FIXED" : "TRANSPARENT");
    Serial.printf("Indirizzo nodo: %02X%02X\n", LORA_ADDR_HIGH, LORA_ADDR_LOW);

    pinMode(PIN_M0, OUTPUT); pinMode(PIN_M1, OUTPUT); pinMode(PIN_AUX, INPUT);
    digitalWrite(PIN_M0, LOW); digitalWrite(PIN_M1, LOW);

    Serial2.begin(LORA_UART_BAUD, LORA_SERIAL_CFG, PIN_RX2, PIN_TX2);
    delay(500);

    if (!waitAux(3000)) {
        Serial.println("[ERRORE] AUX non HIGH — riavvio tra 5 s");
        delay(5000);
        ESP.restart();
    }
    Serial.println("[OK] Modulo pronto");
    initEspNow();

    if (!configureModule())
        Serial.println("[WARN] Configurazione fallita — uso parametri attuali");

    Serial.println("[OK] In ascolto...\n");
}

// =============================================================================
void loop() {
    static uint32_t lastStats = 0;
    if (millis() - lastStats >= STATS_INTERVAL_MS) {
        lastStats = millis(); printStats();
    }

    if (Serial2.available() <= 0) return;

    uint32_t ws = millis();
    while (Serial2.available() < (int)PACKET_SIZE && millis() - ws < RX_PACKET_WAIT_MS) delay(1);

    int avail = Serial2.available();

    // Scarta eccesso — tieni solo l'ultimo pacchetto
    while (avail >= (int)(PACKET_SIZE * 2)) {
        uint8_t d[PACKET_SIZE]; Serial2.readBytes(d, PACKET_SIZE);
        stats.saltati++; avail = Serial2.available();
    }

    if (avail < (int)PACKET_SIZE) {
        Serial.printf("[WARN] %d byte (attesi %d)\n", avail, (int)PACKET_SIZE);
        uartFlushRx();
        stats.errori++; return;
    }

    uint8_t frame[FRAME_SIZE];
    int n = Serial2.readBytes(frame, FRAME_SIZE);

    int rssi = 0;
    if (LORA_RSSI_BYTE && Serial2.available() >= 1) {
        uint8_t r = Serial2.read();
        rssi = -(int)(256 - r);
    }
    uartFlushRx();   // eventuali byte in più: scartati per risincronizzarsi

    if (n != (int)FRAME_SIZE) {
        Serial.printf("[ERRORE] Letti %d/%d byte\n", n, (int)FRAME_SIZE);
        stats.errori++; return;
    }

    // 1) Autenticità: il MAC copre nonce + ciphertext. Un frame disallineato,
    //    corrotto o falsificato viene scartato qui, prima di toccare lo stato.
    uint8_t mac[MAC_SIZE];
    computeMac(frame, NONCE_SIZE + PAYLOAD_SIZE, mac);
    if (!macEqual(mac, frame + NONCE_SIZE + PAYLOAD_SIZE)) {
        Serial.println("[ERRORE] MAC non valido — pacchetto scartato");
        stats.errori++; return;
    }

    // 2) Replay: il nonce del TX cresce sempre (anche tra reboot, è in NVS)
    uint32_t nonce;
    memcpy(&nonce, frame, NONCE_SIZE);
    if (stats.have_nonce && nonce <= stats.last_nonce) {
        Serial.printf("[ERRORE] Nonce %lu non crescente (ultimo %lu) — replay scartato\n",
                      (unsigned long)nonce, (unsigned long)stats.last_nonce);
        stats.errori++; return;
    }
    stats.last_nonce = nonce;
    stats.have_nonce = true;

    // 3) Decifra e controlla che i valori siano plausibili
    aesCtr(frame + NONCE_SIZE, PAYLOAD_SIZE, nonce);
    SensorPayload payload;
    memcpy(&payload, frame + NONCE_SIZE, PAYLOAD_SIZE);

    bool valido = payload.nodeId > 0
               && payload.batteria_mv < 5000     // 0 = gauge assente sul TX
               && payload.batteria_soc <= 100;
    if (!valido) {
        Serial.printf("[ERRORE] Dati fuori range (node=%u mv=%u soc=%u) — non inoltrati\n",
                      payload.nodeId, payload.batteria_mv, payload.batteria_soc);
        stats.errori++; return;
    }

    stats.ok++;
    stats.last_rssi  = rssi;
    stats.last_rx_ms = millis();

    printPayload(payload, rssi);
    sendToDisplay(payload, rssi);
}

// =============================================================================
//  Legge i registri 00H..07H (risposta: C1 00 08 + 8 byte). Richiede config mode.
// =============================================================================
bool readRegisters(uint8_t reg[8]) {
    uartFlushRx();
    Serial2.write(0xC1); Serial2.write(0x00); Serial2.write(0x08); Serial2.flush();
    uint32_t t = millis();
    while (Serial2.available() < 11 && millis() - t < 3000) delay(1);
    delay(100);

    if (Serial2.available() < 11) {
        Serial.printf("[ERRORE] Lettura: %d byte (attesi 11)\n", Serial2.available());
        uartFlushRx();
        return false;
    }
    uint8_t resp[11]; Serial2.readBytes(resp, 11);
    if (resp[0] != 0xC1 || resp[1] != 0x00 || resp[2] != 0x08) {
        Serial.printf("[ERRORE] Header: %02X %02X %02X\n", resp[0], resp[1], resp[2]);
        uartFlushRx();
        return false;
    }
    memcpy(reg, &resp[3], 8);
    return true;
}

// =============================================================================
//  Scrive la configurazione in flash (C0) SOLO se diversa da quella attuale.
//  CRYPT (06H-07H) non si può rileggere: l'ultimo valore scritto è salvato
//  nella NVS dell'ESP32 e confrontato con quello di secrets.h.
// =============================================================================
bool configureModule() {
    Serial.println("--- Configurazione E220 ---");

    // Config mode: M0=HIGH, M1=HIGH (UART fissa a 9600 8N1)
    digitalWrite(PIN_M0, HIGH); digitalWrite(PIN_M1, HIGH);
    delay(1000); waitAux(3000); delay(300);

    Serial2.end(); delay(100);
    Serial2.begin(E220_CONFIG_BAUD, SERIAL_8N1, PIN_RX2, PIN_TX2);
    delay(200);

    uint8_t cur[8];
    if (!readRegisters(cur)) { exitConfigMode(); return false; }
    Serial.printf("[OK] Letto — ADDR=%02X%02X  REG0=%02X  REG1=%02X  CHAN=%d  REG3=%02X\n",
                  cur[0], cur[1], cur[2], cur[3], cur[4], cur[5]);

    const uint8_t want[8] = {
        LORA_ADDR_HIGH, LORA_ADDR_LOW, BUILD_REG0, BUILD_REG1,
        LORA_CHANNEL,   BUILD_REG3,    LORA_CRYPT_HIGH, LORA_CRYPT_LOW
    };
    const uint16_t wantCrypt = ((uint16_t)LORA_CRYPT_HIGH << 8) | LORA_CRYPT_LOW;

    Preferences prefs; prefs.begin("lora", false);
    bool cryptOk = prefs.isKey("crypt") && prefs.getUShort("crypt", 0) == wantCrypt;

    if (memcmp(cur, want, 6) == 0 && cryptOk) {
        Serial.println("[OK] Registri già corretti — nessuna scrittura in flash");
        prefs.end();
        exitConfigMode();
        return true;
    }

    uartFlushRx();
    Serial2.write(0xC0); Serial2.write(0x00); Serial2.write(0x08);
    Serial2.write(want, 8); Serial2.flush();
    uint32_t t = millis();
    while (Serial2.available() < 11 && millis() - t < 3000) delay(1);
    delay(100);
    uartFlushRx();

    // Verifica (00H-05H, REG1 incluso)
    uint8_t v[8] = {0};
    bool ok = readRegisters(v) && memcmp(v, want, 6) == 0;

    if (ok) {
        prefs.putUShort("crypt", wantCrypt);
        Serial.printf("[OK] Scritto — ADDR=%02X%02X  REG0=%02X  REG1=%02X  CHAN=%d (%.3fMHz)  REG3=%02X\n",
                      v[0], v[1], v[2], v[3], v[4], 850.125f + v[4], v[5]);
    } else {
        Serial.println("[ERRORE] Verifica fallita:");
        Serial.printf("  Atteso   ADDR=%02X%02X REG0=%02X REG1=%02X CHAN=%d REG3=%02X\n",
                      want[0], want[1], want[2], want[3], want[4], want[5]);
        Serial.printf("  Ricevuto ADDR=%02X%02X REG0=%02X REG1=%02X CHAN=%d REG3=%02X\n",
                      v[0], v[1], v[2], v[3], v[4], v[5]);
    }

    prefs.end();
    exitConfigMode();
    return ok;
}

// =============================================================================
void exitConfigMode() {
    digitalWrite(PIN_M0, LOW); digitalWrite(PIN_M1, LOW); delay(200);
    Serial2.end(); delay(100);
    Serial2.begin(LORA_UART_BAUD, LORA_SERIAL_CFG, PIN_RX2, PIN_TX2);
    delay(200); waitAux(2000);
}

bool waitAux(uint32_t timeoutMs) {
    uint32_t start = millis();
    while (digitalRead(PIN_AUX) == LOW) {
        if (millis() - start > timeoutMs) return false;
        delay(5);
    }
    return true;
}

void uartFlushRx() { delay(10); while (Serial2.available()) Serial2.read(); }

void printPayload(const SensorPayload &p, int rssi) {
    char t[12];
    fmtTenths(t, sizeof(t), p.batteria_crate);
    Serial.printf("[RX #%lu] Node=%d | Batt=%umV (%u%%, %s%%/h) | t=%lums",
                  (unsigned long)stats.ok, p.nodeId, p.batteria_mv, p.batteria_soc,
                  t, (unsigned long)p.timestamp_ms);
    if (LORA_RSSI_BYTE) Serial.printf(" | RSSI=%ddBm", rssi);
    Serial.println();
}

void printStats() {
    uint32_t tot = stats.ok + stats.errori;
    Serial.println("────────── STATISTICHE ──────────");
    Serial.printf("  OK: %lu  Errori: %lu (%.1f%%)  Saltati: %lu\n",
                  (unsigned long)stats.ok, (unsigned long)stats.errori,
                  tot > 0 ? (float)stats.errori / tot * 100.0f : 0.0f,
                  (unsigned long)stats.saltati);
    if (LORA_RSSI_BYTE) Serial.printf("  Ultimo RSSI: %d dBm\n", stats.last_rssi);
    Serial.printf("  Silenzio: %lus\n",
                  (unsigned long)(stats.last_rx_ms > 0 ? (millis() - stats.last_rx_ms) / 1000 : 0));
    Serial.println("─────────────────────────────────\n");
}
