// =============================================================================
//  E220_Transmitter.ino  —  ESP32 classico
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
//    ESP32 GPIO17 TX2 → E220 RXD (pin 3)
//    ESP32 GPIO16 RX2 → E220 TXD (pin 4)
//    ESP32 GPIO4      → E220 M0  (pin 1)
//    ESP32 GPIO5      → E220 M1  (pin 2)
//    ESP32 GPIO2      → E220 AUX (pin 5)
//    ESP32 3.3V       → E220 VCC (pin 6)
//    ESP32 GND        → E220 GND (pin 7)
//
//  Richiede secrets.h nella cartella dello sketch (vedi secrets.example.h).
// =============================================================================

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                          PIN                                             ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#define PIN_M0          4
#define PIN_M1          5
#define PIN_AUX         2   // ATTENZIONE: GPIO2 è un pin di strapping. Se AUX è
                            // HIGH durante il flash l'upload può fallire. In un
                            // PCB definitivo spostare AUX (es. GPIO 18/19/23).
#define PIN_RX2         16
#define PIN_TX2         17

// I2C per MAX17048 (fuel gauge batteria)
#define PIN_SDA         21
#define PIN_SCL         22

// UART1 + RS485 verso fototrappola (MAX485-class, DE+RE# legati)
#define PIN_RS485_RX    27
#define PIN_RS485_TX    26
#define PIN_RS485_DE    25
#define RS485_BAUD      9600

// OLED 128x64 SSD1306 — diagnostica locale (stesso bus I2C del MAX17048)
#define OLED_W          128
#define OLED_H          64
#define OLED_ADDR       0x3C

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    PARAMETRI MODULO LORA                                 ║
// ║  Modificare solo questi valori. TX e RX devono condividere               ║
// ║  CHANNEL, AIR_DATA_RATE, UART_BAUD, TX_MODE e secrets.h.                 ║
// ╚═══════════════════════════════════════════════════════════════════════════╝

// ── Indirizzo di questo nodo (0x0000–0xFFFF) ──────────────────────────────────
//    0xFFFF = indirizzo broadcast/monitor
#define LORA_ADDR_HIGH      0x00
#define LORA_ADDR_LOW       0x01

// ── Indirizzo destinazione (nodo ricevitore) ──────────────────────────────────
#define DEST_ADDR_HIGH      0x00
#define DEST_ADDR_LOW       0x02

// ── Canale (addr 04H) — 0 fino a 80 ──────────────────────────────────────────
//    Frequenza effettiva = 850.125 + CHANNEL MHz
//    Es: 18=868.125  23=873.125 (factory default)  80=930.125
//    NORMATIVA UE: 873.125 MHz è fuori dalla banda SRD 863-870 MHz.
//    868.125 MHz cade nella sotto-banda 868.0-868.6 MHz (max 25 mW ERP,
//    duty cycle ≤ 1%). Verificare che la banda occupata dall'air rate scelto
//    rientri nella sotto-banda e la normativa nazionale vigente.
#define LORA_CHANNEL        18

// ── UART baud rate (addr 02H bit[7:5]) ───────────────────────────────────────
//    LORA_UART_BAUD = valore reale per Serial2.begin()
//    LORA_UART_BPS  = codice registro — DEVONO corrispondere (verificato a compile time)
//    0x00=1200  0x01=2400  0x02=4800  0x03=9600 (default)
//    0x04=19200  0x05=38400  0x06=57600  0x07=115200
//    Nota: in config mode l'E220 usa sempre 9600 8N1, indipendentemente da qui.
#define LORA_UART_BAUD      9600
#define LORA_UART_BPS       0x03

// ── UART parità (addr 02H bit[4:3]) ──────────────────────────────────────────
//    0x00=8N1 (default)  0x01=8O1  0x02=8E1
#define LORA_UART_PARITY    0x00

// ── Air data rate (addr 02H bit[2:0]) ────────────────────────────────────────
//    Più basso = più portata. Identico su TX e RX.
//    0x00=2.4k (default)  0x01=2.4k  0x02=2.4k  0x03=4.8k
//    0x04=9.6k  0x05=19.2k  0x06=38.4k  0x07=62.5k
#define LORA_AIR_DATA_RATE  0x02    // 2.4 kbps

// ── Sub-packet size (addr 03H bit[7:6]) ──────────────────────────────────────
//    0x00=200B (default)  0x01=128B  0x02=64B  0x03=32B
#define LORA_SUBPACKET_SIZE 0x00

// ── RSSI ambient noise (addr 03H bit[5]) ─────────────────────────────────────
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_RSSI_NOISE     0x00

// ── Potenza TX (addr 03H bit[1:0]) ───────────────────────────────────────────
//    0x00=22dBm (default)  0x01=17dBm  0x02=13dBm  0x03=10dBm
//    13 dBm (20 mW) rientra nel limite UE di 25 mW ERP con antenna ~2 dBi.
#define LORA_TX_POWER       0x02

// ── RSSI byte in coda al payload ricevuto (addr 05H bit[7]) ──────────────────
//    Se abilitato: RX vede [payload][1 byte RSSI]
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_RSSI_BYTE      0x01

// ── Modalità trasmissione (addr 05H bit[6]) ───────────────────────────────────
//    0x00=trasparente (default)  0x01=fixed
//    Fixed: TX antepone [DEST_H][DEST_L][CHAN] — il modulo instrada per addr
#define LORA_TX_MODE        0x01    // fixed mode

// ── LBT Listen Before Talk (addr 05H bit[4]) ─────────────────────────────────
//    0x00=disabilitato (default)  0x01=abilitato
#define LORA_LBT            0x00

// ── WOR cycle (addr 05H bit[2:0]) ────────────────────────────────────────────
//    0x00=500ms (default)  0x01=1s  0x02=1.5s  0x03=2s  ...  0x07=4s
#define LORA_WOR_CYCLE      0x00

// ── Chiave cifratura hardware (addr 06H-07H) ─────────────────────────────────
//    LORA_CRYPT_HIGH / LORA_CRYPT_LOW sono definiti in secrets.h

// ── Timing ────────────────────────────────────────────────────────────────────
//    Duty cycle UE ≤ 1%: con airtime dell'ordine di 100-200 ms a 2.4 kbps
//    servono almeno 10-20 s tra un pacchetto e l'altro. 30 s lascia margine.
//    Il CYD considera il link perso dopo LINK_TIMEOUT_MS (≥ 3× questo valore).
#define TX_INTERVAL_MS      30000
#define AUX_TIMEOUT_MS      5000

// =============================================================================
//  Costruzione byte registri dai #define
//  REG0 (addr 02H): UART_BPS[7:5] | PARITY[4:3] | AIR_RATE[2:0]
//  REG1 (addr 03H): SUBPACKET[7:6] | RSSI_NOISE[5] | rsvd[4:2] | TX_PWR[1:0]
//  REG3 (addr 05H): RSSI_BYTE[7] | TX_MODE[6] | rsvd[5] | LBT[4] | rsvd[3] | WOR[2:0]
// =============================================================================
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
// ║                    CHIAVI E STRUTTURE DATI                               ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#include <Preferences.h>
#include "mbedtls/aes.h"
#include "mbedtls/md.h"
#include "secrets.h"        // AES_KEY, MAC_KEY, LORA_CRYPT_HIGH/LOW

#ifdef SECRETS_EXAMPLE
  #error "secrets.h contiene ancora le chiavi di esempio: generane di nuove e rimuovi SECRETS_EXAMPLE"
#endif

// Payload in chiaro — __attribute__((packed)) = nessun padding.
// DEVE essere identica nel ricevitore.
struct SensorPayload {
    uint8_t  nodeId;
    uint16_t batteria_mv;        // tensione cella in mV (MAX17048), 0 = gauge assente
    uint8_t  batteria_soc;       // 0-100 % (MAX17048)
    int16_t  batteria_crate;     // decimi di %/h, +carica / -scarica (MAX17048)
    uint32_t timestamp_ms;
} __attribute__((packed));
static_assert(sizeof(SensorPayload) == 10, "SensorPayload deve essere 10 byte (uguale all'RX)");

// Frame inviato al modulo (dopo l'header fixed mode):
//   [nonce 4B in chiaro][payload cifrato AES-CTR 10B][MAC 4B] = 18 byte
#define NONCE_SIZE      4
#define MAC_SIZE        4
#define PAYLOAD_SIZE    sizeof(SensorPayload)
#define FRAME_SIZE      (NONCE_SIZE + PAYLOAD_SIZE + MAC_SIZE)

// Formatta un valore in decimi con segno: -5 → "-0.5", 12 → "+1.2"
void fmtTenths(char *out, size_t n, int16_t v) {
    int a = v < 0 ? -(int)v : v;
    snprintf(out, n, "%c%d.%d", v < 0 ? '-' : '+', a / 10, a % 10);
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║            CIFRATURA AES-128 CTR + AUTENTICAZIONE HMAC-SHA256            ║
// ║  Secondo livello sul payload, combinato con il CRYPT hardware del modulo.║
// ╚═══════════════════════════════════════════════════════════════════════════╝

// Cifra/decifra in-place con AES-128 CTR.
// nonce: DEVE essere unico per ogni pacchetto con la stessa chiave.
// CTR mode: encrypt == decrypt, nessun padding necessario.
void aesCtr(uint8_t* data, size_t len, uint32_t nonce) {
    mbedtls_aes_context ctx;
    mbedtls_aes_init(&ctx);
    mbedtls_aes_setkey_enc(&ctx, AES_KEY, 128);

    uint8_t nonceBlock[16] = {0};
    memcpy(nonceBlock, &nonce, 4);  // nonce nei primi 4 byte

    uint8_t streamBlock[16] = {0};
    size_t ncOff = 0;
    mbedtls_aes_crypt_ctr(&ctx, len, &ncOff, nonceBlock, streamBlock, data, data);
    mbedtls_aes_free(&ctx);
}

// MAC = primi MAC_SIZE byte di HMAC-SHA256(MAC_KEY, nonce || ciphertext)
void computeMac(const uint8_t *data, size_t len, uint8_t *out) {
    uint8_t full[32];
    mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                    MAC_KEY, sizeof(MAC_KEY), data, len, full);
    memcpy(out, full, MAC_SIZE);
}

// ── Nonce monotono persistente ────────────────────────────────────────────────
// Il nonce non si ripete mai, nemmeno dopo un reboot: al boot si riserva un
// blocco di NONCE_BLOCK valori salvando in NVS il limite superiore. I valori
// del blocco precedente non usati vengono saltati. Scrittura NVS solo una volta
// ogni NONCE_BLOCK pacchetti (con 30 s ≈ ogni 8 ore) → usura trascurabile.
#define NONCE_BLOCK     1000
static uint32_t txNonce    = 0;
static uint32_t nonceLimit = 0;

void reserveNonceBlock() {
    nonceLimit = txNonce + NONCE_BLOCK;
    Preferences p; p.begin("lora", false);
    if (p.putUInt("nonce", nonceLimit) == 0)
        Serial.println("[WARN] Salvataggio nonce in NVS fallito");
    p.end();
}

void nonceInit() {
    Preferences p; p.begin("lora", false);   // RW: crea il namespace al primo boot
    txNonce = p.getUInt("nonce", 0);
    p.end();
    reserveNonceBlock();
    Serial.printf("[OK] Nonce di partenza: %lu\n", (unsigned long)txNonce);
}

uint32_t nonceNext() {
    if (txNonce >= nonceLimit) reserveNonceBlock();
    return txNonce++;
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    FUEL GAUGE MAX17048                                   ║
// ║  Misura tensione, SOC% e tasso carica/scarica della batteria             ║
// ║  che alimenta TX + fototrappola. I2C 0x36.                               ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#include <Wire.h>
#include "Adafruit_MAX1704X.h"

static Adafruit_MAX17048 maxlipo;
static bool maxReady = false;

// Disabilita hibernate scrivendo HIBRT=0x0000.
// HibThr=0 → chip non entra mai in hibernate (CRATE non può essere
// < 0%/hr in valore assoluto). Resta in active mode (sample 250ms).
void maxDisableHibernate() {
    Wire.beginTransmission(0x36);
    Wire.write(0x0A);          // HIBRT
    Wire.write(0x00); Wire.write(0x00);
    Wire.endTransmission();
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    OLED 0.96" 128x64 — STATO LOCALE                      ║
// ║  SSD1306 sullo stesso bus I2C del MAX17048.                              ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire);
static bool oledReady = false;

void oled_init() {
    if (oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        oledReady = true;
        oled.clearDisplay();
        oled.setTextColor(SSD1306_WHITE);
        oled.setTextSize(1);
        oled.setCursor(0, 0);
        oled.println("LoRa TX");
        oled.println("avvio...");
        oled.display();
    }
}

void oled_render(const SensorPayload &p, uint32_t ok, uint32_t err) {
    if (!oledReady) return;
    char buf[24], t[12];
    oled.clearDisplay();

    snprintf(buf, sizeof(buf), "LoRa TX   N:%u", p.nodeId);
    oled.setCursor(0, 0);  oled.print(buf);
    oled.drawFastHLine(0, 10, OLED_W, SSD1306_WHITE);

    if (!maxReady) {
        oled.setCursor(0, 14); oled.print("Batt N/D");
        oled.setCursor(0, 24); oled.print("(MAX17048 assente)");
    } else {
        snprintf(buf, sizeof(buf), "Batt %u.%03u V",
                 p.batteria_mv / 1000, p.batteria_mv % 1000);
        oled.setCursor(0, 14); oled.print(buf);

        snprintf(buf, sizeof(buf), "SOC  %u %%", p.batteria_soc);
        oled.setCursor(0, 24); oled.print(buf);

        fmtTenths(t, sizeof(t), p.batteria_crate);
        snprintf(buf, sizeof(buf), "Rate %s %%/h", t);
        oled.setCursor(0, 34); oled.print(buf);
    }

    oled.drawFastHLine(0, 44, OLED_W, SSD1306_WHITE);

    snprintf(buf, sizeof(buf), "TX:%lu Er:%lu",
             (unsigned long)ok, (unsigned long)err);
    oled.setCursor(0, 48); oled.print(buf);

    uint32_t s = millis() / 1000;
    snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
             (unsigned long)(s / 3600), (unsigned long)((s % 3600) / 60),
             (unsigned long)(s % 60));
    oled.setCursor(74, 56); oled.print(buf);

    oled.display();
}


// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                    RS485 (UART1) → FOTOTRAPPOLA                          ║
// ║  Half-duplex con controllo DE/RE manuale. Solo trasporto: il framing     ║
// ║  (start byte, CRC, protocollo) si aggiunge quando definito.              ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
static HardwareSerial &RS485 = Serial1;

void rs485_init() {
    pinMode(PIN_RS485_DE, OUTPUT);
    digitalWrite(PIN_RS485_DE, LOW);   // default in ricezione
    RS485.begin(RS485_BAUD, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
}

void rs485_send(const uint8_t *data, size_t len) {
    digitalWrite(PIN_RS485_DE, HIGH);  // abilita driver TX
    delayMicroseconds(50);             // settle linea
    RS485.write(data, len);
    RS485.flush();                     // attende fine shift-out ultimo bit
    delayMicroseconds(50);
    digitalWrite(PIN_RS485_DE, LOW);   // ritorno in RX
}


// =============================================================================
static uint32_t      txCount     = 0;
static uint32_t      txErrors    = 0;
static SensorPayload lastPayload = {};

bool configureModule();
bool readRegisters(uint8_t reg[8]);
void exitConfigMode();
bool waitAux(uint32_t timeoutMs = AUX_TIMEOUT_MS);
bool sendPayload(const SensorPayload &p);
void transmitCycle();
void printPayload(const SensorPayload &p);
void uartFlushRx();

// =============================================================================
void setup() {
    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 2000) delay(10);   // non bloccare senza PC
    Serial.println("\n=== E220 Trasmettitore ===");
    Serial.printf("Payload: %d byte  Frame: %d byte  |  CHAN=%d (%.3fMHz)\n",
                  (int)PAYLOAD_SIZE, (int)FRAME_SIZE, LORA_CHANNEL, 850.125f + LORA_CHANNEL);
    Serial.printf("REG0=0x%02X  REG1=0x%02X  REG3=0x%02X\n",
                  BUILD_REG0, BUILD_REG1, BUILD_REG3);
    Serial.printf("Nodo src=%02X%02X  dest=%02X%02X  mode=%s\n",
                  LORA_ADDR_HIGH, LORA_ADDR_LOW, DEST_ADDR_HIGH, DEST_ADDR_LOW,
                  LORA_TX_MODE ? "FIXED" : "TRANSPARENT");

    nonceInit();

    pinMode(PIN_M0, OUTPUT); pinMode(PIN_M1, OUTPUT); pinMode(PIN_AUX, INPUT);
    digitalWrite(PIN_M0, LOW); digitalWrite(PIN_M1, LOW);

    Wire.begin(PIN_SDA, PIN_SCL);
    delay(100);

    if (maxlipo.begin(&Wire)) {
        maxReady = true;
        maxDisableHibernate();
        Serial.printf("[OK] MAX17048 V=%.3fV SOC=%.1f%%\n",
                      maxlipo.cellVoltage(), maxlipo.cellPercent());
    } else {
        Serial.println("[WARN] MAX17048 non trovato (I2C 0x36)");
    }

    oled_init();
    Serial.println(oledReady ? "[OK] OLED SSD1306"
                             : "[WARN] OLED non trovato (I2C 0x3C)");

    rs485_init();
    Serial.printf("[OK] RS485 UART1 @ %d baud (TX=%d RX=%d DE=%d)\n",
                  RS485_BAUD, PIN_RS485_TX, PIN_RS485_RX, PIN_RS485_DE);

    Serial2.begin(LORA_UART_BAUD, LORA_SERIAL_CFG, PIN_RX2, PIN_TX2);
    delay(500);

    if (!waitAux(3000)) {
        // Nodo remoto: meglio riprovare da capo che restare bloccati
        Serial.println("[ERRORE] AUX non HIGH — riavvio tra 5 s");
        delay(5000);
        ESP.restart();
    }
    Serial.println("[OK] Modulo pronto");

    if (!configureModule())
        Serial.println("[WARN] Configurazione fallita — uso parametri attuali");

    Serial.println("[OK] Inizio trasmissione\n");
}

// =============================================================================
void loop() {
    static uint32_t lastTx   = 0;
    static uint32_t lastOled = 0;
    static bool     firstTx  = true;

    // Primo pacchetto subito, poi ogni TX_INTERVAL_MS
    if (firstTx || millis() - lastTx >= TX_INTERVAL_MS) {
        firstTx = false;
        lastTx  = millis();
        transmitCycle();
        lastOled = 0;   // forza ridisegno immediato dell'OLED
    }

    // OLED aggiornato ogni secondo (uptime), indipendente dall'intervallo TX
    if (lastOled == 0 || millis() - lastOled >= 1000) {
        lastOled = millis();
        oled_render(lastPayload, txCount, txErrors);
    }
}

// =============================================================================
void transmitCycle() {
    if (!waitAux(3000)) {
        Serial.println("[WARN] AUX non pronto, ciclo saltato");
        return;
    }

    SensorPayload payload = {};
    payload.nodeId = 1;
    if (maxReady) {
        payload.batteria_mv    = (uint16_t)lroundf(maxlipo.cellVoltage() * 1000.0f);
        int soc     = (int)lroundf(maxlipo.cellPercent());
        int crate10 = (int)lroundf(maxlipo.chargeRate() * 10.0f);   // decimi di %/h
        payload.batteria_soc   = (uint8_t)constrain(soc, 0, 100);
        payload.batteria_crate = (int16_t)constrain(crate10, INT16_MIN, INT16_MAX);
    }
    payload.timestamp_ms = millis();
    lastPayload = payload;

    if (sendPayload(payload)) {
        txCount++;
        Serial.printf("[TX #%lu] ", (unsigned long)txCount);
        printPayload(payload);
    } else {
        txErrors++;
        Serial.printf("[TX ERRORE] totale: %lu\n", (unsigned long)txErrors);
    }
}

// =============================================================================
//  Fixed mode: invia [DEST_H][DEST_L][CHAN] + frame.
//  Il modulo instrada il pacchetto verso il nodo con quell'indirizzo e canale.
//  Il ricevitore in fixed mode vede solo il frame (header consumato dal modulo).
// =============================================================================
bool sendPayload(const SensorPayload &p) {
    uint8_t frame[FRAME_SIZE];

    // Il nonce viene consumato PRIMA dell'invio: anche se AUX va in timeout
    // i byte sono già nel modulo, quindi non va mai riutilizzato.
    uint32_t nonce = nonceNext();
    memcpy(frame, &nonce, NONCE_SIZE);
    memcpy(frame + NONCE_SIZE, &p, PAYLOAD_SIZE);
    aesCtr(frame + NONCE_SIZE, PAYLOAD_SIZE, nonce);
    computeMac(frame, NONCE_SIZE + PAYLOAD_SIZE, frame + NONCE_SIZE + PAYLOAD_SIZE);

#if LORA_TX_MODE == 1
    Serial2.write((uint8_t)DEST_ADDR_HIGH);
    Serial2.write((uint8_t)DEST_ADDR_LOW);
    Serial2.write((uint8_t)LORA_CHANNEL);
#endif
    Serial2.write(frame, FRAME_SIZE);
    Serial2.flush();

    // AUX scende quando il modulo prende in carico i dati e risale a fine TX.
    // Subito dopo flush() può essere ancora HIGH: aspetto prima il fronte di
    // discesa, altrimenti waitAux() tornerebbe true prima della trasmissione.
    uint32_t t = millis();
    while (digitalRead(PIN_AUX) == HIGH && millis() - t < 50) delay(1);
    return waitAux(AUX_TIMEOUT_MS);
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
//  Scrive la configurazione in flash (C0) SOLO se diversa da quella attuale,
//  per non consumare la flash del modulo a ogni boot.
//  CRYPT (06H-07H) non si può rileggere: l'ultimo valore scritto è salvato
//  nella NVS dell'ESP32 e confrontato con quello di secrets.h.
// =============================================================================
bool configureModule() {
    Serial.println("--- Configurazione E220 ---");

    // Entra in config mode: M0=HIGH, M1=HIGH (UART fissa a 9600 8N1)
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
        LORA_ADDR_HIGH,   // 00H ADDH
        LORA_ADDR_LOW,    // 01H ADDL
        BUILD_REG0,       // 02H REG0: UART + parity + air rate
        BUILD_REG1,       // 03H REG1: subpacket + rssi_noise + tx_power
        LORA_CHANNEL,     // 04H REG2: canale (byte intero 0-80)
        BUILD_REG3,       // 05H REG3: rssi_byte | tx_mode | lbt | wor_cycle
        LORA_CRYPT_HIGH,  // 06H CRYPT_H (write-only)
        LORA_CRYPT_LOW    // 07H CRYPT_L (write-only)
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

    // Scrivi e salva in flash (0xC0)
    uartFlushRx();
    Serial2.write(0xC0); Serial2.write(0x00); Serial2.write(0x08);
    Serial2.write(want, 8); Serial2.flush();
    uint32_t t = millis();
    while (Serial2.available() < 11 && millis() - t < 3000) delay(1);
    delay(100);
    uartFlushRx();

    // Verifica rileggendo (00H-05H, REG1 incluso)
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

void printPayload(const SensorPayload &p) {
    char t[12];
    fmtTenths(t, sizeof(t), p.batteria_crate);
    Serial.printf("Node=%d  Batt=%umV (%u%%, %s%%/h)  t=%lums\n",
                  p.nodeId, p.batteria_mv, p.batteria_soc,
                  t, (unsigned long)p.timestamp_ms);
}
