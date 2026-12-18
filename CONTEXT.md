# Progetto: Sistema IoT LoRa con Display CYD

## Architettura
```
ESP32 classico (TX) ──LoRa E220──► ESP32-S3 (RX) ──ESP-NOW──► CYD ESP32-2432S028 (Display)
```

---

## File del progetto

| File | Dispositivo | Stato |
|------|-------------|-------|
| `E220_Transmitter.ino` | ESP32 classico | funzionante |
| `E220_Receiver.ino` | ESP32-S3 | funzionante |
| `E220_FactoryRestore.ino` | Entrambi | utility |
| `CYD_Display.ino` | ESP32-2432S028 | funzionante |
| `User_Setup.h` | CYD (TFT_eSPI) | da copiare nella libreria TFT_eSPI |
| `secrets.example.h` | TX + RX | modello per `secrets.h` (chiavi) |

`Touch_Cal.ino` non è nel repository: la calibrazione 9 punti è integrata
in `CYD_Display.ino`.

### secrets.h (chiavi — NON nel repository)
Copia `secrets.example.h` come `secrets.h` nella cartella dello sketch TX
**e** in quella dello sketch RX (file identici), genera chiavi nuove con
`python3 -c "import os;print(', '.join(f'0x{b:02X}' for b in os.urandom(16)))"`
e rimuovi `#define SECRETS_EXAMPLE` (altrimenti la compilazione si ferma).
Contiene AES_KEY, MAC_KEY (diversa da AES_KEY) e LORA_CRYPT_HIGH/LOW.
`secrets.h` è in `.gitignore`. Le chiavi usate prima di questa modifica
sono nella cronologia git: vanno considerate compromesse.

---

## Modulo LoRa E220-900T22D — Mappa registri (datasheet v1.2)

| Addr | Nome | Contenuto |
|------|------|-----------|
| 00H | ADDH | indirizzo alto nodo |
| 01H | ADDL | indirizzo basso nodo |
| 02H | REG0 | UART_BPS[7:5] + PARITY[4:3] + AIR_RATE[2:0] |
| 03H | REG1 | SUBPACKET[7:6] + RSSI_NOISE[5] + rsvd + TX_PWR[1:0] |
| 04H | CHAN | canale 0-80 intero, freq = 850.125 + CHAN MHz |
| 05H | REG3 | RSSI_BYTE[7] + TX_MODE[6] + rsvd[5] + LBT[4] + rsvd[3] + WOR[2:0] |
| 06H | CRYPT_H | write-only, lettura sempre 0 |
| 07H | CRYPT_L | write-only, lettura sempre 0 |

Config mode: M0=HIGH M1=HIGH — UART sempre a 9600 8N1, qualunque sia REG0
Factory default: ADDR=0000 REG0=0x62 REG1=0x00 CHAN=23 REG3=0x00 CRYPT=0x0000
Protocollo lettura: C1 addr len -> C1 addr len data
Protocollo scrittura flash: C0 addr len data (C2 = scrittura temporanea)

La flash del modulo viene scritta SOLO se i registri letti differiscono da
quelli voluti. CRYPT non si può rileggere: l'ultimo valore scritto con
successo è salvato nella NVS dell'ESP32 (namespace "lora", chiave "crypt").

---

## Parametri LoRa configurati

CHANNEL=18 (868.125MHz), UART=9600 8N1, AIR_RATE=2.4kbps
TX_POWER=0x02 (13dBm), TX_INTERVAL=30s
TX_MODE=fixed (0x01), RSSI_BYTE=abilitato
BUILD_REG0=0x62, BUILD_REG1=0x02, BUILD_REG3=0xC0

Normativa UE (SRD, ERC/REC 70-03): 873.125MHz (vecchio CHANNEL=23) è fuori
dalla banda 863-870MHz. 868.125MHz sta nella sotto-banda 868.0-868.6MHz
(25mW ERP, duty cycle <=1%). 13dBm + antenna di guadagno modesto restano
sotto 25mW ERP. Da verificare: che la banda occupata con l'air rate scelto
resti dentro 868.0-868.6MHz.

Sicurezza applicativa:
  AES-128-CTR (mbedtls), chiave AES_KEY in secrets.h
  HMAC-SHA256(MAC_KEY, nonce||ciphertext) troncato a 4 byte (encrypt-then-MAC)
  Nonce a 32 bit monotono, persistente in NVS (namespace "lora", chiave
    "nonce"), riservato a blocchi di 1000: dopo un reboot riparte dal blocco
    successivo, mai riusato
  RX: scarta MAC errato, poi nonce <= ultimo ricevuto (anti-replay)
  Il riferimento anti-replay dell'RX è in RAM: si azzera al reboot dell'RX.
  Se si cancella la NVS del TX (nonce ripartono da 0) riavviare anche l'RX.

---

## Strutture dati

SensorPayload (10B, TX->RX via LoRa):
  nodeId(1) + batteria_mv(2) + batteria_soc(1) + batteria_crate(2) + timestamp_ms(4)
  batteria_crate = decimi di %/h (int16, +carica/-scarica)
  batteria_mv = 0 → MAX17048 assente sul TX

Pacchetto trasmesso (fixed mode):
  [DEST_H][DEST_L][CHAN] header routing consumato dal modulo
  [nonce 4B][payload AES cifrato 10B][MAC 4B] = 18 byte di frame
  + [RSSI 1B] aggiunto dal modulo = 19 byte all'RX

ESPNowData (12B, RX->CYD via ESP-NOW):
  batteria_mv(2) + batteria_soc(1) + batteria_crate(2) +
  nodeId(1) + rssi(1) + packetCount(4) + errorRate(1)

Le dimensioni sono verificate con static_assert in tutti gli sketch.
Pacchetti con MAC errato, replay o valori fuori range contano come errori
e NON vengono inoltrati al CYD.

I sensori reali (temp/umid/press) verranno aggiunti in futuro quando
disponibili — per ora il payload trasporta solo telemetria batteria.

---

## Pin E220

TX (ESP32 classico): TX2=17, RX2=16, M0=4, M1=5, AUX=2
  Nota: GPIO2 è un pin di strapping (deve essere LOW/flottante al boot per
  entrare in download mode). Se il flash via USB fallisce col modulo
  collegato, spostare AUX su un GPIO libero (es. 34/35, solo input).
Se AUX non va HIGH al boot, TX e RX si riavviano dopo 5 s (non si bloccano).
RX (ESP32-S3):       TX2=17, RX2=18, M0=4, M1=5, AUX=6

## MAX17048 fuel gauge (TX)

I2C su ESP32 classico: SDA=21, SCL=22 (default Wire)
Indirizzo: 0x36
Libreria: Adafruit_MAX1704X (Adafruit_MAX17048 maxlipo)
Letture: cellVoltage() V, cellPercent() %, chargeRate() %/h
Alimentato dalla stessa cella che monitora (TX + fototrappola).
Se non rilevato al boot: maxReady=false, campi batteria a 0.
IMPORTANTE: VDD del chip deve collegarsi direttamente ai terminali
  della cella, PRIMA di qualunque charge controller (es. CN3791) o
  BMS — altrimenti impedenza di sorgente falsa la lettura VCELL.
Hibernate disabilitato al boot (HIBRT=0x0000) per sample continuo
  a 250ms. Consumo active mode: 23µA (trascurabile su cella LiPo).

## RS485 → fototrappola (TX)

UART1 su ESP32 classico: TX=26, RX=27, DE/RE=25
Driver: MAX485-class half-duplex, DE+RE# legati insieme
  (DE=HIGH → TX abilitato, DE=LOW → RX)
Baud: 9600 8N1
Helper: rs485_init(), rs485_send(data, len)
Framing: non ancora definito — solo trasporto per ora.

## OLED 0.96" 128x64 (TX)

SSD1306 sullo stesso bus I2C del MAX17048 (SDA=21, SCL=22)
Indirizzo: 0x3C (alcuni breakout 0x3D)
Libreria: Adafruit_SSD1306 + Adafruit_GFX
Layout: titolo+nodeId / Batt V / SOC% / rate %/h / TX-Err / uptime
Aggiornamento: ogni 1s (dati dell'ultimo ciclo TX).
Senza MAX17048 mostra "Batt N/D".

---

## CYD ESP32-2432S028

User_Setup.h (versione nel repo, da copiare nella cartella della libreria TFT_eSPI):
  ILI9341_2_DRIVER (non ILI9341_DRIVER!), TFT_WIDTH=240 TFT_HEIGHT=320 (nativi)
  USE_HSPI_PORT, TFT_INVERSION_ON
  MISO=12, MOSI=13, SCLK=14, CS=15, DC=2, RST=-1, BL=21
  SPI_FREQUENCY=40000000

Rotazione: setRotation(1) -> 320x240 landscape
Touch XPT2046 su VSPI separato: CLK=25, MISO=39, MOSI=32, CS=33
Libreria touch: XPT2046_Touchscreen (Paul Stoffregen)
Calibrazione 9 punti salvata in NVS ("tcal9"), interpolazione bilineare
  (gestisce assi raw crescenti o decrescenti, estrapola mezza cella fuori
  dalla griglia per raggiungere i bordi)
Reset calibrazione: tieni GPIO0 premuto al boot

LVGL 9.5:
  lv_conf.h: LV_COLOR_DEPTH 16, MONTSERRAT_14=1, MONTSERRAT_24=1
  Partition scheme: Huge APP (3MB) obbligatorio
  lv_label_set_text_fmt con %f NON funziona su ESP32
  Usare snprintf + lv_label_set_text per i float

ESP-NOW:
  MAC CYD: 88:13:BF:24:B4:14
  Core 3.x recv: void cb(const esp_now_recv_info_t*, const uint8_t*, int)
  Core 3.x send: void cb(const wifi_tx_info_t*, esp_now_send_status_t)
  Callback → loop() via coda FreeRTOS lunghezza 1 (xQueueOverwrite)
  Link timeout: nessun pacchetto per 90s → "NO LINK" in rosso
  LVGL tick: lv_tick_set_cb(millis) subito dopo lv_init()

---

## Gotcha importanti

1. E220 config mode: M0=HIGH M1=HIGH (non M0=LOW M1=HIGH)
2. CRYPT_H/L write-only, leggono sempre 0
3. Canale e' byte intero addr 04H, non campo a 5bit in REG3
4. TX_MODE bit6 e' in REG3 addr 05H, non in addr 06H
5. 02H è REG0 (non NETID: l'E220 non ha NETID) = 0x62 di fabbrica.
   Azzerarlo imposta UART a 1200 baud → l'ESP32 a 9600 non parla più col modulo
6. ESP32-S3: Serial2 vuole pin espliciti in begin()
7. CYD: display HSPI e touch VSPI su bus separati
8. ILI9341_2_DRIVER obbligatorio sul CYD (non ILI9341_DRIVER)
9. LVGL 9.5 API diversa da v8: lv_display_create, lv_display_set_flush_cb
10. Partition scheme Huge APP obbligatoria (WiFi+LVGL+TFT_eSPI troppo grandi)
11. portENTER_CRITICAL_ISR nella callback ESP-NOW causa blocchi - usare una coda
    FreeRTOS di lunghezza 1 con xQueueOverwrite (niente letture a metà)
12. Config mode E220 sempre a 9600 8N1: riaprire Serial2 così prima di C1/C0
13. Arduino genera i prototipi automaticamente: le struct usate come parametri
    vanno definite prima della prima funzione

---

## Stato attuale

Funzionante:
- TX LoRa con fixed mode, AES-128 CTR + HMAC, nonce persistente, RSSI byte
- RX LoRa con verifica MAC, anti-replay, decifratura, inoltro ESP-NOW al CYD
- CYD display con LVGL, UI focus batteria (SOC%, V, %/h)
- Calibrazione touch 9 punti con feedback visivo
- MAX17048 sul TX per telemetria batteria reale

Da fare:
- Sensori reali (temp/umid/press) — payload da estendere quando disponibili
- Interazione touch sul display (pulsanti, menu)
- Cifratura ESP-NOW RX→CYD (oggi in chiaro, solo telemetria)
- Risparmio energetico TX (deep sleep tra le trasmissioni, E220 in sleep)
