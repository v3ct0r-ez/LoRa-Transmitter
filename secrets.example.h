// =============================================================================
//  secrets.example.h — MODELLO. Non contiene chiavi valide.
//
//  1. Copia questo file come  secrets.h  nella cartella dello sketch
//     E220_Transmitter e in quella di E220_Receiver (stesso contenuto).
//  2. Sostituisci TUTTI i byte con valori casuali tuoi, ad esempio:
//       python3 -c "import os;print(', '.join(f'0x{b:02X}' for b in os.urandom(16)))"
//  3. Cancella la riga  #define SECRETS_EXAMPLE  qui sotto.
//
//  secrets.h è in .gitignore: non finisce nel repository.
//  TX e RX devono avere un secrets.h IDENTICO.
// =============================================================================
#pragma once
#include <stdint.h>

#define SECRETS_EXAMPLE   // ← rimuovi dopo aver inserito chiavi tue

// Chiave AES-128 per la cifratura del payload (16 byte)
static const uint8_t AES_KEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Chiave HMAC-SHA256 per l'autenticazione dei pacchetti (16 byte).
// Deve essere DIVERSA da AES_KEY.
static const uint8_t MAC_KEY[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Chiave hardware del modulo E220 (registri 06H-07H). 0x0000 = disabilitata.
#define LORA_CRYPT_HIGH   0x00
#define LORA_CRYPT_LOW    0x00
