#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ─────────────────────────────────────────────────────────────────
//  Adresy bazowe rejestrów TWAI (SJA1000-compatible) w ESP32
// ─────────────────────────────────────────────────────────────────
#define TWAI_BASE          0x3FF6B000UL

// Rejestry trybu i sterowania
#define TWAI_MODE_REG      (*(volatile uint32_t *)(TWAI_BASE + 0x00))
#define TWAI_CMD_REG       (*(volatile uint32_t *)(TWAI_BASE + 0x04))
#define TWAI_STATUS_REG    (*(volatile uint32_t *)(TWAI_BASE + 0x08))
#define TWAI_INT_RAW_REG   (*(volatile uint32_t *)(TWAI_BASE + 0x0C))
#define TWAI_INT_ENA_REG   (*(volatile uint32_t *)(TWAI_BASE + 0x10))

// Rejestry bit timing
#define TWAI_BUS_TIMING_0  (*(volatile uint32_t *)(TWAI_BASE + 0x18))
#define TWAI_BUS_TIMING_1  (*(volatile uint32_t *)(TWAI_BASE + 0x1C))

// Rejestry filtru akceptacji
#define TWAI_ACR_REG       (*(volatile uint32_t *)(TWAI_BASE + 0x40))
#define TWAI_AMR_REG       (*(volatile uint32_t *)(TWAI_BASE + 0x44))

// Bufor TX (SFF: standard frame format)
#define TWAI_TX_FRAME_INFO (*(volatile uint32_t *)(TWAI_BASE + 0x60))
#define TWAI_TX_ID_HI      (*(volatile uint32_t *)(TWAI_BASE + 0x64))
#define TWAI_TX_ID_LO      (*(volatile uint32_t *)(TWAI_BASE + 0x68))
#define TWAI_TX_DATA(n)    (*(volatile uint32_t *)(TWAI_BASE + 0x6C + (n)*4))

// Bufor RX (FIFO)
#define TWAI_RX_FRAME_INFO (*(volatile uint32_t *)(TWAI_BASE + 0x60))
#define TWAI_RX_ID_HI      (*(volatile uint32_t *)(TWAI_BASE + 0x64))
#define TWAI_RX_ID_LO      (*(volatile uint32_t *)(TWAI_BASE + 0x68))
#define TWAI_RX_DATA(n)    (*(volatile uint32_t *)(TWAI_BASE + 0x6C + (n)*4))

// ─────────────────────────────────────────────────────────────────
//  Bity rejestru MODE (0x00)
// ─────────────────────────────────────────────────────────────────
#define TWAI_MODE_RESET_BIT        (1 << 0)  // 1 = tryb reset (konfiguracja)
#define TWAI_MODE_LISTEN_ONLY_BIT  (1 << 1)
#define TWAI_MODE_SELF_TEST_BIT    (1 << 2)
#define TWAI_MODE_ACCEPT_FILTER_BIT (1 << 3)

// ─────────────────────────────────────────────────────────────────
//  Bity rejestru CMD (0x04)
// ─────────────────────────────────────────────────────────────────
#define TWAI_CMD_TX_REQ_BIT        (1 << 0)  // żądanie transmisji
#define TWAI_CMD_ABORT_TX_BIT      (1 << 1)  // anulowanie TX
#define TWAI_CMD_RELEASE_RX_BIT    (1 << 2)  // zwolnienie bufora RX
#define TWAI_CMD_CLR_DATA_OVR_BIT  (1 << 3)  // kasowanie flagi przepełnienia

// ─────────────────────────────────────────────────────────────────
//  Bity rejestru STATUS (0x08)
// ─────────────────────────────────────────────────────────────────
#define TWAI_STATUS_RX_BUF_BIT     (1 << 0)  // dane w buforze RX
#define TWAI_STATUS_DATA_OVR_BIT   (1 << 1)  // przepełnienie RX
#define TWAI_STATUS_TX_BUF_BIT     (1 << 2)  // bufor TX wolny
#define TWAI_STATUS_TX_COMPLETE_BIT (1 << 3) // TX zakończony pomyślnie
#define TWAI_STATUS_RX_BIT         (1 << 4)  // kontroler odbiera
#define TWAI_STATUS_TX_BIT         (1 << 5)  // kontroler nadaje
#define TWAI_STATUS_ERR_PASSIVE_BIT (1 << 6) // stan error passive
#define TWAI_STATUS_BUS_OFF_BIT    (1 << 7)  // bus-off

// ─────────────────────────────────────────────────────────────────
//  Bity rejestru INT_RAW (0x0C)
// ─────────────────────────────────────────────────────────────────
#define TWAI_INT_RX_BIT            (1 << 0)  // odebrano ramkę
#define TWAI_INT_TX_BIT            (1 << 1)  // wysłano ramkę
#define TWAI_INT_ERR_WARN_BIT      (1 << 2)
#define TWAI_INT_DATA_OVR_BIT      (1 << 3)
#define TWAI_INT_ERR_PASSIVE_BIT   (1 << 5)
#define TWAI_INT_ARB_LOST_BIT      (1 << 6)
#define TWAI_INT_BUS_ERR_BIT       (1 << 7)

// ─────────────────────────────────────────────────────────────────
//  Makro pomocnicze – zapis z maską (Read-Modify-Write)
// ─────────────────────────────────────────────────────────────────
#define REG_SET_BITS(reg, mask)    ((reg) |=  (mask))
#define REG_CLR_BITS(reg, mask)    ((reg) &= ~(mask))

// ─────────────────────────────────────────────────────────────────
//  Kody błędów własnych
// ─────────────────────────────────────────────────────────────────
#define CAN_DRV_OK              ESP_OK
#define CAN_DRV_ERR_TIMEOUT     ESP_ERR_TIMEOUT
#define CAN_DRV_ERR_BUS_OFF     ESP_FAIL
#define CAN_DRV_ERR_OVERFLOW    ESP_ERR_NO_MEM

// ─────────────────────────────────────────────────────────────────
//  Struktura ramki CAN (SFF – standard frame format, 11-bit ID)
// ─────────────────────────────────────────────────────────────────
typedef struct {
    uint16_t id;         // 11-bit identyfikator (0x000 – 0x7FF)
    uint8_t  dlc;        // Data Length Code (0–8)
    uint8_t  data[8];    // dane
    bool     rtr;        // Remote Transmission Request
} can_frame_t;

// ─────────────────────────────────────────────────────────────────
//  Konfiguracja inicjalizacji sterownika
// ─────────────────────────────────────────────────────────────────
typedef struct {
    int      tx_gpio;    // numer pinu TX (domyślnie 22)
    int      rx_gpio;    // numer pinu RX (domyślnie 23)
    uint32_t brp;        // Baud Rate Prescaler (APB / brp = f_tq)
    uint8_t  tseg1;      // Phase Seg 1 + Prop Seg (w Tq, 1–16)
    uint8_t  tseg2;      // Phase Seg 2 (w Tq, 1–8)
    uint8_t  sjw;        // Sync Jump Width (1–4)
} can_driver_config_t;

// Predefiniowane makra konfiguracyjne bit timingu dla APB = 80 MHz
// Baud = 80MHz / (brp * (1 + tseg1 + tseg2))
#define CAN_TIMING_500KBIT  { .brp = 8,  .tseg1 = 15, .tseg2 = 4, .sjw = 3 }
#define CAN_TIMING_250KBIT  { .brp = 16, .tseg1 = 15, .tseg2 = 4, .sjw = 3 }
#define CAN_TIMING_125KBIT  { .brp = 32, .tseg1 = 15, .tseg2 = 4, .sjw = 3 }

// ─────────────────────────────────────────────────────────────────
//  API sterownika
// ─────────────────────────────────────────────────────────────────

/**
 * @brief  Inicjalizacja kontrolera TWAI.
 *         Wykonuje reset, konfiguruje GPIO przez IO_MUX/GPIO matrix,
 *         ustawia bit timing i tryb normalny.
 * @param  cfg  Wskaźnik na strukturę konfiguracyjną.
 * @return CAN_DRV_OK lub kod błędu ESP.
 */
esp_err_t can_driver_init(const can_driver_config_t *cfg);

/**
 * @brief  Nadaj jedną ramkę CAN (polling – czeka na TX complete).
 * @param  frame      Wskaźnik na ramkę do wysłania.
 * @param  timeout_ms Maks. czas oczekiwania w ms (0 = bez limitu).
 * @return CAN_DRV_OK, CAN_DRV_ERR_TIMEOUT lub CAN_DRV_ERR_BUS_OFF.
 */
esp_err_t can_driver_transmit(const can_frame_t *frame, uint32_t timeout_ms);

/**
 * @brief  Odbierz jedną ramkę CAN (polling – czeka na dane w FIFO).
 * @param  frame      Bufor docelowy.
 * @param  timeout_ms Maks. czas oczekiwania w ms (0 = bez limitu).
 * @return CAN_DRV_OK, CAN_DRV_ERR_TIMEOUT lub CAN_DRV_ERR_OVERFLOW.
 */
esp_err_t can_driver_receive(can_frame_t *frame, uint32_t timeout_ms);

/**
 * @brief  Odczyt bajtów rejestru statusu.
 */
uint32_t can_driver_get_status(void);

/**
 * @brief  Deinicjalizacja – reset kontrolera, zwolnienie GPIO.
 */
void can_driver_deinit(void);
