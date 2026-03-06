#include "can_driver.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "rom/gpio.h"           // gpio_matrix_in / gpio_matrix_out
#include "soc/gpio_sig_map.h"   // TWAI_TX_IDX, TWAI_RX_IDX
#include "soc/dport_reg.h"      // DPORT_PERIP_CLK_EN_REG / RST
#include "soc/dport_access.h"
#include "esp_log.h"

static const char *TAG = "CAN_DRV";

// ─────────────────────────────────────────────────────────────────
//  Włączenie zegara i resetu peryferium w DPORT
// ─────────────────────────────────────────────────────────────────
#define DPORT_TWAI_CLK_BIT   (1 << 23)   // bit CAN/TWAI w PERIP_CLK_EN_REG
#define DPORT_TWAI_RST_BIT   (1 << 23)   // bit CAN/TWAI w PERIP_RST_EN_REG

// ─────────────────────────────────────────────────────────────────
//  Pomocnicze: czas w ms → ticki (busy-wait na rejestrze)
// ─────────────────────────────────────────────────────────────────
static inline bool _timeout_expired(uint32_t start_tick, uint32_t timeout_ms)
{
    if (timeout_ms == 0) return false;  // 0 = czekaj wiecznie
    return (xTaskGetTickCount() - start_tick) >= pdMS_TO_TICKS(timeout_ms);
}

// ─────────────────────────────────────────────────────────────────
//  Inicjalizacja
// ─────────────────────────────────────────────────────────────────
esp_err_t can_driver_init(const can_driver_config_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;

    // 1. Włącz zegar peryferium TWAI w DPORT
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_TWAI_CLK_BIT);
    DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_TWAI_RST_BIT);

    // 2. Wejście w tryb RESET (bity konfiguracyjne dostępne tylko w reset mode)
    TWAI_MODE_REG = TWAI_MODE_RESET_BIT;

    // 3. Konfiguracja GPIO matrix
    //    TX: ESP32 → transceiver
    gpio_set_direction(cfg->tx_gpio, GPIO_MODE_OUTPUT);
    gpio_matrix_out(cfg->tx_gpio, TWAI_TX_IDX, false, false);

    //    RX: transceiver → ESP32
    gpio_set_direction(cfg->rx_gpio, GPIO_MODE_INPUT);
    gpio_matrix_in(cfg->rx_gpio, TWAI_RX_IDX, false);

    // 4. Bit timing
    //    BUS_TIMING_0 [7:6] = SJW-1, [5:0] = BRP/2 - 1
    //    BUS_TIMING_1 [6]   = SAMPLING (0=single), [5:4]=TSEG2-1, [3:0]=TSEG1-1
    uint8_t brp_reg  = (uint8_t)((cfg->brp / 2) - 1) & 0x3F;
    uint8_t sjw_reg  = (uint8_t)(cfg->sjw - 1) & 0x03;
    TWAI_BUS_TIMING_0 = (sjw_reg << 6) | brp_reg;

    uint8_t tseg1_reg = (uint8_t)(cfg->tseg1 - 1) & 0x0F;
    uint8_t tseg2_reg = (uint8_t)(cfg->tseg2 - 1) & 0x07;
    TWAI_BUS_TIMING_1 = (0 << 7) | (tseg2_reg << 4) | tseg1_reg;

    // 5. Filtr akceptacji: akceptuj wszystkie ramki
    //    ACR = 0x00, AMR = 0xFF (każdy bit maski = 1 → ignorowany)
    TWAI_ACR_REG = 0x00000000;
    TWAI_AMR_REG = 0xFFFFFFFF;

    // 6. Wyłącz wszystkie przerwania (tryb polling)
    TWAI_INT_ENA_REG = 0x00;

    // 7. Opuść tryb RESET → tryb normalny
    TWAI_MODE_REG = 0x00;

    // 8. Weryfikacja: bufor TX powinien być wolny
    uint32_t status = TWAI_STATUS_REG;
    if (!(status & TWAI_STATUS_TX_BUF_BIT)) {
        ESP_LOGE(TAG, "Init failed: TX buffer not free (STATUS=0x%02lX)", status);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "CAN driver initialized OK (BRP=%lu, TSEG1=%u, TSEG2=%u)",
             cfg->brp, cfg->tseg1, cfg->tseg2);
    return CAN_DRV_OK;
}

// ─────────────────────────────────────────────────────────────────
//  Transmisja jednej ramki SFF (Standard Frame Format)
// ─────────────────────────────────────────────────────────────────
esp_err_t can_driver_transmit(const can_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame || frame->dlc > 8 || frame->id > 0x7FF)
        return ESP_ERR_INVALID_ARG;

    // Sprawdź bus-off
    if (TWAI_STATUS_REG & TWAI_STATUS_BUS_OFF_BIT) {
        ESP_LOGE(TAG, "TX aborted: bus-off");
        return CAN_DRV_ERR_BUS_OFF;
    }

    // Czekaj aż bufor TX będzie wolny
    uint32_t t0 = xTaskGetTickCount();
    while (!(TWAI_STATUS_REG & TWAI_STATUS_TX_BUF_BIT)) {
        if (_timeout_expired(t0, timeout_ms)) {
            ESP_LOGW(TAG, "TX timeout: waiting for TX buffer");
            return CAN_DRV_ERR_TIMEOUT;
        }
        taskYIELD();
    }

    // Załaduj ramkę do rejestrów TX
    // FRAME_INFO: [7]=FF(0=SFF), [6]=RTR, [3:0]=DLC
    uint8_t rtr_bit = frame->rtr ? (1 << 6) : 0;
    TWAI_TX_FRAME_INFO = rtr_bit | (frame->dlc & 0x0F);

    // ID: bity [10:3] w TX_ID_HI, bity [2:0] w TX_ID_LO [7:5]
    TWAI_TX_ID_HI = (frame->id >> 3) & 0xFF;
    TWAI_TX_ID_LO = (frame->id & 0x07) << 5;

    // Dane (tylko jeśli nie RTR)
    if (!frame->rtr) {
        for (int i = 0; i < frame->dlc; i++) {
            TWAI_TX_DATA(i) = frame->data[i];
        }
    }

    // Wyślij: ustaw TX Request
    TWAI_CMD_REG = TWAI_CMD_TX_REQ_BIT;

    // Polling na TX complete
    t0 = xTaskGetTickCount();
    while (!(TWAI_STATUS_REG & TWAI_STATUS_TX_COMPLETE_BIT)) {
        if (TWAI_STATUS_REG & TWAI_STATUS_BUS_OFF_BIT) {
            ESP_LOGE(TAG, "TX failed: bus-off during transmission");
            return CAN_DRV_ERR_BUS_OFF;
        }
        if (_timeout_expired(t0, timeout_ms)) {
            // Przerwij transmisję
            TWAI_CMD_REG = TWAI_CMD_ABORT_TX_BIT;
            ESP_LOGW(TAG, "TX timeout: no TX_COMPLETE (STATUS=0x%02lX)",
                     TWAI_STATUS_REG);
            return CAN_DRV_ERR_TIMEOUT;
        }
        taskYIELD();
    }

    ESP_LOGD(TAG, "TX OK: ID=0x%03X DLC=%d", frame->id, frame->dlc);
    return CAN_DRV_OK;
}

// ─────────────────────────────────────────────────────────────────
//  Odbiór jednej ramki SFF z FIFO
// ─────────────────────────────────────────────────────────────────
esp_err_t can_driver_receive(can_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame) return ESP_ERR_INVALID_ARG;

    // Sprawdź przepełnienie FIFO RX
    if (TWAI_STATUS_REG & TWAI_STATUS_DATA_OVR_BIT) {
        TWAI_CMD_REG = TWAI_CMD_CLR_DATA_OVR_BIT;
        ESP_LOGW(TAG, "RX FIFO overflow cleared");
        return CAN_DRV_ERR_OVERFLOW;
    }

    // Czekaj na dane w buforze RX
    uint32_t t0 = xTaskGetTickCount();
    while (!(TWAI_STATUS_REG & TWAI_STATUS_RX_BUF_BIT)) {
        if (_timeout_expired(t0, timeout_ms)) {
            return CAN_DRV_ERR_TIMEOUT;
        }
        taskYIELD();
    }

    // Odczyt nagłówka ramki
    uint32_t frame_info = TWAI_RX_FRAME_INFO;
    frame->rtr = (frame_info >> 6) & 0x01;
    frame->dlc = frame_info & 0x0F;
    if (frame->dlc > 8) frame->dlc = 8;  // ochrona

    // Odczyt ID
    uint32_t id_hi = TWAI_RX_ID_HI & 0xFF;
    uint32_t id_lo = (TWAI_RX_ID_LO >> 5) & 0x07;
    frame->id = (uint16_t)((id_hi << 3) | id_lo);

    // Odczyt danych
    if (!frame->rtr) {
        for (int i = 0; i < frame->dlc; i++) {
            frame->data[i] = (uint8_t)(TWAI_RX_DATA(i) & 0xFF);
        }
    }

    // WAŻNE: zwolnij bufor RX – przesuń wskaźnik FIFO
    TWAI_CMD_REG = TWAI_CMD_RELEASE_RX_BIT;

    ESP_LOGD(TAG, "RX OK: ID=0x%03X DLC=%d", frame->id, frame->dlc);
    return CAN_DRV_OK;
}

// ─────────────────────────────────────────────────────────────────
//  Pomocnicze
// ─────────────────────────────────────────────────────────────────
uint32_t can_driver_get_status(void)
{
    return TWAI_STATUS_REG;
}

void can_driver_deinit(void)
{
    // Reset kontrolera
    TWAI_MODE_REG = TWAI_MODE_RESET_BIT;
    // Wyłącz zegar peryferium
    DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_TWAI_CLK_BIT);
    ESP_LOGI(TAG, "CAN driver deinitialized");
}
