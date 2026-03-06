#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "can_driver.h"

static const char *TAG = "MAIN";

#define TX_GPIO_NUM   22
#define RX_GPIO_NUM   23

// ─────────────────────────────────────────────────────────────────
//  Wspólna konfiguracja bit timing: 500 kbit/s, APB=80 MHz
//  Baud = 80MHz / (8 * (1 + 15 + 4)) = 500 000 bit/s
// ─────────────────────────────────────────────────────────────────
static const can_driver_config_t can_cfg = {
    .tx_gpio = TX_GPIO_NUM,
    .rx_gpio = RX_GPIO_NUM,
    .brp     = 8,
    .tseg1   = 15,
    .tseg2   = 4,
    .sjw     = 3,
};

// ─────────────────────────────────────────────────────────────────
//  NADAJNIK
// ─────────────────────────────────────────────────────────────────
#ifdef ROLE_NADAJNIK

void app_main(void)
{
    ESP_LOGI(TAG, "=== NADAJNIK – CAN bare-metal driver ===");

    esp_err_t ret = can_driver_init(&can_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Inicjalizacja CAN nieudana: %s", esp_err_to_name(ret));
        return;
    }

    uint8_t counter = 0;

    while (1) {
        can_frame_t frame = {
            .id  = 0x123,
            .dlc = 8,
            .rtr = false,
            .data = {
                counter,
                counter + 1,
                counter + 2,
                counter + 3,
                0xDE, 0xAD, 0xBE, 0xEF
            }
        };

        ESP_LOGI(TAG, "TX: ID=0x%03X  data=[%02X %02X %02X %02X %02X %02X %02X %02X]",
                 frame.id,
                 frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                 frame.data[4], frame.data[5], frame.data[6], frame.data[7]);

        esp_err_t err = can_driver_transmit(&frame, 100);

        if (err == CAN_DRV_OK) {
            ESP_LOGI(TAG, "TX complete OK (counter=%d)", counter);
        } else if (err == CAN_DRV_ERR_BUS_OFF) {
            ESP_LOGE(TAG, "TX FAILED: bus-off! STATUS=0x%02lX",
                     can_driver_get_status());
        } else if (err == CAN_DRV_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "TX TIMEOUT! STATUS=0x%02lX",
                     can_driver_get_status());
        }

        counter++;
        vTaskDelay(pdMS_TO_TICKS(1000));  // wysyłaj co 1 sekundę
    }
}

#endif  // ROLE_NADAJNIK

// ─────────────────────────────────────────────────────────────────
//  ODBIORNIK
// ─────────────────────────────────────────────────────────────────
#ifdef ROLE_ODBIORNIK

void app_main(void)
{
    ESP_LOGI(TAG, "=== ODBIORNIK – CAN bare-metal driver ===");

    esp_err_t ret = can_driver_init(&can_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Inicjalizacja CAN nieudana: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "Oczekuję na ramki CAN...");

    while (1) {
        can_frame_t frame;
        memset(&frame, 0, sizeof(frame));

        esp_err_t err = can_driver_receive(&frame, 2000);  // timeout 2s

        if (err == CAN_DRV_OK) {
            ESP_LOGI(TAG, "RX: ID=0x%03X  DLC=%d  RTR=%d",
                     frame.id, frame.dlc, frame.rtr);
            if (!frame.rtr && frame.dlc > 0) {
                printf("    data: ");
                for (int i = 0; i < frame.dlc; i++) {
                    printf("%02X ", frame.data[i]);
                }
                printf("\n");
            }
        } else if (err == CAN_DRV_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "RX timeout – brak ramki przez 2s (STATUS=0x%02lX)",
                     can_driver_get_status());
        } else if (err == CAN_DRV_ERR_OVERFLOW) {
            ESP_LOGE(TAG, "RX FIFO overflow!");
        }
    }
}

#endif  // ROLE_ODBIORNIK
