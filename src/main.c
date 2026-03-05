#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/twai.h"

#define TAG "TWAI_EXAMPLE"

// Piny ESP32 podłączone do transceivera CAN
#define TX_GPIO_NUM 22
#define RX_GPIO_NUM 23

static void twai_init(void)
{
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(TX_GPIO_NUM, RX_GPIO_NUM, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config  = TWAI_TIMING_CONFIG_500KBITS();           // 500 kbps
    twai_filter_config_t f_config  = TWAI_FILTER_CONFIG_ACCEPT_ALL();         // odbieraj wszystkie ID

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        ESP_LOGE(TAG, "Instalacja sterownika TWAI nie powiodla sie");
        return;
    }

    if (twai_start() != ESP_OK) {
        ESP_LOGE(TAG, "Start TWAI nie powiodl sie");
        return;
    }

    ESP_LOGI(TAG, "TWAI gotowy!");
}

#ifdef ROLE_ODBIORNIK

static void receive_task(void *arg)
{
    twai_message_t message;

    ESP_LOGI(TAG, "JESTEM ODBIORNIK");

    while (1) {
        esp_err_t res = twai_receive(&message, pdMS_TO_TICKS(1000));
        if (res == ESP_OK) {
            ESP_LOGI(TAG, "Odebrano ID: 0x%X", message.identifier);
            ESP_LOGI(TAG, "DLC: %d", message.data_length_code);
            ESP_LOGI(TAG, "Dane: %.*s",
                     message.data_length_code, (char *)message.data);
        } else if (res == ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "Timeout - brak ramki");
        } else {
            ESP_LOGE(TAG, "Blad twai_receive, err=0x%x", res);
        }
    }
}

#endif // ROLE_ODBIORNIK

#ifdef ROLE_NADAJNIK

static void send_task(void *arg)
{
    twai_message_t message;

    ESP_LOGI(TAG, "JESTEM NADAJNIK");

    while (1) {
        message.identifier = 0x123;           // ID ramki CAN
        message.data_length_code = 8;         // liczba bajtow danych (0-8)
        message.data[0] = 'H';
        message.data[1] = 'e';
        message.data[2] = 'l';
        message.data[3] = 'l';
        message.data[4] = 'o';
        message.data[5] = '!';
        message.data[6] = ' ';
        message.data[7] = ' ';
        message.flags = TWAI_MSG_FLAG_NONE;

        esp_err_t res = twai_transmit(&message, pdMS_TO_TICKS(1000));
        if (res == ESP_OK) {
            ESP_LOGI(TAG, "Wyslano wiadomosc");
        } else {
            ESP_LOGE(TAG, "Blad wysylania, err=0x%x", res);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));      // co 1 s
    }
}

#endif // ROLE_NADAJNIK

void app_main(void)
{
    twai_init();

#ifdef ROLE_NADAJNIK
    xTaskCreate(send_task, "send_task", 4096, NULL, 5, NULL);
#endif

#ifdef ROLE_ODBIORNIK
    xTaskCreate(receive_task, "receive_task", 4096, NULL, 5, NULL);
#endif
}
