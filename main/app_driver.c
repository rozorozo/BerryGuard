#include "app_priv.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rmaker_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "app_driver";
static QueueHandle_t buzzer_state_queue;

#define BUZZER_TOGGLE_INTERVAL_MS 100

static void buzzer_task(void *arg)
{
    (void)arg;
    bool buzzer_requested = false;
    bool buzzer_level = false;

    while (1) {
        bool new_buzzer_requested;
        TickType_t wait_ticks = buzzer_requested
            ? pdMS_TO_TICKS(BUZZER_TOGGLE_INTERVAL_MS)
            : portMAX_DELAY;

        if (xQueueReceive(buzzer_state_queue, &new_buzzer_requested, wait_ticks) == pdTRUE) {
            if (new_buzzer_requested != buzzer_requested) {
                buzzer_requested = new_buzzer_requested;
                buzzer_level = buzzer_requested;
                gpio_set_level(BUZZER_PIN, buzzer_level ? 1 : 0);
            }
            continue;
        }

        if (buzzer_requested) {
            buzzer_level = !buzzer_level;
            gpio_set_level(BUZZER_PIN, buzzer_level ? 1 : 0);
        }
    }
}

void app_driver_init(void)
{
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << BUZZER_PIN) | (1ULL << LED_NORMAL_PIN) | (1ULL << LED_ALERT_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_conf));

    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << WIFI_HANDSHAKE_BTN_PIN) | (1ULL << LOCAL_MUTE_BTN_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));

    /* Safe initial state: normal LED ON, alert LED & buzzer OFF */
    gpio_set_level(LED_NORMAL_PIN, 1);
    gpio_set_level(LED_ALERT_PIN, 0);
    gpio_set_level(BUZZER_PIN, 0);

    buzzer_state_queue = xQueueCreate(1, sizeof(bool));
    ESP_ERROR_CHECK(buzzer_state_queue ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(buzzer_task, "Buzzer", 2048, NULL,
                                tskIDLE_PRIORITY + 1, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);

    /* TODO: Initialize SSD1306 I2C bus (I2C_SDA_PIN / I2C_SCL_PIN) and DHT11 pin if needed */
    ESP_LOGI(TAG, "Hardware drivers initialized (Normal=GPIO20, Alert=GPIO10, Buzzer=GPIO21)");
}

env_reading_t app_driver_read_env(void)
{
    /* TODO: Replace with real DHT11 driver read on DHT11_DATA_PIN */
    static float sim_t = 27.5f;
    static float sim_h = 68.0f;
    sim_t = (sim_t > 34.0f) ? 27.0f : (sim_t + 0.8f);
    sim_h = (sim_h > 88.0f) ? 65.0f : (sim_h + 2.5f);

    env_reading_t data = {
        .temperature = sim_t,
        .humidity = sim_h,
        .valid = true,
        .timestamp_us = esp_timer_get_time(),
    };
    return data;
}

void app_driver_set_buzzer(bool buzzer_on)
{
    if (xQueueOverwrite(buzzer_state_queue, &buzzer_on) != pdPASS) {
        ESP_LOGE(TAG, "Failed to update buzzer state");
    }
}

void app_driver_set_outputs(bool alert_active, bool muted, bool status_led_on, bool manual_buzzer_on)
{
    bool buzzer_on = manual_buzzer_on || (alert_active && !muted);
    gpio_set_level(LED_NORMAL_PIN, status_led_on ? 1 : 0);
    gpio_set_level(LED_ALERT_PIN, alert_active ? 1 : 0);
    app_driver_set_buzzer(buzzer_on);
}

void app_driver_update_oled(const env_reading_t *reading, bool alert_active, bool muted, bool wifi_ok)
{
    /* TODO: Render reading->temperature, reading->humidity, wifi_ok, alert_active, muted on SSD1306 */
    (void)reading;
    (void)alert_active;
    (void)muted;
    (void)wifi_ok;
}

void app_driver_trigger_rehandshake_prov(void)
{
    ESP_LOGW(TAG, "Resetting Wi-Fi credentials; the device will reboot for provisioning...");
    ESP_ERROR_CHECK(esp_rmaker_wifi_reset(2, 2));
}