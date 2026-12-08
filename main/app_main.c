#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "esp_rmaker_core.h"
#include "esp_rmaker_standard_types.h"
#include "esp_rmaker_standard_params.h"
#include "esp_rmaker_standard_devices.h"
#include "esp_rmaker_ota.h"

#include "app_network.h"
#include "app_insights.h"
#include "app_priv.h"

#define TAG "ENV_LOGGER"

#define SENSOR_POLL_PERIOD_MS   2000
#define BUTTON_POLL_PERIOD_MS   20
#define DEBOUNCE_TIME_US        50000

#define EVT_WIFI_CONNECTED_BIT  (1U << 0)
#define EVT_REHANDSHAKE_REQ_BIT (1U << 1)
#define EVT_ALERT_ACTIVE_BIT    (1U << 2)
#define EVT_ALARM_MUTED_BIT     (1U << 3)
#define EVT_OTA_PENDING_BIT     (1U << 4)

typedef struct {
    float temp_threshold_c;
    float hum_threshold_pct;
    bool alerts_enabled;
    bool status_led_on;
    bool buzzer_on;
} logger_config_t;

static QueueHandle_t env_data_queue = NULL;
static EventGroupHandle_t sys_event_group = NULL;
static SemaphoreHandle_t config_mutex = NULL;
static SemaphoreHandle_t io_mutex = NULL;
static SemaphoreHandle_t reading_mutex = NULL;

static env_reading_t g_latest_reading = {0};
static bool g_has_reading = false;

static logger_config_t g_config = {
    .temp_threshold_c = DEFAULT_TEMP_THRESHOLD,
    .hum_threshold_pct = DEFAULT_HUM_THRESHOLD,
    .alerts_enabled = true,
    .status_led_on = true,
    .buzzer_on = false,
};

static esp_rmaker_device_t *env_device = NULL;
static esp_rmaker_param_t *temp_param = NULL;
static esp_rmaker_param_t *hum_param = NULL;
static esp_rmaker_param_t *temp_limit_param = NULL;

static esp_rmaker_device_t *led_device = NULL;
static esp_rmaker_param_t *led_power_param = NULL;

static esp_rmaker_device_t *buzzer_device = NULL;
static esp_rmaker_param_t *buzzer_power_param = NULL;

static void trigger_rainmaker_push_alert(float temp_c, float hum_pct)
{
    char msg[96];
    snprintf(msg, sizeof(msg), "Warning! High Temp/Hum: %.1f C, %.1f %%", temp_c, hum_pct);
    ESP_LOGW(TAG, "PUSH ALERT: %s", msg);
    esp_rmaker_raise_alert(msg);
}

static void publish_rainmaker_and_insights(const env_reading_t *reading)
{
    if (temp_param) {
        esp_rmaker_param_update_and_report(temp_param, esp_rmaker_float(reading->temperature));
    }
    if (hum_param) {
        esp_rmaker_param_update_and_report(hum_param, esp_rmaker_float(reading->humidity));
    }
}

static esp_err_t rmaker_write_cb(const esp_rmaker_device_t *device, const esp_rmaker_param_t *param,
                                 const esp_rmaker_param_val_t val, void *priv_data, esp_rmaker_write_ctx_t *ctx)
{
    (void)priv_data;
    (void)ctx;

    const char *device_name = esp_rmaker_device_get_name(device);
    const char *param_name = esp_rmaker_param_get_name(param);
/////////
if (strcmp(param_name, "Temp_Limit") == 0) {
        if (xSemaphoreTake(config_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_config.temp_threshold_c = val.val.f;
            xSemaphoreGive(config_mutex);
        }
        ESP_LOGI(TAG, "Updated Temp_Limit to %.1f C", val.val.f);
        esp_rmaker_param_update_and_report(param, val);
    } else if (strcmp(param_name, "Power") == 0) {
        if (strcmp(device_name, "Status_LED") == 0) {
            if (xSemaphoreTake(config_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_config.status_led_on = val.val.b;
                xSemaphoreGive(config_mutex);
            }
            if (xSemaphoreTake(io_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                gpio_set_level(LED_NORMAL_PIN, val.val.b ? 1 : 0);
                xSemaphoreGive(io_mutex);
            }
            ESP_LOGI(TAG, "Status_LED -> %s", val.val.b ? "ON" : "OFF");
            esp_rmaker_param_update_and_report(param, val);
        } else if (strcmp(device_name, "Alert_Buzzer") == 0) {
            if (xSemaphoreTake(config_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_config.buzzer_on = val.val.b;
                xSemaphoreGive(config_mutex);
            }
            if (xSemaphoreTake(io_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                app_driver_set_buzzer(val.val.b);
                xSemaphoreGive(io_mutex);
            }
            ESP_LOGI(TAG, "Alert_Buzzer -> %s", val.val.b ? "ON" : "OFF");
            esp_rmaker_param_update_and_report(param, val);
        }
    }
    return ESP_OK;
}

static void init_rainmaker_node(void)
{
    esp_rmaker_config_t rainmaker_cfg = {
        .enable_time_sync = true,
    };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&rainmaker_cfg, "Smart_Env_Logger", "Environmental Sensor");
    if (!node) {
        ESP_LOGE(TAG, "Failed to initialize RainMaker node");
        return;
    }

    /* Green LED switch device */
    led_device = esp_rmaker_switch_device_create("Status_LED", NULL, g_config.status_led_on);
    esp_rmaker_device_add_cb(led_device, rmaker_write_cb, NULL);
    led_power_param = esp_rmaker_device_get_param_by_type(led_device, ESP_RMAKER_PARAM_POWER);
    esp_rmaker_node_add_device(node, led_device);

    /* Buzzer switch device */
    buzzer_device = esp_rmaker_switch_device_create("Alert_Buzzer", NULL, g_config.buzzer_on);
    esp_rmaker_device_add_cb(buzzer_device, rmaker_write_cb, NULL);
    buzzer_power_param = esp_rmaker_device_get_param_by_type(buzzer_device, ESP_RMAKER_PARAM_POWER);
    esp_rmaker_node_add_device(node, buzzer_device);

    env_device = esp_rmaker_temp_sensor_device_create("Env_Sensor", NULL, 25.0f);
    esp_rmaker_device_add_cb(env_device, rmaker_write_cb, NULL);

    temp_param = esp_rmaker_device_get_param_by_type(env_device, ESP_RMAKER_PARAM_TEMPERATURE);
    hum_param = esp_rmaker_param_create("Humidity", NULL, esp_rmaker_float(60.0f), PROP_FLAG_READ);
    temp_limit_param = esp_rmaker_param_create("Temp_Limit", NULL, esp_rmaker_float(g_config.temp_threshold_c),
                                               PROP_FLAG_READ | PROP_FLAG_WRITE);
    esp_rmaker_param_add_ui_type(temp_limit_param, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(temp_limit_param, esp_rmaker_float(15.0f), esp_rmaker_float(50.0f), esp_rmaker_float(0.5f));

    esp_rmaker_device_add_param(env_device, hum_param);
    esp_rmaker_device_add_param(env_device, temp_limit_param);
    esp_rmaker_node_add_device(node, env_device);

    esp_rmaker_ota_enable_default();
    app_insights_enable();

    esp_rmaker_start();
}
//////////
/* Task 1: Sensor & physical button input task */
static void task_sensor_and_inputs(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_sensor_wake = xTaskGetTickCount();
    int prev_rehandshake_lvl = 1;
    int prev_mute_lvl = 1;
    int64_t last_rehandshake_us = 0;
    int64_t last_mute_us = 0;

    while (1) {
        int64_t now_us = esp_timer_get_time();

        int rehandshake_lvl = gpio_get_level(WIFI_HANDSHAKE_BTN_PIN);
        if (prev_rehandshake_lvl == 1 && rehandshake_lvl == 0 && (now_us - last_rehandshake_us) >= DEBOUNCE_TIME_US) {
            last_rehandshake_us = now_us;
            xEventGroupSetBits(sys_event_group, EVT_REHANDSHAKE_REQ_BIT);
        }
        prev_rehandshake_lvl = rehandshake_lvl;

        int mute_lvl = gpio_get_level(LOCAL_MUTE_BTN_PIN);
        if (prev_mute_lvl == 1 && mute_lvl == 0 && (now_us - last_mute_us) >= DEBOUNCE_TIME_US) {
            last_mute_us = now_us;
            EventBits_t bits = xEventGroupGetBits(sys_event_group);
            if (bits & EVT_ALARM_MUTED_BIT) {
                xEventGroupClearBits(sys_event_group, EVT_ALARM_MUTED_BIT);
            } else {
                xEventGroupSetBits(sys_event_group, EVT_ALARM_MUTED_BIT);
            }
        }
        prev_mute_lvl = mute_lvl;

        if ((xTaskGetTickCount() - last_sensor_wake) >= pdMS_TO_TICKS(SENSOR_POLL_PERIOD_MS)) {
            last_sensor_wake = xTaskGetTickCount();
            env_reading_t sample = app_driver_read_env();
            if (sample.valid) {
                if (xSemaphoreTake(reading_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    g_latest_reading = sample;
                    g_has_reading = true;
                    xSemaphoreGive(reading_mutex);
                }

                if (xQueueSend(env_data_queue, &sample, 0) != pdPASS) {
                    env_reading_t discarded;
                    xQueueReceive(env_data_queue, &discarded, 0);
                    xQueueSend(env_data_queue, &sample, 0);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_PERIOD_MS));
    }
}

/* Task 2: Cloud telemetry (RainMaker + Insights) and non-blocking Wi-Fi recovery/re-handshake */
static void task_cloud_and_recovery(void *pvParameters)
{
    (void)pvParameters;
    env_reading_t latest_reading = {0};
    bool has_reading = false;

    while (1) {
        EventBits_t bits = xEventGroupGetBits(sys_event_group);

        if (bits & EVT_REHANDSHAKE_REQ_BIT) {
            xEventGroupClearBits(sys_event_group, EVT_REHANDSHAKE_REQ_BIT);
            xEventGroupClearBits(sys_event_group, EVT_WIFI_CONNECTED_BIT);
            app_driver_trigger_rehandshake_prov();
        }

        if (xSemaphoreTake(reading_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (g_has_reading) {
                latest_reading = g_latest_reading;
                has_reading = true;
            }
            xSemaphoreGive(reading_mutex);
        }

        if (has_reading && (xEventGroupGetBits(sys_event_group) & EVT_WIFI_CONNECTED_BIT)) {
            publish_rainmaker_and_insights(&latest_reading);
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* Task 3: Threshold evaluation, local OLED/LED/buzzer indicators, and push notifications */
static void task_alerts_and_display(void *pvParameters)
{
    (void)pvParameters;
    env_reading_t reading = {0};
    bool prev_alert_state = false;

    while (1) {
        if (xQueueReceive(env_data_queue, &reading, portMAX_DELAY) == pdTRUE) {
            float temp_limit = DEFAULT_TEMP_THRESHOLD;
            float hum_limit = DEFAULT_HUM_THRESHOLD;
            bool alerts_on = true;
            bool status_led_on = true;
            bool manual_buzzer_on = false;
/////////
if (xSemaphoreTake(config_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                temp_limit = g_config.temp_threshold_c;
                hum_limit = g_config.hum_threshold_pct;
                alerts_on = g_config.alerts_enabled;
                status_led_on = g_config.status_led_on;
                manual_buzzer_on = g_config.buzzer_on;
                xSemaphoreGive(config_mutex);
            }

            bool threshold_exceeded = alerts_on &&
                ((reading.temperature > temp_limit) || (reading.humidity > hum_limit));

            if (threshold_exceeded) {
                xEventGroupSetBits(sys_event_group, EVT_ALERT_ACTIVE_BIT);
                if (!prev_alert_state) {
                    xEventGroupClearBits(sys_event_group, EVT_ALARM_MUTED_BIT);
                    trigger_rainmaker_push_alert(reading.temperature, reading.humidity);
                }
            } else {
                xEventGroupClearBits(sys_event_group, EVT_ALERT_ACTIVE_BIT | EVT_ALARM_MUTED_BIT);
            }
            prev_alert_state = threshold_exceeded;

            EventBits_t bits = xEventGroupGetBits(sys_event_group);
            bool muted = ((bits & EVT_ALARM_MUTED_BIT) != 0);
            bool wifi_ok = ((bits & EVT_WIFI_CONNECTED_BIT) != 0);

            if (xSemaphoreTake(io_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                app_driver_set_outputs(threshold_exceeded, muted, status_led_on, manual_buzzer_on);

                ESP_LOGI(TAG, "T=%.1f C (lim %.1f), H=%.1f %% (lim %.1f), Alert=%d, WiFi=%d",
                         reading.temperature, temp_limit,
                         reading.humidity, hum_limit,
                         threshold_exceeded, wifi_ok);

                app_driver_update_oled(&reading, threshold_exceeded, muted, wifi_ok);
                xSemaphoreGive(io_mutex);
            }
        }
    }
}

/* Task 4: Voice assistant command & RainMaker OTA state supervisor */
static void task_voice_and_ota(void *pvParameters)
{
    (void)pvParameters;
    while (1) {
        EventBits_t bits = xEventGroupWaitBits(
            sys_event_group,
            EVT_OTA_PENDING_BIT,
            pdFALSE,
            pdFALSE,
            pdMS_TO_TICKS(1000)
        );

        if (bits & EVT_OTA_PENDING_BIT) {
            ESP_LOGI(TAG, "OTA update in progress; keeping core monitoring responsive");
        }
    }
}

void app_main(void)
{
    app_driver_init();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    env_data_queue = xQueueCreate(8, sizeof(env_reading_t));
    sys_event_group = xEventGroupCreate();
    config_mutex = xSemaphoreCreateMutex();
    io_mutex = xSemaphoreCreateMutex();
    reading_mutex = xSemaphoreCreateMutex();

    if (!env_data_queue || !sys_event_group || !config_mutex || !io_mutex || !reading_mutex) {
        ESP_LOGE(TAG, "Failed to initialize FreeRTOS synchronization objects");
        return;
    }

    app_network_init();
    init_rainmaker_node();

    /* Starts RainMaker + Wi-Fi provisioning (prints QR code in serial monitor when unprovisioned) */
    app_network_start(POP_TYPE_RANDOM);
    xEventGroupSetBits(sys_event_group, EVT_WIFI_CONNECTED_BIT);

    xTaskCreate(task_sensor_and_inputs, "SensorInput", 3072, NULL, 3, NULL);
    xTaskCreate(task_alerts_and_display, "AlertsOLED", 4096, NULL, 4, NULL);
    xTaskCreate(task_cloud_and_recovery, "CloudRecov", 4096, NULL, 2, NULL);
    xTaskCreate(task_voice_and_ota, "VoiceOTA", 3072, NULL, 2, NULL);
}