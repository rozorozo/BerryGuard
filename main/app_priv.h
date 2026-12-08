#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"

/* Non-strapping GPIO assignments on Seeed Studio XIAO ESP32-C3 */
#define DHT11_DATA_PIN          GPIO_NUM_3
#define WIFI_HANDSHAKE_BTN_PIN  GPIO_NUM_4
#define LOCAL_MUTE_BTN_PIN      GPIO_NUM_5
#define I2C_SDA_PIN             GPIO_NUM_6
#define I2C_SCL_PIN             GPIO_NUM_7
#define BUZZER_PIN              GPIO_NUM_21
#define LED_NORMAL_PIN          GPIO_NUM_20
#define LED_ALERT_PIN           GPIO_NUM_10

#define DEFAULT_TEMP_THRESHOLD  32.0f
#define DEFAULT_HUM_THRESHOLD   80.0f

typedef struct {
    float temperature;
    float humidity;
    bool valid;
    int64_t timestamp_us;
} env_reading_t;

void app_driver_init(void);
env_reading_t app_driver_read_env(void);
void app_driver_set_buzzer(bool buzzer_on);
void app_driver_set_outputs(bool alert_active, bool muted, bool status_led_on, bool manual_buzzer_on);
void app_driver_update_oled(const env_reading_t *reading, bool alert_active, bool muted, bool wifi_ok);
void app_driver_trigger_rehandshake_prov(void);