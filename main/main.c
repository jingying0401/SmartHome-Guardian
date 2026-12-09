#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "lwip/ip4_addr.h"
#include "ssd1306.h"
#include "nvs_flash.h"
#include "esp_rmaker_core.h"
#include "esp_rmaker_standard_devices.h"
#include "esp_rmaker_standard_params.h"
#include "esp_rmaker_utils.h"
#include "app_network.h"
#include "app_insights.h"
#include "esp_rmaker_ota.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <string.h>

// ================= GPIO MAPPING =================

#define SERVO_GPIO   GPIO_NUM_0
#define LIGHT_LED    GPIO_NUM_1
#define PIR_LED    GPIO_NUM_2
#define DHT_GPIO     GPIO_NUM_3
#define BUZZER_GPIO  GPIO_NUM_4
#define BUTTON_GPIO  GPIO_NUM_5
#define PIR_GPIO     GPIO_NUM_6
#define MAGNET_GPIO  GPIO_NUM_10

#define I2C_MASTER_SDA_IO 9
#define I2C_MASTER_SCL_IO 8
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 100000
#define OLED_ADDR 0x3C

// ================= TIMING =================

#define DHT_INTERVAL_MS    2500
#define HIGH_TEMP_C 36.0f
#define FIRE_ON_C 40.0f
#define FIRE_CLEAR_C 38.0f
#define PIR_WARMUP_MS      60000
#define OLED_INTERVAL_MS   500
#define LIGHT_HOLD_MS      30000
#define BUTTON_DEBOUNCE_MS 50
#define MAGNET_DEBOUNCE_MS 50

// ================= SERVO =================

#define SERVO_FREQ       50
#define SERVO_PERIOD_US  20000
#define SERVO_DUTY_MAX   16384

#define SERVO_LOCK_US    1000
#define SERVO_UNLOCK_US  2000

static const char *TAG = "SmartHome";

static ssd1306_handle_t oled = NULL;

static float temperature = 0.0f;
static float humidity = 0.0f;

static bool dht_valid = false;
static bool door_locked = true;
static bool door_open = false;
static bool alarm_active = false;
static bool fire_active = false, high_temp = false;
static SemaphoreHandle_t state_mutex;
static bool display_motion, display_ready, display_light;
static int64_t system_start;
static bool wifi_online;

static void network_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        wifi_online = false;
        xSemaphoreGive(state_mutex);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = data;
        esp_netif_dns_info_t dns = {0};
        dns.ip.type = ESP_IPADDR_TYPE_V4;
        dns.ip.u_addr.ip4.addr = ESP_IP4TOADDR(8, 8, 8, 8);
        esp_err_t a = esp_netif_set_dns_info(event->esp_netif, ESP_NETIF_DNS_MAIN, &dns);
        dns.ip.u_addr.ip4.addr = ESP_IP4TOADDR(1, 1, 1, 1);
        esp_err_t b = esp_netif_set_dns_info(event->esp_netif, ESP_NETIF_DNS_BACKUP, &dns);
        esp_err_t ps = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "Network tuning: DNS main=%s backup=%s power save=%s",
                 esp_err_to_name(a), esp_err_to_name(b), esp_err_to_name(ps));
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        wifi_online = true;
        xSemaphoreGive(state_mutex);
    }
}


// ================= GPIO INITIALIZATION =================

static void init_gpio(void)
{
    gpio_config_t output_conf = {
        .pin_bit_mask =
            (1ULL << LIGHT_LED) |
            (1ULL << PIR_LED) |
            (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&output_conf));

    gpio_set_level(LIGHT_LED, 0);
    gpio_set_level(PIR_LED, 0);
    gpio_set_level(BUZZER_GPIO, 0);

    // Active-low push button
    gpio_reset_pin(BUTTON_GPIO);
    gpio_set_direction(BUTTON_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_GPIO, GPIO_PULLUP_ONLY);

    // PIR sensor
    gpio_reset_pin(PIR_GPIO);
    gpio_set_direction(PIR_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIR_GPIO, GPIO_PULLDOWN_ONLY);

    // DHT22
    gpio_reset_pin(DHT_GPIO);
    gpio_set_direction(DHT_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(DHT_GPIO, GPIO_PULLUP_ONLY);

    // Magnet detector
    // LOW  = Magnet near = Door closed
    // HIGH = Magnet away = Door open
    gpio_reset_pin(MAGNET_GPIO);
    gpio_set_direction(MAGNET_GPIO, GPIO_MODE_INPUT);
    gpio_set_pull_mode(MAGNET_GPIO, GPIO_PULLUP_ONLY);

    ESP_LOGI(TAG, "GPIO initialized");
}

// ================= SERVO CONTROL =================

static void servo_set_pulse(uint32_t pulse_us)
{
    uint32_t duty =
        pulse_us * SERVO_DUTY_MAX /
        SERVO_PERIOD_US;

    ESP_ERROR_CHECK(ledc_set_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_0,
        duty));

    ESP_ERROR_CHECK(ledc_update_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_0));
}

static void set_door_lock(bool locked)
{
    servo_set_pulse(
        locked ? SERVO_LOCK_US : SERVO_UNLOCK_US);

    door_locked = locked;

    ESP_LOGI(TAG, "Lock command: %s",
             locked ? "LOCKED" : "UNLOCKED");
}

static void init_servo(void)
{
    gpio_reset_pin(SERVO_GPIO);

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .freq_hz = SERVO_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = SERVO_LOCK_US * SERVO_DUTY_MAX /
                SERVO_PERIOD_US,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&channel));

    set_door_lock(true);

    ESP_LOGI(TAG, "Servo initialized on GPIO0");
}

// ================= OLED INITIALIZATION =================

static void init_oled(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };

    ESP_ERROR_CHECK(i2c_param_config(
        I2C_MASTER_NUM, &conf));

    ESP_ERROR_CHECK(i2c_driver_install(
        I2C_MASTER_NUM,
        I2C_MODE_MASTER, 0, 0, 0));

    vTaskDelay(pdMS_TO_TICKS(200));

    oled = ssd1306_create(
        I2C_MASTER_NUM, OLED_ADDR);

    if (oled == NULL)
    {
        ESP_LOGE(TAG, "OLED creation failed");
        return;
    }

    ssd1306_init(oled);
    ssd1306_clear_screen(oled, 0x00);
    ssd1306_refresh_gram(oled);

    ESP_LOGI(TAG, "OLED initialized");
}

// ================= OLED DISPLAY =================

static void update_oled(
    bool motion,
    bool pir_ready,
    bool light_on)
{
    if (oled == NULL)
        return;

    char line1[32], line2[32], line3[32], line4[32];
    static char previous[4][17] = {{0}};
    xSemaphoreTake(state_mutex, portMAX_DELAY);
    snprintf(line1, sizeof(line1), "SMART HOME");
    if (dht_valid) {
        snprintf(line2, sizeof(line2), "Temp: %.1f C", temperature);
        snprintf(line3, sizeof(line3), "Hum: %.1f%%", humidity);
    } else {
        snprintf(line2, sizeof(line2), "Sensor: Wait");
        snprintf(line3, sizeof(line3), "No reading");
    }
    if (fire_active) {
        snprintf(line1, sizeof(line1), "! FIRE WARNING");
        snprintf(line3, sizeof(line3), "HEAT DETECTED");
        snprintf(line4, sizeof(line4), "ALARM ACTIVE");
    } else if (alarm_active) {
        snprintf(line1, sizeof(line1), "! SECURITY ALERT");
        snprintf(line2, sizeof(line2), "Door: Open");
        snprintf(line3, sizeof(line3), "Lock: Engaged");
        snprintf(line4, sizeof(line4), "ALARM ACTIVE");
    } else if (high_temp) {
        snprintf(line1, sizeof(line1), "! HEAT WARNING");
        snprintf(line4, sizeof(line4), "Check room");
    } else if (!wifi_online) {
        snprintf(line4, sizeof(line4), "WiFi: Offline");
    } else if (!pir_ready) {
        snprintf(line4, sizeof(line4), "PIR: Warming");
    } else if (motion) {
        snprintf(line4, sizeof(line4), "Motion Detected");
    } else if (light_on) {
        snprintf(line4, sizeof(line4), "Outdoor: Hold");
    } else {
        snprintf(line4, sizeof(line4), "%s | %s",
                 door_locked ? "LOCK" : "UNLOCK",
                 door_open ? "OPEN" : "CLOSED");
    }
    xSemaphoreGive(state_mutex);
    char padded[4][17];
    snprintf(padded[0], sizeof(padded[0]), "%-16.16s", line1);
    snprintf(padded[1], sizeof(padded[1]), "%-16.16s", line2);
    snprintf(padded[2], sizeof(padded[2]), "%-16.16s", line3);
    snprintf(padded[3], sizeof(padded[3]), "%-16.16s", line4);
    if (memcmp(previous, padded, sizeof(previous)) == 0) return;
    memcpy(previous, padded, sizeof(previous));
    ssd1306_draw_string(oled, 0, 0,
        (const uint8_t *)padded[0], 16, 1);

    ssd1306_draw_string(oled, 0, 16,
        (const uint8_t *)padded[1], 16, 1);

    ssd1306_draw_string(oled, 0, 32,
        (const uint8_t *)padded[2], 16, 1);

    ssd1306_draw_string(oled, 0, 48,
        (const uint8_t *)padded[3], 16, 1);

    ssd1306_refresh_gram(oled);
}

// ================= DHT22 =================

static int wait_level(int level, int timeout_us)
{
    int64_t start = esp_timer_get_time();

    while (gpio_get_level(DHT_GPIO) == level)
    {
        if (esp_timer_get_time() - start >= timeout_us)
            return -1;
    }

    return (int)(esp_timer_get_time() - start);
}

static bool read_dht22(float *temp, float *hum)
{
    uint8_t data[5] = {0};

    gpio_set_level(DHT_GPIO, 0);
    gpio_set_direction(DHT_GPIO, GPIO_MODE_OUTPUT_OD);

    vTaskDelay(pdMS_TO_TICKS(20));

    gpio_set_direction(DHT_GPIO, GPIO_MODE_INPUT);

    if (wait_level(1, 150) < 0)
        return false;

    if (wait_level(0, 150) < 0)
        return false;

    if (wait_level(1, 150) < 0)
        return false;

    for (int i = 0; i < 40; i++)
    {
        if (wait_level(0, 120) < 0)
            return false;

        int high_time = wait_level(1, 120);

        if (high_time < 0)
            return false;

        data[i / 8] <<= 1;

        if (high_time > 40)
            data[i / 8] |= 1;
    }

    uint8_t checksum =
        data[0] + data[1] + data[2] + data[3];

    if (checksum != data[4])
        return false;

    uint16_t raw_humidity =
        ((uint16_t)data[0] << 8) | data[1];

    uint16_t raw_temperature =
        ((uint16_t)(data[2] & 0x7F) << 8)
        | data[3];

    *hum = raw_humidity / 10.0f;
    *temp = raw_temperature / 10.0f;

    if (data[2] & 0x80)
        *temp = -*temp;

    return true;
}

// ================= RAINMAKER =================
static esp_rmaker_param_t *p_light, *p_auto, *p_lock, *p_door,
    *p_motion, *p_alarm, *p_temp, *p_hum, *p_fire, *p_high_temp;
static bool auto_light = true, manual_light = false;
static QueueHandle_t commands;
typedef struct { int kind; bool value; } command_t;
static void report(esp_rmaker_param_t *p, bool value)
{
    esp_rmaker_param_update_and_report(p, esp_rmaker_bool(value));
}
static void send_alert(const char *message)
{
    esp_err_t err = esp_rmaker_raise_alert(message);
    if (err == ESP_OK) ESP_LOGI(TAG, "Alert submitted: %s", message);
    else ESP_LOGW(TAG, "Alert failed: %s", esp_err_to_name(err));
}
static void temperature_alert(const char *label, float value)
{
    char message[ESP_RMAKER_MAX_ALERT_LEN + 1];
    snprintf(message, sizeof(message), "%s: %.1f C",
        label, value);
    send_alert(message);
}
static esp_err_t write_cb(const esp_rmaker_device_t *device,
    const esp_rmaker_param_t *param, const esp_rmaker_param_val_t val,
    void *priv, esp_rmaker_write_ctx_t *ctx)
{
    command_t cmd = {0, val.val.b};
    if (param == p_light) cmd.kind = 1;
    else if (param == p_auto) cmd.kind = 2;
    else if (param == p_lock) cmd.kind = 3;
    else return ESP_ERR_INVALID_ARG;
    ESP_LOGI(TAG, "RainMaker command: kind=%d value=%d", cmd.kind, cmd.value);
    return xQueueSend(commands, &cmd, 0) == pdTRUE ? ESP_OK : ESP_FAIL;
}
static esp_rmaker_param_t *add_switch(esp_rmaker_node_t *node,
    const char *name, bool initial)
{
    esp_rmaker_device_t *d = esp_rmaker_switch_device_create(name, NULL, initial);
    esp_rmaker_device_add_cb(d, write_cb, NULL);
    esp_rmaker_node_add_device(node, d);
    return esp_rmaker_device_get_param_by_name(d, ESP_RMAKER_DEF_POWER_NAME);
}
static esp_rmaker_param_t *add_status(esp_rmaker_node_t *node,
    const char *name, esp_rmaker_param_val_t value, const char *type)
{
    esp_rmaker_device_t *d = esp_rmaker_device_create(name, NULL, NULL);
    esp_rmaker_param_t *p = esp_rmaker_param_create(name, type, value,
        PROP_FLAG_READ);
    esp_rmaker_device_add_param(d, p);
    esp_rmaker_device_assign_primary_param(d, p);
    esp_rmaker_node_add_device(node, d);
    return p;
}
static void security_task(void *arg)
{
    int64_t start = system_start;
    int64_t last_motion = -LIGHT_HOLD_MS, magnet_change = start, held = -1;
    bool raw_magnet = door_open, previous_motion = false, light_on = false, pir_light_on = false;
    bool reset_triggered = false;
    while (1) {
        int64_t now = esp_timer_get_time()/1000;
        bool motion_changed = false, door_changed = false, auto_changed = false;
        bool lock_report = false, light_changed = false, alarm_changed = false;
        bool request_reset = false;
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        bool pir_ready = now-start >= PIR_WARMUP_MS;
        bool motion = pir_ready && gpio_get_level(PIR_GPIO);
        if (motion) last_motion = now;
        if (motion != previous_motion) {
            previous_motion = motion;
            motion_changed = true;
        }
        bool raw = gpio_get_level(MAGNET_GPIO);
        if (raw != raw_magnet) { raw_magnet = raw; magnet_change = now; }
        if (now-magnet_change >= MAGNET_DEBOUNCE_MS && door_open != raw_magnet) {
            door_open = raw_magnet;
            door_changed = true;
        }
        command_t cmd;
        while (xQueueReceive(commands, &cmd, 0) == pdTRUE) {
            if (cmd.kind == 1) {
                manual_light = cmd.value;
            } else if (cmd.kind == 2) {
                auto_light = cmd.value;
                auto_changed = true;
            } else if (cmd.kind == 3) {
                if (cmd.value && door_open) ESP_LOGW(TAG, "Close door before locking");
                else if (door_locked != cmd.value) set_door_lock(cmd.value);
                lock_report = true;
            }
        }
        bool next_light = manual_light;
        pir_light_on = auto_light && pir_ready && (now-last_motion < LIGHT_HOLD_MS);
        gpio_set_level(PIR_LED, pir_light_on);
        if (next_light != light_on) {
            light_on = next_light;
            gpio_set_level(LIGHT_LED, light_on);
            light_changed = true;
        }
        bool alarm = door_locked && door_open;
        if (alarm != alarm_active) {
            alarm_active = alarm;
            alarm_changed = true;
            ESP_LOGW(TAG, "Alarm: %s", alarm_active ? "ACTIVE" : "CLEAR");
        }

        if (gpio_get_level(BUTTON_GPIO) == 0) {
            if (held < 0) held = now;
            if (!reset_triggered && now-held >= 5000) {
                reset_triggered = true;
                ESP_LOGW(TAG, "Wi-Fi reset triggered");
                request_reset = true;
            }
        } else { held = -1; reset_triggered = false; }
        gpio_set_level(BUZZER_GPIO, fire_active || (alarm_active && ((now/300)%2 == 0)));
        display_motion = motion;
        display_ready = pir_ready;
        display_light = pir_light_on;
        xSemaphoreGive(state_mutex);
        if (motion_changed) esp_rmaker_param_update_and_report(p_motion, esp_rmaker_str(motion ? "Active" : "None"));
        if (door_changed) esp_rmaker_param_update_and_report(p_door, esp_rmaker_str(door_open ? "Open" : "Closed"));
        if (auto_changed) report(p_auto, auto_light);
        if (lock_report) report(p_lock, door_locked);
        if (light_changed) report(p_light, light_on);
        if (alarm_changed) {
            esp_rmaker_param_update_and_report(p_alarm, esp_rmaker_str(alarm_active ? "Alert" : "Clear"));
            if (alarm_active) send_alert("Security Alert! Unauthorized door opening detected.");
        }
        if (request_reset) {
            esp_err_t err = esp_rmaker_wifi_reset(0, 3);
            if (err != ESP_OK) ESP_LOGE(TAG, "Reset failed: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
static void sensor_task(void *arg)
{
    int64_t last_report = -10000;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(DHT_INTERVAL_MS));
        float t, h;
        bool valid = read_dht22(&t, &h);
        int64_t now = esp_timer_get_time()/1000;
        bool changed_high = false, changed_fire = false;
        bool next_high = false, next_fire = false;
        float warning_temp = 0;
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        dht_valid = valid;
        if (valid) {
            temperature = t;
            humidity = h;
            warning_temp = t;
            next_high = warning_temp >= HIGH_TEMP_C;
            next_fire = fire_active ? warning_temp >= FIRE_CLEAR_C : warning_temp >= FIRE_ON_C;
            changed_high = next_high != high_temp;
            changed_fire = next_fire != fire_active;
            high_temp = next_high;
            fire_active = next_fire;
        }
        xSemaphoreGive(state_mutex);
        if (changed_high) {
            esp_rmaker_param_update_and_report(p_high_temp, esp_rmaker_str(next_high ? "High" : "OK"));
            if (next_high && !next_fire) temperature_alert("Warning! High indoor temperature", warning_temp);
        }
        if (changed_fire) {
            esp_rmaker_param_update_and_report(p_fire, esp_rmaker_str(next_fire ? "Fire" : "Safe"));
            if (next_fire) temperature_alert("Fire Warning! Potential fire hazard", warning_temp);
            ESP_LOGW(TAG, "Fire warning: %s", next_fire ? "ACTIVE" : "CLEAR");
        }
        if (valid && now-last_report >= 10000) {
            last_report = now;
            esp_rmaker_param_update_and_report(p_temp, esp_rmaker_float(t));
            esp_rmaker_param_update_and_report(p_hum, esp_rmaker_float(h));
            ESP_LOGI(TAG, "Temp %.1f C | Hum %.1f%%", t, h);
        }
    }
}
static void display_task(void *arg)
{
    while (1) {
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        bool motion = display_motion, ready = display_ready, light = display_light;
        xSemaphoreGive(state_mutex);
        update_oled(motion, ready, light);
        vTaskDelay(pdMS_TO_TICKS(OLED_INTERVAL_MS));
    }
}
void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    init_gpio();
    init_oled();
    init_servo();
    door_open = gpio_get_level(MAGNET_GPIO);
    alarm_active = door_locked && door_open;
    commands = xQueueCreate(12, sizeof(command_t));
    configASSERT(commands);
    state_mutex = xSemaphoreCreateMutex();
    configASSERT(state_mutex);
    app_network_init();
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, network_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, network_event, NULL));
    esp_rmaker_config_t config = {.enable_time_sync = true};
    esp_rmaker_node_t *node = esp_rmaker_node_init(&config,
        "SmartHome Guardian", "Smart Home");
    configASSERT(node);
    p_light = add_switch(node, "Smart Light", false);
    p_auto = add_switch(node, "Auto Lighting", true);
    p_lock = add_switch(node, "Door Lock", door_locked);
    p_door = add_status(node, "Door Status", esp_rmaker_str(door_open ? "Open" : "Closed"), NULL);
    p_motion = add_status(node, "Motion Detected", esp_rmaker_str("None"), NULL);
    p_alarm = add_status(node, "Security Alarm", esp_rmaker_str(alarm_active ? "Alert" : "Clear"), NULL);
    p_temp = add_status(node, "Temperature C", esp_rmaker_float(0), "esp.param.temperature");
    p_hum = add_status(node, "Humidity %", esp_rmaker_float(0), NULL);
    p_fire = add_status(node, "Fire Alarm", esp_rmaker_str("Safe"), NULL);
    p_high_temp = add_status(node, "High Temperature", esp_rmaker_str("OK"), NULL);
    esp_err_t insights_err = app_insights_enable();
    if (insights_err != ESP_OK) {
        ESP_LOGW("INSIGHTS", "Initialization returned %s", esp_err_to_name(insights_err));
    } else {
        ESP_LOGI("INSIGHTS", "Initialization requested successfully");
    }

    esp_rmaker_ota_config_t ota_config = {
        .server_cert = ESP_RMAKER_OTA_DEFAULT_SERVER_CERT,
    };
    esp_err_t ota_err = esp_rmaker_ota_enable(&ota_config, OTA_USING_TOPICS);
    if (ota_err == ESP_OK) {
        ESP_LOGI("OTA", "RainMaker OTA enabled");
    } else {
        ESP_LOGE("OTA", "OTA enable failed: %s", esp_err_to_name(ota_err));
    }

    ESP_ERROR_CHECK(esp_rmaker_start());
    ESP_ERROR_CHECK(app_network_start(POP_TYPE_MAC));
    system_start = esp_timer_get_time()/1000;
    BaseType_t result;
    result = xTaskCreate(security_task, "security", 4096, NULL, 5, NULL);
    configASSERT(result == pdPASS);
    result = xTaskCreate(sensor_task, "environment", 4096, NULL, 3, NULL);
    configASSERT(result == pdPASS);
    result = xTaskCreate(display_task, "oled_display", 4096, NULL, 2, NULL);
    configASSERT(result == pdPASS);
    ESP_LOGI(TAG, "FreeRTOS application tasks started: security=5 environment=3 oled=2");
}
