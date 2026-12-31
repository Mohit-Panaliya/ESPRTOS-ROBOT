/*
 * ESPRTOS-ROBOT — ESP-IDF application entry (Phase 1 scaffold).
 *
 * Task structure per docs/ARCHITECTURE.md; all protocol/safety logic lives
 * in the portable esprtos_core component (proven in firmware/host_sim).
 *
 * Phase 1 transport is UART0 (also the log console) so the bench protocol
 * in docs/PROTOCOL.md can be exercised from a serial monitor before the
 * TinyUSB-CDC and BLE transports are wired. The HAL functions below are
 * the PINOUT.md bring-up points: PWM/PCNT/ADC/sonar drivers land here
 * during hardware Phase 1-2, behind the know-good core.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esprtos.h"

static const char *TAG = "esprtos";
static esprtos_t core;

/* TB6612 STBY per docs/PINOUT.md */
#define PIN_TB6612_STBY GPIO_NUM_4

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void uart_tx(void *ctx, const char *line)
{
    (void)ctx;
    uart_write_bytes(UART_NUM_0, line, strlen(line));
    uart_write_bytes(UART_NUM_0, "\n", 1);
}

/* ---- HAL stubs: filled in during hardware bring-up (docs/PINOUT.md) ---- */

static float hal_read_battery_v(void)
{
    /* TODO(Phase 2): ADC1_CH0 (GPIO1) via divider 100k/10k, moving average. */
    return 12.0f;
}

static int32_t hal_read_sonar_cm(void)
{
    /* TODO(Phase 2): HC-SR04 trig GPIO10 / echo GPIO11 (divider), timeout=300+. */
    return 999;
}

static void hal_read_encoders(int32_t *l_rpm, int32_t *r_rpm)
{
    /* TODO(Phase 2): PCNT units on GPIO38/39 (L) and GPIO40/41 (R). */
    *l_rpm = 0;
    *r_rpm = 0;
}

static bool hal_read_bumper(void)
{
    /* TODO(Phase 2): GPIO18 to GND with pull-up. */
    return false;
}

static void hal_apply_outputs(const esprtos_outputs_t *out)
{
    /* TODO(Phase 2): LEDC PWM for TB6612 (GPIO5/15) + direction GPIOs,
     * PCA9685 over I2C (GPIO8/9) for arm servos, indicator/LED GPIOs. */
    gpio_set_level(PIN_TB6612_STBY, out->driver_enable ? 1 : 0);
}

/* ---- tasks ---- */

/* Link task (core 1): transport bytes -> core parser. */
static void link_task(void *arg)
{
    uint8_t buf[128];
    (void)arg;
    for (;;) {
        int n = uart_read_bytes(UART_NUM_0, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (n > 0) {
            esprtos_feed(&core, (const char *)buf, (size_t)n, now_ms(), uart_tx, NULL);
        }
    }
}

/* Control task (core 0, realtime): 50 Hz tick around the core. */
static void control_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(20);
    TickType_t last_wake = xTaskGetTickCount();
    (void)arg;
    for (;;) {
        esprtos_inputs_t in;
        memset(&in, 0, sizeof(in));
        in.battery_v = hal_read_battery_v();
        in.sonar_cm = hal_read_sonar_cm();
        hal_read_encoders(&in.wheel_l_rpm, &in.wheel_r_rpm);
        in.bumper = hal_read_bumper();
        in.joint_feedback_valid = false; /* v1 MG996R; true in v1.1 (STS3215) */

        esprtos_tick(&core, &in, now_ms(), uart_tx, NULL);
        hal_apply_outputs(esprtos_get_outputs(&core));

        vTaskDelayUntil(&last_wake, period);
    }
}

/* Device-profile persistence in NVS: the flashed firmware knows which
 * device it is (body, parts, limits, battery) across reboots; the Android
 * app adjusts it at runtime via the k<name>=<value> protocol. */
static bool nvs_load(void *ctx, esprtos_profile_t *out)
{
    nvs_handle_t h;
    size_t len = sizeof(*out);
    esp_err_t err;
    (void)ctx;
    if (nvs_open("esprtos", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    err = nvs_get_blob(h, "profile", out, &len);
    nvs_close(h);
    return err == ESP_OK && len == sizeof(*out);
}

static void nvs_save(void *ctx, const esprtos_profile_t *p)
{
    nvs_handle_t h;
    (void)ctx;
    if (nvs_open("esprtos", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (nvs_set_blob(h, "profile", p, sizeof(*p)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

void app_main(void)
{
    esprtos_config_t cfg;

    uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(UART_NUM_0, 2048, 0, 0, NULL, 0);
    uart_param_config(UART_NUM_0, &uart_cfg);

    gpio_config_t stby = {
        .pin_bit_mask = 1ULL << PIN_TB6612_STBY,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&stby);
    gpio_set_level(PIN_TB6612_STBY, 0);

    {
        esp_err_t nerr = nvs_flash_init();
        if (nerr == ESP_ERR_NVS_NO_FREE_PAGES || nerr == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            nerr = nvs_flash_init();
        }
        ESP_ERROR_CHECK(nerr);
    }
    esprtos_default_config(&cfg);
    esprtos_init_ex(&core, &cfg, NULL, nvs_load, nvs_save, NULL);
    ESP_LOGI(TAG, "device %s body=%s", core.profile.name,
             core.profile.body == ESPRTOS_BODY_ROVER_ARM ? "rover_arm" : "(see d)");

    ESP_LOGI(TAG, "ESPRTOS-ROBOT boot, mode=%s (bench/serial transport)",
             esprtos_mode_name(core.mode));

    xTaskCreatePinnedToCore(link_task, "link", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 6, NULL, 0);
}
