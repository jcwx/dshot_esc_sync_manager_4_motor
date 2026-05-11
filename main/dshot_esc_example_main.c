/*
 * ESP32-S3 Four-Motor DShot ESC Controller with RC PWM Input
 *
 * SPDX-FileCopyrightText: 2026 dshot_esc_sync_manager_4_motor contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Portions derived from Espressif ESP-IDF examples.
 * Original example code: Unlicense OR CC0-1.0
 *
 * This program reads RC PWM throttle input and outputs synchronized DShot
 * signals to four ESCs. Supports forward/reverse via AM32 3D mode, failsafe,
 * and slew-rate limiting.
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "dshot_esc_encoder.h"
#include "hal/rmt_types.h"
#include <stdbool.h>
#include <stdint.h>

#if CONFIG_IDF_TARGET_ESP32H2
#define DSHOT_ESC_RESOLUTION_HZ 32000000 // 32MHz resolution, DSHot protocol needs a relative high resolution
#else
#define DSHOT_ESC_RESOLUTION_HZ 40000000
#endif

#define RC_PWM_RESOLUTION_HZ          1000000
#define RC_PWM_RX_GPIO_NUM            8

#define RC_PWM_MIN_US                 900
#define RC_PWM_NEUTRAL_US             1500
#define RC_PWM_MAX_US                 2100
#define RC_PWM_DEADBAND_US            75
#define RC_PWM_REVERSE_THRESHOLD_US   (RC_PWM_NEUTRAL_US - RC_PWM_DEADBAND_US)
#define RC_PWM_RX_IDLE_NS             3000000
#define RC_PWM_FAILSAFE_TIMEOUT_MS    500

#define STATUS_LOG_INTERVAL_MS        250

#define DSHOT_BAUD_RATE               600000
#define DSHOT_POST_DELAY_US           50
#define DSHOT_THROTTLE_STOP           0
#define DSHOT_THROTTLE_MIN            110
#define DSHOT_THROTTLE_TEST_MAX       300

#define DSHOT_3D_NEUTRAL              1048
#define DSHOT_REVERSE_MIN             1200
#define DSHOT_REVERSE_TEST_MAX        1300
#define DSHOT_REVERSE_SLEW_STEP       15
#define REVERSE_ARM_TIME_MS           300

#define DSHOT_PROBE_MODE              0
#define DSHOT_PROBE_STEP_MS           2000
#define DSHOT_PROBE_STOP_MS           2000

#define ESC_COUNT                     4

typedef enum {
    DRIVE_STATE_FAILSAFE,
    DRIVE_STATE_STOP,
    DRIVE_STATE_FORWARD,
    DRIVE_STATE_BRAKE_REVERSE,
    DRIVE_STATE_REVERSE,
} drive_state_t;

static const char *TAG = "rc_dshot";

static const int tx_gpio_number[ESC_COUNT] = {17, 18, 6, 7};

static int16_t s_rc_throttle_us = RC_PWM_NEUTRAL_US;
static TickType_t s_last_valid_rc_pulse_tick = 0;

static int16_t map_rc_pwm_to_dshot(int16_t pulse_width_us)
{
    if (pulse_width_us <= (RC_PWM_NEUTRAL_US + RC_PWM_DEADBAND_US)) {
        return DSHOT_THROTTLE_STOP;
    }

    if (pulse_width_us > RC_PWM_MAX_US) {
        pulse_width_us = RC_PWM_MAX_US;
    }

    int32_t input_span = RC_PWM_MAX_US - (RC_PWM_NEUTRAL_US + RC_PWM_DEADBAND_US);
    int32_t output_span = DSHOT_THROTTLE_TEST_MAX - DSHOT_THROTTLE_MIN;
    int32_t input_value = pulse_width_us - (RC_PWM_NEUTRAL_US + RC_PWM_DEADBAND_US);

    return DSHOT_THROTTLE_MIN + (input_value * output_span) / input_span;
}

static int16_t map_rc_pwm_to_reverse_dshot(int16_t pulse_width_us)
{
    if (pulse_width_us >= RC_PWM_REVERSE_THRESHOLD_US) {
        return DSHOT_THROTTLE_STOP;
    }

    if (pulse_width_us < RC_PWM_MIN_US) {
        pulse_width_us = RC_PWM_MIN_US;
    }

    int32_t input_span = RC_PWM_REVERSE_THRESHOLD_US - RC_PWM_MIN_US;
    int32_t output_span = DSHOT_REVERSE_TEST_MAX - DSHOT_REVERSE_MIN;
    int32_t input_value = RC_PWM_REVERSE_THRESHOLD_US - pulse_width_us;

    return DSHOT_REVERSE_MIN + (input_value * output_span) / input_span;
}

static const char *get_drive_state_text(drive_state_t drive_state)
{
    switch (drive_state) {
    case DRIVE_STATE_FAILSAFE:
        return "FAILSAFE";
    case DRIVE_STATE_STOP:
        return "STOP";
    case DRIVE_STATE_FORWARD:
        return "FORWARD";
    case DRIVE_STATE_BRAKE_REVERSE:
        return "BRAKE_REVERSE";
    case DRIVE_STATE_REVERSE:
        return "REVERSE";
    default:
        return "UNKNOWN";
    }
}

static int16_t apply_dshot_slew_limit(int16_t current_dshot, int16_t target_dshot, drive_state_t drive_state)
{
    if (drive_state == DRIVE_STATE_FAILSAFE ||
        drive_state == DRIVE_STATE_STOP ||
        drive_state == DRIVE_STATE_BRAKE_REVERSE) {
        return DSHOT_THROTTLE_STOP;
    }

    if (drive_state == DRIVE_STATE_FORWARD) {
        if (current_dshot <= DSHOT_THROTTLE_STOP || current_dshot >= DSHOT_3D_NEUTRAL) {
            return target_dshot;
        }

        return target_dshot;
    }

    if (drive_state == DRIVE_STATE_REVERSE) {
        if (current_dshot < DSHOT_3D_NEUTRAL || current_dshot > DSHOT_REVERSE_TEST_MAX) {
            current_dshot = DSHOT_3D_NEUTRAL;
        }

        if (target_dshot < DSHOT_3D_NEUTRAL) {
            target_dshot = DSHOT_3D_NEUTRAL;
        }

        int16_t delta = target_dshot - current_dshot;

        if (delta > DSHOT_REVERSE_SLEW_STEP) {
            return current_dshot + DSHOT_REVERSE_SLEW_STEP;
        }

        if (delta < -DSHOT_REVERSE_SLEW_STEP) {
            return current_dshot - DSHOT_REVERSE_SLEW_STEP;
        }

        return target_dshot;
    }

    return DSHOT_THROTTLE_STOP;
}

static bool parse_rc_pwm_pulse(rmt_symbol_word_t *symbols, size_t symbol_num, uint32_t *pulse_width_us)
{
    for (size_t i = 0; i < symbol_num; i++) {
        if (symbols[i].level0 == 1 &&
            symbols[i].duration0 >= RC_PWM_MIN_US &&
            symbols[i].duration0 <= RC_PWM_MAX_US) {
            *pulse_width_us = symbols[i].duration0;
            return true;
        }

        if (symbols[i].level1 == 1 &&
            symbols[i].duration1 >= RC_PWM_MIN_US &&
            symbols[i].duration1 <= RC_PWM_MAX_US) {
            *pulse_width_us = symbols[i].duration1;
            return true;
        }
    }

    return false;
}

static bool rmt_rx_done_callback(rmt_channel_handle_t channel,
                                 const rmt_rx_done_event_data_t *edata,
                                 void *user_data)
{
    BaseType_t high_task_wakeup = pdFALSE;
    QueueHandle_t receive_queue = (QueueHandle_t)user_data;

    xQueueSendFromISR(receive_queue, edata, &high_task_wakeup);

    return high_task_wakeup == pdTRUE;
}

static void restart_dshot_outputs(rmt_channel_handle_t tx_channels[ESC_COUNT])
{
    for (int i = 0; i < ESC_COUNT; i++) {
        ESP_ERROR_CHECK(rmt_disable(tx_channels[i]));
    }

    for (int i = 0; i < ESC_COUNT; i++) {
        ESP_ERROR_CHECK(rmt_enable(tx_channels[i]));
    }
}

static void transmit_dshot_to_all(rmt_channel_handle_t tx_channels[ESC_COUNT],
                                  rmt_encoder_handle_t dshot_encoder,
                                  dshot_esc_throttle_t *throttle,
                                  const rmt_transmit_config_t *tx_config)
{
    for (int i = 0; i < ESC_COUNT; i++) {
        ESP_ERROR_CHECK(rmt_transmit(tx_channels[i], dshot_encoder, throttle, sizeof(*throttle), tx_config));
    }

    restart_dshot_outputs(tx_channels);
}

static void run_dshot_probe(rmt_channel_handle_t tx_channels[ESC_COUNT],
                            rmt_encoder_handle_t dshot_encoder,
                            dshot_esc_throttle_t *throttle,
                            const rmt_transmit_config_t *tx_config)
{
    const int16_t probe_values[] = {
        0,
        110,
        0,
        300,
        0,
        1048,
        0,
        1200,
        0,
    };

    const size_t probe_count = sizeof(probe_values) / sizeof(probe_values[0]);

    ESP_LOGW(TAG, "DShot probe mode enabled. Receiver input is ignored.");

    for (size_t i = 0; i < probe_count; i++) {
        throttle->throttle = probe_values[i];

        printf("DShot probe: value=%d\r\n", throttle->throttle);
        transmit_dshot_to_all(tx_channels, dshot_encoder, throttle, tx_config);

        uint32_t delay_ms = throttle->throttle == DSHOT_THROTTLE_STOP
                                ? DSHOT_PROBE_STOP_MS
                                : DSHOT_PROBE_STEP_MS;

        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    throttle->throttle = DSHOT_THROTTLE_STOP;
    printf("DShot probe complete. Holding DShot 0.\r\n");

    while (1) {
        transmit_dshot_to_all(tx_channels, dshot_encoder, throttle, tx_config);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Create RC PWM RX channel on GPIO%d", RC_PWM_RX_GPIO_NUM);

    rmt_rx_channel_config_t rx_channel_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RC_PWM_RESOLUTION_HZ,
        .mem_block_symbols = 64,
        .gpio_num = RC_PWM_RX_GPIO_NUM,
    };

    rmt_channel_handle_t rx_channel = NULL;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_channel_cfg, &rx_channel));

    ESP_LOGI(TAG, "Register RX done callback");

    QueueHandle_t receive_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    assert(receive_queue);

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = rmt_rx_done_callback,
    };

    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx_channel, &cbs, receive_queue));

    rmt_receive_config_t receive_config = {
        .signal_range_min_ns = 1250,
        .signal_range_max_ns = RC_PWM_RX_IDLE_NS,
    };

    ESP_LOGI(TAG, "Create %d DShot TX channels", ESC_COUNT);

    rmt_channel_handle_t tx_channels[ESC_COUNT] = {NULL};

    for (int i = 0; i < ESC_COUNT; i++) {
        rmt_tx_channel_config_t tx_chan_config = {
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .gpio_num = tx_gpio_number[i],
            .mem_block_symbols = 48,
            .resolution_hz = DSHOT_ESC_RESOLUTION_HZ,
            .trans_queue_depth = 10,
        };

        ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, &tx_channels[i]));
    }

    ESP_LOGI(TAG, "Enable DShot TX channels");

    for (int i = 0; i < ESC_COUNT; i++) {
        ESP_ERROR_CHECK(rmt_enable(tx_channels[i]));
    }

    ESP_LOGI(TAG, "Install DShot sync manager");

    rmt_sync_manager_handle_t sync_manager = NULL;
    rmt_sync_manager_config_t sync_manager_config = {
        .tx_channel_array = tx_channels,
        .array_size = ESC_COUNT,
    };

    ESP_ERROR_CHECK(rmt_new_sync_manager(&sync_manager_config, &sync_manager));

    ESP_LOGI(TAG, "Install DShot encoder");

    rmt_encoder_handle_t dshot_encoder = NULL;
    dshot_esc_encoder_config_t encoder_config = {
        .resolution = DSHOT_ESC_RESOLUTION_HZ,
        .baud_rate = DSHOT_BAUD_RATE,
        .post_delay_us = DSHOT_POST_DELAY_US,
    };

    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, &dshot_encoder));

    rmt_transmit_config_t tx_config = {
        .loop_count = -1,
    };

    dshot_esc_throttle_t throttle = {
        .throttle = DSHOT_THROTTLE_STOP,
        .telemetry_req = false,
    };

    ESP_LOGI(TAG, "Send DShot zero throttle for ESC initialization");

    for (int i = 0; i < ESC_COUNT; i++) {
        ESP_ERROR_CHECK(rmt_transmit(tx_channels[i], dshot_encoder, &throttle, sizeof(throttle), &tx_config));
    }

    vTaskDelay(pdMS_TO_TICKS(5000));

#if DSHOT_PROBE_MODE
    run_dshot_probe(tx_channels, dshot_encoder, &throttle, &tx_config);
#endif

    ESP_LOGI(TAG, "Enable RC PWM RX channel");

    ESP_ERROR_CHECK(rmt_enable(rx_channel));

    rmt_symbol_word_t raw_symbols[64];
    rmt_rx_done_event_data_t rx_data;

    ESP_ERROR_CHECK(rmt_receive(rx_channel, raw_symbols, sizeof(raw_symbols), &receive_config));

    TickType_t last_status_log_tick = 0;
    TickType_t reverse_request_start_tick = 0;
    int16_t current_dshot_throttle = DSHOT_THROTTLE_STOP;

    while (1) {
        if (xQueueReceive(receive_queue, &rx_data, pdMS_TO_TICKS(50)) == pdPASS) {
            uint32_t pulse_width_us = 0;

            if (parse_rc_pwm_pulse(rx_data.received_symbols, rx_data.num_symbols, &pulse_width_us)) {
                s_rc_throttle_us = pulse_width_us;
                s_last_valid_rc_pulse_tick = xTaskGetTickCount();
            }

            ESP_ERROR_CHECK(rmt_receive(rx_channel, raw_symbols, sizeof(raw_symbols), &receive_config));
        }

        TickType_t now = xTaskGetTickCount();
        bool receiver_failsafe = (now - s_last_valid_rc_pulse_tick) > pdMS_TO_TICKS(RC_PWM_FAILSAFE_TIMEOUT_MS);
        bool reverse_requested = s_rc_throttle_us < RC_PWM_REVERSE_THRESHOLD_US;

        int16_t target_dshot_throttle = DSHOT_THROTTLE_STOP;
        drive_state_t drive_state = DRIVE_STATE_STOP;

        if (receiver_failsafe) {
            reverse_request_start_tick = 0;
            target_dshot_throttle = DSHOT_THROTTLE_STOP;
            drive_state = DRIVE_STATE_FAILSAFE;
        } else if (reverse_requested) {
            if (reverse_request_start_tick == 0) {
                reverse_request_start_tick = now;
            }

            if ((now - reverse_request_start_tick) >= pdMS_TO_TICKS(REVERSE_ARM_TIME_MS)) {
                target_dshot_throttle = map_rc_pwm_to_reverse_dshot(s_rc_throttle_us);
                drive_state = DRIVE_STATE_REVERSE;
            } else {
                target_dshot_throttle = DSHOT_THROTTLE_STOP;
                drive_state = DRIVE_STATE_BRAKE_REVERSE;
            }
        } else {
            reverse_request_start_tick = 0;
            target_dshot_throttle = map_rc_pwm_to_dshot(s_rc_throttle_us);
            drive_state = target_dshot_throttle == DSHOT_THROTTLE_STOP ? DRIVE_STATE_STOP : DRIVE_STATE_FORWARD;
        }

        int16_t dshot_throttle = apply_dshot_slew_limit(current_dshot_throttle,
                                                        target_dshot_throttle,
                                                        drive_state);
        current_dshot_throttle = dshot_throttle;
        throttle.throttle = dshot_throttle;

        if ((now - last_status_log_tick) >= pdMS_TO_TICKS(STATUS_LOG_INTERVAL_MS)) {
            last_status_log_tick = now;

            printf("RC PWM: %d us, DShot: %d, target: %d, state: %s\r\n",
                   s_rc_throttle_us,
                   dshot_throttle,
                   target_dshot_throttle,
                   get_drive_state_text(drive_state));
        }

        transmit_dshot_to_all(tx_channels, dshot_encoder, &throttle, &tx_config);

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
