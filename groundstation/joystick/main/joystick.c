#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "portmacro.h"

#include <stdlib.h>

// #define DEBUG

// USB UART
#define BAUD_RATE 9600
#define PORT_USB UART_NUM_0

#define TIMEOUT_LOOP (20 / portTICK_PERIOD_MS)
#define JOYSTICK_INTERVAL pdMS_TO_TICKS(10) // 10 ms = 100 Hz

#define LED_PIN GPIO_NUM_2
#define BOOT_PIN GPIO_NUM_0

#define ADC_ATTEN    ADC_ATTEN_DB_12
#define ADC_BITWIDTH ADC_BITWIDTH_12

#define JOY_ADC_UNIT     ADC_UNIT_2
#define JOY_ADC_CH_Y     ADC_CHANNEL_3 // GPIO 15 (VRY)
#define JOY_ADC_CH_X     ADC_CHANNEL_0 // GPIO 4  (VRX)

#define THRUSTER_ADC_UNIT ADC_UNIT_1
#define THRUSTER_ADC_CH   ADC_CHANNEL_6 // GPIO 34

const int DEADZONE = 50;

#ifdef DEBUG
#include "esp_log.h"
static const char* TAG = "joystick";
#endif

static adc_oneshot_unit_handle_t thruster_adc_handle;
static adc_oneshot_unit_handle_t joy_adc_handle;
static int center_x=0, center_y=0;
static int max_x=0, max_y=0;
static int min_x=4095, min_y=4095;

bool wait_button(TickType_t timeout) {
    // waiting
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < timeout) {
        if (gpio_get_level(BOOT_PIN) == 0) {
            // simple debounce
            vTaskDelay(pdMS_TO_TICKS(30));

            if (gpio_get_level(BOOT_PIN) == 0) {
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    return false;
}

static void joystick_task(void *arg) {
    // frequency
    TickType_t last_tick = xTaskGetTickCount();

    // thruster
    int raw_thruster=0;
    float value_thruster=0.0f;

    // joystick
    int raw_x=0, raw_y=0;
    int delta_x, delta_y;
    float value_x=0.0f, value_y=0.0f;

    #ifndef DEBUG
    // comm
    uint8_t recv_data;
    int recv_len;
    uart_flush_input(PORT_USB);
    #endif

    // main loop
    while (1) {
        vTaskDelayUntil(&last_tick, JOYSTICK_INTERVAL);

        // read joystick
        adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_X, &raw_x);
        adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_Y, &raw_y);

        // read thruster
        adc_oneshot_read(thruster_adc_handle, THRUSTER_ADC_CH, &raw_thruster);

        #ifdef DEBUG
        ESP_LOGI(TAG, "X: %d | Y: %d | THRUSTER: %d", raw_x, raw_y, raw_thruster);
        // ESP_LOGI(TAG, "THRUSTER: %d", raw_thruster);
        // ESP_LOGI(TAG, "X: %d | Y: %d", raw_x, raw_y);
        // ESP_LOGI(TAG, "X: %.2f (raw: %d, min: %d, max: %d) | Y: %.2f", value_x, raw_x, min_x, max_x, value_y);
        #else
        // limit readings
        if (raw_x > max_x) raw_x = max_x;
        if (raw_x < min_x) raw_x = min_x;
        if (raw_y > max_y) raw_y = max_y;
        if (raw_y < min_y) raw_y = min_y;

        // x-axis
        delta_x = raw_x - center_x;
        if (abs(delta_x) < DEADZONE) {
            value_x = 0.0f;
        } else if (delta_x > 0) {
            float pos_range = (float)(max_x - center_x - DEADZONE);
            if (pos_range > 0.0f) {
                value_x = (float)(delta_x - DEADZONE) / pos_range;
            }
            if (value_x > 1.0f) value_x = 1.0f;
        } else {
            float neg_range = (float)(center_x - min_x - DEADZONE);
            if (neg_range > 0.0f) {
                value_x = (float)(delta_x + DEADZONE) / neg_range;
            }
            if (value_x < -1.0f) value_x = -1.0f;
        }

        // y-axis
        delta_y = raw_y - center_y;
        if (abs(delta_y) < DEADZONE) {
            value_y = 0.0f;
        } else if (delta_y > 0) {
            float pos_range = (float)(max_y - center_y - DEADZONE);
            if (pos_range > 0.0f) {
                value_y = (float)(delta_y - DEADZONE) / pos_range;
            }
            if (value_y > 1.0f) value_y = 1.0f;
        } else {
            float neg_range = (float)(center_y - min_y - DEADZONE);
            if (neg_range > 0.0f) {
                value_y = (float)(delta_y + DEADZONE) / neg_range;
            }
            if (value_y < -1.0f) value_y = -1.0f;
        }

        // thruster
        value_thruster = 1.0f-(float)(raw_thruster)/4095.0f;
        if (value_thruster > 1.0f) value_thruster = 1.0f;
        else if (value_thruster < 0.0f) value_thruster = 0.0f;

        // handle comm
        gpio_set_level(LED_PIN, 0);

        recv_len = uart_read_bytes(PORT_USB, &recv_data, 1, TIMEOUT_LOOP);
        if (recv_len > 0) {
            if (recv_data == 0) { // python request value_x
                uart_write_bytes(PORT_USB, (const void*)&value_x, sizeof(float));
            } else if (recv_data == 1) { // python request value_y
                uart_write_bytes(PORT_USB, (const void*)&value_y, sizeof(float));
            } else if (recv_data == 2) { // python request value_thruster
                uart_write_bytes(PORT_USB, (const void*)&value_thruster, sizeof(float));
            }

            gpio_set_level(LED_PIN, 1);
        }
        #endif
    }
    vTaskDelete(NULL);
}

void app_main(void) {
    // ADC configuration
    {
        adc_oneshot_chan_cfg_t chan_config = {
            .bitwidth = ADC_BITWIDTH,
            .atten = ADC_ATTEN,
        };

        // JOYSTICK
        adc_oneshot_unit_init_cfg_t joy_init_config = {
            .unit_id = JOY_ADC_UNIT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };

        adc_oneshot_new_unit(&joy_init_config, &joy_adc_handle);

        adc_oneshot_config_channel(joy_adc_handle, JOY_ADC_CH_X, &chan_config);
        adc_oneshot_config_channel(joy_adc_handle, JOY_ADC_CH_Y, &chan_config);

        // THRUSTER
        adc_oneshot_unit_init_cfg_t thruster_init_config = {
            .unit_id = THRUSTER_ADC_UNIT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };

        adc_oneshot_new_unit(&thruster_init_config, &thruster_adc_handle);

        adc_oneshot_config_channel(thruster_adc_handle, THRUSTER_ADC_CH, &chan_config);
    }

    // GPIO OUT configuration
    {
        gpio_config_t out_conf = {
            .pin_bit_mask = 1ULL << LED_PIN,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&out_conf);

        // set default values
        gpio_set_level(LED_PIN, 0);
    }

    // GPIO IN configuration
    {
        gpio_config_t in_conf = {
            .pin_bit_mask = 1ULL << BOOT_PIN,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&in_conf);
    }

    // USB UART
    #ifndef DEBUG
    {
        uart_config_t uart_config = {
            .baud_rate = BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity    = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_APB,
        };

        uart_driver_install(PORT_USB, 512, 0, 0, NULL, 0);
        uart_param_config(PORT_USB, &uart_config);
        uart_set_pin(PORT_USB, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

        uart_flush_input(PORT_USB);
    }
    #endif

    // static calibration: find center
    {
        int sum_x=0, sum_y=0;
        const uint32_t calib_samples=100;
        for (uint32_t i=0; i<calib_samples; i++) {
            int temp_x = 0, temp_y = 0;
            adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_X, &temp_x);
            adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_Y, &temp_y);
            sum_x += temp_x;
            sum_y += temp_y;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        center_x = sum_x/calib_samples;
        center_y = sum_y/calib_samples;
    }

    // dynamic calibration: find limits
    {
        int raw_x=0, raw_y=0;
        gpio_set_level(LED_PIN, 1); // LED on

        // initial bounds
        min_x = center_x - 100; if (min_x < 0)    min_x = 0;
        max_x = center_x + 100; if (max_x > 4095) max_x = 4095;
        min_y = center_y - 100; if (min_y < 0)    min_y = 0;
        max_y = center_y + 100; if (max_y > 4095) max_y = 4095;

        // waiting for user
        for (;;) {
            if (gpio_get_level(BOOT_PIN) == 0) {
                // simple debounce
                vTaskDelay(pdMS_TO_TICKS(30));
                if (gpio_get_level(BOOT_PIN) == 0) break;
            }

            // read joystick
            adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_X, &raw_x);
            adc_oneshot_read(joy_adc_handle, JOY_ADC_CH_Y, &raw_y);

            // update bounds
            if (raw_x > max_x) max_x = raw_x;
            if (raw_x < min_x) min_x = raw_x;
            if (raw_y > max_y) max_y = raw_y;
            if (raw_y < min_y) min_y = raw_y;

            vTaskDelay(pdMS_TO_TICKS(20));
        }

        gpio_set_level(LED_PIN, 0); // LED off
    }

    // create task
    xTaskCreatePinnedToCore(joystick_task, "joystick", 4096, NULL, 10, NULL, 1); // APP_CPU
}
