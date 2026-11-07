#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"

// #define DEBUG
#define TIMEOUT_LOOP (20 / portTICK_PERIOD_MS)
#define JOYSTICK_INTERVAL pdMS_TO_TICKS(50) // 50 ms = 20 Hz

#define PORT_USB  UART_NUM_0
#define BAUD_RATE 9600

#define LED_PIN GPIO_NUM_2

#define ADC_UNIT     ADC_UNIT_2
#define ADC_ATTEN    ADC_ATTEN_DB_12
#define ADC_BITWIDTH ADC_BITWIDTH_12
#define ADC_CH_Y     ADC_CHANNEL_3 // GPIO 15 (VRY)
#define ADC_CH_X     ADC_CHANNEL_0 // GPIO 4  (VRX)

const int DEADZONE = 50;

#ifdef DEBUG
#include "esp_log.h"
static const char* TAG = "joystick";
#endif

static adc_oneshot_unit_handle_t adc_handle;

static inline void init_usb_uart() {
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
}

static inline void init_adc(void) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };

    adc_oneshot_new_unit(&init_config, &adc_handle);

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH,
        .atten = ADC_ATTEN,
    };

    adc_oneshot_config_channel(adc_handle, ADC_CH_X, &chan_config);
    adc_oneshot_config_channel(adc_handle, ADC_CH_Y, &chan_config);
}

static void joystick_task(void *arg) {
    // init usb UART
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

    // frequency
    TickType_t last_tick = xTaskGetTickCount();

    int raw_x=0, raw_y=0;
    int max_x=0, max_y=0;
    int min_x=4095, min_y=4095;

    int center_x=0, center_y=0;

    {
        int sum_x=0, sum_y=0;
        const uint32_t calib_samples=20;
        for (uint32_t i=0; i<calib_samples; i++) {
            int temp_x = 0, temp_y = 0;
            adc_oneshot_read(adc_handle, ADC_CH_X, &temp_x);
            adc_oneshot_read(adc_handle, ADC_CH_Y, &temp_y);
            sum_x += temp_x;
            sum_y += temp_y;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        center_x = sum_x/calib_samples;
        center_y = sum_y/calib_samples;
    }

    min_x = center_x - 100; if (min_x < 0)    min_x = 0;
    max_x = center_x + 100; if (max_x > 4095) max_x = 4095;
    min_y = center_y - 100; if (min_y < 0)    min_y = 0;
    max_y = center_y + 100; if (max_y > 4095) max_y = 4095;

    float value_x = 0.0f, value_y = 0.0f;

    // comm
    uint8_t recv_data;
    int recv_len;

    // main loop
    while (1) {
        vTaskDelayUntil(&last_tick, JOYSTICK_INTERVAL);

        adc_oneshot_read(adc_handle, ADC_CH_X, &raw_x);
        adc_oneshot_read(adc_handle, ADC_CH_Y, &raw_y);

        if (raw_x > max_x) max_x = raw_x;
        if (raw_x < min_x) min_x = raw_x;
        if (raw_y > max_y) max_y = raw_y;
        if (raw_y < min_y) min_y = raw_y;

        // x-axis
        int delta_x = raw_x - center_x;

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
        int delta_y = raw_y - center_y;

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

        // handle comm
        gpio_set_level(LED_PIN, 0);

        recv_len = uart_read_bytes(PORT_USB, &recv_data, 1, TIMEOUT_LOOP);
        if (recv_len > 0) {
            if (recv_data == 0) { // python request value_x
                uart_write_bytes(PORT_USB, (const void*)&value_x, sizeof(float));
            } else if (recv_data == 1) { // python request value_y
                uart_write_bytes(PORT_USB, (const void*)&value_y, sizeof(float));
            }

            gpio_set_level(LED_PIN, 1);
        }

        #ifdef DEBUG
        ESP_LOGI(TAG, "X: %.2f (raw: %d, min: %d, max: %d) | Y: %.2f", value_x, raw_x, min_x, max_x, value_y);
        #endif
    }
    vTaskDelete(NULL);
}

void app_main(void) {
    init_adc();

    // SETUP GPIOs
    {
        gpio_reset_pin(LED_PIN);
        gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level(LED_PIN, 0);
    }

    // create task
    xTaskCreatePinnedToCore(joystick_task, "joy_task", 4096, NULL, 10, NULL, 1); // APP_CPU
}
