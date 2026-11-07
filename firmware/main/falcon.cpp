#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "portmacro.h"
#include "led_strip.h"

#include <cmath>
#include <cstdint>

// lib
#include "tmtc.hpp"
#include "flight_logic.hpp"
#include "crc.hpp"

// components
#include "lora.h"
#include "bmp180.h"
#include "mpu6050.h"
#include "w25q64.h"

// Flash
#define SPI_MISO GPIO_NUM_12
#define SPI_MOSI GPIO_NUM_10
#define SPI_CLK GPIO_NUM_9
#define W25Q_CS GPIO_NUM_11
#define FLASH_SAMPLING 5

// LoRA
#define LORA_TX GPIO_NUM_18
#define LORA_RX GPIO_NUM_17
#define LORA_M0 GPIO_NUM_16
#define LORA_M1 GPIO_NUM_15
#define LORA_AUX GPIO_NUM_8
#define LORA_UART UART_NUM_2
#define LORA_BAUD_RATE 9600

// I2C
#define SDA_PIN GPIO_NUM_5
#define SCL_PIN GPIO_NUM_4
#define I2C_PORT I2C_NUM_0

// GPIOs
#define BOOT_PIN GPIO_NUM_0
#define LED_PIN GPIO_NUM_48
#define ESC_PIN GPIO_NUM_38
#define SERVO_1_PIN GPIO_NUM_39
#define SERVO_2_PIN GPIO_NUM_40
#define SERVO_3_PIN GPIO_NUM_41

// Servo
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// PWM
#define PWM_FREQ 50
#define PWM_RES LEDC_TIMER_14_BIT
#define PWM_MAX_DUTY ((1U << 14) - 1)

enum class AbortCode : uint8_t {
    GPIO_INIT = 1,
    I2C_INIT,
    PWM_INIT,
    BMP180_INIT,
    MPU6050_INIT,
    W25QXX_INIT,
    LORA_INIT,
    PWM_RUNTIME,
};

#define AVIONICS_ERROR_CHECK(x, code, reason) do { \
    esp_err_t __err_rc = (x); \
    if (__err_rc != ESP_OK) { \
        ESP_LOGE(TAG, \
            "(ABORT) %s (%s:%d): %s", \
            reason, __FILE__, __LINE__, \
            esp_err_to_name(__err_rc) \
        ); \
        avionics_abort(code); \
    } \
} while (0)

static const char* TAG = "avionics";

static QueueHandle_t telemetry_queue;
static QueueHandle_t telecommand_queue;

static led_strip_handle_t led_dev;
static lora_dev_t lora_dev;
static bmp180_dev_t bmp_dev;
static mpu6050_dev_t mpu_dev;

static void blink(uint32_t duration_ms, uint32_t red, uint32_t green, uint32_t blue) {
    led_strip_set_pixel(led_dev, 0, red, green, blue);
    led_strip_refresh(led_dev);

    vTaskDelay(pdMS_TO_TICKS(duration_ms));

    led_strip_set_pixel(led_dev, 0, 0, 0, 0);
    led_strip_refresh(led_dev);
}

static void avionics_abort(AbortCode code) {
    // set safe state
    gpio_set_level(LED_PIN, 0);

    // abort loop
    while (1) {
        for (uint32_t i=0; i<static_cast<uint32_t>(code); i++) {
            blink(200, 100, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void esc_set_pulse_us(uint32_t pulse_us) {
    if (pulse_us > 2000) pulse_us = 2000;

    uint32_t duty = (pulse_us * PWM_MAX_DUTY) / 20000;

    AVIONICS_ERROR_CHECK(
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty),
        AbortCode::PWM_RUNTIME,
        "PWM channel 0 failed in runtime"
    );
    AVIONICS_ERROR_CHECK(
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0),
        AbortCode::PWM_RUNTIME,
        "PWM channel 0 failed in runtime"
    );
}

static void servo_set_angle(uint32_t angle_deg, ledc_channel_t channel) {
    if (angle_deg > 180) angle_deg = 180;

    // 0deg=1000us | 90deg=1500us | 180deg=2000us
    uint32_t pulse_us = SERVO_MIN_US + (angle_deg * (SERVO_MAX_US - SERVO_MIN_US)) / 180;
    uint32_t duty = (pulse_us * PWM_MAX_DUTY) / 20000;

    AVIONICS_ERROR_CHECK(
        ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty),
        AbortCode::PWM_RUNTIME,
        "PWM channel failed in runtime"
    );
    AVIONICS_ERROR_CHECK(
        ledc_update_duty(LEDC_LOW_SPEED_MODE, channel),
        AbortCode::PWM_RUNTIME,
        "PWM channel failed in runtime"
    );
}

static void avionics_task(void *arg) {
    vector3f_t acceleration = {0, 0, 0};
    vector3f_t angular_velocity = {0, 0, 0};
    uint32_t pressure = 0;
    float temperature = 0.0f;

    // flight logic
    FlightLogic flight_logic;

    // telemetry
    telecommand_payload_t tc_payload;
    telemetry_payload_t tm_payload;

    // frequency
    TickType_t last_tick = xTaskGetTickCount();
    constexpr TickType_t loop_interval pdMS_TO_TICKS(10); // 10 ms = 100 Hz
    uint32_t cicle_counter = 0;

    // main loop
    for (;;) {
        vTaskDelayUntil(&last_tick, loop_interval);

        // JOB 1 - (measure + control) - 100 Hz
        {
            // BMP180: read data
            if (bmp180_measure(&bmp_dev, &temperature, &pressure, BMP180_MODE_STANDARD) != ESP_OK) {
                ESP_LOGW(TAG, "BMP180: read failed");
                continue;
            }

            // MPU6050: read data
            if (mpu6050_get_motion(&mpu_dev, &acceleration, &angular_velocity) != ESP_OK) {
                ESP_LOGW(TAG, "MPU6050: read failed");
                continue;
            }

            // update flight logic
            flight_logic.measurement.ut = static_cast<uint32_t>(esp_timer_get_time()/1000ULL);
            flight_logic.measurement.pressure = static_cast<float>(pressure);
            flight_logic.measurement.temperature = temperature;
            flight_logic.measurement.acceleration[0] = acceleration.x;
            flight_logic.measurement.acceleration[1] = acceleration.y;
            flight_logic.measurement.acceleration[2] = acceleration.z;
            flight_logic.measurement.angular_velocity[0] = angular_velocity.x;
            flight_logic.measurement.angular_velocity[1] = angular_velocity.y;
            flight_logic.measurement.angular_velocity[2] = angular_velocity.z;
            flight_logic.update();
        }

        // JOB 2 - (apply commands) - 50 Hz
        if (cicle_counter % 2 == 1) {
            servo_set_angle(90+static_cast<uint32_t>(30.0f*flight_logic.output_cmd[0]), LEDC_CHANNEL_2); // roll (right wing)
            servo_set_angle(90+static_cast<uint32_t>(30.0f*flight_logic.output_cmd[0]), LEDC_CHANNEL_3); // roll  (left wing)
            servo_set_angle(90-static_cast<uint32_t>(40.0f*flight_logic.output_cmd[1]), LEDC_CHANNEL_1); // pitch
            esc_set_pulse_us(1200+static_cast<uint32_t>(flight_logic.output_cmd[2]*800)); // throttle
        }

        // JOB 3 - (read telecommands) - 25 Hz
        if (cicle_counter % 4 == 2) {
            // consume telecommand
            if (xQueueReceive(telecommand_queue, &tc_payload, 0) == pdTRUE) {
                ESP_LOGI(TAG, "RECEIVE TC: %d | Param: %d", tc_payload.id, tc_payload.param);
                switch (tc_payload.id) {
                    case TelecommandID::DISARM:
                        if (tc_payload.param == TELECOMMAND_MAGIC) {
                            ESP_LOGI(TAG, "DISARM");
                        }
                        break;
                    case TelecommandID::ARM:
                        if (tc_payload.param == TELECOMMAND_MAGIC) {
                            ESP_LOGI(TAG, "ARM");
                        }
                        break;
                    case TelecommandID::SET_ROLL_CMD: // roll
                        flight_logic.target_ang_vel[0] = 180.0f * static_cast<float>(tc_payload.param/FIXED_POINT_SCALE);
                        break;
                    case TelecommandID::SET_PITCH_CMD: // pitch
                        flight_logic.target_ang_vel[1] = 180.0f * static_cast<float>(tc_payload.param/FIXED_POINT_SCALE);
                        break;
                    case TelecommandID::SET_TARGET_THROTTLE: // throttle
                        flight_logic.input_cmd[2] = static_cast<float>(tc_payload.param/FIXED_POINT_SCALE);
                        break;
                    default:
                        break;
                }
            }
        }

        // JOB 4 - (logging + telemetry) - 10 Hz
        if (cicle_counter % 10 == 3) {
            ESP_LOGI(TAG, "accel=(%.2f, %.2f, %.2f) | pressure=%d | temperature=%.2f", acceleration.x, acceleration.y, acceleration.z, pressure, temperature);
            // ESP_LOGI(TAG, "ut: %d, accel=(%.2f, %.2f, %.2f)", ut, acceleration.x, acceleration.y, acceleration.z);
            // ESP_LOGI(TAG, "ut: %d | roll cmd: %.2f | pitch cmd: %.2f", flight_logic.measurement.ut, flight_logic.input_cmd[0], flight_logic.input_cmd[1]);
            // ESP_LOGI(TAG, "ut: %d | roll cmd: %.2f | roll out: %.2f", flight_logic.measurement.ut, flight_logic.input_cmd[0], flight_logic.output_cmd[0]);

            // populate telemetry
            tm_payload.ut = flight_logic.measurement.ut;
            tm_payload.pressure = static_cast<float>(pressure);
            tm_payload.temperature = temperature;
            tm_payload.angular_velocity[0] = angular_velocity.x;
            tm_payload.angular_velocity[1] = angular_velocity.y;
            tm_payload.angular_velocity[2] = angular_velocity.z;

            xQueueOverwrite(telemetry_queue, &tm_payload);
        }

        cicle_counter++;
        if (cicle_counter >= 100) cicle_counter = 0;
    }
    vTaskDelete(NULL);
}


static void lora_task(void *arg) {
    // telemetry
    telemetry_packet_t packet;
    telemetry_payload_t payload;
    packet.magic = TELEMETRY_MAGIC;

    // telecommand
    telecommand_payload_t telecommand;
    uint32_t tc_magic = 0;
    uint16_t tc_checksum = 0;
    uint8_t tc_byte;

    while (1) {
        // receive telecommand
        for (uint32_t tc_reads=0; tc_reads<32; tc_reads++) {
            if (lora_receive_bytes(&lora_dev, &tc_byte, 1, 0) <= 0) {
                break;
            }

            ESP_LOGI(TAG, "RECEIVE SOMETHING on TC");

            tc_magic = (tc_magic >> 8) | ((uint32_t)tc_byte << 24); // little-endian
            // tc_magic = (tc_magic << 8) | tc_byte;

            if (tc_magic == TELECOMMAND_MAGIC) {
                int payload_len = lora_receive_bytes(&lora_dev, (uint8_t *)&telecommand, sizeof(telecommand_payload_t), pdMS_TO_TICKS(100));
                if (payload_len == sizeof(telecommand_payload_t)) {
                    int checksum_len = lora_receive_bytes(&lora_dev, (uint8_t *)&tc_checksum, sizeof(tc_checksum), pdMS_TO_TICKS(50));
                    if (checksum_len == sizeof(tc_checksum)) {
                        if (tc_checksum == crc16((const uint8_t*)&telecommand, sizeof(telecommand_payload_t))) {
                            if (xQueueSend(telecommand_queue, &telecommand, 0) != pdTRUE) {
                                telecommand_payload_t discarded;
                                xQueueReceive(telecommand_queue, &discarded, 0);
                                xQueueSend(telecommand_queue, &telecommand, 0);
                                ESP_LOGW(TAG, "discard old tc sample: telecommand queue is full!");
                            }
                        }
                    }
                }

                tc_magic = 0;
                break;
            }
        }

        // transmit telemetry
        if (xQueueReceive(telemetry_queue, &payload, 0) == pdTRUE) {
            packet.payload = payload;
            packet.checksum = crc16((const uint8_t*)&payload, sizeof(telemetry_payload_t));

            if (lora_send_bytes(&lora_dev, (uint8_t *)&packet, sizeof(packet)) == -1) {
                ESP_LOGE(TAG, "LORA send failed");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    vTaskDelete(NULL);
}

extern "C" void app_main(void) {
    // create queues
    telemetry_queue = xQueueCreate(1, sizeof(telemetry_payload_t)); // mailbox
    telecommand_queue = xQueueCreate(4, sizeof(telecommand_payload_t));

    // GPIO IN configuration
    {
        gpio_config_t in_conf = {};
        in_conf.pin_bit_mask = 1ULL << BOOT_PIN;
        in_conf.mode = GPIO_MODE_INPUT;
        in_conf.pull_up_en = GPIO_PULLUP_DISABLE;
        in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        in_conf.intr_type = GPIO_INTR_DISABLE;

        AVIONICS_ERROR_CHECK(
            gpio_config(&in_conf),
            AbortCode::GPIO_INIT,
            "GPIO IN config failed"
        );
    }

    // LED RGB configuration
    {
        led_strip_config_t strip_config = {};
        strip_config.strip_gpio_num = LED_PIN;
        strip_config.max_leds = 1;
        strip_config.led_model = LED_MODEL_WS2812;
        strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
        strip_config.flags.invert_out = false;

        led_strip_rmt_config_t rmt_config = {};
        rmt_config.clk_src = RMT_CLK_SRC_DEFAULT;
        rmt_config.resolution_hz = 10 * 1000 * 1000;
        rmt_config.mem_block_symbols = 64;
        rmt_config.flags.with_dma = false;

        led_strip_new_rmt_device(&strip_config, &rmt_config, &led_dev);
    }

    // PWM configuration
    {
        ledc_channel_config_t ledc_channel_cfg = {};
        ledc_timer_config_t timer = {};

        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = PWM_RES;
        timer.timer_num = LEDC_TIMER_0;
        timer.freq_hz = PWM_FREQ;
        timer.clk_cfg = LEDC_AUTO_CLK;
        AVIONICS_ERROR_CHECK(
            ledc_timer_config(&timer),
            AbortCode::PWM_INIT,
            "PWM config failed"
        );

        // channel 0: ESC motor
        ledc_channel_cfg.gpio_num = ESC_PIN;
        ledc_channel_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ledc_channel_cfg.channel = LEDC_CHANNEL_0;
        ledc_channel_cfg.timer_sel = LEDC_TIMER_0;
        ledc_channel_cfg.duty = 0;
        ledc_channel_cfg.hpoint = 0;
        AVIONICS_ERROR_CHECK(
            ledc_channel_config(&ledc_channel_cfg),
            AbortCode::PWM_INIT,
            "PWM channel 0 config failed"
        );

        // channel 1: Servo motor 1
        ledc_channel_cfg.gpio_num = SERVO_1_PIN;
        ledc_channel_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ledc_channel_cfg.channel = LEDC_CHANNEL_1;
        ledc_channel_cfg.timer_sel = LEDC_TIMER_0;
        ledc_channel_cfg.duty = 0;
        ledc_channel_cfg.hpoint = 0;
        AVIONICS_ERROR_CHECK(
            ledc_channel_config(&ledc_channel_cfg),
            AbortCode::PWM_INIT,
            "PWM channel 1 config failed"
        );

        // channel 2: Servo motor 2
        ledc_channel_cfg.gpio_num = SERVO_2_PIN;
        ledc_channel_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ledc_channel_cfg.channel = LEDC_CHANNEL_2;
        ledc_channel_cfg.timer_sel = LEDC_TIMER_0;
        ledc_channel_cfg.duty = 0;
        ledc_channel_cfg.hpoint = 0;
        AVIONICS_ERROR_CHECK(
            ledc_channel_config(&ledc_channel_cfg),
            AbortCode::PWM_INIT,
            "PWM channel 2 config failed"
        );

        // channel 3: Servo motor 3
        ledc_channel_cfg.gpio_num = SERVO_3_PIN;
        ledc_channel_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ledc_channel_cfg.channel = LEDC_CHANNEL_3;
        ledc_channel_cfg.timer_sel = LEDC_TIMER_0;
        ledc_channel_cfg.duty = 0;
        ledc_channel_cfg.hpoint = 0;
        AVIONICS_ERROR_CHECK(
            ledc_channel_config(&ledc_channel_cfg),
            AbortCode::PWM_INIT,
            "PWM channel 3 config failed"
        );
    }

    // I2C initialization
    {
        AVIONICS_ERROR_CHECK(
            i2cdev_init(),
            AbortCode::I2C_INIT,
            "I2C failed to init"
        );
        ESP_LOGI(TAG, "I2C driver initialized");
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    // MPU6050 initialization
    {
        mpu6050_init_desc(
            &mpu_dev,
            MPU6050_I2C_ADDRESS_LOW,
            I2C_PORT,
            SDA_PIN,
            SCL_PIN
        );
        vTaskDelay(pdMS_TO_TICKS(50));

        AVIONICS_ERROR_CHECK(mpu6050_init(&mpu_dev), AbortCode::MPU6050_INIT, "MPU6050 failed to init");
        AVIONICS_ERROR_CHECK(mpu6050_set_full_scale_gyro_range(&mpu_dev, MPU6050_GYRO_RANGE_250), AbortCode::MPU6050_INIT, "MPU6050 failed to set gyro range");
        AVIONICS_ERROR_CHECK(mpu6050_set_full_scale_accel_range(&mpu_dev, MPU6050_ACCEL_RANGE_8), AbortCode::MPU6050_INIT, "MPU6050 failed to set accel range");
        AVIONICS_ERROR_CHECK(mpu6050_set_dlpf_mode(&mpu_dev, MPU6050_DLPF_3), AbortCode::MPU6050_INIT, "MPU6050 failed to set DLPF mode");

        ESP_LOGI(TAG, "MPU6050 initialized");
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    // BMP180 initialization
    {
        bmp180_init_desc(
            &bmp_dev,
            I2C_PORT,
            SDA_PIN,
            SCL_PIN
        );
        vTaskDelay(pdMS_TO_TICKS(50));

        AVIONICS_ERROR_CHECK(bmp180_init(&bmp_dev), AbortCode::BMP180_INIT, "BMP180 failed to init");
        ESP_LOGI(TAG, "BMP180 initialized");
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    // W25Q64 initialization
    {
        AVIONICS_ERROR_CHECK(
            w25q64_init(SPI_MOSI, SPI_MISO, SPI_CLK, W25Q_CS),
            AbortCode::W25QXX_INIT,
            "W25Q64 failed to init"
        );
        ESP_LOGI(TAG, "W25Q64 initialized");
    }

    // LoRa initialization
    {
        lora_dev.tx_pin = LORA_RX;
        lora_dev.rx_pin = LORA_TX;
        lora_dev.m0_pin = LORA_M0;
        lora_dev.m1_pin = LORA_M1;
        lora_dev.aux_pin = LORA_AUX;
        lora_dev.uart_num = LORA_UART;
        lora_dev.baud_rate = LORA_BAUD_RATE;
        AVIONICS_ERROR_CHECK(
            lora_init(&lora_dev),
            AbortCode::LORA_INIT,
            "LoRa failed to init"
        );
        // lora_set_power(&lora_dev, LORA_POWER_22_DBM);
        // lora_set_power(&lora_dev, LORA_POWER_17_DBM);
        lora_set_power(&lora_dev, LORA_POWER_13_DBM);
        lora_set_rssi(&lora_dev, false);
        lora_set_address(&lora_dev, TMTC_ADDRESS);
        lora_set_channel(&lora_dev, TMTC_CHANNEL);
        lora_set_air_data_rate(&lora_dev, TMTC_AIR_DATA_RATE);

        AVIONICS_ERROR_CHECK(
            uart_flush(lora_dev.uart_num),
            AbortCode::LORA_INIT,
            "LoRa UART failed to flush"
        );
        ESP_LOGI(TAG, "LoRa initialized");
    }


    // create task
    xTaskCreatePinnedToCore(avionics_task, "avionics", 4096, NULL, 10, NULL, 1); // APP_CPU

    xTaskCreatePinnedToCore(lora_task, "lora", 4096, NULL, 8, NULL, 0); // PRO_CPU
}
