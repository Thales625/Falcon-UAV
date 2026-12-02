#include "freertos/FreeRTOS.h" // IWYU pragma: keep
#include "freertos/task.h"
#include "driver/gpio.h"
#include "hal/gpio_types.h"
#include <string.h>

#include "lora.h"

#define LORA_MAX_REG_LEN 8

static bool lora_wait_aux(lora_dev_t *dev, TickType_t timeout) {
    TickType_t start = xTaskGetTickCount();

    while (gpio_get_level(dev->aux_pin) == 0) {
        if ((xTaskGetTickCount() - start) >= timeout) {
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }

    return true;
}

static esp_err_t lora_enter_config_mode(lora_dev_t *dev) {
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(2000))) {
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(5));

    gpio_set_level(dev->m0_pin, 1);
    gpio_set_level(dev->m1_pin, 1);

    vTaskDelay(pdMS_TO_TICKS(50));
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(5));

    uart_flush_input(dev->uart_num);

    return ESP_OK;
}

static esp_err_t lora_exit_config_mode(lora_dev_t *dev) {
    gpio_set_level(dev->m0_pin, 0);
    gpio_set_level(dev->m1_pin, 0);

    vTaskDelay(pdMS_TO_TICKS(100));
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(20));

    uart_flush_input(dev->uart_num);

    return ESP_OK;
}

static esp_err_t lora_read_regs(lora_dev_t *dev, uint8_t reg_addr, uint8_t *out_data, uint8_t len) {
    if (len == 0 || len > LORA_MAX_REG_LEN || out_data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uart_flush_input(dev->uart_num);

    uint8_t cmd[3] = {0xC1, reg_addr, len};
    if (uart_write_bytes(dev->uart_num, cmd, sizeof(cmd)) != sizeof(cmd)) {
        return ESP_FAIL;
    }
    if (uart_wait_tx_done(dev->uart_num, pdMS_TO_TICKS(100)) != ESP_OK) {
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) {
        return ESP_FAIL;
    }

    uint8_t response[3 + LORA_MAX_REG_LEN] = {0};
    int expected_len = 3 + len;
    int rx_len = uart_read_bytes(dev->uart_num, response, expected_len, pdMS_TO_TICKS(500));

    if (rx_len != expected_len || response[0] != 0xC1 || response[1] != reg_addr || response[2] != len) {
        return ESP_FAIL;
    }

    memcpy(out_data, &response[3], len);

    return ESP_OK;
}

static esp_err_t lora_write_regs(lora_dev_t *dev, uint8_t reg_addr, const uint8_t *data, uint8_t len) {
    if (len == 0 || len > LORA_MAX_REG_LEN || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uart_flush_input(dev->uart_num);

    uint8_t cmd[3 + LORA_MAX_REG_LEN] = {0xC2, reg_addr, len};
    memcpy(&cmd[3], data, len);

    int total_len = 3 + len;
    if (uart_write_bytes(dev->uart_num, cmd, total_len) != total_len) {
        return ESP_FAIL;
    }
    if (uart_wait_tx_done(dev->uart_num, pdMS_TO_TICKS(100)) != ESP_OK) {
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) {
        return ESP_FAIL;
    }

    // Valida o eco retornado pelo E220: [0xC1, reg_addr, len, data...]
    uint8_t response[3 + LORA_MAX_REG_LEN] = {0};
    int rx_len = uart_read_bytes(dev->uart_num, response, total_len, pdMS_TO_TICKS(500));

    if (rx_len != total_len ||
        response[0] != 0xC1 ||
        response[1] != reg_addr ||
        response[2] != len ||
        memcmp(&response[3], data, len) != 0) {
        return ESP_FAIL;
    }

    return ESP_OK;
}

static esp_err_t lora_update_reg_bits(lora_dev_t *dev, uint8_t reg_addr, uint8_t mask, uint8_t value) {
    if (dev == NULL) return ESP_ERR_INVALID_ARG;

    if (lora_enter_config_mode(dev) != ESP_OK) return ESP_FAIL;

    uint8_t reg_val = 0;
    esp_err_t err = lora_read_regs(dev, reg_addr, &reg_val, 1);
    if (err == ESP_OK) {
        reg_val = (reg_val & ~mask) | (value & mask);
        err = lora_write_regs(dev, reg_addr, &reg_val, 1);
    }

    if (lora_exit_config_mode(dev) != ESP_OK) {
        return ESP_FAIL;
    }

    return err;
}

esp_err_t lora_init(lora_dev_t *dev) {
    if (dev == NULL) return ESP_ERR_INVALID_ARG;

    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err;


    // buffer RX = 512 bytes | buffer TX = 256 bytes
    err = uart_driver_install(dev->uart_num, 512, 256, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(dev->uart_num, &uart_config);
    if (err != ESP_OK) return err;
    err = uart_set_pin(dev->uart_num, dev->tx_pin, dev->rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    gpio_set_direction(dev->m0_pin, GPIO_MODE_OUTPUT);
    gpio_set_direction(dev->m1_pin, GPIO_MODE_OUTPUT);

    gpio_set_direction(dev->aux_pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(dev->aux_pin, GPIO_PULLUP_ONLY);

    // normal mode
    gpio_set_level(dev->m0_pin, 0);
    gpio_set_level(dev->m1_pin, 0);

    vTaskDelay(pdMS_TO_TICKS(200));

    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) {
        return ESP_FAIL;
    };

    return ESP_OK;
}

esp_err_t lora_set_address(lora_dev_t *dev, uint16_t address) {
    if (dev == NULL) return ESP_ERR_INVALID_ARG;

    if (lora_enter_config_mode(dev) != ESP_OK) return ESP_FAIL;

    uint8_t addr_bytes[2] = {
        (uint8_t)((address >> 8) & 0xFF), // ADDH (0x00)
        (uint8_t)(address & 0xFF)         // ADDL (0x01)
    };

    esp_err_t err = lora_write_regs(dev, 0x00, addr_bytes, 2);

    if (lora_exit_config_mode(dev) != ESP_OK) {
        return ESP_FAIL;
    }

    return err;
}

esp_err_t lora_set_channel(lora_dev_t *dev, uint8_t channel) {
    if (dev == NULL) return ESP_ERR_INVALID_ARG;
    if (channel > 80) return ESP_ERR_INVALID_ARG;

    if (lora_enter_config_mode(dev) != ESP_OK) return ESP_FAIL;

    esp_err_t err = lora_write_regs(dev, 0x04, &channel, 1);

    if (lora_exit_config_mode(dev) != ESP_OK) {
        return ESP_FAIL;
    }

    return err;
}

esp_err_t lora_set_packet_rssi(lora_dev_t *dev, bool enable) {
    return lora_update_reg_bits(dev, 0x05, 0x80, enable ? 0x80 : 0x00);
}

esp_err_t lora_set_air_data_rate(lora_dev_t *dev, lora_air_data_rate_t rate) {
    return lora_update_reg_bits(dev, 0x02, 0x07, (uint8_t)rate);
}

esp_err_t lora_set_power(lora_dev_t *dev, lora_power_t power) {
    return lora_update_reg_bits(dev, 0x03, 0x03, (uint8_t)power);
}

esp_err_t lora_set_subpacket_size(lora_dev_t *dev, lora_subpacket_t size) {
    return lora_update_reg_bits(dev, 0x03, 0xC0, (uint8_t)size);
}

esp_err_t lora_set_module_uart_baud(lora_dev_t *dev, lora_uart_baud_t baud) {
    return lora_update_reg_bits(dev, 0x02, 0xE0, (uint8_t)baud);
}

esp_err_t lora_set_transmission_mode(lora_dev_t *dev, lora_transmission_mode_t mode) {
    return lora_update_reg_bits(dev, 0x05, 0x40, ((uint8_t)mode & 0x01) << 6);
}


int lora_send_bytes(lora_dev_t *dev, uint8_t *bytes, size_t size) {
    if (dev == NULL || bytes == NULL || size == 0) return -1;

    // lora aux timeout
    if (!lora_wait_aux(dev, pdMS_TO_TICKS(1000))) {
        return -1;
    }

    int written = uart_write_bytes(dev->uart_num, bytes, size);
    if (written != (int)size) {
        return -1;
    }

    if (uart_wait_tx_done(dev->uart_num, pdMS_TO_TICKS(1000)) != ESP_OK) {
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(5));

    if (!lora_wait_aux(dev, pdMS_TO_TICKS(2000))) {
        return -1;
    }

    return written;
}

int lora_receive_bytes(lora_dev_t *dev, uint8_t *bytes, size_t size, TickType_t timeout) {
    if (dev == NULL || bytes == NULL || size == 0) return -1;

    return uart_read_bytes(dev->uart_num, bytes, size, timeout);
}
