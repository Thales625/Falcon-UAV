#ifndef __LORA_H__
#define __LORA_H__

#include "driver/uart.h" // IWYU pragma: keep
#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LORA_AIR_DATA_RATE_2400  = 0x02,
    LORA_AIR_DATA_RATE_4800  = 0x03,
    LORA_AIR_DATA_RATE_9600  = 0x04,
    LORA_AIR_DATA_RATE_19200 = 0x05,
    LORA_AIR_DATA_RATE_38400 = 0x06,
    LORA_AIR_DATA_RATE_62500 = 0x07
} lora_air_data_rate_t;

typedef enum {
    LORA_POWER_22_DBM = 0x00,
    LORA_POWER_17_DBM = 0x01,
    LORA_POWER_13_DBM = 0x02,
    LORA_POWER_10_DBM = 0x03,
} lora_power_t;

typedef enum {
    LORA_SUBPACKET_200_BYTES = 0x00,
    LORA_SUBPACKET_128_BYTES = 0x40,
    LORA_SUBPACKET_64_BYTES  = 0x80,
    LORA_SUBPACKET_32_BYTES  = 0xC0
} lora_subpacket_t;

typedef enum {
    LORA_UART_1200   = 0x00,
    LORA_UART_2400   = 0x20,
    LORA_UART_4800   = 0x40,
    LORA_UART_9600   = 0x60,
    LORA_UART_19200  = 0x80,
    LORA_UART_38400  = 0xA0,
    LORA_UART_57600  = 0xC0,
    LORA_UART_115200 = 0xE0
} lora_uart_baud_t;

typedef enum {
    LORA_TRANSMISSION_TRANSPARENT = 0x00,
    LORA_TRANSMISSION_FIXED       = 0x03
} lora_transmission_mode_t;

typedef struct {
    gpio_num_t tx_pin;
    gpio_num_t rx_pin;
    gpio_num_t m0_pin;
    gpio_num_t m1_pin;
    gpio_num_t aux_pin;
    uart_port_t uart_num;
    uint32_t baud_rate;
} lora_dev_t;

esp_err_t lora_init(lora_dev_t *dev);
esp_err_t lora_set_address(lora_dev_t *dev, uint16_t address);
esp_err_t lora_set_channel(lora_dev_t *dev, uint8_t channel);
esp_err_t lora_set_packet_rssi(lora_dev_t *dev, bool enable);
esp_err_t lora_set_air_data_rate(lora_dev_t *dev, lora_air_data_rate_t rate);
esp_err_t lora_set_power(lora_dev_t *dev, lora_power_t power);

esp_err_t lora_set_subpacket_size(lora_dev_t *dev, lora_subpacket_t size);
esp_err_t lora_set_module_uart_baud(lora_dev_t *dev, lora_uart_baud_t baud);
esp_err_t lora_set_transmission_mode(lora_dev_t *dev, lora_transmission_mode_t mode);

int lora_send_bytes(lora_dev_t *dev, uint8_t *bytes, size_t size);
int lora_receive_bytes(lora_dev_t *dev, uint8_t *bytes, size_t size, TickType_t timeout);

#ifdef __cplusplus
}
#endif

#endif