#ifndef __GPS_H__
#define __GPS_H__

#include "hal/uart_types.h"
#include <i2cdev.h>
#include <esp_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GPS_BAUD_RATE 9600
#define GPS_BUF_SIZE 1024

typedef struct {
    uart_port_t uart_num;

    char line[128];
    int line_idx;

    bool fix;
    int32_t lat_nmea, lon_nmea;
    uint8_t satellites;
    uint32_t utc_time, utc_date;
} gps_dev_t;

esp_err_t gps_init_desc(gps_dev_t *dev, gpio_num_t tx, gpio_num_t rx, uart_port_t uart_num);
esp_err_t gps_update(gps_dev_t *dev);

#ifdef __cplusplus
}
#endif

#endif