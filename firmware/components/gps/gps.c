#include "gps.h"

#include "driver/uart.h"
#include "esp_err.h"
#include <esp_idf_lib_helpers.h>

#include <string.h>

// #define ENABLE_LOG

#ifdef ENABLE_LOG
#include "esp_log.h"
static const char *TAG = "gps";
#endif

static const char* nmea_next_field(const char *p) {
    while (*p && *p != ',' && *p != '*') p++;
    if (*p == ',' || *p == '*') p++;
    return p;
}

static bool gps_check_checksum(const char *sentence) {
    if (sentence[0] != '$') return false;

    uint8_t checksum = 0;
    const char *p = sentence + 1;

    while (*p && *p != '*') {
        checksum ^= *p;
        p++;
    }

    if (*p != '*' || strlen(p) < 3) return false;
    p++; // skip '*'

    char hex[3] = {p[0], p[1], '\0'};
    uint8_t expected = (uint8_t)strtol(hex, NULL, 16);

    return checksum == expected;
}

static int32_t parse_nmea_coord(const char *s) {
    int32_t value = 0;
    int digits = 0;

    while (*s && *s != ',' && *s != '*') {
        if (*s == '.') {
            s++;
            continue;
        }

        if (*s < '0' || *s > '9') {
            return 0;
        }

        if (digits >= 10) {
            return 0;
        }

        value = value * 10 + (*s - '0');
        digits++;
        s++;
    }

    return digits > 0 ? value : 0;
}

static void gps_parse_gpgga(gps_dev_t *dev) {
    const char *p = dev->line;

    p = nmea_next_field(p); // skip [0]: msg ID
    p = nmea_next_field(p); // skip [1]: UTC

    const char *lat_str = p; // [2]: latitude
    p = nmea_next_field(p);
    const char *ns_str = p; // [3]: (n/s)
    p = nmea_next_field(p);
    const char *lon_str = p; // [4]: longitude
    p = nmea_next_field(p);
    const char *ew_str = p; //[5]: (e/w)
    p = nmea_next_field(p);
    const char *fix_str = p; // [6]: quality (0 = invalid, 1 = fixed)
    p = nmea_next_field(p);
    const char *sat_str = p; // [7]: satellites

    if (*fix_str >= '1' && *fix_str <= '9') {
        dev->fix = true;

        if (*sat_str != ',' && *sat_str != '*') {
            dev->satellites = (uint8_t)strtoul(sat_str, NULL, 10);
        }

        if (*lat_str != ',' && *lat_str != '*') {
            dev->lat_nmea = parse_nmea_coord(lat_str);
            if (*ns_str == 'S') dev->lat_nmea = -dev->lat_nmea;
        }

        if (*lon_str != ',' && *lon_str != '*') {
            dev->lon_nmea = parse_nmea_coord(lon_str);
            if (*ew_str == 'W') dev->lon_nmea = -dev->lon_nmea;
        }
    } else {
        dev->fix = false;
        dev->satellites = 0;
    }

    #ifdef ENABLE_LOG
    ESP_LOGI(TAG, "Sats=%u, Lat=%ld, Lon=%ld", (unsigned)dev->satellites, (long)dev->lat_nmea, (long)dev->lon_nmea);
    #endif
}

static void gps_parse_gprmc(gps_dev_t *dev) {
    const char *p = dev->line;

    p = nmea_next_field(p); // skip [0]: msg ID

    const char *time_str = p; // [1]: UTC (HHMMSS.ss)
    p = nmea_next_field(p);
    p = nmea_next_field(p); // skip [2]: status (A = active, V = invalid)
    p = nmea_next_field(p); // [3]: latitude
    p = nmea_next_field(p); // [4]: (n/s)
    p = nmea_next_field(p); // [5]: longitude
    p = nmea_next_field(p); // [6]: (e/w)
    p = nmea_next_field(p); // [7]: velocity
    p = nmea_next_field(p); // [8]: course
    const char *date_str = p; // [9]: date (DDMMYY)

    if (*time_str != ',' && *time_str != '*') {
        dev->utc_time = (uint32_t)strtoul(time_str, NULL, 10);
    }

    if (*date_str != ',' && *date_str != '*') {
        dev->utc_date = (uint32_t)strtoul(date_str, NULL, 10);
    }
}

esp_err_t gps_init_desc(gps_dev_t *dev, gpio_num_t tx, gpio_num_t rx, uart_port_t uart_num) {
    if (!dev) return ESP_ERR_INVALID_ARG;

    uart_config_t uart_config = {
        .baud_rate  = GPS_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    dev->uart_num = uart_num;

    memset(dev->line, 0, sizeof(dev->line));
    dev->line_idx = 0;

    dev->fix = false;
    dev->lat_nmea = 0;
    dev->lon_nmea = 0;
    dev->satellites = 0;
    dev->utc_time = 0;
    dev->utc_date = 0;

    if (uart_param_config(dev->uart_num, &uart_config) != ESP_OK) {
        return ESP_FAIL;
    }
    if (uart_set_pin(dev->uart_num, rx, tx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return ESP_FAIL;
    }
    if (uart_driver_install(dev->uart_num, GPS_BUF_SIZE, 0, 0, NULL, 0) != ESP_OK) {
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t gps_update(gps_dev_t *dev) {
    if (!dev) return ESP_ERR_INVALID_ARG;

    uint8_t buffer[128];

    int len = uart_read_bytes(dev->uart_num, buffer, sizeof(buffer), 0);

    if (len <= 0) {
        return ESP_ERR_NOT_FOUND;
    }

    for (int i=0; i<len; i++) {
        char c = (char)buffer[i];

        if (c == '\n') {
            // EOL
            dev->line[dev->line_idx] = '\0';

            #ifdef ENABLE_LOG
            ESP_LOGI(TAG, "raw: %s", dev->line);
            #endif

            // validate packet
            if (gps_check_checksum(dev->line)) {
                if (strncmp(dev->line, "$GPGGA", 6) == 0 || strncmp(dev->line, "$GNGGA", 6) == 0) {
                    gps_parse_gpgga(dev);
                }
                else if (strncmp(dev->line, "$GPRMC", 6) == 0 || strncmp(dev->line, "$GNRMC", 6) == 0) {
                    gps_parse_gprmc(dev);
                }
            }

            dev->line_idx = 0;
        } else if (c != '\r') {
            if (dev->line_idx < sizeof(dev->line)-1) {
                dev->line[dev->line_idx++] = c;
            } else {
                // FAILSAFE: buffer full and didn't find EOL.
                dev->line[dev->line_idx] = '\0';
                dev->line_idx = 0;

                #ifdef ENABLE_LOG
                ESP_LOGW(TAG, "BUFFER FULL (wrong Baud rate?): %s", dev->line);
                #endif
            }
        }
    }

    return ESP_OK;
}