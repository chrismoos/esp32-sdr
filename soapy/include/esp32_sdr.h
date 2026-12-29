/* C interface of the Rust library behind the esp32 SoapySDR module.
 *
 * Status codes are SoapySDR's own. A function that returns ESP32_SDR_ERROR stores a message that
 * esp32_sdr_last_error returns on the same thread. Directions are SOAPY_SDR_TX and SOAPY_SDR_RX,
 * times are nanoseconds, and samples are interleaved I and Q floats. */

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESP32_SDR_OK 0
#define ESP32_SDR_ERROR (-2)

typedef struct esp32_sdr_device esp32_sdr_device;

typedef struct {
    double minimum;
    double maximum;
} esp32_sdr_range;

typedef enum {
    ESP32_SDR_FREQUENCY_HZ = 0,
    ESP32_SDR_SAMPLE_RATE_HZ = 1,
    ESP32_SDR_BANDWIDTH_HZ = 2,
    ESP32_SDR_GAIN = 3,
} esp32_sdr_setting;

/* level is 1 for errors to 5 for traces. */
typedef void (*esp32_sdr_log_fn)(int level, const char *message);

const char *esp32_sdr_last_error(void);
void esp32_sdr_set_log_handler(esp32_sdr_log_fn handler);

/* Returns 1 when the arguments select a radio that can be opened, and 0 otherwise. The serial
 * number is empty when it is unknown. */
int esp32_sdr_find(const char *const *keys, const char *const *values, size_t count, char *serial,
                   size_t serial_length);
/* Returns NULL on failure. */
esp32_sdr_device *esp32_sdr_open(const char *const *keys, const char *const *values, size_t count);
void esp32_sdr_close(esp32_sdr_device *device);

int esp32_sdr_has_receiver(const esp32_sdr_device *device);
int esp32_sdr_rate_error_ppb(const esp32_sdr_device *device);
/* Nanoseconds to add to an RX time for the TX time that reaches the antenna at the same moment. */
long long esp32_sdr_rx_to_tx_delay_ns(void);
int esp32_sdr_time(const esp32_sdr_device *device, long long *time_ns);

int esp32_sdr_get(const esp32_sdr_device *device, int direction, int setting, double *value);
int esp32_sdr_set(const esp32_sdr_device *device, int direction, int setting, double value);
/* The range of a bandwidth is the one of the sample rate. */
int esp32_sdr_get_range(const esp32_sdr_device *device, int direction, int setting,
                        esp32_sdr_range *range);

int esp32_sdr_activate(const esp32_sdr_device *device, int direction, int has_time,
                       long long time_ns);
int esp32_sdr_deactivate(const esp32_sdr_device *device, int direction);
/* Returns the number of samples read, or a status code. */
long esp32_sdr_read(const esp32_sdr_device *device, float *iq, size_t samples, long timeout_us,
                    long long *time_ns);
/* Returns the number of samples written, which is all of them, or a status code. */
long esp32_sdr_write(const esp32_sdr_device *device, const float *iq, size_t samples, int has_time,
                     long long time_ns, int end_of_burst);
int esp32_sdr_tx_event(const esp32_sdr_device *device, long timeout_us);

#ifdef __cplusplus
}
#endif
