#ifndef MOCK_DRIVER_SPI_MASTER_H
#define MOCK_DRIVER_SPI_MASTER_H

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SPI1_HOST = 0,
    SPI2_HOST = 1,
    SPI3_HOST = 2,
    SPI_HOST_MAX,
} spi_host_device_t;

typedef struct mock_spi_device *spi_device_handle_t;

#define SPI_TRANS_CS_KEEP_ACTIVE (1U << 4)

typedef struct {
    uint32_t flags;
    size_t length;
    size_t rxlength;
    const void *tx_buffer;
    void *rx_buffer;
} spi_transaction_t;

typedef struct {
    uint8_t mode;
    int clock_speed_hz;
    int spics_io_num;
    uint16_t cs_ena_pretrans;
    uint16_t cs_ena_posttrans;
    int queue_size;
    void *post_cb;
} spi_device_interface_config_t;

esp_err_t spi_bus_add_device(spi_host_device_t host_id,
                             const spi_device_interface_config_t *dev_config,
                             spi_device_handle_t *handle);
esp_err_t spi_bus_remove_device(spi_device_handle_t handle);
esp_err_t spi_device_acquire_bus(spi_device_handle_t device, TickType_t wait);
void spi_device_release_bus(spi_device_handle_t device);
esp_err_t spi_device_polling_transmit(spi_device_handle_t handle, spi_transaction_t *trans_desc);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_DRIVER_SPI_MASTER_H */
