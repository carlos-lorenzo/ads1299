#ifndef MOCK_ESP_IDF_H
#define MOCK_ESP_IDF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ads1299_defs.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOCK_CMD_HISTORY_CAP   128
#define MOCK_FRAME_QUEUE_CAP   256
#define MOCK_DRDY_SEQ_CAP      64

typedef struct {
    /* Virtual ADS1299 state */
    uint8_t regs[ADS1299_NUM_REGISTERS];
    bool chip_rdatac;

    /* Recorded SPI/GPIO operations */
    uint32_t wreg_count;
    uint32_t rreg_count;
    uint32_t rdata_count;
    uint32_t rdatac_frame_count;
    uint32_t spi_tx_count;
    uint32_t bus_acquire_count;
    uint32_t bus_release_count;
    bool bus_acquired;

    uint8_t cmd_history[MOCK_CMD_HISTORY_CAP];
    size_t cmd_history_len;

    uint32_t reset_pulse_count;
    int gpio_levels[GPIO_NUM_MAX];
    bool isr_service_installed;
    int active_spi_devices;
    int active_semaphores;
    int active_isr_handlers;
    int active_dma_allocs;
    spi_device_interface_config_t last_dev_cfg;

    /* Fault injection & scripted behavior */
    esp_err_t fail_gpio_config;
    esp_err_t fail_spi_add_device;
    esp_err_t fail_isr_install;
    esp_err_t fail_isr_handler_add;

    int fail_spi_tx_on_call;      /* 1-based spi_tx_count to fail, 0 = disabled */
    esp_err_t fail_spi_tx_err;

    int id_dummy_reads_remaining; /* Return id_dummy_value for first N reads of REG_ID */
    uint8_t id_dummy_value;
} mock_esp_state_t;

void mock_esp_idf_reset(void);
void mock_esp_get_state(mock_esp_state_t *out_state);

void mock_ads1299_set_reg(uint8_t reg, uint8_t val);
uint8_t mock_ads1299_get_reg(uint8_t reg);
void mock_ads1299_set_id_dummy_reads(int count, uint8_t dummy_val);

void mock_ads1299_set_default_frame(const uint8_t frame[ADS1299_FRAME_SIZE]);
void mock_ads1299_push_frame(const uint8_t frame[ADS1299_FRAME_SIZE]);

void mock_gpio_set_drdy_sequence(const int *levels, size_t count, int tail_level);
void mock_gpio_set_input_level(gpio_num_t pin, int level);
bool mock_gpio_trigger_drdy_isr(gpio_num_t pin);

void mock_inject_gpio_config_error(esp_err_t err);
void mock_inject_spi_add_error(esp_err_t err);
void mock_inject_isr_install_error(esp_err_t err);
void mock_inject_isr_add_error(esp_err_t err);
void mock_inject_spi_tx_error_at_call(int call_index_from_now, esp_err_t err);

uint32_t mock_wait_for_rdatac_frames(uint32_t target_count, uint32_t timeout_ms);
uint32_t mock_wait_for_spi_tx_count(uint32_t target_count, uint32_t timeout_ms);
void mock_advance_time_us(int64_t delta_us);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_ESP_IDF_H */
