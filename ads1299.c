#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "ads1299.h"

static const char *TAG = "ADS1299";

/* Safe inter-byte decode and CS hold delays (>= 4 tCLKs = ~1.95 us at 2.048 MHz). */
#define ADS1299_T_SDECODE_US            5U
#define ADS1299_T_SCCS_US               5U

/* 32-byte aligned transfer buffer size (covers 27-byte frame + 4B DMA / 32B cache alignment). */
#define ADS1299_DMA_BUF_ALIGN           32U
#define ADS1299_DMA_BUF_SIZE            (((ADS1299_FRAME_SIZE + ADS1299_DMA_BUF_ALIGN - 1U) / ADS1299_DMA_BUF_ALIGN) * ADS1299_DMA_BUF_ALIGN)

/* Internal acquisition task stack size (only performs SPI polling + frame parse). */
#define ADS1299_ACQ_TASK_STACK_SIZE     3072U

/* Self-test DRDY edge timeout in milliseconds. */
#define ADS1299_DRDY_TIMEOUT_MS         250U

/* Full-scale positive divisor per ADS1299 datasheet: 1 LSB = VREF / (Gain * 2^23). */
#define ADS1299_FULL_SCALE_COUNTS       8388608LL

/* --------------------------------------------------------------------------
 * Private lock-free SPSC chunk ring buffer
 * -------------------------------------------------------------------------- */
typedef struct {
    ads1299_sample_t *buf;              /* Flat array of capacity * chunk_samples entries */
    uint32_t          capacity;         /* Total slot count; power of two and >= 2 */
    uint32_t          chunk_samples;    /* Samples per chunk slot */
    uint32_t          mask;             /* capacity - 1, for modulo indexing */
    _Atomic uint32_t  head;             /* Monotonic producer slot counter */
    _Atomic uint32_t  tail;             /* Monotonic consumer slot counter */
} ads1299_chunkring_t;

struct ads1299_dma_ctx {
    /* ── Aligned SPI transfer buffer ──────────────────────────────── */
    uint8_t            *dma_buf;        /* Aligned DMA-capable RX buffer */

    /* ── DRDY ISR <-> acquisition task handoff ────────────────────── */
    portMUX_TYPE        isr_lock;       /* Protects timestamp/pending/dropped_count */
    int64_t             drdy_timestamp; /* Timestamp of latest DRDY falling edge */
    bool                drdy_pending;   /* True when an unread DRDY edge is waiting */
    uint64_t            dropped_count;  /* Samples dropped (missed DRDY or SPI error) */

    /* ── Chunk ring buffer (acq_task producer -> handler_task consumer) */
    ads1299_chunkring_t ring;
    uint32_t            sample_count;   /* Samples written into ring's current slot */
    _Atomic uint64_t    overflow_count; /* Chunks dropped because ring was full */

    /* ── Worker tasks & lifecycle ─────────────────────────────────── */
    TaskHandle_t        acq_task;
    SemaphoreHandle_t   acq_done_sem;
    TaskHandle_t        handler_task;
    SemaphoreHandle_t   handler_done_sem;
    _Atomic bool        stop_requested;
    _Atomic esp_err_t   pending_error;

    /* ── User callbacks ───────────────────────────────────────────── */
    ads1299_chunk_cb_t  on_chunk;
    ads1299_error_cb_t  on_error;
    void               *cb_ctx;
};

static esp_err_t ads1299_chunkring_init(ads1299_chunkring_t *r, uint32_t capacity, uint32_t chunk_samples)
{
    if (!r || chunk_samples == 0 || capacity < 2U || (capacity & (capacity - 1U)) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    if ((size_t)capacity > SIZE_MAX / (size_t)chunk_samples) {
        return ESP_ERR_NO_MEM;
    }

    size_t total_samples = (size_t)capacity * (size_t)chunk_samples;
    r->buf = calloc(total_samples, sizeof(*r->buf));
    if (!r->buf) {
        return ESP_ERR_NO_MEM;
    }

    r->capacity = capacity;
    r->chunk_samples = chunk_samples;
    r->mask = capacity - 1U;
    atomic_init(&r->head, 0U);
    atomic_init(&r->tail, 0U);
    return ESP_OK;
}

static void ads1299_chunkring_free(ads1299_chunkring_t *r)
{
    if (!r) {
        return;
    }
    free(r->buf);
    r->buf = NULL;
    r->capacity = 0;
    r->chunk_samples = 0;
    r->mask = 0;
    atomic_store_explicit(&r->head, 0U, memory_order_relaxed);
    atomic_store_explicit(&r->tail, 0U, memory_order_relaxed);
}

static uint32_t ads1299_chunkring_available(const ads1299_chunkring_t *r)
{
    uint32_t head = atomic_load_explicit(&r->head, memory_order_acquire);
    uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
    return head - tail;
}

static uint32_t ads1299_chunkring_free_slots(const ads1299_chunkring_t *r)
{
    uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    uint32_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
    return r->capacity - (head - tail);
}

static ads1299_sample_t *ads1299_chunkring_write_ptr(const ads1299_chunkring_t *r, uint32_t sample_idx)
{
    uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    return &r->buf[(head & r->mask) * r->chunk_samples + sample_idx];
}

static bool ads1299_chunkring_commit(ads1299_chunkring_t *r)
{
    if (ads1299_chunkring_free_slots(r) == 0U) {
        return false;
    }
    uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    atomic_store_explicit(&r->head, head + 1U, memory_order_release);
    return true;
}

static const ads1299_sample_t *ads1299_chunkring_read_ptr(const ads1299_chunkring_t *r)
{
    uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
    (void)atomic_load_explicit(&r->head, memory_order_acquire);
    return &r->buf[(tail & r->mask) * r->chunk_samples];
}

static void ads1299_chunkring_release(ads1299_chunkring_t *r)
{
    uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
    atomic_store_explicit(&r->tail, tail + 1U, memory_order_release);
}

/* --------------------------------------------------------------------------
 * Private state & SPI helpers (caller holds dev->mutex when applicable)
 * -------------------------------------------------------------------------- */
static inline bool ads1299_get_rdatac(const ads1299_t *dev)
{
    return __atomic_load_n(&dev->rdatac_active, __ATOMIC_ACQUIRE);
}

static inline void ads1299_set_rdatac(ads1299_t *dev, bool active)
{
    __atomic_store_n(&dev->rdatac_active, active, __ATOMIC_RELEASE);
}

static inline esp_err_t ads1299_validate_channel(uint8_t channel)
{
    return (channel >= 1U && channel <= ADS1299_NUM_CHANNELS) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

static inline esp_err_t ads1299_lock(ads1299_t *dev)
{
    if (!dev->mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    return (xSemaphoreTake(dev->mutex, portMAX_DELAY) == pdTRUE) ? ESP_OK : ESP_ERR_TIMEOUT;
}

static inline void ads1299_unlock(ads1299_t *dev)
{
    if (dev->mutex) {
        xSemaphoreGive(dev->mutex);
    }
}

static uint32_t ads1299_gain_to_factor(ads1299_pga_gain_t gain)
{
    switch (gain) {
        case ADS1299_PGA_GAIN_1:  return 1U;
        case ADS1299_PGA_GAIN_2:  return 2U;
        case ADS1299_PGA_GAIN_4:  return 4U;
        case ADS1299_PGA_GAIN_6:  return 6U;
        case ADS1299_PGA_GAIN_8:  return 8U;
        case ADS1299_PGA_GAIN_12: return 12U;
        case ADS1299_PGA_GAIN_24: return 24U;
        default:                  return 0U;
    }
}

static esp_err_t ads1299_send_cmd_locked(ads1299_t *dev, uint8_t cmd)
{
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t cmd_byte = cmd;
    spi_transaction_t t = {0};
    t.length = 8;
    t.tx_buffer = &cmd_byte;

    ESP_RETURN_ON_ERROR(spi_device_polling_transmit(dev->spi_handle, &t), TAG, "SPI command failed");
    esp_rom_delay_us(ADS1299_T_SCCS_US);
    return ESP_OK;
}

static esp_err_t ads1299_write_regs_locked(ads1299_t *dev, uint8_t start_reg, const uint8_t *data, size_t count)
{
    if (!data || count == 0 || start_reg > ADS1299_MAX_REG_ADDR ||
        count > (size_t)(ADS1299_NUM_REGISTERS - start_reg)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_get_rdatac(dev)) {
        ESP_LOGW(TAG, "WREG rejected: device is in RDATAC (streaming) mode");
        return ESP_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < count; i++) {
        uint8_t r = (uint8_t)(start_reg + i);
        if (ADS1299_REG_IS_READONLY(r)) {
            ESP_LOGE(TAG, "Attempt to write read-only register 0x%02X", r);
            return ESP_ERR_INVALID_ARG;
        }
    }

    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(dev->spi_handle, portMAX_DELAY), TAG, "Acquire bus failed");

    uint8_t tx_cmd[2] = {
        (uint8_t)(ADS1299_CMD_WREG | (start_reg & 0x1FU)),
        (uint8_t)(count - 1U)
    };
    spi_transaction_t t_cmd = {0};
    t_cmd.flags = SPI_TRANS_CS_KEEP_ACTIVE;
    t_cmd.length = 16;
    t_cmd.tx_buffer = tx_cmd;

    esp_err_t err = spi_device_polling_transmit(dev->spi_handle, &t_cmd);
    if (err != ESP_OK) {
        spi_device_release_bus(dev->spi_handle);
        return err;
    }

    esp_rom_delay_us(ADS1299_T_SDECODE_US);

    uint8_t tx_payload[ADS1299_NUM_REGISTERS];
    memcpy(tx_payload, data, count);

    spi_transaction_t t_data = {0};
    t_data.length = count * 8U;
    t_data.tx_buffer = tx_payload;

    err = spi_device_polling_transmit(dev->spi_handle, &t_data);
    spi_device_release_bus(dev->spi_handle);

    if (err == ESP_OK) {
        esp_rom_delay_us(ADS1299_T_SCCS_US);
    }
    return err;
}

static esp_err_t ads1299_read_regs_locked(ads1299_t *dev, uint8_t start_reg, uint8_t *data, size_t count)
{
    if (!data || count == 0 || start_reg > ADS1299_MAX_REG_ADDR ||
        count > (size_t)(ADS1299_NUM_REGISTERS - start_reg)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_get_rdatac(dev)) {
        ESP_LOGW(TAG, "RREG rejected: device is in RDATAC (streaming) mode");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(dev->spi_handle, portMAX_DELAY), TAG, "Acquire bus failed");

    uint8_t tx_cmd[2] = {
        (uint8_t)(ADS1299_CMD_RREG | (start_reg & 0x1FU)),
        (uint8_t)(count - 1U)
    };
    spi_transaction_t t_cmd = {0};
    t_cmd.flags = SPI_TRANS_CS_KEEP_ACTIVE;
    t_cmd.length = 16;
    t_cmd.tx_buffer = tx_cmd;

    esp_err_t err = spi_device_polling_transmit(dev->spi_handle, &t_cmd);
    if (err != ESP_OK) {
        spi_device_release_bus(dev->spi_handle);
        return err;
    }

    esp_rom_delay_us(ADS1299_T_SDECODE_US);

    uint8_t rx_payload[ADS1299_NUM_REGISTERS] = {0};
    spi_transaction_t t_data = {0};
    t_data.length = count * 8U;
    t_data.rxlength = count * 8U;
    t_data.rx_buffer = rx_payload;

    err = spi_device_polling_transmit(dev->spi_handle, &t_data);
    spi_device_release_bus(dev->spi_handle);

    if (err == ESP_OK) {
        memcpy(data, rx_payload, count);
        esp_rom_delay_us(ADS1299_T_SCCS_US);
    }
    return err;
}

static esp_err_t ads1299_write_reg_locked(ads1299_t *dev, uint8_t reg, uint8_t value)
{
    return ads1299_write_regs_locked(dev, reg, &value, 1U);
}

static esp_err_t ads1299_read_reg_locked(ads1299_t *dev, uint8_t reg, uint8_t *value)
{
    return ads1299_read_regs_locked(dev, reg, value, 1U);
}

static esp_err_t ads1299_read_data_locked(ads1299_t *dev, uint8_t *buffer)
{
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(dev->spi_handle, portMAX_DELAY), TAG, "Failed to acquire SPI bus");

    uint8_t cmd = ADS1299_CMD_RDATA;
    spi_transaction_t t_cmd = {
        .length = 8,
        .tx_buffer = &cmd,
        .flags = SPI_TRANS_CS_KEEP_ACTIVE
    };

    esp_err_t err = spi_device_polling_transmit(dev->spi_handle, &t_cmd);
    if (err != ESP_OK) {
        spi_device_release_bus(dev->spi_handle);
        ESP_LOGE(TAG, "RDATA cmd failed: %s", esp_err_to_name(err));
        return err;
    }

    esp_rom_delay_us(ADS1299_T_SDECODE_US);

    spi_transaction_t t_data = {
        .length = ADS1299_FRAME_SIZE * 8U,
        .rxlength = ADS1299_FRAME_SIZE * 8U,
        .tx_buffer = NULL,
        .rx_buffer = buffer
    };
    err = spi_device_polling_transmit(dev->spi_handle, &t_data);
    spi_device_release_bus(dev->spi_handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RDATA payload read failed: %s", esp_err_to_name(err));
    }
    return err;
}

static esp_err_t ads1299_start_locked(ads1299_t *dev)
{
    if (dev->config.start_pin != GPIO_NUM_NC) {
        return gpio_set_level(dev->config.start_pin, 1);
    }
    return ads1299_send_cmd_locked(dev, ADS1299_CMD_START);
}

static esp_err_t ads1299_stop_locked(ads1299_t *dev)
{
    if (dev->config.start_pin != GPIO_NUM_NC) {
        ESP_RETURN_ON_ERROR(gpio_set_level(dev->config.start_pin, 0), TAG, "START low failed");
    }
    return ads1299_send_cmd_locked(dev, ADS1299_CMD_STOP);
}

static esp_err_t ads1299_reset_hardware_locked(ads1299_t *dev)
{
    if (dev->config.reset_pin == GPIO_NUM_NC) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    ESP_RETURN_ON_ERROR(gpio_set_level(dev->config.reset_pin, 0), TAG, "RESET low failed");
    esp_rom_delay_us(ADS1299_T_RESET); /* Hold LOW >= 18 tCLKs (~9 us) */
    ESP_RETURN_ON_ERROR(gpio_set_level(dev->config.reset_pin, 1), TAG, "RESET high failed");

    /* Section 10.1.1 mandates waiting t_POR (2^18 tCLKs ~ 128 ms) post-reset. */
    vTaskDelay(pdMS_TO_TICKS(150));

    /* ADS1299 resets into RDATAC mode by default. */
    ads1299_set_rdatac(dev, true);
    return ESP_OK;
}

static esp_err_t ads1299_reset_software_locked(ads1299_t *dev)
{
    esp_err_t ret = ads1299_send_cmd_locked(dev, ADS1299_CMD_RESET);
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(150));
        ads1299_set_rdatac(dev, true);
    }
    return ret;
}

static esp_err_t ads1299_disable_rdatac_locked(ads1299_t *dev)
{
    esp_err_t ret = ads1299_send_cmd_locked(dev, ADS1299_CMD_SDATAC);
    if (ret == ESP_OK) {
        ads1299_set_rdatac(dev, false);
        esp_rom_delay_us(ADS1299_T_SDATAC);
    }
    return ret;
}

static esp_err_t ads1299_enable_rdatac_locked(ads1299_t *dev)
{
    esp_err_t ret = ads1299_send_cmd_locked(dev, ADS1299_CMD_RDATAC);
    if (ret == ESP_OK) {
        ads1299_set_rdatac(dev, true);
        esp_rom_delay_us(ADS1299_T_RDATAC);
    }
    return ret;
}

static esp_err_t ads1299_wait_drdy_edge(const ads1299_t *dev, uint32_t timeout_ms)
{
    int64_t deadline_us = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);

    /* Wait for DRDY high first so we observe a fresh falling edge. */
    while (gpio_get_level(dev->config.drdy_pin) == 0) {
        if (esp_timer_get_time() >= deadline_us) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }

    /* Wait for DRDY falling edge (high -> low). */
    while (gpio_get_level(dev->config.drdy_pin) == 1) {
        if (esp_timer_get_time() >= deadline_us) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }

    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Public lifecycle API
 * -------------------------------------------------------------------------- */
ads1299_t ads1299_create(const ads1299_config_t *cfg)
{
    ads1299_t dev = {0};
    if (cfg) {
        dev.config = *cfg;
    }
    return dev;
}

esp_err_t ads1299_init(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (dev->config.drdy_pin == GPIO_NUM_NC ||
        ads1299_sample_rate_to_hz(dev->config.sample_rate) == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Initializing ADS1299");

    esp_err_t err = ESP_OK;

    /* 1. GPIO setup */
    uint64_t out_mask = 0;
    if (dev->config.reset_pin != GPIO_NUM_NC) {
        out_mask |= (1ULL << dev->config.reset_pin);
    }
    if (dev->config.start_pin != GPIO_NUM_NC) {
        out_mask |= (1ULL << dev->config.start_pin);
    }
    if (out_mask != 0) {
        gpio_config_t io_cfg = {
            .pin_bit_mask = out_mask,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        ESP_RETURN_ON_ERROR(gpio_config(&io_cfg), TAG, "GPIO config failed");
    }

    gpio_config_t drdy_config = {
        .pin_bit_mask = (1ULL << dev->config.drdy_pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    ESP_RETURN_ON_ERROR(gpio_config(&drdy_config), TAG, "DRDY GPIO config failed");

    if (dev->config.reset_pin != GPIO_NUM_NC) {
        gpio_set_level(dev->config.reset_pin, 1);
    }
    if (dev->config.start_pin != GPIO_NUM_NC) {
        gpio_set_level(dev->config.start_pin, 0);
    }

    /* 2. SPI device add (SPI Mode 1: CPOL=0, CPHA=1) */
    int spi_clk = (dev->config.spi_clock_hz > 0) ? dev->config.spi_clock_hz : ADS1299_DEFAULT_SPI_CLOCK_HZ;
    spi_device_interface_config_t dev_cfg = {
        .mode = 1,
        .clock_speed_hz = spi_clk,
        .spics_io_num = dev->config.cs_pin,
        .cs_ena_pretrans = 4,
        .cs_ena_posttrans = 8,
        .queue_size = 1,
        .post_cb = NULL
    };
    err = spi_bus_add_device(dev->config.spi_host, &dev_cfg, &dev->spi_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI add failed: %s", esp_err_to_name(err));
        return err;
    }

    dev->mutex = xSemaphoreCreateMutex();
    if (!dev->mutex) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    ads1299_set_rdatac(dev, true);

    /* 3. Allow analog rails and VCAP1 to settle post power-on */
    vTaskDelay(pdMS_TO_TICKS(250));

    /* 4. Hardware reset (or software reset when reset_pin == GPIO_NUM_NC) */
    if (dev->config.reset_pin != GPIO_NUM_NC) {
        err = ads1299_reset_hardware_locked(dev);
    } else {
        err = ads1299_reset_software_locked(dev);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Reset failed: %s", esp_err_to_name(err));
        goto fail;
    }

    /* 5. Issue SDATAC to exit power-on default RDATAC mode before register access */
    err = ads1299_disable_rdatac_locked(dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SDATAC failed: %s", esp_err_to_name(err));
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    /* 6. Verify Device ID with bounded retries */
    uint8_t dev_id = 0;
    int attempts = 0;
    for (attempts = 1; attempts <= 50; attempts++) {
        err = ads1299_read_reg_locked(dev, ADS1299_REG_ID, &dev_id);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Read ID failed: %s", esp_err_to_name(err));
            goto fail;
        }
        if (dev_id != 0x00 && dev_id != 0xFF) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (dev_id == 0x00 || dev_id == 0xFF) {
        ESP_LOGE(TAG, "ADS1299 not responding (ID=0x%02X after %d attempts)", dev_id, attempts);
        err = ESP_ERR_NOT_FOUND;
        goto fail;
    }

    ESP_LOGI(TAG, "Hardware Device ID: 0x%02X after %d attempt(s)", dev_id, attempts);
    switch (dev_id & 0x1FU) {
        case 0x1C:
            ESP_LOGI(TAG, "ADS1299-4 detected");
            break;
        case 0x1D:
            ESP_LOGI(TAG, "ADS1299-6 detected");
            break;
        case 0x1E:
            ESP_LOGI(TAG, "ADS1299-8 detected");
            break;
        default:
            ESP_LOGW(TAG, "Unknown ADS1299 device ID: 0x%02X", dev_id);
            break;
    }

    /* 7. Configure data rate, test defaults, and internal reference buffer */
    err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG1, (uint8_t)(0x90U | (dev->config.sample_rate & ADS1299_CONFIG1_DR_MASK)));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Write CONFIG1 failed: %s", esp_err_to_name(err));
        goto fail;
    }
    err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG2, 0xC0U);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Write CONFIG2 failed: %s", esp_err_to_name(err));
        goto fail;
    }
    err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG3, 0xE0U);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Write CONFIG3 failed: %s", esp_err_to_name(err));
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(200)); /* Allow internal VREF buffer to settle */

    /* 8. Set all channels to default normal input, gain 1, powered up */
    const uint8_t default_chset[ADS1299_NUM_CHANNELS] = {0};
    err = ads1299_write_regs_locked(dev, ADS1299_REG_CH1SET, default_chset, ADS1299_NUM_CHANNELS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Write CHnSET defaults failed: %s", esp_err_to_name(err));
        goto fail;
    }

    dev->initialized = true;
    ESP_LOGI(TAG, "ADS1299 initialized and ready");
    return ESP_OK;

fail:
    if (dev->spi_handle) {
        spi_bus_remove_device(dev->spi_handle);
        dev->spi_handle = NULL;
    }
    if (dev->mutex) {
        vSemaphoreDelete(dev->mutex);
        dev->mutex = NULL;
    }
    ads1299_set_rdatac(dev, false);
    dev->initialized = false;
    return err;
}

esp_err_t ads1299_deinit(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "Deinitializing ADS1299");

    ads1299_stop_continuous(dev);

    if (dev->config.start_pin != GPIO_NUM_NC) {
        gpio_set_level(dev->config.start_pin, 0);
    }

    if (dev->spi_handle) {
        spi_bus_remove_device(dev->spi_handle);
        dev->spi_handle = NULL;
    }

    if (dev->mutex) {
        vSemaphoreDelete(dev->mutex);
        dev->mutex = NULL;
    }

    ads1299_set_rdatac(dev, false);
    dev->initialized = false;

    ESP_LOGI(TAG, "ADS1299 deinitialized");
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Public register & command API
 * -------------------------------------------------------------------------- */
esp_err_t ads1299_write_register(ads1299_t *dev, uint8_t reg, uint8_t value)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_write_reg_locked(dev, reg, value);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_read_register(ads1299_t *dev, uint8_t reg, uint8_t *value)
{
    if (!dev || !value) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_read_reg_locked(dev, reg, value);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_write_registers(ads1299_t *dev, uint8_t start_reg, const uint8_t *data, size_t count)
{
    if (!dev || !data || count == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_write_regs_locked(dev, start_reg, data, count);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_read_registers(ads1299_t *dev, uint8_t start_reg, uint8_t *data, size_t count)
{
    if (!dev || !data || count == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_read_regs_locked(dev, start_reg, data, count);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_update_register_masked(ads1299_t *dev, uint8_t reg, uint8_t mask, uint8_t value)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (reg > ADS1299_MAX_REG_ADDR || ADS1299_REG_IS_READONLY(reg)) {
        ESP_LOGE(TAG, "Invalid or read-only register 0x%02X", reg);
        return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    esp_err_t err = ESP_OK;
    if (ads1299_get_rdatac(dev)) {
        ESP_LOGW(TAG, "WREG rejected: device is in RDATAC (streaming) mode");
        err = ESP_ERR_INVALID_STATE;
        goto out;
    }

    uint8_t current = 0;
    err = ads1299_read_reg_locked(dev, reg, &current);
    if (err != ESP_OK) {
        goto out;
    }

    uint8_t newv = (uint8_t)((current & (uint8_t)~mask) | (value & mask));
    if (newv != current) {
        err = ads1299_write_reg_locked(dev, reg, newv);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to write reg 0x%02X: %s", reg, esp_err_to_name(err));
            goto out;
        }
        ESP_LOGD(TAG, "Register 0x%02X updated: 0x%02X -> 0x%02X", reg, current, newv);
    } else {
        ESP_LOGD(TAG, "Register 0x%02X unchanged", reg);
    }

out:
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_send_command(ads1299_t *dev, uint8_t cmd)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_send_cmd_locked(dev, cmd);
    if (err == ESP_OK) {
        if (cmd == ADS1299_CMD_RDATAC || cmd == ADS1299_CMD_RESET) {
            ads1299_set_rdatac(dev, true);
        } else if (cmd == ADS1299_CMD_SDATAC) {
            ads1299_set_rdatac(dev, false);
        }
    }
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_read_data(ads1299_t *dev, uint8_t *buffer)
{
    if (!dev || !buffer) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_read_data_locked(dev, buffer);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_read_sample(ads1299_t *dev, ads1299_sample_t *sample)
{
    if (!dev || !sample) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buffer[ADS1299_FRAME_SIZE] = {0};
    ESP_RETURN_ON_ERROR(ads1299_read_data(dev, buffer), TAG, "Read frame failed");

    ads1299_parse_frame(buffer, esp_timer_get_time(), sample);
    return ESP_OK;
}

esp_err_t ads1299_start(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_start_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_stop(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_stop_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_reset_hardware(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_reset_hardware_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_reset_software(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_reset_software_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_standby(ads1299_t *dev)
{
    return ads1299_send_command(dev, ADS1299_CMD_STANDBY);
}

esp_err_t ads1299_wakeup(ads1299_t *dev)
{
    esp_err_t ret = ads1299_send_command(dev, ADS1299_CMD_WAKEUP);
    if (ret == ESP_OK) {
        esp_rom_delay_us(ADS1299_T_WAKEUP);
    }
    return ret;
}

esp_err_t ads1299_enable_continuous_read(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_enable_rdatac_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_disable_continuous_read(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->spi_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_disable_rdatac_locked(dev);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_self_test(ads1299_t *dev,
                            ads1299_sample_t *short_sample,
                            ads1299_sample_t *test_sample)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized || dev->dma_ctx != NULL || ads1299_get_rdatac(dev)) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    if (dev->dma_ctx != NULL || ads1299_get_rdatac(dev)) {
        ads1299_unlock(dev);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    uint32_t rate_hz = ads1299_sample_rate_to_hz(dev->config.sample_rate);
    uint32_t settle_ms = (rate_hz > 0U) ? ((4000U / rate_hz) + 10U) : 25U;
    if (settle_ms < 25U) {
        settle_ms = 25U;
    }

    uint8_t raw[ADS1299_FRAME_SIZE] = {0};
    ads1299_sample_t local_sample = {0};
    uint8_t ch_cfg[ADS1299_NUM_CHANNELS];

    /* 1. Shorted-input baseline check */
    memset(ch_cfg, 0x01, sizeof(ch_cfg));
    err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG2, 0xC0U);
    if (err != ESP_OK) {
        goto restore;
    }
    err = ads1299_write_regs_locked(dev, ADS1299_REG_CH1SET, ch_cfg, ADS1299_NUM_CHANNELS);
    if (err != ESP_OK) {
        goto restore;
    }
    err = ads1299_start_locked(dev);
    if (err != ESP_OK) {
        goto restore;
    }

    vTaskDelay(pdMS_TO_TICKS(settle_ms));
    err = ads1299_wait_drdy_edge(dev, ADS1299_DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Self-test shorted-input DRDY timeout");
        goto restore;
    }
    err = ads1299_read_data_locked(dev, raw);
    if (err != ESP_OK) {
        goto restore;
    }
    ads1299_parse_frame(raw, esp_timer_get_time(), &local_sample);
    if (short_sample) {
        *short_sample = local_sample;
    }
    ESP_LOGI(TAG, "Self-test Short Status: 0x%02X 0x%02X 0x%02X | CH1: %ld",
             local_sample.status[0], local_sample.status[1], local_sample.status[2],
             (long)local_sample.channels[0]);

    /* 2. Internal test-signal verification */
    memset(ch_cfg, 0x05, sizeof(ch_cfg));
    err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG2, 0xD0U);
    if (err != ESP_OK) {
        goto restore;
    }
    err = ads1299_write_regs_locked(dev, ADS1299_REG_CH1SET, ch_cfg, ADS1299_NUM_CHANNELS);
    if (err != ESP_OK) {
        goto restore;
    }

    vTaskDelay(pdMS_TO_TICKS(settle_ms));
    err = ads1299_wait_drdy_edge(dev, ADS1299_DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Self-test test-signal DRDY timeout");
        goto restore;
    }
    err = ads1299_read_data_locked(dev, raw);
    if (err != ESP_OK) {
        goto restore;
    }
    ads1299_parse_frame(raw, esp_timer_get_time(), &local_sample);
    if (test_sample) {
        *test_sample = local_sample;
    }
    ESP_LOGI(TAG, "Self-test Signal Status: 0x%02X 0x%02X 0x%02X | CH1: %ld",
             local_sample.status[0], local_sample.status[1], local_sample.status[2],
             (long)local_sample.channels[0]);

restore:
    (void)ads1299_stop_locked(dev);
    (void)ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG2, 0xC0U);
    memset(ch_cfg, 0x00, sizeof(ch_cfg));
    (void)ads1299_write_regs_locked(dev, ADS1299_REG_CH1SET, ch_cfg, ADS1299_NUM_CHANNELS);

    ads1299_unlock(dev);
    return err;
}

/* --------------------------------------------------------------------------
 * Continuous acquisition engine:
 *   DRDY ISR (IRAM_ATTR) -> acq_task (SPI polling + parse) -> SPSC chunk ring
 *                        -> handler_task (user on_chunk / on_error callbacks)
 * -------------------------------------------------------------------------- */
static void IRAM_ATTR drdy_isr_handler(void *arg)
{
    ads1299_t *dev = (ads1299_t *)arg;
    ads1299_dma_ctx_t *ctx = dev->dma_ctx;
    if (!ctx || atomic_load_explicit(&ctx->stop_requested, memory_order_relaxed)) {
        return;
    }

    int64_t now = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&ctx->isr_lock);
    if (ctx->drdy_pending) {
        ctx->dropped_count++;
    }
    ctx->drdy_timestamp = now;
    ctx->drdy_pending = true;
    portEXIT_CRITICAL_ISR(&ctx->isr_lock);

    BaseType_t higher_woken = pdFALSE;
    vTaskNotifyGiveFromISR(ctx->acq_task, &higher_woken);
    portYIELD_FROM_ISR(higher_woken);
}

static void ads1299_acq_task(void *arg)
{
    ads1299_t *dev = (ads1299_t *)arg;
    ads1299_dma_ctx_t *ctx = dev->dma_ctx;

    spi_transaction_t trans = {0};
    trans.length = ADS1299_FRAME_SIZE * 8U;
    trans.rxlength = ADS1299_FRAME_SIZE * 8U;
    trans.tx_buffer = NULL;
    trans.rx_buffer = ctx->dma_buf;
    uint32_t overflow_dropped = 0U;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (atomic_load_explicit(&ctx->stop_requested, memory_order_acquire)) {
            break;
        }

        bool has_sample = false;
        int64_t timestamp_us = 0;

        portENTER_CRITICAL(&ctx->isr_lock);
        has_sample = ctx->drdy_pending;
        timestamp_us = ctx->drdy_timestamp;
        ctx->drdy_pending = false;
        portEXIT_CRITICAL(&ctx->isr_lock);

        if (!has_sample || !ads1299_get_rdatac(dev)) {
            continue;
        }

        esp_err_t err = spi_device_polling_transmit(dev->spi_handle, &trans);
        if (err != ESP_OK) {
            portENTER_CRITICAL(&ctx->isr_lock);
            ctx->dropped_count++;
            portEXIT_CRITICAL(&ctx->isr_lock);

            if (ctx->on_error) {
                atomic_store_explicit(&ctx->pending_error, err, memory_order_release);
                xTaskNotify(ctx->handler_task, 1U, eSetValueWithOverwrite);
            }
            continue;
        }

        if (ctx->sample_count == 0U && ads1299_chunkring_free_slots(&ctx->ring) == 0U) {
            portENTER_CRITICAL(&ctx->isr_lock);
            ctx->dropped_count++;
            portEXIT_CRITICAL(&ctx->isr_lock);
            if (overflow_dropped == 0U) {
                atomic_fetch_add_explicit(&ctx->overflow_count, 1ULL, memory_order_relaxed);
            }
            overflow_dropped++;
            if (overflow_dropped >= ctx->ring.chunk_samples) {
                overflow_dropped = 0U;
            }
            continue;
        }
        overflow_dropped = 0U;

        ads1299_sample_t *dst = ads1299_chunkring_write_ptr(&ctx->ring, ctx->sample_count);
        ads1299_parse_frame(ctx->dma_buf, timestamp_us, dst);
        ctx->sample_count++;

        if (ctx->sample_count < ctx->ring.chunk_samples) {
            continue;
        }

        ctx->sample_count = 0;

        if (!ads1299_chunkring_commit(&ctx->ring)) {
            atomic_fetch_add_explicit(&ctx->overflow_count, 1ULL, memory_order_relaxed);
            continue;
        }

        xTaskNotify(ctx->handler_task, 1U, eSetValueWithOverwrite);
    }

    xSemaphoreGive(ctx->acq_done_sem);
    vTaskDelete(NULL);
}

static void ads1299_handler_task(void *arg)
{
    ads1299_t *dev = (ads1299_t *)arg;
    ads1299_dma_ctx_t *ctx = dev->dma_ctx;

    for (;;) {
        xTaskNotifyWait(0, UINT32_MAX, NULL, portMAX_DELAY);

        if (atomic_load_explicit(&ctx->stop_requested, memory_order_acquire)) {
            break;
        }

        esp_err_t err = atomic_exchange_explicit(&ctx->pending_error, ESP_OK, memory_order_acq_rel);
        if (err != ESP_OK && ctx->on_error) {
            ctx->on_error(err, ctx->cb_ctx);
        }

        while (ads1299_chunkring_available(&ctx->ring) > 0U) {
            if (atomic_load_explicit(&ctx->stop_requested, memory_order_acquire)) {
                break;
            }

            const ads1299_sample_t *samples = ads1299_chunkring_read_ptr(&ctx->ring);

            portENTER_CRITICAL(&ctx->isr_lock);
            uint64_t dropped = ctx->dropped_count;
            portEXIT_CRITICAL(&ctx->isr_lock);

            uint64_t overflows = atomic_load_explicit(&ctx->overflow_count, memory_order_relaxed);

            ads1299_chunk_t chunk = {
                .samples = samples,
                .n_samples = ctx->ring.chunk_samples,
                .first_timestamp_us = samples[0].timestamp_us,
                .last_timestamp_us = samples[ctx->ring.chunk_samples - 1U].timestamp_us,
                .dropped_count = (int64_t)dropped,
                .overflow_count = (int64_t)overflows,
            };

            ctx->on_chunk(&chunk, ctx->cb_ctx);
            ads1299_chunkring_release(&ctx->ring);
        }
    }

    xSemaphoreGive(ctx->handler_done_sem);
    vTaskDelete(NULL);
}

static void ads1299_cleanup_ctx(ads1299_t *dev, ads1299_dma_ctx_t *ctx, bool isr_installed)
{
    if (!ctx) {
        return;
    }

    if (isr_installed) {
        gpio_isr_handler_remove(dev->config.drdy_pin);
    }

    atomic_store_explicit(&ctx->stop_requested, true, memory_order_release);

    if (ctx->acq_task) {
        xTaskNotifyGive(ctx->acq_task);
        if (ctx->acq_done_sem) {
            xSemaphoreTake(ctx->acq_done_sem, portMAX_DELAY);
        }
        ctx->acq_task = NULL;
    }

    if (ctx->handler_task) {
        xTaskNotify(ctx->handler_task, 1U, eSetValueWithOverwrite);
        if (ctx->handler_done_sem) {
            xSemaphoreTake(ctx->handler_done_sem, portMAX_DELAY);
        }
        ctx->handler_task = NULL;
    }

    if (ctx->acq_done_sem) {
        vSemaphoreDelete(ctx->acq_done_sem);
    }
    if (ctx->handler_done_sem) {
        vSemaphoreDelete(ctx->handler_done_sem);
    }
    ads1299_chunkring_free(&ctx->ring);
    if (ctx->dma_buf) {
        heap_caps_free(ctx->dma_buf);
    }
    free(ctx);
}

esp_err_t ads1299_start_continuous(ads1299_t *dev, const ads1299_continuous_config_t *cfg)
{
    if (!dev || !cfg || !cfg->on_chunk) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    esp_err_t err = ESP_OK;
    bool isr_installed = false;
    ads1299_dma_ctx_t *ctx = NULL;

    if (dev->dma_ctx) {
        err = ESP_ERR_INVALID_STATE;
        goto unlock_only;
    }

    uint32_t ms = cfg->chunk_duration_ms ? cfg->chunk_duration_ms : ADS1299_DEFAULT_CHUNK_MS;
    uint32_t rate_hz = ads1299_sample_rate_to_hz(dev->config.sample_rate);
    uint64_t chunk_samples_u64 = ((uint64_t)rate_hz * (uint64_t)ms) / 1000ULL;
    if (chunk_samples_u64 == 0ULL || chunk_samples_u64 > UINT32_MAX) {
        err = ESP_ERR_INVALID_ARG;
        goto unlock_only;
    }
    uint32_t chunk_samples = (uint32_t)chunk_samples_u64;

    uint32_t ring_chunks = cfg->ring_buffer_chunks ? cfg->ring_buffer_chunks : ADS1299_RING_BUF_SLOTS;
    if (ring_chunks < 2U) {
        ring_chunks = 2U;
    } else if (ring_chunks > (1U << 30)) {
        err = ESP_ERR_INVALID_ARG;
        goto unlock_only;
    } else {
        ring_chunks--;
        ring_chunks |= ring_chunks >> 1;
        ring_chunks |= ring_chunks >> 2;
        ring_chunks |= ring_chunks >> 4;
        ring_chunks |= ring_chunks >> 8;
        ring_chunks |= ring_chunks >> 16;
        ring_chunks++;
    }

    ctx = calloc(1, sizeof(*ctx));
    if (!ctx) {
        err = ESP_ERR_NO_MEM;
        goto unlock_only;
    }
    dev->dma_ctx = ctx;

    ctx->isr_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    ctx->on_chunk = cfg->on_chunk;
    ctx->on_error = cfg->on_error;
    ctx->cb_ctx = cfg->ctx;
    atomic_init(&ctx->overflow_count, 0ULL);
    atomic_init(&ctx->stop_requested, false);
    atomic_init(&ctx->pending_error, ESP_OK);

    ctx->dma_buf = heap_caps_aligned_calloc(
        ADS1299_DMA_BUF_ALIGN,
        1,
        ADS1299_DMA_BUF_SIZE,
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );
    if (!ctx->dma_buf) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    err = ads1299_chunkring_init(&ctx->ring, ring_chunks, chunk_samples);
    if (err != ESP_OK) {
        goto fail;
    }

    ctx->acq_done_sem = xSemaphoreCreateBinary();
    ctx->handler_done_sem = xSemaphoreCreateBinary();
    if (!ctx->acq_done_sem || !ctx->handler_done_sem) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    uint32_t handler_stack = cfg->task_stack_size ? cfg->task_stack_size : ADS1299_DEFAULT_TASK_STACK_SIZE;
    UBaseType_t handler_prio = cfg->task_priority;
    if (handler_prio == 0) {
        handler_prio = (configMAX_PRIORITIES > 3) ? (configMAX_PRIORITIES - 3) : 1;
    } else if (handler_prio >= configMAX_PRIORITIES) {
        handler_prio = configMAX_PRIORITIES - 1;
    }
    UBaseType_t acq_prio = (handler_prio + 1U < configMAX_PRIORITIES) ? (handler_prio + 1U) : handler_prio;

    /* Create consumer handler task first, then producer acq_task, then arm ISR. */
    BaseType_t ok = xTaskCreatePinnedToCore(
        ads1299_handler_task,
        "ads1299_handler",
        handler_stack,
        dev,
        handler_prio,
        &ctx->handler_task,
        cfg->task_core
    );
    if (ok != pdPASS) {
        ctx->handler_task = NULL;
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    ok = xTaskCreatePinnedToCore(
        ads1299_acq_task,
        "ads1299_acq",
        ADS1299_ACQ_TASK_STACK_SIZE,
        dev,
        acq_prio,
        &ctx->acq_task,
        cfg->task_core
    );
    if (ok != pdPASS) {
        ctx->acq_task = NULL;
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "GPIO ISR service install failed: %s", esp_err_to_name(err));
        goto fail;
    }

    err = gpio_isr_handler_add(dev->config.drdy_pin, drdy_isr_handler, dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO ISR handler add failed: %s", esp_err_to_name(err));
        goto fail;
    }
    isr_installed = true;

    ads1299_unlock(dev);
    return ESP_OK;

fail:
    ads1299_cleanup_ctx(dev, ctx, isr_installed);
    dev->dma_ctx = NULL;
unlock_only:
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_stop_continuous(ads1299_t *dev)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    if (!dev->dma_ctx) {
        ads1299_unlock(dev);
        return ESP_OK;
    }

    ads1299_dma_ctx_t *ctx = dev->dma_ctx;
    ads1299_cleanup_ctx(dev, ctx, true);
    dev->dma_ctx = NULL;

    ads1299_unlock(dev);
    return ESP_OK;
}

bool ads1299_is_running(const ads1299_t *dev)
{
    if (!dev) {
        return false;
    }
    return dev->dma_ctx != NULL;
}

/* --------------------------------------------------------------------------
 * Frame parsing & unit conversion
 * -------------------------------------------------------------------------- */
void ads1299_parse_frame(const uint8_t *raw, int64_t timestamp, ads1299_sample_t *out)
{
    if (!raw || !out) {
        return;
    }

    for (size_t i = 0; i < ADS1299_STATUS_BYTES; i++) {
        out->status[i] = raw[i];
    }

    for (size_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        size_t offset = ADS1299_STATUS_BYTES + ch * ADS1299_BYTES_PER_CHANNEL;
        uint32_t u = ((uint32_t)raw[offset] << 16) |
                     ((uint32_t)raw[offset + 1U] << 8) |
                      (uint32_t)raw[offset + 2U];

        /* Portable sign-extension from 24-bit two's complement to int32_t. */
        out->channels[ch] = (u & 0x00800000U)
                          ? (int32_t)(u | 0xFF000000U)
                          : (int32_t)u;
    }

    out->timestamp_us = timestamp;
}

/* --------------------------------------------------------------------------
 * High-level configuration helpers
 * -------------------------------------------------------------------------- */
esp_err_t ads1299_set_sample_rate(ads1299_t *dev, ads1299_sample_rate_t rate)
{
    if (!dev || ads1299_sample_rate_to_hz(rate) == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    esp_err_t err = ESP_OK;
    if (ads1299_get_rdatac(dev)) {
        err = ESP_ERR_INVALID_STATE;
        goto out;
    }

    uint8_t cur = 0;
    err = ads1299_read_reg_locked(dev, ADS1299_REG_CONFIG1, &cur);
    if (err != ESP_OK) {
        goto out;
    }

    uint8_t newv = (uint8_t)((cur & (uint8_t)~ADS1299_CONFIG1_DR_MASK) | ((uint8_t)rate & ADS1299_CONFIG1_DR_MASK));
    if (newv != cur) {
        err = ads1299_write_reg_locked(dev, ADS1299_REG_CONFIG1, newv);
        if (err != ESP_OK) {
            goto out;
        }
    }
    dev->config.sample_rate = rate;

out:
    ads1299_unlock(dev);
    return err;
}

static esp_err_t ads1299_update_all_channels_masked(ads1299_t *dev, uint8_t mask, uint8_t value)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");

    esp_err_t err = ESP_OK;
    if (ads1299_get_rdatac(dev)) {
        err = ESP_ERR_INVALID_STATE;
        goto out;
    }

    uint8_t regs[ADS1299_NUM_CHANNELS] = {0};
    err = ads1299_read_regs_locked(dev, ADS1299_REG_CH1SET, regs, ADS1299_NUM_CHANNELS);
    if (err != ESP_OK) {
        goto out;
    }

    bool changed = false;
    for (size_t i = 0; i < ADS1299_NUM_CHANNELS; i++) {
        uint8_t updated = (uint8_t)((regs[i] & (uint8_t)~mask) | (value & mask));
        if (updated != regs[i]) {
            regs[i] = updated;
            changed = true;
        }
    }

    if (changed) {
        err = ads1299_write_regs_locked(dev, ADS1299_REG_CH1SET, regs, ADS1299_NUM_CHANNELS);
    }

out:
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_set_channel_gain(ads1299_t *dev, uint8_t channel, ads1299_pga_gain_t gain)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        ESP_LOGE(TAG, "Invalid channel: %u. Must be 1 to %d", channel, ADS1299_NUM_CHANNELS);
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg_addr = (uint8_t)(ADS1299_REG_CH1SET + (channel - 1U));
    return ads1299_update_register_masked(dev, reg_addr, ADS1299_CHSET_GAIN_MASK, ADS1299_CHSET_GAIN_VAL(gain));
}

esp_err_t ads1299_set_all_channels_gain(ads1299_t *dev, ads1299_pga_gain_t gain)
{
    return ads1299_update_all_channels_masked(dev, ADS1299_CHSET_GAIN_MASK, ADS1299_CHSET_GAIN_VAL(gain));
}

esp_err_t ads1299_set_channel_mux(ads1299_t *dev, uint8_t channel, ads1299_input_mux_t mux)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = (uint8_t)(ADS1299_REG_CH1SET + (channel - 1U));
    return ads1299_update_register_masked(dev, reg, ADS1299_CHSET_MUX_MASK, ADS1299_CHSET_MUX_VAL(mux));
}

esp_err_t ads1299_set_all_channels_mux(ads1299_t *dev, ads1299_input_mux_t mux)
{
    return ads1299_update_all_channels_masked(dev, ADS1299_CHSET_MUX_MASK, ADS1299_CHSET_MUX_VAL(mux));
}

esp_err_t ads1299_set_channel_powerdown(ads1299_t *dev, uint8_t channel, bool powerdown)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = (uint8_t)(ADS1299_REG_CH1SET + (channel - 1U));
    return ads1299_update_register_masked(dev, reg, ADS1299_CHSET_PDN_MASK, ADS1299_CHSET_PDN_VAL(powerdown));
}

esp_err_t ads1299_set_all_channels_powerdown(ads1299_t *dev, bool powerdown)
{
    return ads1299_update_all_channels_masked(dev, ADS1299_CHSET_PDN_MASK, ADS1299_CHSET_PDN_VAL(powerdown));
}

esp_err_t ads1299_set_srb1(ads1299_t *dev, bool on)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t val = on ? ADS1299_MISC1_SRB1_ON : ADS1299_MISC1_SRB1_OFF;
    return ads1299_update_register_masked(dev, ADS1299_REG_MISC1, ADS1299_MISC1_SRB1_ON, val);
}

esp_err_t ads1299_set_bias_enabled(ads1299_t *dev, bool enable)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t val = enable ? ADS1299_CONFIG3_BIAS_ON : ADS1299_CONFIG3_BIAS_OFF;
    return ads1299_update_register_masked(dev, ADS1299_REG_CONFIG3, ADS1299_CONFIG3_BIAS_MASK, val);
}

esp_err_t ads1299_set_config4_loff_comp(ads1299_t *dev, bool enable)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return ads1299_update_register_masked(dev, ADS1299_REG_CONFIG4, ADS1299_CONFIG4_LOFF_COMP_MASK,
                                          enable ? ADS1299_CONFIG4_LOFF_COMP_ON : ADS1299_CONFIG4_LOFF_COMP_OFF);
}

esp_err_t ads1299_set_bias_sense(ads1299_t *dev, uint8_t channel, bool positive, bool enable)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = positive ? ADS1299_REG_BIAS_SENSP : ADS1299_REG_BIAS_SENSN;
    uint8_t mask = (uint8_t)(1U << (channel - 1U));
    uint8_t val = enable ? mask : 0x00U;
    return ads1299_update_register_masked(dev, reg, mask, val);
}

esp_err_t ads1299_set_all_bias_sense(ads1299_t *dev, bool positive, uint8_t channel_mask)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t reg = positive ? ADS1299_REG_BIAS_SENSP : ADS1299_REG_BIAS_SENSN;
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_write_reg_locked(dev, reg, channel_mask);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_set_loff_sense(ads1299_t *dev, uint8_t channel, bool positive, bool enable)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = positive ? ADS1299_REG_LOFF_SENSP : ADS1299_REG_LOFF_SENSN;
    uint8_t mask = (uint8_t)(1U << (channel - 1U));
    uint8_t val = enable ? mask : 0x00U;
    return ads1299_update_register_masked(dev, reg, mask, val);
}

esp_err_t ads1299_set_all_loff_sense(ads1299_t *dev, bool positive, uint8_t channel_mask)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t reg = positive ? ADS1299_REG_LOFF_SENSP : ADS1299_REG_LOFF_SENSN;
    ESP_RETURN_ON_ERROR(ads1299_lock(dev), TAG, "Mutex lock failed");
    esp_err_t err = ads1299_write_reg_locked(dev, reg, channel_mask);
    ads1299_unlock(dev);
    return err;
}

esp_err_t ads1299_set_loff_flip(ads1299_t *dev, uint8_t channel, bool flip)
{
    if (!dev) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!dev->initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ads1299_validate_channel(channel) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t mask = (uint8_t)(1U << (channel - 1U));
    uint8_t val = flip ? mask : 0x00U;
    return ads1299_update_register_masked(dev, ADS1299_REG_LOFF_FLIP, mask, val);
}

uint32_t ads1299_sample_rate_to_hz(ads1299_sample_rate_t rate)
{
    switch (rate) {
        case ADS1299_DR_16kSPS: return 16000U;
        case ADS1299_DR_8kSPS:  return 8000U;
        case ADS1299_DR_4kSPS:  return 4000U;
        case ADS1299_DR_2kSPS:  return 2000U;
        case ADS1299_DR_1kSPS:  return 1000U;
        case ADS1299_DR_500SPS: return 500U;
        case ADS1299_DR_250SPS: return 250U;
        default:                return 0U;
    }
}

int32_t ads1299_count_to_microvolts(int32_t signed_count, uint32_t vref_millivolts, ads1299_pga_gain_t gain)
{
    uint32_t gain_factor = ads1299_gain_to_factor(gain);
    if (gain_factor == 0U) {
        ESP_LOGE(TAG, "Invalid gain value: %d", (int)gain);
        return 0;
    }

    int64_t denominator = (int64_t)gain_factor * ADS1299_FULL_SCALE_COUNTS;
    int64_t microvolts = ((int64_t)signed_count * (int64_t)vref_millivolts * 1000LL) / denominator;
    return (int32_t)microvolts;
}

int64_t ads1299_count_to_nanovolts(int32_t signed_count, uint32_t vref_millivolts, ads1299_pga_gain_t gain)
{
    uint32_t gain_factor = ads1299_gain_to_factor(gain);
    if (gain_factor == 0U) {
        ESP_LOGE(TAG, "Invalid gain value: %d", (int)gain);
        return 0;
    }

    int64_t denominator = (int64_t)gain_factor * ADS1299_FULL_SCALE_COUNTS;
    return ((int64_t)signed_count * (int64_t)vref_millivolts * 1000000LL) / denominator;
}

double ads1299_count_to_microvolts_f(int32_t signed_count, uint32_t vref_millivolts, ads1299_pga_gain_t gain)
{
    uint32_t gain_factor = ads1299_gain_to_factor(gain);
    if (gain_factor == 0U) {
        ESP_LOGE(TAG, "Invalid gain value: %d", (int)gain);
        return 0.0;
    }

    double denominator = (double)gain_factor * (double)ADS1299_FULL_SCALE_COUNTS;
    return ((double)signed_count * (double)vref_millivolts * 1000.0) / denominator;
}
