#include "mock_esp_idf.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

struct mock_spi_device {
    spi_host_device_t host;
    spi_device_interface_config_t cfg;
    bool in_use;
};

struct mock_semaphore {
    pthread_mutex_t mtx;
    pthread_cond_t cond;
    int count;
    int max_count;
};

struct mock_task {
    pthread_t thread;
    TaskFunction_t fn;
    void *arg;
    pthread_mutex_t mtx;
    pthread_cond_t cond;
    uint32_t notify_val;
    bool notify_pending;
    bool exited;
    bool joined;
};

typedef enum {
    SPI_PHASE_IDLE = 0,
    SPI_PHASE_WREG_DATA,
    SPI_PHASE_RREG_DATA,
    SPI_PHASE_RDATA_DATA,
} mock_spi_phase_t;

#define MAX_MOCK_TASKS 32

static pthread_mutex_t g_mock_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_rdatac_cond = PTHREAD_COND_INITIALIZER;
static pthread_cond_t g_spi_tx_cond = PTHREAD_COND_INITIALIZER;

static mock_esp_state_t g_state;
static struct mock_spi_device g_spi_dev;

static mock_spi_phase_t g_spi_phase = SPI_PHASE_IDLE;
static uint8_t g_pending_reg = 0;
static size_t g_pending_count = 0;

static uint8_t g_default_frame[ADS1299_FRAME_SIZE];
static uint8_t g_frame_queue[MOCK_FRAME_QUEUE_CAP][ADS1299_FRAME_SIZE];
static size_t g_frame_head = 0;
static size_t g_frame_tail = 0;
static size_t g_frame_count = 0;

static int g_drdy_seq[MOCK_DRDY_SEQ_CAP];
static size_t g_drdy_seq_len = 0;
static size_t g_drdy_seq_idx = 0;
static int g_drdy_tail_level = 1;
static bool g_drdy_seq_active = false;

static gpio_isr_t g_isr_handlers[GPIO_NUM_MAX];
static void *g_isr_args[GPIO_NUM_MAX];

static struct mock_task *g_tasks[MAX_MOCK_TASKS];
static size_t g_num_tasks = 0;

static int64_t g_virtual_time_us = 1000;
static gpio_num_t g_last_low_pin = GPIO_NUM_NC;
static bool g_rom_delayed_since_low = false;

static void init_default_regs(uint8_t regs[ADS1299_NUM_REGISTERS])
{
    memset(regs, 0, ADS1299_NUM_REGISTERS);
    regs[ADS1299_REG_ID] = 0x3E;      /* ADS1299-8 */
    regs[ADS1299_REG_CONFIG1] = 0x96; /* Default 250 SPS */
    regs[ADS1299_REG_CONFIG2] = 0xC0;
    regs[ADS1299_REG_CONFIG3] = 0x60;
    for (uint8_t r = ADS1299_REG_CH1SET; r <= ADS1299_REG_CH8SET; r++) {
        regs[r] = 0x61; /* Datasheet reset default */
    }
}

static void record_cmd_locked(uint8_t cmd)
{
    if (g_state.cmd_history_len < MOCK_CMD_HISTORY_CAP) {
        g_state.cmd_history[g_state.cmd_history_len++] = cmd;
    }
}

static void pop_frame_locked(uint8_t dst[ADS1299_FRAME_SIZE])
{
    if (g_frame_count > 0) {
        memcpy(dst, g_frame_queue[g_frame_tail], ADS1299_FRAME_SIZE);
        g_frame_tail = (g_frame_tail + 1U) % MOCK_FRAME_QUEUE_CAP;
        g_frame_count--;
    } else {
        memcpy(dst, g_default_frame, ADS1299_FRAME_SIZE);
    }
}

static void join_all_tasks_locked(void)
{
    for (size_t i = 0; i < g_num_tasks; i++) {
        struct mock_task *t = g_tasks[i];
        if (t && !t->joined) {
            pthread_t th = t->thread;
            pthread_mutex_unlock(&g_mock_lock);
            pthread_join(th, NULL);
            pthread_mutex_lock(&g_mock_lock);
            t->joined = true;
        }
        if (t) {
            pthread_cond_destroy(&t->cond);
            pthread_mutex_destroy(&t->mtx);
            free(t);
            g_tasks[i] = NULL;
        }
    }
    g_num_tasks = 0;
}

void mock_esp_idf_reset(void)
{
    pthread_mutex_lock(&g_mock_lock);
    join_all_tasks_locked();

    memset(&g_state, 0, sizeof(g_state));
    memset(&g_spi_dev, 0, sizeof(g_spi_dev));
    init_default_regs(g_state.regs);
    g_state.chip_rdatac = true;

    for (int i = 0; i < GPIO_NUM_MAX; i++) {
        g_state.gpio_levels[i] = -1;
        g_isr_handlers[i] = NULL;
        g_isr_args[i] = NULL;
    }

    g_spi_phase = SPI_PHASE_IDLE;
    g_pending_reg = 0;
    g_pending_count = 0;

    memset(g_default_frame, 0, sizeof(g_default_frame));
    g_default_frame[0] = 0xC0;
    g_frame_head = 0;
    g_frame_tail = 0;
    g_frame_count = 0;

    memset(g_drdy_seq, 0, sizeof(g_drdy_seq));
    g_drdy_seq_len = 0;
    g_drdy_seq_idx = 0;
    g_drdy_tail_level = 1;
    g_drdy_seq_active = false;

    g_virtual_time_us = 1000;
    g_last_low_pin = GPIO_NUM_NC;
    g_rom_delayed_since_low = false;

    pthread_mutex_unlock(&g_mock_lock);
}

void mock_esp_get_state(mock_esp_state_t *out_state)
{
    if (!out_state) {
        return;
    }
    pthread_mutex_lock(&g_mock_lock);
    *out_state = g_state;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_ads1299_set_reg(uint8_t reg, uint8_t val)
{
    if (reg >= ADS1299_NUM_REGISTERS) {
        return;
    }
    pthread_mutex_lock(&g_mock_lock);
    g_state.regs[reg] = val;
    pthread_mutex_unlock(&g_mock_lock);
}

uint8_t mock_ads1299_get_reg(uint8_t reg)
{
    if (reg >= ADS1299_NUM_REGISTERS) {
        return 0;
    }
    pthread_mutex_lock(&g_mock_lock);
    uint8_t v = g_state.regs[reg];
    pthread_mutex_unlock(&g_mock_lock);
    return v;
}

void mock_ads1299_set_id_dummy_reads(int count, uint8_t dummy_val)
{
    pthread_mutex_lock(&g_mock_lock);
    g_state.id_dummy_reads_remaining = count;
    g_state.id_dummy_value = dummy_val;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_ads1299_set_default_frame(const uint8_t frame[ADS1299_FRAME_SIZE])
{
    pthread_mutex_lock(&g_mock_lock);
    memcpy(g_default_frame, frame, ADS1299_FRAME_SIZE);
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_ads1299_push_frame(const uint8_t frame[ADS1299_FRAME_SIZE])
{
    pthread_mutex_lock(&g_mock_lock);
    if (g_frame_count < MOCK_FRAME_QUEUE_CAP) {
        memcpy(g_frame_queue[g_frame_head], frame, ADS1299_FRAME_SIZE);
        g_frame_head = (g_frame_head + 1U) % MOCK_FRAME_QUEUE_CAP;
        g_frame_count++;
    }
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_gpio_set_drdy_sequence(const int *levels, size_t count, int tail_level)
{
    pthread_mutex_lock(&g_mock_lock);
    if (count > MOCK_DRDY_SEQ_CAP) {
        count = MOCK_DRDY_SEQ_CAP;
    }
    if (levels && count > 0) {
        memcpy(g_drdy_seq, levels, count * sizeof(int));
    }
    g_drdy_seq_len = count;
    g_drdy_seq_idx = 0;
    g_drdy_tail_level = tail_level;
    g_drdy_seq_active = true;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_gpio_set_input_level(gpio_num_t pin, int level)
{
    if (pin < 0 || pin >= GPIO_NUM_MAX) {
        return;
    }
    pthread_mutex_lock(&g_mock_lock);
    g_state.gpio_levels[pin] = level;
    g_drdy_seq_active = false;
    pthread_mutex_unlock(&g_mock_lock);
}

bool mock_gpio_trigger_drdy_isr(gpio_num_t pin)
{
    if (pin < 0 || pin >= GPIO_NUM_MAX) {
        return false;
    }
    pthread_mutex_lock(&g_mock_lock);
    gpio_isr_t fn = g_isr_handlers[pin];
    void *arg = g_isr_args[pin];
    g_virtual_time_us += 4000;
    pthread_mutex_unlock(&g_mock_lock);

    if (!fn) {
        return false;
    }
    fn(arg);
    return true;
}

void mock_inject_gpio_config_error(esp_err_t err)
{
    pthread_mutex_lock(&g_mock_lock);
    g_state.fail_gpio_config = err;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_inject_spi_add_error(esp_err_t err)
{
    pthread_mutex_lock(&g_mock_lock);
    g_state.fail_spi_add_device = err;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_inject_isr_install_error(esp_err_t err)
{
    pthread_mutex_lock(&g_mock_lock);
    g_state.fail_isr_install = err;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_inject_isr_add_error(esp_err_t err)
{
    pthread_mutex_lock(&g_mock_lock);
    g_state.fail_isr_handler_add = err;
    pthread_mutex_unlock(&g_mock_lock);
}

void mock_inject_spi_tx_error_at_call(int call_index_from_now, esp_err_t err)
{
    pthread_mutex_lock(&g_mock_lock);
    if (call_index_from_now <= 0) {
        g_state.fail_spi_tx_on_call = 0;
        g_state.fail_spi_tx_err = ESP_OK;
    } else {
        g_state.fail_spi_tx_on_call = (int)g_state.spi_tx_count + call_index_from_now;
        g_state.fail_spi_tx_err = err;
    }
    pthread_mutex_unlock(&g_mock_lock);
}

static void add_ms_to_timespec(struct timespec *ts, uint32_t timeout_ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += (time_t)(timeout_ms / 1000U);
    ts->tv_nsec += (long)((timeout_ms % 1000U) * 1000000L);
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

uint32_t mock_wait_for_rdatac_frames(uint32_t target_count, uint32_t timeout_ms)
{
    struct timespec deadline;
    add_ms_to_timespec(&deadline, timeout_ms);

    pthread_mutex_lock(&g_mock_lock);
    while (g_state.rdatac_frame_count < target_count) {
        int rc = pthread_cond_timedwait(&g_rdatac_cond, &g_mock_lock, &deadline);
        if (rc == ETIMEDOUT) {
            break;
        }
    }
    uint32_t count = g_state.rdatac_frame_count;
    pthread_mutex_unlock(&g_mock_lock);
    return count;
}

uint32_t mock_wait_for_spi_tx_count(uint32_t target_count, uint32_t timeout_ms)
{
    struct timespec deadline;
    add_ms_to_timespec(&deadline, timeout_ms);

    pthread_mutex_lock(&g_mock_lock);
    while (g_state.spi_tx_count < target_count) {
        int rc = pthread_cond_timedwait(&g_spi_tx_cond, &g_mock_lock, &deadline);
        if (rc == ETIMEDOUT) {
            break;
        }
    }
    uint32_t count = g_state.spi_tx_count;
    pthread_mutex_unlock(&g_mock_lock);
    return count;
}

void mock_advance_time_us(int64_t delta_us)
{
    pthread_mutex_lock(&g_mock_lock);
    g_virtual_time_us += delta_us;
    pthread_mutex_unlock(&g_mock_lock);
}

/* --------------------------------------------------------------------------
 * ESP-IDF / FreeRTOS mock implementations
 * -------------------------------------------------------------------------- */
const char *esp_err_to_name(esp_err_t code)
{
    switch (code) {
        case ESP_OK:                return "ESP_OK";
        case ESP_FAIL:              return "ESP_FAIL";
        case ESP_ERR_NO_MEM:        return "ESP_ERR_NO_MEM";
        case ESP_ERR_INVALID_ARG:   return "ESP_ERR_INVALID_ARG";
        case ESP_ERR_INVALID_STATE: return "ESP_ERR_INVALID_STATE";
        case ESP_ERR_INVALID_SIZE:  return "ESP_ERR_INVALID_SIZE";
        case ESP_ERR_NOT_FOUND:     return "ESP_ERR_NOT_FOUND";
        case ESP_ERR_NOT_SUPPORTED: return "ESP_ERR_NOT_SUPPORTED";
        case ESP_ERR_TIMEOUT:       return "ESP_ERR_TIMEOUT";
        default:                    return "UNKNOWN";
    }
}

void mock_esp_log(char level, const char *tag, const char *fmt, ...)
{
    (void)level;
    (void)tag;
    va_list args;
    va_start(args, fmt);
    va_end(args);
}

void *heap_caps_aligned_calloc(size_t alignment, size_t n, size_t size, uint32_t caps)
{
    (void)caps;
    if (n == 0 || size == 0) {
        return NULL;
    }
    if (n > SIZE_MAX / size) {
        return NULL;
    }
    size_t total = n * size;
    if (alignment < sizeof(void *)) {
        alignment = sizeof(void *);
    }
    void *ptr = NULL;
    if (posix_memalign(&ptr, alignment, total) != 0) {
        return NULL;
    }
    memset(ptr, 0, total);
    pthread_mutex_lock(&g_mock_lock);
    g_state.active_dma_allocs++;
    pthread_mutex_unlock(&g_mock_lock);
    return ptr;
}

void heap_caps_free(void *ptr)
{
    if (!ptr) {
        return;
    }
    pthread_mutex_lock(&g_mock_lock);
    g_state.active_dma_allocs--;
    pthread_mutex_unlock(&g_mock_lock);
    free(ptr);
}

void esp_rom_delay_us(uint32_t us)
{
    pthread_mutex_lock(&g_mock_lock);
    g_virtual_time_us += (int64_t)us;
    if (g_last_low_pin != GPIO_NUM_NC && us >= ADS1299_T_RESET) {
        g_rom_delayed_since_low = true;
    }
    pthread_mutex_unlock(&g_mock_lock);
}

int64_t esp_timer_get_time(void)
{
    pthread_mutex_lock(&g_mock_lock);
    int64_t now = g_virtual_time_us;
    pthread_mutex_unlock(&g_mock_lock);
    return now;
}

esp_err_t gpio_config(const gpio_config_t *cfg)
{
    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    esp_err_t err = g_state.fail_gpio_config;
    g_state.fail_gpio_config = ESP_OK;
    pthread_mutex_unlock(&g_mock_lock);
    return err;
}

esp_err_t gpio_set_level(gpio_num_t gpio_num, uint32_t level)
{
    if (gpio_num < 0 || gpio_num >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    int prev = g_state.gpio_levels[gpio_num];
    g_state.gpio_levels[gpio_num] = (int)level;
    if (prev == 1 && level == 0) {
        g_last_low_pin = gpio_num;
        g_rom_delayed_since_low = false;
    } else if (prev == 0 && level == 1 && g_last_low_pin == gpio_num && g_rom_delayed_since_low) {
        g_state.reset_pulse_count++;
        init_default_regs(g_state.regs);
        g_state.chip_rdatac = true;
        g_last_low_pin = GPIO_NUM_NC;
        g_rom_delayed_since_low = false;
    } else if (level == 1) {
        if (g_last_low_pin == gpio_num) {
            g_last_low_pin = GPIO_NUM_NC;
            g_rom_delayed_since_low = false;
        }
    }
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

int gpio_get_level(gpio_num_t gpio_num)
{
    if (gpio_num < 0 || gpio_num >= GPIO_NUM_MAX) {
        return 0;
    }
    pthread_mutex_lock(&g_mock_lock);
    int lvl = 0;
    if (g_drdy_seq_active) {
        if (g_drdy_seq_idx < g_drdy_seq_len) {
            lvl = g_drdy_seq[g_drdy_seq_idx++];
        } else {
            lvl = g_drdy_tail_level;
        }
    } else {
        lvl = (g_state.gpio_levels[gpio_num] >= 0) ? g_state.gpio_levels[gpio_num] : 0;
    }
    pthread_mutex_unlock(&g_mock_lock);
    return lvl;
}

esp_err_t gpio_install_isr_service(int intr_alloc_flags)
{
    (void)intr_alloc_flags;
    pthread_mutex_lock(&g_mock_lock);
    if (g_state.fail_isr_install != ESP_OK) {
        esp_err_t err = g_state.fail_isr_install;
        g_state.fail_isr_install = ESP_OK;
        pthread_mutex_unlock(&g_mock_lock);
        return err;
    }
    if (g_state.isr_service_installed) {
        pthread_mutex_unlock(&g_mock_lock);
        return ESP_ERR_INVALID_STATE;
    }
    g_state.isr_service_installed = true;
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

esp_err_t gpio_isr_handler_add(gpio_num_t gpio_num, gpio_isr_t isr_handler, void *args)
{
    if (gpio_num < 0 || gpio_num >= GPIO_NUM_MAX || !isr_handler) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    if (g_state.fail_isr_handler_add != ESP_OK) {
        esp_err_t err = g_state.fail_isr_handler_add;
        g_state.fail_isr_handler_add = ESP_OK;
        pthread_mutex_unlock(&g_mock_lock);
        return err;
    }
    if (!g_isr_handlers[gpio_num]) {
        g_state.active_isr_handlers++;
    }
    g_isr_handlers[gpio_num] = isr_handler;
    g_isr_args[gpio_num] = args;
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

esp_err_t gpio_isr_handler_remove(gpio_num_t gpio_num)
{
    if (gpio_num < 0 || gpio_num >= GPIO_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    if (g_isr_handlers[gpio_num]) {
        g_isr_handlers[gpio_num] = NULL;
        g_isr_args[gpio_num] = NULL;
        g_state.active_isr_handlers--;
    }
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

esp_err_t spi_bus_add_device(spi_host_device_t host_id,
                             const spi_device_interface_config_t *dev_config,
                             spi_device_handle_t *handle)
{
    if (!dev_config || !handle || host_id >= SPI_HOST_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    if (g_state.fail_spi_add_device != ESP_OK) {
        esp_err_t err = g_state.fail_spi_add_device;
        g_state.fail_spi_add_device = ESP_OK;
        pthread_mutex_unlock(&g_mock_lock);
        return err;
    }
    g_spi_dev.host = host_id;
    g_spi_dev.cfg = *dev_config;
    g_spi_dev.in_use = true;
    g_state.last_dev_cfg = *dev_config;
    g_state.active_spi_devices++;
    *handle = &g_spi_dev;
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

esp_err_t spi_bus_remove_device(spi_device_handle_t handle)
{
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    if (handle->in_use) {
        handle->in_use = false;
        g_state.active_spi_devices--;
    }
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

esp_err_t spi_device_acquire_bus(spi_device_handle_t device, TickType_t wait)
{
    (void)wait;
    if (!device) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&g_mock_lock);
    g_state.bus_acquire_count++;
    g_state.bus_acquired = true;
    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

void spi_device_release_bus(spi_device_handle_t device)
{
    (void)device;
    pthread_mutex_lock(&g_mock_lock);
    g_state.bus_release_count++;
    g_state.bus_acquired = false;
    g_spi_phase = SPI_PHASE_IDLE;
    g_pending_reg = 0;
    g_pending_count = 0;
    pthread_mutex_unlock(&g_mock_lock);
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t handle, spi_transaction_t *trans_desc)
{
    if (!handle || !trans_desc) {
        return ESP_ERR_INVALID_ARG;
    }

    pthread_mutex_lock(&g_mock_lock);
    g_last_low_pin = GPIO_NUM_NC;
    g_rom_delayed_since_low = false;
    g_state.spi_tx_count++;
    pthread_cond_broadcast(&g_spi_tx_cond);

    if (g_state.fail_spi_tx_on_call > 0 &&
        (int)g_state.spi_tx_count == g_state.fail_spi_tx_on_call) {
        esp_err_t err = g_state.fail_spi_tx_err;
        g_state.fail_spi_tx_on_call = 0;
        g_state.fail_spi_tx_err = ESP_OK;
        pthread_mutex_unlock(&g_mock_lock);
        return err;
    }

    const uint8_t *tx = (const uint8_t *)trans_desc->tx_buffer;
    uint8_t *rx = (uint8_t *)trans_desc->rx_buffer;

    switch (g_spi_phase) {
        case SPI_PHASE_IDLE:
            if (trans_desc->length == 8U && tx != NULL) {
                uint8_t cmd = tx[0];
                record_cmd_locked(cmd);
                if (cmd == ADS1299_CMD_RDATA && (trans_desc->flags & SPI_TRANS_CS_KEEP_ACTIVE)) {
                    g_spi_phase = SPI_PHASE_RDATA_DATA;
                } else if (cmd == ADS1299_CMD_RESET) {
                    init_default_regs(g_state.regs);
                    g_state.chip_rdatac = true;
                } else if (cmd == ADS1299_CMD_SDATAC) {
                    g_state.chip_rdatac = false;
                } else if (cmd == ADS1299_CMD_RDATAC) {
                    g_state.chip_rdatac = true;
                }
            } else if (trans_desc->length == 16U && tx != NULL) {
                uint8_t op = tx[0];
                uint8_t count = (uint8_t)(tx[1] + 1U);
                if ((op & 0xE0U) == ADS1299_CMD_WREG && !g_state.chip_rdatac) {
                    g_pending_reg = op & 0x1FU;
                    g_pending_count = count;
                    g_spi_phase = SPI_PHASE_WREG_DATA;
                } else if ((op & 0xE0U) == ADS1299_CMD_RREG && !g_state.chip_rdatac) {
                    g_pending_reg = op & 0x1FU;
                    g_pending_count = count;
                    g_spi_phase = SPI_PHASE_RREG_DATA;
                }
            } else if (tx == NULL && rx != NULL &&
                       trans_desc->rxlength == ADS1299_FRAME_SIZE * 8U) {
                if (g_state.chip_rdatac) {
                    pop_frame_locked(rx);
                } else {
                    memset(rx, 0, ADS1299_FRAME_SIZE);
                }
                g_state.rdatac_frame_count++;
                pthread_cond_broadcast(&g_rdatac_cond);
            }
            break;

        case SPI_PHASE_WREG_DATA:
            if (tx != NULL) {
                size_t bytes = trans_desc->length / 8U;
                size_t limit = (bytes < g_pending_count) ? bytes : g_pending_count;
                for (size_t i = 0; i < limit; i++) {
                    uint8_t r = (uint8_t)(g_pending_reg + i);
                    if (r < ADS1299_NUM_REGISTERS && !ADS1299_REG_IS_READONLY(r)) {
                        g_state.regs[r] = tx[i];
                    }
                }
                g_state.wreg_count++;
            }
            g_spi_phase = SPI_PHASE_IDLE;
            break;

        case SPI_PHASE_RREG_DATA:
            if (rx != NULL) {
                size_t bytes = trans_desc->rxlength / 8U;
                size_t limit = (bytes < g_pending_count) ? bytes : g_pending_count;
                for (size_t i = 0; i < limit; i++) {
                    uint8_t r = (uint8_t)(g_pending_reg + i);
                    if (r == ADS1299_REG_ID && g_state.id_dummy_reads_remaining > 0) {
                        g_state.id_dummy_reads_remaining--;
                        rx[i] = g_state.id_dummy_value;
                    } else if (r < ADS1299_NUM_REGISTERS) {
                        rx[i] = g_state.regs[r];
                    } else {
                        rx[i] = 0;
                    }
                }
                g_state.rreg_count++;
            }
            g_spi_phase = SPI_PHASE_IDLE;
            break;

        case SPI_PHASE_RDATA_DATA:
            if (rx != NULL && trans_desc->rxlength >= ADS1299_FRAME_SIZE * 8U) {
                pop_frame_locked(rx);
                g_state.rdata_count++;
            }
            g_spi_phase = SPI_PHASE_IDLE;
            break;
    }

    pthread_mutex_unlock(&g_mock_lock);
    return ESP_OK;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    struct mock_semaphore *s = calloc(1, sizeof(*s));
    if (!s) {
        return NULL;
    }
    pthread_mutex_init(&s->mtx, NULL);
    pthread_cond_init(&s->cond, NULL);
    s->count = 1;
    s->max_count = 1;
    pthread_mutex_lock(&g_mock_lock);
    g_state.active_semaphores++;
    pthread_mutex_unlock(&g_mock_lock);
    return s;
}

SemaphoreHandle_t xSemaphoreCreateBinary(void)
{
    struct mock_semaphore *s = calloc(1, sizeof(*s));
    if (!s) {
        return NULL;
    }
    pthread_mutex_init(&s->mtx, NULL);
    pthread_cond_init(&s->cond, NULL);
    s->count = 0;
    s->max_count = 1;
    pthread_mutex_lock(&g_mock_lock);
    g_state.active_semaphores++;
    pthread_mutex_unlock(&g_mock_lock);
    return s;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t ticks_to_wait)
{
    if (!sem) {
        return pdFALSE;
    }
    pthread_mutex_lock(&sem->mtx);
    if (ticks_to_wait == 0U) {
        if (sem->count == 0) {
            pthread_mutex_unlock(&sem->mtx);
            return pdFALSE;
        }
    } else if (ticks_to_wait == portMAX_DELAY) {
        while (sem->count == 0) {
            pthread_cond_wait(&sem->cond, &sem->mtx);
        }
    } else {
        struct timespec deadline;
        add_ms_to_timespec(&deadline, ticks_to_wait);
        while (sem->count == 0) {
            if (pthread_cond_timedwait(&sem->cond, &sem->mtx, &deadline) == ETIMEDOUT) {
                pthread_mutex_unlock(&sem->mtx);
                return pdFALSE;
            }
        }
    }
    sem->count--;
    pthread_mutex_unlock(&sem->mtx);
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t sem)
{
    if (!sem) {
        return pdFALSE;
    }
    pthread_mutex_lock(&sem->mtx);
    if (sem->count < sem->max_count) {
        sem->count++;
    }
    pthread_cond_signal(&sem->cond);
    pthread_mutex_unlock(&sem->mtx);
    return pdTRUE;
}

void vSemaphoreDelete(SemaphoreHandle_t sem)
{
    if (!sem) {
        return;
    }
    pthread_cond_destroy(&sem->cond);
    pthread_mutex_destroy(&sem->mtx);
    free(sem);
    pthread_mutex_lock(&g_mock_lock);
    g_state.active_semaphores--;
    pthread_mutex_unlock(&g_mock_lock);
}

static void *task_trampoline(void *arg)
{
    struct mock_task *t = (struct mock_task *)arg;
    t->fn(t->arg);
    pthread_mutex_lock(&t->mtx);
    t->exited = true;
    pthread_mutex_unlock(&t->mtx);
    return NULL;
}

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task_code,
                                   const char *name,
                                   uint32_t stack_depth,
                                   void *parameters,
                                   UBaseType_t priority,
                                   TaskHandle_t *created_task,
                                   BaseType_t core_id)
{
    (void)name;
    (void)stack_depth;
    (void)priority;
    (void)core_id;

    if (!task_code) {
        return pdFAIL;
    }

    struct mock_task *t = calloc(1, sizeof(*t));
    if (!t) {
        return pdFAIL;
    }
    t->fn = task_code;
    t->arg = parameters;
    pthread_mutex_init(&t->mtx, NULL);
    pthread_cond_init(&t->cond, NULL);

    pthread_mutex_lock(&g_mock_lock);
    if (g_num_tasks >= MAX_MOCK_TASKS) {
        pthread_mutex_unlock(&g_mock_lock);
        pthread_cond_destroy(&t->cond);
        pthread_mutex_destroy(&t->mtx);
        free(t);
        return pdFAIL;
    }
    g_tasks[g_num_tasks++] = t;
    pthread_mutex_unlock(&g_mock_lock);

    if (created_task) {
        *created_task = t;
    }

    if (pthread_create(&t->thread, NULL, task_trampoline, t) != 0) {
        pthread_mutex_lock(&g_mock_lock);
        g_num_tasks--;
        g_tasks[g_num_tasks] = NULL;
        pthread_mutex_unlock(&g_mock_lock);
        pthread_cond_destroy(&t->cond);
        pthread_mutex_destroy(&t->mtx);
        free(t);
        if (created_task) {
            *created_task = NULL;
        }
        return pdFAIL;
    }

    return pdPASS;
}

void vTaskDelay(TickType_t ticks)
{
    pthread_mutex_lock(&g_mock_lock);
    g_virtual_time_us += (int64_t)ticks * 1000LL;
    pthread_mutex_unlock(&g_mock_lock);
    sched_yield();
}

void vTaskDelete(TaskHandle_t task)
{
    if (task == NULL) {
        pthread_exit(NULL);
    }
}

static struct mock_task *find_current_task(void)
{
    pthread_t self = pthread_self();
    pthread_mutex_lock(&g_mock_lock);
    struct mock_task *found = NULL;
    for (size_t i = 0; i < g_num_tasks; i++) {
        if (g_tasks[i] && pthread_equal(g_tasks[i]->thread, self)) {
            found = g_tasks[i];
            break;
        }
    }
    pthread_mutex_unlock(&g_mock_lock);
    return found;
}

uint32_t ulTaskNotifyTake(BaseType_t clear_count_on_exit, TickType_t ticks_to_wait)
{
    struct mock_task *t = find_current_task();
    if (!t) {
        return 0;
    }

    pthread_mutex_lock(&t->mtx);
    if (ticks_to_wait == portMAX_DELAY) {
        while (t->notify_val == 0U) {
            pthread_cond_wait(&t->cond, &t->mtx);
        }
    } else if (ticks_to_wait > 0U) {
        struct timespec deadline;
        add_ms_to_timespec(&deadline, ticks_to_wait);
        while (t->notify_val == 0U) {
            if (pthread_cond_timedwait(&t->cond, &t->mtx, &deadline) == ETIMEDOUT) {
                break;
            }
        }
    }

    uint32_t prev = t->notify_val;
    if (prev > 0U) {
        if (clear_count_on_exit) {
            t->notify_val = 0U;
            t->notify_pending = false;
        } else {
            t->notify_val--;
            if (t->notify_val == 0U) {
                t->notify_pending = false;
            }
        }
    }
    pthread_mutex_unlock(&t->mtx);
    return prev;
}

BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    if (!task) {
        return pdFALSE;
    }
    pthread_mutex_lock(&task->mtx);
    task->notify_val++;
    task->notify_pending = true;
    pthread_cond_signal(&task->cond);
    pthread_mutex_unlock(&task->mtx);
    return pdTRUE;
}

void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *higher_priority_task_woken)
{
    if (higher_priority_task_woken) {
        *higher_priority_task_woken = pdFALSE;
    }
    (void)xTaskNotifyGive(task);
}

BaseType_t xTaskNotify(TaskHandle_t task, uint32_t value, eNotifyAction action)
{
    if (!task) {
        return pdFALSE;
    }
    pthread_mutex_lock(&task->mtx);
    switch (action) {
        case eNoAction:
            break;
        case eSetBits:
            task->notify_val |= value;
            break;
        case eIncrement:
            task->notify_val++;
            break;
        case eSetValueWithOverwrite:
            task->notify_val = value;
            break;
        case eSetValueWithoutOverwrite:
            if (!task->notify_pending) {
                task->notify_val = value;
            }
            break;
    }
    task->notify_pending = true;
    pthread_cond_signal(&task->cond);
    pthread_mutex_unlock(&task->mtx);
    return pdTRUE;
}

BaseType_t xTaskNotifyWait(uint32_t bits_to_clear_on_entry,
                           uint32_t bits_to_clear_on_exit,
                           uint32_t *notification_value,
                           TickType_t ticks_to_wait)
{
    struct mock_task *t = find_current_task();
    if (!t) {
        return pdFALSE;
    }

    pthread_mutex_lock(&t->mtx);
    if (!t->notify_pending) {
        t->notify_val &= ~bits_to_clear_on_entry;
    }

    if (ticks_to_wait == portMAX_DELAY) {
        while (!t->notify_pending) {
            pthread_cond_wait(&t->cond, &t->mtx);
        }
    } else if (ticks_to_wait > 0U) {
        struct timespec deadline;
        add_ms_to_timespec(&deadline, ticks_to_wait);
        while (!t->notify_pending) {
            if (pthread_cond_timedwait(&t->cond, &t->mtx, &deadline) == ETIMEDOUT) {
                pthread_mutex_unlock(&t->mtx);
                return pdFALSE;
            }
        }
    } else if (!t->notify_pending) {
        pthread_mutex_unlock(&t->mtx);
        return pdFALSE;
    }

    if (notification_value) {
        *notification_value = t->notify_val;
    }
    t->notify_val &= ~bits_to_clear_on_exit;
    t->notify_pending = false;
    pthread_mutex_unlock(&t->mtx);
    return pdTRUE;
}
