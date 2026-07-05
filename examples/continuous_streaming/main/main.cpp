#include <inttypes.h>

#include "ads1299.h"
#include "ads1299_defs.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"


#define DRDY_PIN GPIO_NUM_8
#define MISO_PIN GPIO_NUM_9
#define SCLK_PIN GPIO_NUM_10
#define CS1_PIN GPIO_NUM_11
#define START_PIN GPIO_NUM_12
#define RESET_PIN GPIO_NUM_13
#define MOSI_PIN GPIO_NUM_14
#define CS2_PIN GPIO_NUM_21
#define ANPWREN_PIN GPIO_NUM_6


static const char *TAG = "ADS1299";


void on_chunk(const ads1299_chunk_t *chunk, void *ctx)
{
    // Defensive check to avoid null pointer dereferencing
    if (!chunk || !chunk->samples || chunk->n_samples == 0) {
        return;
    }

    // 1. Correctly log chunk metadata using 64-bit specifiers for timestamps
    ESP_LOGI(TAG, "Chunk: %zu samples | Time: %" PRId64 " to %" PRId64 " us | Dropped: %" PRId64,
             chunk->n_samples,
             chunk->first_timestamp_us,
             chunk->last_timestamp_us,
             chunk->dropped_count);

    // 2. FIXED: Print multiple channels from the FIRST sample (index 0) of this chunk.
    // Explicitly use %"PRId32" to match the int32_t channel array precisely.
    ESP_LOGI(TAG, "Sample[0] Data -> CH1: %" PRId32 " | CH2: %" PRId32 " | CH3: %" PRId32 " | CH4: %" PRId32,
             chunk->samples[0].channels[0],
             chunk->samples[0].channels[1],
             chunk->samples[0].channels[2],
             chunk->samples[0].channels[3]);
}


// 1. Define a clean, high-precision timer callback
// static void emulated_drdy_timer_callback(void* arg)
// {
//     // High-precision pulse emulation matching real hardware behavior
//     gpio_set_level(DRDY_PIN, 0);
//     esp_rom_delay_us(10);
//     gpio_set_level(DRDY_PIN, 1);
// }

extern "C" void app_main(void)
{
    gpio_config_t analog_power_cfg = {
        .pin_bit_mask = (1ULL << ANPWREN_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&analog_power_cfg));

    ESP_ERROR_CHECK(gpio_set_level(ANPWREN_PIN, 1));  // Enable LDO

    // Wait for analog rails to settle
    vTaskDelay(pdMS_TO_TICKS(250));

    spi_bus_config_t bus_cfg = {};
    bus_cfg.miso_io_num = MISO_PIN;
    bus_cfg.mosi_io_num = MOSI_PIN;
    bus_cfg.sclk_io_num = SCLK_PIN;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = ADS1299_FRAME_SIZE * 25;


    ESP_ERROR_CHECK(
        spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO)
    );

    ads1299_config_t cfg1  = {};
    cfg1.spi_host = SPI2_HOST;
    cfg1.cs_pin = CS1_PIN;
    cfg1.drdy_pin = DRDY_PIN;
    cfg1.start_pin = START_PIN;
    cfg1.reset_pin = RESET_PIN;
    cfg1.sample_rate = ADS1299_DR_250SPS;
    ads1299_t dev1 = ads1299_create(&cfg1);

    ESP_ERROR_CHECK(ads1299_init(&dev1));

    // Run some configs...
    // ESP_ERROR_CHECK(ads1299_disable_continuous_read(&dev1));
    // uint8_t device_id = 1;
    // ESP_ERROR_CHECK(ads1299_read_register(&dev1, ADS1299_REG_ID, &device_id));
    // ESP_LOGI(TAG, "Device ID: %d", device_id);



    // 1. Enter RDATAC (Read Data Continuous) mode
    ESP_ERROR_CHECK(ads1299_enable_continuous_read(&dev1));

    // 2. Configure continuous acquisition parameters
    ads1299_continuous_config_t cont_cfg = {};
    cont_cfg.on_chunk = on_chunk;
    cont_cfg.chunk_duration_ms = ADS1299_DEFAULT_CHUNK_MS; // 100 ms chunks
    cont_cfg.ring_buffer_chunks = ADS1299_RING_BUF_SLOTS;  // 8 chunks in ring buffer
    cont_cfg.task_priority = configMAX_PRIORITIES - 2;
    cont_cfg.task_core = 0;
    ESP_ERROR_CHECK(ads1299_start_continuous(&dev1, &cont_cfg));

    // 3. CRITICAL: Start conversions so the ADC begins pulsing DRDY and triggering interrupts!
    ESP_ERROR_CHECK(ads1299_start(&dev1));



    // // 2. Configure a dedicated microsecond-resolution hardware timer
    // esp_timer_create_args_t periodic_timer_args = {}; // Zero-initialize everything first
    // periodic_timer_args.callback = &emulated_drdy_timer_callback;
    // periodic_timer_args.name = "emulated_drdy";
    //
    // esp_timer_handle_t periodic_timer;
    // ESP_ERROR_CHECK(esp_timer_create(&periodic_timer_args, &periodic_timer));
    //
    // // 3. Start the timer at exactly 4000 microseconds (250 Hz)
    // // This runs completely independently of FreeRTOS task slicing
    // ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 4000));

    // Fall into standard execution loop
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

