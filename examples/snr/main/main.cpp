#include <inttypes.h>
#include <bitset>
#include <array>
#include <cmath>

#include "esp_check.h"
#include "esp_log.h"

#include "ads1299.h"
#include "ads1299_defs.h"

#define DRDY_PIN GPIO_NUM_8
#define MISO_PIN GPIO_NUM_9
#define SCLK_PIN GPIO_NUM_10
#define CS1_PIN GPIO_NUM_11
#define START_PIN GPIO_NUM_12
#define RESET_PIN GPIO_NUM_13
#define MOSI_PIN GPIO_NUM_14
#define CS2_PIN GPIO_NUM_21
#define ANPWREN_PIN GPIO_NUM_6



// Sampling config
#define RINGBUF_SIZE_BYTES     (1024 * 16)
#define DRIVER_TASK_CORE 1
#define N_SAMPLE_CHUNKS 25 // Number of chunks to be sampled. If chunk duration set to ADS1299_DEFAULT_CHUNK_MS, sample will be 10 * 100ms = 1s long


// Global State
static RingbufHandle_t s_sampling_ringuf = nullptr;

static const char *TAG = "ADS1299";

void on_chunk(const ads1299_chunk_t *chunk, void *ctx)
{
    if (!chunk || !chunk->samples || chunk->n_samples == 0) {
        return;
    }

    uint16_t payload_len = chunk->n_samples * sizeof(ads1299_sample_t);
    size_t total_frame_size = payload_len;
    void *frame_ptr = nullptr;
    // Use xRingbufferSendAcquire to grab a block of memory directly from the ring buffer.
    // This avoids needing a secondary intermediate buffer on the stack.
    xRingbufferSendAcquire(s_sampling_ringuf, &frame_ptr, total_frame_size, pdMS_TO_TICKS(5));

    if (frame_ptr == nullptr) {
        // Buffer overflow! The TX task isn't draining fast enough.
        ESP_LOGW(TAG, "Ringbuffer full! Dropped %d samples", chunk->n_samples);
        return;
    }

    // Cast the acquired memory pointer for sequential writing
    auto *write_ptr = static_cast<uint8_t *>(frame_ptr);

    // 2. Write Payload
    memcpy(write_ptr, chunk->samples, payload_len);


    // Release the acquired memory back to the ring buffer for the TX task to consume
    xRingbufferSendComplete(s_sampling_ringuf, frame_ptr);
}


// void on_chunk(const ads1299_chunk_t *chunk, void *ctx) {
//     // Defensive check to avoid null pointer dereferencing
//     if (!chunk || !chunk->samples || chunk->n_samples == 0) {
//         return;
//     }
//
//     // 1. Correctly log chunk metadata using 64-bit specifiers for timestamps
//     ESP_LOGI(TAG, "Chunk: %zu samples | Time: %" PRId64 " to %" PRId64 " us | Dropped: %" PRId64,
//              chunk->n_samples,
//              chunk->first_timestamp_us,
//              chunk->last_timestamp_us,
//              chunk->dropped_count);
//
//
//     // ESP_LOGI(TAG, "Sample[0] Data -> CH1: %s | CH2: %s | CH3: %s",
//     //      std::bitset<24>(chunk->samples[0].channels[0]).to_string().c_str(),
//     //      std::bitset<24>(chunk->samples[0].channels[1]).to_string().c_str(),
//     //      std::bitset<24>(chunk->samples[0].channels[2]).to_string().c_str());
//     //
//     // int32_t raw_data = chunk->samples[0].channels[0]; // This is already sign-extended
//
//     for (size_t i = 0; i < 8; i++) {
//
//         int32_t uv = ads1299_count_to_microvolts(chunk->samples[0].channels[i], 4500, 24);
//         ESP_LOGI(TAG, "Channel %d: %" PRId32 " uV", i+1, uv);
//     }
//
//
//     // ESP_LOGI(TAG, "Sample[0] Data -> CH1: %" PRId32 " | CH2: %" PRId32 " | CH3: %" PRId32 " | CH4: %" PRId32 " | CH5: %" PRId32 ,
//     //           chunk->samples[0].channels[0],
//     //           chunk->samples[0].channels[1],
//     //           chunk->samples[0].channels[2],
//     //           chunk->samples[0].channels[3],
//     //            chunk->samples[0].channels[4]);
// }


extern "C" void app_main(void) {


    // Before touching ANPWREN at all:
    gpio_config_t predrive_cfg = {
        .pin_bit_mask = (1ULL << RESET_PIN) | (1ULL << START_PIN) | (1ULL << CS1_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&predrive_cfg);
    gpio_set_level(RESET_PIN, 0);   // hold in reset through power-up
    gpio_set_level(START_PIN, 0);
    gpio_set_level(CS1_PIN, 1);     // deasserted


    // Configuring and enabling the LDO which regulates analog power
    gpio_config_t analog_power_cfg = {
        .pin_bit_mask = (1ULL << ANPWREN_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&analog_power_cfg));

    ESP_ERROR_CHECK(gpio_set_level(ANPWREN_PIN, 1));



    // Wait for analog rails to settle
    vTaskDelay(pdMS_TO_TICKS(500));

    // Configure the SPI bus (user's responsibility)
    spi_bus_config_t bus_cfg = {};
    bus_cfg.miso_io_num = MISO_PIN;
    bus_cfg.mosi_io_num = MOSI_PIN;
    bus_cfg.sclk_io_num = SCLK_PIN;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = ADS1299_FRAME_SIZE * 25;


    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));


    // Configure and initialize the ADS1299
    ads1299_config_t cfg1  = {};
    cfg1.spi_host = SPI2_HOST;
    cfg1.cs_pin = CS1_PIN;
    cfg1.drdy_pin = DRDY_PIN;
    cfg1.start_pin = START_PIN;
    cfg1.reset_pin = RESET_PIN;
    cfg1.sample_rate = ADS1299_DR_250SPS;

    auto dev1 = ads1299_create(&cfg1);

    ESP_ERROR_CHECK(ads1299_init(&dev1));


    // Buffer config
    // Create the No-Split ring buffer for IPC between Core 0 and Core 1
    s_sampling_ringuf = xRingbufferCreate(RINGBUF_SIZE_BYTES, RINGBUF_TYPE_NOSPLIT);
    if (s_sampling_ringuf == nullptr) {
        printf("Failed to create sampling ring buffer\n");
        abort();
    }

    size_t item_size;


    // ADS1299 must be in SDATAC mode to be configured
    ESP_ERROR_CHECK(ads1299_disable_continuous_read(&dev1));

    ESP_ERROR_CHECK(ads1299_write_register(&dev1, ADS1299_REG_CONFIG3, ADS1299_CONFIG3_BIAS_ON));

    // Shorting the inputs to measure baseline noise
    ESP_ERROR_CHECK(ads1299_write_register(&dev1, ADS1299_REG_CONFIG2, 0xC0));
    for (uint8_t i = 1; i <= 8; i++) {
        ESP_ERROR_CHECK(ads1299_write_register(&dev1, (ADS1299_REG_CH1SET + (i - 1)), 0x01));
    }
    // ESP_ERROR_CHECK(ads1299_set_all_channels_gain(&dev1, ADS1299_PGA_GAIN_24));

    // Test Signal Verification (CHnSET = 0x05)
    // ESP_ERROR_CHECK(ads1299_write_register(&dev1, ADS1299_REG_CONFIG2, 0xD0));
    // for (uint8_t i = 1; i <= 8; i++) {
    //     ESP_ERROR_CHECK(ads1299_write_register(&dev1, (ADS1299_REG_CH1SET + (i - 1)), 0x05));
    // }


    // ADS1299 must be in RDATAC mode to be read
    ESP_ERROR_CHECK(ads1299_enable_continuous_read(&dev1));

    // Configure the chunk size (how often a chunk is outputted by the driver) and the core it will run one
    ads1299_continuous_config_t cont_cfg = {};
    cont_cfg.on_chunk = on_chunk; // What happens when a chunk is created. In this example, the data is streamed as raw bytes over serial
    cont_cfg.chunk_duration_ms = ADS1299_DEFAULT_CHUNK_MS; // 100 ms chunks
    cont_cfg.ring_buffer_chunks = ADS1299_RING_BUF_SLOTS;  // 8 chunks in ring buffer
    cont_cfg.task_priority = configMAX_PRIORITIES - 2;
    cont_cfg.task_core = DRIVER_TASK_CORE;


    // Apply the config. Different from setting RDATAC. RDATAC is a register inside the ADS1299, this configures the required memory to efficiently transfer data
    ESP_ERROR_CHECK(ads1299_start_continuous(&dev1, &cont_cfg));

    // CRITICAL: Start conversions so the ADC begins pulsing DRDY and triggering interrupts. RDATAC can be enabled but if it's not started, DRDY (data ready) won't pulse.
    // Similarly, you can call ads1299_stop to stop DRDY from pulsing
    ESP_ERROR_CHECK(ads1299_start(&dev1));

    std::array<double, ADS1299_NUM_CHANNELS> shorted_sum_squared_uv{};
    uint32_t total_samples = 0;

    for (int n_chunk = 0; n_chunk < N_SAMPLE_CHUNKS; n_chunk++) {
        void *item = xRingbufferReceive(s_sampling_ringuf, &item_size, portMAX_DELAY);
        if (item != nullptr) {
            auto chunk_samples = static_cast<ads1299_sample_t *>(item);
            size_t num_samples = item_size / sizeof(ads1299_sample_t);

            for (size_t sample = 0; sample < num_samples; sample++) {
                for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
                    int32_t raw_count = chunk_samples[sample].channels[ch];

                    // Convert raw count to microvolts (floating point or int32_t)
                    double uV = ads1299_count_to_microvolts(raw_count, 4500, 1);

                    shorted_sum_squared_uv[ch] += (uV * uV);
                }
            }
            total_samples += num_samples;
            vRingbufferReturnItem(s_sampling_ringuf, item);
        }
    }

    // Print RMS Noise in uV
    ESP_LOGI(TAG, "Shorted Inputs");
    std::array<double, ADS1299_NUM_CHANNELS> shorted_mean_squared_uv{};
    if (total_samples > 0) {
        for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
            double mean_square_uv = shorted_sum_squared_uv[ch] / total_samples;
            double rms_uv = sqrt(mean_square_uv);
            shorted_mean_squared_uv[ch] = mean_square_uv;

            ESP_LOGI(TAG, "CH%d - Mean Square: %.2f uV^2 | RMS Noise: %.2f uV",
                     ch + 1, mean_square_uv, rms_uv);
        }
    }

    ESP_ERROR_CHECK(ads1299_stop(&dev1));

    ESP_ERROR_CHECK(ads1299_disable_continuous_read(&dev1));


    // Test Signal
    /* 9. Test Signal Verification (CHnSET = 0x05) */
    ESP_ERROR_CHECK(ads1299_write_register(&dev1, ADS1299_REG_CONFIG2, 0xD0));
    for (uint8_t i = 1; i <= 8; i++) {
        ESP_ERROR_CHECK(ads1299_write_register(&dev1, (ADS1299_REG_CH1SET + (i - 1)), 0x05));
    }

    // ADS1299 must be in RDATAC mode to be read
    ESP_ERROR_CHECK(ads1299_enable_continuous_read(&dev1));

    ESP_ERROR_CHECK(ads1299_start(&dev1));

    std::array<double, ADS1299_NUM_CHANNELS> signal_sum_squared_uv{};
    total_samples = 0;

    for (int n_chunk = 0; n_chunk < N_SAMPLE_CHUNKS; n_chunk++) {
        void *item = xRingbufferReceive(s_sampling_ringuf, &item_size, portMAX_DELAY);
        if (item != nullptr) {
            auto chunk_samples = static_cast<ads1299_sample_t *>(item);
            size_t num_samples = item_size / sizeof(ads1299_sample_t);

            for (size_t sample = 0; sample < num_samples; sample++) {
                for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
                    int32_t raw_count = chunk_samples[sample].channels[ch];

                    // Convert raw count to microvolts (floating point or int32_t)
                    double uV = ads1299_count_to_microvolts(raw_count, 4500, 1);

                    signal_sum_squared_uv[ch] += (uV * uV);
                }
            }
            total_samples += num_samples;
            vRingbufferReturnItem(s_sampling_ringuf, item);
        }
    }

    ESP_ERROR_CHECK(ads1299_stop(&dev1));
    std::array<double, ADS1299_NUM_CHANNELS> signal_mean_squared_uv{};
    // Print RMS Noise in uV
    ESP_LOGI(TAG, "Test Signal");
    if (total_samples > 0) {
        for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
            double mean_square_uv = signal_sum_squared_uv[ch] / total_samples;
            signal_mean_squared_uv[ch] = mean_square_uv;
            double rms_uv = sqrt(mean_square_uv);

            ESP_LOGI(TAG, "CH%d - Mean Square: %.2f uV^2 | RMS Noise: %.2f uV",
                     ch + 1, mean_square_uv, rms_uv);
        }
    }


    // Compute SNR
    ESP_LOGI(TAG, "Computed SNR");
    std::array<double, ADS1299_NUM_CHANNELS> channel_snr{};
    std::array<double, ADS1299_NUM_CHANNELS> channel_snr_db{};
    if (total_samples > 0) {
        for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
            channel_snr[ch] = signal_mean_squared_uv[ch] / shorted_mean_squared_uv[ch];
            channel_snr_db[ch] = 10 * log10(channel_snr[ch]);

            ESP_LOGI(TAG, "CH%d SNR: %.2f | SNR db: %.2f", ch + 1, channel_snr[ch], channel_snr_db[ch]);
        }
    }


    for (;;) {}

}
