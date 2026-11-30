#include "ads1299.h"
#include "mock_esp_idf.h"
#include "test_common.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <string.h>
#include <time.h>

static ads1299_config_t make_default_cfg(void)
{
    ads1299_config_t cfg = {
        .spi_host = SPI2_HOST,
        .cs_pin = GPIO_NUM_11,
        .drdy_pin = GPIO_NUM_8,
        .reset_pin = GPIO_NUM_13,
        .start_pin = GPIO_NUM_12,
        .sample_rate = ADS1299_DR_250SPS,
        .spi_clock_hz = 0,
    };
    return cfg;
}

static void encode_sample_frame(uint8_t frame[ADS1299_FRAME_SIZE], uint32_t seq)
{
    memset(frame, 0, ADS1299_FRAME_SIZE);
    frame[0] = 0xC0;
    frame[1] = (uint8_t)((seq >> 8) & 0xFFU);
    frame[2] = (uint8_t)(seq & 0xFFU);
    for (size_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        uint32_t val = (seq + 1U) * 100U + (uint32_t)ch;
        size_t off = ADS1299_STATUS_BYTES + ch * ADS1299_BYTES_PER_CHANNEL;
        frame[off]     = (uint8_t)((val >> 16) & 0xFFU);
        frame[off + 1] = (uint8_t)((val >> 8) & 0xFFU);
        frame[off + 2] = (uint8_t)(val & 0xFFU);
    }
}

typedef struct {
    pthread_mutex_t mtx;
    pthread_cond_t cond;

    ads1299_sample_t received[64];
    size_t total_samples;
    size_t chunk_count;
    int64_t last_dropped;
    int64_t last_overflows;

    esp_err_t errors[16];
    size_t error_count;

    /* Optional blocking gate for overflow regression test */
    bool block_first_chunk;
    bool first_chunk_entered;
    bool release_first_chunk;
    bool first_chunk_corrupted_during_wait;
} stream_capture_t;

static void capture_init(stream_capture_t *cap)
{
    memset(cap, 0, sizeof(*cap));
    pthread_mutex_init(&cap->mtx, NULL);
    pthread_cond_init(&cap->cond, NULL);
}

static void capture_destroy(stream_capture_t *cap)
{
    pthread_cond_destroy(&cap->cond);
    pthread_mutex_destroy(&cap->mtx);
}

static void on_chunk_capture(const ads1299_chunk_t *chunk, void *ctx)
{
    stream_capture_t *cap = (stream_capture_t *)ctx;
    pthread_mutex_lock(&cap->mtx);

    if (cap->block_first_chunk && cap->chunk_count == 0U) {
        ads1299_sample_t snapshot[16];
        size_t n = (chunk->n_samples < 16U) ? chunk->n_samples : 16U;
        memcpy(snapshot, chunk->samples, n * sizeof(ads1299_sample_t));

        cap->first_chunk_entered = true;
        pthread_cond_broadcast(&cap->cond);
        while (!cap->release_first_chunk) {
            pthread_cond_wait(&cap->cond, &cap->mtx);
        }

        if (memcmp(snapshot, chunk->samples, n * sizeof(ads1299_sample_t)) != 0) {
            cap->first_chunk_corrupted_during_wait = true;
        }
    }

    for (size_t i = 0; i < chunk->n_samples; i++) {
        if (cap->total_samples < sizeof(cap->received) / sizeof(cap->received[0])) {
            cap->received[cap->total_samples] = chunk->samples[i];
        }
        cap->total_samples++;
    }
    cap->chunk_count++;
    cap->last_dropped = chunk->dropped_count;
    cap->last_overflows = chunk->overflow_count;
    pthread_cond_broadcast(&cap->cond);
    pthread_mutex_unlock(&cap->mtx);
}

static void on_error_capture(esp_err_t err, void *ctx)
{
    stream_capture_t *cap = (stream_capture_t *)ctx;
    pthread_mutex_lock(&cap->mtx);
    if (cap->error_count < sizeof(cap->errors) / sizeof(cap->errors[0])) {
        cap->errors[cap->error_count] = err;
    }
    cap->error_count++;
    pthread_cond_broadcast(&cap->cond);
    pthread_mutex_unlock(&cap->mtx);
}

static bool wait_for_chunks(stream_capture_t *cap, size_t target_chunks, uint32_t timeout_ms)
{
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += (time_t)(timeout_ms / 1000U);
    dl.tv_nsec += (long)((timeout_ms % 1000U) * 1000000L);
    if (dl.tv_nsec >= 1000000000L) {
        dl.tv_sec += 1;
        dl.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&cap->mtx);
    while (cap->chunk_count < target_chunks) {
        if (pthread_cond_timedwait(&cap->cond, &cap->mtx, &dl) != 0) {
            break;
        }
    }
    bool ok = (cap->chunk_count >= target_chunks);
    pthread_mutex_unlock(&cap->mtx);
    return ok;
}

static bool wait_for_errors(stream_capture_t *cap, size_t target_errors, uint32_t timeout_ms)
{
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += (time_t)(timeout_ms / 1000U);
    dl.tv_nsec += (long)((timeout_ms % 1000U) * 1000000L);
    if (dl.tv_nsec >= 1000000000L) {
        dl.tv_sec += 1;
        dl.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&cap->mtx);
    while (cap->error_count < target_errors) {
        if (pthread_cond_timedwait(&cap->cond, &cap->mtx, &dl) != 0) {
            break;
        }
    }
    bool ok = (cap->error_count >= target_errors);
    pthread_mutex_unlock(&cap->mtx);
    return ok;
}

static void test_continuous_validation_and_lifecycle(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg();
    ads1299_t dev = ads1299_create(&cfg);

    stream_capture_t cap;
    capture_init(&cap);

    ads1299_continuous_config_t cont = {
        .on_chunk = on_chunk_capture,
        .on_error = on_error_capture,
        .ctx = &cap,
        .chunk_duration_ms = 40,
        .ring_buffer_chunks = 4,
    };

    TEST_ASSERT(!ads1299_is_running(NULL));
    TEST_ASSERT(!ads1299_is_running(&dev));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(NULL, &cont));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(&dev, NULL));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_start_continuous(&dev, &cont));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_stop_continuous(NULL));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_stop_continuous(&dev));

    ads1299_continuous_config_t bad_cb = cont;
    bad_cb.on_chunk = NULL;
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(&dev, &bad_cb));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));

    /* chunk_samples == 0 (250 SPS * 1 ms / 1000 = 0) */
    ads1299_continuous_config_t zero_samples = cont;
    zero_samples.chunk_duration_ms = 1;
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(&dev, &zero_samples));

    /* chunk_samples > UINT32_MAX */
    ads1299_continuous_config_t huge_ms = cont;
    huge_ms.chunk_duration_ms = UINT32_MAX;
    dev.config.sample_rate = ADS1299_DR_16kSPS;
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(&dev, &huge_ms));
    dev.config.sample_rate = ADS1299_DR_250SPS;

    /* ring_buffer_chunks > (1 << 30) */
    ads1299_continuous_config_t huge_ring = cont;
    huge_ring.ring_buffer_chunks = (1U << 30) + 1U;
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_start_continuous(&dev, &huge_ring));

    /* Start/stop and double-start / idempotent double-stop */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start_continuous(&dev, &cont));
    TEST_ASSERT(ads1299_is_running(&dev));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_start_continuous(&dev, &cont));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_self_test(&dev, NULL, NULL));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop_continuous(&dev));
    TEST_ASSERT(!ads1299_is_running(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop_continuous(&dev));

    /* Start again, then deinit directly while running -> must stop cleanly with 0 leaks */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start_continuous(&dev, &cont));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
    TEST_ASSERT(!ads1299_is_running(&dev));

    mock_esp_state_t st;
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(0, st.active_isr_handlers);
    TEST_ASSERT_EQ_INT(0, st.active_dma_allocs);
    TEST_ASSERT_EQ_INT(0, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(0, st.active_semaphores);

    capture_destroy(&cap);
}

static void test_end_to_end_streaming_and_spi_error(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg(); /* 250 SPS */
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_enable_continuous_read(&dev));

    stream_capture_t cap;
    capture_init(&cap);

    /* 250 SPS * 40 ms = 10 samples per chunk */
    ads1299_continuous_config_t cont = {
        .on_chunk = on_chunk_capture,
        .on_error = on_error_capture,
        .ctx = &cap,
        .chunk_duration_ms = 40,
        .ring_buffer_chunks = 4,
    };
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start_continuous(&dev, &cont));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start(&dev));

    /* Push 30 unique frames synchronously so 0 DRDYs are missed */
    for (uint32_t seq = 0; seq < 30; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        TEST_ASSERT_EQ_U32(seq + 1U, mock_wait_for_rdatac_frames(seq + 1U, 2000));
    }

    TEST_ASSERT(wait_for_chunks(&cap, 3, 2000));
    TEST_ASSERT_EQ_U32(3U, (uint32_t)cap.chunk_count);
    TEST_ASSERT_EQ_U32(30U, (uint32_t)cap.total_samples);
    TEST_ASSERT_EQ_INT(0, cap.last_dropped);
    TEST_ASSERT_EQ_INT(0, cap.last_overflows);

    for (uint32_t seq = 0; seq < 30; seq++) {
        TEST_ASSERT_EQ_U32(seq & 0xFFU, cap.received[seq].status[2]);
        for (size_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
            int32_t expected = (int32_t)((seq + 1U) * 100U + (uint32_t)ch);
            TEST_ASSERT_EQ_INT(expected, cap.received[seq].channels[ch]);
        }
    }

    /* Inject 1 SPI error on the next polling transmit and verify on_error + recovery */
    mock_esp_state_t st_before;
    mock_esp_get_state(&st_before);
    mock_inject_spi_tx_error_at_call(1, ESP_FAIL);
    TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
    TEST_ASSERT_EQ_U32(st_before.spi_tx_count + 1U,
                       mock_wait_for_spi_tx_count(st_before.spi_tx_count + 1U, 2000));
    TEST_ASSERT(wait_for_errors(&cap, 1, 2000));
    TEST_ASSERT_EQ_INT(ESP_FAIL, cap.errors[0]);

    /* Push 10 more valid samples -> 4th chunk has dropped_count == 1 */
    for (uint32_t seq = 30; seq < 40; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        TEST_ASSERT_EQ_U32(seq + 1U, mock_wait_for_rdatac_frames(seq + 1U, 2000));
    }

    TEST_ASSERT(wait_for_chunks(&cap, 4, 2000));
    TEST_ASSERT_EQ_INT(1, cap.last_dropped);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop_continuous(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
    capture_destroy(&cap);
}

static void test_ring_overflow_preserves_unread_chunk_data(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg(); /* 250 SPS */
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_enable_continuous_read(&dev));

    stream_capture_t cap;
    capture_init(&cap);
    cap.block_first_chunk = true;

    /* 250 SPS * 16 ms = 4 samples per chunk; capacity = 2 slots */
    ads1299_continuous_config_t cont = {
        .on_chunk = on_chunk_capture,
        .on_error = on_error_capture,
        .ctx = &cap,
        .chunk_duration_ms = 16,
        .ring_buffer_chunks = 2,
    };
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start_continuous(&dev, &cont));

    /* Chunk 0 (seq 0..3): handler blocks inside on_chunk while holding slot 0 */
    uint32_t frames_sent = 0;
    for (uint32_t seq = 0; seq < 4; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        frames_sent++;
        TEST_ASSERT_EQ_U32(frames_sent, mock_wait_for_rdatac_frames(frames_sent, 2000));
    }

    pthread_mutex_lock(&cap.mtx);
    while (!cap.first_chunk_entered) {
        pthread_cond_wait(&cap.cond, &cap.mtx);
    }
    pthread_mutex_unlock(&cap.mtx);

    /* Chunk 1 (seq 4..7): fills slot 1 (ring now full: head - tail == 2) */
    for (uint32_t seq = 4; seq < 8; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        frames_sent++;
        TEST_ASSERT_EQ_U32(frames_sent, mock_wait_for_rdatac_frames(frames_sent, 2000));
    }

    /* Push 8 overflow samples (seq 8..15) while slot 0 & slot 1 are both occupied */
    for (uint32_t seq = 8; seq < 16; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        frames_sent++;
        TEST_ASSERT_EQ_U32(frames_sent, mock_wait_for_rdatac_frames(frames_sent, 2000));
    }

    /* Unblock handler and verify chunk 0 was NOT corrupted while held */
    pthread_mutex_lock(&cap.mtx);
    cap.release_first_chunk = true;
    pthread_cond_broadcast(&cap.cond);
    pthread_mutex_unlock(&cap.mtx);

    TEST_ASSERT(wait_for_chunks(&cap, 2, 2000));
    TEST_ASSERT(!cap.first_chunk_corrupted_during_wait);
    TEST_ASSERT_EQ_U32(8U, (uint32_t)cap.total_samples);

    /* Verify chunk 0 (seq 0..3) and chunk 1 (seq 4..7) are both completely intact */
    for (uint32_t i = 0; i < 8; i++) {
        TEST_ASSERT_EQ_INT((int32_t)((i + 1U) * 100U), cap.received[i].channels[0]);
    }
    TEST_ASSERT(cap.last_overflows >= 2);
    TEST_ASSERT(cap.last_dropped >= 8);

    /* Push 4 more samples (seq 16..19) after draining -> streaming recovers cleanly */
    for (uint32_t seq = 16; seq < 20; seq++) {
        uint8_t frame[ADS1299_FRAME_SIZE];
        encode_sample_frame(frame, seq);
        mock_ads1299_push_frame(frame);
        TEST_ASSERT(mock_gpio_trigger_drdy_isr(cfg.drdy_pin));
        frames_sent++;
        TEST_ASSERT_EQ_U32(frames_sent, mock_wait_for_rdatac_frames(frames_sent, 2000));
    }
    TEST_ASSERT(wait_for_chunks(&cap, 3, 2000));
    TEST_ASSERT_EQ_INT(1700, cap.received[8].channels[0]);
    TEST_ASSERT_EQ_INT(2000, cap.received[11].channels[0]);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop_continuous(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
    capture_destroy(&cap);
}

int main(void)
{
    RUN_TEST(test_continuous_validation_and_lifecycle);
    RUN_TEST(test_end_to_end_streaming_and_spi_error);
    RUN_TEST(test_ring_overflow_preserves_unread_chunk_data);
    mock_esp_idf_reset();
    TEST_SUITE_MAIN("test_continuous_acquisition");
}
