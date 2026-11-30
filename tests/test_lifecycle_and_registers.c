#include "ads1299.h"
#include "mock_esp_idf.h"
#include "test_common.h"

#include <string.h>

static ads1299_config_t make_default_cfg(void)
{
    ads1299_config_t cfg = {
        .spi_host = SPI2_HOST,
        .cs_pin = GPIO_NUM_11,
        .drdy_pin = GPIO_NUM_8,
        .reset_pin = GPIO_NUM_13,
        .start_pin = GPIO_NUM_12,
        .sample_rate = ADS1299_DR_500SPS,
        .spi_clock_hz = 0,
    };
    return cfg;
}

static void test_create_and_init_validation(void)
{
    mock_esp_idf_reset();

    ads1299_t null_dev = ads1299_create(NULL);
    TEST_ASSERT(!null_dev.initialized);
    TEST_ASSERT(null_dev.spi_handle == NULL);
    TEST_ASSERT(null_dev.mutex == NULL);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_init(NULL));

    ads1299_config_t bad_drdy = make_default_cfg();
    bad_drdy.drdy_pin = GPIO_NUM_NC;
    ads1299_t dev = ads1299_create(&bad_drdy);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_init(&dev));

    ads1299_config_t bad_rate = make_default_cfg();
    bad_rate.sample_rate = (ads1299_sample_rate_t)0x07;
    dev = ads1299_create(&bad_rate);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_init(&dev));
}

static void test_init_deinit_hw_pins_and_custom_clock(void)
{
    mock_esp_idf_reset();

    ads1299_config_t cfg = make_default_cfg();
    cfg.spi_clock_hz = 2000000;
    ads1299_t dev = ads1299_create(&cfg);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));
    TEST_ASSERT(dev.initialized);
    TEST_ASSERT(!dev.rdatac_active);
    TEST_ASSERT(dev.spi_handle != NULL);
    TEST_ASSERT(dev.mutex != NULL);

    /* Double init rejected */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_init(&dev));

    mock_esp_state_t st;
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_U32(1U, st.reset_pulse_count);
    TEST_ASSERT_EQ_INT(2000000, st.last_dev_cfg.clock_speed_hz);
    TEST_ASSERT_EQ_INT(1, st.last_dev_cfg.mode);
    TEST_ASSERT_EQ_INT(1, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(1, st.active_semaphores);

    /* Verify baseline registers written by init */
    TEST_ASSERT_EQ_U32(0x95U, mock_ads1299_get_reg(ADS1299_REG_CONFIG1));
    TEST_ASSERT_EQ_U32(0xC0U, mock_ads1299_get_reg(ADS1299_REG_CONFIG2));
    TEST_ASSERT_EQ_U32(0xE0U, mock_ads1299_get_reg(ADS1299_REG_CONFIG3));
    for (uint8_t r = ADS1299_REG_CH1SET; r <= ADS1299_REG_CH8SET; r++) {
        TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(r));
    }

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
    TEST_ASSERT(!dev.initialized);
    TEST_ASSERT(dev.spi_handle == NULL);
    TEST_ASSERT(dev.mutex == NULL);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_deinit(&dev));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_deinit(NULL));

    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(0, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(0, st.active_semaphores);

    /* Re-init works cleanly after deinit */
    cfg.spi_clock_hz = 0; /* default 4 MHz */
    dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(ADS1299_DEFAULT_SPI_CLOCK_HZ, st.last_dev_cfg.clock_speed_hz);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
}

static void test_init_no_hw_reset_or_start_pins(void)
{
    mock_esp_idf_reset();

    ads1299_config_t cfg = make_default_cfg();
    cfg.reset_pin = GPIO_NUM_NC;
    cfg.start_pin = GPIO_NUM_NC;
    ads1299_t dev = ads1299_create(&cfg);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));

    mock_esp_state_t st;
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_U32(0U, st.reset_pulse_count);
    TEST_ASSERT(st.cmd_history_len >= 2U);
    TEST_ASSERT_EQ_U32(ADS1299_CMD_RESET, st.cmd_history[0]);
    TEST_ASSERT_EQ_U32(ADS1299_CMD_SDATAC, st.cmd_history[1]);

    TEST_ASSERT_EQ_INT(ESP_ERR_NOT_SUPPORTED, ads1299_reset_hardware(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_start(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_stop(&dev));

    mock_esp_get_state(&st);
    TEST_ASSERT(st.cmd_history_len >= 4U);
    TEST_ASSERT_EQ_U32(ADS1299_CMD_START, st.cmd_history[2]);
    TEST_ASSERT_EQ_U32(ADS1299_CMD_STOP, st.cmd_history[3]);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
}

static void test_init_id_retry_and_failure_cleanup(void)
{
    mock_esp_idf_reset();

    /* Succeeds after 3 dummy 0x00 ID reads */
    mock_ads1299_set_id_dummy_reads(3, 0x00);
    ads1299_config_t cfg = make_default_cfg();
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));

    /* Fails with ESP_ERR_NOT_FOUND after 50 consecutive 0xFF reads, leaking nothing */
    mock_esp_idf_reset();
    mock_ads1299_set_id_dummy_reads(60, 0xFF);
    dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_ERR_NOT_FOUND, ads1299_init(&dev));
    TEST_ASSERT(!dev.initialized);
    TEST_ASSERT(dev.spi_handle == NULL);
    TEST_ASSERT(dev.mutex == NULL);

    mock_esp_state_t st;
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(0, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(0, st.active_semaphores);

    /* Fail SPI add device */
    mock_esp_idf_reset();
    mock_inject_spi_add_error(ESP_FAIL);
    dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_FAIL, ads1299_init(&dev));
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(0, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(0, st.active_semaphores);

    /* Fail SPI tx during CONFIG1 write after ID succeeds */
    mock_esp_idf_reset();
    dev = ads1299_create(&cfg);
    mock_inject_spi_tx_error_at_call(4, ESP_FAIL); /* 1=SDATAC, 2=RREG cmd, 3=RREG data, 4=WREG cmd */
    TEST_ASSERT_EQ_INT(ESP_FAIL, ads1299_init(&dev));
    mock_esp_get_state(&st);
    TEST_ASSERT_EQ_INT(0, st.active_spi_devices);
    TEST_ASSERT_EQ_INT(0, st.active_semaphores);
    TEST_ASSERT_EQ_U32(st.bus_acquire_count, st.bus_release_count);
}

static void test_register_access_masks_and_guards(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg();
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));

    /* Basic read/write */
    uint8_t val = 0;
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_read_register(&dev, ADS1299_REG_ID, &val));
    TEST_ASSERT_EQ_U32(0x3EU, val);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_write_register(&dev, ADS1299_REG_LOFF, 0xA5));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_read_register(&dev, ADS1299_REG_LOFF, &val));
    TEST_ASSERT_EQ_U32(0xA5U, val);

    /* Read-only register writes rejected */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_write_register(&dev, ADS1299_REG_ID, 0x00));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_write_register(&dev, ADS1299_REG_LOFF_STATP, 0x00));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_write_register(&dev, ADS1299_REG_LOFF_STATN, 0x00));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_update_register_masked(&dev, ADS1299_REG_ID, 0xFF, 0x00));

    /* Multi-register range spanning read-only register rejected */
    uint8_t buf4[4] = {1, 2, 3, 4};
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_write_registers(&dev, ADS1299_REG_LOFF_FLIP, buf4, 4));

    /* Out of bounds rejected */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_write_register(&dev, ADS1299_MAX_REG_ADDR + 1, 0x00));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_read_registers(&dev, ADS1299_MAX_REG_ADDR, buf4, 2));

    /* Masked update preserves unmasked bits and skips redundant write */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_write_register(&dev, ADS1299_REG_GPIO, 0x5A));
    mock_esp_state_t before, after;
    mock_esp_get_state(&before);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_update_register_masked(&dev, ADS1299_REG_GPIO, 0x0F, 0x0A));
    mock_esp_get_state(&after);
    TEST_ASSERT_EQ_U32(before.wreg_count, after.wreg_count); /* unchanged -> no WREG */

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_update_register_masked(&dev, ADS1299_REG_GPIO, 0x0F, 0xF3));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_read_register(&dev, ADS1299_REG_GPIO, &val));
    TEST_ASSERT_EQ_U32(0x53U, val);

    /* RDATAC mode rejects register reads/writes, including via raw send_command */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_enable_continuous_read(&dev));
    TEST_ASSERT(dev.rdatac_active);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_write_register(&dev, ADS1299_REG_LOFF, 0x11));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_read_register(&dev, ADS1299_REG_LOFF, &val));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_update_register_masked(&dev, ADS1299_REG_LOFF, 0xFF, 0x11));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_set_sample_rate(&dev, ADS1299_DR_1kSPS));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_send_command(&dev, ADS1299_CMD_SDATAC));
    TEST_ASSERT(!dev.rdatac_active);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_send_command(&dev, ADS1299_CMD_RDATAC));
    TEST_ASSERT(dev.rdatac_active);
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_write_register(&dev, ADS1299_REG_LOFF, 0x22));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_disable_continuous_read(&dev));
    TEST_ASSERT(!dev.rdatac_active);

    /* Bus acquire/release remains balanced even on SPI tx error */
    mock_inject_spi_tx_error_at_call(2, ESP_FAIL); /* fail payload phase of WREG */
    TEST_ASSERT_EQ_INT(ESP_FAIL, ads1299_write_register(&dev, ADS1299_REG_LOFF, 0x33));
    mock_esp_get_state(&after);
    TEST_ASSERT_EQ_U32(after.bus_acquire_count, after.bus_release_count);
    TEST_ASSERT(!after.bus_acquired);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
}

static void test_configuration_helpers(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg();
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));

    /* Sample rate */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_set_sample_rate(&dev, (ads1299_sample_rate_t)0x09));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_sample_rate(&dev, ADS1299_DR_2kSPS));
    TEST_ASSERT_EQ_U32(ADS1299_DR_2kSPS, dev.config.sample_rate);
    TEST_ASSERT_EQ_U32(0x93U, mock_ads1299_get_reg(ADS1299_REG_CONFIG1));

    /* Per-channel and all-channel gain, mux, powerdown preserve orthogonal bits */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_set_channel_gain(&dev, 0, ADS1299_PGA_GAIN_24));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_set_channel_gain(&dev, 9, ADS1299_PGA_GAIN_24));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_channel_gain(&dev, 3, ADS1299_PGA_GAIN_24));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_channel_mux(&dev, 3, ADS1299_INPUT_TEST_SIGNAL));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_channel_powerdown(&dev, 3, true));
    TEST_ASSERT_EQ_U32(0xE5U, mock_ads1299_get_reg(ADS1299_REG_CH3SET)); /* PD=1(0x80) | GAIN=24(0x60) | MUX=5(0x05) */

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_channels_gain(&dev, ADS1299_PGA_GAIN_12));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_channels_mux(&dev, ADS1299_INPUT_SHORTED));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_channels_powerdown(&dev, false));
    for (uint8_t r = ADS1299_REG_CH1SET; r <= ADS1299_REG_CH8SET; r++) {
        TEST_ASSERT_EQ_U32(0x51U, mock_ads1299_get_reg(r));
    }

    /* SRB1 */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_srb1(&dev, true));
    TEST_ASSERT_EQ_U32(ADS1299_MISC1_SRB1_ON, mock_ads1299_get_reg(ADS1299_REG_MISC1));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_srb1(&dev, false));
    TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(ADS1299_REG_MISC1));

    /* BIAS enable/disable must preserve PD_REFBUF (bit 7 = 1 in 0xE0) */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_bias_enabled(&dev, true));
    TEST_ASSERT_EQ_U32(0xECU, mock_ads1299_get_reg(ADS1299_REG_CONFIG3));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_bias_enabled(&dev, false));
    TEST_ASSERT_EQ_U32(0xE0U, mock_ads1299_get_reg(ADS1299_REG_CONFIG3));

    /* CONFIG4 LOFF_COMP */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_config4_loff_comp(&dev, true));
    TEST_ASSERT_EQ_U32(0x02U, mock_ads1299_get_reg(ADS1299_REG_CONFIG4));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_config4_loff_comp(&dev, false));
    TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(ADS1299_REG_CONFIG4));

    /* Bias & LOFF sense + flip */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_bias_sense(&dev, true, 0x55));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_bias_sense(&dev, 2, true, true));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_bias_sense(&dev, 1, true, false));
    TEST_ASSERT_EQ_U32(0x56U, mock_ads1299_get_reg(ADS1299_REG_BIAS_SENSP));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_bias_sense(&dev, false, 0x0F));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_bias_sense(&dev, 8, false, true));
    TEST_ASSERT_EQ_U32(0x8FU, mock_ads1299_get_reg(ADS1299_REG_BIAS_SENSN));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_loff_sense(&dev, true, 0xAA));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_loff_sense(&dev, 1, true, true));
    TEST_ASSERT_EQ_U32(0xABU, mock_ads1299_get_reg(ADS1299_REG_LOFF_SENSP));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_all_loff_sense(&dev, false, 0x11));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_loff_sense(&dev, 1, false, false));
    TEST_ASSERT_EQ_U32(0x10U, mock_ads1299_get_reg(ADS1299_REG_LOFF_SENSN));

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_loff_flip(&dev, 4, true));
    TEST_ASSERT_EQ_U32(0x08U, mock_ads1299_get_reg(ADS1299_REG_LOFF_FLIP));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_set_loff_flip(&dev, 4, false));
    TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(ADS1299_REG_LOFF_FLIP));

    /* Standby, wakeup, software reset */
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_standby(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_wakeup(&dev));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_reset_software(&dev));
    TEST_ASSERT(dev.rdatac_active);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_disable_continuous_read(&dev));
    TEST_ASSERT(!dev.rdatac_active);

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
}

static void test_read_sample_and_self_test(void)
{
    mock_esp_idf_reset();
    ads1299_config_t cfg = make_default_cfg();
    ads1299_t dev = ads1299_create(&cfg);
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_init(&dev));

    /* Self-test guards */
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_ARG, ads1299_self_test(NULL, NULL, NULL));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_enable_continuous_read(&dev));
    TEST_ASSERT_EQ_INT(ESP_ERR_INVALID_STATE, ads1299_self_test(&dev, NULL, NULL));
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_disable_continuous_read(&dev));

    /* Push 3 frames: 1 for read_sample, 1 for self-test short, 1 for self-test test-sig */
    uint8_t f1[ADS1299_FRAME_SIZE] = {0xC0, 0x00, 0x01, 0x00, 0x00, 0x2A};
    uint8_t f_short[ADS1299_FRAME_SIZE] = {0xC0, 0x00, 0x02, 0x00, 0x00, 0x05};
    uint8_t f_test[ADS1299_FRAME_SIZE] = {0xC0, 0x00, 0x03, 0x00, 0x7F, 0xFF};
    mock_ads1299_push_frame(f1);
    mock_ads1299_push_frame(f_short);
    mock_ads1299_push_frame(f_test);

    ads1299_sample_t s = {0};
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_read_sample(&dev, &s));
    TEST_ASSERT_EQ_INT(42, s.channels[0]);
    TEST_ASSERT_EQ_U32(0x01U, s.status[2]);

    /* Script DRDY edges for both phases of self_test */
    const int seq[] = {0, 1, 0, 0, 1, 0};
    mock_gpio_set_drdy_sequence(seq, sizeof(seq) / sizeof(seq[0]), 0);

    ads1299_sample_t short_s = {0};
    ads1299_sample_t test_s = {0};
    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_self_test(&dev, &short_s, &test_s));
    TEST_ASSERT_EQ_INT(5, short_s.channels[0]);
    TEST_ASSERT_EQ_INT(32767, test_s.channels[0]);

    /* Verify self_test restored CONFIG2=0xC0 and CHnSET=0x00 */
    TEST_ASSERT_EQ_U32(0xC0U, mock_ads1299_get_reg(ADS1299_REG_CONFIG2));
    for (uint8_t r = ADS1299_REG_CH1SET; r <= ADS1299_REG_CH8SET; r++) {
        TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(r));
    }

    /* Timeout test: stuck DRDY high -> ESP_ERR_TIMEOUT and still restores registers */
    mock_ads1299_set_reg(ADS1299_REG_CONFIG2, 0xD0);
    mock_gpio_set_input_level(cfg.drdy_pin, 1);
    TEST_ASSERT_EQ_INT(ESP_ERR_TIMEOUT, ads1299_self_test(&dev, NULL, NULL));
    TEST_ASSERT_EQ_U32(0xC0U, mock_ads1299_get_reg(ADS1299_REG_CONFIG2));
    for (uint8_t r = ADS1299_REG_CH1SET; r <= ADS1299_REG_CH8SET; r++) {
        TEST_ASSERT_EQ_U32(0x00U, mock_ads1299_get_reg(r));
    }

    TEST_ASSERT_EQ_INT(ESP_OK, ads1299_deinit(&dev));
}

int main(void)
{
    RUN_TEST(test_create_and_init_validation);
    RUN_TEST(test_init_deinit_hw_pins_and_custom_clock);
    RUN_TEST(test_init_no_hw_reset_or_start_pins);
    RUN_TEST(test_init_id_retry_and_failure_cleanup);
    RUN_TEST(test_register_access_masks_and_guards);
    RUN_TEST(test_configuration_helpers);
    RUN_TEST(test_read_sample_and_self_test);
    TEST_SUITE_MAIN("test_lifecycle_and_registers");
}
