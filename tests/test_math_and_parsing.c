#include "ads1299.h"
#include "mock_esp_idf.h"
#include "test_common.h"

#include <limits.h>
#include <string.h>

static void test_ticks_to_us_macros(void)
{
    TEST_ASSERT_EQ_U32(1U, ADS1299_T_CLK_US);
    TEST_ASSERT_EQ_U32(1U, ADS1299_T_PULSE);
    TEST_ASSERT_EQ_U32(9U, ADS1299_T_RESET);
    TEST_ASSERT_EQ_U32(2U, ADS1299_T_WAKEUP);
    /* Large tick count must not overflow 32-bit intermediate arithmetic */
    TEST_ASSERT_EQ_U32(1000000000U, ADS1299_TICKS_TO_US(2048000000UL));
}

static void test_sample_rate_to_hz(void)
{
    TEST_ASSERT_EQ_U32(16000U, ads1299_sample_rate_to_hz(ADS1299_DR_16kSPS));
    TEST_ASSERT_EQ_U32(8000U,  ads1299_sample_rate_to_hz(ADS1299_DR_8kSPS));
    TEST_ASSERT_EQ_U32(4000U,  ads1299_sample_rate_to_hz(ADS1299_DR_4kSPS));
    TEST_ASSERT_EQ_U32(2000U,  ads1299_sample_rate_to_hz(ADS1299_DR_2kSPS));
    TEST_ASSERT_EQ_U32(1000U,  ads1299_sample_rate_to_hz(ADS1299_DR_1kSPS));
    TEST_ASSERT_EQ_U32(500U,   ads1299_sample_rate_to_hz(ADS1299_DR_500SPS));
    TEST_ASSERT_EQ_U32(250U,   ads1299_sample_rate_to_hz(ADS1299_DR_250SPS));
    TEST_ASSERT_EQ_U32(0U,     ads1299_sample_rate_to_hz((ads1299_sample_rate_t)0x07));
    TEST_ASSERT_EQ_U32(0U,     ads1299_sample_rate_to_hz((ads1299_sample_rate_t)0xFF));
}

static void test_parse_frame_null_and_sign_extension(void)
{
    uint8_t raw[ADS1299_FRAME_SIZE] = {0};
    ads1299_sample_t out;
    memset(&out, 0xAA, sizeof(out));

    /* NULL guards should be no-ops */
    ads1299_parse_frame(NULL, 1234, &out);
    ads1299_parse_frame(raw, 1234, NULL);

    /* Status bytes */
    raw[0] = 0xC1;
    raw[1] = 0x5A;
    raw[2] = 0xA5;

    const uint32_t encoded[ADS1299_NUM_CHANNELS] = {
        0x000000U, /* 0 */
        0x000001U, /* +1 */
        0x7FFFFFU, /* +8388607 (max positive 24-bit) */
        0x800000U, /* -8388608 (min negative 24-bit) */
        0xFFFFFFU, /* -1 */
        0x123456U, /* +1193046 */
        0xFEDCB9U, /* -74567 */
        0x800001U, /* -8388607 */
    };
    const int32_t expected[ADS1299_NUM_CHANNELS] = {
        0,
        1,
        8388607,
        -8388608,
        -1,
        1193046,
        -74567,
        -8388607,
    };

    for (size_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        size_t off = ADS1299_STATUS_BYTES + ch * ADS1299_BYTES_PER_CHANNEL;
        raw[off]     = (uint8_t)((encoded[ch] >> 16) & 0xFFU);
        raw[off + 1] = (uint8_t)((encoded[ch] >> 8) & 0xFFU);
        raw[off + 2] = (uint8_t)(encoded[ch] & 0xFFU);
    }

    ads1299_parse_frame(raw, 987654321LL, &out);

    TEST_ASSERT_EQ_U32(0xC1U, out.status[0]);
    TEST_ASSERT_EQ_U32(0x5AU, out.status[1]);
    TEST_ASSERT_EQ_U32(0xA5U, out.status[2]);
    TEST_ASSERT(out.timestamp_us == 987654321LL);

    for (size_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        TEST_ASSERT_EQ_INT(expected[ch], out.channels[ch]);
    }
}

static void test_voltage_conversions(void)
{
    const struct {
        ads1299_pga_gain_t gain;
        uint32_t factor;
    } gains[] = {
        {ADS1299_PGA_GAIN_1,  1U},
        {ADS1299_PGA_GAIN_2,  2U},
        {ADS1299_PGA_GAIN_4,  4U},
        {ADS1299_PGA_GAIN_6,  6U},
        {ADS1299_PGA_GAIN_8,  8U},
        {ADS1299_PGA_GAIN_12, 12U},
        {ADS1299_PGA_GAIN_24, 24U},
    };

    for (size_t i = 0; i < sizeof(gains) / sizeof(gains[0]); i++) {
        ads1299_pga_gain_t g = gains[i].gain;
        uint32_t factor = gains[i].factor;

        /* Zero count -> 0 across all converters */
        TEST_ASSERT_EQ_INT(0, ads1299_count_to_microvolts(0, 4500, g));
        TEST_ASSERT_EQ_INT(0, ads1299_count_to_nanovolts(0, 4500, g));
        TEST_ASSERT_DOUBLE_NEAR(0.0, ads1299_count_to_microvolts_f(0, 4500, g), 1e-12);

        /* Full scale negative (-2^23) equals exact -VREF / Gain */
        int32_t expected_neg_fs_uv = -(int32_t)((4500LL * 1000LL) / (int64_t)factor);
        int64_t expected_neg_fs_nv = -(4500LL * 1000000LL) / (int64_t)factor;
        TEST_ASSERT_EQ_INT(expected_neg_fs_uv, ads1299_count_to_microvolts(-8388608, 4500, g));
        TEST_ASSERT_EQ_INT(expected_neg_fs_nv, ads1299_count_to_nanovolts(-8388608, 4500, g));
        TEST_ASSERT_DOUBLE_NEAR(-4500000.0 / (double)factor,
                                ads1299_count_to_microvolts_f(-8388608, 4500, g),
                                1e-6);

        /* Positive max (2^23 - 1) */
        double exp_pos_uv = (8388607.0 * 4500.0 * 1000.0) / ((double)factor * 8388608.0);
        TEST_ASSERT_DOUBLE_NEAR(exp_pos_uv,
                                ads1299_count_to_microvolts_f(8388607, 4500, g),
                                1e-6);
    }

    /* Sub-microvolt resolution check at Gain=24, VREF=4500mV: 1 LSB ~= 22.3517 nV */
    TEST_ASSERT_EQ_INT(0, ads1299_count_to_microvolts(1, 4500, ADS1299_PGA_GAIN_24));
    TEST_ASSERT_EQ_INT(22, ads1299_count_to_nanovolts(1, 4500, ADS1299_PGA_GAIN_24));
    TEST_ASSERT_DOUBLE_NEAR(0.02235174179, ads1299_count_to_microvolts_f(1, 4500, ADS1299_PGA_GAIN_24), 1e-9);

    /* Different VREF (e.g. 2500 mV) */
    TEST_ASSERT_EQ_INT(-2500000, ads1299_count_to_microvolts(-8388608, 2500, ADS1299_PGA_GAIN_1));

    /* Invalid gain enum returns 0 cleanly */
    TEST_ASSERT_EQ_INT(0, ads1299_count_to_microvolts(1000, 4500, (ads1299_pga_gain_t)0x70));
    TEST_ASSERT_EQ_INT(0, ads1299_count_to_nanovolts(1000, 4500, (ads1299_pga_gain_t)0x70));
    TEST_ASSERT_DOUBLE_NEAR(0.0, ads1299_count_to_microvolts_f(1000, 4500, (ads1299_pga_gain_t)0x70), 1e-12);
}

int main(void)
{
    mock_esp_idf_reset();
    RUN_TEST(test_ticks_to_us_macros);
    RUN_TEST(test_sample_rate_to_hz);
    RUN_TEST(test_parse_frame_null_and_sign_extension);
    RUN_TEST(test_voltage_conversions);
    TEST_SUITE_MAIN("test_math_and_parsing");
}
