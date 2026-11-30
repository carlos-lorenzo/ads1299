#ifndef MOCK_ESP_LOG_H
#define MOCK_ESP_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

void mock_esp_log(char level, const char *tag, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

#define ESP_LOGE(tag, format, ...) mock_esp_log('E', tag, format, ##__VA_ARGS__)
#define ESP_LOGW(tag, format, ...) mock_esp_log('W', tag, format, ##__VA_ARGS__)
#define ESP_LOGI(tag, format, ...) mock_esp_log('I', tag, format, ##__VA_ARGS__)
#define ESP_LOGD(tag, format, ...) mock_esp_log('D', tag, format, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* MOCK_ESP_LOG_H */
