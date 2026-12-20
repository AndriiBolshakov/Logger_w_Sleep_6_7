#include <errno.h>
#include <ctype.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "config.h"
#include "driver/uart_wakeup.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "led_strip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdcard.h"

#include "bme280.h"
#include "encoder.h"
#include "i2c.h"
#include "oled.h"
#include "rtc.h"

#define SD_LOG_FILE SDCARD_MOUNT_POINT "/environment.csv"
#define CONSOLE_SLEEP_DELAY_US (5000000LL)
#define RECORD_DELAY_MINUTES 1
#define RECORD_DELAY_US \
    ((int64_t)RECORD_DELAY_MINUTES * 60LL * 1000000LL)
#define SENSOR_LOG_BUFFER_SIZE (4U * 1024U)
#define SENSOR_LOG_PARTITION_SIZE (1U * 1024U * 1024U)
#define SENSOR_LOG_PARTITION_LABEL "logdata"

static const char *TAG = "APP";

#define SENSOR_TASK_DONE_BIT  (1U << 0)
#define DISPLAY_TASK_DONE_BIT (1U << 1)
#define LOG_CONTROL_EVENT_BIT (1U << 2)

static i2c_master_dev_handle_t s_rtc;
static bool s_rtc_available;
static SemaphoreHandle_t s_i2c_mutex;
static portMUX_TYPE s_reading_lock = portMUX_INITIALIZER_UNLOCKED;
static char s_latest_reading[128];
static bool s_has_latest_reading;
static int64_t s_last_ram_record_us;
static bool s_has_ram_record;

static portMUX_TYPE s_console_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_last_console_activity_us = INT64_MIN / 2;
static led_strip_handle_t s_onboard_rgb_led;

#define ONBOARD_LED_AWAKE_BRIGHTNESS 32
#define ONBOARD_LED_DIM_BRIGHTNESS 2

typedef struct {
    int year;
    int month;
    int day;
    int hour;
    int minute;
    int second;
    bool valid;
} rtc_reading_t;

typedef struct {
    float temperature_c;
    float pressure_hpa;
    float humidity_percent;
    bool valid;
} bme280_reading_t;

typedef struct {
    rtc_reading_t rtc;
    bme280_reading_t bme280;
} sensor_reading_t;

typedef struct __attribute__((packed)) {
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    int16_t temperature_x100;
    int16_t humidity_x100;
    int32_t pressure_hpa_x100;
} binary_sensor_record_t;

_Alignas(4) static uint8_t s_sensor_log_buffer[SENSOR_LOG_BUFFER_SIZE];
static size_t s_sensor_log_buffer_used;
static bool s_sensor_log_stopped;
static bool s_sensor_log_full;
static bool s_sensor_log_recording_enabled = true;
static const esp_partition_t *s_sensor_log_partition;
static size_t s_sensor_log_partition_offset;
static QueueHandle_t s_flash_request_queue;
static QueueHandle_t s_flash_result_queue;
static SemaphoreHandle_t s_flash_transaction_mutex;

typedef struct {
    QueueHandle_t request_queue;
    QueueHandle_t result_queue;
    EventGroupHandle_t event_group;
    bool has_rtc;
    bool has_bme280;
} sensor_task_config_t;

typedef enum {
    FLASH_LOG_APPEND,
    FLASH_LOG_FLUSH,
    FLASH_LOG_ERASE,
    FLASH_LOG_SET_RECORDING,
    FLASH_LOG_GET_STATUS,
} flash_log_operation_t;

typedef struct {
    flash_log_operation_t operation;
    binary_sensor_record_t record;
    bool enabled;
} flash_log_request_t;

typedef struct {
    size_t buffer_used;
    size_t partition_used;
    size_t partition_size;
    bool recording_enabled;
    bool recording_stopped;
    bool partition_full;
    bool partition_available;
    esp_err_t result;
} flash_log_status_t;

typedef struct {
    esp_err_t result;
    flash_log_status_t status;
} flash_log_response_t;

typedef struct {
    QueueHandle_t request_queue;
    QueueHandle_t result_queue;
} flash_task_config_t;

_Static_assert(sizeof(binary_sensor_record_t) == 15,
               "Unexpected binary sensor record size");

typedef struct {
    QueueHandle_t queue;
    EventGroupHandle_t event_group;
} display_task_config_t;

typedef struct {
    QueueHandle_t sensor_request_queue;
    QueueHandle_t sensor_queue;
    QueueHandle_t display_queue;
    EventGroupHandle_t event_group;
    TaskHandle_t uart_task_handle;
    TaskHandle_t sensor_task_handle;
    TaskHandle_t display_task_handle;
} manager_task_config_t;

static bool binary_record_is_erased(const uint8_t *record)
{
    for (size_t i = 0; i < sizeof(binary_sensor_record_t); ++i) {
        if (record[i] != UINT8_MAX) {
            return false;
        }
    }

    return true;
}

static void initialize_sensor_log_partition(void)
{
    s_sensor_log_partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA,
        ESP_PARTITION_SUBTYPE_DATA_UNDEFINED,
        SENSOR_LOG_PARTITION_LABEL);
    if (s_sensor_log_partition == NULL) {
        s_sensor_log_stopped = true;
        ESP_LOGE(TAG, "Sensor log flash partition not found");
        return;
    }
    if (s_sensor_log_partition->size != SENSOR_LOG_PARTITION_SIZE) {
        s_sensor_log_stopped = true;
        ESP_LOGE(
            TAG,
            "Sensor log partition has unexpected size: %lu bytes",
            (unsigned long)s_sensor_log_partition->size);
        return;
    }

    const size_t total_records =
        s_sensor_log_partition->size / sizeof(binary_sensor_record_t);
    const size_t records_per_scan =
        sizeof(s_sensor_log_buffer) / sizeof(binary_sensor_record_t);

    for (size_t scanned_records = 0;
         scanned_records < total_records;) {
        size_t records_to_scan = total_records - scanned_records;
        if (records_to_scan > records_per_scan) {
            records_to_scan = records_per_scan;
        }

        const size_t bytes_to_scan =
            records_to_scan * sizeof(binary_sensor_record_t);
        const size_t scan_offset =
            scanned_records * sizeof(binary_sensor_record_t);
        esp_err_t err = esp_partition_read(
            s_sensor_log_partition,
            scan_offset,
            s_sensor_log_buffer,
            bytes_to_scan);
        if (err != ESP_OK) {
            s_sensor_log_stopped = true;
            ESP_LOGE(
                TAG,
                "Failed to scan sensor log partition: %s",
                esp_err_to_name(err));
            return;
        }

        for (size_t i = 0; i < records_to_scan; ++i) {
            const uint8_t *record =
                &s_sensor_log_buffer[i * sizeof(binary_sensor_record_t)];
            if (binary_record_is_erased(record)) {
                s_sensor_log_partition_offset =
                    scan_offset + i * sizeof(binary_sensor_record_t);
                return;
            }
        }

        scanned_records += records_to_scan;
    }

    s_sensor_log_partition_offset =
        total_records * sizeof(binary_sensor_record_t);
    s_sensor_log_stopped = true;
    s_sensor_log_full = true;
    ESP_LOGE(TAG, "Sensor log flash partition is full");
}

static esp_err_t flush_sensor_log_buffer(void)
{
    const size_t buffered_records =
        s_sensor_log_buffer_used / sizeof(binary_sensor_record_t);
    const size_t available_records =
        (s_sensor_log_partition->size - s_sensor_log_partition_offset) /
        sizeof(binary_sensor_record_t);
    size_t records_to_write = buffered_records;
    if (records_to_write > available_records) {
        records_to_write = available_records;
    }
    if (records_to_write == 0) {
        s_sensor_log_stopped = true;
        s_sensor_log_full = true;
        ESP_LOGE(TAG, "Sensor log flash partition is full");
        return ESP_ERR_NO_MEM;
    }

    const size_t bytes_to_write =
        records_to_write * sizeof(binary_sensor_record_t);
    esp_err_t err = esp_partition_write(
        s_sensor_log_partition,
        s_sensor_log_partition_offset,
        s_sensor_log_buffer,
        bytes_to_write);
    if (err != ESP_OK) {
        s_sensor_log_stopped = true;
        ESP_LOGE(
            TAG,
            "Failed to write sensor log partition: %s",
            esp_err_to_name(err));
        return err;
    }

    s_sensor_log_partition_offset += bytes_to_write;
    const size_t remaining_bytes = s_sensor_log_buffer_used - bytes_to_write;
    if (remaining_bytes > 0) {
        memmove(
            s_sensor_log_buffer,
            &s_sensor_log_buffer[bytes_to_write],
            remaining_bytes);
    }
    s_sensor_log_buffer_used = remaining_bytes;

    if (remaining_bytes > 0 ||
        s_sensor_log_partition->size - s_sensor_log_partition_offset <
            sizeof(binary_sensor_record_t)) {
        s_sensor_log_stopped = true;
        s_sensor_log_full = true;
        ESP_LOGE(TAG, "Sensor log flash partition is full");
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

static bool flash_log_submit(
    const flash_log_request_t *request,
    flash_log_response_t *response)
{
    if (xSemaphoreTake(s_flash_transaction_mutex, portMAX_DELAY) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to acquire flash transaction mutex");
        return false;
    }

    bool submitted = xQueueSend(
                         s_flash_request_queue,
                         request,
                         portMAX_DELAY) == pdPASS &&
                     xQueueReceive(
                         s_flash_result_queue,
                         response,
                         portMAX_DELAY) == pdTRUE;

    if (xSemaphoreGive(s_flash_transaction_mutex) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to release flash transaction mutex");
    }
    return submitted;
}

static esp_err_t append_binary_sensor_record(
    const rtc_reading_t *rtc,
    const bme280_reading_t *bme280)
{
    binary_sensor_record_t record = {0};

    if (rtc->valid) {
        record.year = (uint16_t)rtc->year;
        record.month = (uint8_t)rtc->month;
        record.day = (uint8_t)rtc->day;
        record.hour = (uint8_t)rtc->hour;
        record.minute = (uint8_t)rtc->minute;
        record.second = (uint8_t)rtc->second;
    }
    if (bme280->valid) {
        long temperature_x100 = lroundf(bme280->temperature_c * 100.0f);
        long humidity_x100 = lroundf(bme280->humidity_percent * 100.0f);
        long long pressure_hpa_x100 =
            llroundf(bme280->pressure_hpa * 100.0f);

        if (temperature_x100 < INT16_MIN) {
            temperature_x100 = INT16_MIN;
        } else if (temperature_x100 > INT16_MAX) {
            temperature_x100 = INT16_MAX;
        }
        if (humidity_x100 < INT16_MIN) {
            humidity_x100 = INT16_MIN;
        } else if (humidity_x100 > INT16_MAX) {
            humidity_x100 = INT16_MAX;
        }
        if (pressure_hpa_x100 < INT32_MIN) {
            pressure_hpa_x100 = INT32_MIN;
        } else if (pressure_hpa_x100 > INT32_MAX) {
            pressure_hpa_x100 = INT32_MAX;
        }

        record.temperature_x100 = (int16_t)temperature_x100;
        record.humidity_x100 = (int16_t)humidity_x100;
        record.pressure_hpa_x100 = (int32_t)pressure_hpa_x100;
    }

    flash_log_request_t request = {
        .operation = FLASH_LOG_APPEND,
        .record = record,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return ESP_FAIL;
    }
    return response.result;
}

static esp_err_t flush_sensor_log_buffer_now(void)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_FLUSH,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return ESP_FAIL;
    }
    return response.result;
}

static esp_err_t erase_sensor_log_partition(void)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_ERASE,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return ESP_FAIL;
    }
    return response.result;
}

static void stop_sensor_logging_tasks(const manager_task_config_t *config)
{
    if (config->sensor_task_handle != NULL) {
        vTaskSuspend(config->sensor_task_handle);
    }
    if (config->display_task_handle != NULL) {
        vTaskSuspend(config->display_task_handle);
    }
    vTaskDelete(NULL);
}

static void record_console_activity(void)
{
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_console_lock);
    s_last_console_activity_us = now_us;
    portEXIT_CRITICAL(&s_console_lock);
}

static esp_err_t initialize_onboard_led(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = ONBOARD_RGB_LED_GPIO,
        .max_leds = ONBOARD_RGB_LED_COUNT,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false,
        },
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags = {
            .with_dma = false,
        },
    };

    return led_strip_new_rmt_device(
        &strip_config,
        &rmt_config,
        &s_onboard_rgb_led);
}

static void set_onboard_led(uint8_t brightness)
{
    if (s_onboard_rgb_led == NULL) {
        return;
    }
    led_strip_set_pixel(s_onboard_rgb_led, 0, brightness, 0, 0);
    led_strip_refresh(s_onboard_rgb_led);
}

static bool record_delay_elapsed(void)
{
    int64_t now_us = esp_timer_get_time();
    if (!s_has_ram_record) {
        s_has_ram_record = true;
        s_last_ram_record_us = now_us;
        return true;
    }

    if (now_us - s_last_ram_record_us >= RECORD_DELAY_US) {
        s_last_ram_record_us = now_us;
        return true;
    }
    return false;
}

static int64_t get_remaining_sleep_delay_us(void)
{
    int64_t last_activity_us;
    portENTER_CRITICAL(&s_console_lock);
    last_activity_us = s_last_console_activity_us;
    portEXIT_CRITICAL(&s_console_lock);

    int64_t elapsed_us = esp_timer_get_time() - last_activity_us;
    if (elapsed_us < CONSOLE_SLEEP_DELAY_US) {
        return CONSOLE_SLEEP_DELAY_US - elapsed_us;
    }
    return 0;
}

static bool i2c_mutex_take(void)
{
    if (xSemaphoreTake(s_i2c_mutex, portMAX_DELAY) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to acquire I2C mutex");
        return false;
    }

    return true;
}

static void i2c_mutex_give(void)
{
    if (xSemaphoreGive(s_i2c_mutex) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to release I2C mutex");
    }
}

static esp_err_t set_sensor_log_recording(bool enabled)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_SET_RECORDING,
        .enabled = enabled,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return ESP_FAIL;
    }
    return response.result;
}

static bool sensor_log_is_stopped(void)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_GET_STATUS,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return true;
    }
    return response.status.recording_stopped;
}

static bool sensor_log_is_full(void)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_GET_STATUS,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        return false;
    }
    return response.status.partition_full;
}

static void print_sensor_log_status(void)
{
    const flash_log_request_t request = {
        .operation = FLASH_LOG_GET_STATUS,
    };
    flash_log_response_t response;
    if (!flash_log_submit(&request, &response)) {
        printf("Sensor log status unavailable.\n");
        return;
    }

    const flash_log_status_t status = response.status;

    const char *recording_status = status.recording_stopped
                                      ? "stopped"
                                      : (status.recording_enabled ? "on" : "off");
    printf("Recording: %s\n", recording_status);
    printf(
        "RAM buffer: %u/%u bytes (%u%%)\n",
        (unsigned)status.buffer_used,
        (unsigned)SENSOR_LOG_BUFFER_SIZE,
        (unsigned)((status.buffer_used * 100U) / SENSOR_LOG_BUFFER_SIZE));
    if (status.partition_available) {
        printf(
            "Flash partition: %u/%u bytes (%u%%)\n",
            (unsigned)status.partition_used,
            (unsigned)status.partition_size,
            (unsigned)((status.partition_used * 100U) / status.partition_size));
    } else {
        printf("Flash partition: unavailable\n");
    }
}

static void handle_console_command(
    char *input,
    EventGroupHandle_t event_group)
{
    size_t length = strlen(input);
    while (length > 0 &&
           (input[length - 1] == ' ' || input[length - 1] == '\t')) {
        input[--length] = '\0';
    }

    while (*input == ' ' || *input == '\t') {
        input++;
    }

    if (strcmp(input, "status") == 0) {
        char reading[sizeof(s_latest_reading)];
        bool has_reading;

        portENTER_CRITICAL(&s_reading_lock);
        has_reading = s_has_latest_reading;
        if (has_reading) {
            memcpy(reading, s_latest_reading, sizeof(reading));
        }
        portEXIT_CRITICAL(&s_reading_lock);

        if (has_reading) {
            printf("Latest reading: %s", reading);
            size_t rlen = strlen(reading);
            if (rlen == 0 || reading[rlen - 1] != '\n') {
                putchar('\n');
            }
        } else {
            printf("No readings available yet.\n");
        }
        print_sensor_log_status();
        fflush(stdout);
    } else if (strcmp(input, "log on") == 0) {
        if (set_sensor_log_recording(true) == ESP_OK) {
            printf("Sensor logging enabled.\n");
        } else {
            printf("Cannot enable logging: flash storage is stopped or full.\n");
        }
        xEventGroupSetBits(event_group, LOG_CONTROL_EVENT_BIT);
        fflush(stdout);
    } else if (strcmp(input, "log off") == 0) {
        if (set_sensor_log_recording(false) == ESP_OK) {
            printf("Sensor logging paused.\n");
        } else {
            printf("Failed to pause sensor logging.\n");
        }
        xEventGroupSetBits(event_group, LOG_CONTROL_EVENT_BIT);
        fflush(stdout);
    } else if (strcmp(input, "flush") == 0) {
        esp_err_t err = flush_sensor_log_buffer_now();
        if (err == ESP_OK) {
            printf("Flush complete.\n");
        } else {
            printf("RAM buffer flush failed: %s\n", esp_err_to_name(err));
        }
        print_sensor_log_status();
        xEventGroupSetBits(event_group, LOG_CONTROL_EVENT_BIT);
        fflush(stdout);
    } else if (strcmp(input, "erase") == 0) {
        esp_err_t err = erase_sensor_log_partition();
        if (err == ESP_OK) {
            printf("Sensor log partition erased.\n");
        } else {
            printf("Sensor log partition erase failed: %s\n",
                   esp_err_to_name(err));
        }
        print_sensor_log_status();
        xEventGroupSetBits(event_group, LOG_CONTROL_EVENT_BIT);
        fflush(stdout);
    } else if (strncmp(input, "settime", 7) == 0 &&
               (input[7] == '\0' || input[7] == ' ' || input[7] == '\t')) {
        const char *time_text = input + 7;
        while (*time_text == ' ' || *time_text == '\t') {
            time_text++;
        }

        bool valid_format =
            strlen(time_text) == 8 &&
            isdigit((unsigned char)time_text[0]) &&
            isdigit((unsigned char)time_text[1]) &&
            time_text[2] == ':' &&
            isdigit((unsigned char)time_text[3]) &&
            isdigit((unsigned char)time_text[4]) &&
            time_text[5] == ':' &&
            isdigit((unsigned char)time_text[6]) &&
            isdigit((unsigned char)time_text[7]);

        if (!valid_format) {
            printf("Invalid time. Use settime hh:mm:ss\n");
            fflush(stdout);
        } else {
            int hour = (time_text[0] - '0') * 10 + time_text[1] - '0';
            int minute = (time_text[3] - '0') * 10 + time_text[4] - '0';
            int second = (time_text[6] - '0') * 10 + time_text[7] - '0';

            if (hour > 23 || minute > 59 || second > 59) {
                printf("Invalid time. Use settime hh:mm:ss\n");
                fflush(stdout);
            } else if (!s_rtc_available) {
                printf("RTC is unavailable.\n");
                fflush(stdout);
            } else if (!i2c_mutex_take()) {
                printf("Cannot access RTC.\n");
                fflush(stdout);
            } else {
                int year;
                int month;
                int day;
                int current_hour;
                int current_minute;
                int current_second;
                esp_err_t err = rtc_get_datetime(
                    &year,
                    &month,
                    &day,
                    &current_hour,
                    &current_minute,
                    &current_second,
                    s_rtc);

                if (err == ESP_OK) {
                    err = rtc_set_datetime(
                        year,
                        month,
                        day,
                        hour,
                        minute,
                        second,
                        s_rtc);
                }

                i2c_mutex_give();

                if (err == ESP_OK) {
                    printf("RTC time set to %02d:%02d:%02d.\n",
                           hour,
                           minute,
                           second);
                } else {
                    printf("Failed to set RTC time: %s\n",
                           esp_err_to_name(err));
                }
                fflush(stdout);
            }
        }
    } else if (*input != '\0') {
        printf(
            "Unknown command. Available commands: status, log on, log off, flush, erase, settime hh:mm:ss\n");
        fflush(stdout);
    }
}

// UART Task — прийом команд
static void uart_task(void *arg)
{
    EventGroupHandle_t event_group = arg;

    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }

    char command[64];
    size_t command_length = 0;
    bool command_too_long = false;

    while (true) {
        char character;
        ssize_t bytes_read = read(STDIN_FILENO, &character, sizeof(character));
        if (bytes_read == 1) {
            record_console_activity();
            if (character == '\r' || character == '\n') {
                if (command_too_long) {
                    printf("\nCommand too long.\n");
                    fflush(stdout);
                } else {
                    putchar('\n');
                    command[command_length] = '\0';
                    handle_console_command(command, event_group);
                }
                command_length = 0;
                command_too_long = false;
            } else if (!command_too_long) {
                if (command_length < sizeof(command) - 1) {
                    command[command_length++] = character;
                    putchar(character);
                    fflush(stdout);
                } else {
                    command_too_long = true;
                }
            }
        } else if (bytes_read < 0 && errno != EWOULDBLOCK && errno != EINTR) {
            ESP_LOGE(TAG, "Console read failed: errno=%d", errno);
            vTaskDelay(pdMS_TO_TICKS(20));
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

// Sensor Task — зчитування BME280 і DS1306
static void sensor_task(void *arg)
{
    const sensor_task_config_t *config = arg;
    uint8_t request;

    while (xQueueReceive(
               config->request_queue,
               &request,
               portMAX_DELAY) == pdTRUE) {
        (void)request;
        sensor_reading_t reading = {0};
        if (i2c_mutex_take()) {
            if (config->has_rtc) {
                esp_err_t err = rtc_get_datetime(
                    &reading.rtc.year,
                    &reading.rtc.month,
                    &reading.rtc.day,
                    &reading.rtc.hour,
                    &reading.rtc.minute,
                    &reading.rtc.second,
                    s_rtc);
                if (err == ESP_OK) {
                    reading.rtc.valid = true;
                } else {
                    ESP_LOGE(TAG, "RTC read failed: %s", esp_err_to_name(err));
                }
            }

            if (config->has_bme280) {
                float pressure_pa;
                esp_err_t err = bme280_read(
                    &reading.bme280.temperature_c,
                    &pressure_pa,
                    &reading.bme280.humidity_percent);
                if (err == ESP_OK) {
                    reading.bme280.pressure_hpa = pressure_pa / 100.0f;
                    reading.bme280.valid = true;
                } else {
                    ESP_LOGE(TAG, "BME280 read failed: %s", esp_err_to_name(err));
                }
            }

            i2c_mutex_give();
        }

        if (xQueueOverwrite(config->result_queue, &reading) != pdPASS) {
            ESP_LOGE(TAG, "Failed to queue sensor reading");
        }
        xEventGroupSetBits(config->event_group, SENSOR_TASK_DONE_BIT);
    }

    ESP_LOGE(TAG, "Sensor task request queue receive failed");
    vTaskDelete(NULL);
}
//Flash Writer Task — запис у flash
static void flash_writer_task(void *arg)
{
    const flash_task_config_t *config = arg;
    flash_log_request_t request;

    while (xQueueReceive(
               config->request_queue,
               &request,
               portMAX_DELAY) == pdTRUE) {
        flash_log_response_t response = {
            .result = ESP_OK,
        };

        if (request.operation == FLASH_LOG_APPEND) {
            if (s_sensor_log_stopped) {
                response.result = ESP_ERR_NO_MEM;
            } else if (s_sensor_log_recording_enabled) {
                if (sizeof(request.record) >
                    sizeof(s_sensor_log_buffer) - s_sensor_log_buffer_used) {
                    response.result = flush_sensor_log_buffer();
                }
                if (response.result == ESP_OK) {
                    memcpy(
                        &s_sensor_log_buffer[s_sensor_log_buffer_used],
                        &request.record,
                        sizeof(request.record));
                    s_sensor_log_buffer_used += sizeof(request.record);
                }
            }
        } else if (request.operation == FLASH_LOG_FLUSH) {
            if (s_sensor_log_stopped) {
                response.result = ESP_ERR_NO_MEM;
            } else if (s_sensor_log_buffer_used > 0) {
                response.result = flush_sensor_log_buffer();
            }
        } else if (request.operation == FLASH_LOG_ERASE) {
            if (s_sensor_log_partition == NULL) {
                response.result = ESP_ERR_NOT_FOUND;
            } else {
                response.result = esp_partition_erase_range(
                    s_sensor_log_partition,
                    0,
                    s_sensor_log_partition->size);
                if (response.result == ESP_OK) {
                    s_sensor_log_buffer_used = 0;
                    s_sensor_log_partition_offset = 0;
                    s_sensor_log_stopped = false;
                    s_sensor_log_full = false;
                }
            }
        } else if (request.operation == FLASH_LOG_SET_RECORDING) {
            if (request.enabled && s_sensor_log_stopped) {
                response.result = ESP_ERR_NO_MEM;
            } else {
                s_sensor_log_recording_enabled = request.enabled;
            }
        } else if (request.operation != FLASH_LOG_GET_STATUS) {
            response.result = ESP_ERR_INVALID_ARG;
        }

        response.status = (flash_log_status_t){
            .buffer_used = s_sensor_log_buffer_used,
            .partition_used = s_sensor_log_partition_offset,
            .partition_size = s_sensor_log_partition != NULL
                                  ? s_sensor_log_partition->size
                                  : 0,
            .recording_enabled = s_sensor_log_recording_enabled,
            .recording_stopped = s_sensor_log_stopped,
            .partition_full = s_sensor_log_full,
            .partition_available =
                s_sensor_log_partition != NULL &&
                s_sensor_log_partition->size > 0,
        };

        if (xQueueOverwrite(
                config->result_queue,
                &response) != pdPASS) {
            ESP_LOGE(TAG, "Failed to return flash log result");
        }
    }

    ESP_LOGE(TAG, "Flash log task request queue receive failed");
    vTaskDelete(NULL);
}

// Display Task — оновлення екрану
static void display_task(void *arg)
{
    const display_task_config_t *config = arg;
    oled_datetime_t display_data;

    while (xQueueReceive(
               config->queue,
               &display_data,
               portMAX_DELAY) == pdTRUE) {
        if (i2c_mutex_take()) {
            oled_show_datetime(display_data);
            i2c_mutex_give();
        }
        xEventGroupSetBits(config->event_group, DISPLAY_TASK_DONE_BIT);
    }

    ESP_LOGE(TAG, "Display task queue receive failed");
    vTaskDelete(NULL);
}

static void sleep_between_cycles(const manager_task_config_t *config)
{
    int64_t remaining_delay_us = get_remaining_sleep_delay_us();
    if (remaining_delay_us > 0) {
        TickType_t delay_ticks = pdMS_TO_TICKS((remaining_delay_us + 999LL) / 1000LL);
        if (delay_ticks == 0) {
            delay_ticks = 1;
        }
        xEventGroupWaitBits(
            config->event_group,
            LOG_CONTROL_EVENT_BIT,
            pdTRUE,
            pdFALSE,
            delay_ticks);
        return;
    }

    esp_err_t err = esp_sleep_enable_timer_wakeup(1000000ULL);
    if (err == ESP_OK) {
        set_onboard_led(ONBOARD_LED_DIM_BRIGHTNESS);
        err = esp_light_sleep_start();
        set_onboard_led(ONBOARD_LED_AWAKE_BRIGHTNESS);
        esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
        if (wakeup_cause == ESP_SLEEP_WAKEUP_UART) {
            record_console_activity();
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Light sleep failed: %s", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Manager Task — логіка системи та sleep
static void manager_task(void *arg)
{
    const manager_task_config_t *config = arg;

    while (true) {
        if (sensor_log_is_stopped()) {
            if (sensor_log_is_full() && config->display_queue != NULL) {
                const oled_datetime_t flash_full_data = {
                    .flash_full = true,
                };
                if (xQueueSend(
                        config->display_queue,
                        &flash_full_data,
                        portMAX_DELAY) == pdTRUE) {
                    xEventGroupWaitBits(
                        config->event_group,
                        DISPLAY_TASK_DONE_BIT,
                        pdTRUE,
                        pdTRUE,
                        portMAX_DELAY);
                }
            }
            stop_sensor_logging_tasks(config);
            return;
        }

        xEventGroupClearBits(
            config->event_group,
            SENSOR_TASK_DONE_BIT | DISPLAY_TASK_DONE_BIT);

        if (config->sensor_request_queue != NULL) {
            const uint8_t request = 1;
            if (xQueueSend(
                    config->sensor_request_queue,
                    &request,
                    portMAX_DELAY) == pdTRUE) {
                xEventGroupWaitBits(
                    config->event_group,
                    SENSOR_TASK_DONE_BIT,
                    pdTRUE,
                    pdTRUE,
                    portMAX_DELAY);
            } else {
                ESP_LOGE(TAG, "Failed to request sensor reading");
            }
        }

        sensor_reading_t sensor_reading = {0};
        if (config->sensor_queue != NULL &&
            xQueueReceive(config->sensor_queue, &sensor_reading, 0) != pdTRUE) {
            ESP_LOGE(TAG, "Sensor task completed without a reading");
        }
        bme280_reading_t bme280_reading = sensor_reading.bme280;
        float temperature_c = bme280_reading.temperature_c;
        float pressure_hpa = bme280_reading.pressure_hpa;
        float humidity_percent = bme280_reading.humidity_percent;
        bool has_bme280_reading = bme280_reading.valid;

        rtc_reading_t rtc_reading = sensor_reading.rtc;
        int year = rtc_reading.year;
        int month = rtc_reading.month;
        int day = rtc_reading.day;
        int hour = rtc_reading.hour;
        int minute = rtc_reading.minute;
        int second = rtc_reading.second;
        bool has_datetime = rtc_reading.valid;

        int64_t elapsed_seconds = esp_timer_get_time() / 1000000;

        if (config->display_queue != NULL && has_datetime) {
            const oled_datetime_t display_data = {
                .hour = hour,
                .minute = minute,
                .second = second,
                .show_colons = true,
                .flash_full = false,
                .temperature_c = temperature_c,
                .pressure_hpa = pressure_hpa,
                .humidity_percent = humidity_percent,
                .has_bme280_reading = has_bme280_reading,
            };
            if (xQueueSend(
                    config->display_queue,
                    &display_data,
                    portMAX_DELAY) == pdTRUE) {
                xEventGroupWaitBits(
                    config->event_group,
                    DISPLAY_TASK_DONE_BIT,
                    pdTRUE,
                    pdTRUE,
                    portMAX_DELAY);
            } else {
                ESP_LOGE(TAG, "Failed to queue display update");
            }
        }

        char timestamp[32];
        if (has_datetime) {
            snprintf(
                timestamp,
                sizeof(timestamp),
                "%04d-%02d-%02d %02d:%02d:%02d",
                year,
                month,
                day,
                hour,
                minute,
                second);
        } else {
            snprintf(
                timestamp,
                sizeof(timestamp),
                "uptime=%llds",
                (long long)elapsed_seconds);
        }

        char temperature[16] = "n/a";
        char pressure[16] = "n/a";
        char humidity[16] = "n/a";
        if (has_bme280_reading) {
            snprintf(temperature, sizeof(temperature), "%.2f", temperature_c);
            snprintf(pressure, sizeof(pressure), "%.2f", pressure_hpa);
            snprintf(humidity, sizeof(humidity), "%.2f", humidity_percent);
        }

        char record[128];
        int record_length = snprintf(
            record,
            sizeof(record),
            "%s,%s,%s,%s\n",
            timestamp,
            temperature,
            pressure,
            humidity);
        if (record_length < 0 || (size_t)record_length >= sizeof(record)) {
            ESP_LOGE(TAG, "Failed to format environment record");
        } else {
            portENTER_CRITICAL(&s_reading_lock);
            memcpy(s_latest_reading, record, (size_t)record_length + 1);
            s_has_latest_reading = true;
            portEXIT_CRITICAL(&s_reading_lock);
        }

        if (record_delay_elapsed()) {
            if (append_binary_sensor_record(
                    &rtc_reading,
                    &bme280_reading) != ESP_OK) {
                stop_sensor_logging_tasks(config);
                return;
            }
        }

        sleep_between_cycles(config);
    }
}

static bool rtc_attach(void)
{
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADDR_RTC,
        .scl_speed_hz = I2C_HZ,
    };

    esp_err_t err = i2c_master_bus_add_device(
        i2c_bus_get_handle(),
        &config,
        &s_rtc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RTC attach failed: %s", esp_err_to_name(err));
        return false;
    }

    rtc_clear_clock_halt(s_rtc);
    return true;
}

void app_main(void)
{
    initialize_sensor_log_partition();

    esp_err_t led_err = initialize_onboard_led();
    if (led_err == ESP_OK) {
        set_onboard_led(ONBOARD_LED_AWAKE_BRIGHTNESS);
    } else {
        ESP_LOGE(TAG, "Onboard RGB LED initialization failed: %s",
                 esp_err_to_name(led_err));
    }

    uart_wakeup_cfg_t uart_wakeup_config = {
        .wakeup_mode = UART_WK_MODE_ACTIVE_THRESH,
        .rx_edge_threshold = 3,
    };

    ESP_ERROR_CHECK(uart_wakeup_setup(
        UART_NUM_0,
        &uart_wakeup_config));

    ESP_ERROR_CHECK(esp_sleep_enable_uart_wakeup(UART_NUM_0));

    s_i2c_mutex = xSemaphoreCreateMutex();
    if (s_i2c_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create I2C mutex");
        return;
    }

    EventGroupHandle_t event_group = xEventGroupCreate();
    if (event_group == NULL) {
        ESP_LOGE(TAG, "Failed to create task event group");
        return;
    }

    i2c_init();
    if (!i2c_mutex_take()) {
        return;
    }

    bool has_rtc = device_found(ADDR_RTC);
    if (has_rtc) {
        has_rtc = rtc_attach();
    }
    s_rtc_available = has_rtc;
    ESP_LOGI(TAG, "DS1307: %s", has_rtc ? "initialized" : "not available");

    uint8_t oled_address = ADDR_OLED;
    bool has_oled = device_found(ADDR_OLED);
    if (!has_oled) {
        oled_address = ADDR_OLED_ALT;
        has_oled = device_found(ADDR_OLED_ALT);
    }
    if (has_oled) {
        oled_init(oled_address);
    }
    ESP_LOGI(TAG, "OLED: %s", has_oled ? "initialized" : "not available");

    uint8_t bme280_address = ADDR_BME280;
    bool has_bme280 = device_found(ADDR_BME280);
    if (!has_bme280) {
        bme280_address = ADDR_BME280_ALT;
        has_bme280 = device_found(ADDR_BME280_ALT);
    }
    if (has_bme280) {
        esp_err_t err = bme280_init(i2c_bus_get_handle(), bme280_address);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "BME280 initialization failed: %s",
                     esp_err_to_name(err));
            has_bme280 = false;
        }
    }
    ESP_LOGI(TAG, "BME280: %s", has_bme280 ? "initialized" : "not available");
    i2c_mutex_give();

    s_flash_transaction_mutex = xSemaphoreCreateMutex();
    if (s_flash_transaction_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create flash transaction mutex");
        return;
    }

    s_flash_request_queue = xQueueCreate(4, sizeof(flash_log_request_t));
    s_flash_result_queue = xQueueCreate(1, sizeof(flash_log_response_t));
    if (s_flash_request_queue == NULL || s_flash_result_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create flash log queues");
        return;
    }

    static flash_task_config_t flash_task_config;
    flash_task_config.request_queue = s_flash_request_queue;
    flash_task_config.result_queue = s_flash_result_queue;
    if (xTaskCreate(
            flash_writer_task,
            "flash_writer",
            4096,
            &flash_task_config,
            2,
            NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create flash log task");
        vQueueDelete(s_flash_request_queue);
        vQueueDelete(s_flash_result_queue);
        s_flash_request_queue = NULL;
        s_flash_result_queue = NULL;
        return;
    }

    TaskHandle_t uart_task_handle = NULL;
    BaseType_t uart_task_result = xTaskCreate(
        uart_task,
        "console",
        4096,
        event_group,
        1,
        &uart_task_handle);
    if (uart_task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create console task");
    }

    static sensor_task_config_t sensor_task_config;
    QueueHandle_t sensor_request_queue = NULL;
    QueueHandle_t sensor_queue = NULL;
    TaskHandle_t sensor_task_handle = NULL;
    if (has_rtc || has_bme280) {
        sensor_request_queue = xQueueCreate(1, sizeof(uint8_t));
        sensor_queue = xQueueCreate(1, sizeof(sensor_reading_t));
        if (sensor_request_queue == NULL || sensor_queue == NULL) {
            ESP_LOGE(TAG, "Failed to create sensor queues");
            if (sensor_request_queue != NULL) {
                vQueueDelete(sensor_request_queue);
                sensor_request_queue = NULL;
            }
            if (sensor_queue != NULL) {
                vQueueDelete(sensor_queue);
                sensor_queue = NULL;
            }
        } else {
            sensor_task_config.request_queue = sensor_request_queue;
            sensor_task_config.result_queue = sensor_queue;
            sensor_task_config.event_group = event_group;
            sensor_task_config.has_rtc = has_rtc;
            sensor_task_config.has_bme280 = has_bme280;
            if (xTaskCreate(
                    sensor_task,
                    "sensors",
                    4096,
                    &sensor_task_config,
                    2,
                    &sensor_task_handle) != pdPASS) {
                ESP_LOGE(TAG, "Failed to create sensor task");
                vQueueDelete(sensor_queue);
                sensor_queue = NULL;
                vQueueDelete(sensor_request_queue);
                sensor_request_queue = NULL;
            }
        }
    }

    QueueHandle_t display_queue = NULL;
    TaskHandle_t display_task_handle = NULL;
    static display_task_config_t display_task_config;
    if (has_oled) {
        display_queue = xQueueCreate(1, sizeof(oled_datetime_t));
        if (display_queue == NULL) {
            ESP_LOGE(TAG, "Failed to create display queue");
        } else {
            display_task_config.queue = display_queue;
            display_task_config.event_group = event_group;
            if (xTaskCreate(
                    display_task,
                    "display",
                    4096,
                    &display_task_config,
                    2,
                    &display_task_handle) != pdPASS) {
                ESP_LOGE(TAG, "Failed to create display task");
                vQueueDelete(display_queue);
                display_queue = NULL;
            }
        }
    }

    static manager_task_config_t manager_task_config;
    manager_task_config.sensor_request_queue = sensor_request_queue;
    manager_task_config.sensor_queue = sensor_queue;
    manager_task_config.display_queue = display_queue;
    manager_task_config.event_group = event_group;
    manager_task_config.uart_task_handle = uart_task_handle;
    manager_task_config.sensor_task_handle = sensor_task_handle;
    manager_task_config.display_task_handle = display_task_handle;
    if (xTaskCreate(
            manager_task,
            "manager",
            4096,
            &manager_task_config,
            1,
            NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create manager task");
    }
}
