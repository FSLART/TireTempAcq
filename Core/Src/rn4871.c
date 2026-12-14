#include "rn4871.h"
#include "usart.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define TX_CHUNK_SIZE 20U
#define TX_INTERVAL_MS 30U
#define CONSOLE_TIMEOUT_MS 500U
#define CONSOLE_SILENCE_MS 30U
#define MATRIX_ROWS 12U
#define MATRIX_COLS 16U

typedef enum {
    RN4871_WAITING,
    RN4871_CMD_TIMEOUT,
    RN4871_NAME_ERROR,
    RN4871_DATA_MODE_ERROR,
    RN4871_READY,
} RN4871_Status;

volatile RN4871_Status rn4871_status;
volatile bool rn4871_stream_open;
volatile uint32_t rn4871_frames_sent;

static char tx_line[1536];
static volatile uint16_t tx_length;
static uint16_t tx_offset;
static uint32_t last_chunk;

static uint8_t rx_byte;
static char event[24];
static uint8_t event_length;
static bool receiving_event;

static bool console_command(const char *command, char *response, size_t capacity, uint32_t timeout)
{
    response[0] = '\0';
    if (HAL_UART_Transmit(&huart1, (const uint8_t *)command, (uint16_t)strlen(command), 50) != HAL_OK) {
        return false;
    }

    size_t used = 0;
    uint32_t started = HAL_GetTick();
    while (HAL_GetTick() - started < timeout && used + 1 < capacity) {
        uint8_t byte;
        if (HAL_UART_Receive(&huart1, &byte, 1, CONSOLE_SILENCE_MS) == HAL_OK) {
            response[used++] = (char)byte;
        } else if (used != 0) {
            break;
        }
    }
    response[used] = '\0';
    return used != 0;
}

static bool contains_word(const char *response, const char *word)
{
    size_t length = strlen(word);
    for (const char *match = response; (match = strstr(match, word)) != NULL; ++match) {
        if ((match == response || strchr(" \r\n\t", match[-1]) != NULL) &&
            strchr(" \r\n\t", match[length]) != NULL) {
            return true;
        }
    }
    return false;
}

static bool enter_console(char *reply, size_t capacity)
{
    // The optional RN4871 escape guard requires a second of UART silence.
    HAL_Delay(1050);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    return console_command("$$$", reply, capacity, 1300) &&
           (contains_word(reply, "CMD>") || contains_word(reply, "CMD"));
}

void RN4871_Init(void)
{
    static const char name[] = RN4871_NAME;
    static const char alphanumeric[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    char reply[96];
    if (sizeof(name) < 2 || sizeof(name) > 21 ||
        strspn(name, alphanumeric) != sizeof(name) - 1) {
        rn4871_status = RN4871_NAME_ERROR;
        return;
    }

    if (!enter_console(reply, sizeof(reply))) {
        rn4871_status = RN4871_CMD_TIMEOUT;
        return;
    }

    if (!console_command("GN\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS) ||
        contains_word(reply, "ERR")) {
        rn4871_status = RN4871_NAME_ERROR;
        (void)console_command("---\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS);
        return;
    }

    if (!contains_word(reply, name)) {
        if (!console_command("SN," RN4871_NAME "\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS) ||
            !contains_word(reply, "AOK")) {
            rn4871_status = RN4871_NAME_ERROR;
            (void)console_command("---\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS);
            return;
        }
        if (!console_command("R,1\r", reply, sizeof(reply), 1200) ||
            !(contains_word(reply, "Rebooting") || strstr(reply, "%REBOOT%") != NULL)) {
            rn4871_status = RN4871_DATA_MODE_ERROR;
            return;
        }
        if (!enter_console(reply, sizeof(reply))) {
            rn4871_status = RN4871_CMD_TIMEOUT;
            return;
        }
        if (!console_command("GN\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS) ||
            !contains_word(reply, name)) {
            rn4871_status = RN4871_NAME_ERROR;
            (void)console_command("---\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS);
            return;
        }
    }

    if (console_command("GK\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS)) {
        // GK returns peer address, address type and 1 for an active Transparent UART stream.
        const char *connection = strchr(reply, ',');
        rn4871_stream_open = connection != NULL && strlen(connection) >= 4 &&
            (connection[1] == '0' || connection[1] == '1') &&
            connection[2] == ',' && connection[3] == '1' &&
            strchr("\r\n", connection[4]) != NULL;
    }
    if (!console_command("---\r", reply, sizeof(reply), CONSOLE_TIMEOUT_MS) ||
        !contains_word(reply, "END")) {
        rn4871_status = RN4871_DATA_MODE_ERROR;
        return;
    }

    rn4871_status = RN4871_READY;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

static bool append_temperature(size_t *used, const char *separator, float celsius)
{
    size_t remaining = sizeof(tx_line) - *used;
    int count;
    if (celsius >= -999.9f && celsius <= 999.9f) {
        int tenths = (int)(celsius * 10.0f + (celsius < 0.0f ? -0.5f : 0.5f));
        count = snprintf(tx_line + *used, remaining, "%s%d", separator, tenths);
    } else {
        count = snprintf(tx_line + *used, remaining, "%snull", separator);
    }
    if (count < 0 || (size_t)count >= remaining) {
        return false;
    }
    *used += (size_t)count;
    return true;
}

void RN4871_Publish(uint32_t sequence, float ambient, float object, const float *pixels)
{
    if (rn4871_status != RN4871_READY || !rn4871_stream_open || tx_length != 0) {
        return;
    }

    int count = snprintf(tx_line, sizeof(tx_line),
        "{\"node\":\"" RN4871_NAME "\",\"seq\":%lu,\"sensor\":\"%s\",\"ambient_c10\":",
        (unsigned long)sequence, pixels != NULL ? "MLX90641" : "MLX90614");
    if (count < 0 || (size_t)count >= sizeof(tx_line)) {
        return;
    }
    size_t used = (size_t)count;
    if (!append_temperature(&used, "", ambient)) {
        return;
    }
    if (pixels != NULL) {
        for (unsigned row = 0; row < MATRIX_ROWS; ++row) {
            for (unsigned col = 0; col < MATRIX_COLS; ++col) {
                const char *separator = col != 0 ? "," : row != 0 ? "],[" : ",\"pixels_c10\":[[";
                if (!append_temperature(&used, separator, pixels[row * MATRIX_COLS + col])) {
                    return;
                }
            }
        }
    } else if (!append_temperature(&used, ",\"object_c10\":", object)) {
        return;
    }
    const char *end = pixels != NULL ? "]]}\n" : "}\n";
    size_t end_length = strlen(end);
    if (end_length > sizeof(tx_line) - used) {
        return;
    }
    memcpy(tx_line + used, end, end_length);
    tx_offset = 0;
    __DMB();
    tx_length = (uint16_t)(used + end_length);
}

void RN4871_Tick(void)
{
    if (tx_length == 0 || huart1.gState != HAL_UART_STATE_READY) {
        return;
    }
    if (!rn4871_stream_open || (tx_offset != 0 && huart1.hdmatx->ErrorCode != HAL_DMA_ERROR_NONE)) {
        tx_length = 0;
        return;
    }
    if (tx_offset == tx_length) {
        ++rn4871_frames_sent;
        tx_length = 0;
        return;
    }

    // The PCB has no RTS/CTS. Limit bursts to one default ATT payload.
    uint32_t now = HAL_GetTick();
    if (now - last_chunk >= TX_INTERVAL_MS) {
        uint16_t bytes = tx_length - tx_offset;
        if (bytes > TX_CHUNK_SIZE) {
            bytes = TX_CHUNK_SIZE;
        }
        if (HAL_UART_Transmit_DMA(&huart1, (const uint8_t *)(tx_line + tx_offset), bytes) == HAL_OK) {
            tx_offset += bytes;
            last_chunk = now;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1) {
        return;
    }
    if (rx_byte == '%') {
        if (receiving_event) {
            event[event_length] = '\0';
            if (strcmp(event, "STREAM_OPEN") == 0) {
                rn4871_stream_open = true;
            } else if (strncmp(event, "DISCONNECT", 10) == 0 ||
                       strcmp(event, "REBOOT") == 0 || strcmp(event, "STREAM_CLOSE") == 0) {
                rn4871_stream_open = false;
            }
        }
        receiving_event = !receiving_event;
        event_length = 0;
    } else if (receiving_event && event_length + 1U < sizeof(event)) {
        event[event_length++] = (char)rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1 && uart->RxState == HAL_UART_STATE_READY &&
        rn4871_status == RN4871_READY) {
        receiving_event = false;
        event_length = 0;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
