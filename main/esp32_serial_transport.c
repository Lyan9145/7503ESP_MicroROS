#include "esp32_serial_transport.h"

#include "driver/uart.h"

#define UART_PORT UART_NUM_0
#define UART_BAUDRATE 921600
#define UART_BUFFER_SIZE 512
// TX环形缓冲区，100 Hz发布时写串口不阻塞micro-ROS任务
// TX ring buffer so 100 Hz publishing does not block the micro-ROS task on the UART
#define UART_TX_BUFFER_SIZE 4096

bool esp32_serial_open(struct uxrCustomTransport *transport)
{
    (void)transport;
    const uart_config_t uart_config = {
        .baud_rate = UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    if (uart_param_config(UART_PORT, &uart_config) != ESP_OK) {
        return false;
    }
    if (uart_set_pin(UART_PORT,
                     CONFIG_MICROROS_UART_TXD,
                     CONFIG_MICROROS_UART_RXD,
                     CONFIG_MICROROS_UART_RTS,
                     CONFIG_MICROROS_UART_CTS) != ESP_OK) {
        return false;
    }
    return uart_driver_install(UART_PORT, UART_BUFFER_SIZE * 2, UART_TX_BUFFER_SIZE, 0, NULL, 0) == ESP_OK;
}

bool esp32_serial_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    return uart_driver_delete(UART_PORT) == ESP_OK;
}

size_t esp32_serial_write(struct uxrCustomTransport *transport,
                          const uint8_t *buf,
                          size_t len,
                          uint8_t *err)
{
    (void)transport;
    (void)err;
    return (size_t)uart_write_bytes(UART_PORT, buf, len);
}

size_t esp32_serial_read(struct uxrCustomTransport *transport,
                         uint8_t *buf,
                         size_t len,
                         int timeout,
                         uint8_t *err)
{
    (void)transport;
    (void)err;
    return (size_t)uart_read_bytes(UART_PORT, buf, len, timeout / portTICK_PERIOD_MS);
}
