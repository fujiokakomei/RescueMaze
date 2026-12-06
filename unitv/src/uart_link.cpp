#include "uart_link.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

extern "C" {
#include <fpioa.h>
#include <uart.h>
}

namespace
{
constexpr uart_device_number_t kUart = UART_DEVICE_1;
}

void UartLink::begin(int rxPin, int txPin, uint32_t baud)
{
    fpioa_set_function(rxPin, FUNC_UART1_RX);
    fpioa_set_function(txPin, FUNC_UART1_TX);
    uart_init(kUart);
    uart_configure(kUart, baud, UART_BITWIDTH_8BIT, UART_STOP_1, UART_PARITY_NONE);
    uart_set_receive_trigger(kUart, UART_RECEIVE_FIFO_1);
    uart_irq_register(kUart, UART_RECEIVE, onReceive, this, 1);
}

int UartLink::onReceive(void *ctx)
{
    UartLink *self = static_cast<UartLink *>(ctx);
    char c;
    while (uart_receive_data(kUart, &c, 1) == 1)
    {
        const size_t next = (self->_rxHead + 1) % kRxBufferSize;
        if (next == self->_rxTail)
        {
            break; // バッファが一杯: 捨てる
        }
        self->_rx[self->_rxHead] = static_cast<uint8_t>(c);
        self->_rxHead = next;
    }
    return 0;
}

bool UartLink::readLine(char *out, size_t outLength)
{
    while (_rxTail != _rxHead)
    {
        const char c = static_cast<char>(_rx[_rxTail]);
        _rxTail = (_rxTail + 1) % kRxBufferSize;

        if (c != '\n')
        {
            if (_lineLength < kLineMax)
            {
                _line[_lineLength++] = c;
            }
            else
            {
                _lineOverflow = true;
            }
            continue;
        }

        const bool overflow = _lineOverflow;
        _line[_lineLength] = '\0';
        _lineLength = 0;
        _lineOverflow = false;
        if (overflow)
        {
            continue;
        }

        // 前後の空白（CRLF の CR を含む）を取り除く
        const char *start = _line;
        while (*start == ' ' || *start == '\t' || *start == '\r')
        {
            ++start;
        }
        size_t length = strlen(start);
        while (length > 0 && (start[length - 1] == ' ' || start[length - 1] == '\t' || start[length - 1] == '\r'))
        {
            --length;
        }
        if (length == 0)
        {
            continue;
        }
        if (length >= outLength)
        {
            length = outLength - 1;
        }
        memcpy(out, start, length);
        out[length] = '\0';
        return true;
    }
    return false;
}

void UartLink::sendLine(const char *text)
{
    uart_send_data(kUart, text, strlen(text));
    uart_send_data(kUart, "\n", 1);
}

void UartLink::status(const char *format, ...)
{
    char text[kLineMax];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text) - 3, format, args); // "S " と改行の分を空けて Teensy の1行 (128文字) に収める
    va_end(args);

    uart_send_data(kUart, "S ", 2);
    sendLine(text);
    printf("S %s\n", text);
}
