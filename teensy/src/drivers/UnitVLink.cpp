#include "UnitVLink.hpp"

#include "../Debug.hpp"

#include <limits.h>
#include <string.h>

namespace unitv
{

void UnitVLink::begin(uint32_t baud)
{
    _serial.begin(baud);
    _serial.addMemoryForRead(_extraRxBuffer, sizeof(_extraRxBuffer));
    _beginMs = millis();
}

void UnitVLink::poll()
{
    while (_serial.available())
    {
        const char c = static_cast<char>(_serial.read());
        if (c == '\n')
        {
            if (!_lineOverflow)
            {
                // CRLF にも対応
                while (_lineLength > 0 && (_line[_lineLength - 1] == '\r' || _line[_lineLength - 1] == ' '))
                {
                    --_lineLength;
                }
                _line[_lineLength] = '\0';
                if (_lineLength > 0)
                {
                    handleLine();
                }
            }
            else
            {
                DBG("CAM %s| (too long line dropped)", _name);
            }
            _lineLength = 0;
            _lineOverflow = false;
        }
        else if (_lineLength < kLineMax)
        {
            _line[_lineLength++] = c;
        }
        else
        {
            _lineOverflow = true;
        }
    }
    warnIfSilent();
}

void UnitVLink::handleLine()
{
    if (_line[0] == 'S' && _line[1] == ' ')
    {
        // 状態行
        _hasStatus = true;
        _lastStatusMs = millis();
        DBG("CAM %s| %s", _name, _line + 2);
        return;
    }

    // 通常の応答行
    if (_queueCount == kQueueSize)
    {
        DBG("CAM %s queue full, drop \"%s\"", _name, _queue[_queueHead]);
        _queueHead = (_queueHead + 1) % kQueueSize;
        --_queueCount;
    }
    const size_t tail = (_queueHead + _queueCount) % kQueueSize;
    memcpy(_queue[tail], _line, _lineLength + 1);
    ++_queueCount;
}

bool UnitVLink::hasLine()
{
    poll();
    return _queueCount > 0;
}

String UnitVLink::takeLine()
{
    poll();
    if (_queueCount == 0)
    {
        return String();
    }
    String line(_queue[_queueHead]);
    _queueHead = (_queueHead + 1) % kQueueSize;
    --_queueCount;
    return line;
}

void UnitVLink::clearLines()
{
    poll();
    while (_queueCount > 0)
    {
        DBG("CAM %s drop old \"%s\"", _name, _queue[_queueHead]);
        _queueHead = (_queueHead + 1) % kQueueSize;
        --_queueCount;
    }
}

void UnitVLink::send(const char* command)
{
    _serial.print(command);
    _serial.print('\n');
    DBG("CAM %s <- %s", _name, command);
}

unsigned long UnitVLink::lastStatusAgeMs() const
{
    return _hasStatus ? millis() - _lastStatusMs : ULONG_MAX;
}

void UnitVLink::warnIfSilent()
{
    const unsigned long now = millis();
    const unsigned long silentMs = _hasStatus ? now - _lastStatusMs : now - _beginMs;
    if (silentMs < kStatusTimeoutMs || now - _lastWarnMs < 1000)
    {
        return;
    }
    _lastWarnMs = now;
    if (_hasStatus)
    {
        DBG("WARN CAM %s no status for %lu ms (UnitVが止まった？)", _name, silentMs);
    }
    else
    {
        DBG("WARN CAM %s no status yet (UnitVの電源・起動・UART配線を確認)", _name);
    }
}

} // namespace unitv
