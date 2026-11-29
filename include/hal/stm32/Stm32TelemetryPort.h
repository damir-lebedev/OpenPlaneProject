#pragma once
#include <Arduino.h>
#include <new>

// ============================================================
// 119 · Провод телеметрии SmartPort / iBUS на STM32: TX выбранного UART в
// полудуплексе (как Stm32VtxPort), но без ожидания: ответ уходит из
// буфера по прерываниям, а приём включается в service(), когда последний
// байт точно ушёл, — такт полёта (1 мс) не стоит 2–3 мс на каждом опросе.
// Инверсия линии (SmartPort) — средствами UART: есть у H743, у F405 нет
// (STM32duino её молча пропускает) — там только неинвертированный S.Port
// (tlm_inverted = ON) или внешний инвертор.
// ============================================================

class Stm32TelemetryPort
{
public:
    Stm32TelemetryPort() = default;
    Stm32TelemetryPort(const Stm32TelemetryPort&) = delete;
    Stm32TelemetryPort& operator=(const Stm32TelemetryPort&) = delete;

    // pin — TX UART; −1 — провода нет. До open().
    void rebind(int16_t pin)
    {
        if (serial)
        {
            if (begun) serial->end();
            serial->~Uart();
            serial = nullptr;
        }
        begun = false;
        sending = false;
        if (pin >= 0) serial = new (storage) Uart(static_cast<pin_size_t>(pin));   // один пин — полудуплекс
    }

    void open(uint32_t baudRate, bool inverted)
    {
        if (!serial || begun) return;   // инверсию снять нельзя — открываем один раз
        if (inverted)
        {
            serial->setRxInvert();
            serial->setTxInvert();
        }
        baud = baudRate;
        serial->begin(baud, SERIAL_8N1);
        serial->enableHalfDuplexRx();
        begun = true;
    }

    // Ответ в буфер передачи; приём выключен, пока он не уйдёт.
    void send(const uint8_t* data, uint8_t length, uint32_t nowUs)
    {
        if (!begun || sending) return;
        serial->write(data, length);
        doneUs = nowUs + static_cast<uint32_t>(length) * 10u * 1000000u / baud + 200u;   // 8N1 + запас на последний байт
        sending = true;
    }

    void service(uint32_t nowUs)
    {
        if (!sending || static_cast<int32_t>(nowUs - doneUs) < 0) return;
        if (serial->availableForWrite() < SERIAL_TX_BUFFER_SIZE - 1) return;   // ещё в буфере
        serial->enableHalfDuplexRx();
        sending = false;
    }

    bool busy() const { return sending; }
    int read() { return begun && !sending ? serial->read() : -1; }
    bool isOpen() const { return begun; }
    bool isConnected() const { return serial != nullptr; }

private:
    alignas(Uart) uint8_t storage[sizeof(Uart)];
    Uart* serial = nullptr;
    bool begun = false;
    bool sending = false;
    uint32_t baud = 57600;
    uint32_t doneUs = 0;
};
