#pragma once
#include <Arduino.h>
#include <new>

#include "hal/IUartPort.h"
#include "rc/RxLine.h"

// ============================================================
// Реализация IUartPort для STM32 (STM32duino 3.x) — обёртка над
// HardwareSerial.
//
// В отличие от ESP32, пины UART на STM32 выбираются не в begin(),
// а при создании объекта Uart(rx, tx) — по ним ядро само находит
// периферию (USART3, UART7...) в таблицах PeripheralPins варианта.
// Поэтому порт сам создаёт Uart по паре ножек у себя внутри (буферы
// Uart — по 1.3 КБ, второй объект не держим), а в begin() задаёт только
// скорость и формат кадра. rebind() (P63, роли UART из настроек
// serial_*_uart) — создать его заново на других ножках, до begin().
// Обе ножки −1 — порта нет: begin() не удаётся, чтение пусто.
// SBUS: 8E2 (8 бит данных + чётность — ядро само берёт 9-битное
// слово) и инверсия RX средствами самого USART (RXINV) у H743.
//
// 117 · У F405 инверсии в USART нет: ножка внешнего инвертора
// (setInverterPin, OPB_UARTn_INVERTER) или как есть — см. rc/RxLine.h.
// Полудуплекс (setHalfDuplex): Uart на одной ножке TX. Ядро перед чтением
// ждёт, пока уйдёт передача (flush) — такт полёта стоял бы на каждом
// ответе FPort, поэтому после write() порт сам молчит на приём, пока
// последний байт точно не ушёл, и только тогда включает приём.
//
// Размер приёмного буфера — SERIAL_RX_BUFFER_SIZE (задан в
// platformio.ini, env stm32h743): кадр iBUS — 32 байта, NAV-PVT —
// 100, а стандартных 64 байт мало, если цикл один раз задержится.
// ============================================================

class Stm32UartPort : public IUartPort
{
public:
#if defined(STM32F4xx) || defined(BOARD_STM32F405)
    static constexpr bool INTERNAL_INVERT = false;
#else
    static constexpr bool INTERNAL_INVERT = true;
#endif

    Stm32UartPort(int16_t rx, int16_t tx) : rxPin(rx), txPin(tx) { attach(false); }

    Stm32UartPort(const Stm32UartPort&) = delete;
    Stm32UartPort& operator=(const Stm32UartPort&) = delete;

    void rebind(int16_t rx, int16_t tx)
    {
        destroy();
        rxPin = rx;
        txPin = tx;
        attach(false);
    }

    // 117: ножка внешнего инвертора входа RX этого UART (−1 — нет). До begin().
    void setInverterPin(int16_t pin) { inverterPin = pin; }

    bool isAttached() const { return serial != nullptr; }
    bool isHalfDuplex() const { return halfDuplex; }
    const rc::RxLinePlan& linePlan() const { return plan; }

    bool setHalfDuplex(bool on) override
    {
        if (on && txPin < 0) return false;
        wantHalf = on;
        return true;
    }

    void begin(uint32_t baud) override { begin(baud, UartFormat::STANDARD_8N1); }

    bool begin(uint32_t baudRate, UartFormat format) override
    {
        const bool inverted = rc::formatInverted(format);
        plan = rc::planRxLine(inverted, wantHalf, INTERNAL_INVERT, inverterPin >= 0);
        if (inverterPin >= 0)
        {
            pinMode(static_cast<pin_size_t>(inverterPin), OUTPUT);
            digitalWrite(static_cast<pin_size_t>(inverterPin), plan.inverterPinOn ? HIGH : LOW);
        }
        // Инверсию у объекта Uart снять нельзя, полудуплекс — другой конструктор.
        if (serial && (invertSet != plan.internalInvert || halfDuplex != wantHalf)) destroy();
        else if (serial && begun) serial->end();
        begun = false;
        sending = false;
        if (!serial) attach(wantHalf);
        if (!serial) return false;
        if (plan.internalInvert && !invertSet)
        {
            serial->setRxInvert();   // только до begin()
            serial->setTxInvert();
            invertSet = true;
        }
        const bool parity = rc::formatParity(format);
        serial->begin(baudRate, parity ? SERIAL_8E2 : SERIAL_8N1);
        if (halfDuplex) serial->enableHalfDuplexRx();
        baud = baudRate;
        bitsPerByte = parity ? 12 : 10;
        begun = true;
        return true;
    }

    int available() override { return begun && rxOn() ? serial->available() : 0; }
    int read() override { return begun && rxOn() ? serial->read() : -1; }
    size_t write(uint8_t value) override { return write(&value, 1); }

    size_t write(const uint8_t* buffer, size_t size) override
    {
        if (!begun) return 0;
        const size_t n = serial->write(buffer, size);
        if (halfDuplex && n)
        {
            const int left = SERIAL_TX_BUFFER_SIZE - 1 - serial->availableForWrite();
            const uint32_t queued = left > 0 ? static_cast<uint32_t>(left) : static_cast<uint32_t>(n);
            doneUs = micros() + queued * bitsPerByte * 1000000u / baud + 200u;   // запас на последний байт
            sending = true;
        }
        return n;
    }

    int availableForWrite() override { return begun ? serial->availableForWrite() : 0; }


private:
    // Полудуплекс: передача ушла — включить приём (flush уже не ждёт).
    bool rxOn()
    {
        if (!sending) return true;
        if (static_cast<int32_t>(micros() - doneUs) < 0) return false;
        if (serial->availableForWrite() < SERIAL_TX_BUFFER_SIZE - 1) return false;
        serial->enableHalfDuplexRx();
        sending = false;
        return true;
    }

    void attach(bool half)
    {
        halfDuplex = false;
        invertSet = false;
        if (half)
        {
            if (txPin < 0) return;
            serial = new (storage) Uart(static_cast<pin_size_t>(txPin));   // одна ножка — полудуплекс
            halfDuplex = true;
            return;
        }
        if (rxPin < 0 && txPin < 0) return;
        serial = new (storage) Uart(static_cast<pin_size_t>(rxPin), static_cast<pin_size_t>(txPin));
    }

    void destroy()
    {
        if (serial)
        {
            if (begun) serial->end();
            serial->~Uart();
            serial = nullptr;
        }
        begun = false;
        sending = false;
        halfDuplex = false;
        invertSet = false;
    }

    alignas(Uart) uint8_t storage[sizeof(Uart)];
    Uart* serial = nullptr;
    int16_t rxPin = -1;
    int16_t txPin = -1;
    int16_t inverterPin = -1;
    bool begun = false;
    bool wantHalf = false;
    bool halfDuplex = false;
    bool invertSet = false;
    bool sending = false;
    uint32_t baud = 115200;
    uint32_t bitsPerByte = 10;
    uint32_t doneUs = 0;
    rc::RxLinePlan plan;
};
