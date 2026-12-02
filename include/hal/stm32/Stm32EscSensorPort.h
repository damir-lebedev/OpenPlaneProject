#pragma once
#include <Arduino.h>
#include <new>

// ============================================================
// 092 · Провод телеметрии регуляторов (KISS/BLHeli_32/AM32) на STM32:
// только приём 115200 8N1. Обычно — ножка RX порта serial_esc_uart;
// esc_sensor_halfduplex = ON — провод на ножке TX, UART в полудуплексе на приём.
//
// Ядру STM32duino для UART нужна и ножка TX. Её нет у многих портов ESC
// (SpeedyBee F405 V4: UART5 — только RX PD2) — тогда берётся штатная TX
// этого UART из таблицы ядра, а её прежняя настройка (вдруг она под SPI
// или светодиодом) возвращается сразу после begin(): передатчик молчит,
// приёму ножка TX не нужна.
// ============================================================

class Stm32EscSensorPort
{
public:
    Stm32EscSensorPort() = default;
    Stm32EscSensorPort(const Stm32EscSensorPort&) = delete;
    Stm32EscSensorPort& operator=(const Stm32EscSensorPort&) = delete;

    // rx/tx — ножки UART (−1 — нет). false — провод подключить некуда.
    bool open(int16_t rx, int16_t tx, bool halfDuplex, uint32_t baud)
    {
        close();
        if (halfDuplex)
        {
            if (tx < 0) return false;
            serial = new (storage) Uart(static_cast<pin_size_t>(tx));
            serial->begin(baud, SERIAL_8N1);
            serial->enableHalfDuplexRx();
            return true;
        }
        if (rx < 0) return false;
        if (tx >= 0)
        {
            serial = new (storage) Uart(static_cast<pin_size_t>(rx), static_cast<pin_size_t>(tx));
            serial->begin(baud, SERIAL_8N1);
            return true;
        }
#if defined(STM32F4xx) || defined(STM32H7xx)
        const PinName rxName = digitalPinToPinName(static_cast<pin_size_t>(rx));
        const PinName txName = txOfSameUart(rxName);
        if (txName == NC) return false;
        const PinState saved = savePin(txName);
        serial = new (storage) Uart(rxName, txName);
        serial->begin(baud, SERIAL_8N1);
        restorePin(txName, saved);
        borrowedTx = txName;
        return true;
#else
        return false;
#endif
    }

    void close()
    {
        if (!serial) return;
#if defined(STM32F4xx) || defined(STM32H7xx)
        // end() вернёт ножки UART в исходное — чужую TX не трогаем
        const bool borrowed = borrowedTx != NC;
        PinState saved{};
        if (borrowed) saved = savePin(borrowedTx);
        serial->end();
        if (borrowed) restorePin(borrowedTx, saved);
        borrowedTx = NC;
#else
        serial->end();
#endif
        serial->~Uart();
        serial = nullptr;
    }

    bool isOpen() const { return serial != nullptr; }
    int read() { return serial ? serial->read() : -1; }
    // Тот же порт под камеру RunCam (156): там ответ идёт обратно по TX.
    size_t write(const uint8_t* p, size_t n) { return serial ? serial->write(p, n) : 0; }
    // Свободно в буфере передачи (MAVLink, 162): кадр целиком или в следующий такт.
    int availableForWrite() { return serial ? serial->availableForWrite() : 0; }

private:
#if defined(STM32F4xx) || defined(STM32H7xx)
    struct PinState
    {
        uint32_t moder, otyper, ospeedr, pupdr, afr;
    };

    static PinName txOfSameUart(PinName rx)
    {
        void* uart = pinmap_peripheral(rx, PinMap_UART_RX);
        if (!uart) return NC;
        for (const PinMap* m = PinMap_UART_TX; m->pin != NC; ++m)
            if (m->peripheral == uart) return m->pin;
        return NC;
    }

    static PinState savePin(PinName p)
    {
        GPIO_TypeDef* g = set_GPIO_Port_Clock(STM_PORT(p));
        const uint32_t n = STM_PIN(p);
        PinState s;
        s.moder = (g->MODER >> (2u * n)) & 3u;
        s.otyper = (g->OTYPER >> n) & 1u;
        s.ospeedr = (g->OSPEEDR >> (2u * n)) & 3u;
        s.pupdr = (g->PUPDR >> (2u * n)) & 3u;
        s.afr = (g->AFR[n >> 3] >> (4u * (n & 7u))) & 0xFu;
        return s;
    }

    static void restorePin(PinName p, const PinState& s)
    {
        GPIO_TypeDef* g = get_GPIO_Port(STM_PORT(p));
        const uint32_t n = STM_PIN(p);
        g->AFR[n >> 3] = (g->AFR[n >> 3] & ~(0xFu << (4u * (n & 7u)))) | (s.afr << (4u * (n & 7u)));
        g->PUPDR = (g->PUPDR & ~(3u << (2u * n))) | (s.pupdr << (2u * n));
        g->OSPEEDR = (g->OSPEEDR & ~(3u << (2u * n))) | (s.ospeedr << (2u * n));
        g->OTYPER = (g->OTYPER & ~(1u << n)) | (s.otyper << n);
        g->MODER = (g->MODER & ~(3u << (2u * n))) | (s.moder << (2u * n));
    }

    PinName borrowedTx = NC;
#endif

    alignas(Uart) uint8_t storage[sizeof(Uart)];
    Uart* serial = nullptr;
};
