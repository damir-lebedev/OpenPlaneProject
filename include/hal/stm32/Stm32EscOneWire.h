#pragma once
#include <Arduino.h>

#include "copter/EscPassthrough.h"

// ============================================================
// 094 · Линия ESC passthrough на STM32: сигнальная ножка мотора как
// обычный GPIO, 19200 бод 8N1 в обе стороны программно (один провод).
// Покой — вход с подтяжкой вверх (регулятор видит «высокий» и уходит в
// загрузчик); передача — выход двухтактный, после стоп-бита последнего
// байта — снова вход: регулятор отвечает сразу.
//
// Ножки забираются у таймеров переключением MODER (DShot стоит: кадры шлёт
// цикл полёта, а он занят passthrough; PWM-таймеры крутятся вхолостую).
// Обратно — только перезагрузкой (команда 4-way «выход»).
//
// Время — счётчик тактов DWT. Прерывания запрещены только на один байт
// (~0.5 мс): USB, тик RTOS и прочее не сдвигают биты.
// ============================================================

class Stm32EscOneWire : public copter::esc4way::IOneWire
{
public:
    static constexpr uint8_t MAX_LINES = 8;
    static constexpr uint32_t BAUD = 19200;

    void begin(const int16_t* pins, uint8_t n)
    {
        lines = 0;
        for (uint8_t i = 0; i < n && i < MAX_LINES; ++i)
        {
            pinNames[i] = pins[i] >= 0 ? digitalPinToPinName(static_cast<pin_size_t>(pins[i])) : NC;
            ++lines;
            if (pinNames[i] != NC) idle(pinNames[i]);
        }
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(STM32H7xx)
        DWT->LAR = 0xC5ACCE55;   // у M7 счётчик закрыт ключом
#endif
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        bitCycles = SystemCoreClock / BAUD;
        msCycles = SystemCoreClock / 1000u;
    }

    uint8_t count() const override { return lines; }

    bool select(uint8_t esc) override
    {
        if (esc >= lines || pinNames[esc] == NC) return false;
        current = pinNames[esc];
        idle(current);
        return true;
    }

    void send(const uint8_t* data, uint16_t n) override
    {
        if (current == NC) return;
        GPIO_TypeDef* g = get_GPIO_Port(STM_PORT(current));
        const uint32_t pin = STM_PIN(current);
        const uint32_t mask = STM_GPIO_PIN(current);
        g->BSRR = mask;   // высокий, пока не выход
        setMode(g, pin, 1);
        for (uint16_t k = 0; k < n; ++k)
        {
            const uint16_t frame = static_cast<uint16_t>((data[k] << 1) | 0x200);   // старт 0, 8 бит, стоп 1
            noInterrupts();
            uint32_t t = DWT->CYCCNT;
            for (uint8_t b = 0; b < 10; ++b)
            {
                g->BSRR = (frame >> b) & 1u ? mask : (mask << 16);
                t += bitCycles;
                while (static_cast<int32_t>(DWT->CYCCNT - t) < 0) {}
            }
            interrupts();
        }
        setMode(g, pin, 0);   // на приём
    }

    int16_t receive(uint32_t timeoutMs) override
    {
        if (current == NC) return -1;
        GPIO_TypeDef* g = get_GPIO_Port(STM_PORT(current));
        const uint32_t mask = STM_GPIO_PIN(current);
        const uint32_t start = DWT->CYCCNT;
        const uint32_t limit = timeoutMs * msCycles;
        uint32_t edge;
        for (;;)
        {
            edge = DWT->CYCCNT;
            if (!(g->IDR & mask)) break;   // старт-бит
            if (edge - start > limit) return -1;
        }
        noInterrupts();
        uint32_t t = edge + bitCycles + bitCycles / 2;   // середина бита 0
        uint8_t v = 0;
        for (uint8_t b = 0; b < 8; ++b)
        {
            while (static_cast<int32_t>(DWT->CYCCNT - t) < 0) {}
            if (g->IDR & mask) v |= static_cast<uint8_t>(1u << b);
            t += bitCycles;
        }
        while (static_cast<int32_t>(DWT->CYCCNT - t) < 0) {}   // середина стоп-бита
        interrupts();
        return v;
    }

private:
    PinName pinNames[MAX_LINES] = {};
    uint8_t lines = 0;
    PinName current = NC;
    uint32_t bitCycles = 1;
    uint32_t msCycles = 1;

    // 0 — вход, 1 — выход (двухтактный)
    static void setMode(GPIO_TypeDef* g, uint32_t pin, uint32_t mode)
    {
        g->MODER = (g->MODER & ~(3u << (2u * pin))) | (mode << (2u * pin));
    }

    // Покой: вход с подтяжкой вверх, выходной регистр — «1».
    static void idle(PinName p)
    {
        GPIO_TypeDef* g = get_GPIO_Port(STM_PORT(p));
        const uint32_t pin = STM_PIN(p);
        g->BSRR = STM_GPIO_PIN(p);
        g->OTYPER &= ~(1u << pin);
        g->PUPDR = (g->PUPDR & ~(3u << (2u * pin))) | (1u << (2u * pin));
        setMode(g, pin, 0);
    }
};
