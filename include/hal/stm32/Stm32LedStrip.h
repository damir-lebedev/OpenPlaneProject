#pragma once
#include <Arduino.h>
#include <stddef.h>

#include <new>

#include "copter/LedStrip.h"
#include "hal/stm32/Stm32Dshot.h"   // Stm32DshotDma, dshot_dma::route

// ============================================================
// 155 · LED-лента WS2812/SK6812 на ножке LED_STRIP платы (STM32F405/H743).
//
// Как DShot (Stm32Dshot.h): таймер в PWM с периодом бита 1.25 мкс (800 кГц),
// поток DMA по событию обновления пишет ширину импульса каждого бита в CCR
// канала (burst из одного регистра). Буфер — слот на бит (24 на светодиод,
// GRBW — 32) и два нуля в конце: линия остаётся низкой до следующего кадра
// (пауза ≥ 50 мкс «защёлкивает» цвета). Прерываний нет, процессор занят
// только заполнением буфера (copter::led::encode). Буфер — из кучи (не CCM:
// DMA её не видит) и только под настроенные светодиоды: у F405 ОЗУ на
// пределе, а 32 светодиода — 3 КБ; без ленты — ни байта. Выросла лента —
// буфер заново (между кадрами).
//
// Таймер ленты не должен совпадать с таймером моторов (у моторов другой
// период): busyTimers — биты занятых (1 << номер TIMx). Перебираются
// варианты ножки (базовый, ALT1…): сначала обычные каналы, потом N-каналы
// (PB1 у F405 — TIM1 CH3N / TIM3 CH4 / TIM8 CH3N). Потоки DMA разных
// таймеров не пересекаются (таблица dshot_dma::route).
// На ПК вместо DMA — фейк (test/native/support_stm32/dshot_dma_fake.h).
// ============================================================

inline uint8_t stm32TimerNumber(TIM_TypeDef* t)
{
#if defined(ARDUINO_ARCH_STM32)
    return dshotTimerNumber(t);
#else
    return static_cast<uint8_t>(t->number);
#endif
}

class Stm32LedStrip
{
public:
    // pin — ножка ленты (−1 — нет); busyTimers — таймеры моторов. false — не вышло.
    bool begin(int16_t pin, uint16_t busyTimers)
    {
        ok = false;
        timerNumber = 0;
        if (pin < 0) return false;
        const PinName base = digitalPinToPinName(static_cast<pin_size_t>(pin));
        for (uint8_t pass = 0; pass < 2 && !ok; ++pass)
        {
            for (uint32_t alt = 0; alt <= 3 && !ok; ++alt)
            {
                const PinName name = static_cast<PinName>(base | (alt << 8));   // ALT1 = 0x100 у STM32duino
                auto* instance = static_cast<TIM_TypeDef*>(pinmap_peripheral(name, PinMap_TIM));
                if (instance == nullptr) continue;
                const int function = pinmap_function(name, PinMap_TIM);
                const uint32_t ch = STM_PIN_CHANNEL(function);
                if (ch < 1 || ch > 4) continue;
#if defined(STM_PIN_INVERTED)
                if (pass == 0 && STM_PIN_INVERTED(function)) continue;   // N-канал — во втором проходе
#else
                if (pass == 1) continue;
#endif
                const uint8_t number = stm32TimerNumber(instance);
                dshot_dma::Route r;
                if (!dshot_dma::route(number, r) || (busyTimers & (1u << number))) continue;
                ok = attach(instance, number, static_cast<uint8_t>(ch), name);
            }
        }
        return ok;
    }

    // Кадр: цвета n светодиодов. false — ленты нет или прошлый кадр ещё идёт.
    bool show(const copter::led::Rgb* leds, uint8_t n, copter::led::ColorOrder order)
    {
        // лента укоротилась — лишние светодиоды гасим (иначе горят прошлым цветом)
        const uint8_t total = n > shown ? n : shown;
        if (!ok || dma.busy() || total == 0) return false;
        const size_t bits = copter::led::bitsPerLed(order);
        const size_t need = static_cast<size_t>(total) * bits + copter::led::TAIL_SLOTS;
        if (need > capacity)
        {
            delete[] buffer;
            buffer = new (std::nothrow) uint32_t[need];
            capacity = buffer ? need : 0;
            if (!buffer)
            {
                ++allocFailures;
                return false;
            }
        }
        size_t words = copter::led::encode(leds, n, order, ticks, buffer, capacity) - copter::led::TAIL_SLOTS;
        for (size_t k = 0; k < static_cast<size_t>(total - n) * bits; ++k) buffer[words++] = ticks.zero;
        for (uint8_t z = 0; z < copter::led::TAIL_SLOTS; ++z) buffer[words++] = 0;
        shown = total;
        dma.setBuffer(buffer, static_cast<uint16_t>(words));
        if (!dma.start()) return false;
        ++frames;
        return true;
    }

    bool isReady() const { return ok; }
    uint8_t timer() const { return timerNumber; }
    uint8_t channel() const { return ch; }
    uint32_t framesSent() const { return frames; }
    uint32_t noMemory() const { return allocFailures; }   // буфер не выделился (куча кончилась)
    size_t bufferWords() const { return capacity; }
    copter::led::Ticks bitTicks() const { return ticks; }

private:
    bool attach(TIM_TypeDef* instance, uint8_t number, uint8_t channel, PinName name)
    {
        hwTimer.setup(instance);
        ticks = copter::led::ticksFor(hwTimer.getTimerClkFreq());
        hwTimer.setPrescaleFactor(1);
        hwTimer.setOverflow(ticks.period, TICK_FORMAT);
        hwTimer.setMode(channel, TIMER_OUTPUT_COMPARE_PWM1, name);
        hwTimer.setCaptureCompare(channel, 0, TICK_COMPARE_FORMAT);
        hwTimer.resume();
        if (!dma.attach(instance, channel, 1, idle, copter::led::TAIL_SLOTS, false)) return false;
        timerNumber = number;
        ch = channel;
        return true;
    }

    HardwareTimer hwTimer;
    Stm32DshotDma dma;
    copter::led::Ticks ticks;
    uint32_t* buffer = nullptr;
    size_t capacity = 0;
    uint32_t idle[copter::led::TAIL_SLOTS] = {};
    uint32_t frames = 0;
    uint32_t allocFailures = 0;
    uint8_t timerNumber = 0;
    uint8_t ch = 0;
    uint8_t shown = 0;   // сколько светодиодов уже зажигали
    bool ok = false;
};
