#pragma once
#include <Arduino.h>

#include "copter/CameraControl.h"
#include "hal/stm32/Stm32LedStrip.h"   // stm32TimerNumber

// ============================================================
// 156 · Провод CC к камере: ШИМ ~7.8 кГц на ножке CAMERA_CONTROL платы,
// RC-фильтр на плате (или у камеры) делает из него напряжение кнопки
// (copter/CameraControl.h). Таймер — любой, что есть у ножки и не занят
// моторами и LED-лентой (busyTimers — биты 1 << номер TIMx): перебираются
// варианты ножки (базовый, ALT1…), обычные каналы раньше N-каналов
// (PB14 у F405 — TIM1 CH2N / TIM8 CH2N / TIM12 CH1).
// ============================================================

class Stm32CameraControl
{
public:
    bool begin(int16_t pin, uint16_t busyTimers, float idleDuty)
    {
        ok = false;
        if (pin < 0) return false;
        const PinName base = digitalPinToPinName(static_cast<pin_size_t>(pin));
        for (uint8_t pass = 0; pass < 2 && !ok; ++pass)
        {
            for (uint32_t alt = 0; alt <= 3 && !ok; ++alt)
            {
                const PinName name = static_cast<PinName>(base | (alt << 8));
                auto* instance = static_cast<TIM_TypeDef*>(pinmap_peripheral(name, PinMap_TIM));
                if (instance == nullptr) continue;
                const int function = pinmap_function(name, PinMap_TIM);
                const uint32_t c = STM_PIN_CHANNEL(function);
                if (c < 1 || c > 4) continue;
#if defined(STM_PIN_INVERTED)
                if (pass == 0 && STM_PIN_INVERTED(function)) continue;
#else
                if (pass == 1) continue;
#endif
                const uint8_t number = stm32TimerNumber(instance);
                if (busyTimers & (1u << number)) continue;
                hw.setup(instance);
                period = hw.getTimerClkFreq() / copter::cam::PWM_HZ;
                hw.setPrescaleFactor(1);
                hw.setOverflow(period, TICK_FORMAT);
                hw.setMode(c, TIMER_OUTPUT_COMPARE_PWM1, name);
                ch = static_cast<uint8_t>(c);
                timerNumber = number;
                ok = true;
                last = -1.0f;
                setDuty(idleDuty);
                hw.resume();
            }
        }
        return ok;
    }

    void setDuty(float duty)
    {
        if (!ok || duty == last) return;
        last = duty;
        hw.setCaptureCompare(ch, static_cast<uint32_t>(duty * period + 0.5f), TICK_COMPARE_FORMAT);
    }

    bool isReady() const { return ok; }
    uint8_t timer() const { return timerNumber; }
    uint8_t channel() const { return ch; }

private:
    HardwareTimer hw;
    uint32_t period = 1;
    float last = -1.0f;
    uint8_t ch = 0;
    uint8_t timerNumber = 0;
    bool ok = false;
};
