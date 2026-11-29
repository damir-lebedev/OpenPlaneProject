#pragma once
#include <Arduino.h>

#include "hal/stm32/Stm32ServoOutput.h"

// ============================================================
// Выход огней (Config::PIN_LIGHT) — ШИМ канала таймера, яркость 0..255.
//
// На плате-носителе H743 LIGHT = PE13 (TIM1_CH3), а TIM1 уже занят серво
// AUX2 (PE9, TIM1_CH1) на 50 Гц. Поэтому таймер берётся из общего пула
// Stm32ServoOutput::acquireTimer() и частота — те же 50 Гц: analogWrite()
// ядра перестроил бы TIM1 на 1 кГц и сломал бы серво. Вкл/выкл и строб от
// этого не страдают; DIM на камеру может мерцать.
//
// Пин < 0 или без канала таймера — выход молчит (write ничего не делает).
// ============================================================

class Stm32LightOutput
{
public:

    explicit Stm32LightOutput(int16_t lightPin) : pin(lightPin) {}

    bool begin()
    {
        if (pin < 0) return false;
        const PinName name = digitalPinToPinName(static_cast<pin_size_t>(pin));
        auto* instance = static_cast<TIM_TypeDef*>(pinmap_peripheral(name, PinMap_TIM));
        if (instance == nullptr) return false;

        timer = Stm32ServoOutput::acquireTimer(instance);
        if (timer == nullptr) return false;

        channel = STM_PIN_CHANNEL(pinmap_function(name, PinMap_TIM));
        timer->setMode(channel, TIMER_OUTPUT_COMPARE_PWM1, name);
        timer->setCaptureCompare(channel, 0, MICROSEC_COMPARE_FORMAT);   // погашен
        timer->resume();
        return true;
    }

    void write(uint8_t duty)
    {
        if (!timer) return;
        const uint32_t us = static_cast<uint32_t>(duty) * Stm32ServoOutput::PERIOD_US / 255u;
        timer->setCaptureCompare(channel, us, MICROSEC_COMPARE_FORMAT);
    }

    bool isAttached() const { return timer != nullptr; }


private:

    int16_t pin;
    HardwareTimer* timer = nullptr;
    uint32_t channel = 0;
};
