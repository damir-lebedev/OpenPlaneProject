#pragma once
#include <stdint.h>

// ============================================================
// БАТАРЕЯ САМОЛЁТА: напряжение, ток и израсходованные мА·ч
//
// Вход — милливольты на ножках АЦП (PIN_VBAT_ADC, PIN_CURRENT_ADC) раз в
// ~100 мс. Делители платы (BLACKBOX_*_DIVIDER) пересчитывают их в вольты
// батареи и выхода датчика тока; поправки — из Config.h:
//   • voltTrim — подгонка под мультиметр (Studio «Наладка → Батарея»
//     считает её как «мультиметр / показание без поправки»);
//   • ampsPerVolt — сколько ампер на вольт выхода датчика (0 — датчика нет);
//   • ampsOffsetV — выход датчика при нулевом токе (ноль — кнопкой в Studio).
// Показания сглажены (≈0,5 с), ток не уходит ниже нуля, мА·ч копятся с
// включения платы.
// ============================================================

class BatteryMonitor
{
public:

    struct Settings
    {
        float voltDivider = 1.0f;
        float voltTrim = 1.0f;
        float currentDivider = 1.0f;
        float ampsPerVolt = 0.0f;
        float ampsOffsetV = 0.0f;
    };

    explicit BatteryMonitor(const Settings& s) : cfg(s) {}

    void update(uint32_t vbatPinMv, uint32_t currPinMv, uint32_t nowMs)
    {
        const float raw = static_cast<float>(vbatPinMv) * cfg.voltDivider / 1000.0f;
        const float sensor = static_cast<float>(currPinMv) * cfg.currentDivider / 1000.0f;
        float a = hasCurrentSensor() ? (sensor - cfg.ampsOffsetV) * cfg.ampsPerVolt : 0.0f;
        if (a < 0.0f) a = 0.0f;

        if (!started)
        {
            started = true;
            rawV = raw;
            sensorV = sensor;
            currentA = a;
        }
        else
        {
            const uint32_t dtMs = nowMs - lastMs;
            // мА·ч — по прошлому току; после долгой паузы (калибровка) не скачем.
            if (dtMs <= MAX_STEP_MS) usedMah += currentA * static_cast<float>(dtMs) / 3600.0f;
            rawV += (raw - rawV) * SMOOTH;
            sensorV += (sensor - sensorV) * SMOOTH;
            currentA += (a - currentA) * SMOOTH;
        }
        lastMs = nowMs;
    }

    // Вольты батареи с поправкой под мультиметр.
    float volts() const { return rawV * cfg.voltTrim; }
    // Без поправки voltTrim — по ним Studio считает новую поправку.
    float rawVolts() const { return rawV; }
    // Выход датчика тока, В (после делителя платы) — по нему ноль и масштаб.
    float sensorVolts() const { return sensorV; }
    float amps() const { return currentA; }
    float mah() const { return usedMah; }
    bool hasCurrentSensor() const { return cfg.ampsPerVolt > 0.0f; }
    // Батарея подключена: ниже пары вольт — питание только от USB.
    bool present() const { return started && volts() >= PRESENT_V; }
    bool hasSample() const { return started; }

    static constexpr float PRESENT_V = 2.0f;
    static constexpr float SMOOTH = 0.2f;        // на шаг 100 мс — постоянная ≈0,5 с
    static constexpr uint32_t MAX_STEP_MS = 1000;

private:

    Settings cfg;
    bool started = false;
    uint32_t lastMs = 0;
    float rawV = 0.0f;
    float sensorV = 0.0f;
    float currentA = 0.0f;
    float usedMah = 0.0f;
};
