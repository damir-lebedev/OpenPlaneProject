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
//
// Низкая батарея (P72): число банок — Config::BATT_CELLS или (0) по
// напряжению через DETECT_MS после подключения: ceil(V / 4,35). Банка ниже
// warnCellV дольше LOW_HOLD_MS — WARN, ниже critCellV — CRIT (короткая
// просадка на полном газе не считается). Тревога держится, пока батарея
// подключена: напряжение после сброса газа подрастает, а заряд — нет.
// Порог 0 — эта ступень выключена.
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
        uint8_t cells = 0;          // 0 — по напряжению при подключении
        float warnCellV = 3.5f;     // В на банку; 0 — не предупреждать
        float critCellV = 3.3f;
    };

    enum class Alarm : uint8_t { NONE, WARN, CRIT };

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
        updateAlarm(nowMs);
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

    // Банок (0 — ещё не определено или батареи нет) и напряжение на банку.
    uint8_t cells() const { return cellCount; }
    float cellVolts() const { return cellCount ? volts() / static_cast<float>(cellCount) : 0.0f; }
    Alarm alarm() const { return alarmState; }
    const Settings& settings() const { return cfg; }

    static const char* name(Alarm a)
    {
        return a == Alarm::CRIT ? "CRIT" : a == Alarm::WARN ? "WARN" : "OK";
    }

    // Банки по напряжению целой батареи (LiPo/LiHV до 4,35 В на банку).
    static uint8_t detectCells(float v)
    {
        if (v < PRESENT_V) return 0;
        int n = static_cast<int>(v / MAX_CELL_V);
        if (static_cast<float>(n) * MAX_CELL_V < v) ++n;
        return static_cast<uint8_t>(n < 1 ? 1 : n > MAX_CELLS ? MAX_CELLS : n);
    }

    static constexpr float PRESENT_V = 2.0f;
    static constexpr float MAX_CELL_V = 4.35f;
    static constexpr uint8_t MAX_CELLS = 12;
    static constexpr uint32_t DETECT_MS = 1000;   // напряжение успокоилось после подключения
    static constexpr uint32_t LOW_HOLD_MS = 5000; // ниже порога подряд — тревога
    static constexpr float SMOOTH = 0.2f;        // на шаг 100 мс — постоянная ≈0,5 с
    static constexpr uint32_t MAX_STEP_MS = 1000;

private:

    void updateAlarm(uint32_t nowMs)
    {
        if (!present())
        {
            cellCount = 0;
            alarmState = Alarm::NONE;
            presentSeen = false;
            warnSinceMs = critSinceMs = 0;
            return;
        }
        if (!presentSeen)
        {
            presentSeen = true;
            presentSinceMs = nowMs;
        }
        if (cellCount == 0)
        {
            if (nowMs - presentSinceMs < DETECT_MS) return;
            cellCount = cfg.cells ? cfg.cells : detectCells(volts());
        }
        const float cell = cellVolts();
        if (held(cfg.critCellV > 0.0f && cell < cfg.critCellV, critSinceMs, nowMs)) alarmState = Alarm::CRIT;
        if (held(cfg.warnCellV > 0.0f && cell < cfg.warnCellV, warnSinceMs, nowMs) && alarmState == Alarm::NONE)
            alarmState = Alarm::WARN;
    }

    // since — когда условие стало верным (0 — неверно); true — держится LOW_HOLD_MS.
    static bool held(bool low, uint32_t& since, uint32_t nowMs)
    {
        if (!low)
        {
            since = 0;
            return false;
        }
        if (since == 0) since = nowMs == 0 ? 1 : nowMs;
        return nowMs - since >= LOW_HOLD_MS;
    }

    Settings cfg;
    bool started = false;
    bool presentSeen = false;
    uint32_t presentSinceMs = 0;
    uint32_t warnSinceMs = 0;
    uint32_t critSinceMs = 0;
    uint8_t cellCount = 0;
    Alarm alarmState = Alarm::NONE;
    uint32_t lastMs = 0;
    float rawV = 0.0f;
    float sensorV = 0.0f;
    float currentA = 0.0f;
    float usedMah = 0.0f;
};
