#pragma once
#include <Arduino.h>

#include "config/Config.h"
#include "control/BatteryMonitor.h"

// ============================================================
// ПИЩАЛКА "ГДЕ САМОЛЁТ"
//
// Пищит прерывисто (2 Гц), когда:
//   • включён Feature::BEEPER (тумблер) — найти самолёт в траве;
//   • связь потеряна на земле (DISARM) дольше
//     LOST_MODEL_BEEP_DELAY_MS — самолёт упал, пульт далеко или
//     выключен.
// В воздухе (ARM) по потере связи не пищит: там работает failsafe,
// а пищалка только разряжала бы батарею.
//
// Батарея (control/BatteryMonitor.h): WARN — двойной писк раз в 3 с,
// CRIT — частый писк без перерыва (и в воздухе: пилот должен услышать на
// посадке, а на земле — не забыть батарею).
//
// Проверка из Studio («beep test», только DISARM): три коротких писка.
//
// Пин — Config::PIN_BUZZER (через транзистор); на платах без него
// IBoard::setBuzzer() ничего не делает.
// ============================================================

class Beeper
{
public:

    bool update(bool requested, bool armed, bool linkLost, uint32_t nowMs,
                BatteryMonitor::Alarm battery = BatteryMonitor::Alarm::NONE)
    {
        if (linkLost && !armed)
        {
            if (lostSinceMs == 0) lostSinceMs = nowMs == 0 ? 1 : nowMs;
        }
        else
        {
            lostSinceMs = 0;
        }

        lostModel = lostSinceMs != 0 && nowMs - lostSinceMs >= Config::LOST_MODEL_BEEP_DELAY_MS;
        if (testing && armed) testing = false;
        if (testing)
        {
            const uint32_t t = nowMs - testStartMs;
            if (t < TEST_BEEPS * 2 * TEST_HALF_MS) return (t / TEST_HALF_MS) % 2 == 0;
            testing = false;
        }
        if (battery == BatteryMonitor::Alarm::CRIT) return (nowMs / CRIT_HALF_MS) % 2 == 0;
        if (requested || lostModel) return (nowMs / HALF_PERIOD_MS) % 2 == 0;
        if (battery == BatteryMonitor::Alarm::WARN)
        {
            const uint32_t t = nowMs % WARN_PERIOD_MS;
            return t < WARN_BEEP_MS || (t >= 2 * WARN_BEEP_MS && t < 3 * WARN_BEEP_MS);
        }
        return false;
    }

    bool isLostModel() const { return lostModel; }

    // Три писка по TEST_HALF_MS; в ARM — нет (и прерывается при ARM).
    bool startTest(bool armed, uint32_t nowMs)
    {
        if (armed || testing) return false;
        testing = true;
        testStartMs = nowMs;
        return true;
    }

    bool isTesting() const { return testing; }

    static constexpr uint32_t TEST_HALF_MS = 150;
    static constexpr uint32_t TEST_BEEPS = 3;
    static constexpr uint32_t CRIT_HALF_MS = 100;
    static constexpr uint32_t WARN_PERIOD_MS = 3000;
    static constexpr uint32_t WARN_BEEP_MS = 100;


private:

    static constexpr uint32_t HALF_PERIOD_MS = 250;

    uint32_t lostSinceMs = 0;
    uint32_t testStartMs = 0;
    bool testing = false;
    bool lostModel = false;
};
