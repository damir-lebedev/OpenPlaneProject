#pragma once
#include <Arduino.h>

#include "config/Config.h"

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
// Проверка из Studio («beep test», только DISARM): три коротких писка.
//
// Пин — Config::PIN_BUZZER (через транзистор); на платах без него
// IBoard::setBuzzer() ничего не делает.
// ============================================================

class Beeper
{
public:

    bool update(bool requested, bool armed, bool linkLost, uint32_t nowMs)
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
        if (!requested && !lostModel) return false;

        return (nowMs / HALF_PERIOD_MS) % 2 == 0;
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


private:

    static constexpr uint32_t HALF_PERIOD_MS = 250;

    uint32_t lostSinceMs = 0;
    uint32_t testStartMs = 0;
    bool testing = false;
    bool lostModel = false;
};
