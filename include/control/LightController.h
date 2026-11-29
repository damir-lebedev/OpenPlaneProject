#pragma once
#include <stdint.h>

#include "autopilot/AutopilotTypes.h"
#include "config/Config.h"

// ============================================================
// ОГНИ / ФАРА — выход LIGHT (плата-носитель H743: PE13, ключ Q2, 5 В)
//
// Яркость 0..255 (ШИМ). Режим — Config::LIGHT_MODE:
//   OFF     — не горит;
//   ON      — постоянно, полная яркость;
//   DIM     — постоянно, LIGHT_DIM_PCT % (ШИМ на 50 Гц: таймер общий
//             с серво AUX2, на камеру может мерцать — тогда ON);
//   STROBE  — авиационный строб: двойная вспышка раз в секунду;
//   STATUS  — по состоянию: DISARM — короткая вспышка раз в 2 с, ARM и
//             пилот рулит (MANUAL, STABILIZE, ACRO, ALT_HOLD) — горит,
//             ARM и летит автопилот — мигает 1 Гц.
//
// Если Feature::LIGHTS привязана к тумблеру (config/Controls.h), режим
// работает, только пока тумблер включён; не привязана — всегда.
//
// Поверх режима и тумблера (сверху — главнее):
//   1. потеря связи в воздухе (ARM) — частый строб на полную: самолёт
//      видно, пока он возвращается (LIGHT_FIND_ME = true);
//   2. проверка «проверить свет» из Studio (только DISARM, 3.9 с):
//      1 с полная, 1 с DIM, пауза, две двойные вспышки строба;
//   3. «найди меня» (LIGHT_FIND_ME): тройная вспышка раз в секунду —
//      связь потеряна на земле дольше LIGHT_FIND_ME_DELAY_MS или после
//      посадки (DISARM после полёта, ARM был дольше FLIGHT_MIN_MS) столько
//      же. Новый ARM гасит.
// ============================================================

class LightController
{
public:

    enum class Pattern : uint8_t { OFF, ON, DIM, STROBE, STATUS, FIND_ME, FAILSAFE, TEST };

    struct Settings
    {
        Config::LightMode mode = Config::LIGHT_MODE;
        uint8_t dimPct = Config::LIGHT_DIM_PCT;
        bool findMe = Config::LIGHT_FIND_ME;
        uint32_t findMeDelayMs = Config::LIGHT_FIND_ME_DELAY_MS;
    };

    struct Inputs
    {
        bool armed = false;
        bool linkLost = false;
        bool autonomous = false;    // летит автопилот, а не пилот
        bool switchBound = false;   // Feature::LIGHTS есть в таблице тумблеров
        bool switchOn = false;
    };

    static constexpr uint8_t FULL = 255;
    static constexpr uint32_t FLIGHT_MIN_MS = 30000;   // меньше — это стол, а не полёт
    static constexpr uint32_t TEST_MS = 3900;

    LightController() = default;
    explicit LightController(const Settings& s) : settings(s) {}

    // Проверка из Studio. Только на земле: в ARM — false.
    bool startTest(uint32_t nowMs)
    {
        if (lastArmed) return false;
        testUntilMs = (nowMs + TEST_MS) | 1u;   // 0 — «нет проверки»
        return true;
    }

    uint8_t update(const Inputs& in, uint32_t nowMs)
    {
        trackArm(in.armed, nowMs);
        trackLink(in.linkLost && !in.armed, nowMs);

        pattern = choose(in, nowMs);
        duty = level(pattern, in, nowMs);
        return duty;
    }

    Pattern getPattern() const { return pattern; }
    uint8_t getDuty() const { return duty; }
    bool isTesting(uint32_t nowMs) const { return testUntilMs && static_cast<int32_t>(testUntilMs - nowMs) > 0; }

    static uint8_t pctToDuty(uint8_t pct) { return static_cast<uint8_t>((pct > 100 ? 100 : pct) * FULL / 100); }

    static const char* name(Pattern p)
    {
        switch (p)
        {
            case Pattern::OFF:      return "OFF";
            case Pattern::ON:       return "ON";
            case Pattern::DIM:      return "DIM";
            case Pattern::STROBE:   return "STROBE";
            case Pattern::STATUS:   return "STATUS";
            case Pattern::FIND_ME:  return "FIND_ME";
            case Pattern::FAILSAFE: return "FAILSAFE";
            case Pattern::TEST:     return "TEST";
        }
        return "?";
    }


private:

    Pattern choose(const Inputs& in, uint32_t nowMs)
    {
        if (in.armed && in.linkLost && settings.findMe) return Pattern::FAILSAFE;
        if (isTesting(nowMs)) return Pattern::TEST;
        testUntilMs = 0;
        if (settings.findMe && !in.armed && findMeDue(nowMs)) return Pattern::FIND_ME;
        if (in.switchBound && !in.switchOn) return Pattern::OFF;

        switch (settings.mode)
        {
            case Config::LightMode::OFF:    return Pattern::OFF;
            case Config::LightMode::ON:     return Pattern::ON;
            case Config::LightMode::DIM:    return Pattern::DIM;
            case Config::LightMode::STROBE: return Pattern::STROBE;
            case Config::LightMode::STATUS: return Pattern::STATUS;
        }
        return Pattern::OFF;
    }

    uint8_t level(Pattern p, const Inputs& in, uint32_t nowMs) const
    {
        switch (p)
        {
            case Pattern::OFF:      return 0;
            case Pattern::ON:       return FULL;
            case Pattern::DIM:      return pctToDuty(settings.dimPct);
            case Pattern::STROBE:   return strobe(nowMs, 1000);
            case Pattern::FAILSAFE: return strobe(nowMs, 500);
            case Pattern::FIND_ME:  return flashes(nowMs % 1000, 3);
            case Pattern::STATUS:
                if (!in.armed) return nowMs % 2000 < 100 ? FULL : 0;
                if (in.autonomous) return nowMs % 1000 < 500 ? FULL : 0;
                return FULL;
            case Pattern::TEST:
            {
                const uint32_t t = TEST_MS - (testUntilMs - nowMs);
                if (t < 1000) return FULL;
                if (t < 2000) return pctToDuty(settings.dimPct);
                if (t < 2300) return 0;   // пауза: первая вспышка не сливается с DIM
                return strobe(t - 2300, 800);
            }
        }
        return 0;
    }

    // Двойная вспышка 60 мс + 60 мс с паузой 100 мс, раз в period мс.
    static uint8_t strobe(uint32_t nowMs, uint32_t periodMs)
    {
        const uint32_t t = nowMs % periodMs;
        return (t < 60 || (t >= 160 && t < 220)) ? FULL : 0;
    }

    // count вспышек по 80 мс через 200 мс.
    static uint8_t flashes(uint32_t t, uint8_t count)
    {
        return (t < 200u * count && t % 200 < 80) ? FULL : 0;
    }

    void trackArm(bool armed, uint32_t nowMs)
    {
        if (armed && !lastArmed)
        {
            armedSinceMs = nowMs;
            landed = false;
            testUntilMs = 0;
        }
        if (!armed && lastArmed && nowMs - armedSinceMs >= FLIGHT_MIN_MS)
        {
            landed = true;
            landedAtMs = nowMs;
        }
        lastArmed = armed;
    }

    void trackLink(bool lostOnGround, uint32_t nowMs)
    {
        if (lostOnGround && !lost) lostSinceMs = nowMs;
        lost = lostOnGround;
    }

    bool findMeDue(uint32_t nowMs) const
    {
        const uint32_t d = settings.findMeDelayMs;
        return (lost && nowMs - lostSinceMs >= d) || (landed && nowMs - landedAtMs >= d);
    }

    Settings settings;
    Pattern pattern = Pattern::OFF;
    uint8_t duty = 0;
    bool lastArmed = false;
    uint32_t armedSinceMs = 0;
    bool landed = false;
    uint32_t landedAtMs = 0;
    bool lost = false;
    uint32_t lostSinceMs = 0;
    uint32_t testUntilMs = 0;
};
