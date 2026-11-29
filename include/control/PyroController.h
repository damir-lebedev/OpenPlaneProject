#pragma once
#include <stdint.h>

#include "config/Config.h"

// ============================================================
// ЗАПАЛ — выход PYRO (плата-носитель H743: PB1, ключ Q3 Si2302,
// питание запала — от батареи через перемычку ARM, отдельно от BEC).
// Например, выброс парашюта.
//
// Выход открывается одним импульсом PYRO_PULSE_MS и только так:
//   • тумблер Feature::PYRO (config/Controls.h) включён и держится
//     PYRO_HOLD_MS подряд при живой связи — один дребезг или мусор в
//     канале не сработает. С PYRO_ARMED_ONLY — только в ARM;
//   • перед этим тумблер должен побывать выключенным при живой связи:
//     включили плату (или вернулась связь) с поднятым тумблером — не
//     сработает, пока его не опустят и не поднимут снова. Тумблер,
//     поднятый в DISARM при PYRO_ARMED_ONLY, тоже надо опустить: ARM
//     с поднятым тумблером запал не поджигает;
//   • PYRO_FAILSAFE_MS > 0 — пилот сам выбрал: связь потеряна в ARM
//     дольше этого — импульс (парашют при отказе пульта). 0 — никогда;
//   • «проверить запал» из Studio (команда pyro test) — только DISARM,
//     тот же импульс; ставить лампу 12 В вместо запала.
//
// После боевого импульса (тумблер или failsafe) выход заблокирован
// (SPENT) до перезагрузки или команды pyro reset (только DISARM).
// Начатый импульс доводится до конца — даже если сняли ARM.
// При загрузке и перепрошивке ключ закрыт: затвор подтянут к GND,
// а begin() платы пишет LOW.
// ============================================================

class PyroController
{
public:

    enum class State : uint8_t { SAFE, READY, HOLD, FIRE, TEST, SPENT };
    enum class Cause : uint8_t { NONE, SWITCH, FAILSAFE, TEST };

    struct Settings
    {
        uint32_t pulseMs = Config::PYRO_PULSE_MS;
        uint32_t holdMs = Config::PYRO_HOLD_MS;
        bool armedOnly = Config::PYRO_ARMED_ONLY;
        uint32_t failsafeMs = Config::PYRO_FAILSAFE_MS;
    };

    struct Inputs
    {
        bool armed = false;
        bool linkLost = false;
        bool switchBound = false;   // Feature::PYRO есть в таблице тумблеров
        bool switchOn = false;
    };

    PyroController() = default;
    explicit PyroController(const Settings& s) : settings(s) {}

    // Такт полёта. Возвращает состояние ключа: true — открыт.
    bool update(const Inputs& in, uint32_t nowMs)
    {
        if (state == State::FIRE || state == State::TEST)
        {
            if (nowMs - pulseStartMs < settings.pulseMs) return true;
            state = state == State::FIRE ? State::SPENT : State::SAFE;
        }
        if (state == State::SPENT) return false;

        if (in.linkLost)
        {
            if (!linkWasLost || !in.armed) lostSinceMs = nowMs;   // считаем потерю в ARM
            linkWasLost = true;
            // Каналы в failsafe не обновляются: тумблеру не верим, снова
            // «опустить и поднять» после возврата связи.
            state = State::SAFE;
            if (settings.failsafeMs > 0 && in.armed && nowMs - lostSinceMs >= settings.failsafeMs)
            {
                fire(State::FIRE, Cause::FAILSAFE, nowMs);
                return true;
            }
            return false;
        }
        linkWasLost = false;

        const bool allowed = in.switchBound && (in.armed || !settings.armedOnly);
        if (!in.switchBound || !in.switchOn)
        {
            state = in.switchBound ? State::READY : State::SAFE;
            return false;
        }

        // Тумблер поднят.
        switch (state)
        {
            case State::READY:
                if (!allowed) { state = State::SAFE; break; }
                state = State::HOLD;
                holdStartMs = nowMs;
                break;
            case State::HOLD:
                if (!allowed) { state = State::SAFE; break; }
                if (nowMs - holdStartMs >= settings.holdMs)
                {
                    fire(State::FIRE, Cause::SWITCH, nowMs);
                    return true;
                }
                break;
            default:
                break;   // SAFE: ждём, пока опустят
        }
        return false;
    }

    // Проверка из Studio: только DISARM и не во время импульса/после боевого.
    bool startTest(bool armed, uint32_t nowMs)
    {
        if (armed || state == State::FIRE || state == State::TEST || state == State::SPENT) return false;
        fire(State::TEST, Cause::TEST, nowMs);
        return true;
    }

    // Снять блокировку после боевого импульса: только DISARM.
    bool reset(bool armed)
    {
        if (armed || state != State::SPENT) return false;
        state = State::SAFE;
        return true;
    }

    State getState() const { return state; }
    Cause getLastCause() const { return lastCause; }
    bool isOn() const { return state == State::FIRE || state == State::TEST; }
    uint16_t getFireCount() const { return fires; }
    const Settings& getSettings() const { return settings; }

    // Сколько ещё держать тумблер, мс (для Studio), 0 — не держат.
    uint32_t holdLeftMs(uint32_t nowMs) const
    {
        if (state != State::HOLD) return 0;
        const uint32_t held = nowMs - holdStartMs;
        return held >= settings.holdMs ? 0 : settings.holdMs - held;
    }

    static const char* name(State s)
    {
        switch (s)
        {
            case State::SAFE:  return "safe";
            case State::READY: return "ready";
            case State::HOLD:  return "hold";
            case State::FIRE:  return "fire";
            case State::TEST:  return "test";
            case State::SPENT: return "spent";
        }
        return "?";
    }

    static const char* name(Cause c)
    {
        switch (c)
        {
            case Cause::NONE:     return "none";
            case Cause::SWITCH:   return "switch";
            case Cause::FAILSAFE: return "failsafe";
            case Cause::TEST:     return "test";
        }
        return "?";
    }

private:

    void fire(State s, Cause c, uint32_t nowMs)
    {
        state = s;
        lastCause = c;
        pulseStartMs = nowMs;
        fires++;
    }

    Settings settings;
    State state = State::SAFE;
    Cause lastCause = Cause::NONE;
    uint32_t pulseStartMs = 0;
    uint32_t holdStartMs = 0;
    uint32_t lostSinceMs = 0;
    bool linkWasLost = false;
    uint16_t fires = 0;
};
