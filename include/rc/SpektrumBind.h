#pragma once
#include <stdint.h>

#include "config/Config.h"

// ============================================================
// Привязка спутника Spektrum с полётника (spektrum_sat_bind, как в BF)
//
// Спутник входит в привязку, если в первые ~200 мс после подачи питания
// на его проводе данных — серия спадов: 3 — DSM2 22 мс, 5 — DSM2 11 мс,
// 7 — DSMX 22 мс, 9 — DSMX 11 мс (чётные — то же с «внутренним»
// режимом). Поэтому только при включении питания (не после
// перезагрузки: спутник уже работает) и раньше всего остального:
// склейка держит число импульсов отдельным ключом во флеше (настройки
// грузятся позже окна). У SRXL2 импульсов нет — команда по проводу
// (Srxl2Parser::requestBind), когда угодно.
// Без Arduino — тесты на ПК (test_rc).
// ============================================================

namespace rc
{
    constexpr const char* BIND_STORE_SPACE = "rx";
    constexpr const char* BIND_STORE_KEY = "satbind";
    constexpr uint32_t BIND_PULSE_US = 120;   // спад и подъём — по 120 мкс

    // Сколько импульсов слать спутнику при включении (0 — не слать).
    inline uint8_t satBindPulses(Config::RxProtocol protocol, uint8_t setting)
    {
        const bool satellite = protocol == Config::RxProtocol::SPEK1024 || protocol == Config::RxProtocol::SPEK2048;
        return satellite && setting >= 2 && setting <= 10 ? setting : 0;
    }

    // Серия: линия в 1, затем pulses раз 0 и снова 1 (write(уровень), wait(мкс)).
    template <class Write, class Wait>
    void sendBindPulses(uint8_t pulses, Write write, Wait wait)
    {
        write(true);
        wait(BIND_PULSE_US);
        for (uint8_t i = 0; i < pulses; ++i)
        {
            write(false);
            wait(BIND_PULSE_US);
            write(true);
            wait(BIND_PULSE_US);
        }
    }
}
