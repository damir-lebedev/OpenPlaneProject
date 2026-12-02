#pragma once

// Остаток полёта честно (P17): хватит ли батареи долететь домой.
//
// Не «процент батареи», а запас сверх пути домой — сколько ещё можно лететь
// так, как летим сейчас, и всё равно вернуться GPS Rescue с батареей не ниже
// rth_energy_margin % ёмкости и банкой под нагрузкой не ниже
// vbat_min_cell_voltage. Считается по тому, что коптер уже знает о себе:
//   • ветер и сопротивление винтов — из фильтра ориентации (Attitude.h, kdrag);
//     неуверенность ветра считается встречной (лучше вернуться раньше);
//   • скорость домой — gps_rescue_ground_speed, но не быстрее, чем позволяет
//     gps_rescue_max_angle против ветра (сильный встречный — путь медленнее,
//     совсем сильный — домой не долететь: NO RETURN);
//   • ток — ток висения, выученный в полёте (ток × cos(наклон)^1.5, тяга
//     растёт как 1/cos, мощность — как тяга^1.5), пересчитанный на наклон
//     возврата; подъём до gps_rescue_return_alt — ×1.5, снижение — как висение;
//   • просадка — сопротивление батареи (BatteryHealth.h) и спад напряжения
//     без нагрузки на мА·ч, выученный с ARM: под током возврата в конце пути
//     банка должна остаться выше vbat_min_cell_voltage.
// Без датчика тока или без дома — ничего не утверждает (UNKNOWN).
//
// Чистая логика без Arduino; тесты — test/native/test_copter.

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

namespace copter
{
    enum class ReturnVerdict : uint8_t
    {
        UNKNOWN,     // нечем считать: нет дома, датчика тока, ещё учится
        OK,          // запас есть
        TURN,        // пора домой: запас кончился (RTH NOW)
        NO_RETURN,   // ветер сильнее, чем коптер может лететь против него
    };

    enum class ReturnLimit : uint8_t
    {
        NONE,
        CAPACITY,    // упирается в мА·ч (bat_capacity − rth_energy_margin %)
        VOLTAGE,     // упирается в просадку (vbat_min_cell_voltage под нагрузкой)
    };

    inline const char* returnVerdictName(ReturnVerdict v)
    {
        switch (v)
        {
            case ReturnVerdict::OK: return "OK";
            case ReturnVerdict::TURN: return "TURN";
            case ReturnVerdict::NO_RETURN: return "NORET";
            case ReturnVerdict::UNKNOWN:
            default: return "";
        }
    }

    // Что на OSD и в пульт при плохом вердикте (nullptr — молчать).
    inline const char* returnWarningText(ReturnVerdict v)
    {
        return v == ReturnVerdict::TURN ? "RTH NOW" : v == ReturnVerdict::NO_RETURN ? "NO RETURN" : nullptr;
    }

    struct ReturnBudgetSettings
    {
        float groundSpeed = 7.5f;       // gps_rescue_ground_speed, м/с
        float maxAngleDeg = 45.0f;      // gps_rescue_max_angle
        float returnAltM = 30.0f;       // gps_rescue_return_alt
        float ascendRate = 7.5f;        // gps_rescue_ascend_rate, м/с
        float descendRate = 1.5f;       // gps_rescue_descend_rate, м/с
        float minStartDistM = 15.0f;    // gps_rescue_min_start_dist: ближе — Rescue не летит, не предупреждаем
        float capacityMah = 0.0f;       // bat_capacity (0 — неизвестна: только по напряжению)
        float marginPct = 5.0f;         // rth_energy_margin: столько % ёмкости остаётся после посадки
        uint8_t cells = 0;              // банок (0 — по напряжению не считаем)
        float minCellVolts = 3.30f;     // vbat_min_cell_voltage
    };

    struct ReturnBudgetInput
    {
        bool armed = false;
        bool home = false;
        float homeDistM = 0.0f;
        float bearingHomeDeg = 0.0f;    // куда дом, 0 — север (по земле)
        float altAboveHomeM = 0.0f;
        float windN = 0.0f, windE = 0.0f;   // ветер (куда дует воздух), м/с
        float windSigma = 0.0f;         // неуверенность ветра, м/с
        float dragK = 0.0f;             // сопротивление винтов, 1/с (0 — неизвестно)
        float tiltDeg = 0.0f;           // наклон сейчас
        bool currentSensor = false;
        float amps = 0.0f, mahDrawn = 0.0f;
        float volts = 0.0f;             // пакет сейчас (под нагрузкой)
        float ohms = 0.0f;              // сопротивление пакета (0 — не измерено)
    };

    struct ReturnBudgetResult
    {
        ReturnVerdict verdict = ReturnVerdict::UNKNOWN;
        ReturnLimit limit = ReturnLimit::NONE;
        float homeSpeedMs = 0.0f;       // скорость домой по земле
        float airSpeedMs = 0.0f;        // скорость относительно воздуха на пути домой
        float hoverAmps = 0.0f;         // выученный ток висения
        float returnAmps = 0.0f;        // ток на пути домой
        float homeSeconds = 0.0f;       // подъём + путь + снижение
        float homeMah = 0.0f;           // столько уйдёт на возврат
        float reserveMah = 0.0f;        // сверх возврата (< 0 — уже не хватает)
        int32_t reserveSeconds = 0;     // reserveMah при нынешнем расходе
        float endCellVolts = 0.0f;      // банка под нагрузкой у дома (0 — неизвестно)
    };

    class ReturnBudget
    {
    public:
        static constexpr float LEARN_S = 5.0f;          // столько секунд полёта с током до первых выводов
        static constexpr float HOVER_TAU_S = 10.0f;     // усреднение тока висения
        static constexpr float AVG_TAU_S = 30.0f;       // средний расход для «сколько секунд»
        static constexpr float OCV_TAU_S = 3.0f;        // напряжение без нагрузки — сглаживание
        static constexpr float SLOPE_MIN_MAH = 150.0f;  // спад напряжения на мА·ч — после стольких
        static constexpr float WIND_SIGMA_MAX = 5.0f;   // больше неуверенности не добавляем
        static constexpr float CLIMB_FACTOR = 1.5f;     // ток подъёма к току висения
        static constexpr float MIN_HOME_SPEED = 1.0f;   // медленнее — «домой не долететь»
        static constexpr float CONFIRM_S = 2.0f;        // плохой вердикт держится столько — тогда показываем
        static constexpr float CLEAR_S = 10.0f;         // TURN снимается, когда запас снова больше

        void reset()
        {
            r = ReturnBudgetResult();
            learnS = 0.0f;
            hover = avgAmps = 0.0f;
            ocv = ocvStart = 0.0f;
            ocvSeen = false;
            badS = 0.0f;
            shown = ReturnVerdict::UNKNOWN;
        }

        const ReturnBudgetResult& update(const ReturnBudgetSettings& s, const ReturnBudgetInput& in, float dt)
        {
            if (!in.armed)
            {
                if (wasArmed) reset();
                wasArmed = false;
                return r;
            }
            wasArmed = true;
            learn(in, dt);
            compute(s, in);
            confirm(dt);
            return r;
        }

        const ReturnBudgetResult& result() const { return r; }
        ReturnVerdict verdict() const { return r.verdict; }

    private:
        static constexpr float G = 9.80665f;

        void learn(const ReturnBudgetInput& in, float dt)
        {
            if (!in.currentSensor || dt <= 0.0f) return;
            const float c = cosf(fminf(fabsf(in.tiltDeg), 80.0f) * 0.017453293f);
            const float hoverNow = in.amps * c * sqrtf(c);
            const bool first = learnS <= 0.0f;
            learnS += dt;
            hover = first ? hoverNow : hover + (hoverNow - hover) * fminf(1.0f, dt / HOVER_TAU_S);
            avgAmps = first ? in.amps : avgAmps + (in.amps - avgAmps) * fminf(1.0f, dt / AVG_TAU_S);
            const float ocvNow = in.volts + in.amps * in.ohms;
            if (in.volts > 0.0f)
            {
                if (!ocvSeen)
                {
                    ocv = ocvStart = ocvNow;
                    ocvSeen = true;
                }
                else
                {
                    ocv += (ocvNow - ocv) * fminf(1.0f, dt / OCV_TAU_S);
                }
            }
        }

        void compute(const ReturnBudgetSettings& s, const ReturnBudgetInput& in)
        {
            r.verdict = ReturnVerdict::UNKNOWN;
            r.limit = ReturnLimit::NONE;
            r.hoverAmps = hover;
            if (!in.home || !in.currentSensor || learnS < LEARN_S) return;

            // ---- скорость домой с ветром ----
            const float b = in.bearingHomeDeg * 0.017453293f;
            const float uN = cosf(b), uE = sinf(b);
            const float sig = fminf(fmaxf(in.windSigma, 0.0f), WIND_SIGMA_MAX);
            const float wN = in.windN - sig * uN, wE = in.windE - sig * uE;   // неуверенность — встречным
            const float along = wN * uN + wE * uE;    // попутная часть ветра
            const float cross = wN * uE - wE * uN;    // боковая
            const float tanMax = tanf(fminf(fmaxf(s.maxAngleDeg, 5.0f), 80.0f) * 0.017453293f);
            const float vaMax = in.dragK > 0.01f ? G * tanMax / in.dragK : 1e6f;
            float ground = fmaxf(s.groundSpeed, MIN_HOME_SPEED);
            float air = hypotf(ground - along, cross);
            if (air > vaMax)
            {
                const float rest = vaMax * vaMax - cross * cross;
                ground = rest > 0.0f ? along + sqrtf(rest) : 0.0f;
                air = vaMax;
            }
            r.homeSpeedMs = ground;
            r.airSpeedMs = air;
            if (ground < MIN_HOME_SPEED)
            {
                r.verdict = ReturnVerdict::NO_RETURN;
                r.homeSeconds = r.homeMah = 0.0f;
                r.reserveSeconds = 0;
                return;
            }

            // ---- ток и время ----
            const float tilt = in.dragK > 0.0f ? fminf(atanf(in.dragK * air / G), atanf(tanMax)) : 0.0f;
            const float ct = cosf(tilt);
            r.returnAmps = hover / (ct * sqrtf(ct));
            const float climbM = fmaxf(0.0f, s.returnAltM - in.altAboveHomeM);
            const float climbS = s.ascendRate > 0.1f ? climbM / s.ascendRate : 0.0f;
            const float cruiseS = in.homeDistM / ground;
            const float descentS = s.descendRate > 0.1f ? fmaxf(in.altAboveHomeM, s.returnAltM) / s.descendRate : 0.0f;
            r.homeSeconds = climbS + cruiseS + descentS;
            r.homeMah = (hover * CLIMB_FACTOR * climbS + r.returnAmps * cruiseS + hover * descentS) / 3.6f;

            // ---- запас: ёмкость и просадка ----
            bool any = false;
            float reserve = 0.0f;
            if (s.capacityMah > 0.0f)
            {
                reserve = s.capacityMah * (1.0f - s.marginPct * 0.01f) - in.mahDrawn - r.homeMah;
                r.limit = ReturnLimit::CAPACITY;
                any = true;
            }
            r.endCellVolts = 0.0f;
            if (s.cells > 0 && ocvSeen && in.mahDrawn >= SLOPE_MIN_MAH)
            {
                const float slope = fmaxf(ocvStart - ocv, 0.0f) / in.mahDrawn;   // В на мА·ч
                const float loaded = ocv - r.returnAmps * in.ohms;               // под током возврата сейчас
                r.endCellVolts = (loaded - slope * r.homeMah) / s.cells;
                if (slope > 1e-6f)
                {
                    const float vReserve = (loaded - s.cells * s.minCellVolts) / slope - r.homeMah;
                    if (!any || vReserve < reserve)
                    {
                        reserve = vReserve;
                        r.limit = ReturnLimit::VOLTAGE;
                    }
                    any = true;
                }
                else if (r.endCellVolts < s.minCellVolts)
                {
                    // спада ещё не видно, но под током возврата уже ниже нижней — запаса нет
                    reserve = fminf(any ? reserve : 0.0f, -1.0f);
                    r.limit = ReturnLimit::VOLTAGE;
                    any = true;
                }
            }
            if (!any) return;
            r.reserveMah = reserve;
            const float rate = fmaxf(avgAmps, 0.5f);
            r.reserveSeconds = static_cast<int32_t>(lroundf(reserve * 3.6f / rate));
            r.verdict = reserve < 0.0f && in.homeDistM >= s.minStartDistM ? ReturnVerdict::TURN : ReturnVerdict::OK;
        }

        // Плохой вердикт — только если держится CONFIRM_S; TURN снимается с запасом CLEAR_S.
        void confirm(float dt)
        {
            const ReturnVerdict raw = r.verdict;
            const bool bad = raw == ReturnVerdict::TURN || raw == ReturnVerdict::NO_RETURN;
            if (bad)
            {
                badS += dt;
                if (badS >= CONFIRM_S) shown = raw;
            }
            else
            {
                badS = 0.0f;
                // запас вернулся, но совсем чуть-чуть — RTH NOW не снимаем (не мигать на границе)
                const bool hold = shown == ReturnVerdict::TURN && raw == ReturnVerdict::OK &&
                                  r.reserveSeconds < static_cast<int32_t>(CLEAR_S);
                if (!hold) shown = raw;
            }
            const bool shownBad = shown == ReturnVerdict::TURN || shown == ReturnVerdict::NO_RETURN;
            r.verdict = shownBad ? shown : bad ? ReturnVerdict::OK : raw;   // плохое, но ещё не подтверждено, — OK
        }

        ReturnBudgetResult r;
        float learnS = 0.0f;
        float hover = 0.0f, avgAmps = 0.0f;
        float ocv = 0.0f, ocvStart = 0.0f;
        bool ocvSeen = false;
        float badS = 0.0f;
        ReturnVerdict shown = ReturnVerdict::UNKNOWN;
        bool wasArmed = false;
    };

    // «+мм:сс» / «-мм:сс» — запас в секундах, как на OSD (⌂+03:20).
    inline void formatReserve(char* out, size_t size, int32_t seconds)
    {
        const uint32_t a = static_cast<uint32_t>(seconds < 0 ? -seconds : seconds);
        snprintf(out, size, "%c%02lu:%02lu", seconds < 0 ? '-' : '+', static_cast<unsigned long>(a / 60 % 100),
                 static_cast<unsigned long>(a % 60));
    }

    // Запас до дома за полёт (P17b) — для чёрного ящика: смены вердикта
    // событием («запас до дома: RTH NOW …») и наименьший запас за полёт
    // (событием при DISARM; Studio кладёт его в журнал пилота). Сброс — при ARM.
    class ReturnFlightLog
    {
    public:
        // Каждый такт ящика. true — вердикт сменился, в text — событие.
        bool update(bool armed, const ReturnBudgetResult& r, char* text, size_t size)
        {
            if (armed && !wasArmed)
            {
                last = ReturnVerdict::UNKNOWN;
                minValid = false;
                minS = 0;
                minMah = 0.0f;
                turns = 0;
            }
            wasArmed = armed;
            if (!armed) return false;
            if (r.verdict == ReturnVerdict::OK || r.verdict == ReturnVerdict::TURN)
            {
                if (!minValid || r.reserveSeconds < minS)
                {
                    minS = r.reserveSeconds;
                    minMah = r.reserveMah;
                }
                minValid = true;
            }
            const ReturnVerdict was = last;
            if (r.verdict == was) return false;
            last = r.verdict;
            char t[12];
            switch (r.verdict)
            {
                case ReturnVerdict::TURN:
                    ++turns;
                    formatReserve(t, sizeof(t), r.reserveSeconds);
                    snprintf(text, size, "запас до дома: RTH NOW %s — не хватает %.0f мА·ч, на возврат %.0f мА·ч за %.0f с (%s)", t,
                             static_cast<double>(-r.reserveMah), static_cast<double>(r.homeMah), static_cast<double>(r.homeSeconds),
                             r.limit == ReturnLimit::VOLTAGE ? "просадка" : "ёмкость");
                    return true;
                case ReturnVerdict::NO_RETURN:
                    ++turns;
                    snprintf(text, size, "запас до дома: NO RETURN — против ветра не долететь (%.1f м/с относительно воздуха)",
                             static_cast<double>(r.airSpeedMs));
                    return true;
                case ReturnVerdict::OK:
                    if (was != ReturnVerdict::TURN && was != ReturnVerdict::NO_RETURN) return false;
                    formatReserve(t, sizeof(t), r.reserveSeconds);
                    snprintf(text, size, "запас до дома: снова есть %s", t);
                    return true;
                case ReturnVerdict::UNKNOWN:
                default:
                    return false;
            }
        }

        // Итог полёта для события при DISARM; false — запас ни разу не считался.
        bool summary(char* text, size_t size) const
        {
            if (!minValid) return false;
            char t[12];
            formatReserve(t, sizeof(t), minS);
            snprintf(text, size, "запас до дома: наименьший %s (%.0f мА·ч), RTH NOW: %u", t, static_cast<double>(minMah),
                     static_cast<unsigned>(turns));
            return true;
        }

        bool hasMin() const { return minValid; }
        int32_t minReserveSeconds() const { return minS; }
        float minReserveMah() const { return minMah; }
        uint16_t turnCount() const { return turns; }

    private:
        ReturnVerdict last = ReturnVerdict::UNKNOWN;
        bool wasArmed = false;
        bool minValid = false;
        int32_t minS = 0;
        float minMah = 0.0f;
        uint16_t turns = 0;
    };
}
