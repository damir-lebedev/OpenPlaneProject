#pragma once
#include <math.h>
#include <stdint.h>

// ============================================================
// Внутреннее сопротивление батареи в полёте (P14) — по тому, насколько
// напряжение проседает, когда растёт ток: V = E − R·I.
//
// Оба сигнала сырые (до фильтров показа BF — у них разные периоды, и
// просадка по ним считалась бы неверно), сначала одинаковый короткий ФНЧ
// (PREFILTER_S) — шум АЦП и ШИМ, затем «скользящая» регрессия по окну
// WINDOW_S (экспоненциальные среднее, дисперсия I и ковариация I·V):
//   R(окно) = −cov(I, V) / var(I).
// ЭДС E за окно почти не меняется (разряд — минуты), поэтому её медленный
// уход в наклон не попадает. Окно учитывается, только когда ток в нём
// заметно гулял (σ(I) ≥ MIN_SIGMA_A — стики двигались), и в итог за полёт
// идёт с весом var(I)·dt: резкий газ значит больше, чем ровное висение.
// Окно в секунды — значит, сопротивление «секундное» (омическое плюс
// быстрая поляризация): больше, чем у тестера заряда на 1 кГц, зато
// одинаково от полёта к полёту — для износа важен рост, а не абсолют.
//
// Новое подключение батареи — reset() (BatteryMonitor). Без Arduino.
// ============================================================

namespace copter
{
    class BatteryResistance
    {
    public:
        static constexpr float PREFILTER_S = 0.05f;
        static constexpr float WINDOW_S = 3.0f;
        static constexpr float MIN_SIGMA_A = 3.0f;
        static constexpr float MAX_OHMS = 0.5f;           // больше — помеха, а не батарея
        static constexpr float MIN_EXCITED_S = 5.0f;       // столько секунд «с газом» — оценке верим

        void reset() { *this = BatteryResistance(); }

        // volts, amps — сырые (без фильтров показа), dt — с.
        void update(float volts, float amps, float dt)
        {
            if (!(dt > 0.0f) || !(volts > 0.5f) || !(amps >= 0.0f)) return;
            if (!started)
            {
                v = mV = volts;
                a = mI = amps;
                started = true;
                return;
            }
            const float kp = fminf(1.0f, dt / PREFILTER_S);
            v += (volts - v) * kp;
            a += (amps - a) * kp;
            // экспоненциальные среднее, дисперсия и ковариация по отклонениям
            // (без I² − mI²: при 100 А float терял бы точность)
            const float kw = fminf(1.0f, dt / WINDOW_S);
            const float dI = a - mI;
            const float dV = v - mV;
            mI += dI * kw;
            mV += dV * kw;
            varI = (1.0f - kw) * (varI + kw * dI * dI);
            covIV = (1.0f - kw) * (covIV + kw * dI * dV);
            const float var = varI;
            if (var < MIN_SIGMA_A * MIN_SIGMA_A) return;
            const float r = -covIV / var;
            if (!(r > 0.0f) || r > MAX_OHMS) return;
            sumW += var * dt;
            sumWR += var * dt * r;
            excited += dt;
        }

        bool valid() const { return excited >= MIN_EXCITED_S && sumW > 0.0f; }
        // Сопротивление за всё время с подключения, Ом (0 — ещё не знаем).
        float ohms() const { return valid() ? sumWR / sumW : 0.0f; }
        // Сколько секунд ток гулял достаточно для оценки.
        float excitedSeconds() const { return excited; }

    private:
        bool started = false;
        float v = 0.0f, a = 0.0f;
        float mI = 0.0f, mV = 0.0f, varI = 0.0f, covIV = 0.0f;
        float sumW = 0.0f, sumWR = 0.0f, excited = 0.0f;
    };
}
