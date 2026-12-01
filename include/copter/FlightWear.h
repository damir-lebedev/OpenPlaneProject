#pragma once
#include <math.h>
#include <stdint.h>

// ============================================================
// P15 · Износ за полёт для ТО: вибрации и нагрев регуляторов.
//
// Вибрации — среднеквадратичная разница сырого гироскопа и
// отфильтрованного (то, что срезали фильтры: шум моторов, разбитые
// винты, погнутые валы, разболтанная рама), °/с, за время в ARM на
// каждом такте цикла. Абсолют зависит от рамы и фильтров — Studio
// сравнивает полёты одного борта: рост от первых полётов = пора
// смотреть винты и моторы.
//
// Температура регуляторов — наибольшая за полёт по проводу TLM или
// EDT (-1 — регуляторы температуру не сообщают).
//
// При DISARM чёрный ящик пишет событие «ТО: вибрации … °/с, регуляторы
// до … °C» — его разбирает журнал пилота Studio (core/maintenance.ts).
// ============================================================

namespace copter
{
    class FlightWear
    {
    public:
        // ARM: новый полёт
        void reset()
        {
            sumSq = 0.0;
            block = 0.0f;
            samples = 0;
            peakC = -1;
        }

        // такт в ARM: сырой и отфильтрованный гироскоп, °/с
        void addGyro(const float raw[3], const float filtered[3])
        {
            float s = 0.0f;
            for (uint8_t a = 0; a < 3; ++a)
            {
                const float d = raw[a] - filtered[a];
                if (!isfinite(d)) return;
                s += d * d;
            }
            // float — по блокам (у F4 нет double в железе), блоки — в double
            block += s;
            if ((++samples & (BLOCK - 1)) == 0)
            {
                sumSq += block;
                block = 0.0f;
            }
        }

        // температура регуляторов (наибольшая из моторов), °C; <0 — нет данных
        void addEscTemperature(int16_t c)
        {
            if (c >= 0 && c > peakC) peakC = c;
        }

        bool hasVibration() const { return samples >= MIN_SAMPLES; }
        // °/с: длина вектора разницы по трём осям, среднеквадратичная
        float vibrationDps() const { return samples ? static_cast<float>(sqrt((sumSq + block) / samples)) : 0.0f; }
        bool hasEscTemperature() const { return peakC >= 0; }
        int16_t escTemperatureC() const { return peakC; }
        uint32_t sampleCount() const { return samples; }

        // меньше — полёт слишком короткий (ARM на столе), вибрации не пишем
        static constexpr uint32_t MIN_SAMPLES = 500;

    private:
        static constexpr uint32_t BLOCK = 1024;
        double sumSq = 0.0;
        float block = 0.0f;
        uint32_t samples = 0;
        int16_t peakC = -1;
    };
}
