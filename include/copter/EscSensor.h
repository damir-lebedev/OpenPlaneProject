#pragma once
#include <stdint.h>

// ============================================================
// 092 · Телеметрия регуляторов по проводу TLM (KISS / BLHeli_32 / AM32):
// регулятор отвечает по UART 115200 8N1 кадром из 10 байт, когда в его
// кадре DShot стоит бит телеметрии. Провода TLM всех регуляторов
// соединены и идут на RX одного UART (serial_esc_uart), поэтому опрос —
// по одному мотору за такт: запрос -> ответ до следующего такта ->
// следующий мотор (как в BF: задача 100 Гц, 4 мотора — каждый за 40 мс).
//
// Кадр: [0] °C, [1..2] В x0.01, [3..4] А x0.01, [5..6] мА·ч,
// [7..8] eRPM / 100, [9] CRC8 (полином 0x07, как у KISS) — по
// документации KISS и BLHeli_32. Логика без железа — тесты на ПК.
// ============================================================

namespace copter
{
    namespace escsensor
    {
        constexpr uint8_t FRAME_SIZE = 10;
        constexpr uint32_t BAUD = 115200;

        inline uint8_t crc8(const uint8_t* data, uint8_t length)
        {
            uint8_t crc = 0;
            for (uint8_t i = 0; i < length; ++i)
            {
                crc ^= data[i];
                for (uint8_t b = 0; b < 8; ++b) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
            }
            return crc;
        }
    }

    // Ответ одного регулятора.
    struct EscSensorFrame
    {
        int16_t temperatureC = 0;
        float volts = 0.0f;
        float amps = 0.0f;
        uint16_t mah = 0;
        uint32_t erpm = 0;
    };

    // Сборщик кадра из байтов. Байты, пришедшие не в ответ (помеха,
    // хвост прошлого кадра), сбрасываются reset() перед каждым запросом.
    class EscSensorParser
    {
    public:
        void reset() { count = 0; }

        // true — собран кадр с верной CRC (он в frame()).
        bool feed(uint8_t byte)
        {
            if (count >= escsensor::FRAME_SIZE) count = 0;
            buf[count++] = byte;
            if (count < escsensor::FRAME_SIZE) return false;
            if (escsensor::crc8(buf, escsensor::FRAME_SIZE - 1) != buf[escsensor::FRAME_SIZE - 1])
            {
                ++crcErrors;
                // сдвиг на байт: вдруг начало кадра было позже
                for (uint8_t i = 1; i < escsensor::FRAME_SIZE; ++i) buf[i - 1] = buf[i];
                count = escsensor::FRAME_SIZE - 1;
                return false;
            }
            last.temperatureC = buf[0];
            last.volts = static_cast<float>((buf[1] << 8) | buf[2]) * 0.01f;
            last.amps = static_cast<float>((buf[3] << 8) | buf[4]) * 0.01f;
            last.mah = static_cast<uint16_t>((buf[5] << 8) | buf[6]);
            last.erpm = static_cast<uint32_t>((buf[7] << 8) | buf[8]) * 100u;
            count = 0;
            return true;
        }

        const EscSensorFrame& frame() const { return last; }
        uint32_t crcErrorCount() const { return crcErrors; }

    private:
        uint8_t buf[escsensor::FRAME_SIZE] = {};
        uint8_t count = 0;
        uint32_t crcErrors = 0;
        EscSensorFrame last;
    };

    // Опрос регуляторов по очереди и последние ответы по моторам.
    // Порядок в такте: feed() всех пришедших байтов, затем tick() — он
    // закрывает прошлый запрос и говорит, какому мотору поставить бит
    // телеметрии в следующем кадре DShot.
    class EscSensor
    {
    public:
        static constexpr uint8_t MAX_MOTORS = 8;
        static constexpr uint32_t BOOT_MS = 5000;    // регуляторы грузятся (как ESC_BOOTTIME в BF)
        static constexpr uint32_t STALE_MS = 1000;   // ответ старше — значения нет

        struct Motor
        {
            EscSensorFrame data;
            bool seen = false;
            uint32_t atMs = 0;
            uint32_t frames = 0;
            uint32_t misses = 0;   // запрос без ответа
        };

        // motors — моторы рамы (0 — опрос выключен), currentOffsetA —
        // esc_sensor_current_offset: добавка к общему току.
        void configure(uint8_t motorCount, float currentOffsetA)
        {
            motors = motorCount > MAX_MOTORS ? MAX_MOTORS : motorCount;
            offsetA = currentOffsetA;
            pending = -1;
            next = 0;
            started = false;
            parser.reset();
        }

        bool enabled() const { return motors > 0; }
        uint8_t motorCount() const { return motors; }

        void feed(uint8_t byte)
        {
            if (pending < 0) return;   // никого не спрашивали — шум
            if (parser.feed(byte))
            {
                Motor& m = slot[pending];
                m.data = parser.frame();
                m.seen = true;
                m.atMs = nowMs;
                ++m.frames;
                answered = true;
            }
        }

        // Такт опроса; номер мотора для бита телеметрии, −1 — никому.
        int8_t tick(uint32_t now)
        {
            nowMs = now;
            if (!motors) return -1;
            if (!started)
            {
                started = true;
                startMs = now;
            }
            if (now - startMs < BOOT_MS) return -1;
            if (pending >= 0 && !answered) ++slot[pending].misses;
            pending = static_cast<int8_t>(next);
            next = static_cast<uint8_t>((next + 1) % motors);
            answered = false;
            parser.reset();
            return pending;
        }

        const Motor& motor(uint8_t i) const { return slot[i < MAX_MOTORS ? i : 0]; }
        bool fresh(uint8_t i) const
        {
            return i < motors && slot[i].seen && nowMs - slot[i].atMs <= STALE_MS;
        }
        uint8_t freshCount() const
        {
            uint8_t n = 0;
            for (uint8_t i = 0; i < motors; ++i) n += fresh(i) ? 1 : 0;
            return n;
        }
        // Отвечают все моторы рамы — общий ток и напряжение верны.
        bool allFresh() const { return motors > 0 && freshCount() == motors; }

        // Общие значения (как ESC_SENSOR_COMBINED в BF): ток и расход — сумма,
        // напряжение и обороты — среднее, температура — наибольшая. −1 — нет данных.
        float totalAmps() const
        {
            if (!freshCount()) return -1.0f;
            float a = offsetA;
            for (uint8_t i = 0; i < motors; ++i) a += fresh(i) ? slot[i].data.amps : 0.0f;
            return a;
        }
        float maxAmps() const
        {
            float a = -1.0f;
            for (uint8_t i = 0; i < motors; ++i)
                if (fresh(i) && slot[i].data.amps > a) a = slot[i].data.amps;
            return a;
        }
        float averageVolts() const
        {
            const uint8_t n = freshCount();
            if (!n) return -1.0f;
            float v = 0.0f;
            for (uint8_t i = 0; i < motors; ++i) v += fresh(i) ? slot[i].data.volts : 0.0f;
            return v / n;
        }
        int16_t maxTemperatureC() const
        {
            int16_t t = -1;
            for (uint8_t i = 0; i < motors; ++i)
                if (fresh(i) && slot[i].data.temperatureC > t) t = slot[i].data.temperatureC;
            return t;
        }
        uint32_t totalMah() const
        {
            uint32_t mah = 0;
            for (uint8_t i = 0; i < motors; ++i) mah += slot[i].seen ? slot[i].data.mah : 0u;
            return mah;
        }
        // Доля запросов без ответа, % (для консоли).
        float missPercent(uint8_t i) const
        {
            const Motor& m = motor(i);
            const uint32_t all = m.frames + m.misses;
            return all ? 100.0f * static_cast<float>(m.misses) / static_cast<float>(all) : 0.0f;
        }
        uint32_t crcErrors() const { return parser.crcErrorCount(); }

    private:
        Motor slot[MAX_MOTORS];
        EscSensorParser parser;
        uint8_t motors = 0;
        uint8_t next = 0;
        int8_t pending = -1;
        bool answered = false;
        bool started = false;
        uint32_t startMs = 0;
        uint32_t nowMs = 0;
        float offsetA = 0.0f;
    };
}
