#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "copter/CrsfMsp.h"
#include "copter/RxTelemetry.h"

// ============================================================
// 115b · Телеметрия и MSP по GHST (ImmersionRC Ghost) — в пульт тем же
// проводом, что и каналы (полудуплекс, 420000 бод). Ответ полётник шлёт в
// окне 1–2 мс после целого кадра от приёмника (RcReceiver::ghstReplyDue),
// по одному кадру за окно.
//
// Кадр (по открытому описанию протокола Ghost): адрес приёмника 0x89,
// длина 12 (тип + 10 байт + CRC), тип, 10 байт данных, CRC8 DVB-S2 по типу
// и данным (как у CRSF). Многобайтные поля — младшим байтом вперёд.
//   0x23 батарея: напряжение u16 (10 мВ; ячейка при report_cell_voltage),
//        ток u16 (10 мА), израсходовано u16 (10 мА·ч), напряжение приёмника
//        u8 (0 — заполняет сам Ghost), флаги (бит 0 — DISARMED), 2 × 0;
//   0x25 GPS-1: широта и долгота i32 (градусы × 1e7), высота i16 (м);
//   0x26 GPS-2: скорость u16 (см/с), курс u16 (° × 10), спутники u8,
//        до дома u16 (по 10 м), на дом u16 (°), флаги (бит 0 — фикс, бит 1 —
//        дом записан);
//   0x27 курс и высота: курс i16 (° × 10), высота i16 (м от ARM),
//        вариометр i8 (см/с, ±127 — как пишет BF), 4 × 0, флаги (бит 0 —
//        курс, 1 — высота, 2 — вариометр);
//   0x28 ответ MSP: 6 байт куска (байт состояния + 5 байт данных, как у
//        CRSF — copter::MspChunks), остальное нули.
// Запрос MSP с пульта — кадры 0x21 (ждёт ответ) и 0x22 (запись) с адресом
// полётника 0x82: 10 байт куска (состояние + данные).
//
// По кругу: батарея, GPS-1, GPS-2, курс/высота (GPS — только с координатами);
// ответ MSP — вне очереди. Без Arduino — тесты на ПК (test_copter).
// ============================================================

namespace copter
{
    namespace ghst
    {
        constexpr uint8_t ADDRESS_RX = 0x89;
        constexpr uint8_t ADDRESS_FC = 0x82;
        constexpr uint8_t FRAME_PACK = 0x23;
        constexpr uint8_t FRAME_GPS_PRIMARY = 0x25;
        constexpr uint8_t FRAME_GPS_SECONDARY = 0x26;
        constexpr uint8_t FRAME_MAGBARO = 0x27;
        constexpr uint8_t FRAME_MSP_RESP = 0x28;
        constexpr uint8_t FRAME_MSP_REQ = 0x21;
        constexpr uint8_t FRAME_MSP_WRITE = 0x22;
        constexpr uint8_t PAYLOAD = 10;
        constexpr uint8_t FRAME = PAYLOAD + 4;   // адрес, длина, тип, данные, CRC
        constexpr uint8_t MSP_CHUNK_OUT = 6;     // кусок ответа: состояние + 5 байт

        // Обёртка: адрес, длина, тип, данные (уже в out + 3), CRC.
        inline uint8_t seal(uint8_t type, uint8_t* out)
        {
            out[0] = ADDRESS_RX;
            out[1] = PAYLOAD + 2;
            out[2] = type;
            out[FRAME - 1] = crsfCrc(out + 2, PAYLOAD + 1);
            return FRAME;
        }

        inline void put16(uint8_t* p, int32_t v)
        {
            p[0] = static_cast<uint8_t>(v);
            p[1] = static_cast<uint8_t>(v >> 8);
        }

        inline void put32(uint8_t* p, int32_t v)
        {
            put16(p, v);
            put16(p + 2, v >> 16);
        }

        inline int32_t clampi(float v, int32_t lo, int32_t hi)
        {
            const long r = lroundf(v);
            return r < lo ? lo : r > hi ? hi : static_cast<int32_t>(r);
        }
    }

    // Что ещё нужно Ghost сверх общего снимка пульта.
    struct GhstTelemetryData : RxTelemetryData
    {
        bool cellVoltage = false;   // report_cell_voltage: напряжение ячейки вместо батареи
        float homeBearingDeg = 0.0f;
        bool hasMag = false;        // курс с компаса
        bool hasBaro = false;
    };

    class GhstTelemetry
    {
    public:
        static constexpr uint8_t MAX_FRAME = ghst::FRAME;
        static constexpr uint8_t KINDS = 4;

        // Следующий кадр по кругу в out; длина (0 — нечего слать).
        uint8_t next(const GhstTelemetryData& d, uint8_t* out)
        {
            for (uint8_t tries = 0; tries < KINDS; ++tries)
            {
                const uint8_t kind = turn;
                turn = static_cast<uint8_t>((turn + 1) % KINDS);
                const uint8_t n = build(kind, d, out);
                if (n) return n;
            }
            return 0;
        }

        static uint8_t build(uint8_t kind, const GhstTelemetryData& d, uint8_t* out)
        {
            using namespace ghst;
            uint8_t* p = out + 3;
            memset(p, 0, PAYLOAD);
            switch (kind)
            {
                case 0:
                {
                    const float v = d.cellVoltage ? d.cellVolts : d.volts;
                    put16(p, clampi(v * 100.0f, 0, 65535));
                    put16(p + 2, clampi(d.amps * 100.0f, 0, 65535));
                    put16(p + 4, clampi(d.mahDrawn / 10.0f, 0, 65535));
                    p[7] = d.armed ? 0 : 0x01;
                    return seal(FRAME_PACK, out);
                }
                case 1:
                    if (!d.gps) return 0;
                    put32(p, static_cast<int32_t>(llround(d.latitude * 1e7)));
                    put32(p + 4, static_cast<int32_t>(llround(d.longitude * 1e7)));
                    put16(p + 8, clampi(d.altitudeM, -32768, 32767));
                    return seal(FRAME_GPS_PRIMARY, out);
                case 2:
                {
                    if (!d.gps) return 0;
                    put16(p, clampi(d.speedMs * 100.0f, 0, 65535));
                    put16(p + 2, clampi(wrap360(d.courseDeg) * 10.0f, 0, 3599));
                    p[4] = d.satellites;
                    put16(p + 5, d.homeSet ? clampi(d.homeDistM / 10.0f, 0, 65535) : 0);
                    put16(p + 7, d.homeSet ? clampi(wrap360(d.homeBearingDeg), 0, 359) : 0);
                    p[9] = static_cast<uint8_t>((d.satellites > 0 ? 0x01 : 0) | (d.homeSet ? 0x02 : 0));
                    return seal(FRAME_GPS_SECONDARY, out);
                }
                case 3:
                {
                    if (!d.hasMag && !d.hasBaro) return 0;
                    if (d.hasMag) put16(p, clampi(wrap360(d.yawDeg) * 10.0f, 0, 3599));
                    if (d.hasBaro)
                    {
                        put16(p + 2, clampi(d.heightM, -32768, 32767));
                        p[4] = static_cast<uint8_t>(static_cast<int8_t>(clampi(d.climbMs * 100.0f, -127, 127)));
                    }
                    p[9] = static_cast<uint8_t>((d.hasMag ? 0x01 : 0) | (d.hasBaro ? 0x06 : 0));
                    return seal(FRAME_MAGBARO, out);
                }
                default:
                    return 0;
            }
        }

        static float wrap360(float deg)
        {
            float r = fmodf(deg, 360.0f);
            return r < 0.0f ? r + 360.0f : r;
        }

    private:
        uint8_t turn = 0;
    };

    // MSP по GHST: тот же разбор кусков, что у CRSF, другая обёртка кадра.
    // Буферы (≈1 КБ) — чужие: CRSF и GHST вместе не работают, склейка даёт
    // тот же CrsfMsp (на F405 RAM на счету).
    class GhstMsp
    {
    public:
        static constexpr uint8_t MAX_FRAME = ghst::FRAME;

        explicit GhstMsp(MspChunks& chunks) : core(chunks) {}

        MspChunks& chunks() { return core; }

        // Кадр от приёмника целиком (CRC уже проверена GhstParser).
        bool feed(const uint8_t* frame, uint8_t length)
        {
            using namespace ghst;
            if (length < 5 || frame[0] != ADDRESS_FC) return false;
            const uint8_t type = frame[2];
            if (type != FRAME_MSP_REQ && type != FRAME_MSP_WRITE) return false;
            return core.feedChunk(frame + 3, static_cast<uint8_t>(length - 4), type == FRAME_MSP_WRITE);
        }

        // Следующий кусок ответа — кадр 0x28 в out; длина (0 — нечего слать).
        uint8_t next(uint8_t* out)
        {
            using namespace ghst;
            memset(out + 3, 0, PAYLOAD);
            if (!core.nextChunk(out + 3, MSP_CHUNK_OUT)) return 0;
            return seal(FRAME_MSP_RESP, out);
        }

    private:
        MspChunks& core;
    };
}
