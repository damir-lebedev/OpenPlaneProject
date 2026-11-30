#pragma once
#include <Arduino.h>

#include <string.h>

#include "rc/CrsfParser.h"
#include "rc/Packed11.h"

// ============================================================
// РАЗБОР GHST (ImmersionRC Ghost: приёмники Atto, Zepto, Hybrid)
//
// 420000 бод 8N1. Кадр — как у CRSF, но короче и с другим адресом:
//   [адрес 0x82][длина][тип][данные][CRC8]
//   длина — тип + данные + CRC (у кадров каналов 12: тип, 10 байт, CRC);
//   CRC8 — тот же полином 0xD5, по типу и данным (CrsfParser::crc8).
// Кадры каналов (0x10…0x13) несут 4 основных канала по 12 бит
// (6 байт, младшие биты первыми) и 4 байта «хвоста»:
//   0x10 — каналы 5–8, 0x11 — 9–12, 0x12 — 13–16 (по 8 бит);
//   0x13 — статистика связи: LQ (%), RSSI (−dBm), протокол, мощность.
// Шкала: 12 бит 0…4096 → 988…2012 мкс (центр 2048 = 1500),
//        8 бит 0…256 → 988…2012 мкс (центр 128 = 1500).
// 115b: кадры 0x30…0x33 (новые прошивки Ghost) — та же раскладка и шкала,
// что у 0x10…0x13; в статистике ещё режим радио (Normal, Race, Long Range…)
// — телеметрия в пульт идёт только в режимах, где у Ghost есть обратный канал.
// MSP с пульта (0x21 — запрос с ответом, 0x22 — запись) — в очередь
// takeMsp(), ответ — copter/GhstTelemetry.h.
// Любой целый кадр нам открывает окно ответа (takeFrameEnd): телеметрию
// полётник шлёт тем же проводом через 1–2 мс после него.
//
// Каналы готовы, только когда пришёл хотя бы один кадр с каналами 5–8:
// без него AUX (ARM, режимы) лежали бы в 1500 «по умолчанию».
// Потеря связи: Ghost перестаёт слать кадры (таймаут в RcReceiver) или
// LQ в статистике падает до 0 — failsafe().
// ============================================================

class GhstParser
{
public:
    static constexpr uint8_t ADDRESS_FLIGHT_CONTROLLER = 0x82;
    static constexpr uint8_t TYPE_CHANNELS_5TO8 = 0x10;
    static constexpr uint8_t TYPE_CHANNELS_9TO12 = 0x11;
    static constexpr uint8_t TYPE_CHANNELS_13TO16 = 0x12;
    static constexpr uint8_t TYPE_CHANNELS_RSSI = 0x13;
    static constexpr uint8_t TYPE_CHANNELS12_5TO8 = 0x30;
    static constexpr uint8_t TYPE_CHANNELS12_RSSI = 0x33;
    static constexpr uint8_t TYPE_MSP_REQ = 0x21;
    static constexpr uint8_t TYPE_MSP_WRITE = 0x22;
    // Режимы радио Ghost (байт 3 статистики), у которых есть телеметрия.
    static constexpr uint8_t RF_NORMAL = 0x05, RF_RACE = 0x06, RF_LONGRANGE = 0x08, RF_RACE250 = 0x0A;
    static constexpr uint8_t MSP_QUEUE = 4;
    static constexpr uint8_t RC_PAYLOAD = 10;
    static constexpr uint8_t MAX_FRAME = 16;             // адрес + длина + 14
    static constexpr uint8_t CHANNELS = Packed11::CHANNELS;

    GhstParser()
    {
        for (uint8_t i = 0; i < CHANNELS; ++i) channels[i] = 1500;
    }

    // Байт из UART; true — пришли каналы (кадр 0x10…0x13 с верной CRC).
    bool feed(uint8_t value)
    {
        if (index == 0)
        {
            if (value == ADDRESS_FLIGHT_CONTROLLER) frame[index++] = value;
            return false;
        }

        if (index == 1)
        {
            if (value < 2 || value > MAX_FRAME - 2)
            {
                index = (value == ADDRESS_FLIGHT_CONTROLLER) ? 1 : 0;
                return false;
            }
            frame[index++] = value;
            return false;
        }

        frame[index++] = value;
        if (index < frame[1] + 2) return false;

        index = 0;
        return decode() && auxSeen;
    }

    const uint16_t* values() const { return channels; }

    // 12 бит → мкс (0 → 988, 2048 → 1500, 4096 → 2012).
    static uint16_t fromWide(uint16_t raw) { return static_cast<uint16_t>(988 + raw / 4); }

    // 8 бит → мкс (0 → 988, 128 → 1500, 255 → 2008).
    static uint16_t fromNarrow(uint8_t raw) { return static_cast<uint16_t>(988 + raw * 4); }

    bool failsafe() const { return statsSeen && quality == 0; }
    int16_t linkQuality() const { return statsSeen ? quality : -1; }
    int16_t rssiDbm() const { return statsSeen ? static_cast<int16_t>(-rssi) : 0; }
    uint32_t badFrames() const { return bad; }
    uint8_t rfMode() const { return rfProtocol; }

    // Обратный канал есть (по режиму радио из статистики) — можно слать телеметрию.
    bool telemetryAllowed() const
    {
        return rfProtocol == RF_NORMAL || rfProtocol == RF_RACE || rfProtocol == RF_LONGRANGE || rfProtocol == RF_RACE250;
    }

    // true один раз после каждого целого кадра нам (с любым типом).
    bool takeFrameEnd()
    {
        const bool was = frameEnd;
        frameEnd = false;
        return was;
    }

    // Кадр MSP с пульта целиком (0x82, длина, тип, данные, CRC); 0 — нет.
    uint8_t takeMsp(uint8_t* out)
    {
        if (mspHead == mspTail) return 0;
        const uint8_t* f = mspFrames[mspTail];
        const uint8_t length = static_cast<uint8_t>(f[1] + 2);
        memcpy(out, f, length);
        mspTail = static_cast<uint8_t>((mspTail + 1) % MSP_QUEUE);
        return length;
    }

private:

    uint8_t frame[MAX_FRAME] = {};
    uint8_t index = 0;
    uint16_t channels[CHANNELS];
    uint8_t quality = 0;
    uint8_t rssi = 0;                                    // −dBm
    bool statsSeen = false;
    bool auxSeen = false;
    bool frameEnd = false;
    uint8_t rfProtocol = 0;
    uint32_t bad = 0;
    uint8_t mspFrames[MSP_QUEUE][MAX_FRAME] = {};
    uint8_t mspHead = 0, mspTail = 0;

    bool decode()
    {
        const uint8_t length = frame[1];                 // тип + данные + CRC
        if (CrsfParser::crc8(frame + 2, static_cast<uint8_t>(length - 1)) != frame[length + 1])
        {
            bad++;
            return false;
        }

        frameEnd = true;
        uint8_t type = frame[2];
        const uint8_t* p = frame + 3;
        if (type == TYPE_MSP_REQ || type == TYPE_MSP_WRITE)
        {
            const uint8_t next = static_cast<uint8_t>((mspHead + 1) % MSP_QUEUE);
            if (next != mspTail)   // очередь полна — кадр теряется, пульт спросит снова
            {
                memcpy(mspFrames[mspHead], frame, static_cast<size_t>(length + 2));
                mspHead = next;
            }
            return false;
        }
        if (type >= TYPE_CHANNELS12_5TO8 && type <= TYPE_CHANNELS12_RSSI)
            type = static_cast<uint8_t>(type - TYPE_CHANNELS12_5TO8 + TYPE_CHANNELS_5TO8);
        if (type < TYPE_CHANNELS_5TO8 || type > TYPE_CHANNELS_RSSI || length - 2 != RC_PAYLOAD) return false;

        // 4 × 12 бит, младшие биты первыми: ch1 = p0 | p1[3:0] << 8 …
        channels[0] = fromWide(static_cast<uint16_t>(p[0] | ((p[1] & 0x0F) << 8)));
        channels[1] = fromWide(static_cast<uint16_t>((p[1] >> 4) | (p[2] << 4)));
        channels[2] = fromWide(static_cast<uint16_t>(p[3] | ((p[4] & 0x0F) << 8)));
        channels[3] = fromWide(static_cast<uint16_t>((p[4] >> 4) | (p[5] << 4)));

        const uint8_t* tail = p + 6;
        if (type == TYPE_CHANNELS_RSSI)
        {
            quality = tail[0];
            rssi = tail[1];
            rfProtocol = tail[2];
            statsSeen = true;
            return true;
        }

        const uint8_t first = static_cast<uint8_t>(4 + (type - TYPE_CHANNELS_5TO8) * 4);
        for (uint8_t i = 0; i < 4; ++i) channels[first + i] = fromNarrow(tail[i]);
        if (type == TYPE_CHANNELS_5TO8) auxSeen = true;
        return true;
    }
};
