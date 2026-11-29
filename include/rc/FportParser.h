#pragma once
#include <Arduino.h>

#include "rc/Packed11.h"

// ============================================================
// РАЗБОР FPORT (FrSky F.Port: R-XSR, X4R-SB, RXSR, Archer и др.)
//
// 115200 бод 8N1, сигнал инвертированный (как у SBUS), один провод
// в обе стороны. Кадр между разделителями 0x7E:
//   0x7E [длина][тип][данные][CRC] 0x7E
//   длина — тип + данные (у кадра каналов 0x19 = 25: тип 0x00 и 24 байта);
//   байты 0x7E и 0x7D внутри кадра заменены парой 0x7D, байт ^ 0x20;
//   CRC = 0xFF − сумма байтов от длины до последнего байта данных
//         (переносы складываются обратно в младший байт).
// Кадр каналов (тип 0x00): 22 байта — 16 каналов по 11 бит, как в SBUS
// (Packed11), флаги (бит 2 — кадр потерян, бит 3 — failsafe) и RSSI, %.
// Кадр 0x01 (длина 8) — запрос телеметрии от приёмника: первичный байт
// 0x00 (пусто) или 0x10 (данные) — приёмник ждёт ответ полётника в своё
// окно (117: copter/RxTelemetry.h, fportReply); 0x30–0x32 — MSP (пока нет).
// Соседние кадры могут делить разделитель или идти с двумя подряд.
// ============================================================

class FportParser
{
public:
    static constexpr uint8_t DELIMITER = 0x7E;
    static constexpr uint8_t ESCAPE = 0x7D;
    static constexpr uint8_t ESCAPE_XOR = 0x20;
    static constexpr uint8_t TYPE_CONTROL = 0x00;
    static constexpr uint8_t CONTROL_LENGTH = 0x19;
    static constexpr uint8_t FLAG_FRAME_LOST = 0x04;
    static constexpr uint8_t FLAG_FAILSAFE = 0x08;
    static constexpr uint8_t TYPE_TELEMETRY_REQUEST = 0x01;
    static constexpr uint8_t REQUEST_LENGTH = 0x08;
    static constexpr uint8_t MAX_FRAME = 32;             // длина + 25 + CRC с запасом

    FportParser()
    {
        for (uint8_t i = 0; i < Packed11::CHANNELS; ++i) channels[i] = 1500;
    }

    // Байт из UART; true — пришёл кадр каналов с верной CRC.
    bool feed(uint8_t value)
    {
        if (value == DELIMITER)
        {
            const bool ok = index > 0 && !overflow && decode();
            index = 0;
            escaped = false;
            overflow = false;
            return ok;
        }

        if (value == ESCAPE)
        {
            escaped = true;
            return false;
        }

        if (escaped)
        {
            value ^= ESCAPE_XOR;
            escaped = false;
        }

        if (index >= MAX_FRAME) overflow = true;
        else frame[index++] = value;
        return false;
    }

    const uint16_t* values() const { return channels; }

    bool failsafe() const { return (flags & FLAG_FAILSAFE) != 0; }
    bool frameLost() const { return (flags & FLAG_FRAME_LOST) != 0; }
    int16_t linkQuality() const { return seen ? rssi : -1; }
    uint32_t badFrames() const { return bad; }

    // Приёмник спросил телеметрию (с последнего вызова).
    bool takeTelemetryRequest()
    {
        const bool r = polled;
        polled = false;
        return r;
    }

    // CRC FPort: 0xFF − сумма с переносом.
    static uint8_t crc(const uint8_t* data, uint8_t size)
    {
        uint16_t sum = 0;
        for (uint8_t i = 0; i < size; ++i)
        {
            sum = static_cast<uint16_t>(sum + data[i]);
            sum = static_cast<uint16_t>((sum & 0xFF) + (sum >> 8));
        }
        return static_cast<uint8_t>(0xFF - sum);
    }


private:

    uint8_t frame[MAX_FRAME] = {};
    uint8_t index = 0;
    bool escaped = false;
    bool overflow = false;
    uint16_t channels[Packed11::CHANNELS];
    uint8_t flags = 0;
    uint8_t rssi = 0;
    bool seen = false;
    bool polled = false;
    uint32_t bad = 0;

    bool decode()
    {
        const uint8_t length = frame[0];                 // тип + данные
        if (index != length + 2) return false;           // мусор, обрывок, лишний разделитель
        if (crc(frame, static_cast<uint8_t>(length + 1)) != frame[length + 1])
        {
            bad++;
            return false;
        }

        if (frame[1] == TYPE_TELEMETRY_REQUEST && length == REQUEST_LENGTH)
        {
            polled = frame[2] == 0x00 || frame[2] == 0x10;
            return false;
        }
        if (frame[1] != TYPE_CONTROL || length != CONTROL_LENGTH) return false;

        Packed11::unpack(frame + 2, channels);
        flags = frame[2 + Packed11::BYTES];
        rssi = frame[3 + Packed11::BYTES];
        if (rssi > 100) rssi = 100;
        seen = true;
        return true;
    }
};
