#pragma once
#include <Arduino.h>

// ============================================================
// РАЗБОР SPEKTRUM DSM2 / DSMX ПО UART (спутник, «remote receiver»)
//
// 115200 бод 8N1, кадр 16 байт раз в 11 или 22 мс, начала кадра в
// потоке нет — кадры разделяет пауза (здесь: больше FRAME_GAP_US
// между байтами — начало нового кадра).
//   [2 байта: пропуски / тип системы][7 слов по 2 байта, старший первым]
// Слово: номер канала и значение.
//   SPEK2048 (11 мс, DSMX/DSM2 2048): биты 14–11 — канал, 10–0 — значение;
//   SPEK1024 (22 мс DSM2):            биты 13–10 — канал, 9–0 — значение.
//   0xFFFF — пустое место.
// Каналов больше семи — приходят по очереди в двух кадрах, поэтому
// каналы готовы только после второго кадра: иначе AUX (ARM, режимы)
// лежали бы в 1500 «по умолчанию».
// Шкала — как в Betaflight: 2048 → 988 + значение / 2, 1024 → 988 + значение.
// Порядок каналов Spektrum — газ, крен, тангаж, рыскание (TAER):
// у коптера — `map TAER1234`.
// Потеря связи: спутник перестаёт слать кадры (таймаут в RcReceiver).
// ============================================================

class SpektrumParser
{
public:
    static constexpr uint8_t FRAME = 16;
    static constexpr uint8_t CHANNELS = 12;              // DSMX 2048 — до 12
    static constexpr uint32_t FRAME_GAP_US = 5000;

    explicit SpektrumParser(bool wideResolution = true) : wide(wideResolution)
    {
        for (uint8_t i = 0; i < CHANNELS; ++i) channels[i] = 1500;
    }

    void setResolution(bool wideResolution)
    {
        wide = wideResolution;
        index = 0;
        frames = 0;
    }

    // Байт из UART с временем прихода; true — собран кадр (и уже был второй).
    bool feed(uint8_t value, uint32_t nowUs)
    {
        if (index > 0 && nowUs - lastByteUs > FRAME_GAP_US)
        {
            bad++;                                       // обрывок кадра
            index = 0;
        }
        lastByteUs = nowUs;

        frame[index++] = value;
        if (index < FRAME) return false;
        index = 0;

        decode();
        if (frames < 2) frames++;
        return frames >= 2;
    }

    const uint16_t* values() const { return channels; }
    uint32_t badFrames() const { return bad; }
    uint8_t systemByte() const { return system; }

    uint16_t toMicros(uint16_t raw) const
    {
        return static_cast<uint16_t>(wide ? 988 + raw / 2 : 988 + raw);
    }


private:

    bool wide;
    uint8_t frame[FRAME] = {};
    uint8_t index = 0;
    uint8_t frames = 0;
    uint8_t system = 0;
    uint32_t lastByteUs = 0;
    uint16_t channels[CHANNELS];
    uint32_t bad = 0;

    void decode()
    {
        system = frame[1];
        const uint8_t shift = wide ? 11 : 10;
        const uint16_t mask = wide ? 0x07FF : 0x03FF;
        for (uint8_t i = 0; i < 7; ++i)
        {
            const uint16_t word = static_cast<uint16_t>((frame[2 + i * 2] << 8) | frame[3 + i * 2]);
            if (word == 0xFFFF) continue;
            const uint8_t channel = static_cast<uint8_t>((word >> shift) & 0x0F);
            if (channel >= CHANNELS) continue;
            channels[channel] = toMicros(word & mask);
        }
    }
};
