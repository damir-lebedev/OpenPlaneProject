#pragma once
#include <stdint.h>
#include <string.h>

// ============================================================
// SRXL2 (Spektrum двусторонний: SPM4651T, SPM4650 и приёмники с SRXL2)
//
// Один провод в обе стороны, 115200 бод 8N1 без инверсии (после
// рукопожатия — 400000, если обе стороны согласны). Приёмник — хозяин
// шины: полётник говорит только когда его спросили.
// Пакет: 0xA6 [тип][длина][данные…][CRC16 старшим байтом первым];
// длина — весь пакет с 0xA6 и CRC; CRC16-CCITT (0x1021, начальное 0) по
// всему пакету без CRC. Числа внутри — младшим байтом первым.
//   0x21 рукопожатие: откуда, куда, приоритет, скорость (0 — 115200,
//        1 — 400000), сведения, UID u32. Нам (куда = наш номер) —
//        отвечаем своим; «всем» (0xFF) — конец знакомства, скорость.
//   0xCD каналы: команда (0 — каналы, 1 — каналы failsafe), кому
//        ответить телеметрией, RSSI (i8: + — %, − — дБм), потери u16,
//        маска каналов u32, значения u16 только отмеченных каналов
//        (0..65535, середина 32768 — 1500 мкс, порядок Spektrum TAER).
//   0x80 телеметрия (от нас): куда, 16 байт датчика X-Bus.
//   0x41 привязка (от нас): 0xEB — «приёмник, войди в привязку».
// Номер полётника — 0x30 + srxl2_unit_id, приёмник — 0x2X.
// Если 50 мс тишины после старта (приёмник включился раньше и знакомство
// пропущено) — рукопожатие сами на адрес 0, повтор раз в 200 мс; каналы
// принимаются и без знакомства.
// Без Arduino — время снаружи (тесты на ПК: test_rc).
// ============================================================

class Srxl2Parser
{
public:
    static constexpr uint8_t SYNC = 0xA6;
    static constexpr uint8_t TYPE_HANDSHAKE = 0x21;
    static constexpr uint8_t TYPE_BIND = 0x41;
    static constexpr uint8_t TYPE_TELEMETRY = 0x80;
    static constexpr uint8_t TYPE_CONTROL = 0xCD;
    static constexpr uint8_t CMD_CHANNELS = 0x00;
    static constexpr uint8_t CMD_FAILSAFE = 0x01;
    static constexpr uint8_t BIND_ENTER = 0xEB;
    static constexpr uint8_t BROADCAST = 0xFF;
    static constexpr uint8_t FC_TYPE = 0x30;
    static constexpr uint8_t MAX_PACKET = 80;
    static constexpr uint8_t HANDSHAKE_LENGTH = 14;
    static constexpr uint8_t BIND_LENGTH = 21;
    static constexpr uint8_t TELEMETRY_LENGTH = 22;
    static constexpr uint8_t CHANNELS = 16;
    static constexpr uint32_t BAUD_SLOW = 115200;
    static constexpr uint32_t BAUD_FAST = 400000;
    static constexpr uint32_t GAP_US = 1000;           // пауза внутри пакета — обрыв
    static constexpr uint32_t QUIET_US = 50000;        // тишина после старта — представиться самим
    static constexpr uint32_t RETRY_US = 200000;

    enum class Reply : uint8_t { NONE, HANDSHAKE, TELEMETRY, BIND };

    Srxl2Parser()
    {
        for (uint8_t i = 0; i < CHANNELS; ++i) channels[i] = 1500;
    }

    // srxl2_unit_id (0..15), srxl2_baud_fast; до begin().
    void configure(uint8_t unitId, bool baudFast, uint32_t uid)
    {
        id = static_cast<uint8_t>(FC_TYPE | (unitId & 0x0F));
        fast = baudFast;
        uniqueId = uid;
    }

    void begin(uint32_t nowUs)
    {
        index = 0;
        heard = false;
        startUs = nowUs;
        lastHandshakeUs = nowUs - RETRY_US;
        pending = Reply::NONE;
        baudWanted = BAUD_SLOW;
        baudChanged = false;
    }

    // spektrum_sat_bind у SRXL2 — команда приёмнику войти в привязку
    // (уходит вместо очередной телеметрии).
    void requestBind() { bindWanted = true; }

    // Байт с провода; true — пришли каналы с верной CRC.
    bool feed(uint8_t value, uint32_t nowUs)
    {
        if (index > 0 && nowUs - lastByteUs > GAP_US) index = 0;
        lastByteUs = nowUs;
        if (index == 0 && value != SYNC) return false;
        packet[index++] = value;
        if (index == 3 && (packet[2] < 5 || packet[2] > MAX_PACKET))
        {
            index = 0;
            return false;
        }
        if (index < 3 || index < packet[2]) return false;
        const uint8_t length = packet[2];
        index = 0;
        const uint16_t got = static_cast<uint16_t>((packet[length - 2] << 8) | packet[length - 1]);
        if (crc16(packet, static_cast<uint8_t>(length - 2)) != got)
        {
            ++bad;
            return false;
        }
        heard = true;
        return handle(length);
    }

    // Что ответить сейчас (один раз): рукопожатие, телеметрия или привязка.
    // Вызывать после feed() каждый такт; nowUs — для рукопожатия по тишине.
    Reply takeReply(uint32_t nowUs)
    {
        if (pending == Reply::NONE && !heard && nowUs - startUs >= QUIET_US && nowUs - lastHandshakeUs >= RETRY_US)
        {
            lastHandshakeUs = nowUs;
            pendingDest = 0x00;
            pending = Reply::HANDSHAKE;
        }
        const Reply r = pending;
        pending = Reply::NONE;
        return r;
    }

    // Наше рукопожатие (куда — тот, кто спросил) в out; длина.
    uint8_t handshake(uint8_t* out) const
    {
        out[0] = SYNC;
        out[1] = TYPE_HANDSHAKE;
        out[2] = HANDSHAKE_LENGTH;
        out[3] = id;
        out[4] = pendingDest;
        out[5] = 10;                      // приоритет телеметрии
        out[6] = fast ? 1 : 0;            // какие скорости умеем
        out[7] = 0;                       // сведения: у полётника — ничего
        for (uint8_t i = 0; i < 4; ++i) out[8 + i] = static_cast<uint8_t>(uniqueId >> (8 * i));
        return seal(out, HANDSHAKE_LENGTH);
    }

    // Команда «войди в привязку» хозяину шины (DSMX 11 мс, телеметрия включена).
    uint8_t bind(uint8_t* out) const
    {
        memset(out, 0, BIND_LENGTH);
        out[0] = SYNC;
        out[1] = TYPE_BIND;
        out[2] = BIND_LENGTH;
        out[3] = BIND_ENTER;
        out[4] = master;
        out[5] = 0xB2;                    // DSMX 11 мс
        out[6] = 0x01;                    // телеметрия с приёмника
        return seal(out, BIND_LENGTH);
    }

    // Пакет телеметрии с 16 байтами датчика X-Bus (copter/RxTelemetry.h).
    uint8_t telemetry(const uint8_t* sensor, uint8_t* out) const
    {
        out[0] = SYNC;
        out[1] = TYPE_TELEMETRY;
        out[2] = TELEMETRY_LENGTH;
        out[3] = master;
        memcpy(out + 4, sensor, 16);
        return seal(out, TELEMETRY_LENGTH);
    }

    // Хозяин объявил 400000 — порт открыть заново на этой скорости (один раз).
    bool takeBaudChange(uint32_t& baud)
    {
        if (!baudChanged) return false;
        baudChanged = false;
        baud = baudWanted;
        return true;
    }

    const uint16_t* values() const { return channels; }
    bool failsafe() const { return failsafeFlag; }
    int16_t linkQuality() const { return quality; }
    uint32_t badFrames() const { return bad; }
    uint8_t deviceId() const { return id; }
    uint8_t masterId() const { return master; }
    bool introduced() const { return knownMaster; }

    static uint16_t crc16(const uint8_t* data, uint8_t size)
    {
        uint16_t crc = 0;
        for (uint8_t i = 0; i < size; ++i)
        {
            crc = static_cast<uint16_t>(crc ^ (data[i] << 8));
            for (uint8_t b = 0; b < 8; ++b)
                crc = static_cast<uint16_t>((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
        }
        return crc;
    }

    static uint8_t seal(uint8_t* out, uint8_t length)
    {
        const uint16_t crc = crc16(out, static_cast<uint8_t>(length - 2));
        out[length - 2] = static_cast<uint8_t>(crc >> 8);
        out[length - 1] = static_cast<uint8_t>(crc);
        return length;
    }

private:
    uint8_t packet[MAX_PACKET] = {};
    uint8_t index = 0;
    uint32_t lastByteUs = 0, startUs = 0, lastHandshakeUs = 0;
    uint16_t channels[CHANNELS];
    bool failsafeFlag = false;
    int16_t quality = -1;
    uint32_t bad = 0;
    uint8_t id = FC_TYPE | 1;
    uint8_t master = 0x21;
    uint8_t pendingDest = 0x21;
    bool knownMaster = false;
    bool fast = true;
    uint32_t uniqueId = 0x4F504C4E;   // «OPLN»
    bool heard = false;
    bool bindWanted = false;
    Reply pending = Reply::NONE;
    uint32_t baudWanted = BAUD_SLOW;
    bool baudChanged = false;

    bool handle(uint8_t length)
    {
        const uint8_t type = packet[1];
        if (type == TYPE_HANDSHAKE && length == HANDSHAKE_LENGTH)
        {
            const uint8_t from = packet[3], to = packet[4];
            if (to == id)
            {
                master = from;
                knownMaster = true;
                pendingDest = from;
                pending = Reply::HANDSHAKE;
            }
            else if (to == BROADCAST)
            {
                master = from;
                knownMaster = true;
                const uint32_t baud = (packet[6] & 0x01) && fast ? BAUD_FAST : BAUD_SLOW;
                if (baud != baudWanted)
                {
                    baudWanted = baud;
                    baudChanged = true;
                }
            }
            return false;
        }
        if (type != TYPE_CONTROL || length < 7) return false;
        const uint8_t cmd = packet[3];
        if (packet[4] == id && cmd <= CMD_FAILSAFE)
        {
            pending = bindWanted ? Reply::BIND : Reply::TELEMETRY;
            bindWanted = false;
        }
        if (cmd > CMD_FAILSAFE || length < 14) return false;
        const int8_t rssi = static_cast<int8_t>(packet[5]);
        if (rssi >= 0) quality = rssi > 100 ? 100 : rssi;
        else quality = static_cast<int16_t>(rssi <= -100 ? 0 : rssi >= -40 ? 100 : (rssi + 100) * 100 / 60);
        uint32_t mask = 0;
        for (uint8_t i = 0; i < 4; ++i) mask |= static_cast<uint32_t>(packet[8 + i]) << (8 * i);
        uint8_t at = 12;
        for (uint8_t ch = 0; ch < 32 && at + 1 < length - 2; ++ch)
        {
            if (!(mask & (1UL << ch))) continue;
            const uint16_t raw = static_cast<uint16_t>(packet[at] | (packet[at + 1] << 8));
            at = static_cast<uint8_t>(at + 2);
            if (ch < CHANNELS) channels[ch] = static_cast<uint16_t>(1000 + (static_cast<uint32_t>(raw >> 5) * 1000) / 2048);
        }
        failsafeFlag = cmd == CMD_FAILSAFE;
        return true;
    }
};
