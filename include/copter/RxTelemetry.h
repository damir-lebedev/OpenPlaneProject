#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "copter/CrsfMsp.h"
#include "copter/CrsfTelemetry.h"

// ============================================================
// 119 · Телеметрия в пульт через датчиковую шину приёмника — для тех, у
// кого не CRSF: FlySky iBUS (вход SENS у FS-iA6B, FS-X6B…) и FrSky
// SmartPort (S.Port у X8R, R-XSR, XM+, Archer…). Один провод — TX
// отдельного UART полётника в полудуплексе (настройка serial_tlm_uart,
// протокол — tlm_protocol, в `serial` — биты BF 32 и 4096).
//
// Обе шины — «опрос–ответ»: приёмник по очереди спрашивает датчики, а
// полётник притворяется набором датчиков и отвечает на свои адреса.
// Классы ниже — только протокол: байты с шины → feed(), ответ (если он
// нужен) — в out; провод и время ответа — в склейке. Без Arduino —
// тестируется на ПК (test_copter).
//
// iBUS (по открытому описанию шины датчиков FlySky): 115200 8N1, кадр —
// длина, команда|адрес, данные…, контрольная сумма 0xFFFF − сумма байтов
// (младшим вперёд). Команды: 0x80 — «есть кто?» (ответ — тот же кадр),
// 0x90 — «какой ты датчик?» (тип и размер значения), 0xA0 — «значение».
// Наши датчики занимают адреса подряд с первого опрошенного.
//
// SmartPort (по открытому описанию FrSky S.Port): 57600 8N1, линия
// инвертирована. Приёмник шлёт 0x7E и номер датчика; на номер 0x1B (как
// у BF) отвечаем кадром 0x10, ID значения (2 байта), значение (4 байта),
// CRC; байты 0x7E/0x7D внутри кадра — 0x7D и байт^0x20. За опрос — одно
// значение, по кругу.
// ============================================================

namespace copter
{
    enum class TlmProtocol : uint8_t
    {
        SMARTPORT,
        IBUS,
    };

    // Что за режим — для пульта (iBUS FLIGHT_MODE и Tmp1 SmartPort).
    enum class TlmFlight : uint8_t
    {
        ACRO,
        ANGLE,
        HORIZON,
        ALT_HOLD,
        POS_HOLD,
        RESCUE,     // GPS Rescue и возврат без GPS
        FAILSAFE,   // посадка по потере связи
        TURTLE,
    };

    // Всё, что видит пульт; CRSF-часть — общая с CrsfTelemetry.
    struct RxTelemetryData : CrsfTelemetryData
    {
        bool armed = false;
        bool armReady = false;   // ARM сейчас разрешён (нет блокировок)
        float cellVolts = 0.0f;
        float heightM = 0.0f;    // от точки ARM (баро + акс), не GPS
        bool homeSet = false;
        float homeDistM = 0.0f;
        TlmFlight flight = TlmFlight::ACRO;
    };

    // ---------- iBUS ----------

    namespace ibus
    {
        constexpr uint8_t CMD_DISCOVER = 0x80;
        constexpr uint8_t CMD_TYPE = 0x90;
        constexpr uint8_t CMD_VALUE = 0xA0;

        // Типы датчиков FlySky (номера — как у EdgeTX/OpenTX и BF).
        constexpr uint8_t EXTERNAL_VOLTAGE = 0x03;   // 0,01 В
        constexpr uint8_t CELL = 0x04;               // 0,01 В
        constexpr uint8_t BAT_CURR = 0x05;           // 0,01 А
        constexpr uint8_t FUEL = 0x06;               // %
        constexpr uint8_t CMP_HEAD = 0x08;           // °
        constexpr uint8_t CLIMB_RATE = 0x09;         // см/с
        constexpr uint8_t GPS_STATUS = 0x0B;         // фикс, спутники
        constexpr uint8_t GROUND_SPEED = 0x13;       // см/с
        constexpr uint8_t GPS_DIST = 0x14;           // м до дома
        constexpr uint8_t ARMED = 0x15;              // 0/1
        constexpr uint8_t FLIGHT_MODE = 0x16;        // 0 Stab, 1 Acro, 2 AltHold, 6 RTL, 8 PosHold, 9 Land
        constexpr uint8_t GPS_LAT = 0x80;            // 1e-7°, 4 байта
        constexpr uint8_t GPS_LON = 0x81;
        constexpr uint8_t GPS_ALT = 0x82;            // см
        constexpr uint8_t ALT = 0x83;                // см

        // Наш набор датчиков — в этом порядке, адреса подряд.
        constexpr uint8_t SENSORS[] = { EXTERNAL_VOLTAGE, CELL, BAT_CURR, FUEL, ARMED, FLIGHT_MODE, CLIMB_RATE, ALT,
                                        CMP_HEAD, GPS_STATUS, GPS_LAT, GPS_LON, GPS_ALT, GROUND_SPEED, GPS_DIST };
        constexpr uint8_t SENSOR_COUNT = sizeof(SENSORS);
        constexpr uint8_t MAX_ADDRESS = 15;   // адрес 0 — сам приёмник

        inline uint8_t valueSize(uint8_t type) { return type >= 0x80 ? 4 : 2; }

        inline uint16_t checksum(const uint8_t* data, uint8_t length)
        {
            uint16_t sum = 0xFFFF;
            for (uint8_t i = 0; i < length; ++i) sum = static_cast<uint16_t>(sum - data[i]);
            return sum;
        }

        inline uint8_t flightMode(TlmFlight f)
        {
            switch (f)
            {
            case TlmFlight::ANGLE:
            case TlmFlight::HORIZON: return 0;
            case TlmFlight::ALT_HOLD: return 2;
            case TlmFlight::RESCUE: return 6;
            case TlmFlight::POS_HOLD: return 8;
            case TlmFlight::FAILSAFE: return 9;
            default: return 1;
            }
        }
    }

    class IbusTelemetry
    {
    public:
        static constexpr uint8_t MAX_FRAME = 8;

        // Байт с шины. Пришёл целый наш опрос — ответ в out, длина; иначе 0.
        uint8_t feed(uint8_t byte, const RxTelemetryData& d, uint8_t* out)
        {
            if (have == sizeof(buf))
            {
                memmove(buf, buf + 1, sizeof(buf) - 1);   // сдвиг окна: ищем начало кадра
                --have;
            }
            buf[have++] = byte;
            if (have < sizeof(buf) || buf[0] != 4) return 0;
            const uint16_t sum = static_cast<uint16_t>(buf[2] | buf[3] << 8);
            if (sum != ibus::checksum(buf, 2)) return 0;
            have = 0;
            return handle(buf[1] & 0xF0, buf[1] & 0x0F, d, out);
        }

        // Первый адрес наших датчиков (0 — ещё не опрашивали).
        uint8_t baseAddress() const { return base; }
        uint8_t sensorCount() const
        {
            if (!base) return 0;
            const uint8_t room = static_cast<uint8_t>(ibus::MAX_ADDRESS - base + 1);
            return room < ibus::SENSOR_COUNT ? room : ibus::SENSOR_COUNT;
        }

        static int32_t value(uint8_t type, const RxTelemetryData& d)
        {
            switch (type)
            {
            case ibus::EXTERNAL_VOLTAGE: return lroundf(d.volts * 100.0f);
            case ibus::CELL: return lroundf(d.cellVolts * 100.0f);
            case ibus::BAT_CURR: return lroundf(d.amps * 100.0f);
            case ibus::FUEL: return lroundf(d.percentLeft);
            case ibus::ARMED: return d.armed ? 1 : 0;
            case ibus::FLIGHT_MODE: return ibus::flightMode(d.flight);
            case ibus::CLIMB_RATE: return lroundf(d.climbMs * 100.0f);
            case ibus::ALT: return lroundf(d.heightM * 100.0f);
            case ibus::CMP_HEAD: return lroundf(wrap360(d.yawDeg));
            case ibus::GPS_STATUS: return gpsStatus(d);
            case ibus::GPS_LAT: return d.gps ? static_cast<int32_t>(lround(d.latitude * 1e7)) : 0;
            case ibus::GPS_LON: return d.gps ? static_cast<int32_t>(lround(d.longitude * 1e7)) : 0;
            case ibus::GPS_ALT: return d.gps ? lroundf(d.altitudeM * 100.0f) : 0;
            case ibus::GROUND_SPEED: return d.gps ? lroundf(d.speedMs * 100.0f) : 0;
            case ibus::GPS_DIST: return d.homeSet ? lroundf(d.homeDistM) : 0;
            default: return 0;
            }
        }

    private:
        uint8_t handle(uint8_t cmd, uint8_t address, const RxTelemetryData& d, uint8_t* out)
        {
            if (cmd == ibus::CMD_DISCOVER && !base && address >= 1) base = address;
            if (!base || address < base || address >= base + sensorCount()) return 0;
            const uint8_t type = ibus::SENSORS[address - base];
            const uint8_t size = ibus::valueSize(type);
            uint8_t n = 0;
            switch (cmd)
            {
            case ibus::CMD_DISCOVER:
                out[n++] = 4;
                out[n++] = static_cast<uint8_t>(cmd | address);
                break;
            case ibus::CMD_TYPE:
                out[n++] = 6;
                out[n++] = static_cast<uint8_t>(cmd | address);
                out[n++] = type;
                out[n++] = size;
                break;
            case ibus::CMD_VALUE:
            {
                const uint32_t v = static_cast<uint32_t>(value(type, d));
                out[n++] = static_cast<uint8_t>(4 + size);
                out[n++] = static_cast<uint8_t>(cmd | address);
                for (uint8_t i = 0; i < size; ++i) out[n++] = static_cast<uint8_t>(v >> (8 * i));
                break;
            }
            default: return 0;
            }
            const uint16_t sum = ibus::checksum(out, n);
            out[n++] = static_cast<uint8_t>(sum);
            out[n++] = static_cast<uint8_t>(sum >> 8);
            return n;
        }

        static float wrap360(float deg)
        {
            const float w = fmodf(deg, 360.0f);
            return w < 0.0f ? w + 360.0f : w;
        }

        // Младший байт — фикс (1 нет, 2 — 2D/мало спутников, 3 — 3D), старший — спутники.
        static int32_t gpsStatus(const RxTelemetryData& d)
        {
            const uint8_t fix = !d.gps ? 1 : d.satellites < 5 ? 2 : 3;
            return fix | d.satellites << 8;
        }

        uint8_t buf[4] = {};
        uint8_t have = 0;
        uint8_t base = 0;
    };

    // ---------- SmartPort ----------

    namespace sport
    {
        constexpr uint8_t START = 0x7E;
        constexpr uint8_t STUFF = 0x7D;
        constexpr uint8_t SENSOR_ID = 0x1B;   // номер датчика, на который отвечаем (как у BF)
        constexpr uint8_t DATA_FRAME = 0x10;

        // ID значений (EdgeTX/OpenTX узнаёт их сам: VFAS, Curr, Fuel…).
        constexpr uint16_t ALT = 0x0100;        // см
        constexpr uint16_t VARIO = 0x0110;      // см/с
        constexpr uint16_t CURR = 0x0200;       // 0,1 А
        constexpr uint16_t VFAS = 0x0210;       // 0,01 В
        constexpr uint16_t T1 = 0x0400;         // режим цифрами (см. modeDigits)
        constexpr uint16_t T2 = 0x0410;         // спутники + 1000 — фикс + 2000 — дом
        constexpr uint16_t HOME_DIST = 0x0420;  // м
        constexpr uint16_t FUEL = 0x0600;       // %
        constexpr uint16_t GPS = 0x0800;        // широта или долгота (бит 31)
        constexpr uint16_t GPS_ALT = 0x0820;    // см
        constexpr uint16_t GPS_SPEED = 0x0830;  // 0,001 узла
        constexpr uint16_t HEADING = 0x0840;    // 0,01°
        constexpr uint16_t A4 = 0x0910;         // средняя банка, 0,01 В

        inline uint8_t crc(const uint8_t* data, uint8_t length)
        {
            uint16_t sum = 0;
            for (uint8_t i = 0; i < length; ++i)
            {
                sum = static_cast<uint16_t>(sum + data[i]);
                sum = static_cast<uint16_t>((sum + (sum >> 8)) & 0xFF);
            }
            return static_cast<uint8_t>(0xFF - sum);
        }

        // Координата FrSky: минуты × 10000, бит 31 — долгота, бит 30 — минус.
        inline uint32_t coordinate(double deg, bool longitude)
        {
            uint32_t v = static_cast<uint32_t>(llround(fabs(deg) * 600000.0)) & 0x3FFFFFFFu;
            if (deg < 0) v |= 0x40000000u;
            if (longitude) v |= 0x80000000u;
            return v;
        }

        // Tmp1 как у BF: единицы — 1 можно ARM, 2 нельзя, +4 в ARM; десятки —
        // 1 ANGLE, 2 HORIZON; сотни — 2 удержание высоты; тысячи — 1 возврат,
        // 2 удержание точки; десятки тысяч — 4 failsafe.
        inline int32_t modeDigits(const RxTelemetryData& d)
        {
            int32_t v = d.armReady || d.armed ? 1 : 2;
            if (d.armed) v += 4;
            switch (d.flight)
            {
            case TlmFlight::ANGLE: v += 10; break;
            case TlmFlight::HORIZON: v += 20; break;
            case TlmFlight::ALT_HOLD: v += 10 + 200; break;
            case TlmFlight::POS_HOLD: v += 10 + 200 + 2000; break;
            case TlmFlight::RESCUE: v += 10 + 1000; break;
            case TlmFlight::FAILSAFE: v += 10 + 40000; break;
            default: break;
            }
            return v;
        }
    }

    class SmartPortTelemetry
    {
    public:
        static constexpr uint8_t MAX_FRAME = 16;   // 8 байт кадра, каждый может удвоиться

        // Байт с шины. Опросили наш номер — ответ в out (длина), иначе 0.
        uint8_t feed(uint8_t byte, const RxTelemetryData& d, uint8_t* out)
        {
            const bool polled = afterStart && byte == sport::SENSOR_ID;
            afterStart = byte == sport::START;
            if (!polled) return 0;
            uint16_t id;
            uint32_t v;
            if (!next(d, id, v)) return 0;
            return frame(id, v, out);
        }

        // 117 · FPort: приёмник спросил телеметрию (кадр 0x01) — ответ тем же
        // проводом, что и каналы: [0x08][0x81] + кадр SmartPort (0x10, id,
        // значение) + CRC от длины до данных; без разделителей 0x7E, 0x7E и
        // 0x7D внутри — парой 0x7D, байт ^ 0x20. Датчики — те же, по кругу.
        static constexpr uint8_t FPORT_MAX_FRAME = 20;   // 10 байт, каждый может удвоиться

        uint8_t fportReply(const RxTelemetryData& d, uint8_t* out)
        {
            uint16_t id;
            uint32_t v;
            if (!next(d, id, v)) return 0;
            return fportFrame(id, v, out);
        }

        static uint8_t fportFrame(uint16_t id, uint32_t value, uint8_t* out)
        {
            uint8_t raw[10] = { 0x08, 0x81, sport::DATA_FRAME, static_cast<uint8_t>(id), static_cast<uint8_t>(id >> 8),
                                static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                                static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24), 0 };
            raw[9] = sport::crc(raw, 9);
            return stuff(raw, 10, out);
        }

        // 115b · Кусок ответа MSP по FPort: [0x08][0x81][0x32] + 6 байт куска
        // (состояние и данные, хвост — нули) + CRC, подмена 0x7E/0x7D — как выше.
        static uint8_t fportMspFrame(const uint8_t* chunk, uint8_t* out)
        {
            uint8_t raw[10] = { 0x08, 0x81, 0x32 };
            memcpy(raw + 3, chunk, 6);
            raw[9] = sport::crc(raw, 9);
            return stuff(raw, 10, out);
        }

        // Кадр значения (с CRC и подменой байтов) в out — длина.
        static uint8_t frame(uint16_t id, uint32_t value, uint8_t* out)
        {
            uint8_t raw[8] = { sport::DATA_FRAME, static_cast<uint8_t>(id), static_cast<uint8_t>(id >> 8),
                               static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
                               static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24), 0 };
            raw[7] = sport::crc(raw, 7);
            return stuff(raw, 8, out);
        }

    private:
        static uint8_t stuff(const uint8_t* raw, uint8_t length, uint8_t* out)
        {
            uint8_t n = 0;
            for (uint8_t i = 0; i < length; ++i)
            {
                const uint8_t b = raw[i];
                if (b == sport::START || b == sport::STUFF)
                {
                    out[n++] = sport::STUFF;
                    out[n++] = static_cast<uint8_t>(b ^ 0x20);
                }
                else out[n++] = b;
            }
            return n;
        }

        enum Item : uint8_t
        {
            I_VFAS, I_CURR, I_FUEL, I_A4, I_ALT, I_VARIO, I_HEADING, I_T1, I_T2,
            I_LAT, I_LON, I_GPS_ALT, I_GPS_SPEED, I_HOME_DIST, ITEMS
        };

        bool next(const RxTelemetryData& d, uint16_t& id, uint32_t& v)
        {
            for (uint8_t tries = 0; tries < ITEMS; ++tries)
            {
                const uint8_t item = turn;
                turn = static_cast<uint8_t>((turn + 1) % ITEMS);
                if (build(item, d, id, v)) return true;
            }
            return false;
        }

        static bool build(uint8_t item, const RxTelemetryData& d, uint16_t& id, uint32_t& v)
        {
            const auto s32 = [](long x) { return static_cast<uint32_t>(static_cast<int32_t>(x)); };
            switch (item)
            {
            case I_VFAS: id = sport::VFAS; v = s32(lroundf(d.volts * 100.0f)); return true;
            case I_CURR: id = sport::CURR; v = s32(lroundf(d.amps * 10.0f)); return true;
            case I_FUEL: id = sport::FUEL; v = s32(lroundf(d.percentLeft)); return true;
            case I_A4: id = sport::A4; v = s32(lroundf(d.cellVolts * 100.0f)); return true;
            case I_ALT: id = sport::ALT; v = s32(lroundf(d.heightM * 100.0f)); return true;
            case I_VARIO: id = sport::VARIO; v = s32(lroundf(d.climbMs * 100.0f)); return true;
            case I_HEADING:
            {
                float h = fmodf(d.yawDeg, 360.0f);
                if (h < 0.0f) h += 360.0f;
                id = sport::HEADING;
                v = s32(lroundf(h * 100.0f));
                return true;
            }
            case I_T1: id = sport::T1; v = s32(sport::modeDigits(d)); return true;
            case I_T2:
                id = sport::T2;
                v = d.satellites + (d.gps ? 1000u : 0u) + (d.homeSet ? 2000u : 0u);
                return true;
            case I_LAT: id = sport::GPS; v = sport::coordinate(d.latitude, false); return d.gps;
            case I_LON: id = sport::GPS; v = sport::coordinate(d.longitude, true); return d.gps;
            case I_GPS_ALT: id = sport::GPS_ALT; v = s32(lroundf(d.altitudeM * 100.0f)); return d.gps;
            case I_GPS_SPEED: id = sport::GPS_SPEED; v = s32(lroundf(d.speedMs * 1943.84f)); return d.gps;
            case I_HOME_DIST: id = sport::HOME_DIST; v = s32(lroundf(d.homeDistM)); return d.homeSet;
            default: return false;
            }
        }

        bool afterStart = false;
        uint8_t turn = 0;
    };

    // 115b · Телеметрия SRXL2: на каждый запрос приёмника (Srxl2Parser) —
    // один датчик X-Bus, 16 байт, числа старшим байтом первым; по кругу:
    //   0x7E «обороты/напряжение»: период оборотов (0xFFFF — нет), напряжение
    //        0,01 В, температура °F (0x7FFF — нет), дальше «нет данных»;
    //   0x34 «батарея»: ток 0,1 А, израсходовано мА·ч, температура 0,1 °C;
    //        вторая батарея — 0x7FFF («нет»).
    // Пульт Spektrum показывает их сам (Telemetry → RPM/Volts, Flight Pack).
    namespace xbus
    {
        constexpr uint8_t RPM = 0x7E;
        constexpr uint8_t FLIGHT_PACK = 0x34;
    }

    class Srxl2Telemetry
    {
    public:
        static constexpr uint8_t SENSOR = 16;

        void next(const RxTelemetryData& d, uint8_t* out)
        {
            memset(out, 0xFF, SENSOR);
            out[1] = 0;   // номер датчика
            if (turn == 0)
            {
                out[0] = xbus::RPM;
                be16(out + 4, clampU16(d.volts * 100.0f));
                be16(out + 6, 0x7FFF);
            }
            else
            {
                out[0] = xbus::FLIGHT_PACK;
                be16(out + 2, clampU16(d.amps * 10.0f));
                be16(out + 4, clampU16(d.mahDrawn));
                for (uint8_t at = 6; at < 14; at = static_cast<uint8_t>(at + 2)) be16(out + at, 0x7FFF);
                out[14] = out[15] = 0;
            }
            turn = static_cast<uint8_t>((turn + 1) % 2);
        }

    private:
        uint8_t turn = 0;

        static void be16(uint8_t* p, uint16_t v)
        {
            p[0] = static_cast<uint8_t>(v >> 8);
            p[1] = static_cast<uint8_t>(v);
        }

        static uint16_t clampU16(float v)
        {
            if (!(v > 0.0f)) return 0;
            return v >= 32767.0f ? 32767 : static_cast<uint16_t>(v + 0.5f);
        }
    };

    // 115b · MSP по FPort (Lua-скрипты BF на EdgeTX через R-XSR и др.): кусок
    // запроса — 6 байт из кадра 0x01 с первичным 0x30/0x31 (FportParser::takeMsp),
    // ответ — по куску в окно телеметрии вместо датчика (кадр 0x32). Разбор
    // кусков — общий MspChunks; буферы чужие (склейка даёт тот же CrsfMsp:
    // CRSF и FPort вместе не работают). Запросов «без ответа» здесь нет.
    class FportMsp
    {
    public:
        static constexpr uint8_t CHUNK = 6;

        explicit FportMsp(MspChunks& chunks) : core(chunks) {}

        MspChunks& chunks() { return core; }

        bool feed(const uint8_t* chunk, uint8_t length)
        {
            if (length != CHUNK) return false;
            return core.feedChunk(chunk, CHUNK, false);
        }

        // Кусок ответа — кадр FPort в out (FPORT_MAX_FRAME); 0 — нечего слать.
        uint8_t next(uint8_t* out)
        {
            uint8_t chunk[CHUNK] = {};
            if (!core.nextChunk(chunk, CHUNK)) return 0;
            return SmartPortTelemetry::fportMspFrame(chunk, out);
        }

    private:
        MspChunks& core;
    };
}
