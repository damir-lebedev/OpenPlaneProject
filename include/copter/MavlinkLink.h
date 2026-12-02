#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#include "copter/Battery.h"
#include "copter/GhstTelemetry.h"
#include "copter/Params.h"
#include "copter/ReturnBudget.h"
#include "copter/RxTelemetry.h"
#include "telemetry/MavlinkCodec.h"

// ============================================================
// 162 · MAVLink для коптера: наземная станция (QGroundControl, Mission
// Planner) по радиомодему (SiK 433/915), Bluetooth или Wi-Fi-мосту на
// отдельном UART (serial_mavlink_uart, в `serial` BF — бит 512,
// скорость — mavlink_baud).
//
// Станция видит коптер ArduPilot (MAV_AUTOPILOT_ARDUPILOTMEGA, тип по
// числу моторов: квадро/гекса/окто/три): горизонт, карта с домом,
// высота и скорость, режим именем ArduCopter (ANGLE — STABILIZE, ACRO,
// ALT_HOLD, POS_HOLD — POSHOLD, возврат — RTL, посадка по потере связи —
// LAND), батарея, каналы пульта, моторы, сообщения о событиях (ARM,
// режим, потеря связи, возврат, батарея, RTH NOW).
//
// Потоки (Гц): ATTITUDE 10; GLOBAL_POSITION_INT, VFR_HUD 5; GPS_RAW_INT,
// RC_CHANNELS, SERVO_OUTPUT_RAW 2; HEARTBEAT, SYS_STATUS, BATTERY_STATUS
// 1; HOME_POSITION 0.2 — около 1.1 КБ/с, с запасом для 57600 бод.
//
// С земли — только чтение. Коптер слушается одного пульта: ARM/DISARM и
// смена режима со станции отклоняются (COMMAND_ACK DENIED и строка в
// ленту). Настройки видны в окне параметров станции — те, у которых имя
// не длиннее 16 символов (предел MAVLink, остальные — в Studio и CLI);
// запись отвергается: менять — в Studio или CLI (там проверки и save).
// Запрос миссий — «0 точек», чтобы станция не ждала.
//
// Только протокол, без Arduino (test_copter): байты со станции → feed(),
// снимок коптера → observe() (события), кадры → next() по одному, пока
// в UART есть место. Провод и скорость — в склейке.
// ============================================================

namespace copter
{
    // Снимок для станции: всё, что видит пульт, и чуть больше.
    struct MavlinkData : GhstTelemetryData
    {
        float rates[3] = {};          // °/с: крен, тангаж, рысканье
        bool gpsPresent = false;      // GPS назначен
        bool gpsFix = false;          // 3D-фикс сейчас (а не последняя точка)
        float gpsAccuracyM = 99.0f;
        double homeLatitude = 0.0, homeLongitude = 0.0;
        float homeAltitudeM = 0.0f;   // над морем
        uint16_t rc[18] = {};         // мкс
        uint8_t rcCount = 0;
        bool linkOk = false;
        uint8_t rssiPercent = 255;    // 255 — неизвестно
        float motor[8] = {};          // команда регулятору 0..1
        uint8_t motorCount = 0;
        float throttle = 0.0f;        // 0..1
        uint16_t loadPermille = 0;    // загрузка цикла
        bool imuOk = false;
        bool hasCurrent = false;
        BatteryState battery = BatteryState::NOT_PRESENT;
        ReturnVerdict returnVerdict = ReturnVerdict::UNKNOWN;
    };

    namespace mavlink
    {
        // Номера режимов ArduCopter (custom_mode).
        constexpr uint32_t STABILIZE = 0;
        constexpr uint32_t ACRO = 1;
        constexpr uint32_t ALT_HOLD = 2;
        constexpr uint32_t RTL = 6;
        constexpr uint32_t LAND = 9;
        constexpr uint32_t POSHOLD = 16;

        constexpr uint8_t SEVERITY_CRITICAL = 2;
        constexpr uint8_t SEVERITY_WARNING = 4;
        constexpr uint8_t SEVERITY_NOTICE = 5;
        constexpr uint8_t SEVERITY_INFO = 6;

        constexpr uint16_t CMD_DO_SET_MODE = 176;
        constexpr uint16_t CMD_COMPONENT_ARM_DISARM = 400;
        constexpr uint16_t CMD_REQUEST_MESSAGE = 512;
        constexpr uint8_t RESULT_ACCEPTED = 0;
        constexpr uint8_t RESULT_DENIED = 2;
        constexpr uint8_t RESULT_UNSUPPORTED = 3;

        // Скорости mavlink_baud (порядок — как в Params.h).
        constexpr uint32_t BAUDS[] = { 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };
        constexpr uint8_t BAUD_COUNT = sizeof(BAUDS) / sizeof(BAUDS[0]);
        inline uint32_t baud(float index)
        {
            const long i = lroundf(index);
            return BAUDS[i < 0 || i >= BAUD_COUNT ? 3 : i];
        }

        inline uint32_t customMode(TlmFlight f)
        {
            switch (f)
            {
                case TlmFlight::ANGLE:
                case TlmFlight::HORIZON: return STABILIZE;
                case TlmFlight::ALT_HOLD: return ALT_HOLD;
                case TlmFlight::POS_HOLD: return POSHOLD;
                case TlmFlight::RESCUE: return RTL;
                case TlmFlight::FAILSAFE: return LAND;
                default: return ACRO;   // ACRO и turtle mode
            }
        }

        inline const char* flightName(TlmFlight f)
        {
            switch (f)
            {
                case TlmFlight::ANGLE: return "ANGLE";
                case TlmFlight::HORIZON: return "HORIZON";
                case TlmFlight::ALT_HOLD: return "ALT HOLD";
                case TlmFlight::POS_HOLD: return "POS HOLD";
                case TlmFlight::RESCUE: return "GPS RESCUE";
                case TlmFlight::FAILSAFE: return "FAILSAFE";
                case TlmFlight::TURTLE: return "TURTLE";
                default: return "ACRO";
            }
        }

        // MAV_TYPE по числу моторов.
        inline uint8_t vehicleType(uint8_t motors)
        {
            switch (motors)
            {
                case 3: return 15;   // TRICOPTER
                case 6: return 13;   // HEXAROTOR
                case 8: return 14;   // OCTOROTOR
                default: return 2;   // QUADROTOR
            }
        }

        // Настройка видна станции: число и имя влезает в 16 символов.
        inline bool paramVisible(int id)
        {
            if (id < 0 || id >= PARAM_COUNT) return false;
            const ParamInfo& info = paramInfo(static_cast<ParamId>(id));
            return info.type != ParamType::STRING && strlen(info.name) <= 16;
        }

        inline uint16_t visibleParamCount()
        {
            static uint16_t count = 0;
            if (count == 0)
            {
                for (int i = 0; i < PARAM_COUNT; ++i)
                    if (paramVisible(i)) ++count;
            }
            return count;
        }

        // Номер в списке станции → ParamId (−1 — нет такого).
        inline int paramAt(uint16_t index)
        {
            uint16_t n = 0;
            for (int i = 0; i < PARAM_COUNT; ++i)
            {
                if (!paramVisible(i)) continue;
                if (n == index) return i;
                ++n;
            }
            return -1;
        }

        inline int paramIndexOf(int id)
        {
            if (!paramVisible(id)) return -1;
            int n = 0;
            for (int i = 0; i < id; ++i)
                if (paramVisible(i)) ++n;
            return n;
        }
    }

    class MavlinkLink
    {
    public:
        static constexpr size_t MAX_FRAME = Mavlink::MAX_FRAME;

        explicit MavlinkLink(uint8_t systemId = 1, uint8_t componentId = 1) : encoder(systemId, componentId) {}

        // Порт открыт заново: потоки с начала, приветствие в ленту.
        void reset(uint32_t nowMs)
        {
            for (Stream& s : streams) s.nextMs = nowMs;
            textHead = textCount = 0;
            paramCursor = -1;
            singleParam = -1;
            ackPending = missionCountPending = false;
            primed = false;
            statusText(mavlink::SEVERITY_INFO, "OpenPlane copter online");
        }

        // Байт со станции.
        void feed(uint8_t b, uint32_t nowMs)
        {
            if (parser.feed(b)) handle(parser.message(), nowMs);
        }

        // Снимок коптера: события — строками в ленту станции.
        void observe(const MavlinkData& d)
        {
            const bool lowBatt = d.battery == BatteryState::WARNING || d.battery == BatteryState::CRITICAL;
            if (!primed)
            {
                primed = true;
                last = d;
                return;
            }
            using namespace mavlink;
            if (d.armed != last.armed) statusText(SEVERITY_NOTICE, d.armed ? "ARMED" : "DISARMED");
            if (d.flight != last.flight)
            {
                char text[40];
                if (d.flight == TlmFlight::RESCUE) statusText(SEVERITY_CRITICAL, "GPS Rescue: returning home");
                else if (d.flight == TlmFlight::FAILSAFE) statusText(SEVERITY_CRITICAL, "FAILSAFE: landing");
                else
                {
                    snprintf(text, sizeof(text), "Mode %s", flightName(d.flight));
                    statusText(SEVERITY_INFO, text);
                }
            }
            if (d.rcCount && last.rcCount && d.linkOk != last.linkOk)
                statusText(d.linkOk ? SEVERITY_NOTICE : SEVERITY_CRITICAL, d.linkOk ? "RC link restored" : "RC link lost");
            const bool wasLow = last.battery == BatteryState::WARNING || last.battery == BatteryState::CRITICAL;
            if (d.battery == BatteryState::CRITICAL && last.battery != BatteryState::CRITICAL)
                statusText(SEVERITY_CRITICAL, "Battery critical: land now");
            else if (lowBatt && !wasLow)
                statusText(SEVERITY_WARNING, "Battery low");
            if (d.armed && d.returnVerdict != last.returnVerdict)
            {
                const char* w = returnWarningText(d.returnVerdict);
                if (w)
                {
                    char text[40];
                    snprintf(text, sizeof(text), "%s: battery for the way home", w);
                    statusText(d.returnVerdict == ReturnVerdict::NO_RETURN ? SEVERITY_CRITICAL : SEVERITY_WARNING, text);
                }
            }
            last = d;
        }

        // Строка в ленту (до 50 символов), очередь на 4.
        void statusText(uint8_t severity, const char* text)
        {
            if (textCount >= TEXT_QUEUE) return;
            TextEntry& e = texts[(textHead + textCount) % TEXT_QUEUE];
            e.severity = severity;
            strncpy(e.text, text, sizeof(e.text) - 1);
            e.text[sizeof(e.text) - 1] = '\0';
            ++textCount;
        }

        // Следующий кадр в out (MAX_FRAME байт), если влезет в room байт
        // свободного места UART; длина, 0 — нечего слать или некуда.
        size_t next(const MavlinkData& d, const CopterParams& params, uint32_t nowMs, uint8_t* out, size_t room)
        {
            // ответы станции — первыми
            if (singleParam >= 0)
            {
                const size_t n = paramFrame(params, singleParam, out, room);
                if (n) singleParam = -1;
                return n;
            }
            if (ackPending)
            {
                Mavlink::Payload p;
                p.u16(ackCommand).u8(ackResult).u8(0).i32(0).u8(ackSystem).u8(ackComponent);
                const size_t n = frame(Mavlink::Msg::COMMAND_ACK, p, out, room);
                if (n) ackPending = false;
                return n;
            }
            if (missionCountPending)
            {
                Mavlink::Payload p;
                p.u16(0).u8(missionSystem).u8(missionComponent).u8(missionType);
                const size_t n = frame(Mavlink::Msg::MISSION_COUNT, p, out, room);
                if (n) missionCountPending = false;
                return n;
            }
            if (textCount)
            {
                const TextEntry& e = texts[textHead];
                Mavlink::Payload p;
                p.u8(e.severity).chars(e.text, 50);
                const size_t n = frame(Mavlink::Msg::STATUSTEXT, p, out, room);
                if (n)
                {
                    textHead = static_cast<uint8_t>((textHead + 1) % TEXT_QUEUE);
                    --textCount;
                }
                return n;
            }
            for (Stream& s : streams)
            {
                if (static_cast<int32_t>(nowMs - s.nextMs) < 0) continue;
                bool skip = false;
                const size_t n = stream(s.id, d, nowMs, out, room, skip);
                if (skip) s.nextMs = nowMs + s.periodMs;   // нечего слать (нет GPS, дома)
                if (!n) continue;
                s.nextMs = nowMs + s.periodMs;
                return n;
            }
            // список настроек — в паузах между потоками
            if (paramCursor >= 0)
            {
                const size_t n = paramFrame(params, paramCursor, out, room);
                if (n)
                {
                    do ++paramCursor;
                    while (paramCursor < PARAM_COUNT && !mavlink::paramVisible(paramCursor));
                    if (paramCursor >= PARAM_COUNT) paramCursor = -1;
                }
                return n;
            }
            return 0;
        }

        bool gcsConnected(uint32_t nowMs) const { return gcsSeen && nowMs - lastGcsMs < 3000; }
        uint32_t heartbeatsSent() const { return heartbeats; }
        uint32_t badFrames() const { return parser.badCrcCount(); }
        bool paramListActive() const { return paramCursor >= 0; }

    private:
        static constexpr uint8_t TEXT_QUEUE = 4;

        struct Stream
        {
            uint32_t id;
            uint32_t periodMs;
            uint32_t nextMs;
        };

        struct TextEntry
        {
            uint8_t severity = mavlink::SEVERITY_INFO;
            char text[51] = {};
        };

        Mavlink::Encoder encoder;
        Mavlink::Parser parser;
        Stream streams[10] = {
            { Mavlink::Msg::HEARTBEAT, 1000, 0 },
            { Mavlink::Msg::ATTITUDE, 100, 0 },
            { Mavlink::Msg::GLOBAL_POSITION_INT, 200, 0 },
            { Mavlink::Msg::VFR_HUD, 200, 0 },
            { Mavlink::Msg::SYS_STATUS, 1000, 0 },
            { Mavlink::Msg::BATTERY_STATUS, 1000, 0 },
            { Mavlink::Msg::GPS_RAW_INT, 500, 0 },
            { Mavlink::Msg::RC_CHANNELS, 500, 0 },
            { Mavlink::Msg::SERVO_OUTPUT_RAW, 500, 0 },
            { Mavlink::Msg::HOME_POSITION, 5000, 0 },
        };
        TextEntry texts[TEXT_QUEUE];
        uint8_t textHead = 0, textCount = 0;
        int paramCursor = -1;    // ParamId следующей настройки списка
        int singleParam = -1;    // ответ на PARAM_REQUEST_READ / PARAM_SET
        bool ackPending = false;
        uint16_t ackCommand = 0;
        uint8_t ackResult = 0, ackSystem = 0, ackComponent = 0;
        bool missionCountPending = false;
        uint8_t missionType = 0, missionSystem = 0, missionComponent = 0;
        bool gcsSeen = false;
        uint32_t lastGcsMs = 0;
        uint32_t heartbeats = 0;
        bool primed = false;
        MavlinkData last;

        // Кадр в out, если влезет: место проверяется до сборки (номер кадра не теряется).
        size_t frame(uint32_t msgid, const Mavlink::Payload& p, uint8_t* out, size_t room)
        {
            if (room < 12 + p.size()) return 0;
            return encoder.encode(out, msgid, p);
        }

        static int16_t clamp16(float v)
        {
            const long r = lroundf(v < -32767.0f ? -32767.0f : v > 32767.0f ? 32767.0f : v);
            return static_cast<int16_t>(r);
        }

        static uint16_t centiDegrees(float deg)
        {
            float d = fmodf(deg, 360.0f);
            if (d < 0) d += 360.0f;
            const long v = lroundf(d * 100.0f);
            return static_cast<uint16_t>(v >= 36000 ? v - 36000 : v);
        }

        static int32_t e7(double deg) { return static_cast<int32_t>(llround(deg * 1e7)); }
        static int32_t mm(float m) { return static_cast<int32_t>(lroundf(m * 1000.0f)); }

        size_t stream(uint32_t id, const MavlinkData& d, uint32_t nowMs, uint8_t* out, size_t room, bool& skip)
        {
            constexpr float RAD = 0.01745329252f;
            Mavlink::Payload p;
            switch (id)
            {
                case Mavlink::Msg::HEARTBEAT:
                {
                    const bool autoFlight = d.flight == TlmFlight::RESCUE || d.flight == TlmFlight::FAILSAFE;
                    uint8_t base = 1 | 64;                     // CUSTOM_MODE_ENABLED | MANUAL_INPUT_ENABLED
                    if (d.flight != TlmFlight::ACRO && d.flight != TlmFlight::TURTLE) base |= 16;   // STABILIZE
                    if (autoFlight) base |= 4;                 // AUTO
                    if (d.armed) base |= 128;                  // SAFETY_ARMED
                    p.u32(mavlink::customMode(d.flight))
                        .u8(mavlink::vehicleType(d.motorCount))
                        .u8(3)                                 // MAV_AUTOPILOT_ARDUPILOTMEGA
                        .u8(base)
                        .u8(autoFlight ? 5 : d.armed ? 4 : 3)  // CRITICAL / ACTIVE / STANDBY
                        .u8(3);
                    const size_t n = frame(Mavlink::Msg::HEARTBEAT, p, out, room);
                    if (n) ++heartbeats;
                    return n;
                }
                case Mavlink::Msg::ATTITUDE:
                    p.u32(nowMs)
                        .f32(d.rollDeg * RAD).f32(d.pitchDeg * RAD).f32(wrap180(d.yawDeg) * RAD)
                        .f32(d.rates[0] * RAD).f32(d.rates[1] * RAD).f32(d.rates[2] * RAD);
                    return frame(Mavlink::Msg::ATTITUDE, p, out, room);
                case Mavlink::Msg::GLOBAL_POSITION_INT:
                {
                    if (!d.gps)
                    {
                        skip = true;
                        return 0;
                    }
                    const float course = d.courseDeg * RAD;
                    const float cms = d.speedMs * 100.0f;
                    p.u32(nowMs).i32(e7(d.latitude)).i32(e7(d.longitude)).i32(mm(d.altitudeM)).i32(mm(d.heightM))
                        .i16(clamp16(cms * cosf(course))).i16(clamp16(cms * sinf(course)))
                        .i16(clamp16(-d.climbMs * 100.0f)).u16(centiDegrees(d.yawDeg));
                    return frame(Mavlink::Msg::GLOBAL_POSITION_INT, p, out, room);
                }
                case Mavlink::Msg::VFR_HUD:
                {
                    const float ground = d.gpsFix ? d.speedMs : 0.0f;
                    const float t = d.throttle < 0 ? 0 : d.throttle > 1 ? 1 : d.throttle;
                    p.f32(ground).f32(ground).f32(d.heightM).f32(d.climbMs)
                        .i16(static_cast<int16_t>(centiDegrees(d.yawDeg) / 100))
                        .u16(static_cast<uint16_t>(lroundf(t * 100.0f)));
                    return frame(Mavlink::Msg::VFR_HUD, p, out, room);
                }
                case Mavlink::Msg::SYS_STATUS:
                {
                    uint32_t present = 0x01 | 0x02 | 0x400 | 0x800 | 0x8000 | 0x10000;   // гиро, акс, регуляторы, выходы, приёмник
                    uint32_t health = 0x8000;
                    if (d.imuOk) health |= 0x01 | 0x02 | 0x400 | 0x800;
                    if (d.linkOk) health |= 0x10000;
                    if (d.hasMag) present |= 0x04, health |= 0x04;
                    if (d.hasBaro) present |= 0x08, health |= 0x08;
                    if (d.gpsPresent)
                    {
                        present |= 0x20;
                        if (d.gpsFix) health |= 0x20;
                    }
                    const bool batt = d.battery != BatteryState::NOT_PRESENT;
                    if (batt)
                    {
                        present |= 0x2000000;
                        if (d.battery != BatteryState::CRITICAL) health |= 0x2000000;
                    }
                    p.u32(present).u32(present).u32(health)
                        .u16(d.loadPermille > 1000 ? 1000 : d.loadPermille)
                        .u16(batt ? static_cast<uint16_t>(fminf(d.volts * 1000.0f, 65534.0f)) : UINT16_MAX)
                        .i16(batt && d.hasCurrent ? static_cast<int16_t>(fminf(d.amps * 100.0f, 32767.0f)) : -1)
                        .u16(0)
                        .u16(static_cast<uint16_t>(parser.badCrcCount() > UINT16_MAX ? UINT16_MAX : parser.badCrcCount()))
                        .u16(0).u16(0).u16(0).u16(0)
                        .i8(batt && d.hasCurrent ? static_cast<int8_t>(lroundf(fminf(fmaxf(d.percentLeft, 0.0f), 100.0f))) : -1);
                    return frame(Mavlink::Msg::SYS_STATUS, p, out, room);
                }
                case Mavlink::Msg::BATTERY_STATUS:
                {
                    if (d.battery == BatteryState::NOT_PRESENT)
                    {
                        skip = true;
                        return 0;
                    }
                    p.i32(d.hasCurrent ? static_cast<int32_t>(lroundf(d.mahDrawn)) : -1).i32(-1).i16(INT16_MAX);
                    p.u16(static_cast<uint16_t>(fminf(d.volts * 1000.0f, 65534.0f)));
                    for (uint8_t i = 1; i < 10; ++i) p.u16(UINT16_MAX);
                    p.i16(d.hasCurrent ? static_cast<int16_t>(fminf(d.amps * 100.0f, 32767.0f)) : -1)
                        .u8(0).u8(1).u8(1)   // id, ALL, LIPO
                        .i8(d.hasCurrent ? static_cast<int8_t>(lroundf(fminf(fmaxf(d.percentLeft, 0.0f), 100.0f))) : -1)
                        .i32(0)
                        .u8(d.battery == BatteryState::CRITICAL ? 3 : d.battery == BatteryState::WARNING ? 2 : 1);
                    return frame(Mavlink::Msg::BATTERY_STATUS, p, out, room);
                }
                case Mavlink::Msg::GPS_RAW_INT:
                {
                    if (!d.gpsPresent)
                    {
                        skip = true;
                        return 0;
                    }
                    const bool ok = d.gpsFix;
                    p.u64(static_cast<uint64_t>(nowMs) * 1000ULL)
                        .i32(ok ? e7(d.latitude) : 0).i32(ok ? e7(d.longitude) : 0).i32(ok ? mm(d.altitudeM) : 0)
                        .u16(UINT16_MAX).u16(UINT16_MAX)
                        .u16(ok ? static_cast<uint16_t>(lroundf(d.speedMs * 100.0f)) : 0)
                        .u16(ok ? centiDegrees(d.courseDeg) : UINT16_MAX)
                        .u8(ok ? 3 : 1)                     // 3D_FIX / NO_FIX
                        .u8(d.satellites)
                        .i32(0)
                        .u32(ok ? static_cast<uint32_t>(lroundf(d.gpsAccuracyM * 1000.0f)) : 0)
                        .u32(0);
                    return frame(Mavlink::Msg::GPS_RAW_INT, p, out, room);
                }
                case Mavlink::Msg::RC_CHANNELS:
                {
                    p.u32(nowMs);
                    for (uint8_t i = 0; i < 18; ++i) p.u16(i < d.rcCount ? d.rc[i] : UINT16_MAX);
                    const uint8_t rssi = !d.linkOk ? 0 : d.rssiPercent > 100 ? UINT8_MAX
                                                                          : static_cast<uint8_t>(d.rssiPercent * 254 / 100);
                    p.u8(d.rcCount).u8(rssi);
                    return frame(Mavlink::Msg::RC_CHANNELS, p, out, room);
                }
                case Mavlink::Msg::SERVO_OUTPUT_RAW:
                {
                    p.u32(nowMs * 1000u);
                    for (uint8_t i = 0; i < 8; ++i)
                    {
                        const float m = d.motor[i] < 0 ? 0 : d.motor[i] > 1 ? 1 : d.motor[i];
                        p.u16(i < d.motorCount ? static_cast<uint16_t>(1000 + lroundf(m * 1000.0f)) : 0);
                    }
                    p.u8(0);
                    return frame(Mavlink::Msg::SERVO_OUTPUT_RAW, p, out, room);
                }
                case Mavlink::Msg::HOME_POSITION:
                {
                    if (!d.homeSet)
                    {
                        skip = true;
                        return 0;
                    }
                    p.i32(e7(d.homeLatitude)).i32(e7(d.homeLongitude)).i32(mm(d.homeAltitudeM))
                        .f32(0).f32(0).f32(0)
                        .f32(1).f32(0).f32(0).f32(0)
                        .f32(0).f32(0).f32(0);
                    return frame(Mavlink::Msg::HOME_POSITION, p, out, room);
                }
                default:
                    skip = true;
                    return 0;
            }
        }

        static float wrap180(float deg)
        {
            float d = fmodf(deg, 360.0f);
            if (d > 180.0f) d -= 360.0f;
            if (d < -180.0f) d += 360.0f;
            return d;
        }

        size_t paramFrame(const CopterParams& params, int id, uint8_t* out, size_t room)
        {
            const int index = mavlink::paramIndexOf(id);
            if (index < 0) return 0;
            const ParamInfo& info = paramInfo(static_cast<ParamId>(id));
            Mavlink::Payload p;
            p.f32(params.value(static_cast<ParamId>(id)))
                .u16(mavlink::visibleParamCount())
                .u16(static_cast<uint16_t>(index))
                .chars(info.name, 16)
                .u8(9);   // MAV_PARAM_TYPE_REAL32
            return frame(Mavlink::Msg::PARAM_VALUE, p, out, room);
        }

        bool forUs(uint8_t targetSystem) const { return targetSystem == 0 || targetSystem == encoder.systemId(); }

        void handle(const Mavlink::Message& m, uint32_t nowMs)
        {
            using namespace mavlink;
            switch (m.msgid)
            {
                case Mavlink::Msg::HEARTBEAT:
                    if (m.u8(4) == 6)   // MAV_TYPE_GCS
                    {
                        gcsSeen = true;
                        lastGcsMs = nowMs;
                    }
                    break;
                case Mavlink::Msg::PARAM_REQUEST_LIST:
                    if (forUs(m.u8(0))) paramCursor = paramAt(0);
                    break;
                case Mavlink::Msg::PARAM_REQUEST_READ:
                {
                    if (!forUs(m.u8(2))) break;
                    const int16_t index = m.i16(0);
                    int id = -1;
                    if (index < 0)
                    {
                        char name[17];
                        m.chars(4, 16, name);
                        id = findParam(name);
                    }
                    else id = paramAt(static_cast<uint16_t>(index));
                    if (paramVisible(id)) singleParam = id;
                    break;
                }
                case Mavlink::Msg::PARAM_SET:
                {
                    if (!forUs(m.u8(4))) break;
                    char name[17];
                    m.chars(6, 16, name);
                    const int id = findParam(name);
                    if (!paramVisible(id)) break;
                    singleParam = id;   // ответ — прежнее значение: запись отвергнута
                    statusText(SEVERITY_WARNING, "Params are read-only here: use Studio or CLI");
                    break;
                }
                case Mavlink::Msg::SET_MODE:
                    if (forUs(m.u8(4))) statusText(SEVERITY_WARNING, "Mode: only from the transmitter");
                    break;
                case Mavlink::Msg::COMMAND_LONG:
                {
                    if (!forUs(m.u8(30))) break;
                    const uint16_t command = m.u16(28);
                    uint8_t result = RESULT_UNSUPPORTED;
                    if (command == CMD_DO_SET_MODE)
                    {
                        result = RESULT_DENIED;
                        statusText(SEVERITY_WARNING, "Mode: only from the transmitter");
                    }
                    else if (command == CMD_COMPONENT_ARM_DISARM)
                    {
                        result = RESULT_DENIED;
                        statusText(SEVERITY_WARNING, "Arm/disarm: only from the transmitter");
                    }
                    else if (command == CMD_REQUEST_MESSAGE)
                    {
                        const uint32_t id = static_cast<uint32_t>(m.f32(0));
                        for (Stream& s : streams)
                        {
                            if (s.id != id) continue;
                            s.nextMs = nowMs;
                            result = RESULT_ACCEPTED;
                        }
                    }
                    ackPending = true;
                    ackCommand = command;
                    ackResult = result;
                    ackSystem = m.sysid;
                    ackComponent = m.compid;
                    break;
                }
                case Mavlink::Msg::MISSION_REQUEST_LIST:
                    if (!forUs(m.u8(0))) break;
                    missionCountPending = true;
                    missionSystem = m.sysid;
                    missionComponent = m.compid;
                    missionType = m.u8(2);
                    break;
                default:
                    break;   // REQUEST_DATA_STREAM и прочее: частоты постоянные
            }
        }
    };
}
