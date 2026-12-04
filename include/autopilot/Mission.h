#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "autopilot/Navigation.h"
#include "config/Config.h"

// ============================================================
// МИССИЯ ПО ТОЧКАМ (режим AUTO)
//
// Mission — список точек в памяти платы: широта/долгота (1e-7 °),
// высота над домом (м), действие, круги, скорость, радиус. Хранится в
// Preferences ("mission"/"items") — переживает выключение. Загружается
// только целиком и только без ARM: Studio шлёт точки по одной в
// черновик и подтверждает числом точек и CRC32 (как у zlib) — сошлось,
// черновик становится миссией и пишется во флеш; не сошлось — старая
// миссия остаётся.
//
// Одна точка — 16 байт (little-endian), по ним и CRC:
//   int32 lat·1e7 | int32 lon·1e7 | int16 высота, м | u8 действие |
//   u8 кругов | u8 скорость, м/с (0 — круизная) | u8 0 | u16 радиус, м (0 — LOITER_RADIUS)
//
// MissionRunner — исполнитель: участок от предыдущей точки (для первой —
// от места включения AUTO) до текущей по наведению L1 (Guidance::l1Bank),
// высота — плавно от высоты начала участка к высоте точки. Точка взята,
// когда ближе MISSION_ACCEPT_RADIUS_M или самолёт перелетел её
// поперечную линию (промах не заставляет возвращаться). Действия:
//   WAYPOINT — пролёт;
//   LOITER   — N кругов по часовой вокруг точки (0 — круги без конца);
//   LAND     — заход по линии с глиссадой MISSION_LAND_SLOPE, у земли —
//              выравнивание как AUTO_LAND (мотор выключен). Последняя.
// Точки кончились (не посадкой) — DONE: Autopilot летит домой (RTH).
// Чистая логика — тестируется на ПК (test_mission).
// ============================================================

enum class MissionAction : uint8_t
{
    WAYPOINT = 0,
    LOITER = 1,
    LAND = 2,
    COUNT
};

struct MissionItem
{
    int32_t latE7 = 0;
    int32_t lonE7 = 0;
    int16_t altitudeM = 0;      // над домом
    MissionAction action = MissionAction::WAYPOINT;
    uint8_t turns = 0;          // LOITER: сколько кругов, 0 — без конца
    uint8_t speedMs = 0;        // воздушная скорость участка (с Пито), 0 — круизная
    uint16_t radiusM = 0;       // LOITER: радиус, 0 — LOITER_RADIUS_M

    GeoPoint point() const
    {
        GeoPoint p;
        p.lat = latE7 / 1e7;
        p.lon = lonE7 / 1e7;
        return p;
    }

    bool valid() const
    {
        return latE7 >= -900000000 && latE7 <= 900000000 && lonE7 >= -1800000000 && lonE7 <= 1800000000 &&
               static_cast<uint8_t>(action) < static_cast<uint8_t>(MissionAction::COUNT) &&
               !(latE7 == 0 && lonE7 == 0);
    }
};

namespace MissionNames
{
    inline const char* action(MissionAction a)
    {
        switch (a)
        {
            case MissionAction::WAYPOINT: return "WP";
            case MissionAction::LOITER:   return "LOITER";
            case MissionAction::LAND:     return "LAND";
            default:                      return "?";
        }
    }
}

class Mission
{
public:
    static constexpr uint8_t MAX_ITEMS = Config::MISSION_MAX_ITEMS;
    static constexpr size_t ITEM_BYTES = 16;

    uint8_t count() const { return itemCount; }
    const MissionItem& item(uint8_t index) const { return items[index < MAX_ITEMS ? index : 0]; }
    uint32_t crc() const { return crcOf(items, itemCount); }

    // Заменить целиком (проверено вызывающим). false — пусто/слишком много/битая точка.
    bool assign(const MissionItem* source, uint8_t n)
    {
        if (n > MAX_ITEMS) return false;
        for (uint8_t i = 0; i < n; ++i)
        {
            if (!source[i].valid()) return false;
            if (source[i].action == MissionAction::LAND && i + 1 != n) return false;   // посадка — последняя
        }
        for (uint8_t i = 0; i < n; ++i) items[i] = source[i];
        itemCount = n;
        ++revision;
        return true;
    }

    // Меняется при каждой новой миссии — исполнитель начинает её с начала.
    uint32_t getRevision() const { return revision; }

    // --- двоичный вид ---

    static void encode(const MissionItem& it, uint8_t* out)
    {
        put32(out, static_cast<uint32_t>(it.latE7));
        put32(out + 4, static_cast<uint32_t>(it.lonE7));
        out[8] = static_cast<uint8_t>(static_cast<uint16_t>(it.altitudeM) & 0xFF);
        out[9] = static_cast<uint8_t>(static_cast<uint16_t>(it.altitudeM) >> 8);
        out[10] = static_cast<uint8_t>(it.action);
        out[11] = it.turns;
        out[12] = it.speedMs;
        out[13] = 0;
        out[14] = static_cast<uint8_t>(it.radiusM & 0xFF);
        out[15] = static_cast<uint8_t>(it.radiusM >> 8);
    }

    static MissionItem decode(const uint8_t* in)
    {
        MissionItem it;
        it.latE7 = static_cast<int32_t>(get32(in));
        it.lonE7 = static_cast<int32_t>(get32(in + 4));
        it.altitudeM = static_cast<int16_t>(static_cast<uint16_t>(in[8] | (in[9] << 8)));
        it.action = static_cast<MissionAction>(in[10]);
        it.turns = in[11];
        it.speedMs = in[12];
        it.radiusM = static_cast<uint16_t>(in[14] | (in[15] << 8));
        return it;
    }

    static uint32_t crcOf(const MissionItem* list, uint8_t n)
    {
        uint32_t c = 0xFFFFFFFFu;
        uint8_t bytes[ITEM_BYTES];
        for (uint8_t i = 0; i < n; ++i)
        {
            encode(list[i], bytes);
            for (size_t b = 0; b < ITEM_BYTES; ++b)
            {
                c ^= bytes[b];
                for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
            }
        }
        return ~c;
    }

    // --- флеш ---

    void load()
    {
        Preferences prefs;
        if (!prefs.begin(NVS_NAMESPACE, true)) return;
        uint8_t raw[MAX_ITEMS * ITEM_BYTES];
        const size_t length = prefs.getBytes("items", raw, sizeof(raw));
        prefs.end();
        if (length == 0 || length % ITEM_BYTES != 0) return;

        MissionItem loaded[MAX_ITEMS];
        const uint8_t n = static_cast<uint8_t>(length / ITEM_BYTES);
        for (uint8_t i = 0; i < n; ++i) loaded[i] = decode(raw + i * ITEM_BYTES);
        if (!assign(loaded, n))
        {
            Serial.println("Mission: во флеше битая миссия — пропущена");
            return;
        }
        Serial.print("Mission: загружена, точек ");
        Serial.println(n);
    }

    bool save() const
    {
        Preferences prefs;
        if (!prefs.begin(NVS_NAMESPACE, false)) return false;
        uint8_t raw[MAX_ITEMS * ITEM_BYTES];
        for (uint8_t i = 0; i < itemCount; ++i) encode(items[i], raw + i * ITEM_BYTES);
        bool ok;
        if (itemCount == 0) ok = prefs.remove("items") || !prefs.isKey("items");
        else ok = prefs.putBytes("items", raw, itemCount * ITEM_BYTES) == itemCount * ITEM_BYTES;
        prefs.end();
        return ok;
    }

private:
    static constexpr const char* NVS_NAMESPACE = "mission";

    MissionItem items[MAX_ITEMS];
    uint8_t itemCount = 0;
    uint32_t revision = 0;

    static void put32(uint8_t* p, uint32_t v)
    {
        p[0] = static_cast<uint8_t>(v);
        p[1] = static_cast<uint8_t>(v >> 8);
        p[2] = static_cast<uint8_t>(v >> 16);
        p[3] = static_cast<uint8_t>(v >> 24);
    }

    static uint32_t get32(const uint8_t* p)
    {
        return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    }
};

// ------------------------------------------------------------
// Загрузка с ПК: текстовые команды "mis ..." (после STX, как "live").
//   mis clear                     — очистить черновик;
//   mis wp <latE7> <lonE7> <alt> <действие> <кругов> <скорость> <радиус>
//                                 — добавить точку в черновик;
//   mis save <N> <crc hex>        — черновик -> миссия + флеш (без ARM);
//   mis get                       — "@wp i ..." по точке и итог "@mis {...}".
// Ответы — строки "@mis {...}" (ok/error, count, crc).
// ------------------------------------------------------------
class MissionUpload
{
public:
    explicit MissionUpload(Mission* target) : mission(target) {}

    // armed — с ARM миссию не меняем. true — команда наша.
    bool handle(const char* command, bool armed, Print& out)
    {
        if (!mission || strncmp(command, "mis", 3) != 0 || (command[3] != ' ' && command[3] != '\0')) return false;
        const char* rest = command[3] ? command + 4 : command + 3;

        if (strcmp(rest, "clear") == 0)
        {
            draftCount = 0;
            draftBroken = false;
            reply(out, true, nullptr);
            return true;
        }
        if (strncmp(rest, "wp ", 3) == 0)
        {
            MissionItem it;
            if (draftCount >= Mission::MAX_ITEMS || !parseItem(rest + 3, it))
            {
                draftBroken = true;
                reply(out, false, draftCount >= Mission::MAX_ITEMS ? "слишком много точек" : "плохая точка");
                return true;
            }
            draft[draftCount++] = it;
            return true;   // без ответа: точек много, Studio ждёт только итог
        }
        if (strncmp(rest, "save ", 5) == 0)
        {
            char* end = nullptr;
            const long n = strtol(rest + 5, &end, 10);
            const uint32_t crc = static_cast<uint32_t>(strtoul(end, nullptr, 16));
            if (armed) { reply(out, false, "в ARM миссию не меняем"); return true; }
            if (draftBroken || n != draftCount) { reply(out, false, "не все точки дошли"); return true; }
            if (Mission::crcOf(draft, draftCount) != crc) { reply(out, false, "CRC не сошлась"); return true; }
            if (!mission->assign(draft, draftCount)) { reply(out, false, "посадка не последняя или точка вне Земли"); return true; }
            if (!mission->save()) { reply(out, false, "не записалось во флеш"); return true; }
            Serial.print("Mission: новая миссия, точек ");
            Serial.println(mission->count());
            reply(out, true, nullptr);
            return true;
        }
        if (strcmp(rest, "get") == 0)
        {
            for (uint8_t i = 0; i < mission->count(); ++i)
            {
                const MissionItem& it = mission->item(i);
                out.printf("@wp %u %ld %ld %d %u %u %u %u\n", static_cast<unsigned>(i), static_cast<long>(it.latE7),
                           static_cast<long>(it.lonE7), static_cast<int>(it.altitudeM),
                           static_cast<unsigned>(it.action), static_cast<unsigned>(it.turns),
                           static_cast<unsigned>(it.speedMs), static_cast<unsigned>(it.radiusM));
            }
            reply(out, true, nullptr);
            return true;
        }
        reply(out, false, "неизвестная команда mis");
        return true;
    }

    static bool parseItem(const char* text, MissionItem& it)
    {
        long v[7];
        const char* p = text;
        for (int i = 0; i < 7; ++i)
        {
            char* end = nullptr;
            v[i] = strtol(p, &end, 10);
            if (end == p) return false;
            p = end;
        }
        while (*p == ' ') ++p;
        if (*p) return false;
        if (v[2] < -1000 || v[2] > 10000 || v[3] < 0 || v[3] >= static_cast<long>(MissionAction::COUNT) ||
            v[4] < 0 || v[4] > 255 || v[5] < 0 || v[5] > 255 || v[6] < 0 || v[6] > 10000)
        {
            return false;
        }
        it.latE7 = static_cast<int32_t>(v[0]);
        it.lonE7 = static_cast<int32_t>(v[1]);
        it.altitudeM = static_cast<int16_t>(v[2]);
        it.action = static_cast<MissionAction>(v[3]);
        it.turns = static_cast<uint8_t>(v[4]);
        it.speedMs = static_cast<uint8_t>(v[5]);
        it.radiusM = static_cast<uint16_t>(v[6]);
        return it.valid();
    }

private:
    Mission* mission;
    MissionItem draft[Mission::MAX_ITEMS];
    uint8_t draftCount = 0;
    bool draftBroken = false;

    void reply(Print& out, bool ok, const char* error) const
    {
        out.printf("@mis {\"ok\":%s,\"count\":%u,\"crc\":\"%08lx\",\"draft\":%u", ok ? "true" : "false",
                   static_cast<unsigned>(mission->count()), static_cast<unsigned long>(mission->crc()),
                   static_cast<unsigned>(draftCount));
        if (error) out.printf(",\"error\":\"%s\"", error);
        out.print("}\n");
    }
};

// ------------------------------------------------------------
// Исполнитель миссии
// ------------------------------------------------------------

// Что делать самолёту в этом такте (MissionRunner::update).
struct MissionGuidance
{
    enum class Kind : uint8_t { LEG, ORBIT, FLARE, DONE };
    Kind kind = Kind::DONE;
    float bankDeg = 0;          // LEG: крен по L1
    float targetCourseDeg = 0;  // LEG/FLARE: куда целится
    float altitudeM = 0;        // желаемая высота над домом
    float airspeedMs = 0;       // 0 — круизная
    bool landing = false;       // заход на посадку: газ не выше CRUISE_THROTTLE_MIN_PCT
    GeoPoint orbitCenter;       // ORBIT
    float orbitRadiusM = 0;
};

class MissionRunner
{
public:
    enum class State : uint8_t { IDLE, LEG, LOITER, LAND, FLARE, DONE };

    State getState() const { return state; }
    uint8_t getIndex() const { return index; }
    // Номер текущей точки для людей (1..N), 0 — миссия не идёт.
    uint8_t getItemNumber() const { return (state == State::IDLE || state == State::DONE) ? 0 : index + 1; }
    float getTurnsDone() const { return turnAngleDeg / 360.0f; }

    // ARM / новая миссия — начать с первой точки.
    void restart()
    {
        state = State::IDLE;
        index = 0;
        started = false;
    }

    // Включили AUTO (заново или после потери связи): продолжить с текущей
    // точки; уже всё выполнено — начать сначала. Первая точка — участок
    // от места включения.
    void begin(const Mission& mission, const GeoPoint& position, float altitudeM)
    {
        if (revision != mission.getRevision())
        {
            revision = mission.getRevision();
            restart();
        }
        if (state == State::DONE || index >= mission.count()) restart();
        if (mission.count() == 0)
        {
            state = State::DONE;
            return;
        }
        if (!started || index == 0)
        {
            legStart = position;
            legStartAltM = altitudeM;
        }
        started = true;
        enterItem(mission, state == State::LOITER || state == State::LAND || state == State::FLARE);
    }

    // position/courseDeg/groundSpeed — по GPS; altitudeM — над домом.
    MissionGuidance update(const Mission& mission, const GeoPoint& position, float courseDeg, float groundSpeedMs,
                           float altitudeM, float bankLimitDeg, float defaultRadiusM, float dtS)
    {
        MissionGuidance g;
        if (state == State::IDLE) begin(mission, position, altitudeM);
        if (state == State::DONE || index >= mission.count())
        {
            state = State::DONE;
            return g;
        }

        const MissionItem& it = mission.item(index);
        const GeoPoint target = it.point();
        g.airspeedMs = it.speedMs;

        if (state == State::LOITER)
        {
            const float radius = it.radiusM > 0 ? it.radiusM : defaultRadiusM;
            g.kind = MissionGuidance::Kind::ORBIT;
            g.orbitCenter = target;
            g.orbitRadiusM = radius;
            g.altitudeM = it.altitudeM;
            countTurns(target, position, radius);
            if (it.turns == 0 || turnAngleDeg < it.turns * 360.0f) return g;
            advance(mission, position, altitudeM);
            return update(mission, position, courseDeg, groundSpeedMs, altitudeM, bankLimitDeg, defaultRadiusM, 0);
        }

        // Участок legStart -> target.
        float startN = 0, startE = 0, legN, legE;
        Geo::offsetNE(legStart, position, startN, startE);
        Geo::offsetNE(legStart, target, legN, legE);
        const float legLength = sqrtf(legN * legN + legE * legE);
        float along = legLength;
        if (legLength > 1.0f) along = (startN * legN + startE * legE) / legLength;
        const float distance = Geo::distance(position, target);
        const float legBearing = legLength > 1.0f ? Geo::wrap360(atan2f(legE, legN) / static_cast<float>(Geo::DEG))
                                                  : Geo::bearing(position, target);

        if (state == State::FLARE)
        {
            g.kind = MissionGuidance::Kind::FLARE;
            g.targetCourseDeg = legBearing;
            g.altitudeM = it.altitudeM;
            return g;
        }

        const bool passed = legLength > 1.0f && along >= legLength;
        if (state == State::LAND)
        {
            // Глиссада от точки посадки назад по линии, не выше начала участка.
            // Цель высоты — с упреждением 1/NAV_ALT_GAIN секунд пути: контур
            // высоты отстаёт ровно на столько и иначе приходит в точку высоко.
            g.landing = true;
            const float lead = max(groundSpeedMs, 0.0f) / Config::NAV_ALT_GAIN;
            const float remaining = max(legLength - along - lead, 0.0f);
            g.altitudeM = min(legStartAltM, it.altitudeM + remaining * Config::MISSION_LAND_SLOPE);
            if (passed || distance < 1.0f || altitudeM <= it.altitudeM + Config::LAND_FLARE_ALTITUDE_M)
            {
                state = State::FLARE;
                return update(mission, position, courseDeg, groundSpeedMs, altitudeM, bankLimitDeg, defaultRadiusM, 0);
            }
        }
        else
        {
            const float k = legLength > 1.0f ? constrain(along / legLength, 0.0f, 1.0f) : 1.0f;
            g.altitudeM = legStartAltM + (it.altitudeM - legStartAltM) * k;

            const bool reached = distance < Config::MISSION_ACCEPT_RADIUS_M || passed;
            if (reached)
            {
                if (it.action == MissionAction::LOITER)
                {
                    state = State::LOITER;
                    turnAngleDeg = 0;
                    turnBearingValid = false;
                }
                else
                {
                    advance(mission, position, altitudeM);
                }
                return update(mission, position, courseDeg, groundSpeedMs, altitudeM, bankLimitDeg, defaultRadiusM, 0);
            }
        }

        g.kind = MissionGuidance::Kind::LEG;
        g.bankDeg = Guidance::l1Bank(legStart, target, position, courseDeg, groundSpeedMs, bankLimitDeg,
                                     &g.targetCourseDeg);
        (void)dtS;
        return g;
    }

private:
    State state = State::IDLE;
    uint8_t index = 0;
    bool started = false;
    uint32_t revision = 0xFFFFFFFFu;
    GeoPoint legStart;
    float legStartAltM = 0;
    float turnAngleDeg = 0;
    float lastBearingDeg = 0;
    bool turnBearingValid = false;

    void enterItem(const Mission& mission, bool keepState)
    {
        if (keepState) return;
        state = mission.item(index).action == MissionAction::LAND ? State::LAND : State::LEG;
    }

    void advance(const Mission& mission, const GeoPoint& position, float altitudeM)
    {
        const MissionItem& done = mission.item(index);
        legStart = done.point();
        legStartAltM = done.altitudeM;
        (void)position;
        (void)altitudeM;
        ++index;
        if (index >= mission.count())
        {
            state = State::DONE;
            return;
        }
        enterItem(mission, false);
    }

    // Круги считаются по углу вокруг центра, только у окружности.
    void countTurns(const GeoPoint& center, const GeoPoint& position, float radius)
    {
        const float distance = Geo::distance(center, position);
        if (fabsf(distance - radius) > radius * 0.5f)
        {
            turnBearingValid = false;
            return;
        }
        const float bearing = Geo::bearing(center, position);
        if (turnBearingValid)
        {
            const float step = Geo::wrap180(bearing - lastBearingDeg);
            if (step > 0) turnAngleDeg += step;   // по часовой — вперёд
        }
        lastBearingDeg = bearing;
        turnBearingValid = true;
    }
};
