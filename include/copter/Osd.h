#pragma once
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "copter/GeoZones.h"   // segmentDistance — стороны поля на радаре
#include "copter/ReturnBudget.h"   // formatReserve — запас до дома

// ============================================================
// OSD коптера — что рисуется поверх картинки камеры (чип AT7456E/MAX7456,
// hal/Max7456.h): экран 30 столбцов × 16 строк (PAL) или 13 (NTSC). В
// цифровых очках (MSP DisplayPort, copter/DisplayPort.h) экран больше — до
// 60 × 22: размер задаёт setCanvas(), позиции элементов — те же настройки.
//
// Шрифт в чипе — шрифт Betaflight (его зашивает производитель полётника):
// латиница, цифры и значки (батарея, спутники, стрелки). Поэтому надписи —
// латиницей и короткие, как в BF: LOW BATTERY, RXLOSS, DISARMED…
//
// Раскладка — как в BF: у каждого элемента настройка osd_<имя>_pos (x + 32·y,
// бит 0x0800 — показан; биты 0x1000/0x2000 — профили 2 и 3 BF, у нас любой
// из трёх значит «показан»; бит 0x0400 — шестой бит x для HD). diff из BF
// переносится как есть. Умолчание — в пределах NTSC (13 строк):
//
//   ┌──────────────────────────────┐
//   │ LQ100        ANGL       ⊲12⊳ │ 0  связь · режим · спутники
//   │                       400MW  │ 1  мощность VTX
//   │                              │
//   │              +               │ 6  прицел
//   │         LOW BATTERY          │ 9  предупреждение (одно, главное)
//   │ 12.3A  1234MAH               │ 10 ток · мА·ч
//   │ ↑125M                 ▲12M   │ 11 домой: стрелка и расстояние · высота
//   │ 25.2V  4.20V          ⏱02:13 │ 12 батарея · банка · время в полёте
//   └──────────────────────────────┘
//
// После полёта (DISARM) — экран статистики (osd_stat_*), пока не двинули
// газ или тангаж вверх, не заармили снова или не прошла минута.
//
// Без Arduino: собирает экран в буфер, чип пишет драйвер — только то, что
// поменялось.
// ============================================================

namespace copter
{
    // Значки шрифта Betaflight (номера символов в чипе).
    namespace osdsym
    {
        constexpr uint8_t RSSI = 0x01;
        constexpr uint8_t AH_RIGHT = 0x02;        // боковая шкала горизонта: середина справа
        constexpr uint8_t AH_LEFT = 0x03;         // и слева
        constexpr uint8_t THROTTLE = 0x04;
        constexpr uint8_t VOLT = 0x06;
        constexpr uint8_t MAH = 0x07;
        constexpr uint8_t METRE = 0x0C;
        constexpr uint8_t TEMP_C = 0x0E;
        constexpr uint8_t HOME = 0x11;
        constexpr uint8_t RPM = 0x12;
        constexpr uint8_t AH_DECORATION = 0x13;   // боковая шкала горизонта
        constexpr uint8_t SAT_L = 0x1E;
        constexpr uint8_t SAT_R = 0x1F;
        constexpr uint8_t WATT = 0x57;
        constexpr uint8_t ARROW_SOUTH = 0x60;   // 16 стрелок: 0x60 юг, 0x64 восток, 0x68 север, 0x6C запад
        constexpr uint8_t SPEED = 0x70;
        constexpr uint8_t CROSSHAIR = 0x73;
        constexpr uint8_t LINK_QUALITY = 0x7B;
        constexpr uint8_t ALTITUDE = 0x7F;
        constexpr uint8_t AH_BAR9_0 = 0x80;       // 9 знаков линии горизонта: 0x80 — у верха знака … 0x88 — у низа
        constexpr uint8_t LAT = 0x89;
        constexpr uint8_t LON = 0x98;
        constexpr uint8_t AMP = 0x9A;
        constexpr uint8_t ON_M = 0x9B;
        constexpr uint8_t FLY_TIME = 0x9C;
        constexpr uint8_t KPH = 0x9E;
        constexpr uint8_t MPS = 0x9F;
    }

    // Стрелка шрифта BF на угол относительно носа (0 — вперёд/вверх, по часовой).
    inline uint8_t osdArrow(float relativeDeg)
    {
        int k = static_cast<int>(lroundf(relativeDeg / 22.5f));
        k = ((8 - k) % 16 + 16) % 16;
        return static_cast<uint8_t>(osdsym::ARROW_SOUTH + k);
    }

    // ---- раскладка: позиции как в BF ----

    constexpr uint16_t OSD_VISIBLE = 0x0800;              // osd_*_pos: показан (профиль 1 BF)
    constexpr uint16_t OSD_PROFILE_MASK = 0x3800;         // профили 1–3 BF
    constexpr uint16_t OSD_POS_MAX = 0x3FFF;

    constexpr uint16_t osdPos(uint8_t x, uint8_t y, bool visible = true)
    {
        return static_cast<uint16_t>((x & 0x1F) | ((y & 0x1F) << 5) | ((x & 0x20) << 5) | (visible ? OSD_VISIBLE : 0));
    }
    inline uint8_t osdPosX(uint16_t p) { return static_cast<uint8_t>((p & 0x1F) | ((p >> 5) & 0x20)); }
    inline uint8_t osdPosY(uint16_t p) { return static_cast<uint8_t>((p >> 5) & 0x1F); }
    inline bool osdPosVisible(uint16_t p) { return (p & OSD_PROFILE_MASK) != 0; }

    // Элементы — по именам настроек BF (osd_<name>_pos).
    enum OsdElement : uint8_t
    {
        OSD_LINK_QUALITY,
        OSD_FLYMODE,
        OSD_GPS_SATS,
        OSD_VTX_CHANNEL,
        OSD_CROSSHAIRS,
        OSD_WARNINGS,
        OSD_CURRENT_DRAW,
        OSD_MAH_DRAWN,
        OSD_HOME_DIR,
        OSD_HOME_DIST,
        OSD_ALTITUDE,
        OSD_MAIN_BATT_VOLTAGE,
        OSD_AVG_CELL_VOLTAGE,
        OSD_FLYTIME,
        OSD_THROTTLE,
        OSD_GPS_SPEED,
        OSD_NUMERICAL_VARIO,
        OSD_CRAFT_NAME,
        OSD_POWER,
        OSD_GPS_LAT,
        OSD_GPS_LON,
        OSD_RSSI_VALUE,
        OSD_PREFLIGHT,   // своё: до ARM — батарея, GPS, пульт одной строкой (P08)
        OSD_FENCE,       // своё: до края геозабора и стрелка к нему (P44)
        OSD_FENCE_MAP,   // своё: радар геозабора 9 × 5 (P44)
        OSD_AH,          // искусственный горизонт (osd_ah_pos — середина)
        OSD_AH_SBAR,     // боковые шкалы горизонта
        OSD_TIM_1,       // время с включения (таймер 1 BF, ON)
        OSD_ESC_TMP,     // самый горячий регулятор, °C (EDT)
        OSD_ESC_RPM,     // обороты каждого мотора (двунаправленный DShot), столбиком
        OSD_ADJUSTMENT_RANGE,   // подстройка в полёте: что и сколько (adjrange)
        OSD_RTH_RESERVE, // своё: запас сверх пути домой, мм:сс (copter/ReturnBudget.h, P17)
        OSD_ELEMENT_COUNT
    };

    struct OsdElementInfo
    {
        const char* name;    // osd_<name>_pos
        uint16_t def;        // умолчание (с битом «показан» или без)
        const char* text;    // что это, по-русски
    };

    inline const OsdElementInfo& osdElementInfo(uint8_t e)
    {
        static const OsdElementInfo table[OSD_ELEMENT_COUNT] = {
            { "link_quality", osdPos(1, 0), "качество связи (LQ), %" },
            { "flymode", osdPos(13, 0), "режим полёта (ANGL, ACRO, RESC, !FS!)" },
            { "gps_sats", osdPos(24, 0), "спутники GPS" },
            { "vtx_channel", osdPos(23, 1), "мощность видеопередатчика (PIT — на земле)" },
            { "crosshairs", osdPos(14, 6), "прицел" },
            { "warnings", osdPos(9, 9), "главное предупреждение (по центру поля в 12 знаков)" },
            { "current", osdPos(1, 10), "ток, А" },
            { "mah_drawn", osdPos(8, 10), "израсходовано, мА·ч" },
            { "home_dir", osdPos(1, 11), "стрелка домой" },
            { "home_dist", osdPos(2, 11), "расстояние домой" },
            { "altitude", osdPos(23, 11), "высота от точки ARM" },
            { "vbat", osdPos(1, 12), "напряжение батареи" },
            { "avg_cell_voltage", osdPos(8, 12), "напряжение на банку" },
            { "tim_2", osdPos(22, 12), "время в полёте (таймер 2 BF)" },
            { "throttle", osdPos(1, 2, false), "газ, %" },
            { "gps_speed", osdPos(23, 2, false), "скорость по GPS, км/ч" },
            { "vario_num", osdPos(23, 10, false), "вертикальная скорость, м/с" },
            { "craft_name", osdPos(10, 12, false), "имя коптера (craft_name)" },
            { "power", osdPos(15, 10, false), "мощность, Вт" },
            { "gps_lat", osdPos(1, 3, false), "широта — найти упавший" },
            { "gps_lon", osdPos(1, 4, false), "долгота" },
            { "rssi_value", osdPos(6, 0, false), "сила сигнала пульта (RSSI), %" },
            { "preflight", osdPos(1, 8), "до ARM: батарея, GPS, пульт (BATT OK  GPS OK  RX OK)" },
            { "fence", osdPos(22, 8), "до края геозабора, м, и стрелка к нему" },
            { "fence_map", osdPos(20, 3), "радар геозабора 9 × 5: край, дом, нос вверх" },
            { "ah", osdPos(14, 6, false), "искусственный горизонт (позиция — середина линии в 9 знаков)" },
            { "ah_sbar", osdPos(14, 6, false), "боковые шкалы горизонта (позиция — середина)" },
            { "tim_1", osdPos(1, 1, false), "время с включения (таймер 1 BF)" },
            { "esc_tmp", osdPos(23, 9, false), "температура самого горячего регулятора, °C" },
            { "esc_rpm", osdPos(1, 5, false), "обороты моторов, по строке на мотор" },
            { "adjustment_range", osdPos(6, 4), "подстройка в полёте крутилкой: что и новое значение (2 с)" },
            { "rth_reserve", osdPos(8, 11), "запас до возврата: сколько ещё лететь и успеть домой с ветром и просадкой (+мм:сс, − мигает — пора)" },
        };
        return table[e < OSD_ELEMENT_COUNT ? e : 0];
    }

    // Строки статистики после полёта — по именам BF (osd_stat_<name>).
    enum OsdStat : uint8_t
    {
        OSD_STAT_TIM_2,
        OSD_STAT_MAX_ALT,
        OSD_STAT_MAX_SPD,
        OSD_STAT_MAX_DIST,
        OSD_STAT_MIN_BATT,
        OSD_STAT_END_BATT,
        OSD_STAT_USED_MAH,
        OSD_STAT_MAX_CURR,
        OSD_STAT_MIN_LINK_QUALITY,
        OSD_STAT_OVERLOAD,   // своё: перегрузки по току за полёт (copter/EscGuard.h)
        OSD_STAT_MIN_RTH_RESERVE,   // своё: наименьший запас до дома за полёт (copter/ReturnBudget.h)
        OSD_STAT_COUNT
    };

    struct OsdNamedFlag
    {
        const char* name;
        bool def;
        const char* text;
    };

    inline const OsdNamedFlag& osdStatInfo(uint8_t s)
    {
        static const OsdNamedFlag table[OSD_STAT_COUNT] = {
            { "tim_2", true, "время в полёте" },
            { "max_alt", true, "наибольшая высота" },
            { "max_spd", true, "наибольшая скорость по GPS" },
            { "max_dist", true, "дальше всего от дома" },
            { "min_batt", true, "наименьшее напряжение батареи" },
            { "endbatt", false, "напряжение после посадки" },
            { "used_mah", true, "израсходовано мА·ч" },
            { "max_curr", true, "наибольший ток" },
            { "min_link_quality", true, "наименьшее качество связи" },
            { "overload", true, "перегрузки по току: сколько раз регулятор и батарея (если были)" },
            { "min_rth_reserve", true, "наименьший запас до дома: сколько ещё можно было лететь и вернуться" },
        };
        return table[s < OSD_STAT_COUNT ? s : 0];
    }

    // Какие предупреждения показывать — по именам BF (osd_warn_<name>).
    enum OsdWarn : uint8_t
    {
        OSD_WARN_ARMING_DISABLE,
        OSD_WARN_BATT_NOT_FULL,
        OSD_WARN_BATT_WARNING,
        OSD_WARN_BATT_CRITICAL,
        OSD_WARN_FAIL_SAFE,
        OSD_WARN_LINK_QUALITY,
        OSD_WARN_OVERLOAD,   // своё: ESC OVERLOAD, BATT OVERLOAD, CURRENT LIMIT (copter/EscGuard.h)
        OSD_WARN_VTX_HOT,    // своё: VTX без ARM и обдува греется (copter/Vtx.h, VtxHeatWatch)
        OSD_WARN_TRAINING,   // своё: учебные ограничения (copter/TrainingLimits.h)
        OSD_WARN_RSSI,
        OSD_WARN_POSHOLD,    // своё: POS HOLD включён, а держать нечем (copter/PositionHold.h)
        OSD_WARN_GPS_SPOOF,  // своё: GPS подменяют (copter/GpsIntegrity.h)
        OSD_WARN_GEOFENCE,   // своё: геозабор (copter/Geofence.h)
        OSD_WARN_LAUNCH_CONTROL,   // LAUNCH: launch control ждёт рывка (copter/LaunchControl.h)
        OSD_WARN_RTH,        // своё: RTH NOW — запас кончился, NO RETURN — ветер не пустит (copter/ReturnBudget.h)
        OSD_WARN_COUNT
    };

    inline const OsdNamedFlag& osdWarnInfo(uint8_t w)
    {
        static const OsdNamedFlag table[OSD_WARN_COUNT] = {
            { "arming_disable", true, "без ARM — почему не армится, словом (NO RADIO, THR DOWN…)" },
            { "batt_not_full", true, "подключили не полную батарею (BATT < FULL)" },
            { "batt_warning", true, "LOW BATTERY" },
            { "batt_critical", true, "BATT CRITICAL" },
            { "fail_safe", true, "FAILSAFE и RXLOSS" },
            { "link_quality", true, "связь хуже osd_link_quality_alarm (LINK QUALITY)" },
            { "overload", true, "перегрузка по току: ESC OVERLOAD, BATT OVERLOAD, CURRENT LIMIT" },
            { "vtx_hot", true, "VTX без ARM греется на полной мощности (VTX HOT)" },
            { "training", true, "учебные ограничения: ALT LIMIT, FENCE, FENCE RETURN, SPEED LIMIT" },
            { "rssi", true, "сигнал пульта слабее osd_rssi_alarm (RSSI LOW)" },
            { "poshold", true, "POS HOLD не держит место: POSHOLD NO GPS, POSHOLD NO MAG, POSHOLD FAIL — летит как ALTHOLD" },
            { "gps_spoof", true, "GPS подменяют: GPS SPOOF — GPS выключен из навигации до посадки" },
            { "geofence", true, "геозабор: FENCE у края, FENCE RETURN — ведёт назад, FENCE NO GPS, FENCE LAND, FENCE ALT" },
            { "launch_control", true, "launch control ждёт рывка газом (LAUNCH)" },
            { "rth", true, "запас до дома: RTH NOW — пора домой, NO RETURN — против ветра не долететь" },
        };
        return table[w < OSD_WARN_COUNT ? w : 0];
    }
    static_assert(OSD_WARN_COUNT <= 16 && OSD_STAT_COUNT <= 16, "OsdLayout::warnings/stats — 16 бит: расширить");

    // Что и где показывать (из настроек; умолчание — как в таблицах выше).
    struct OsdLayout
    {
        uint16_t pos[OSD_ELEMENT_COUNT];
        uint16_t stats = 0;            // биты OsdStat
        uint16_t warnings = 0;         // биты OsdWarn
        uint16_t altAlarmM = 100;      // osd_alt_alarm: выше — высота мигает (0 — нет)
        uint16_t capAlarmMah = 2200;   // osd_cap_alarm: больше — мА·ч мигают (0 — нет)
        uint8_t linkQualityAlarm = 80; // osd_link_quality_alarm: ниже — LQ мигает и предупреждение
        uint8_t rssiAlarm = 20;        // osd_rssi_alarm: ниже — RSSI мигает и предупреждение
        uint8_t ahMaxPitch = 20;       // osd_ah_max_pit: тангаж, при котором линия уходит на AH_ROWS строк
        uint8_t ahMaxRoll = 40;        // osd_ah_max_rol: крен больше — линия наклонена как при нём
        bool ahInvert = false;         // osd_ah_invert: линия в другую сторону
        uint8_t escTempAlarm = 0;      // osd_esc_temp_alarm: горячее — °C мигают (0 — нет)

        OsdLayout()
        {
            for (uint8_t e = 0; e < OSD_ELEMENT_COUNT; ++e) pos[e] = osdElementInfo(e).def;
            for (uint8_t s = 0; s < OSD_STAT_COUNT; ++s)
            {
                if (osdStatInfo(s).def) stats = static_cast<uint16_t>(stats | (1u << s));
            }
            for (uint8_t w = 0; w < OSD_WARN_COUNT; ++w)
            {
                if (osdWarnInfo(w).def) warnings = static_cast<uint16_t>(warnings | (1u << w));
            }
        }

        bool stat(OsdStat s) const { return (stats >> s) & 1u; }
        bool warn(OsdWarn w) const { return (warnings >> w) & 1u; }
    };

    // Что показать.
    struct OsdData
    {
        bool armed = false;
        bool failsafe = false;
        const char* mode = "ACRO";          // ACRO, ANGL, HOR, ALTH, POSH
        bool rescue = false;                // GPS Rescue летит домой — режим RESC, как в BF
        bool rescueAbort = false;           // возврат невозможен — садится на месте
        bool rescueBlind = false;           // домой вслепую: GPS подменён или заглушён (copter/DeadReckonHome.h)
        int16_t linkQuality = -1;           // %, −1 — неизвестно
        int16_t rssi = -1;                  // %, −1 — неизвестно (copter/Rssi.h)
        bool linkLost = false;
        float volts = 0.0f, cellVolts = 0.0f;
        bool hasCurrent = false;
        float amps = 0.0f, mahDrawn = 0.0f;
        uint8_t batteryState = 1;           // BatteryState: 0 нет, 1 OK, 2 WARNING, 3 CRITICAL
        bool batteryNotFull = false;        // подключили не полную (vbat_full_cell_voltage)
        uint32_t flightSeconds = 0;
        float altitudeM = 0.0f;
        float climbMs = 0.0f;
        float throttle = 0.0f;              // 0…1
        bool gpsPresent = false;
        bool gpsFix = false;
        uint8_t satellites = 0;
        float speedKmh = 0.0f;
        double latitude = 0.0, longitude = 0.0;
        bool gpsLastKnown = false;          // фикса нет, координаты — последняя точка с фиксом
        bool home = false;
        float homeDistanceM = 0.0f, homeRelativeDeg = 0.0f;
        uint16_t vtxMw = 0;                 // 0 — нет VTX
        bool vtxPit = false;
        const char* armBlock = nullptr;     // слово (armBlockWord), почему не армится (только без ARM)
        const char* craftName = nullptr;
        bool blink = true;                  // фаза мигания (2 Гц): false — тревожные значения гаснут
        bool exitStats = false;             // газ или тангаж вверх — убрать статистику
        const char* overload = nullptr;     // ESC OVERLOAD / BATT OVERLOAD / CURRENT LIMIT (copter/EscGuard.h) или nullptr
        const char* posHold = nullptr;      // POSHOLD NO GPS / NO MAG / FAIL (copter/PositionHold.h) или nullptr
        bool gpsSpoof = false;              // GPS подменяют (copter/GpsIntegrity.h)
        bool launchControl = false;         // launch control ждёт рывка газом
        const char* training = nullptr;     // учебные ограничения: ALT LIMIT, FENCE… (copter/TrainingLimits.h) или nullptr
        // геозабор (copter/Geofence.h): радиус (0 — нет), предупреждение; место — homeDistanceM/homeRelativeDeg
        float fenceRadiusM = 0.0f;
        const char* fence = nullptr;        // FENCE, FENCE RETURN… или nullptr
        // поле геозабора (P44 б, GeoZones.h): стороны рядом с коптером в осях носа
        // {вперёд1, вправо1, вперёд2, вправо2} м от коптера; ближний край (поле или круг)
        static constexpr uint8_t FENCE_EDGES_MAX = 24;
        bool fencePolygon = false;          // поле есть и место известно
        uint8_t fenceEdgeCount = 0;
        float fenceEdges[FENCE_EDGES_MAX][4] = {};
        float fenceMarginM = 0.0f;          // до ближнего края, м (< 0 — за ним)
        float fenceEdgeRelDeg = 0.0f;       // куда ближний край относительно носа
        float fenceScaleM = 0.0f;           // радар: столько метров — FENCE_MAP_SPAN знаков
        bool vtxHot = false;                // VTX без ARM греется (copter/Vtx.h, VtxHeatWatch)
        uint16_t escOverloads = 0, batteryOverloads = 0;   // за этот полёт
        float rollDeg = 0.0f, pitchDeg = 0.0f;              // ориентация: + вправо, + нос вверх
        uint32_t onSeconds = 0;                             // с включения платы
        bool hasEscTemp = false;                            // EDT прислал температуру хоть одного
        int16_t escTempC = 0;                               // самый горячий регулятор
        static constexpr uint8_t ESC_MAX = 8;
        static constexpr uint32_t NO_RPM = 0xFFFFFFFFu;     // мотор не ответил
        uint8_t escRpmCount = 0;                            // 0 — оборотов по DShot нет
        uint32_t escRpm[ESC_MAX] = {};                      // об/мин
        // запас до возврата (copter/ReturnBudget.h): 0 — неизвестно, 1 — OK, 2 — пора, 3 — ветер не пустит
        uint8_t rthVerdict = 0;
        int32_t rthReserveS = 0;
        const char* craftWarning = nullptr;                 // своё предупреждение борта — первым (самолёт: FS RTH, STALL…)
        const char* adjustName = nullptr;                   // подстройка в полёте (copter/Adjustments.h) — 2 с после
        int adjustValue = 0;
    };

    // Статистика полёта для экрана после DISARM.
    class OsdStats
    {
    public:
        static constexpr uint32_t SHOW_MS = 60000;      // не дольше минуты
        static constexpr uint32_t MIN_FLIGHT_S = 1;     // случайный ARM на столе — без статистики

        void update(const OsdData& d, uint32_t nowMs)
        {
            if (d.armed)
            {
                if (!wasArmed) reset();
                showing = false;
                flightSeconds = d.flightSeconds;
                maxAltM = fmaxf(maxAltM, d.altitudeM);
                if (d.gpsFix) maxSpeedKmh = fmaxf(maxSpeedKmh, d.speedKmh);
                if (d.home) maxDistM = fmaxf(maxDistM, d.homeDistanceM);
                if (d.batteryState != 0 && d.volts > 0.5f) minVolts = minVolts > 0.0f ? fminf(minVolts, d.volts) : d.volts;
                mah = d.mahDrawn;
                if (d.hasCurrent) maxAmps = fmaxf(maxAmps, d.amps);
                if (d.linkQuality >= 0) minLq = minLq < 0 ? d.linkQuality : (d.linkQuality < minLq ? d.linkQuality : minLq);
                escOverloads = d.escOverloads;
                batteryOverloads = d.batteryOverloads;
                // запас считался (OK или RTH NOW) — наименьший за полёт
                if (d.rthVerdict == 1 || d.rthVerdict == 2)
                {
                    if (!hasRthReserve || d.rthReserveS < minRthReserveS) minRthReserveS = d.rthReserveS;
                    hasRthReserve = true;
                }
            }
            else if (wasArmed && flightSeconds >= MIN_FLIGHT_S)
            {
                showing = true;
                shownAtMs = nowMs;
            }
            if (!d.armed && showing)
            {
                endVolts = d.volts;
                if (d.exitStats || nowMs - shownAtMs > SHOW_MS) showing = false;
            }
            hasCurrent = hasCurrent || d.hasCurrent;
            wasArmed = d.armed;
        }

        bool isShowing() const { return showing; }

        uint32_t flightSeconds = 0;
        float maxAltM = 0.0f, maxSpeedKmh = 0.0f, maxDistM = 0.0f;
        float minVolts = 0.0f, endVolts = 0.0f;
        float mah = 0.0f, maxAmps = 0.0f;
        int16_t minLq = -1;
        uint16_t escOverloads = 0, batteryOverloads = 0;
        bool hasCurrent = false;
        bool hasRthReserve = false;
        int32_t minRthReserveS = 0;

    private:
        void reset()
        {
            const bool keepCurrent = hasCurrent;
            *this = OsdStats();
            hasCurrent = keepCurrent;
        }

        bool wasArmed = false;
        bool showing = false;
        uint32_t shownAtMs = 0;
    };

    class OsdScreen
    {
    public:
        static constexpr uint8_t COLS = 30;        // аналог: 30 столбцов
        static constexpr uint8_t SD_ROWS = 16;     // PAL; у NTSC — 13
        static constexpr uint8_t MAX_COLS = 60;    // цифровые очки: до 60 × 22 (DJI с WTFOS)
        static constexpr uint8_t MAX_ROWS = 22;
        static constexpr uint8_t WARNING_FIELD = 12;   // поле предупреждений BF

        OsdScreen() { clear(); }

        // Строк на экране в 30 столбцов (аналог) — столбцы не трогает.
        void setRows(uint8_t n) { rows = n > MAX_ROWS ? MAX_ROWS : n; }
        // Размер экрана: аналог 30 × 16/13, очки — что сказали они или настройки.
        void setCanvas(uint8_t c, uint8_t r)
        {
            cols = c < 1 ? 1 : c > MAX_COLS ? MAX_COLS : c;
            rows = r < 1 ? 1 : r > MAX_ROWS ? MAX_ROWS : r;
        }
        uint8_t rowCount() const { return rows; }
        uint8_t colCount() const { return cols; }
        // Отступ слева для блока в 30 столбцов (меню, статистика) — по центру экрана.
        uint8_t centerOffset() const { return cols > COLS ? static_cast<uint8_t>((cols - COLS) / 2) : 0; }
        uint8_t at(uint8_t row, uint8_t col) const { return row < MAX_ROWS && col < MAX_COLS ? cells[row][col] : ' '; }

        void clear() { memset(cells, ' ', sizeof(cells)); }

        // Текст — заглавными (в шрифте только они).
        void print(uint8_t row, uint8_t col, const char* text)
        {
            for (; *text && col < cols && row < rows; ++text, ++col)
            {
                cells[row][col] = static_cast<uint8_t>(toupper(static_cast<unsigned char>(*text)));
            }
        }

        void put(uint8_t row, uint8_t col, uint8_t symbol)
        {
            if (row < rows && col < cols) cells[row][col] = symbol;
        }

        // Весь экран из данных: раскладка по умолчанию, без статистики.
        void compose(const OsdData& d)
        {
            static const OsdLayout layout;
            compose(d, layout, nullptr);
        }

        // Весь экран из данных по раскладке; статистика показывается — она вместо элементов.
        void compose(const OsdData& d, const OsdLayout& l, const OsdStats* stats)
        {
            clear();
            if (stats && stats->isShowing())
            {
                composeStats(*stats, l);
                return;
            }
            char s[32];
            // горизонт и шкалы — первыми: прицел и цифры остаются поверх линии
            static const uint8_t under[] = { OSD_AH_SBAR, OSD_AH };
            for (uint8_t e : under) drawAt(e, d, l, s, sizeof(s));
            for (uint8_t e = 0; e < OSD_ELEMENT_COUNT; ++e)
            {
                if (e != OSD_AH && e != OSD_AH_SBAR) drawAt(e, d, l, s, sizeof(s));
            }
        }

        static constexpr int AH_HALF = 4;          // линия горизонта — 9 знаков
        static constexpr int AH_ROWS = 4;          // osd_ah_max_pit — на столько строк вверх или вниз
        static constexpr int AH_LEVELS = 9;        // 9 положений линии внутри знака
        static constexpr int AH_SIDEBAR_X = 7;     // шкалы — на 7 знаков от середины
        static constexpr int AH_SIDEBAR_H = 3;     // и по 3 строки вверх и вниз

        // Самое важное, что сейчас не так (или nullptr). Все предупреждения включены.
        static const char* warningText(const OsdData& d)
        {
            static const OsdLayout all;
            return warningText(d, all);
        }

        static const char* warningText(const OsdData& d, const OsdLayout& l)
        {
            if (d.craftWarning) return d.craftWarning;
            if (d.rescueAbort) return "RESCUE FAIL";
            if (d.rescueBlind) return "BLIND RTH";
            if (l.warn(OSD_WARN_FAIL_SAFE) && d.failsafe) return "FAILSAFE";
            if (l.warn(OSD_WARN_FAIL_SAFE) && d.linkLost) return "RXLOSS";
            if (l.warn(OSD_WARN_BATT_CRITICAL) && d.batteryState == 3) return "BATT CRITICAL";
            if (l.warn(OSD_WARN_GPS_SPOOF) && d.gpsSpoof) return "GPS SPOOF";
            if (l.warn(OSD_WARN_RTH) && d.armed && !d.rescue && d.rthVerdict == 2) return "RTH NOW";
            if (l.warn(OSD_WARN_RTH) && d.armed && !d.rescue && d.rthVerdict == 3) return "NO RETURN";
            if (l.warn(OSD_WARN_GEOFENCE) && d.armed && d.fence) return d.fence;
            if (l.warn(OSD_WARN_POSHOLD) && d.armed && d.posHold) return d.posHold;
            if (l.warn(OSD_WARN_OVERLOAD) && d.armed && d.overload) return d.overload;
            if (l.warn(OSD_WARN_TRAINING) && d.armed && d.training) return d.training;
            if (l.warn(OSD_WARN_LAUNCH_CONTROL) && d.armed && d.launchControl) return "LAUNCH";
            if (l.warn(OSD_WARN_BATT_WARNING) && d.batteryState == 2) return "LOW BATTERY";
            if (l.warn(OSD_WARN_LINK_QUALITY) && d.armed && d.linkQuality >= 0 && l.linkQualityAlarm > 0 &&
                d.linkQuality < l.linkQualityAlarm)
            {
                return "LINK QUALITY";
            }
            if (l.warn(OSD_WARN_RSSI) && d.armed && d.rssi >= 0 && l.rssiAlarm > 0 && d.rssi < l.rssiAlarm) return "RSSI LOW";
            if (l.warn(OSD_WARN_VTX_HOT) && !d.armed && d.vtxHot) return "VTX HOT";
            if (l.warn(OSD_WARN_BATT_NOT_FULL) && !d.armed && d.batteryNotFull) return "BATT < FULL";
            if (l.warn(OSD_WARN_ARMING_DISABLE) && !d.armed && d.armBlock) return d.armBlock;
            if (!d.armed) return "DISARMED";
            return nullptr;
        }

    private:
        void drawAt(uint8_t e, const OsdData& d, const OsdLayout& l, char* s, size_t n)
        {
            const uint16_t p = l.pos[e];
            if (!osdPosVisible(p)) return;
            const uint8_t x = osdPosX(p), y = osdPosY(p);
            if (y >= rows || x >= cols) return;   // NTSC: строки 13–15 не видны
            drawElement(static_cast<OsdElement>(e), x, y, d, l, s, n);
        }

        void putAt(int row, int col, uint8_t symbol)
        {
            if (row >= 0 && col >= 0 && row < 256 && col < 256) put(static_cast<uint8_t>(row), static_cast<uint8_t>(col), symbol);
        }

        // Линия горизонта как за окном: нос вверх — линия ниже, крен вправо —
        // правый край выше. Каждый знак — одна из 9 высот линии, так что она
        // идёт ровно, без ступенек в целую строку.
        void drawHorizon(uint8_t x, uint8_t y, const OsdData& d, const OsdLayout& l)
        {
            const float maxPit = l.ahMaxPitch > 0 ? static_cast<float>(l.ahMaxPitch) : 1.0f;
            const float maxRol = fminf(89.0f, static_cast<float>(l.ahMaxRoll));
            float pitch = fmaxf(-maxPit, fminf(maxPit, d.pitchDeg));
            float roll = fmaxf(-maxRol, fminf(maxRol, d.rollDeg));
            if (l.ahInvert)
            {
                pitch = -pitch;
                roll = -roll;
            }
            const float shift = pitch / maxPit * AH_ROWS;                       // строк вниз
            const float slope = tanf(roll * 0.017453293f) / CELL_ASPECT;       // строк вверх на знак вправо
            for (int i = -AH_HALF; i <= AH_HALF; ++i)
            {
                const int sub = static_cast<int>(lroundf((shift - i * slope) * AH_LEVELS)) + AH_LEVELS / 2;
                const int r = static_cast<int>(floorf(static_cast<float>(sub) / AH_LEVELS));
                if (r < -AH_ROWS || r > AH_ROWS) continue;
                putAt(y + r, x + i, static_cast<uint8_t>(osdsym::AH_BAR9_0 + (sub - r * AH_LEVELS)));
            }
        }

        void drawSidebars(uint8_t x, uint8_t y)
        {
            for (int r = -AH_SIDEBAR_H; r <= AH_SIDEBAR_H; ++r)
            {
                putAt(y + r, x - AH_SIDEBAR_X, r ? osdsym::AH_DECORATION : osdsym::AH_LEFT);
                putAt(y + r, x + AH_SIDEBAR_X, r ? osdsym::AH_DECORATION : osdsym::AH_RIGHT);
            }
        }

        void drawElement(OsdElement e, uint8_t x, uint8_t y, const OsdData& d, const OsdLayout& l, char* s, size_t n)
        {
            switch (e)
            {
                case OSD_LINK_QUALITY:
                    if (d.linkQuality < 0) return;
                    if (!d.blink && l.linkQualityAlarm > 0 && d.linkQuality < l.linkQualityAlarm) return;
                    put(y, x, osdsym::LINK_QUALITY);
                    snprintf(s, n, "%d", d.linkQuality);
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_RSSI_VALUE:
                    if (d.rssi < 0) return;
                    if (!d.blink && l.rssiAlarm > 0 && d.rssi < l.rssiAlarm) return;
                    put(y, x, osdsym::RSSI);
                    snprintf(s, n, "%d", d.rssi);
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_FLYMODE:
                    print(y, x, d.rescue ? "RESC" : d.failsafe ? "!FS!" : d.mode);
                    return;
                case OSD_GPS_SATS:
                    if (!d.gpsPresent) return;
                    put(y, x, osdsym::SAT_L);
                    put(y, static_cast<uint8_t>(x + 1), osdsym::SAT_R);
                    snprintf(s, n, "%u", d.satellites);
                    print(y, static_cast<uint8_t>(x + 2), s);
                    return;
                case OSD_VTX_CHANNEL:
                    if (!d.vtxMw) return;
                    if (d.vtxPit) snprintf(s, n, "PIT");
                    else snprintf(s, n, "%uMW", d.vtxMw);
                    print(y, x, s);
                    return;
                case OSD_CROSSHAIRS:
                    put(y, x, osdsym::CROSSHAIR);
                    return;
                case OSD_WARNINGS:
                {
                    const char* w = warningText(d, l);
                    if (!w) return;
                    const int len = static_cast<int>(strlen(w));
                    const int col = x + (WARNING_FIELD > len ? (WARNING_FIELD - len) / 2 : 0);
                    print(y, static_cast<uint8_t>(col), w);
                    return;
                }
                case OSD_CURRENT_DRAW:
                    if (!d.hasCurrent) return;
                    snprintf(s, n, "%.1f", static_cast<double>(d.amps));
                    printWithSymbol(y, x, s, osdsym::AMP);
                    return;
                case OSD_MAH_DRAWN:
                    if (!d.hasCurrent) return;
                    if (!d.blink && l.capAlarmMah > 0 && d.mahDrawn >= l.capAlarmMah) return;
                    snprintf(s, n, "%d", static_cast<int>(d.mahDrawn));
                    printWithSymbol(y, x, s, osdsym::MAH);
                    return;
                case OSD_HOME_DIR:
                    if (d.home) put(y, x, osdArrow(d.homeRelativeDeg));
                    return;
                case OSD_HOME_DIST:
                    if (!d.home) return;
                    formatDistance(s, n, d.homeDistanceM);
                    print(y, x, s);
                    return;
                case OSD_ALTITUDE:
                    if (!d.blink && l.altAlarmM > 0 && d.altitudeM > l.altAlarmM) return;
                    put(y, x, osdsym::ALTITUDE);
                    snprintf(s, n, "%d", static_cast<int>(lroundf(d.altitudeM)));
                    printWithSymbol(y, static_cast<uint8_t>(x + 1), s, osdsym::METRE);
                    return;
                case OSD_MAIN_BATT_VOLTAGE:
                    if (d.batteryState == 0) return;
                    if (!d.blink && d.batteryState >= 2) return;
                    snprintf(s, n, "%.1f", static_cast<double>(d.volts));
                    printWithSymbol(y, x, s, osdsym::VOLT);
                    return;
                case OSD_AVG_CELL_VOLTAGE:
                    if (d.batteryState == 0) return;
                    snprintf(s, n, "%.2f", static_cast<double>(d.cellVolts));
                    printWithSymbol(y, x, s, osdsym::VOLT);
                    return;
                case OSD_FLYTIME:
                    put(y, x, osdsym::FLY_TIME);
                    formatTime(s, n, d.flightSeconds);
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_THROTTLE:
                    put(y, x, osdsym::THROTTLE);
                    snprintf(s, n, "%d", static_cast<int>(lroundf(fmaxf(0.0f, fminf(1.0f, d.throttle)) * 100.0f)));
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_GPS_SPEED:
                    if (!d.gpsFix) return;
                    put(y, x, osdsym::SPEED);
                    snprintf(s, n, "%d", static_cast<int>(lroundf(d.speedKmh)));
                    printWithSymbol(y, static_cast<uint8_t>(x + 1), s, osdsym::KPH);
                    return;
                case OSD_NUMERICAL_VARIO:
                    snprintf(s, n, "%+.1f", static_cast<double>(d.climbMs));
                    printWithSymbol(y, x, s, osdsym::MPS);
                    return;
                case OSD_CRAFT_NAME:
                    if (d.craftName && *d.craftName) print(y, x, d.craftName);
                    return;
                case OSD_POWER:
                    if (!d.hasCurrent) return;
                    snprintf(s, n, "%d", static_cast<int>(lroundf(d.volts * d.amps)));
                    printWithSymbol(y, x, s, osdsym::WATT);
                    return;
                case OSD_GPS_LAT:
                case OSD_GPS_LON:
                    if (!d.gpsFix && !d.gpsLastKnown) return;
                    // фикс пропал — последняя точка, значок мигает (найти упавший)
                    if (d.gpsFix || d.blink) put(y, x, e == OSD_GPS_LAT ? osdsym::LAT : osdsym::LON);
                    snprintf(s, n, "%.7f", e == OSD_GPS_LAT ? d.latitude : d.longitude);
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_PREFLIGHT:
                    if (d.armed) return;
                    preflightText(d, s, n);
                    print(y, x, s);
                    return;
                case OSD_FENCE:
                {
                    if (!d.armed) return;
                    float margin, dir;
                    if (d.fencePolygon)
                    {
                        // поле: до ближней стороны (или круга, если он ближе) — main_copter
                        margin = d.fenceMarginM;
                        dir = d.fenceEdgeRelDeg;
                        if (!d.blink && margin < 20.0f) return;
                    }
                    else
                    {
                        if (!d.home || d.fenceRadiusM <= 0.0f) return;
                        margin = d.fenceRadiusM - d.homeDistanceM;
                        // у края (как FENCE) — мигает
                        if (!d.blink && margin < fminf(0.2f * d.fenceRadiusM, 20.0f)) return;
                        dir = d.homeRelativeDeg + 180.0f;   // ближний край круга — прямо от дома
                    }
                    put(y, x, osdArrow(dir));
                    snprintf(s, n, "%d", static_cast<int>(lroundf(margin)));
                    printWithSymbol(y, static_cast<uint8_t>(x + 1), s, osdsym::METRE);
                    return;
                }
                case OSD_FENCE_MAP:
                    if (!d.armed) return;
                    if (!d.fencePolygon && (!d.home || d.fenceRadiusM <= 0.0f)) return;
                    drawFenceMap(x, y, d);
                    return;
                case OSD_AH:
                    drawHorizon(x, y, d, l);
                    return;
                case OSD_AH_SBAR:
                    drawSidebars(x, y);
                    return;
                case OSD_TIM_1:
                    put(y, x, osdsym::ON_M);
                    formatTime(s, n, d.onSeconds);
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                case OSD_ESC_TMP:
                    if (!d.hasEscTemp) return;
                    if (!d.blink && l.escTempAlarm > 0 && d.escTempC >= l.escTempAlarm) return;
                    snprintf(s, n, "%d", d.escTempC);
                    printWithSymbol(y, x, s, osdsym::TEMP_C);
                    return;
                case OSD_ESC_RPM:
                    for (uint8_t m = 0; m < d.escRpmCount && m < OsdData::ESC_MAX; ++m)
                    {
                        if (d.escRpm[m] == OsdData::NO_RPM) snprintf(s, n, "---");
                        else snprintf(s, n, "%lu", static_cast<unsigned long>(d.escRpm[m]));
                        printWithSymbol(static_cast<uint8_t>(y + m), x, s, osdsym::RPM);
                    }
                    return;
                case OSD_ADJUSTMENT_RANGE:
                    if (!d.adjustName) return;
                    snprintf(s, n, "%s %d", d.adjustName, d.adjustValue);
                    print(y, x, s);
                    return;
                case OSD_RTH_RESERVE:
                {
                    if (!d.armed || d.rthVerdict == 0) return;
                    if (d.rthVerdict >= 2 && !d.blink) return;
                    put(y, x, osdsym::HOME);
                    if (d.rthVerdict == 3)
                    {
                        print(y, static_cast<uint8_t>(x + 1), "WIND");
                        return;
                    }
                    const int32_t r = d.rthReserveS;
                    s[0] = r < 0 ? '-' : '+';
                    formatTime(s + 1, n - 1, static_cast<uint32_t>(r < 0 ? -r : r));
                    print(y, static_cast<uint8_t>(x + 1), s);
                    return;
                }
                case OSD_ELEMENT_COUNT:
                default:
                    return;
            }
        }

    public:
        static constexpr uint8_t FENCE_MAP_COLS = 9;   // радар геозабора
        static constexpr uint8_t FENCE_MAP_ROWS = 5;
        static constexpr float FENCE_MAP_SPAN = 3.5f;  // радиус забора — столько ширин знака (весь круг виден из дома)
        static constexpr float CELL_ASPECT = 1.5f;     // знак аналогового OSD выше, чем шире (12 × 18 точек)

    private:
        // Радар: коптер в середине носом вверх (стрелка), край забора — точки,
        // за краем — пусто, дом — значок дома. Масштаб постоянный: радиус —
        // FENCE_MAP_SPAN знаков; у края круг уходит за рамку, край — рядом.
        void drawFenceMap(uint8_t x, uint8_t y, const OsdData& d)
        {
            const bool circle = d.home && d.fenceRadiusM > 0.0f;
            const float scale = d.fencePolygon && d.fenceScaleM > 1.0f ? d.fenceScaleM : d.fenceRadiusM;
            const float cell = fmaxf(1.0f, scale) / FENCE_MAP_SPAN;   // м на ширину знака
            // дом в осях носа: вперёд и вправо от коптера, м
            const float rel = d.homeRelativeDeg * 0.017453293f;
            const float homeFwd = d.homeDistanceM * cosf(rel), homeRight = d.homeDistanceM * sinf(rel);
            const int cc = FENCE_MAP_COLS / 2, cr = FENCE_MAP_ROWS / 2;
            for (int r = 0; r < FENCE_MAP_ROWS; ++r)
            {
                for (int c = 0; c < FENCE_MAP_COLS; ++c)
                {
                    // середина знака относительно коптера и относительно дома, в осях носа
                    const float cRight = (c - cc) * cell, cFwd = (cr - r) * cell * CELL_ASPECT;
                    const float right = cRight - homeRight;
                    const float fwd = cFwd - homeFwd;
                    const float distM = sqrtf(right * right + fwd * fwd);
                    // знак задевает край: край ближе половины знака (по высоте он больше; с запасом — без дыр)
                    const float half = 0.55f * cell * (fabsf(fwd) > fabsf(right) ? CELL_ASPECT : 1.0f);
                    bool edge = circle && fabsf(distM - d.fenceRadiusM) <= half;
                    // стороны поля: задевает ли знак (прямоугольник ≈ эллипс — сжимаем высоту)
                    for (uint8_t k = 0; !edge && d.fencePolygon && k < d.fenceEdgeCount; ++k)
                    {
                        const float* e = d.fenceEdges[k];
                        edge = segmentDistance(cRight, cFwd / CELL_ASPECT, e[1], e[0] / CELL_ASPECT, e[3], e[2] / CELL_ASPECT) <=
                               0.55f * cell;
                    }
                    if (edge) put(static_cast<uint8_t>(y + r), static_cast<uint8_t>(x + c), '.');
                }
            }
            // дом — в его знак, если в рамке
            const int hc = cc + static_cast<int>(lroundf(homeRight / cell));
            const int hr = cr - static_cast<int>(lroundf(homeFwd / (cell * CELL_ASPECT)));
            if (hc >= 0 && hc < FENCE_MAP_COLS && hr >= 0 && hr < FENCE_MAP_ROWS && (hc != cc || hr != cr))
                put(static_cast<uint8_t>(y + hr), static_cast<uint8_t>(x + hc), osdsym::HOME);
            // коптер — стрелка носом вверх; за краем — мигает
            const bool outside = d.fencePolygon ? d.fenceMarginM < 0.0f : d.homeDistanceM > d.fenceRadiusM;
            if (!outside || d.blink)
                put(static_cast<uint8_t>(y + cr), static_cast<uint8_t>(x + cc), osdArrow(0.0f));
        }

    private:

        // Короткий список перед ARM (P08): что не готово — словом, готово — OK.
        // Не больше 28 знаков: «NOT FULL  GPS WAIT  NO RADIO».
        static void preflightText(const OsdData& d, char* s, size_t n)
        {
            const char* bat = nullptr;
            if (d.batteryState >= 2) bat = "BATT LOW";
            else if (d.batteryNotFull) bat = "NOT FULL";
            else if (d.batteryState == 1) bat = "BATT OK";
            const char* gps = d.gpsPresent ? (d.gpsFix ? "GPS OK" : "GPS WAIT") : nullptr;
            const char* rx = d.linkLost ? "NO RADIO" : "RX OK";
            snprintf(s, n, "%s%s%s%s%s", bat ? bat : "", bat ? "  " : "", gps ? gps : "", gps ? "  " : "", rx);
        }

        void composeStats(const OsdStats& st, const OsdLayout& l)
        {
            char s[24];
            // блок в 30 столбцов и 12 строк: на большом экране очков — по центру
            const uint8_t ox = centerOffset();
            uint8_t row = rows > SD_ROWS ? static_cast<uint8_t>((rows - 12) / 2) : rows > 13 ? 2 : 1;
            print(row++, static_cast<uint8_t>(ox + 8), "--- STATS ---");
            auto line = [&](const char* label, const char* value) {
                if (row >= rows) return;
                print(row, static_cast<uint8_t>(ox + 2), label);
                print(row, static_cast<uint8_t>(ox + 18), value);
                ++row;
            };
            if (l.stat(OSD_STAT_TIM_2))
            {
                formatTime(s, sizeof(s), st.flightSeconds);
                line("FLY TIME", s);
            }
            if (l.stat(OSD_STAT_MAX_ALT))
            {
                snprintf(s, sizeof(s), "%dM", static_cast<int>(lroundf(st.maxAltM)));
                line("MAX ALTITUDE", s);
            }
            if (l.stat(OSD_STAT_MAX_SPD) && st.maxSpeedKmh > 0.0f)
            {
                snprintf(s, sizeof(s), "%dKM/H", static_cast<int>(lroundf(st.maxSpeedKmh)));
                line("MAX SPEED", s);
            }
            if (l.stat(OSD_STAT_MAX_DIST) && st.maxDistM > 0.0f)
            {
                formatDistance(s, sizeof(s), st.maxDistM);
                line("MAX DISTANCE", s);
            }
            if (l.stat(OSD_STAT_MIN_BATT) && st.minVolts > 0.0f)
            {
                snprintf(s, sizeof(s), "%.1fV", static_cast<double>(st.minVolts));
                line("MIN BATTERY", s);
            }
            if (l.stat(OSD_STAT_END_BATT) && st.endVolts > 0.5f)
            {
                snprintf(s, sizeof(s), "%.1fV", static_cast<double>(st.endVolts));
                line("END BATTERY", s);
            }
            if (l.stat(OSD_STAT_USED_MAH) && st.hasCurrent)
            {
                snprintf(s, sizeof(s), "%d", static_cast<int>(st.mah));
                line("USED MAH", s);
            }
            if (l.stat(OSD_STAT_MAX_CURR) && st.hasCurrent)
            {
                snprintf(s, sizeof(s), "%.1fA", static_cast<double>(st.maxAmps));
                line("MAX CURRENT", s);
            }
            if (l.stat(OSD_STAT_MIN_LINK_QUALITY) && st.minLq >= 0)
            {
                snprintf(s, sizeof(s), "%d", st.minLq);
                line("MIN LINK", s);
            }
            if (l.stat(OSD_STAT_OVERLOAD) && (st.escOverloads || st.batteryOverloads))
            {
                if (st.escOverloads && st.batteryOverloads) snprintf(s, sizeof(s), "ESC%u BAT%u", static_cast<unsigned>(st.escOverloads), static_cast<unsigned>(st.batteryOverloads));
                else if (st.escOverloads) snprintf(s, sizeof(s), "ESC %uX", static_cast<unsigned>(st.escOverloads));
                else snprintf(s, sizeof(s), "BATT %uX", static_cast<unsigned>(st.batteryOverloads));
                line("OVERLOAD", s);
            }
            if (l.stat(OSD_STAT_MIN_RTH_RESERVE) && st.hasRthReserve)
            {
                formatReserve(s, sizeof(s), st.minRthReserveS);
                line("MIN RTH RESERVE", s);
            }
        }

        void printWithSymbol(uint8_t row, uint8_t col, const char* text, uint8_t symbol)
        {
            print(row, col, text);
            put(row, static_cast<uint8_t>(col + strlen(text)), symbol);
        }

        static void formatTime(char* out, size_t size, uint32_t seconds)
        {
            snprintf(out, size, "%02lu:%02lu", static_cast<unsigned long>(seconds / 60 % 100),
                     static_cast<unsigned long>(seconds % 60));
        }

        static void formatDistance(char* out, size_t size, float m)
        {
            if (m < 1000.0f) snprintf(out, size, "%dM", static_cast<int>(lroundf(m)));
            else snprintf(out, size, "%.1fKM", static_cast<double>(m / 1000.0f));
        }

        uint8_t cells[MAX_ROWS][MAX_COLS];
        uint8_t rows = SD_ROWS;
        uint8_t cols = COLS;
    };
}
