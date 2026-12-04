// ============================================================
// МИССИЯ AUTO (autopilot/Mission.h): двоичный вид и CRC (как zlib —
// ту же считает Studio), загрузка командами "mis ...", хранение во
// флеше, исполнитель (переходы точек, круги, посадка) и наведение L1.
// Полёт по миссии в симуляторе — test_sim (test_sim_auto_mission_*).
//
// Запуск: pio test -e native -f native/test_mission
// ============================================================

#include <Arduino.h>
#include <unity.h>

#include <string>

#include "autopilot/Mission.h"
#include "helpers/TestSupport.h"

void setUp() { resetWorld(); }
void tearDown() {}

namespace
{
    struct TextOut : public Print
    {
        std::string text;
        size_t write(uint8_t c) override
        {
            text.push_back(static_cast<char>(c));
            return 1;
        }
        bool has(const char* s) const { return text.find(s) != std::string::npos; }
    };

    MissionItem item(int32_t lat, int32_t lon, int16_t alt, MissionAction a = MissionAction::WAYPOINT,
                     uint8_t turns = 0, uint8_t speed = 0, uint16_t radius = 0)
    {
        MissionItem it;
        it.latE7 = lat;
        it.lonE7 = lon;
        it.altitudeM = alt;
        it.action = a;
        it.turns = turns;
        it.speedMs = speed;
        it.radiusM = radius;
        return it;
    }

    // Точка north/east метров от базы.
    const GeoPoint BASE = [] { GeoPoint p; p.lat = 55.75; p.lon = 37.61; return p; }();

    MissionItem at(float north, float east, int16_t alt, MissionAction a = MissionAction::WAYPOINT, uint8_t turns = 0)
    {
        const GeoPoint p = Geo::moved(BASE, north, east);
        return item(static_cast<int32_t>(lround(p.lat * 1e7)), static_cast<int32_t>(lround(p.lon * 1e7)), alt, a,
                    turns);
    }

    GeoPoint ne(float north, float east) { return Geo::moved(BASE, north, east); }
}

// ------------------------------------------------------------
// Формат и CRC
// ------------------------------------------------------------

void test_encode_decode_roundtrip_and_zlib_crc()
{
    const MissionItem list[2] = {
        item(557500000, 376100000, 120, MissionAction::LOITER, 2, 0, 60),
        item(557510000, 376120000, -5, MissionAction::LAND, 0, 15, 0),
    };
    uint8_t raw[16];
    Mission::encode(list[1], raw);
    const MissionItem back = Mission::decode(raw);
    TEST_ASSERT_EQUAL_INT32(557510000, back.latE7);
    TEST_ASSERT_EQUAL_INT16(-5, back.altitudeM);
    TEST_ASSERT_EQUAL(MissionAction::LAND, back.action);
    TEST_ASSERT_EQUAL_UINT8(15, back.speedMs);

    // Эталон — python: zlib.crc32(struct.pack('<iihBBBBH', ...)).
    TEST_ASSERT_EQUAL_HEX32(0x07c066c5, Mission::crcOf(list, 1));
    TEST_ASSERT_EQUAL_HEX32(0x5ed1a30e, Mission::crcOf(list, 2));
}

void test_assign_rejects_land_not_last_and_bad_points()
{
    Mission m;
    const MissionItem landFirst[2] = {at(0, 0, 0, MissionAction::LAND), at(100, 0, 50)};
    TEST_ASSERT_FALSE(m.assign(landFirst, 2));
    const MissionItem zero[1] = {item(0, 0, 50)};
    TEST_ASSERT_FALSE(m.assign(zero, 1));
    const MissionItem badLat[1] = {item(950000000, 0, 50)};
    TEST_ASSERT_FALSE(m.assign(badLat, 1));
    TEST_ASSERT_EQUAL_UINT8(0, m.count());
    const MissionItem ok[2] = {at(100, 0, 50), at(0, 0, 0, MissionAction::LAND)};
    TEST_ASSERT_TRUE(m.assign(ok, 2));
    TEST_ASSERT_EQUAL_UINT8(2, m.count());
}

// ------------------------------------------------------------
// Загрузка командами
// ------------------------------------------------------------

void test_upload_save_persists_and_get_lists()
{
    Mission m;
    MissionUpload up(&m);
    TextOut out;
    TEST_ASSERT_TRUE(up.handle("mis clear", false, out));
    TEST_ASSERT_TRUE(up.handle("mis wp 557500000 376100000 120 1 2 0 60", false, out));
    TEST_ASSERT_TRUE(up.handle("mis wp 557510000 376120000 -5 2 0 15 0", false, out));
    out.text.clear();
    TEST_ASSERT_TRUE(up.handle("mis save 2 5ed1a30e", false, out));
    TEST_ASSERT_TRUE_MESSAGE(out.has("\"ok\":true"), out.text.c_str());
    TEST_ASSERT_TRUE(out.has("\"count\":2"));
    TEST_ASSERT_TRUE(out.has("\"crc\":\"5ed1a30e\""));

    // Флеш: новая миссия читается после "перезагрузки".
    Mission again;
    again.load();
    TEST_ASSERT_EQUAL_UINT8(2, again.count());
    TEST_ASSERT_EQUAL_HEX32(0x5ed1a30e, again.crc());

    out.text.clear();
    TEST_ASSERT_TRUE(up.handle("mis get", false, out));
    TEST_ASSERT_TRUE_MESSAGE(out.has("@wp 0 557500000 376100000 120 1 2 0 60\n"), out.text.c_str());
    TEST_ASSERT_TRUE(out.has("@wp 1 557510000 376120000 -5 2 0 15 0\n"));
}

void test_upload_refuses_bad_crc_missing_points_and_armed()
{
    Mission m;
    const MissionItem old[1] = {at(100, 0, 50)};
    m.assign(old, 1);
    const uint32_t oldCrc = m.crc();
    MissionUpload up(&m);
    TextOut out;

    up.handle("mis clear", false, out);
    up.handle("mis wp 557500000 376100000 120 1 2 0 60", false, out);
    out.text.clear();
    up.handle("mis save 1 deadbeef", false, out);
    TEST_ASSERT_TRUE(out.has("\"ok\":false"));
    TEST_ASSERT_TRUE(out.has("CRC"));

    out.text.clear();
    up.handle("mis save 2 07c066c5", false, out);
    TEST_ASSERT_TRUE(out.has("не все точки"));

    out.text.clear();
    up.handle("mis save 1 07c066c5", true, out);
    TEST_ASSERT_TRUE(out.has("ARM"));
    TEST_ASSERT_EQUAL_HEX32(oldCrc, m.crc());   // старая миссия цела

    out.text.clear();
    up.handle("mis wp 1 2 3", false, out);   // мало полей
    TEST_ASSERT_TRUE(out.has("плохая точка"));
    out.text.clear();
    up.handle("mis save 1 07c066c5", false, out);
    TEST_ASSERT_TRUE(out.has("не все точки"));   // черновик испорчен — только заново

    TEST_ASSERT_FALSE(up.handle("mission", false, out));
    TEST_ASSERT_FALSE(up.handle("live", false, out));
}

// ------------------------------------------------------------
// Наведение L1
// ------------------------------------------------------------

void test_l1_turns_toward_line_and_holds_on_it()
{
    // Линия на север; самолёт в 50 м справа (восток), летит на север —
    // крен влево (минус). На линии курсом по линии — крена нет.
    const GeoPoint a = ne(0, 0), b = ne(1000, 0);
    float aim = 0;
    const float right = Guidance::l1Bank(a, b, ne(200, 50), 0, 15, 40, &aim);
    TEST_ASSERT_LESS_THAN_FLOAT(-5.0f, right);
    TEST_ASSERT_GREATER_THAN_FLOAT(270.0f, aim);   // прицел на северо-запад
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, Guidance::l1Bank(a, b, ne(200, 0), 0, 15, 40));
    // Летит на юг (прочь) — самый крутой разворот, не больше предела.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 40.0f, fabsf(Guidance::l1Bank(a, b, ne(200, 0), 180, 15, 40)));
    // Далеко слева — к линии почти под прямым углом (вправо).
    Guidance::l1Bank(a, b, ne(200, -800), 0, 15, 40, &aim);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 90.0f, aim);
}

// ------------------------------------------------------------
// Исполнитель
// ------------------------------------------------------------

void test_runner_advances_on_radius_or_passing_line_then_done()
{
    Mission m;
    const MissionItem list[2] = {at(300, 0, 50), at(300, 300, 80)};
    m.assign(list, 2);
    MissionRunner r;
    r.begin(m, ne(0, 0), 20);
    TEST_ASSERT_EQUAL_UINT8(1, r.getItemNumber());

    MissionGuidance g = r.update(m, ne(150, 0), 0, 15, 35, 40, 50, 0.02f);
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::LEG, g.kind);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 35.0f, g.altitudeM);   // посередине 20 -> 50

    // Промахнулся на 40 м, но перелетел поперечную линию — точка взята.
    g = r.update(m, ne(305, -40), 0, 15, 50, 40, 50, 0.02f);
    TEST_ASSERT_EQUAL_UINT8(2, r.getItemNumber());
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::LEG, g.kind);

    g = r.update(m, ne(300, 290), 90, 15, 80, 40, 50, 0.02f);   // ближе 20 м
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::DONE, g.kind);
    TEST_ASSERT_EQUAL(MissionRunner::State::DONE, r.getState());
    TEST_ASSERT_EQUAL_UINT8(0, r.getItemNumber());

    // Снова AUTO после конца — с начала.
    r.begin(m, ne(300, 300), 80);
    TEST_ASSERT_EQUAL_UINT8(1, r.getItemNumber());
}

void test_runner_resumes_current_point_and_restarts_on_new_mission()
{
    Mission m;
    const MissionItem list[3] = {at(300, 0, 50), at(300, 300, 50), at(0, 300, 50)};
    m.assign(list, 3);
    MissionRunner r;
    r.begin(m, ne(0, 0), 50);
    r.update(m, ne(300, 0), 0, 15, 50, 40, 50, 0.02f);
    TEST_ASSERT_EQUAL_UINT8(2, r.getItemNumber());

    r.begin(m, ne(500, 500), 50);   // пилот выключал AUTO — продолжаем точку 2
    TEST_ASSERT_EQUAL_UINT8(2, r.getItemNumber());

    m.assign(list, 2);              // новая миссия — с начала
    r.begin(m, ne(0, 0), 50);
    TEST_ASSERT_EQUAL_UINT8(1, r.getItemNumber());
}

void test_runner_loiter_counts_turns()
{
    Mission m;
    const MissionItem list[2] = {at(0, 0, 60, MissionAction::LOITER, 2), at(500, 0, 60)};
    m.assign(list, 2);
    MissionRunner r;
    r.begin(m, ne(-300, 0), 60);
    MissionGuidance g = r.update(m, ne(-10, 0), 0, 15, 60, 40, 50, 0.02f);
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::ORBIT, g.kind);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, g.orbitRadiusM);

    // Облетаем круг 50 м по часовой: 1.9 оборота — ещё круги, 2.1 — дальше.
    for (int deg = 0; deg <= 684; deg += 10)
    {
        const float a = deg * static_cast<float>(Geo::DEG);
        g = r.update(m, ne(-50 * cosf(a), -50 * sinf(a)), 0, 15, 60, 40, 50, 0.02f);
    }
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::ORBIT, g.kind);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.9f, r.getTurnsDone());
    for (int deg = 690; deg <= 760; deg += 10)
    {
        const float a = deg * static_cast<float>(Geo::DEG);
        g = r.update(m, ne(-50 * cosf(a), -50 * sinf(a)), 0, 15, 60, 40, 50, 0.02f);
    }
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::LEG, g.kind);
    TEST_ASSERT_EQUAL_UINT8(2, r.getItemNumber());
}

void test_runner_land_glideslope_then_flare()
{
    Mission m;
    const MissionItem list[2] = {at(0, 0, 40), at(500, 0, 0, MissionAction::LAND)};
    m.assign(list, 2);
    MissionRunner r;
    r.begin(m, ne(-100, 0), 40);
    r.update(m, ne(0, 0), 0, 15, 40, 40, 50, 0.02f);
    TEST_ASSERT_EQUAL(MissionRunner::State::LAND, r.getState());

    MissionGuidance g = r.update(m, ne(100, 0), 0, 15, 40, 40, 50, 0.02f);   // 400 м · 0.12 = 48 -> не выше 40
    TEST_ASSERT_EQUAL_FLOAT(40.0f, g.altitudeM);
    // 200 м до точки, упреждение 15 / NAV_ALT_GAIN = 37.5 м -> (200 - 37.5) · 0.12 = 19.5 м.
    g = r.update(m, ne(300, 0), 0, 15, 30, 40, 50, 0.02f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, (200.0f - 15.0f / Config::NAV_ALT_GAIN) * Config::MISSION_LAND_SLOPE, g.altitudeM);
    TEST_ASSERT_TRUE(g.landing);
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::LEG, g.kind);

    g = r.update(m, ne(470, 0), 0, 15, 2.5f, 40, 50, 0.02f);                // ниже выравнивания
    TEST_ASSERT_EQUAL(MissionGuidance::Kind::FLARE, g.kind);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, g.targetCourseDeg);
    TEST_ASSERT_EQUAL_UINT8(2, r.getItemNumber());
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_encode_decode_roundtrip_and_zlib_crc);
    RUN_TEST(test_assign_rejects_land_not_last_and_bad_points);
    RUN_TEST(test_upload_save_persists_and_get_lists);
    RUN_TEST(test_upload_refuses_bad_crc_missing_points_and_armed);
    RUN_TEST(test_l1_turns_toward_line_and_holds_on_it);
    RUN_TEST(test_runner_advances_on_radius_or_passing_line_then_done);
    RUN_TEST(test_runner_resumes_current_point_and_restarts_on_new_mission);
    RUN_TEST(test_runner_loiter_counts_turns);
    RUN_TEST(test_runner_land_glideslope_then_flare);
    return UNITY_END();
}
