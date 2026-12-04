// ============================================================
// Замкнутые полёты: прошивка управления целиком + модель самолёта
// (helpers/PlaneSim.h, helpers/SimHarness.h). Каждый режим и
// функция проверяются в полёте: не "какую команду выдал", а "что
// в итоге сделал самолёт" — выровнялся, вернулся домой, сел, набрал
// высоту в термике.
//
// Траектории для графиков README:
//   OPENPLANE_SIM_DIR=docs/images/sim pio test -e native -f native/test_sim
//   python3 tools/plot_sim.py
//
// Запуск: pio test -e native -f native/test_sim
// ============================================================

#include <Arduino.h>
#include <unity.h>

#include <cmath>
#include <cstring>

#include "helpers/SimHarness.h"

void setUp() { resetWorld(); }
void tearDown() {}

namespace
{
    // Тумблеры стенда: SwC — MANUAL / STABILIZE / CRUISE, SwD — RTH,
    // SwB — геозабор, крутилки — сила стабилизации и скорость круиза.
    // Остальные режимы — как с дашборда (autopilot.setMode()).
    constexpr Binding TABLE[] = {
        Bind::modes  (Channels::SWC, MODE_MANUAL, MODE_STABILIZE, MODE_CRUISE),
        Bind::mode   (Channels::SWD, MODE_RTH),
        Bind::feature(Channels::SWB, Feature::GEOFENCE),
        Bind::knob   (Channels::VRA, Knob::STAB_GAIN),
        Bind::knob   (Channels::VRB, Knob::CRUISE_SPEED),
    };

    constexpr Binding TRIM_TABLE[] = {
        Bind::modes  (Channels::SWC, MODE_MANUAL, MODE_STABILIZE, MODE_CRUISE),
        Bind::feature(Channels::SWB, Feature::AUTO_TRIM),
    };

    using Sim = SimHarness<5>;

    constexpr uint16_t SWITCH_UP = 1000, SWITCH_MID = 1500, SWITCH_DOWN = 2000;

    // Взлёт "в воздухе": ровный полёт на высоте, режим MANUAL, заармлен.
    void startCruising(Sim& sim, double height, double speed, double headingDeg, uint16_t throttle = 1400)
    {
        sim.plane.setCruise(height, speed, headingDeg / 57.29578);
        sim.rc.set(Channels::SWC, SWITCH_UP);
        sim.arm();
        sim.rc.set(Channels::THROTTLE, throttle);
    }
}

void test_sim_stabilize_recovers_from_upset()
{
    Sim sim(TABLE, false, false, "stabilize");
    startCruising(sim, 60, 15, 0);
    sim.plane.s.roll = 50 / 57.29578;    // порыв кладёт на крыло
    sim.plane.s.pitch = -20 / 57.29578;
    sim.rc.set(Channels::SWC, SWITCH_MID);
    sim.run(3.0);
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, fabs(sim.rollDeg()));
    sim.run(3.0);
    TEST_ASSERT_LESS_THAN_FLOAT(2.0f, fabs(sim.rollDeg()));
    TEST_ASSERT_LESS_THAN_FLOAT(10.0f, fabs(sim.pitchDeg()));
    TEST_ASSERT_GREATER_THAN_FLOAT(40.0f, sim.plane.s.height);
}

void test_sim_cruise_holds_course_and_altitude_in_crosswind()
{
    Sim sim(TABLE, false, false, "cruise");
    startCruising(sim, 50, 15, 90);
    sim.plane.windNorth = 4;   // боковой ветер 4 м/с
    sim.rc.set(Channels::SWC, SWITCH_DOWN);
    double worstCourse = 0, worstAlt = 0;
    for (int i = 0; i < 30; ++i)
    {
        sim.run(1.0);
        if (i >= 10)
        {
            worstCourse = std::max(worstCourse, static_cast<double>(fabs(Geo::wrap180(static_cast<float>(sim.plane.groundCourse() * 57.29578 - 90)))));
            worstAlt = std::max(worstAlt, fabs(sim.plane.s.height - 50));
        }
    }
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, worstCourse);
    TEST_ASSERT_LESS_THAN_FLOAT(3.0f, worstAlt);
}

void test_sim_loiter_holds_circle()
{
    Sim sim(TABLE, false, false, "loiter");
    startCruising(sim, 50, 15, 0);
    sim.run(1.0);
    const double cn = sim.plane.s.north, ce = sim.plane.s.east;
    sim.autopilot.setMode(MODE_LOITER);
    sim.run(20);
    double minD = 1e9, maxD = 0, worstAlt = 0;
    for (int i = 0; i < 400; ++i)
    {
        sim.run(0.1);
        const double d = sim.distanceFrom(cn, ce);
        minD = std::min(minD, d);
        maxD = std::max(maxD, d);
        worstAlt = std::max(worstAlt, fabs(sim.plane.s.height - 50));
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(40.0f, minD);   // круг 50 м
    TEST_ASSERT_LESS_THAN_FLOAT(60.0f, maxD);
    TEST_ASSERT_LESS_THAN_FLOAT(3.0f, worstAlt);
}

void test_sim_rth_returns_and_circles_home()
{
    Sim sim(TABLE, false, false, "rth");
    startCruising(sim, 20, 15, 45);
    sim.run(40);   // улетели
    TEST_ASSERT_GREATER_THAN_FLOAT(500.0f, sim.distanceHome());
    sim.rc.set(Channels::SWD, SWITCH_DOWN);
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.distanceHome() < 80; }, 120));
    double farthest = 0, lowest = 1e9;
    for (int i = 0; i < 400; ++i)   // 40 с над домом
    {
        sim.run(0.1);
        farthest = std::max(farthest, sim.distanceHome());
        lowest = std::min(lowest, sim.plane.s.height);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(110.0f, farthest);
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::RTH_ALTITUDE_M - 5, lowest);
    TEST_ASSERT_EQUAL(MODE_RTH, sim.autopilot.getMode());
}

// P75a: честный IMU (настоящий фильтр по удельной силе и гироскопу в осях
// самолёта). В долгом круге и в RTH прошивка видит настоящий крен —
// прежний фильтр через доли секунды считал вираж "ровным", и самолёт
// уходил в спираль.
void test_sim_realistic_imu_sees_bank_in_loiter_and_rth()
{
    Sim sim(TABLE, false, false, "loiter_real_imu");
    sim.realisticImu = true;
    startCruising(sim, 50, 15, 0);
    sim.run(1.0);
    const double cn = sim.plane.s.north, ce = sim.plane.s.east;
    sim.autopilot.setMode(MODE_LOITER);
    sim.run(10);
    double worstRollErr = 0, maxBank = 0, minD = 1e9, maxD = 0, worstAlt = 0;
    for (int i = 0; i < 300; ++i)   // 30 с в круге
    {
        sim.run(0.1);
        worstRollErr = std::max(worstRollErr, fabs(sim.imu.data.roll - sim.rollDeg()));
        maxBank = std::max(maxBank, fabs(sim.rollDeg()));
        const double d = sim.distanceFrom(cn, ce);
        minD = std::min(minD, d);
        maxD = std::max(maxD, d);
        worstAlt = std::max(worstAlt, fabs(sim.plane.s.height - 50));
    }
    char info[160];
    snprintf(info, sizeof(info), "rollErr %.1f bank %.1f circle %.0f..%.0f alt %.1f",
             worstRollErr, maxBank, minD, maxD, worstAlt);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(10.0f, maxBank, info);   // круг — это вираж
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(3.0f, worstRollErr, info);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(40.0f, minD, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(65.0f, maxD, info);   // круг 50 м
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(3.0f, worstAlt, info);

    // Улетели и домой: разворот на 180° и круг над домом.
    sim.autopilot.setMode(MODE_CRUISE);
    sim.rc.set(Channels::SWC, SWITCH_DOWN);
    sim.run(40);
    sim.rc.set(Channels::SWD, SWITCH_DOWN);
    worstRollErr = 0;
    double lowest = 1e9;
    for (int i = 0; i < 900; ++i)   // 90 с
    {
        sim.run(0.1);
        worstRollErr = std::max(worstRollErr, fabs(sim.imu.data.roll - sim.rollDeg()));
        lowest = std::min(lowest, sim.plane.s.height);
    }
    snprintf(info, sizeof(info), "rth rollErr %.1f home %.0f m lowest %.1f", worstRollErr, sim.distanceHome(), lowest);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(3.0f, worstRollErr, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(110.0f, sim.distanceHome(), info);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(Config::RTH_ALTITUDE_M - 5, lowest, info);
}

void test_sim_failsafe_returns_home_or_glides()
{
    Sim sim(TABLE, false, false, "failsafe_rth");
    startCruising(sim, 30, 15, 0);
    sim.run(30);
    const double away = sim.distanceHome();
    sim.linkUp = false;   // пульт выключили
    TEST_ASSERT_GREATER_THAN_FLOAT(300.0f, away);
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.distanceHome() < 80; }, 120));
    TEST_ASSERT_EQUAL_STRING("FAILSAFE_RTH", sim.autopilot.getModeName());
    TEST_ASSERT_GREATER_THAN_FLOAT(0.2f, sim.lastControl().throttle);   // мотор работает
    // Связи всё нет: самолёт кружит над домом, а не улетает и не снижается.
    double farthest = 0, lowest = 1e9;
    for (int i = 0; i < 400; ++i)
    {
        sim.run(0.1);
        if (i > 100) farthest = std::max(farthest, sim.distanceHome());
        lowest = std::min(lowest, sim.plane.s.height);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(Config::LOITER_RADIUS_M * 2.0f, farthest);
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::RTH_ALTITUDE_M - 8.0f, lowest);
    sim.linkUp = true;                                                   // связь вернулась — снова режим пилота
    sim.run(0.5);
    TEST_ASSERT_FALSE(sim.autopilot.isFailsafeActive());

    Sim glide(TABLE, false, false, "failsafe_glide");
    startCruising(glide, 80, 15, 0);
    glide.gpsWorking = false;
    glide.run(1);
    glide.linkUp = false;
    double worstRoll = 0;
    for (int i = 0; i < 20; ++i)
    {
        glide.run(1);
        if (i > 2) worstRoll = std::max(worstRoll, fabs(glide.rollDeg()));
    }
    TEST_ASSERT_EQUAL_STRING("FAILSAFE_GLIDE", glide.autopilot.getModeName());
    TEST_ASSERT_LESS_THAN_FLOAT(3.0f, worstRoll);                       // крылья ровно
    TEST_ASSERT_EQUAL_FLOAT(0.0f, glide.lastControl().throttle);         // мотор выключен
    TEST_ASSERT_LESS_THAN_FLOAT(75.0f, glide.plane.s.height);            // снижается
    TEST_ASSERT_GREATER_THAN_FLOAT(9.0f, glide.plane.s.speed);           // не свалился
}

void test_sim_geofence_brings_plane_back()
{
    Sim sim(TABLE, false, false, "geofence");
    startCruising(sim, 40, 15, 90);
    sim.rc.set(Channels::SWB, SWITCH_DOWN);    // геозабор включён
    sim.rc.set(Channels::SWC, SWITCH_DOWN);    // CRUISE на восток — прочь от дома
    double farthest = 0;
    for (int i = 0; i < 1200; ++i)
    {
        sim.run(0.1);
        farthest = std::max(farthest, sim.distanceHome());
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::FENCE_RADIUS_M, farthest);          // вылетел за забор...
    TEST_ASSERT_LESS_THAN_FLOAT(Config::FENCE_RADIUS_M + 100, farthest);       // ...но недалеко
    TEST_ASSERT_LESS_THAN_FLOAT(150.0f, sim.distanceHome());                   // и вернулся
    TEST_ASSERT_EQUAL(MODE_RTH, sim.autopilot.getMode());
}

namespace
{
    // Что было на взлёте — для проверок.
    struct TakeoffTrace
    {
        bool motorStarted = false;
        bool liftedOff = false;
        double maxTailLoadN = 0;     // после старта мотора
        double worstHeadingDeg = 0;  // уход курса от начального
        double worstRollDeg = 0;
        double worstPitchErrorDeg = 0;   // фильтр углов против правды, пока колёса на земле
        double liftoffSpeed = 0;
    };

    // Самолёт на полосе, AUTO_TAKEOFF, газ вверх — seconds секунд.
    TakeoffTrace runTakeoff(Sim& sim, double seconds)
    {
        TakeoffTrace t;
        const double heading = sim.headingDeg();
        sim.rc.set(Channels::SWC, SWITCH_UP);
        sim.arm();
        sim.autopilot.setMode(MODE_AUTO_TAKEOFF);
        sim.run(0.5);
        sim.rc.set(Channels::THROTTLE, 1600);
        const int steps = static_cast<int>(seconds / 0.01);
        for (int i = 0; i < steps; ++i)
        {
            sim.run(0.01);
            const TakeoffController::Stage stage = sim.autopilot.getTakeoffStage();
            if (stage == TakeoffController::Stage::TAIL_UP || stage == TakeoffController::Stage::ROLL) t.motorStarted = true;
            if (t.motorStarted) t.maxTailLoadN = std::max(t.maxTailLoadN, sim.plane.tailLoadN);
            if (!sim.plane.s.onGround && !t.liftedOff)
            {
                t.liftedOff = true;
                t.liftoffSpeed = sim.plane.s.speed;
            }
            if (sim.plane.s.onGround && t.motorStarted)
            {
                t.worstPitchErrorDeg = std::max(t.worstPitchErrorDeg,
                                                std::fabs(static_cast<double>(sim.imu.data.pitch) - sim.pitchDeg()));
            }
            double dh = sim.headingDeg() - heading;
            while (dh > 180) dh -= 360;
            while (dh < -180) dh += 360;
            t.worstHeadingDeg = std::max(t.worstHeadingDeg, std::fabs(dh));
            t.worstRollDeg = std::max(t.worstRollDeg, std::fabs(sim.rollDeg()));
        }
        return t;
    }

    void placeTailDragger(Sim& sim)
    {
        sim.realisticImu = true;
        sim.plane.gear = SimGear::TAIL_WHEEL;
        sim.plane.placeOnGround();
        sim.imu.park(static_cast<float>(sim.plane.parkPitch / PlaneSim::DEG));   // калибровка шасси
    }
}

// Хвостовое колесо: хвост поднимается рулём от себя, разбег на основных
// колёсах, отрывает крыло — колесо ни разу не нагружено сверх стоянки,
// винт не касается, хвост не бьёт о полосу. Углы — честный фильтр.
void test_sim_auto_takeoff_from_runway()
{
    Sim sim(TABLE, false, false, "takeoff");
    placeTailDragger(sim);
    const TakeoffTrace t = runTakeoff(sim, 30);

    char info[200];
    snprintf(info, sizeof(info), "tail %.2f N (static %.2f) impact %.1f dps prop %d heading %.1f roll %.1f pitchErr %.1f h %.1f stage %s",
             t.maxTailLoadN, PlaneSim::staticTailLoadN(), sim.plane.maxTailImpactDps, sim.plane.propStrikes,
             t.worstHeadingDeg, t.worstRollDeg, t.worstPitchErrorDeg, sim.plane.s.height,
             TakeoffController::stageName(sim.autopilot.getTakeoffStage()));
    TEST_ASSERT_TRUE_MESSAGE(t.motorStarted, info);
    TEST_ASSERT_TRUE_MESSAGE(t.liftedOff, info);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(PlaneSim::staticTailLoadN() * 1.02, t.maxTailLoadN, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(3.0f, sim.plane.maxTailImpactDps, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.propStrikes, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.touchdowns, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(10.0f, t.worstHeadingDeg, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(5.0f, t.worstRollDeg, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(2.0f, t.worstPitchErrorDeg, info);   // разгон не задирает "нос" фильтра
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(Config::TAKEOFF_SAFE_ALTITUDE_M - 3.0f, sim.plane.s.height, info);
    TEST_ASSERT_EQUAL_MESSAGE(TakeoffController::Stage::DONE, sim.autopilot.getTakeoffStage(), info);
}

// Без барометра — набор по времени, отрыв всё равно не задевает хвост.
void test_sim_tail_wheel_takeoff_without_barometer()
{
    Sim sim(TABLE, false, false, "takeoff_nobaro");
    placeTailDragger(sim);
    sim.baro.available = false;
    const TakeoffTrace t = runTakeoff(sim, 30);

    char info[160];
    snprintf(info, sizeof(info), "tail %.2f N prop %d heading %.1f h %.1f stage %s", t.maxTailLoadN,
             sim.plane.propStrikes, t.worstHeadingDeg, sim.plane.s.height,
             TakeoffController::stageName(sim.autopilot.getTakeoffStage()));
    TEST_ASSERT_TRUE_MESSAGE(t.liftedOff, info);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT_MESSAGE(PlaneSim::staticTailLoadN() * 1.02, t.maxTailLoadN, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.propStrikes, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.touchdowns, info);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(15.0f, sim.plane.s.height, info);
    TEST_ASSERT_EQUAL_MESSAGE(TakeoffController::Stage::DONE, sim.autopilot.getTakeoffStage(), info);
}

// Носовое колесо: разбег на трёх колёсах, нос вверх на скорости — хвост
// не чиркает.
void test_sim_nose_wheel_takeoff()
{
    Sim sim(TABLE, false, false, "takeoff_nose");
    sim.realisticImu = true;
    sim.plane.gear = SimGear::NOSE_WHEEL;
    sim.plane.placeOnGround();
    sim.autopilot.setLandingGear(Config::LandingGear::NOSE_WHEEL);
    const TakeoffTrace t = runTakeoff(sim, 30);

    char info[160];
    snprintf(info, sizeof(info), "tailStrikes %d heading %.1f h %.1f stage %s", sim.plane.tailStrikes,
             t.worstHeadingDeg, sim.plane.s.height, TakeoffController::stageName(sim.autopilot.getTakeoffStage()));
    TEST_ASSERT_TRUE_MESSAGE(t.liftedOff, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.tailStrikes, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.touchdowns, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(10.0f, t.worstHeadingDeg, info);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(Config::TAKEOFF_SAFE_ALTITUDE_M - 3.0f, sim.plane.s.height, info);
}

// Пилот убрал газ на разбеге: мотор стоп, хвост плавно опускается, самолёт
// катится и встаёт, винт не касается.
void test_sim_takeoff_aborted_by_throttle()
{
    Sim sim(TABLE, false, false, "takeoff_abort");
    placeTailDragger(sim);
    sim.rc.set(Channels::SWC, SWITCH_UP);
    sim.arm();
    sim.autopilot.setMode(MODE_AUTO_TAKEOFF);
    sim.run(0.5);
    sim.rc.set(Channels::THROTTLE, 1600);
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.autopilot.getTakeoffStage() == TakeoffController::Stage::ROLL; }, 8));
    sim.run(0.3);
    const double speedAtAbort = sim.plane.s.speed;
    sim.rc.set(Channels::THROTTLE, 1000);
    sim.run(0.1);
    TEST_ASSERT_EQUAL(TakeoffController::Stage::ABORTED, sim.autopilot.getTakeoffStage());
    sim.run(20);   // катится до остановки; газ внизу — взлёт снова ждёт

    char info[160];
    snprintf(info, sizeof(info), "v0 %.1f v %.1f pitch %.1f prop %d impact %.1f stage %s", speedAtAbort,
             sim.plane.s.speed, sim.pitchDeg(), sim.plane.propStrikes, sim.plane.maxTailImpactDps,
             TakeoffController::stageName(sim.autopilot.getTakeoffStage()));
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(3.0f, speedAtAbort, info);
    TEST_ASSERT_EQUAL_MESSAGE(TakeoffController::Stage::IDLE, sim.autopilot.getTakeoffStage(), info);
    TEST_ASSERT_TRUE_MESSAGE(sim.plane.s.onGround, info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(1.5f, sim.plane.s.speed, info);
    TEST_ASSERT_EQUAL_MESSAGE(0, sim.plane.propStrikes, info);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.5f, sim.plane.parkPitch / PlaneSim::DEG, sim.pitchDeg(), info);   // снова на трёх колёсах
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0.0f, sim.lastControl().throttle, info);
}

void test_sim_hand_launch()
{
    Sim sim(TABLE, false, false, "launch");
    sim.frozen = true;
    sim.plane.s.onGround = false;
    sim.plane.s.height = 1.8;
    sim.rc.set(Channels::SWC, SWITCH_UP);
    sim.arm();
    sim.autopilot.setMode(MODE_LAUNCH);
    sim.rc.set(Channels::THROTTLE, 1700);   // взвести
    sim.run(1.0);
    TEST_ASSERT_EQUAL(LaunchController::State::READY, sim.autopilot.getLaunchState());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.lastControl().throttle);   // в руке мотор стоит
    // Бросок: 0.15 с толчка 3g, самолёт уходит из руки на 9 м/с.
    sim.throw_(3.0, 0.15);
    sim.run(0.15);
    sim.frozen = false;
    sim.plane.s.speed = 9;
    sim.plane.s.pitch = 10 / 57.29578;
    sim.plane.s.gamma = 5 / 57.29578;
    double minHeight = 99, minSpeed = 99;
    for (int i = 0; i < 150; ++i)
    {
        sim.run(0.1);
        minHeight = std::min(minHeight, sim.plane.s.height);
        minSpeed = std::min(minSpeed, sim.plane.s.speed);
    }
    TEST_ASSERT_EQUAL(LaunchController::State::DONE, sim.autopilot.getLaunchState());
    TEST_ASSERT_EQUAL(0, sim.plane.touchdowns);                 // не коснулся земли
    TEST_ASSERT_GREATER_THAN_FLOAT(1.0f, minHeight);
    TEST_ASSERT_GREATER_THAN_FLOAT(PlaneSim::V_REF * 0.5, minSpeed);
    // При Config::THROTTLE_LIMIT_PCT < 100 (наземные тесты на слабой сборке)
    // тяги на разгон меньше и высота набирается медленнее.
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::THROTTLE_LIMIT_PCT >= 100 ? 15.0f : 10.0f, sim.plane.s.height);
}

void test_sim_auto_land()
{
    Sim sim(TABLE, false, false, "land");
    startCruising(sim, 40, 15, 0);
    sim.plane.crashStops = true;   // как в SITL: посадка — не авария
    sim.autopilot.setMode(MODE_AUTO_LAND);
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.plane.touchdowns > 0; }, 120));
    TEST_ASSERT_FALSE_MESSAGE(sim.plane.crashed, sim.plane.crashReason);
    TEST_ASSERT_GREATER_THAN_FLOAT(-1.5f, sim.plane.touchdownVerticalSpeed);   // мягко
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, fabs(sim.plane.touchdownRoll * 57.3));
    TEST_ASSERT_GREATER_THAN_FLOAT(-5.0f, sim.plane.touchdownPitch * 57.3);    // не носом в землю
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.lastControl().throttle);
}

// P76: AUTO — миссия по точкам. Квадрат 400 м с кругом над третьей точкой
// в боковой ветер 4 м/с: каждая точка пройдена ближе 35 м, на прямой
// участок самолёт держит линию (±15 м), в конце — домой (RTH).
namespace
{
    MissionItem simPoint(const Sim& sim, float north, float east, int16_t alt,
                         MissionAction a = MissionAction::WAYPOINT, uint8_t turns = 0)
    {
        const GeoPoint p = Geo::moved(sim.origin, north, east);
        MissionItem it;
        it.latE7 = static_cast<int32_t>(lround(p.lat * 1e7));
        it.lonE7 = static_cast<int32_t>(lround(p.lon * 1e7));
        it.altitudeM = alt;
        it.action = a;
        it.turns = turns;
        return it;
    }
}

void test_sim_auto_mission_square_in_crosswind()
{
    Sim sim(TABLE, false, false, "auto");
    sim.realisticImu = true;
    sim.plane.windNorth = 4.0;
    const MissionItem list[4] = {
        simPoint(sim, 400, 0, 60),
        simPoint(sim, 400, 400, 60),
        simPoint(sim, 0, 400, 50, MissionAction::LOITER, 1),
        simPoint(sim, -200, 0, 50),
    };
    TEST_ASSERT_TRUE(sim.autopilot.getMission().assign(list, 4));
    startCruising(sim, 40, 15, 0);
    sim.autopilot.setMode(MODE_AUTO);

    const float targets[4][2] = {{400, 0}, {400, 400}, {0, 400}, {-200, 0}};
    double closest[4] = {1e9, 1e9, 1e9, 1e9};
    double worstLine = 0;
    bool done = false;
    for (int i = 0; i < 3000 && !done; ++i)   // до 300 с
    {
        sim.run(0.1);
        const uint8_t wp = sim.autopilot.getMissionRunner().getItemNumber();
        for (int k = 0; k < 4; ++k)
            closest[k] = std::min(closest[k], sim.distanceFrom(targets[k][0], targets[k][1]));
        // Участок 1 -> 2 (на восток по north = 400), середина.
        if (wp == 2 && sim.plane.s.east > 150 && sim.plane.s.east < 300)
            worstLine = std::max(worstLine, fabs(sim.plane.s.north - 400));
        done = sim.autopilot.getMissionRunner().getState() == MissionRunner::State::DONE;
    }
    char info[160];
    snprintf(info, sizeof(info), "closest %.0f %.0f %.0f %.0f line %.1f t %.0f", closest[0], closest[1], closest[2],
             closest[3], worstLine, sim.time);
    TEST_ASSERT_TRUE_MESSAGE(done, info);
    for (int k = 0; k < 4; ++k)
    {
        // Круг вокруг точки 3 — на радиусе, остальные — пролётом.
        const double limit = k == 2 ? Config::LOITER_RADIUS_M + 15 : 35;
        TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(limit, closest[k], info);
    }
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(15.0f, worstLine, info);

    // Миссия окончена — домой и круги над домом, режим остаётся AUTO.
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.distanceHome() < 80; }, 120));
    TEST_ASSERT_EQUAL(MODE_AUTO, sim.autopilot.getMode());
}

// P76: связь потеряна в AUTO — домой (failsafe поверх миссии), вернулась —
// миссия продолжается с той же точки.
void test_sim_auto_mission_failsafe_then_resume()
{
    Sim sim(TABLE, false, false, "auto_fs");
    const MissionItem list[2] = {simPoint(sim, 800, 0, 50), simPoint(sim, 800, 800, 50)};
    sim.autopilot.getMission().assign(list, 2);
    startCruising(sim, 50, 15, 0);
    sim.autopilot.setMode(MODE_AUTO);
    sim.run(20);
    TEST_ASSERT_EQUAL_UINT8(1, sim.autopilot.getMissionRunner().getItemNumber());
    const double before = sim.distanceHome();
    sim.linkUp = false;
    sim.run(30);
    TEST_ASSERT_EQUAL_STRING("FAILSAFE_RTH", sim.autopilot.getModeName());
    TEST_ASSERT_LESS_THAN_FLOAT(before, sim.distanceHome());
    sim.linkUp = true;
    sim.run(1);
    TEST_ASSERT_EQUAL_STRING("AUTO", sim.autopilot.getModeName());
    TEST_ASSERT_EQUAL_UINT8(1, sim.autopilot.getMissionRunner().getItemNumber());
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.autopilot.getMissionRunner().getItemNumber() == 2; }, 120));
}

// P76: посадка точкой миссии — заход по линии, глиссада, выравнивание:
// касание мягкое, у линии, недалеко от точки, мотор выключен.
void test_sim_auto_mission_lands_on_point()
{
    Sim sim(TABLE, false, false, "auto_land");
    const MissionItem list[2] = {simPoint(sim, 300, 0, 40), simPoint(sim, 900, 0, 0, MissionAction::LAND)};
    sim.autopilot.getMission().assign(list, 2);
    startCruising(sim, 40, 15, 0);
    sim.autopilot.setMode(MODE_AUTO);
    TEST_ASSERT_TRUE(sim.runUntil([&] { return sim.plane.touchdowns > 0; }, 150));
    char info[128];
    snprintf(info, sizeof(info), "touchdown n %.0f e %.1f vs %.2f", sim.plane.s.north, sim.plane.s.east,
             sim.plane.touchdownVerticalSpeed);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(10.0f, fabs(sim.plane.s.east), info);
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(120.0f, fabs(sim.plane.s.north - 900), info);
    TEST_ASSERT_GREATER_THAN_FLOAT_MESSAGE(-1.5f, sim.plane.touchdownVerticalSpeed, info);
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, fabs(sim.plane.touchdownRoll * 57.3));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.lastControl().throttle);
}

void test_sim_soaring_climbs_in_thermal()
{
    Sim sim(TABLE, false, false, "soaring");
    // Термик в 250 м к северу: ядро 3 м/с, радиус ~70 м.
    sim.plane.updraft = [](double n, double e, double) {
        const double d2 = (n - 250) * (n - 250) + e * e;
        return 3.0 * exp(-d2 / (70.0 * 70.0));
    };
    startCruising(sim, 80, 14, 0);
    sim.autopilot.setMode(MODE_SOARING);
    double maxH = 0;
    bool thermal = false;
    for (int i = 0; i < 1800; ++i)
    {
        sim.run(0.1);
        maxH = std::max(maxH, sim.plane.s.height);
        thermal = thermal || sim.autopilot.getSoaringState() == SoaringController::State::THERMAL;
    }
    TEST_ASSERT_TRUE(thermal);
    TEST_ASSERT_GREATER_THAN_FLOAT(130.0f, maxH);   // +50 м без мотора
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sim.lastControl().throttle);
}

void test_sim_rescue_from_spiral_dive()
{
    Sim sim(TABLE, false, false, "rescue");
    startCruising(sim, 150, 25, 0);
    sim.plane.s.roll = 70 / 57.29578;
    sim.plane.s.pitch = -40 / 57.29578;
    sim.plane.s.gamma = -35 / 57.29578;
    sim.autopilot.setMode(MODE_RESCUE);
    sim.run(4);
    TEST_ASSERT_LESS_THAN_FLOAT(10.0f, fabs(sim.rollDeg()));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, sim.plane.s.climbRate);
    TEST_ASSERT_GREATER_THAN_FLOAT(100.0f, sim.plane.s.height);
}

void test_sim_airspeed_hold_and_stall_protection()
{
    Sim sim(TABLE, true, false, "stall");
    startCruising(sim, 60, 9, 0);   // медленно — у сваливания
    sim.rc.set(Channels::SWC, SWITCH_DOWN);
    double minSpeed = 99;
    for (int i = 0; i < 300; ++i)
    {
        sim.run(0.1);
        minSpeed = std::min(minSpeed, sim.plane.s.speed);
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::STALL_SPEED_MS, minSpeed);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, Config::CRUISE_AIRSPEED_MS, sim.plane.s.speed);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 60.0f, sim.plane.s.height);
}

void test_sim_real_pitot_in_the_loop()
{
    Sim sim(TABLE, true, true, "pitot");
    sim.run(1.5);   // на земле, трубка набирает ноль (как при включении на поле)
    TEST_ASSERT_FALSE(sim.pitot.isZeroing());
    startCruising(sim, 50, 15, 0);
    sim.rc.set(Channels::SWC, SWITCH_DOWN);
    double worst = 0, sum = 0;
    int n = 0;
    for (int i = 0; i < 600; ++i)
    {
        sim.run(0.1);
        if (i > 200)
        {
            const double err = fabs(sim.plane.s.speed - Config::CRUISE_AIRSPEED_MS);
            worst = std::max(worst, err);
            sum += err;
            n++;
        }
    }
    const AirspeedData& a = sim.autopilot.getAirspeedSensor()->getAirspeedData();
    TEST_ASSERT_FLOAT_WITHIN(0.5f, sim.plane.s.speed, a.trueMs);
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f, worst);
    TEST_ASSERT_LESS_THAN_FLOAT(0.2f, sum / n);
}

void test_sim_auto_trim_learns_crooked_plane()
{
    SimHarness<2> sim(TRIM_TABLE, false, false, "autotrim");
    sim.plane.setCruise(60, 15, 0);
    sim.plane.aileronBias = 0.06;   // самолёт тянет вправо
    sim.rc.set(Channels::SWC, SWITCH_UP);
    sim.arm();
    sim.rc.set(Channels::THROTTLE, 1350);
    sim.rc.set(Channels::SWB, SWITCH_DOWN);   // автотриммер
    // Пилот держит крылья ровно — P-регулятор вместо человека.
    for (int i = 0; i < 10000; ++i)
    {
        const int roll = static_cast<int>(-8.0 * sim.rollDeg());
        sim.sticks(std::clamp(roll, -300, 300), 0);
        sim.tick();
    }
    sim.rc.set(Channels::SWB, SWITCH_UP);
    sim.sticks(0, 0);   // руки с ручки
    double worst = 0;
    for (int i = 0; i < 2500; ++i)
    {
        sim.tick();
        worst = std::max(worst, fabs(sim.rollDeg()));
    }
    TEST_ASSERT_LESS_THAN_FLOAT(-20.0f, sim.autopilot.getAutoTrim().getRoll());   // триммер против перекоса
    TEST_ASSERT_LESS_THAN_FLOAT(5.0f, worst);                                      // летит ровно сам
}

// Датчики отказывают по одному прямо в круизе — самолёт должен лететь
// дальше без резких движений, откатываясь на то, что осталось.
void test_sim_sensor_failures_in_flight()
{
    Sim sim(TABLE, true, true, "failures");
    sim.run(1.5);   // ноль трубки на земле
    startCruising(sim, 60, 15, 90);
    sim.rc.set(Channels::SWC, SWITCH_DOWN);   // CRUISE по воздушной скорости
    sim.run(20);
    TEST_ASSERT_TRUE(sim.pitot.isAvailable());
    TEST_ASSERT_EQUAL((int)Autopilot::CourseSource::GPS, (int)sim.autopilot.getCourseSource());

    double worstRoll = 0, minSpeed = 99, minHeight = 1e9;
    auto fly = [&](double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 10); ++i)
        {
            sim.run(0.1);
            worstRoll = std::max(worstRoll, fabs(sim.rollDeg()));
            minSpeed = std::min(minSpeed, sim.plane.s.speed);
            minHeight = std::min(minHeight, sim.plane.s.height);
        }
    };

    // 1. GPS пропал — курс по компасу, прямо и без рывков.
    sim.gpsWorking = false;
    fly(15);
    TEST_ASSERT_EQUAL((int)Autopilot::CourseSource::COMPASS, (int)sim.autopilot.getCourseSource());
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 90.0f, sim.headingDeg());

    // 2. Шланги трубки перепутаны — трубка признаётся неисправной,
    //    газ — по крутилке круиза, самолёт не сваливается.
    sim.pitotReversed = true;
    fly(15);
    TEST_ASSERT_TRUE(sim.pitot.hasFault());
    TEST_ASSERT_FALSE(sim.pitot.isAvailable());
    TEST_ASSERT_TRUE(sim.autopilot.isAutoThrottle());

    // 3. Барометр замолчал — высоту держать нечем, руль высоты у пилота
    //    (стик в центре — нос по горизонту): летит ровно, не пикирует.
    sim.baro.available = false;
    fly(15);

    TEST_ASSERT_LESS_THAN_FLOAT(35.0f, worstRoll);
    TEST_ASSERT_GREATER_THAN_FLOAT(Config::STALL_SPEED_MS, minSpeed);
    TEST_ASSERT_GREATER_THAN_FLOAT(30.0f, minHeight);

    // 4. IMU отказал — рули целиком у пилота (стики проходят как в MANUAL).
    sim.imu.available = false;
    sim.sticks(200, 0);
    sim.run(0.2);
    TEST_ASSERT_FLOAT_WITHIN(0.02, 200.0 / 500.0, sim.lastControl().aileron);
    sim.sticks(0, 0);
    sim.run(0.2);
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0.0, sim.lastControl().aileron);
}

// P79: модель без прошивки — шасси и авария, как их видит SITL.
namespace
{
    PlaneSim tailDragger()
    {
        PlaneSim p;
        p.gear = SimGear::TAIL_WHEEL;
        p.crashStops = true;
        p.placeOnGround();
        return p;
    }

    // Падает на полосу с заданными креном, тангажом и снижением.
    void dropOnRunway(PlaneSim& p, double rollDeg, double pitchDeg, double sinkMs)
    {
        p.setCruise(0.0005, 14, 0);   // касание — в первом же шаге
        p.s.roll = rollDeg * PlaneSim::DEG;
        p.s.pitch = pitchDeg * PlaneSim::DEG;
        p.s.gamma = -std::asin(sinkMs / 14.0);
        PlaneControls c;
        for (int i = 0; i < 200 && !p.s.onGround; ++i) p.step(c, 0.001);
    }
}

void test_sim_model_touchdown_with_bank_is_crash()
{
    PlaneSim p = tailDragger();
    dropOnRunway(p, 130, 5, 1.0);
    TEST_ASSERT_TRUE(p.crashed);
    TEST_ASSERT_NOT_NULL(std::strstr(p.crashReason, "крен"));
    // разбит — стоит, где упал, рули не оживляют
    const double north = p.s.north;
    PlaneControls full;
    full.throttle = 1;
    full.elevator = 1;
    for (int i = 0; i < 1000; ++i) p.step(full, 0.001);
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(north), static_cast<float>(p.s.north));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, static_cast<float>(p.s.speed));
    // на полосу — снова целый
    p.placeOnGround();
    TEST_ASSERT_FALSE(p.crashed);
    TEST_ASSERT_EQUAL_STRING("", p.crashReason);
}

void test_sim_model_hard_and_nose_down_touchdowns()
{
    PlaneSim hard = tailDragger();
    dropOnRunway(hard, 0, 5, 4.0);
    TEST_ASSERT_TRUE(hard.crashed);
    TEST_ASSERT_NOT_NULL(std::strstr(hard.crashReason, "жёсткое"));

    PlaneSim prop = tailDragger();
    dropOnRunway(prop, 0, -8, 1.0);
    TEST_ASSERT_TRUE(prop.crashed);
    TEST_ASSERT_NOT_NULL(std::strstr(prop.crashReason, "винт"));

    PlaneSim nose;
    nose.gear = SimGear::NOSE_WHEEL;
    nose.crashStops = true;
    dropOnRunway(nose, 0, -15, 1.0);
    TEST_ASSERT_TRUE(nose.crashed);
    TEST_ASSERT_NOT_NULL(std::strstr(nose.crashReason, "носом"));

    PlaneSim soft = tailDragger();
    dropOnRunway(soft, 5, 4, 1.0);
    TEST_ASSERT_FALSE_MESSAGE(soft.crashed, soft.crashReason);
    TEST_ASSERT_TRUE(soft.s.onGround);

    // в тестах по умолчанию аварии нет — прежняя модель
    PlaneSim old;
    dropOnRunway(old, 130, 5, 1.0);
    TEST_ASSERT_FALSE(old.crashed);
}

// Хвостом вперёд на полосу (нос выше стоянки): хвост не уходит в землю.
void test_sim_model_tail_first_touchdown_stops_at_parking_pitch()
{
    PlaneSim p = tailDragger();
    dropOnRunway(p, 0, 18, 0.5);
    TEST_ASSERT_FALSE_MESSAGE(p.crashed, p.crashReason);
    TEST_ASSERT_TRUE(p.s.onGround);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, static_cast<float>(p.parkPitch), static_cast<float>(p.s.pitch));
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, static_cast<float>(p.maxTailImpactDps));

    // ручка на себя на земле — нос не выше стоянки
    p.s.speed = 6;
    PlaneControls back;
    back.elevator = 1;
    for (int i = 0; i < 2000; ++i)
    {
        p.step(back, 0.001);
        TEST_ASSERT_TRUE(p.s.pitch <= p.parkPitch + 1e-9);
    }
}

// Рулёжка: полный руль на 5 м/с — разворот ≥ 30 °/с; на месте — ни с места.
void test_sim_model_ground_steering()
{
    PlaneSim p = tailDragger();
    p.s.speed = 5;
    PlaneControls c;
    c.rudder = 0.6;   // RUDDER_MAX_US = 300 из 500
    c.throttle = 0.3;
    for (int i = 0; i < 500; ++i) p.step(c, 0.001);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(30.0f, static_cast<float>(p.s.yawRate / PlaneSim::DEG));

    PlaneSim still = tailDragger();
    PlaneControls rudder;
    rudder.rudder = 1;
    for (int i = 0; i < 2000; ++i) still.step(rudder, 0.001);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, static_cast<float>(still.s.heading / PlaneSim::DEG));
}

// Винт в землю на разбеге (ручка от себя) — авария.
void test_sim_model_prop_strike_on_takeoff_roll_is_crash()
{
    PlaneSim p = tailDragger();
    PlaneControls c;
    c.throttle = 1;
    c.elevator = -1;
    for (int i = 0; i < 5000 && !p.crashed; ++i) p.step(c, 0.001);
    TEST_ASSERT_TRUE(p.crashed);
    TEST_ASSERT_NOT_NULL(std::strstr(p.crashReason, "винт"));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_sim_stabilize_recovers_from_upset);
    RUN_TEST(test_sim_cruise_holds_course_and_altitude_in_crosswind);
    RUN_TEST(test_sim_loiter_holds_circle);
    RUN_TEST(test_sim_rth_returns_and_circles_home);
    RUN_TEST(test_sim_realistic_imu_sees_bank_in_loiter_and_rth);
    RUN_TEST(test_sim_failsafe_returns_home_or_glides);
    RUN_TEST(test_sim_geofence_brings_plane_back);
    RUN_TEST(test_sim_auto_takeoff_from_runway);
    RUN_TEST(test_sim_tail_wheel_takeoff_without_barometer);
    RUN_TEST(test_sim_nose_wheel_takeoff);
    RUN_TEST(test_sim_takeoff_aborted_by_throttle);
    RUN_TEST(test_sim_hand_launch);
    RUN_TEST(test_sim_auto_land);
    RUN_TEST(test_sim_auto_mission_square_in_crosswind);
    RUN_TEST(test_sim_auto_mission_failsafe_then_resume);
    RUN_TEST(test_sim_auto_mission_lands_on_point);
    RUN_TEST(test_sim_soaring_climbs_in_thermal);
    RUN_TEST(test_sim_rescue_from_spiral_dive);
    RUN_TEST(test_sim_airspeed_hold_and_stall_protection);
    RUN_TEST(test_sim_real_pitot_in_the_loop);
    RUN_TEST(test_sim_auto_trim_learns_crooked_plane);
    RUN_TEST(test_sim_sensor_failures_in_flight);
    RUN_TEST(test_sim_model_touchdown_with_bank_is_crash);
    RUN_TEST(test_sim_model_hard_and_nose_down_touchdowns);
    RUN_TEST(test_sim_model_tail_first_touchdown_stops_at_parking_pitch);
    RUN_TEST(test_sim_model_ground_steering);
    RUN_TEST(test_sim_model_prop_strike_on_takeoff_roll_is_crash);
    return UNITY_END();
}
