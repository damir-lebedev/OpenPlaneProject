// ============================================================
// COPTER: блоки мультикоптера по отдельности — рамы, смеситель,
// фильтры, протоколы регуляторов, модель винтомоторной группы,
// настройка по описанию сборки, контур угловой скорости, ориентация,
// высота, фильтр гироскопа, ARM и защиты контроллера, реестр настроек
// (единицы и дефолты Betaflight, профили, флеш) и CLI.
//
// Полёты целиком (модель коптера + прошивка) — в test_copter_sim.
//
// Запуск: pio test -e native -f native/test_copter
// ============================================================

#include <unity.h>

#include <math.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

#include "hal/Max7456.h"
#include "helpers/DisplayPortGoggles.h"
#include "helpers/Osd7456Emulator.h"
#include "helpers/VtxEmulator.h"

#include "copter/FlightWear.h"
#include "copter/Adjustments.h"
#include "copter/AltitudeHold.h"
#include "copter/Beeper.h"
#include "copter/Battery.h"
#include "copter/Attitude.h"
#include "copter/CopterCli.h"
#include "copter/CopterController.h"
#include "copter/CrsfMsp.h"
#include "copter/GhstTelemetry.h"
#include "copter/CrsfTelemetry.h"
#include "copter/RxTelemetry.h"
#include "copter/MavlinkLink.h"
#include "copter/Declination.h"
#include "copter/DynamicIdle.h"
#include "copter/DisplayPort.h"
#include "copter/GpsHome.h"
#include "copter/Osd.h"
#include "copter/OsdMenu.h"
#include "copter/EscProtocol.h"
#include "copter/Filters.h"
#include "copter/Frames.h"
#include "copter/GyroFilter.h"
#include "copter/Mixer.h"
#include "copter/Params.h"
#include "telemetry/CopterMsp.h"
#include "telemetry/Msp.h"
#include "telemetry/MspPort.h"
#include "copter/Melody.h"
#include "copter/Presets.h"
#include "copter/Propulsion.h"
#include "copter/GyroSelect.h"
#include "copter/RateController.h"
#include "copter/RcSetup.h"
#include "copter/Rssi.h"
#include "copter/StickCommands.h"
#include "copter/Vtx.h"
#include "copter/EscSensor.h"
#include "copter/EscPassthrough.h"
#include <algorithm>
#include <deque>
#include <set>

using namespace copter;

void setUp() {}
void tearDown() {}

// ---------------- рамы ----------------

static const FrameType ALL_FRAMES[] = {
    FrameType::QUAD_X, FrameType::QUAD_X_STRETCHED, FrameType::QUAD_H, FrameType::QUAD_DEADCAT,
    FrameType::QUAD_PLUS, FrameType::HEX_X, FrameType::HEX_PLUS, FrameType::Y6,
    FrameType::OCTO_X, FrameType::OCTO_PLUS, FrameType::X8,
};

void test_frames_have_expected_motor_counts()
{
    const uint8_t expected[] = { 4, 4, 4, 4, 4, 6, 6, 6, 8, 8, 8 };
    for (uint8_t i = 0; i < sizeof(expected); ++i)
    {
        const Frame f = buildFrame(ALL_FRAMES[i]);
        TEST_ASSERT_EQUAL_UINT8(expected[i], f.count);
        TEST_ASSERT_NOT_EQUAL(0, strlen(frameName(ALL_FRAMES[i])));
    }
    TEST_ASSERT_TRUE(buildFrame(FrameType::Y6).coaxial);
    TEST_ASSERT_TRUE(buildFrame(FrameType::X8).coaxial);
    TEST_ASSERT_FALSE(buildFrame(FrameType::HEX_X).coaxial);
}

// Симметричная рама: на висении команды по осям не тянут ни в какую сторону,
// моторы по часовой и против уравновешены, у каждой оси максимум ровно 1.
void test_frames_are_balanced_and_normalized()
{
    for (FrameType type : ALL_FRAMES)
    {
        const Frame f = buildFrame(type);
        float sumYaw = 0, maxRoll = 0, maxPitch = 0, sumRollTorque = 0, sumPitchTorque = 0;
        for (uint8_t i = 0; i < f.count; ++i)
        {
            sumYaw += f.mix[i].yaw;
            maxRoll = fmaxf(maxRoll, fabsf(f.mix[i].roll));
            maxPitch = fmaxf(maxPitch, fabsf(f.mix[i].pitch));
            // момент от равной тяги всех моторов
            sumRollTorque += -f.place[i].y;
            sumPitchTorque += f.place[i].x;
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, sumYaw);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, maxRoll);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, maxPitch);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, sumRollTorque);
        if (type != FrameType::QUAD_DEADCAT) TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, sumPitchTorque);
    }
}

// Нумерация и вращение — как в Betaflight: 1 задний правый по часовой,
// 2 передний правый против, 3 задний левый против, 4 передний левый по часовой.
void test_quad_x_follows_betaflight_order()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    TEST_ASSERT_TRUE(f.place[0].x < 0 && f.place[0].y > 0);
    TEST_ASSERT_TRUE(f.place[1].x > 0 && f.place[1].y > 0);
    TEST_ASSERT_TRUE(f.place[2].x < 0 && f.place[2].y < 0);
    TEST_ASSERT_TRUE(f.place[3].x > 0 && f.place[3].y < 0);
    TEST_ASSERT_EQUAL_INT8(-1, static_cast<int8_t>(f.place[0].spin));
    TEST_ASSERT_EQUAL_INT8(1, static_cast<int8_t>(f.place[1].spin));
    TEST_ASSERT_EQUAL_INT8(1, static_cast<int8_t>(f.place[2].spin));
    TEST_ASSERT_EQUAL_INT8(-1, static_cast<int8_t>(f.place[3].spin));
    // крен вправо — левые моторы сильнее; нос вверх — передние; нос вправо — CCW
    TEST_ASSERT_TRUE(f.mix[2].roll > 0 && f.mix[3].roll > 0 && f.mix[0].roll < 0);
    TEST_ASSERT_TRUE(f.mix[1].pitch > 0 && f.mix[3].pitch > 0 && f.mix[0].pitch < 0);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, f.mix[1].yaw);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, f.mix[0].yaw);
}

void test_props_out_reverses_every_motor()
{
    const Frame in = buildFrame(FrameType::HEX_X);
    const Frame out = buildFrame(FrameType::HEX_X, true);
    for (uint8_t i = 0; i < in.count; ++i)
    {
        TEST_ASSERT_EQUAL_FLOAT(-in.mix[i].yaw, out.mix[i].yaw);
        TEST_ASSERT_EQUAL_FLOAT(in.mix[i].roll, out.mix[i].roll);
    }
}

void test_coaxial_pairs_share_an_arm_and_counter_rotate()
{
    const Frame f = buildFrame(FrameType::X8);
    for (uint8_t i = 0; i < 4; ++i)
    {
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, f.place[i].x, f.place[i + 4].x);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, f.place[i].y, f.place[i + 4].y);
        TEST_ASSERT_EQUAL_FLOAT(-f.mix[i].yaw, f.mix[i + 4].yaw);
        TEST_ASSERT_TRUE(f.place[i + 4].bottom);
    }
}

void test_describe_motor_in_words()
{
    char text[96];   // кириллица — по 2 байта на букву
    const Frame f = buildFrame(FrameType::QUAD_X);
    describeMotor(f, 0, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("задний правый, по часовой", text);
    describeMotor(f, 3, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("передний левый, по часовой", text);
    const Frame x8 = buildFrame(FrameType::X8);
    describeMotor(x8, 5, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("передний правый, нижний, по часовой", text);
    describeMotor(f, 9, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("", text);
}

// ---------------- смеситель ----------------

void test_mixer_passes_small_commands_unchanged()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer m;
    MixInput in;
    in.throttle = 0.5f;
    in.roll = 0.1f;
    in.pitch = -0.05f;
    in.yaw = 0.02f;
    const MixResult r = m.mix(f, in);
    TEST_ASSERT_FALSE(r.saturated);
    for (uint8_t i = 0; i < 4; ++i)
    {
        const float expected = 0.5f + 0.1f * f.mix[i].roll - 0.05f * f.mix[i].pitch + 0.02f * f.mix[i].yaw;
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected, r.motor[i]);
    }
}

// Airmode: на нулевом газе разница между моторами всё равно есть.
void test_mixer_airmode_keeps_authority_at_zero_throttle()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer m;
    MixInput in;
    in.throttle = 0.0f;
    in.roll = 0.3f;
    const MixResult r = m.mix(f, in);
    float lo = 1, hi = 0;
    for (uint8_t i = 0; i < 4; ++i)
    {
        lo = fminf(lo, r.motor[i]);
        hi = fmaxf(hi, r.motor[i]);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, lo);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, hi - lo);
    TEST_ASSERT_TRUE(r.throttle > 0.0f);

    m.setAirmode(false);
    TEST_ASSERT_FALSE(m.isAirmode());
    const MixResult off = m.mix(f, in);
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, off.motor[i]);
}

// Не влезает — сначала урезается рысканье, крен с тангажом сохраняются.
void test_mixer_cuts_yaw_before_roll_and_pitch()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer m;
    MixInput in;
    in.throttle = 0.5f;
    in.roll = 0.4f;
    in.yaw = 0.8f;
    const MixResult r = m.mix(f, in);
    TEST_ASSERT_TRUE(r.saturated);
    // крен: левые минус правые = 2·0.4 по нормированным коэффициентам
    const float rollSpan = (r.motor[2] + r.motor[3] - r.motor[0] - r.motor[1]) * 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.8f, rollSpan);
    for (uint8_t i = 0; i < 4; ++i)
    {
        TEST_ASSERT_TRUE(r.motor[i] >= 0.0f && r.motor[i] <= 1.0f);
    }
}

void test_mixer_scales_roll_and_pitch_together()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer m;
    MixInput in;
    in.throttle = 0.5f;
    in.roll = 1.0f;
    in.pitch = 0.5f;
    const MixResult r = m.mix(f, in);
    TEST_ASSERT_TRUE(r.saturated);
    const float roll = (r.motor[2] + r.motor[3] - r.motor[0] - r.motor[1]);
    const float pitch = (r.motor[1] + r.motor[3] - r.motor[0] - r.motor[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, roll / pitch);   // направление не искажено
}

void test_thrust_linearization_and_idle()
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, Mixer::linearize(0.0f, 0.3f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, Mixer::linearize(1.0f, 0.3f));
    TEST_ASSERT_TRUE(Mixer::linearize(0.25f, 0.3f) > 0.25f);    // на малом газе сигнал поднят
    TEST_ASSERT_EQUAL_FLOAT(0.25f, Mixer::linearize(0.25f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.05f, Mixer::withIdle(0.0f, 0.05f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, Mixer::withIdle(1.0f, 0.05f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, Mixer::withIdle(2.0f, 0.05f));
}

// ---------------- фильтры ----------------

static float sineGain(float hz, float fs, float (*filter)(float))
{
    float peak = 0;
    for (int i = 0; i < 4000; ++i)
    {
        const float y = filter(sinf(2.0f * PI_F * hz * i / fs));
        if (i > 3000) peak = fmaxf(peak, fabsf(y));
    }
    return peak;
}

static Pt2 g_pt2;
static Biquad g_notch;
static Biquad g_lowpass;

void test_pt1_reaches_63_percent_in_one_time_constant()
{
    Pt1 f;
    f.configure(10.0f, 0.001f);   // τ = 15.9 мс
    float y = 0;
    for (int i = 0; i < 16; ++i) y = f.apply(1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.63f, y);
    f.reset(0.5f);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, f.value());
    Pt1 pass;
    pass.configure(0.0f, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT(0.7f, pass.apply(0.7f));
}

void test_pt2_is_minus_3db_at_cutoff()
{
    g_pt2.configure(50.0f, 0.001f);
    g_pt2.reset();
    const float gain = sineGain(50.0f, 1000.0f, [](float x) { return g_pt2.apply(x); });
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.707f, gain);
}

void test_notch_removes_center_and_keeps_low_frequencies()
{
    g_notch.notch(150.0f, 1000.0f, 4.0f);
    TEST_ASSERT_TRUE(g_notch.isEnabled());
    TEST_ASSERT_TRUE(sineGain(150.0f, 1000.0f, [](float x) { return g_notch.apply(x); }) < 0.05f);
    g_notch.reset();
    TEST_ASSERT_TRUE(sineGain(30.0f, 1000.0f, [](float x) { return g_notch.apply(x); }) > 0.95f);
    // центр едет на ходу без скачков
    g_notch.setCenter(160.0f);
    TEST_ASSERT_TRUE(isfinite(g_notch.apply(1.0f)));
    // выше Найквиста — выключен
    g_notch.setCenter(600.0f);
    TEST_ASSERT_FALSE(g_notch.isEnabled());
    TEST_ASSERT_EQUAL_FLOAT(0.3f, g_notch.apply(0.3f));
}

void test_biquad_lowpass()
{
    g_lowpass.lowpass(100.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.707f, sineGain(100.0f, 1000.0f, [](float x) { return g_lowpass.apply(x); }));
    g_lowpass.lowpass(700.0f, 1000.0f);
    TEST_ASSERT_FALSE(g_lowpass.isEnabled());
}

// ---------------- регуляторы ----------------

void test_analog_esc_pulses()
{
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, pulseUs(EscProtocol::PWM, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(2000.0f, pulseUs(EscProtocol::PWM, 1.0f));
    TEST_ASSERT_EQUAL_FLOAT(187.5f, pulseUs(EscProtocol::ONESHOT125, 0.5f));
    TEST_ASSERT_EQUAL_FLOAT(25.0f, pulseUs(EscProtocol::MULTISHOT, 5.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 41.667f, pulseUs(EscProtocol::ONESHOT42, -1.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pulseUs(EscProtocol::DSHOT600, 0.5f));
    TEST_ASSERT_FALSE(isDshot(EscProtocol::ONESHOT125));
    TEST_ASSERT_TRUE(isDshot(EscProtocol::DSHOT300));
    for (uint8_t p = 0; p <= static_cast<uint8_t>(EscProtocol::DSHOT600); ++p)
    {
        TEST_ASSERT_NOT_EQUAL(0, strcmp("?", escProtocolName(static_cast<EscProtocol>(p))));
    }
}

// Кадр DShot: значение 1046 без телеметрии — 0x82C6 (пример из описания протокола).
// 087: ответ двунаправленного DShot — GCR, CRC, период -> eRPM, разбор
// по отсчётам линии (с дробным шагом и дрожанием), испорченный ответ.
namespace
{
    // Отсчёты линии: покой (высокий) idle отсчётов, 21 бит ответа по spb
    // (дробный — накопленным округлением), покой после.
    std::vector<uint8_t> replySamples(uint16_t value12, float spb, int idle = 10, int after = 12)
    {
        std::vector<uint8_t> out(static_cast<size_t>(idle), 1);
        const uint32_t line = dshot::telemetryLine(value12);
        float pos = 0.0f;
        size_t written = 0;
        for (int b = 20; b >= 0; --b)
        {
            pos += spb;
            const size_t until = static_cast<size_t>(pos + 0.5f);
            for (; written < until; ++written) out.push_back(static_cast<uint8_t>((line >> b) & 1u));
        }
        for (int i = 0; i < after; ++i) out.push_back(1);
        return out;
    }
}

// 091: расширенная телеметрия (EDT) — кадры «тип + значение» между оборотами.
void test_dshot_edt_frames()
{
    // ни один кадр оборотов (любой период) не принимается за EDT
    for (uint32_t us = 1; us < 70000; us += (us < 2000 ? 1 : 7))
    {
        TEST_ASSERT_FALSE(dshot::isEdtFrame(dshot::periodToTelemetry(us)));
    }
    TEST_ASSERT_FALSE(dshot::isEdtFrame(dshot::TELEMETRY_STOPPED));
    // а все кадры EDT — EDT, и CRC/линия их пропускают как обычные
    uint16_t back = 0;
    TEST_ASSERT_TRUE(dshot::decodeTelemetryLine(dshot::telemetryLine(dshot::edtFrame(dshot::EDT_TEMPERATURE, 45)), back));
    TEST_ASSERT_EQUAL_HEX16(0x22D, back);
    for (uint8_t t = 2; t <= 14; t += 2) TEST_ASSERT_TRUE(dshot::isEdtFrame(dshot::edtFrame(t, 0)));

    copter::EscExtTelemetry x;
    TEST_ASSERT_FALSE(x.any());
    TEST_ASSERT_FALSE(dshot::feedEdt(dshot::periodToTelemetry(500), x));   // обороты — не трогает
    TEST_ASSERT_FALSE(x.any());
    TEST_ASSERT_TRUE(dshot::feedEdt(dshot::edtFrame(dshot::EDT_TEMPERATURE, 45), x));
    TEST_ASSERT_TRUE(dshot::feedEdt(dshot::edtFrame(dshot::EDT_VOLTAGE, 67), x));   // 16.75 В
    TEST_ASSERT_TRUE(dshot::feedEdt(dshot::edtFrame(dshot::EDT_CURRENT, 23), x));
    TEST_ASSERT_TRUE(dshot::feedEdt(dshot::edtFrame(dshot::EDT_DEBUG1, 99), x));    // пропускается
    TEST_ASSERT_TRUE(x.has(copter::EscExtTelemetry::TEMPERATURE | copter::EscExtTelemetry::VOLTAGE));
    TEST_ASSERT_FALSE(x.has(copter::EscExtTelemetry::STATUS));
    TEST_ASSERT_EQUAL_INT16(45, x.temperatureC);
    TEST_ASSERT_EQUAL_FLOAT(16.75f, x.volts);
    TEST_ASSERT_EQUAL_FLOAT(23.0f, x.amps);
    TEST_ASSERT_TRUE(dshot::feedEdt(dshot::edtFrame(dshot::EDT_STATUS, copter::EscExtTelemetry::STATUS_WARNING | 9), x));
    TEST_ASSERT_TRUE(x.status & copter::EscExtTelemetry::STATUS_WARNING);
    TEST_ASSERT_EQUAL_UINT8(9, x.status & 0x0F);
    TEST_ASSERT_EQUAL_UINT32(5, x.frames);

    // включение: сразу при старте; повтор — только если обороты есть, а EDT нет,
    // моторы стоят и прошло 3 с; не больше 4 раз; выключено — никогда
    dshot::EdtEnabler e;
    TEST_ASSERT_FALSE(e.update(0, false, false, false, true));
    TEST_ASSERT_FALSE(e.update(0, true, false, false, false));   // крутятся — ждём
    TEST_ASSERT_TRUE(e.update(10, true, false, false, true));
    TEST_ASSERT_FALSE(e.update(5000, true, false, false, true));   // регуляторы молчат — незачем
    TEST_ASSERT_FALSE(e.update(5000, true, true, true, true));     // EDT идёт
    TEST_ASSERT_FALSE(e.update(2000, true, true, false, true));    // рано
    TEST_ASSERT_TRUE(e.update(3010, true, true, false, true));     // батарею подключили позже
    TEST_ASSERT_FALSE(e.update(9000, true, true, false, false));   // ARM — не шлём
    TEST_ASSERT_TRUE(e.update(9000, true, true, false, true));
    TEST_ASSERT_TRUE(e.update(12000, true, true, false, true));
    TEST_ASSERT_FALSE(e.update(60000, true, true, false, true));   // 4 раза — хватит
    TEST_ASSERT_EQUAL_UINT8(4, e.sent());
}

void test_dshot_telemetry_decoding()
{
    // GCR: 16 разных кодов, обратно — те же полубайты, чужой код — нет
    for (uint8_t n = 0; n < 16; ++n) TEST_ASSERT_EQUAL_UINT8(n, dshot::gcrDecode(dshot::gcrEncode(n)));
    TEST_ASSERT_EQUAL_HEX8(0xFF, dshot::gcrDecode(0x00));
    TEST_ASSERT_EQUAL_HEX8(0xFF, dshot::gcrDecode(0x1F));

    // период -> 12 бит -> eRPM: 1000 мкс — 60000 eRPM, 100 мкс — 600000
    TEST_ASSERT_EQUAL_UINT16(1000 >> 1 | (1 << 9), dshot::periodToTelemetry(1000));
    TEST_ASSERT_EQUAL_UINT32(60000, dshot::telemetryToErpm(dshot::periodToTelemetry(1000)));
    TEST_ASSERT_EQUAL_UINT32(600000, dshot::telemetryToErpm(dshot::periodToTelemetry(100)));
    TEST_ASSERT_EQUAL_UINT32(12019, dshot::telemetryToErpm(dshot::periodToTelemetry(5000)));   // 4992 мкс: шаг 16
    TEST_ASSERT_EQUAL_UINT32(0, dshot::telemetryToErpm(dshot::TELEMETRY_STOPPED));
    TEST_ASSERT_EQUAL_UINT16(dshot::TELEMETRY_STOPPED, dshot::periodToTelemetry(0));
    TEST_ASSERT_EQUAL_UINT16(dshot::TELEMETRY_STOPPED, dshot::periodToTelemetry(70000));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10000.0f, dshot::erpmToRpm(70000, 14));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, dshot::erpmToRpm(70000, 1));

    // каждое значение: уровни линии -> обратно; стартовый бит — низкий
    int detected = 0, flips = 0;
    for (uint16_t v = 0; v < 4096; ++v)
    {
        const uint32_t line = dshot::telemetryLine(v);
        TEST_ASSERT_EQUAL_UINT32(0, line >> 20);
        uint16_t back = 0;
        TEST_ASSERT_TRUE(dshot::decodeTelemetryLine(line, back));
        TEST_ASSERT_EQUAL_UINT16(v, back);
        // помеха на одном бите — GCR и CRC почти всегда её ловят
        for (int b = 0; b < 20; ++b, ++flips)
        {
            uint16_t bad = 0;
            if (!dshot::decodeTelemetryLine(line ^ (1u << b), bad) || bad != v) ++detected;
        }
    }
    TEST_ASSERT_EQUAL_INT(flips, detected);   // и значение не подменяется никогда

    // по отсчётам: 3 на бит, дробные 2.6 и 4.3; инверсия линии не важна
    const uint16_t value = dshot::periodToTelemetry(500);
    for (float spb : { 3.0f, 2.6f, 4.3f })
    {
        const std::vector<uint8_t> smp = replySamples(value, spb);
        uint32_t line = 0;
        uint16_t got = 0;
        TEST_ASSERT_TRUE_MESSAGE(dshot::samplesToLine(smp.data(), static_cast<uint16_t>(smp.size()), spb, line), "отсчёты");
        TEST_ASSERT_TRUE(dshot::decodeTelemetryLine(line, got));
        TEST_ASSERT_EQUAL_UINT16(value, got);
        TEST_ASSERT_TRUE(dshot::decodeTelemetryLine(~line & 0x1FFFFFu, got));   // xor соседних уровней
        TEST_ASSERT_EQUAL_UINT16(value, got);
    }
    // окно читалось чуть быстрее (3 отсчёта, а считаем 3.2) — всё равно верно
    std::vector<uint8_t> smp = replySamples(value, 3.0f);
    uint32_t line = 0;
    uint16_t got = 0;
    TEST_ASSERT_TRUE(dshot::samplesToLine(smp.data(), static_cast<uint16_t>(smp.size()), 3.2f, line));
    TEST_ASSERT_TRUE(dshot::decodeTelemetryLine(line, got));
    TEST_ASSERT_EQUAL_UINT16(value, got);

    // нет ответа (всё время покой), обрыв на низком уровне, иголка — ошибка
    const std::vector<uint8_t> idle(80, 1);
    TEST_ASSERT_FALSE(dshot::samplesToLine(idle.data(), static_cast<uint16_t>(idle.size()), 3.0f, line));
    std::vector<uint8_t> cut = replySamples(dshot::periodToTelemetry(800), 3.0f, 10, 0);
    while (!cut.empty() && cut.back()) cut.pop_back();
    cut.resize(cut.size() - 2);
    TEST_ASSERT_FALSE(dshot::samplesToLine(cut.data(), static_cast<uint16_t>(cut.size()), 3.0f, line) &&
                      dshot::decodeTelemetryLine(line, got));
    std::vector<uint8_t> spike = replySamples(value, 3.0f);
    spike[20] ^= 1u;   // середина 4-го бита (отсчёты 19-21): участок в 1 отсчёт — шум
    TEST_ASSERT_FALSE(dshot::samplesToLine(spike.data(), static_cast<uint16_t>(spike.size()), 3.0f, line));
    TEST_ASSERT_FALSE(dshot::samplesToLine(smp.data(), static_cast<uint16_t>(smp.size()), 1.0f, line));

    // предел цикла с ответом: кадр + 30 мкс + 21 бит на 5/4 скорости
    TEST_ASSERT_EQUAL_UINT32(750000, dshot::telemetryBitRate(EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT32(11811, dshot::maxLoopHz(EscProtocol::DSHOT600, true));
    TEST_ASSERT_EQUAL_UINT32(7177, dshot::maxLoopHz(EscProtocol::DSHOT300, true));
    TEST_ASSERT_EQUAL_UINT32(4021, dshot::maxLoopHz(EscProtocol::DSHOT150, true));
}

void test_dshot_frame_and_crc()
{
    TEST_ASSERT_EQUAL_HEX16(0x82C6, dshot::frame(1046, false, false));
    TEST_ASSERT_EQUAL_HEX16(0x82C9, dshot::frame(1046, false, true));   // двунаправленный: CRC инверсна
    TEST_ASSERT_TRUE(dshot::frameValid(0x82C6, false));
    TEST_ASSERT_FALSE(dshot::frameValid(0x82C7, false));
    TEST_ASSERT_TRUE(dshot::frameValid(dshot::frame(dshot::BEEP1, true, true), true));
    TEST_ASSERT_EQUAL_UINT16(0, dshot::throttleValue(0.7f, false));
    TEST_ASSERT_EQUAL_UINT16(48, dshot::throttleValue(0.0f, true));
    TEST_ASSERT_EQUAL_UINT16(2047, dshot::throttleValue(1.5f, true));
}

void test_dshot_bit_timing()
{
    const dshot::BitTicks t = dshot::bitTicks(EscProtocol::DSHOT600, 240000000);
    TEST_ASSERT_EQUAL_UINT32(400, t.period);
    TEST_ASSERT_EQUAL_UINT32(300, t.one);
    TEST_ASSERT_EQUAL_UINT32(150, t.zero);
    TEST_ASSERT_EQUAL_UINT32(0, dshot::bitTicks(EscProtocol::PWM, 240000000).period);
    uint32_t pulses[17];
    dshot::frameToPulses(0x8001, t, pulses);
    TEST_ASSERT_EQUAL_UINT32(300, pulses[0]);
    TEST_ASSERT_EQUAL_UINT32(150, pulses[1]);
    TEST_ASSERT_EQUAL_UINT32(300, pulses[15]);
    TEST_ASSERT_EQUAL_UINT32(0, pulses[16]);
    TEST_ASSERT_EQUAL_UINT32(150000, dshot::bitRate(EscProtocol::DSHOT150));
}

// ---------------- винтомоторная группа ----------------

// 5" 3-лопастной на 2207 1950KV, 6S: на полном газе ~28 тыс. об/мин,
// ~1.6 кг тяги и ~45 А — как на стендах.
void test_propulsion_matches_bench_data_for_5_inch()
{
    const Propulsion p = Propulsion::from({ 5.1f, 4.3f, 3, 0 }, { 22, 7, 1950, 0 });
    const float w = p.steadyOmega(1.0f, 22.5f);
    const float rpm = w * 60.0f / (2.0f * PI_F);
    TEST_ASSERT_TRUE(rpm > 24000 && rpm < 32000);
    const float grams = p.thrust(w) / GRAVITY * 1000.0f;
    TEST_ASSERT_TRUE(grams > 1300 && grams < 2100);
    const float amps = p.current(1.0f, 22.5f, w);
    TEST_ASSERT_TRUE(amps > 30 && amps < 65);
    TEST_ASSERT_TRUE(p.timeConstant(w) > 0.005f && p.timeConstant(w) < 0.06f);
    TEST_ASSERT_TRUE(p.steadyOmega(0.5f, 22.5f) < w);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, p.omegaDot(1.0f, 22.5f, w) / 1000.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.steadyOmega(0.0f, 22.5f));
    TEST_ASSERT_TRUE(Propulsion::bladeFactor(2) < Propulsion::bladeFactor(3));
    TEST_ASSERT_TRUE(Propulsion::bladeFactor(1) < Propulsion::bladeFactor(2));
    TEST_ASSERT_TRUE(Propulsion::bladeFactor(8) > Propulsion::bladeFactor(6));
}

// ---------------- настройка по сборке ----------------

void test_every_catalog_build_gets_a_sane_tune()
{
    uint8_t n = 0;
    const BuildSpec* cat = buildCatalog(n);
    TEST_ASSERT_TRUE(n >= 12);
    for (uint8_t i = 0; i < n; ++i)
    {
        const CopterTune t = deriveTune(cat[i], 1000.0f, EscProtocol::DSHOT600);
        TEST_ASSERT_TRUE_MESSAGE(t.thrustToWeight > 2.0f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.hoverThrust > 0.03f && t.hoverThrust < 0.6f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.phaseMarginDeg >= 45.0f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.gainMarginDb >= GAIN_MARGIN_DB - 0.1f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.crossoverHzRP > 5.0f && t.crossoverHzRP < 60.0f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.roll.p > 0 && t.roll.i > 0 && t.roll.ff > 0 && t.yaw.p > 0, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.gyroLpfHz >= 60.0f && t.gyroLpfHz <= 400.0f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.dtermLpfHz <= t.gyroLpfHz, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.rotHzIdle < t.rotHzHover && t.rotHzHover < t.rotHzFull, cat[i].id);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 1.0f, t.tpaAt(t.hoverThrust), cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE(t.maxAngleDeg >= 30.0f && t.maxAngleDeg <= 60.0f, cat[i].id);
        TEST_ASSERT_TRUE_MESSAGE((t.warnings & (WARN_NO_LIFT_MARGIN | WARN_MOTOR_OVERLOAD | WARN_PROP_OVERLAP)) == 0, cat[i].id);
        TEST_ASSERT_TRUE(findBuild(cat[i].id) == &cat[i]);
    }
    TEST_ASSERT_NULL(findBuild("no-such-build"));
}

// Вупы крутят моторы быстрее половины частоты цикла 1 кГц — об этом предупреждение.
void test_whoop_warns_about_vibration_alias_at_1khz()
{
    const CopterTune t1 = deriveTune(*findBuild("whoop65"), 1000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_TRUE(t1.warnings & WARN_VIBRATION_ALIAS);
    const CopterTune t4 = deriveTune(*findBuild("whoop65"), 4000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_FALSE(t4.warnings & WARN_VIBRATION_ALIAS);
    TEST_ASSERT_TRUE(t4.crossoverHzRP > t1.crossoverHzRP);   // цикл быстрее — контур шире
}

void test_bad_builds_get_warnings()
{
    // 7" винт на моторе 1104 и 4S — мотор не тянет, тяги мало
    BuildSpec weak = *findBuild("freestyle5");
    weak.prop = { 7.0f, 4.0f, 3, 0 };
    weak.motor = { 11, 4, 4000, 0 };
    weak.massG = 900;
    const CopterTune tw = deriveTune(weak, 1000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_TRUE(tw.warnings & (WARN_LOW_THRUST | WARN_NO_LIFT_MARGIN));
    TEST_ASSERT_TRUE(tw.warnings & WARN_MOTOR_OVERLOAD);
    TEST_ASSERT_TRUE(tw.warnings & WARN_HEAVY_HOVER);

    // 7" винты на раме 180 мм задевают друг друга
    BuildSpec tight = *findBuild("longrange7");
    tight.wheelbaseMm = 180;
    TEST_ASSERT_TRUE(deriveTune(tight, 1000.0f, EscProtocol::DSHOT600).warnings & WARN_PROP_OVERLAP);

    // массу можно не знать — оценка по раме, батарее и моторам
    BuildSpec unknown = *findBuild("freestyle5");
    unknown.massG = 0;
    const CopterTune tu = deriveTune(unknown, 1000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_TRUE(tu.massKg > 0.45f && tu.massKg < 0.9f);
}

// PWM-регулятор отвечает медленнее — контур становится уже, но остаётся с запасами.
void test_slower_esc_protocol_narrows_the_loop()
{
    const BuildSpec& b = *findBuild("freestyle5");
    const CopterTune fast = deriveTune(b, 1000.0f, EscProtocol::DSHOT600);
    const CopterTune slow = deriveTune(b, 1000.0f, EscProtocol::PWM);
    TEST_ASSERT_TRUE(slow.crossoverHzRP < fast.crossoverHzRP);
    TEST_ASSERT_TRUE(slow.gainMarginDb >= GAIN_MARGIN_DB - 0.1f);
    TEST_ASSERT_TRUE(escDelaySeconds(EscProtocol::PWM) > escDelaySeconds(EscProtocol::ONESHOT125));
}

// 045–049: пять формул BF — точки как в калькуляторе расходов BF
void test_rates_types()
{
    RateCurve c;
    c.type = RatesType::BETAFLIGHT;
    c.rcRate = 100; c.superRate = 70; c.expo = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 666.67f, c.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 153.85f, c.apply(0.5f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -666.67f, c.apply(-1.0f));
    c.rcRate = 250; c.superRate = 0;   // выше 2.00 — RC_RATE_INCREMENTAL
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 200.0f * (2.5f + 14.54f * 0.5f), c.apply(1.0f));

    c.type = RatesType::RACEFLIGHT;
    c.rcRate = 37; c.superRate = 80; c.expo = 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 666.0f, c.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 161.875f, c.apply(0.5f));

    c.type = RatesType::KISS;
    c.rcRate = 100; c.superRate = 70; c.expo = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 666.67f, c.apply(1.0f));

    c.type = RatesType::ACTUAL;
    c.centerDps = 70; c.maxDps = 670; c.expo = 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 670.0f, c.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 114.6875f, c.apply(0.5f));

    c.type = RatesType::QUICK;
    c.rcRate = 100; c.superRate = 67; c.expo = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 670.0f, c.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f, c.apply(0.01f));   // у центра — 200 °/с на весь ход
    c.quickRcExpo = true;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 670.0f, c.apply(1.0f));

    // 050: потолок — при любой формуле
    c.type = RatesType::BETAFLIGHT;
    c.rcRate = 100; c.superRate = 99;
    TEST_ASSERT_EQUAL_FLOAT(1998.0f, c.apply(1.0f));
    c.limitDps = 800;
    TEST_ASSERT_EQUAL_FLOAT(800.0f, c.apply(1.0f));
    TEST_ASSERT_EQUAL_FLOAT(-800.0f, c.apply(-1.0f));
    TEST_ASSERT_EQUAL_FLOAT(800.0f, c.top());

    // из настроек: rates_type BETAFLIGHT, rc_rate 1.00, super 0.70
    CopterParams p;
    p.setValue(PARAM_RATES_TYPE, p.activeSlot(PARAM_RATES_TYPE), 0);
    p.setValue(PARAM_ROLL_RC_RATE, p.activeSlot(PARAM_ROLL_RC_RATE), 100);
    p.setValue(PARAM_ROLL_SRATE, p.activeSlot(PARAM_ROLL_SRATE), 70);
    p.setValue(PARAM_ROLL_EXPO, p.activeSlot(PARAM_ROLL_EXPO), 0);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 666.67f, p.tune().rates[0].apply(1.0f));
    p.setValue(PARAM_ROLL_RATE_LIMIT, p.activeSlot(PARAM_ROLL_RATE_LIMIT), 500);
    TEST_ASSERT_EQUAL_FLOAT(500.0f, p.tune().rates[0].apply(1.0f));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, CopterParams().value(PARAM_RATES_TYPE));   // по умолчанию ACTUAL, как в BF 4.3+
}

// 051, 052: кривая газа thr_mid / thr_expo и предел газа
void test_throttle_curve()
{
    ThrottleCurve t;
    TEST_ASSERT_EQUAL_FLOAT(0.37f, t.apply(0.37f));   // по умолчанию — прямая
    t.mid = 0.3f; t.expo = 0.5f;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, t.apply(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, t.apply(0.3f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, t.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.408163f, t.apply(0.5f));
    TEST_ASSERT_TRUE(t.apply(0.35f) - 0.3f < 0.05f * 0.6f);   // у излома — плоско
    t.expo = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, t.apply(0.6f));     // без экспо thr_mid ничего не ломает
    t.limitType = ThrottleLimitType::SCALE; t.limit = 0.8f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, t.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, t.apply(0.5f));
    t.limitType = ThrottleLimitType::CLIP;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, t.apply(0.5f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, t.apply(1.0f));

    CopterParams p;
    p.setValue(PARAM_THR_MID, p.activeSlot(PARAM_THR_MID), 30);
    p.setValue(PARAM_THR_EXPO, p.activeSlot(PARAM_THR_EXPO), 50);
    p.setValue(PARAM_THROTTLE_LIMIT_TYPE, p.activeSlot(PARAM_THROTTLE_LIMIT_TYPE), 1);
    p.setValue(PARAM_THROTTLE_LIMIT_PERCENT, p.activeSlot(PARAM_THROTTLE_LIMIT_PERCENT), 80);
    const ThrottleCurve tc = p.tune().throttle;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.408163f * 0.8f, tc.apply(0.5f));
}

void test_rate_curve()
{
    const RateCurve c{ 200, 700, 0.5f };
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.apply(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 700.0f, c.apply(1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -700.0f, c.apply(-2.0f));
    TEST_ASSERT_TRUE(c.apply(0.01f) > 1.9f && c.apply(0.01f) < 2.1f);   // у центра — наклон center
    for (uint8_t s = 0; s < 6; ++s)
    {
        TEST_ASSERT_NOT_EQUAL(0, strcmp("?", flyStyleName(static_cast<FlyStyle>(s))));
    }
}

// ---------------- контур угловой скорости ----------------

static RateAxis makeAxis(float p, float i, float d, float ff)
{
    RateAxis a;
    AxisGains g;
    g.p = p;
    g.i = i;
    g.d = d;
    g.ff = ff;
    a.configure(g, 0.0f, 0.0f, 0.3f, 0.001f);
    return a;
}

void test_rate_axis_p_and_i()
{
    RateAxis a = makeAxis(0.01f, 0.1f, 0.0f, 0.0f);
    float out = a.update(10.0f, 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.1f, out);
    for (int i = 0; i < 1000; ++i) a.update(10.0f, 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_TRUE(a.lastTerms().i > 0.1f);   // ~0.1·10·1 с, после relax-окна
    for (int i = 0; i < 5000; ++i) a.update(10.0f, 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.3f, a.lastTerms().i);   // предел интеграла
    a.resetIntegral();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, a.update(0.0f, 0.0f, 1.0f, 1.0f, false, false));
    TEST_ASSERT_EQUAL_FLOAT(0.01f, a.getGains().p);
}

void test_rate_axis_integral_holds_on_ground_and_in_saturation()
{
    RateAxis a = makeAxis(0.01f, 0.1f, 0.0f, 0.0f);
    for (int i = 0; i < 500; ++i) a.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.lastTerms().i);
    for (int i = 0; i < 500; ++i) a.update(10.0f, 0.0f, 1.0f, 1.0f, false, true);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.lastTerms().i);   // упор в сторону ошибки — не копит
    // anti-gravity: с усилением интеграл растёт быстрее
    RateAxis b = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
    RateAxis c = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
    for (int i = 0; i < 50; ++i)
    {
        b.update(10.0f, 0.0f, 1.0f, 1.0f, false, false);
        c.update(10.0f, 0.0f, 1.0f, 3.0f, false, false);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f * b.lastTerms().i, c.lastTerms().i);
}

// I-relax: большая ошибка разгона (флип) не копится — нет «отскока».
// Наш relax по ошибке: коптер догоняет новую уставку (флип) — большая
// ошибка разгона в I не копится; та же ошибка без движения уставки (сбило,
// перекос тяги на рывке газом) — копится как есть.
void test_rate_axis_relaxes_integral_on_large_error()
{
    PidExtras x;
    x.relax = ItermRelax::OFF;   // только relax по ошибке
    const auto flip = [&x](bool relaxError) {
        x.relaxError = relaxError;
        RateAxis a = makeAxis(0.0f, 0.01f, 0.0f, 0.0f);
        a.setExtras(x, 0);
        a.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
        float w = 0.0f;
        for (int i = 0; i < 300; ++i)
        {
            w += (500.0f - w) * 0.025f;   // коптер выходит на 500 °/с с постоянной 40 мс
            a.update(500.0f, w, 1.0f, 1.0f, false, false);
        }
        return a.integral();
    };
    const float relaxed = flip(true), plain = flip(false);
    TEST_ASSERT_TRUE(plain > 0.15f);           // ∫ошибки ≈ 20 (°/с)·с
    TEST_ASSERT_TRUE(relaxed < 0.15f * plain);

    // уставка стоит, коптер сбило на 100 °/с — копится сразу и целиком
    x.relaxError = true;
    RateAxis b = makeAxis(0.0f, 0.01f, 0.0f, 0.0f);
    b.setExtras(x, 0);
    for (int i = 0; i < 100; ++i) b.update(0.0f, -100.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.01f * 100.0f * 0.1f, b.integral());
}

namespace
{
    CopterParams& five5Params();   // ниже, у реестра настроек
}

// 011: D на резком движении растёт до d_max, в покое — базовый.
void test_rate_axis_d_max_rises_on_fast_motion()
{
    PidExtras x;
    x.dMax[0] = 0.002f;   // вдвое больше базового D
    RateAxis a = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    a.setExtras(x, 0);
    RateAxis base = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    for (int i = 0; i < 200; ++i)
    {
        a.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
        base.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, a.dBoost());
    // гироскоп разгоняется 10000 °/с² (пропвош, удар) — D почти вдвое
    float m = 0.0f;
    for (int i = 0; i < 50; ++i)
    {
        m += 10.0f;
        a.update(0.0f, m, 1.0f, 1.0f, false, false);
        base.update(0.0f, m, 1.0f, 1.0f, false, false);
    }
    TEST_ASSERT_TRUE(a.dBoost() > 0.95f);
    TEST_ASSERT_TRUE(fabsf(a.lastTerms().d) > 1.9f * fabsf(base.lastTerms().d));
    // движение успокоилось — D обратно к базовому
    for (int i = 0; i < 300; ++i) a.update(0.0f, m, 1.0f, 1.0f, false, false);
    TEST_ASSERT_TRUE(a.dBoost() < 0.01f);

    // d_max_advance: стик рывком — D поднимается заранее, гироскоп ещё стоит
    RateAxis s = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    s.setExtras(x, 0);
    for (int i = 0; i < 50; ++i) s.update(20.0f * (i + 1), 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_TRUE(s.dBoost() > 0.9f);
    x.dMaxAdvance = 0.0f;
    RateAxis noAdvance = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    noAdvance.setExtras(x, 0);
    for (int i = 0; i < 50; ++i) noAdvance.update(20.0f * (i + 1), 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, noAdvance.dBoost());

    // d_max не больше D — D постоянный
    x.dMax[0] = 0.0005f;
    RateAxis off = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    off.setExtras(x, 0);
    off.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
    off.update(0.0f, 10.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -10.0f, off.lastTerms().d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, off.dBoost());
}

namespace
{
    // Ось с одним I (без нашего relax по ошибке) и заданным iterm_relax.
    RateAxis relaxAxis(ItermRelax relax, ItermRelaxType type, uint8_t axis)
    {
        PidExtras x;
        x.relax = relax;
        x.relaxType = type;
        x.relaxError = false;
        RateAxis a = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
        a.setExtras(x, axis);
        a.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
        return a;
    }

    // Уставка прыгает на value и держится ms миллисекунд, гироскоп стоит.
    float stepIntegral(RateAxis& a, float value, int ms)
    {
        for (int i = 0; i < ms; ++i) a.update(value, 0.0f, 1.0f, 1.0f, false, false);
        return a.integral();
    }
}

// 012: iterm_relax — оси, SETPOINT/GYRO, *_INC.
void test_iterm_relax_axes_types_and_inc()
{
    const ItermRelaxType sp = ItermRelaxType::SETPOINT;
    // OFF: ступенька 100 °/с копится сразу: 0.1·100·0.005 = 0.05
    RateAxis off = relaxAxis(ItermRelax::OFF, sp, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.05f, stepIntegral(off, 100.0f, 5));
    // RP: крен ждёт, рысканье — нет; RPY — ждут все
    RateAxis roll = relaxAxis(ItermRelax::RP, sp, 0);
    RateAxis yawRp = relaxAxis(ItermRelax::RP, sp, 2);
    RateAxis yawRpy = relaxAxis(ItermRelax::RPY, sp, 2);
    TEST_ASSERT_TRUE(stepIntegral(roll, 100.0f, 5) < 0.002f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.05f, stepIntegral(yawRp, 100.0f, 5));
    TEST_ASSERT_TRUE(stepIntegral(yawRpy, 100.0f, 5) < 0.002f);
    // уставка встала — relax отпускает, интеграл копится
    TEST_ASSERT_TRUE(stepIntegral(roll, 100.0f, 500) > 0.2f);

    // *_INC: накопленный интеграл уменьшается без задержки, рост — придерживается
    RateAxis inc = relaxAxis(ItermRelax::RP_INC, sp, 0);
    RateAxis plain = relaxAxis(ItermRelax::RP, sp, 0);
    inc.setIntegral(0.2f);
    plain.setIntegral(0.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.15f, stepIntegral(inc, -100.0f, 5));
    TEST_ASSERT_TRUE(stepIntegral(plain, -100.0f, 5) > 0.198f);
    RateAxis incUp = relaxAxis(ItermRelax::RP_INC, sp, 0);
    TEST_ASSERT_TRUE(stepIntegral(incUp, 100.0f, 5) < 0.002f);

    // GYRO: ошибка — к сглаженной уставке, в полосе «насколько убежала» — ноль
    RateAxis gyro = relaxAxis(ItermRelax::RP, ItermRelaxType::GYRO, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, stepIntegral(gyro, 100.0f, 5));
    TEST_ASSERT_TRUE(stepIntegral(gyro, 100.0f, 500) > 0.2f);

    // срез выше — ждёт меньше
    PidExtras fast;
    fast.relax = ItermRelax::RP;
    fast.relaxError = false;
    fast.relaxCutoffHz = 40.0f;
    RateAxis quick = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
    quick.setExtras(fast, 0);
    quick.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
    RateAxis slow = relaxAxis(ItermRelax::RP, sp, 0);
    TEST_ASSERT_TRUE(stepIntegral(quick, 100.0f, 20) > 2.0f * stepIntegral(slow, 100.0f, 20));
}

// 013: iterm_rotation — пируэт: интеграл крена переходит в тангаж.
void test_iterm_rotation_turns_with_the_frame()
{
    // рысканье +90° (нос вправо): то, что было «вперёд», стало «влево»
    float v[3] = { 0.1f, 0.0f, 0.0f };
    const float yaw[3] = { 0.0f, 0.0f, 90.0f };
    for (int i = 0; i < 1000; ++i) rotateIterm(v, yaw, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.0f, v[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, -0.1f, v[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, v[2]);
    // крен +90°: тангаж уходит в рысканье
    float w[3] = { 0.0f, 0.1f, 0.0f };
    const float roll[3] = { 90.0f, 0.0f, 0.0f };
    for (int i = 0; i < 1000; ++i) rotateIterm(w, roll, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.0f, w[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, -0.1f, w[2]);
    // без вращения — как был
    float s[3] = { 0.1f, -0.05f, 0.02f };
    const float still[3] = { 0.0f, 0.0f, 0.0f };
    rotateIterm(s, still, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT(-0.05f, s[1]);

    // в контроллере — только с настройкой: на земле интегралы нулевые, тут — сама функция
    RateAxis a = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
    a.setIntegral(1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, a.integral());   // предел соблюдается и при повороте
}

// 014: iterm_windup — моторы разошлись больше порога: I копится слабее, на упоре стоит.
void test_iterm_windup_scales_integral()
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, itermWindupScale(0.5f, 0.85f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, itermWindupScale(0.925f, 0.85f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, itermWindupScale(1.0f, 0.85f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, itermWindupScale(1.0f, 1.0f));   // 100 % — выкл
    RateAxis a = makeAxis(0.0f, 0.1f, 0.0f, 0.0f);
    for (int i = 0; i < 100; ++i) a.update(10.0f, 0.0f, 1.0f, itermWindupScale(1.0f, 0.85f), false, false);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.integral());
}

// 015 и реестр: тонкости PID — настройки профиля; модель — как было, BF 4.5 — свои.
void test_pid_extras_from_params()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterTune t = p.tune();
    // умолчания модели: поведение как до этих настроек
    TEST_ASSERT_EQUAL(static_cast<int>(ItermRelax::RPY), static_cast<int>(t.pid.relax));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, t.pid.relaxCutoffHz);
    TEST_ASSERT_TRUE(t.pid.relaxError);
    TEST_ASSERT_FALSE(t.pid.itermRotation);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, t.pid.itermWindup);
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().iLimit, t.iLimit);
    TEST_ASSERT_EQUAL_FLOAT(roundf(p.modelTune().iLimit * 1000.0f), p.defaultValue(PARAM_ITERM_LIMIT));
    for (uint8_t a = 0; a < 3; ++a) TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.dMax[a]);

    // iterm_limit в единицах BF: 200 — пятая часть хода моторов
    TEST_ASSERT_TRUE(p.parse(PARAM_ITERM_LIMIT, 0, "200", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ITERM_RELAX, 0, "RP_INC", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ITERM_RELAX_TYPE, 0, "GYRO", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ITERM_WINDUP, 0, "85", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ITERM_ROTATION, 0, "ON", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ITERM_WINDUP, 0, "20", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(0.2f, t.iLimit);
    TEST_ASSERT_EQUAL(static_cast<int>(ItermRelax::RP_INC), static_cast<int>(t.pid.relax));
    TEST_ASSERT_EQUAL(static_cast<int>(ItermRelaxType::GYRO), static_cast<int>(t.pid.relaxType));
    TEST_ASSERT_EQUAL_FLOAT(0.85f, t.pid.itermWindup);
    TEST_ASSERT_TRUE(t.pid.itermRotation);
    // другой PID-профиль — свои значения
    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_FALSE(p.tune().pid.itermRotation);
    TEST_ASSERT_TRUE(p.selectPidProfile(0));

    // d_max (BF 2025.12): D из таблицы — в покое
    const float d = p.tune().roll.d;
    const float dBf = roundf(gainToBf(PidTerm::D, 0, d));
    char text[16];
    snprintf(text, sizeof(text), "%d", static_cast<int>(dBf) + 10);
    TEST_ASSERT_TRUE(p.parse(PARAM_D_MAX_ROLL, 0, text, err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, d, t.roll.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::D, 0, dBf + 10.0f), t.pid.dMax[0]);
    p.reset(PARAM_D_MAX_ROLL, 0);
    // d_min (BF 4.5): в покое — d_min, D из таблицы — на движении
    TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 0, "45", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_D_ROLL, 0, "40", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_D_MIN_ROLL, 0, "30", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::D, 0, 30.0f), t.roll.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::D, 0, 40.0f), t.pid.dMax[0]);
    // d_min не меньше D — D постоянный
    TEST_ASSERT_TRUE(p.parse(PARAM_D_MIN_ROLL, 0, "45", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.tune().pid.dMax[0]);
    // старые имена BF 4.5 — те же настройки
    TEST_ASSERT_EQUAL(PARAM_D_MAX_GAIN, findParam("d_min_gain"));
    TEST_ASSERT_EQUAL(PARAM_D_MAX_ADVANCE, findParam("D_MIN_ADVANCE"));
    TEST_ASSERT_EQUAL(-1, findParam("d_min_gainx"));
}

void test_rate_axis_d_on_measurement_and_feedforward()
{
    RateAxis a = makeAxis(0.0f, 0.0f, 0.001f, 0.0f);
    a.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
    a.update(0.0f, 10.0f, 1.0f, 1.0f, false, false);   // разгон +10 °/с за 1 мс
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -10.0f, a.lastTerms().d);
    // движение стика не даёт пинка по D, только FF
    RateAxis b = makeAxis(0.0f, 0.0f, 0.001f, 0.0001f);
    b.update(0.0f, 0.0f, 1.0f, 1.0f, false, false);
    for (int i = 0; i < 20; ++i) b.update(100.0f * (i + 1), 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.lastTerms().d);
    TEST_ASSERT_TRUE(b.lastTerms().ff > 0.5f);
}

// ---------------- ориентация ----------------

static void accelFor(float rollDeg, float pitchDeg, float out[3])
{
    const float r = rollDeg * PI_F / 180.0f, p = pitchDeg * PI_F / 180.0f;
    out[0] = sinf(p);
    out[1] = sinf(r) * cosf(p);   // Y влево: правый борт вниз -> «верх» влево
    out[2] = cosf(r) * cosf(p);
}

void test_attitude_starts_from_accelerometer()
{
    AttitudeQuat a;
    float acc[3], gyro[3] = { 0, 0, 0 };
    accelFor(30.0f, -20.0f, acc);
    a.update(gyro, acc, 0.001f);
    TEST_ASSERT_TRUE(a.isInitialized());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 30.0f, a.rollDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -20.0f, a.pitchDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, a.yawDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, acosf(cosf(30 * PI_F / 180) * cosf(20 * PI_F / 180)) * 180 / PI_F, a.tiltDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.verticalAccel(acc));
}

// Флип по крену на 360° гироскопом — ориентация возвращается (кватернион не «теряется»).
void test_attitude_integrates_full_flip_and_yaw()
{
    AttitudeQuat a;
    a.configure(0.0f, 0.0f);   // без акселерометра — только гироскоп
    float acc[3] = { 0, 0, 1 }, gyro[3] = { 720, 0, 0 };
    a.update(gyro, acc, 0.001f);
    for (int i = 0; i < 250; ++i) a.update(gyro, acc, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 180.0f, fabsf(a.rollDeg()));
    TEST_ASSERT_TRUE(a.cosTilt() < -0.99f);
    for (int i = 0; i < 250; ++i) a.update(gyro, acc, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, a.rollDeg());
    float yaw[3] = { 0, 0, 90 };
    for (int i = 0; i < 1000; ++i) a.update(yaw, acc, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, a.yawDeg());
}

void test_attitude_accelerometer_pulls_slowly_and_only_near_1g()
{
    AttitudeQuat a;
    a.configure(2.0f, 0.2f);
    float level[3] = { 0, 0, 1 }, gyro[3] = { 0, 0, 0 }, tilted[3];
    a.update(gyro, level, 0.001f);
    accelFor(20.0f, 0.0f, tilted);
    a.setGrounded(false);
    for (int i = 0; i < 1000; ++i) a.update(gyro, tilted, 0.001f);   // 1 с при τ = 2 с
    TEST_ASSERT_TRUE(a.rollDeg() > 5.0f && a.rollDeg() < 12.0f);
    // 1.5 g (разгон) — не опора
    AttitudeQuat b;
    b.configure(2.0f, 0.2f);
    b.update(gyro, level, 0.001f);
    b.setGrounded(false);
    float hard[3] = { tilted[0] * 1.5f, tilted[1] * 1.5f, tilted[2] * 1.5f };
    for (int i = 0; i < 1000; ++i) b.update(gyro, hard, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b.rollDeg());
    // на земле — быстро
    AttitudeQuat c;
    c.configure(2.0f, 0.2f);
    c.update(gyro, level, 0.001f);
    c.setGrounded(true);
    for (int i = 0; i < 1000; ++i) c.update(gyro, tilted, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, c.rollDeg());
    c.reset();
    TEST_ASSERT_FALSE(c.isInitialized());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, c.qw());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.qx() + c.qy() + c.qz());
}

// P32: в полёте поправка гаснет при ускорении по GPS, без GPS — при наклоне.
void test_attitude_trust_fades_with_gps_accel_or_tilt()
{
    AttitudeQuat a;
    a.configure(2.0f, 0.2f);
    float level[3] = { 0, 0, 1 }, gyro[3] = { 0, 0, 0 }, tilted[3];
    a.update(gyro, level, 0.001f);
    a.setGrounded(false);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, a.flightTrust());           // ровно, GPS нет
    a.setGroundAccel(0.3f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, a.flightTrust());           // шум GPS
    a.setGroundAccel(1.45f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, a.flightTrust());
    a.setGroundAccel(3.0f);                                   // разгон — акселерометр не опора
    accelFor(20.0f, 0.0f, tilted);
    for (int i = 0; i < 1000; ++i) a.update(gyro, tilted, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.rollDeg());
    // без GPS — по наклону: 25° — наполовину, 40° — никак
    AttitudeQuat b;
    accelFor(25.0f, 0.0f, tilted);
    b.update(gyro, tilted, 0.001f);
    b.setGrounded(false);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, b.flightTrust());
    accelFor(40.0f, 0.0f, tilted);
    AttitudeQuat c;
    c.update(gyro, tilted, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.flightTrust());

    // ускорение по скорости GPS: 10 Гц, разгон 2 м/с² на север
    GpsAccel g;
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, g.accel());
    for (int i = 0; i < 1000; ++i)
    {
        const bool fresh = i % 100 == 0;
        g.update(fresh, true, 2.0f * i / 1000.0f, 0.0f, 0.001f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f, g.accel());
    for (int i = 0; i < 600; ++i) g.update(false, true, 0, 0, 0.001f);   // фиксов нет 0.6 с
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, g.accel());
}

// 067, MEKF: стоит на земле, гироскоп врёт на постоянную — горизонт на месте,
// смещение найдено. Рысканье акселерометр не видит: его смещение не найти
// (и не выдумать). Цикл 8 кГц даёт то же, что 1 кГц (шаг фильтра — раз в 1 мс).
void test_attitude_ekf_finds_gyro_bias_on_the_ground()
{
    for (float dt : { 0.001f, 0.000125f })
    {
        AttitudeQuat a;
        a.setEkf(true);
        float acc[3], gyro[3] = { 1.5f, -1.0f, 0.5f };
        accelFor(4.0f, -2.0f, acc);   // стоит на склоне
        const int steps = static_cast<int>(10.0f / dt);
        for (int i = 0; i < steps; ++i) a.update(gyro, acc, dt);
        TEST_ASSERT_FLOAT_WITHIN(0.2f, 4.0f, a.rollDeg());
        TEST_ASSERT_FLOAT_WITHIN(0.2f, -2.0f, a.pitchDeg());
        TEST_ASSERT_FLOAT_WITHIN(0.15f, 1.5f, a.gyroBiasDps(0));
        TEST_ASSERT_FLOAT_WITHIN(0.15f, -1.0f, a.gyroBiasDps(1));
        TEST_ASSERT_FLOAT_WITHIN(0.2f, 0.0f, a.gyroBiasDps(2));
        TEST_ASSERT_TRUE(a.tiltSigmaDeg() < 0.5f);
        TEST_ASSERT_TRUE(a.accelTrust() > 0.9f);
    }
    // Махони того же не умеет: стоит с ошибкой смещение / усиление
    AttitudeQuat m;
    float level[3] = { 0, 0, 1 }, gyro[3] = { 1.5f, 0, 0 };
    for (int i = 0; i < 10000; ++i) m.update(gyro, level, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.3f, m.rollDeg());   // 1.5 °/с / 5 1/с
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.gyroBiasDps(0));
}

// Стол, GETFUN F405V3: фильтр выучил смещение, потом нуль гироскопа
// откалибровали заново ('i') — без forgetGyroBias() старая поправка
// вычиталась из уже чистого гироскопа и уводила горизонт; курс — навсегда.
void test_attitude_forgets_bias_after_gyro_recalibration()
{
    AttitudeQuat a;
    a.setEkf(true);
    float acc[3], biased[3] = { 1.5f, -1.0f, 0.0f }, clean[3] = { 0, 0, 0 };
    accelFor(0.0f, 0.0f, acc);
    for (int i = 0; i < 10000; ++i) a.update(biased, acc, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 1.5f, a.gyroBiasDps(0));
    a.forgetGyroBias();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.gyroBiasDps(0));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.gyroBiasDps(1));
    const float yaw0 = a.yawDeg();
    for (int i = 0; i < 2000; ++i) a.update(clean, acc, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 0.0f, a.rollDeg());   // без сброса ушёл бы на ~0.3°/с·с
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, a.gyroBiasDps(0));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, yaw0, a.yawDeg());
}

// 067, MEKF: в полёте акселерометр показывает тягу, а она идёт по оси рамы —
// «ровно» при любом наклоне. Махони за 3 с утягивает горизонт к «ровно»,
// MEKF знает, что тяга — не тяжесть. С ускорением по GPS и курсом вираж —
// законный наклон, а ошибка горизонта без ускорения — видна и убирается.
void test_attitude_ekf_thrust_is_not_gravity_and_gps_acceleration_helps()
{
    const float zero[3] = { 0, 0, 0 };
    float tilted[3];
    accelFor(20.0f, 0.0f, tilted);
    const float phi = 20.0f * PI_F / 180.0f;
    const float thrust[3] = { 0, 0, 1.0f / cosf(phi) };   // держит высоту с креном 20°
    // Крен 20° и 4 с так: коптер разгоняется вправо, сопротивление винтов
    // (в их плоскости, c·v) растёт. Акселерометр: тяга по оси рамы + сопротивление.
    // drag — настоящий коэффициент: как в модели фильтра (0.3) и в полтора раза меньше.
    for (float drag : { 0.3f, 0.2f })
    {
        float roll[2] = {};
        for (int ekf = 0; ekf < 2; ++ekf)
        {
            AttitudeQuat a;
            a.configure(2.0f, 0.2f);
            a.setEkf(ekf != 0);
            a.update(zero, tilted, 0.001f);   // встал по акселерометру: крен 20°
            a.setGrounded(false);
            float v = 0.0f;   // вправо, м/с
            for (int i = 0; i < 4000; ++i)
            {
                const float dragY = -drag * cosf(phi) * v / 9.80665f;          // по оси Y рамы (вправо), g
                const float lift = (1.0f + sinf(phi) * dragY) / cosf(phi);     // тяга: высота держится
                v += 9.80665f * (cosf(phi) * dragY + sinf(phi) * lift) * 0.001f;
                const float acc[3] = { 0.0f, -dragY, lift };                   // X нос, Y влево, Z вверх
                a.update(zero, acc, 0.001f);
            }
            roll[ekf] = a.rollDeg();
        }
        TEST_ASSERT_TRUE(roll[0] < 17.0f);                 // Махони: ушёл к «ровно» больше чем на 3°
        // коэффициент в модели в полтора раза не тот — ошибка до 2°, всё равно меньше, чем без модели
        TEST_ASSERT_FLOAT_WITHIN(drag == 0.3f ? 0.3f : 2.0f, 20.0f, roll[1]);
        TEST_ASSERT_TRUE(roll[1] > roll[0] + 1.0f);
    }

    // вираж: крен 20°, GPS видит g·tg 20° = 3.57 м/с² вправо (курс — север: вправо — восток)
    AttitudeQuat turn;
    turn.setEkf(true);
    turn.update(zero, tilted, 0.001f);
    turn.setGrounded(false);
    turn.setGroundAccel(3.57f);
    turn.setGroundAccelVector(0.0f, 3.57f, 0.0f);
    for (int i = 0; i < 10000; ++i) turn.update(zero, thrust, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.0f, turn.rollDeg());

    // тот же вираж, но нос на восток, а фильтр считает рысканье от нуля:
    // ускорение на юг, курс минус рысканье — 90°
    AttitudeQuat east;
    east.setEkf(true);
    east.update(zero, tilted, 0.001f);
    east.setGrounded(false);
    east.setGroundAccel(3.57f);
    east.setGroundAccelVector(-3.57f, 0.0f, 90.0f);
    for (int i = 0; i < 10000; ++i) east.update(zero, thrust, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.0f, east.rollDeg());

    // оценка врёт на 6°, коптер висит ровно: GPS ускорения не видит —
    // значит, «верх» там, куда показывает тяга; за 10 с ошибка уходит
    AttitudeQuat off;
    off.setEkf(true);
    float wrong[3];
    accelFor(6.0f, 0.0f, wrong);
    const float hover[3] = { 0, 0, 1 };
    off.update(zero, wrong, 0.001f);
    off.setGrounded(false);
    off.setGroundAccel(0.0f);
    off.setGroundAccelVector(0.0f, 0.0f, 0.0f);
    for (int i = 0; i < 10000; ++i) off.update(zero, hover, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, off.rollDeg());
    // свободное падение (акселерометр молчит): поправки нет, оценка идёт по
    // гироскопу (с остатком смещения, выученного за переходный процесс) и не «ломается»
    const float fall[3] = { 0.01f, 0.0f, 0.02f };
    for (int i = 0; i < 2000; ++i) off.update(zero, fall, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 0.0f, off.rollDeg());
    TEST_ASSERT_TRUE(off.qw() == off.qw());
}

// test_attitude_ekf.cpp: MEKF — сопротивление винтов и ветер по GPS, компас (остатки 067)
void test_attitude_ekf_learns_rotor_drag_from_gps_velocity();
void test_attitude_ekf_rotor_drag_stands_still_in_hover_and_without_gps();
void test_attitude_ekf_learned_drag_keeps_horizon_in_long_tilt_without_gps();
void test_attitude_ekf_compass_finds_yaw_bias();
void test_attitude_ekf_compass_never_touches_the_horizon();
void test_attitude_ekf_compass_interference_is_gated();
void test_attitude_ekf_compass_returns_after_long_outage();
void test_attitude_ekf_unobservable_states_do_not_drift();
void test_attitude_ekf_covariance_stays_valid_in_float();
void test_attitude_ekf_saturated_gyro_raises_uncertainty();

// test_sysid.cpp: идентификация и автонастройка на известных системах (168, 169)
void test_sysid_fft_finds_a_sine();
void test_sysid_recovers_a_known_plant_in_closed_loop();
void test_autotune_margins_of_a_reference_loop();
void test_autotune_synthesis_on_a_known_plant();

// 168: chirp — частота растёт по логарифму от начала к концу за заданное
// время, размах растёт между lead и lag, не выше потолка и MAX_AMPLITUDE,
// вход и выход плавные; конечная частота — не выше 0.4 частоты цикла.
void test_chirp_sweeps_frequency_and_respects_limits()
{
    ChirpSettings s;
    s.amplitude[0] = 0.06f;
    s.amplitude[1] = 0.0f;   // ось пропускается
    s.startHz = 2.0f;
    s.endHz = 800.0f;        // выше 0.4 цикла — обрежется
    s.seconds = 4.0f;
    s.leadHz = 20.0f;
    s.lagHz = 60.0f;
    Chirp c;
    c.configure(s, 1000.0f);
    TEST_ASSERT_FALSE(c.active());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.update(0.001f));
    TEST_ASSERT_FALSE(c.start(1));
    TEST_ASSERT_TRUE(c.start(0));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 400.0f, c.endHz());
    float peakLow = 0, peakHigh = 0, first = 0, hzMid = 0, last = 1;
    int crossings = 0;
    float prev = 0;
    for (int i = 0; i < 4000; ++i)
    {
        const float v = c.update(0.001f);
        if (i == 5) first = fabsf(v);
        if (i == 1999) hzMid = c.hz();
        if (i > 520 && i < 800) peakLow = fmaxf(peakLow, fabsf(v));        // 4–6 Гц: до lead
        if (i > 3000 && i < 3700) peakHigh = fmaxf(peakHigh, fabsf(v));    // выше lag
        if (i < 1000 && prev < 0 && v >= 0) ++crossings;
        if (i == 3998) last = fabsf(v);
        prev = v;
    }
    for (int i = 0; i < 5; ++i) c.update(0.001f);   // 4000 шагов по 0.001f — чуть меньше 4 с
    TEST_ASSERT_FALSE(c.active());
    TEST_ASSERT_EQUAL(static_cast<int>(ChirpEnd::DONE), static_cast<int>(c.lastEnd()));
    TEST_ASSERT_TRUE(first < 0.002f && last < 0.005f);                    // плавный вход и выход
    TEST_ASSERT_FLOAT_WITHIN(0.004f, 0.061f, peakLow);
    TEST_ASSERT_FLOAT_WITHIN(0.012f, 0.18f, peakHigh);                    // в lag/lead = 3 раза больше
    TEST_ASSERT_FLOAT_WITHIN(1.0f, sqrtf(2.0f * 400.0f), hzMid);          // середина по времени — среднее геометрическое
    // за первую секунду: интеграл частоты 2·(400/2)^(t/4) — около 3.5 периода
    TEST_ASSERT_INT_WITHIN(1, 3, crossings);
    // потолок: размах не больше половины газа
    c.start(0);
    float capped = 0;
    for (int i = 0; i < 4000; ++i) capped = fmaxf(capped, fabsf(c.update(0.001f, 0.5f * 0.1f)));
    TEST_ASSERT_TRUE(capped <= 0.0501f && capped > 0.045f);
    TEST_ASSERT_EQUAL(2, c.runCount());
    // прервали — причина осталась, возбуждение ноль
    c.start(0);
    c.update(0.001f);
    c.stop(ChirpEnd::TILT);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.update(0.001f));
    TEST_ASSERT_EQUAL_STRING("TILT", chirpEndName(c.lastEnd()));
}

// ---------------- высота ----------------

void test_vertical_estimator_fuses_baro_and_accel()
{
    VerticalEstimator v;
    v.configure(2.5f);
    v.update(0.0f, 10.0f, true, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, v.altitude());
    // подъём 1 м/с: акселерометр дал скорость, барометр ведёт высоту
    float alt = 10.0f;
    for (int i = 0; i < 3000; ++i)
    {
        const float a = i < 100 ? 10.0f : 0.0f;   // разгон до 1 м/с за 0.1 с
        alt += (i < 100 ? 0.0005f * (i + 1) * 0.02f : 0.001f);
        v.update(a, alt, true, 0.001f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 1.0f, v.climbRate());
    TEST_ASSERT_FLOAT_WITHIN(0.3f, alt, v.altitude());
    TEST_ASSERT_TRUE(v.baroUsed());
    // смещение акселерометра выучивается
    VerticalEstimator b;
    b.configure(2.5f);
    for (int i = 0; i < 60000; ++i) b.update(0.3f, 0.0f, true, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.3f, b.accelBias());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, b.climbRate());
}

void test_vertical_estimator_without_baro_learns_bias_on_ground()
{
    VerticalEstimator v;
    v.configure(2.5f);
    v.setBiasLearning(true);
    for (int i = 0; i < 5000; ++i) v.update(0.2f, 0.0f, false, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.2f, v.accelBias());
    TEST_ASSERT_FALSE(v.baroUsed());
    v.setBiasLearning(false);
    v.reset(0.0f);
    for (int i = 0; i < 1000; ++i) v.update(0.2f - 1.0f, 0.0f, false, 0.001f);   // 1 с вниз с 1 м/с²
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -1.0f, v.climbRate());
}

void test_altitude_controller()
{
    AltitudeController c;
    AltitudeController::Settings s;
    c.configure(s, 0.3f);
    c.reset(5.0f, 0.3f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.3f, c.update(5.0f, 0.0f, 0.0f, true, 1.0f, 0.001f));
    TEST_ASSERT_TRUE(c.update(4.0f, 0.0f, 0.0f, true, 1.0f, 0.001f) > 0.3f);   // ниже цели — газ больше
    TEST_ASSERT_TRUE(c.update(5.0f, 0.0f, 0.0f, true, 0.7f, 0.001f) > 0.4f);   // наклон — больше тяги
    // пилот просит набор — цель едет вместе с коптером
    c.update(6.0f, 2.0f, 2.0f, true, 1.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, c.getTarget());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, c.climbTarget());
    c.setTarget(3.0f);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, c.getTarget());
    // новая оценка висения не меняет текущий газ
    const float before = c.learnedHover();
    c.setHover(0.25f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, before, c.learnedHover());
    TEST_ASSERT_EQUAL_FLOAT(0.25f, c.getHover());
    // долго тянет вверх (тяжелее, чем думали) — интеграл учит висение
    AltitudeController h;
    h.configure(s, 0.3f);
    h.reset(0.0f, 0.3f);
    for (int i = 0; i < 20000; ++i) h.update(0.0f, -0.2f, 0.0f, false, 1.0f, 0.001f);
    TEST_ASSERT_TRUE(h.learnedHover() > 0.33f);
}

// ---------------- фильтр гироскопа ----------------

void test_notch_centers_follow_rotation_and_blades()
{
    float c[NOTCH_HARMONICS];
    notchCenters(150.0f, 3, 80.0f, c);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, c[0]);
    TEST_ASSERT_EQUAL_FLOAT(300.0f, c[1]);
    TEST_ASSERT_EQUAL_FLOAT(450.0f, c[2]);
    notchCenters(60.0f, 2, 80.0f, c);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c[0]);     // ниже минимума — выключен
    TEST_ASSERT_EQUAL_FLOAT(120.0f, c[1]);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, c[2]);   // у двухлопастных — 3×
    notchCenters(0.0f, 3, 80.0f, c);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c[1]);
}

void test_gyro_filter_removes_motor_vibration()
{
    GyroFilter f;
    f.configure(1000.0f, 200.0f, 4.0f, 3, 80.0f);
    f.setRotationHz(150.0f);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, f.notchCenter(0));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.notchCenter(5));
    float peak = 0;
    for (int i = 0; i < 3000; ++i)
    {
        float r[3] = { 50.0f * sinf(2 * PI_F * 150.0f * i / 1000.0f) + 20.0f, 0, 0 };
        f.apply(r);
        if (i > 2000) peak = fmaxf(peak, fabsf(r[0] - 20.0f));
    }
    TEST_ASSERT_TRUE(peak < 2.0f);   // вибрация 50 °/с срезана, вращение 20 °/с осталось
    f.setRotationHz(0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.notchCenter(0));
}

// ---------------- контроллер: ARM и защиты ----------------

struct Bench
{
    CopterController ctl;
    CopterSensors sens;
    CopterRc rc;
    CopterOutputs out;

    explicit Bench(const CopterSettings& s = CopterSettings())
    {
        ctl.configure(deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600), s);
        sens.accel[2] = 1.0f;
        sens.batteryVolts = 25.0f;
        rc.linkOk = true;
        rc.mode = CopterMode::ANGLE;
    }

    void run(float seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 1000.0f); ++i) out = ctl.update(sens, rc);
    }

    bool armAfterBoot()
    {
        run(2.5f);
        rc.armSwitch = true;
        run(0.01f);
        return ctl.isArmed();
    }
};

void test_headfree_rotates_sticks_by_heading()
{
    // нос ушёл вправо на 90°: «от себя» — туда, где был нос, то есть влево
    float roll = 0.0f, pitch = -1.0f;
    headfreeRotate(roll, pitch, 90.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, pitch);
    // «вправо» — туда, куда смотрит нос сейчас: вперёд
    roll = 1.0f;
    pitch = 0.0f;
    headfreeRotate(roll, pitch, 90.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f, pitch);
    // разворот на 180°: всё наоборот; по диагонали — прижато к ±1
    roll = 0.5f;
    pitch = 0.3f;
    headfreeRotate(roll, pitch, 180.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.3f, pitch);
    roll = 1.0f;
    pitch = 1.0f;
    headfreeRotate(roll, pitch, 45.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, pitch);

    // в контроллере: курс запоминается при ARM, в ACRO HEADFREE не действует
    Bench b;
    b.rc.headfree = true;
    TEST_ASSERT_TRUE(b.armAfterBoot());
    TEST_ASSERT_TRUE(b.ctl.getStatus().headfree);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, b.ctl.getStatus().yaw, b.ctl.getStatus().headfreeRefDeg);
    b.rc.mode = CopterMode::ACRO;
    b.run(0.02f);
    TEST_ASSERT_FALSE(b.ctl.getStatus().headfree);
    b.rc.mode = CopterMode::HORIZON;
    b.run(0.02f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().headfree);
    b.rc.headfree = false;
    b.run(0.02f);
    TEST_ASSERT_FALSE(b.ctl.getStatus().headfree);
}

void test_fpv_angle_mix_rotates_roll_and_yaw_into_camera_axes()
{
    // камера вверх на 30°: рысканье стиком — вокруг оси камеры, часть уходит в крен
    float roll = 0.0f, yaw = 100.0f;
    fpvMixRotate(roll, yaw, 30.0f, 1000.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 50.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 86.60f, yaw);
    // крен стиком — вокруг взгляда камеры: часть уходит в рысканье влево
    roll = 100.0f;
    yaw = 0.0f;
    fpvMixRotate(roll, yaw, 30.0f, 1000.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 86.60f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, -50.0f, yaw);
    // 0° — без изменений; сумма — не выше потолка
    roll = 300.0f;
    yaw = -200.0f;
    fpvMixRotate(roll, yaw, 0.0f, 1000.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 300.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -200.0f, yaw);
    roll = 800.0f;
    yaw = 800.0f;
    fpvMixRotate(roll, yaw, 45.0f, 1000.0f, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 1000.0f, roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 0.0f, yaw);

    // в контроллере: только с тумблером, в ACRO/HORIZON и при fpv_mix_degrees > 0
    CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
    t.fpvMixDeg = 30.0f;
    Bench b;
    b.ctl.configure(t, CopterSettings());
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.mode = CopterMode::ACRO;
    b.rc.throttle = 0.3f;
    b.rc.yaw = 0.5f;
    b.run(0.2f);
    TEST_ASSERT_FALSE(b.ctl.getStatus().fpvMix);
    const float yawOnly = b.ctl.getStatus().setpoint[2];
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, b.ctl.getStatus().setpoint[0]);
    b.rc.fpvAngleMix = true;
    b.run(0.2f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().fpvMix);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, yawOnly * 0.5f, b.ctl.getStatus().setpoint[0]);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, yawOnly * 0.866f, b.ctl.getStatus().setpoint[2]);
    b.rc.mode = CopterMode::ANGLE;   // в ANGLE крен — угол: смешивать нечего
    b.run(0.05f);
    TEST_ASSERT_FALSE(b.ctl.getStatus().fpvMix);
    t.fpvMixDeg = 0.0f;
    b.ctl.configure(t, CopterSettings());
    b.rc.mode = CopterMode::ACRO;
    b.run(0.05f);
    TEST_ASSERT_FALSE(b.ctl.getStatus().fpvMix);

    // настройка и режим — как в BF
    CopterParams p;
    TEST_ASSERT_EQUAL(PARAM_FPV_MIX_DEGREES, findParam("fpv_mix_degrees"));
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_FPV_MIX_DEGREES, 0, "35", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_FPV_MIX_DEGREES, 0, "91", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 35.0f, p.tune().fpvMixDeg);
    bool found = false;
    uint8_t n = 0;
    const BoxInfo* boxes = boxTable(n);
    for (uint8_t i = 0; i < n; ++i) found = found || (boxes[i].id == 32 && boxes[i].works);
    TEST_ASSERT_TRUE(found);
}

void test_pinio_box_and_config_like_bf()
{
    CopterParams p;
    char err[96], out[32];
    // пусто — как в файле платы
    TEST_ASSERT_EQUAL_UINT8(40, p.pinioBox(0, 40));
    TEST_ASSERT_EQUAL_UINT8(255, p.pinioBox(3, 255));
    TEST_ASSERT_EQUAL_UINT8(CopterParams::PINIO_OUT | CopterParams::PINIO_INVERTED, p.pinioConfig(0, true));
    TEST_ASSERT_EQUAL_UINT8(CopterParams::PINIO_OUT, p.pinioConfig(1, false));
    // названные — свои, остальные — платы
    TEST_ASSERT_TRUE(p.parse(PARAM_PINIO_BOX, 0, "41, 40", err, sizeof(err)));
    p.format(PARAM_PINIO_BOX, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("41,40", out);
    TEST_ASSERT_EQUAL_UINT8(41, p.pinioBox(0, 40));
    TEST_ASSERT_EQUAL_UINT8(40, p.pinioBox(1, 41));
    TEST_ASSERT_EQUAL_UINT8(42, p.pinioBox(2, 42));
    TEST_ASSERT_TRUE(p.parse(PARAM_PINIO_CONFIG, 0, "129,1,0,1", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(129, p.pinioConfig(0, false));
    TEST_ASSERT_EQUAL_UINT8(1, p.pinioConfig(1, true));
    TEST_ASSERT_EQUAL_UINT8(0, p.pinioConfig(2, true));
    TEST_ASSERT_FALSE(p.parse(PARAM_PINIO_BOX, 0, "40,41,42,43,44", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_PINIO_BOX, 0, "256", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_PINIO_CONFIG, 0, "x", err, sizeof(err)));
    TEST_ASSERT_EQUAL(PARAM_PINIO_BOX, findParam("pinio_box"));
    TEST_ASSERT_EQUAL(PARAM_PINIO_CONFIG, findParam("pinio_config"));
}

void test_arm_requires_settling_then_arms_with_switch()
{
    Bench b;
    b.run(0.5f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_SETTLING);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    b.run(2.5f);
    // тумблер так и включён — нужен новый щелчок
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_SWITCH);
    b.rc.armSwitch = false;
    b.run(0.01f);
    TEST_ASSERT_EQUAL_HEX32(0, b.ctl.getStatus().armBlockers);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_EQUAL_UINT32(1, b.ctl.getStatus().armCount);
    TEST_ASSERT_TRUE(b.out.spinning);
    for (uint8_t i = 0; i < b.out.count; ++i) TEST_ASSERT_FLOAT_WITHIN(0.01f, b.ctl.getTune().idle, b.out.motor[i]);
    // выключил — моторы стоп сразу
    b.rc.armSwitch = false;
    b.run(0.001f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.out.spinning);
}

void test_arm_blockers()
{
    {
        Bench b;
        b.rc.throttle = 0.3f;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_THROTTLE);
    }
    {
        Bench b;
        b.rc.mode = CopterMode::ALT_HOLD;
        b.rc.throttle = 0.3f;   // в ALT_HOLD газ у центра ниже середины — можно
        TEST_ASSERT_TRUE(b.armAfterBoot());
    }
    {
        Bench b;
        b.sens.accel[0] = 0.5f;   // стоит под 30°
        b.sens.accel[2] = 0.866f;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_TILT);
    }
    {
        Bench b;
        b.sens.gyro[1] = 40.0f;   // качают в руках
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_MOVING);
    }
    {
        Bench b;
        b.sens.batteryVolts = 19.0f;   // 6S по 3.17 В
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_BATTERY);
    }
    {
        Bench b;
        b.sens.imuOk = false;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_IMU);
    }
    {
        // снаружи — только свои биты: CLI, приложение, плата
        Bench b;
        b.ctl.setExternalBlockers(ARM_BLOCK_CLI | ARM_BLOCK_MSP | ARM_BLOCK_TILT);
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_CLI);
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_MSP);
        TEST_ASSERT_FALSE(b.ctl.getStatus().armBlockers & ARM_BLOCK_TILT);
        b.ctl.setExternalBlockers(0);
        b.rc.armSwitch = false;
        b.run(0.1f);
        TEST_ASSERT_TRUE(b.armAfterBoot());
    }
    {
        // режим FAILSAFE с тумблера, PREARM, ARM не назначен
        Bench b;
        b.rc.failsafeSwitch = true;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_FAILSAFE_SWITCH);
        TEST_ASSERT_FALSE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NO_LINK);
    }
    {
        Bench b;
        b.rc.prearm = false;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NO_PREARM);
    }
    {
        // PARALYZE: только после ARM и на земле, держится до перезагрузки
        Bench b;
        b.rc.paralyze = true;   // включён при загрузке — не запирает
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.rc.paralyze = false;
        b.run(0.05f);
        b.rc.paralyze = true;   // в полёте — не действует
        b.run(0.05f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
        TEST_ASSERT_FALSE(b.ctl.getStatus().armBlockers & ARM_BLOCK_PARALYZE);
        b.rc.armSwitch = false;  // DISARM — защёлкнулся
        b.run(0.05f);
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_PARALYZE);
        b.rc.paralyze = false;   // выключить тумблер — не помогает
        b.run(0.05f);
        b.rc.armSwitch = true;
        b.run(0.05f);
        TEST_ASSERT_FALSE(b.ctl.isArmed());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_PARALYZE);
    }
    {
        // до первого ARM PARALYZE ничего не делает
        Bench b;
        b.run(2.5f);
        b.rc.paralyze = true;
        b.run(0.05f);
        TEST_ASSERT_FALSE(b.ctl.getStatus().armBlockers & ARM_BLOCK_PARALYZE);
        b.rc.armSwitch = true;
        b.run(0.01f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
    }
    {
        Bench b;
        b.rc.armAssigned = false;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NO_ARM_SWITCH);
    }
    {
        Bench b;
        b.rc.linkOk = false;
        TEST_ASSERT_FALSE(b.armAfterBoot());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NO_LINK);
    }
    // у каждой причины — слова и код, коды как в status Betaflight
    for (uint32_t bit = 1; bit && bit <= ARM_BLOCK_LAST; bit <<= 1)
    {
        TEST_ASSERT_NOT_EQUAL(0, strcmp("?", armBlockText(bit)));
        TEST_ASSERT_NOT_EQUAL(0, strcmp("?", armBlockCode(bit)));
        // слово для очков влезает в строку предупреждения
        TEST_ASSERT_NOT_EQUAL(0, strcmp("?", armBlockWord(bit)));
        TEST_ASSERT_LESS_OR_EQUAL(11, strlen(armBlockWord(bit)));
    }
    TEST_ASSERT_EQUAL_STRING("NO RADIO", armBlockWord(ARM_BLOCK_NO_LINK));
    TEST_ASSERT_EQUAL_STRING("THR DOWN", armBlockWord(ARM_BLOCK_THROTTLE));
    TEST_ASSERT_EQUAL_STRING("NOT SAVED", armBlockWord(ARM_BLOCK_MSP));
    TEST_ASSERT_EQUAL_STRING("?", armBlockText(0));
    TEST_ASSERT_EQUAL_STRING("RXLOSS", armBlockCode(ARM_BLOCK_NO_LINK));
    TEST_ASSERT_EQUAL_STRING("ANGLE", armBlockCode(ARM_BLOCK_TILT));
    TEST_ASSERT_EQUAL_STRING("THROTTLE", armBlockCode(ARM_BLOCK_THROTTLE));
    TEST_ASSERT_EQUAL_STRING("CLI", armBlockCode(ARM_BLOCK_CLI));
    TEST_ASSERT_EQUAL_STRING("MSP", armBlockCode(ARM_BLOCK_MSP));
    TEST_ASSERT_EQUAL_STRING("BOXFAILSAFE", armBlockCode(ARM_BLOCK_FAILSAFE_SWITCH));
}

void test_motor_test_only_disarmed_and_times_out()
{
    Bench b;
    b.run(2.5f);
    TEST_ASSERT_FALSE(b.ctl.startMotorTest(9, 0.1f, 1.0f));   // нет такого мотора
    TEST_ASSERT_TRUE(b.ctl.startMotorTest(2, 0.9f, 1.0f));    // доля тяги ограничена 0.3
    b.run(0.1f);
    TEST_ASSERT_TRUE(b.ctl.motorTestActive());
    TEST_ASSERT_TRUE(b.out.spinning);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, b.ctl.getTune().motorCommand(0.3f), b.out.motor[2]);
    // остальные — «стоп», а не 0: у DShot 0 — минимальный газ, мотор крутится
    TEST_ASSERT_TRUE(b.out.motor[0] < 0.0f);
    TEST_ASSERT_TRUE(b.out.motor[1] < 0.0f);
    TEST_ASSERT_TRUE(b.out.motor[3] < 0.0f);
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, dshot::throttleValue(b.out.motor[0], b.out.spinning));
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_MOTOR_TEST);
    b.run(1.0f);
    TEST_ASSERT_FALSE(b.ctl.motorTestActive());
    TEST_ASSERT_FALSE(b.out.spinning);
    TEST_ASSERT_TRUE(b.ctl.startMotorTest(0, 0.1f, 3.0f));
    b.ctl.stopMotorTest();
    TEST_ASSERT_FALSE(b.ctl.motorTestActive());
    // ARM прекращает проверку, заармленному — не запускается
    b.rc.armSwitch = false;
    b.run(0.01f);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.ctl.startMotorTest(0, 0.1f, 1.0f));
}

// 176c: мотор без винта — инерция 25 мс, «Гц на команду» на 20 % больше
// модели из KV (модель учится по телеметрии), холостые — 10 % хода.
struct MusicMotor
{
    float hz = 0.0f;
    void step(float cmd, float gain, float dt)
    {
        const float want = cmd < 0.0f ? 0.0f : gain * fmaxf(cmd, 0.1f * 0.35f);
        hz += (want - hz) * dt / 0.025f;
    }
};

void test_motor_music_tracks_notes_by_rpm()
{
    MotorMusic m;
    const float g = 400.0f;   // модель: 400 об/с на единицу команды
    TEST_ASSERT_FALSE(m.start(4, g, 0.1f));   // k вне 0.5…64
    TEST_ASSERT_TRUE(m.start(4, g, 7.0f));
    TEST_ASSERT_TRUE(m.note(0, 440.0f));
    TEST_ASSERT_TRUE(m.note(1, 660.0f));
    TEST_ASSERT_TRUE(m.note(2, 0.0f));        // пауза — холостые
    TEST_ASSERT_FALSE(m.note(4, 440.0f));     // нет мотора
    MusicMotor mot[4];
    float hz[MAX_MOTORS] = {}, cmd[MAX_MOTORS] = {};
    auto run = [&](float seconds, bool tel) {
        for (int k = 0; k < static_cast<int>(seconds * 1000.0f); ++k)
        {
            for (int i = 0; i < 4; ++i) hz[i] = mot[i].hz;
            m.update(0.001f, hz, tel, cmd);
            for (int i = 0; i < 4; ++i) mot[i].step(cmd[i], g * 1.2f, 0.001f);
        }
    };
    for (int k = 0; k < 3; ++k)
    {
        m.note(0, 440.0f);
        m.note(1, 660.0f);
        run(0.5f, true);
    }
    TEST_ASSERT_FLOAT_WITHIN(440.0f * 0.02f, 440.0f, mot[0].hz * 7.0f);
    TEST_ASSERT_FLOAT_WITHIN(660.0f * 0.02f, 660.0f, mot[1].hz * 7.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cmd[2]);                  // холостые
    TEST_ASSERT_TRUE(cmd[3] < 0.0f);                                 // не играет — стоит
    TEST_ASSERT_FLOAT_WITHIN(g * 0.2f * 0.15f, g * 1.2f, m.gain()); // модель выучилась
    // смена ноты: через 80 мс — в пределах полутона (6 %)
    m.note(0, 523.0f);
    run(0.08f, true);
    TEST_ASSERT_FLOAT_WITHIN(523.0f * 0.06f, 523.0f, mot[0].hz * 7.0f);
    // выше предела команды — упор MAX_COMMAND и флаг
    m.note(1, 5000.0f);
    run(0.3f, true);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, MotorMusic::MAX_COMMAND, cmd[1]);
    TEST_ASSERT_TRUE(m.tooHigh(1));
    // нот нет HOLD_S — музыка встала сама
    run(MotorMusic::HOLD_S + 0.05f, true);
    TEST_ASSERT_FALSE(m.active());
    TEST_ASSERT_FALSE(m.note(0, 440.0f));
}

// цикл 8 кГц (dt 125 мкс): модель учится, без нот музыка встаёт через HOLD_S
void test_motor_music_fast_loop()
{
    MotorMusic m;
    const float g = 400.0f, dt = 1.0f / 8000.0f;
    TEST_ASSERT_TRUE(m.start(4, g, 7.0f));
    MusicMotor mot;
    float hz[MAX_MOTORS] = {}, cmd[MAX_MOTORS] = {};
    for (int k = 0; k < 3; ++k)
    {
        m.note(0, 500.0f);
        for (int j = 0; j < 4000; ++j)
        {
            hz[0] = mot.hz;
            TEST_ASSERT_TRUE(m.update(dt, hz, true, cmd));
            mot.step(cmd[0], g * 0.8f, dt);
        }
    }
    TEST_ASSERT_FLOAT_WITHIN(500.0f * 0.02f, 500.0f, m.measuredHz(0));
    TEST_ASSERT_FLOAT_WITHIN(g * 0.8f * 0.1f, g * 0.8f, m.gain());
    int left = 0;
    while (m.update(dt, hz, true, cmd)) ++left;
    TEST_ASSERT_INT_WITHIN(20, static_cast<int>(MotorMusic::HOLD_S * 8000.0f) - 4000, left);   // 0,5 с уже прошло
    TEST_ASSERT_FALSE(m.active());
}

void test_motor_music_open_loop_without_telemetry()
{
    MotorMusic m;
    TEST_ASSERT_TRUE(m.start(4, 400.0f, 7.0f));
    m.note(MotorMusic::ALL, 700.0f);
    float cmd[MAX_MOTORS] = {};
    TEST_ASSERT_TRUE(m.update(0.001f, nullptr, false, cmd));
    for (int i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-5f, 700.0f / 7.0f / 400.0f, cmd[i]);
    m.note(2, MotorMusic::OFF);
    m.update(0.001f, nullptr, false, cmd);
    TEST_ASSERT_TRUE(cmd[2] < 0.0f);
}

void test_motor_music_in_controller_only_disarmed()
{
    Bench b;
    b.run(2.5f);
    TEST_ASSERT_TRUE(b.ctl.startMusic(14, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.0f, b.ctl.motorMusic()->mult());   // пар полюсов
    TEST_ASSERT_TRUE(b.ctl.musicNote(0, 600.0f));
    b.run(0.1f);
    TEST_ASSERT_TRUE(b.ctl.motorTestActive());
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_MOTOR_TEST);
    TEST_ASSERT_TRUE(b.out.spinning);
    TEST_ASSERT_TRUE(b.out.motor[0] > 0.0f && b.out.motor[0] <= MotorMusic::MAX_COMMAND);
    TEST_ASSERT_TRUE(b.out.motor[1] < 0.0f);
    // ползунок мотора останавливает музыку
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(1, 0.1f, 1.0f));
    TEST_ASSERT_FALSE(b.ctl.motorMusic()->active());
    b.ctl.stopMotorTest();
    // ARM: музыка встаёт, заармленному не запускается
    TEST_ASSERT_TRUE(b.ctl.startMusic(14, 0.0f));
    b.ctl.stopMusic();
    b.run(0.01f);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.ctl.startMusic(14, 0.0f));
    TEST_ASSERT_FALSE(b.ctl.musicNote(0, 440.0f));
}

// 079: ползунки моторов — каждый свой, «все сразу», продление и стоп.
void test_motor_test_sliders_per_motor()
{
    Bench b;
    b.run(2.5f);
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(1, 0.1f, 1.0f));
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(3, 0.2f, 1.0f));
    b.run(0.1f);
    TEST_ASSERT_TRUE(b.out.motor[0] < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, b.ctl.getTune().motorCommand(0.1f), b.out.motor[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, b.ctl.getTune().motorCommand(0.2f), b.out.motor[3]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, b.ctl.motorTestValue(3));
    // все сразу, выше предела — до MOTOR_TEST_MAX
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(CopterController::MOTOR_TEST_ALL, 0.9f, 1.0f));
    b.run(0.1f);
    for (uint8_t i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, b.ctl.getTune().motorCommand(CopterController::MOTOR_TEST_MAX), b.out.motor[i]);
    // продление: команда каждые 0.5 с — крутится 3 с; перестали — встал за 1 с
    for (int k = 0; k < 6; ++k)
    {
        b.ctl.setMotorTest(0, 0.1f, 1.0f);
        b.run(0.5f);
        TEST_ASSERT_TRUE(b.ctl.motorTestActive());
    }
    b.run(1.0f);
    TEST_ASSERT_FALSE(b.ctl.motorTestActive());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.ctl.motorTestValue(1));   // после остановки ползунки — на нуле
    // все на нуле — проверки нет
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(2, 0.1f, 1.0f));
    TEST_ASSERT_TRUE(b.ctl.setMotorTest(2, 0.0f, 1.0f));
    TEST_ASSERT_FALSE(b.ctl.motorTestActive());
    TEST_ASSERT_FALSE(b.ctl.setMotorTest(7, 0.1f, 1.0f));   // у квадра нет мотора 8
}

void test_link_loss_on_ground_disarms_and_needs_switch_toggle()
{
    Bench b;
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.linkOk = false;
    b.run(0.1f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());   // короткий провал — ждём
    b.run(0.5f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    b.rc.linkOk = true;
    b.run(0.5f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());   // тумблер так и стоит на ARM — сам не армится
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NOT_DISARMED);
    b.rc.armSwitch = false;
    b.run(0.01f);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    b.ctl.disarm();
    TEST_ASSERT_FALSE(b.ctl.isArmed());
}

// Биты причин — номера флагов запрета ARM Betaflight 4.5 (конфигуратор
// читает маску по номерам), наши — после них.
void test_arm_block_bits_are_betaflight_flags()
{
    TEST_ASSERT_EQUAL_HEX32(1u << 0, ARM_BLOCK_IMU);
    TEST_ASSERT_EQUAL_HEX32(1u << 1, ARM_BLOCK_FAILSAFE);
    TEST_ASSERT_EQUAL_HEX32(1u << 2, ARM_BLOCK_NO_LINK);
    TEST_ASSERT_EQUAL_HEX32(1u << 3, ARM_BLOCK_NOT_DISARMED);
    TEST_ASSERT_EQUAL_HEX32(1u << 4, ARM_BLOCK_FAILSAFE_SWITCH);
    TEST_ASSERT_EQUAL_HEX32(1u << 5, ARM_BLOCK_RUNAWAY);
    TEST_ASSERT_EQUAL_HEX32(1u << 6, ARM_BLOCK_CRASH);
    TEST_ASSERT_EQUAL_HEX32(1u << 7, ARM_BLOCK_THROTTLE);
    TEST_ASSERT_EQUAL_HEX32(1u << 8, ARM_BLOCK_TILT);
    TEST_ASSERT_EQUAL_HEX32(1u << 11, ARM_BLOCK_LOAD);
    TEST_ASSERT_EQUAL_HEX32(1u << 12, ARM_BLOCK_SETTLING);
    TEST_ASSERT_EQUAL_HEX32(1u << 13, ARM_BLOCK_CLI);
    TEST_ASSERT_EQUAL_HEX32(1u << 16, ARM_BLOCK_MSP);
    TEST_ASSERT_EQUAL_HEX32(1u << 21, ARM_BLOCK_REBOOT);
    TEST_ASSERT_EQUAL_HEX32(1u << 23, ARM_BLOCK_NO_ACC_CAL);
    TEST_ASSERT_EQUAL_HEX32(1u << 25, ARM_BLOCK_SWITCH);
    const char* bf[ARM_BLOCK_BF_COUNT] = { "NOGYRO", "FAILSAFE", "RXLOSS", "NOT_DISARMED", "BOXFAILSAFE", "RUNAWAY",
                                           "CRASH", "THROTTLE", "ANGLE", "BOOTGRACE", "NOPREARM", "LOAD", "CALIB",
                                           "CLI", "CMS", "BST", "MSP", "PARALYZE", "GPS", "RESC", "RPMFILTER",
                                           "REBOOT_REQD", "DSHOT_BBANG", "NO_ACC_CAL", "MOTOR_PROTO", "ARMSWITCH" };
    for (uint8_t i = 0; i < ARM_BLOCK_BF_COUNT; ++i) TEST_ASSERT_EQUAL_STRING(bf[i], armBlockCode(1u << i));
    // наши — вне маски BF, коды не повторяются
    TEST_ASSERT_FALSE(ARM_BLOCK_MOVING & ARM_BLOCK_BF_MASK);
    TEST_ASSERT_FALSE(ARM_BLOCK_CONFIG & ARM_BLOCK_BF_MASK);
    for (uint32_t a = 1; a && a <= ARM_BLOCK_LAST; a <<= 1)
        for (uint32_t b = a << 1; b && b <= ARM_BLOCK_LAST; b <<= 1) TEST_ASSERT_NOT_EQUAL(0, strcmp(armBlockCode(a), armBlockCode(b)));
}

// small_angle: стоит под 30° — с 25 не армится, с 35 и 180 — армится.
void test_small_angle_setting()
{
    const float limits[3] = { 25.0f, 35.0f, 180.0f };
    for (int k = 0; k < 3; ++k)
    {
        CopterSettings s;
        s.smallAngleDeg = limits[k];
        Bench b(s);
        b.sens.accel[0] = 0.5f;
        b.sens.accel[2] = 0.866f;
        TEST_ASSERT_EQUAL(k > 0, b.armAfterBoot());
        if (k == 0) TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_TILT);
    }
}

// auto_disarm_delay: заармлен на земле с газом внизу — DISARM через 5 с,
// газ двигали — отсчёт заново; 0 — не разоружается.
void test_auto_disarm_on_the_ground()
{
    {
        Bench b;
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.run(4.0f);
        b.rc.throttle = 0.04f;   // в пределах «газ внизу» — отсчёт идёт
        b.run(0.9f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
        b.run(0.2f);
        TEST_ASSERT_FALSE(b.ctl.isArmed());
        TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NOT_DISARMED);
        b.rc.armSwitch = false;
        b.run(0.01f);
        TEST_ASSERT_EQUAL_HEX32(0, b.ctl.getStatus().armBlockers);
        b.rc.armSwitch = true;
        b.run(0.01f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
        b.run(3.0f);
        b.rc.throttle = 0.08f;   // приподнял газ (коптер ещё не оторвался) — отсчёт заново
        b.run(0.05f);
        b.rc.throttle = 0.0f;
        b.run(3.0f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
    }
    {
        CopterSettings s;
        s.autoDisarmS = 0.0f;
        Bench b(s);
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.run(10.0f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
    }
}

// После DISARM failsafe'ом ARM ждёт, пока связь продержится
// failsafe_recovery_delay (FAILSAFE), и выключения тумблера (NOT_DISARMED).
void test_arm_after_failsafe_waits_for_recovery_delay()
{
    CopterSettings s;
    s.failsafeRecoveryS = 1.0f;
    Bench b(s);
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.linkOk = false;
    b.run(0.5f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_NO_LINK);
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_FAILSAFE);
    b.rc.linkOk = true;
    b.rc.armSwitch = false;
    b.run(0.5f);
    TEST_ASSERT_EQUAL_HEX32(ARM_BLOCK_FAILSAFE, b.ctl.getStatus().armBlockers);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    b.rc.armSwitch = false;
    b.run(0.6f);
    TEST_ASSERT_EQUAL_HEX32(0, b.ctl.getStatus().armBlockers);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
}

// Настройки безопасности и failsafe — в реестре под именами BF, в
// контроллер — в его единицах.
void test_safety_params_reach_the_controller()
{
    CopterParams p;
    TEST_ASSERT_TRUE(p.setValue(PARAM_SMALL_ANGLE, 0, 40.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_AUTO_DISARM_DELAY, 0, 0.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_FAILSAFE_DELAY, 0, 8.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_FAILSAFE_THROTTLE, 0, 1350.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_FAILSAFE_RECOVERY_DELAY, 0, 10.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_RUNAWAY_TAKEOFF_DEACTIVATE_DELAY, 0, 300.0f));
    char err[64];
    TEST_ASSERT_TRUE(p.parse(PARAM_FAILSAFE_PROCEDURE, 0, "DROP", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_FAILSAFE_SWITCH_MODE, 0, "kill", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_RUNAWAY_TAKEOFF_PREVENTION, 0, "OFF", err, sizeof(err)));
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, s.smallAngleDeg);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.autoDisarmS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f, s.failsafeDelayS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.35f, s.failsafeThrottle);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, s.failsafeRecoveryS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, s.runawayDeactivateS);
    TEST_ASSERT_FALSE(s.runawayPrevention);
    TEST_ASSERT_EQUAL(static_cast<int>(FailsafeProcedure::DROP), static_cast<int>(s.failsafeProcedure));
    TEST_ASSERT_EQUAL(static_cast<int>(FailsafeSwitchMode::KILL), static_cast<int>(s.failsafeSwitchMode));
    // умолчания — как в BF 4.5, кроме процедуры (у нас AUTO-LAND) и времени посадки
    CopterParams d;
    CopterSettings ds;
    d.applyTo(ds);
    TEST_ASSERT_EQUAL_FLOAT(25.0f, ds.smallAngleDeg);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, ds.autoDisarmS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, ds.failsafeDelayS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, ds.failsafeRecoveryS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f, ds.failsafeThrottleLowS);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ds.failsafeThrottle);
    TEST_ASSERT_TRUE(ds.runawayPrevention);
    TEST_ASSERT_EQUAL(static_cast<int>(FailsafeProcedure::AUTO_LAND), static_cast<int>(ds.failsafeProcedure));
    TEST_ASSERT_EQUAL_STRING("safety", paramGroupName(paramInfo(PARAM_FAILSAFE_DELAY).group));
}

void test_mode_names_and_settings()
{
    TEST_ASSERT_EQUAL_STRING("ACRO", copterModeName(CopterMode::ACRO));
    TEST_ASSERT_EQUAL_STRING("HORIZON", copterModeName(CopterMode::HORIZON));
    TEST_ASSERT_EQUAL_STRING("ANGLE", copterModeName(CopterMode::ANGLE));
    TEST_ASSERT_EQUAL_STRING("ALT_HOLD", copterModeName(CopterMode::ALT_HOLD));
    Bench b;
    TEST_ASSERT_TRUE(b.ctl.getSettings().airmode);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.ctl.getGyroFilter().notchCenter(0));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.ctl.axisTerms(7).p);
}

// ---------------- реестр настроек, единицы BF, профили, CLI ----------------

namespace
{
    class RamFlash : public IFlashStorage
    {
    public:
        size_t capacity() const override { return KeyValueStore::CAPACITY; }
        void read(uint8_t* destination, size_t size) override { memcpy(destination, bytes, size); }
        bool write(const uint8_t* source, size_t size) override
        {
            memcpy(bytes, source, size);
            return true;
        }
        uint8_t bytes[KeyValueStore::CAPACITY] = {};
    };

    struct CliCapture : public CliPort
    {
        std::string text;
        int statusCalls = 0;
        void write(const char* s) override { text += s; }
        void printStatus() override { ++statusCalls; }
        std::string take()
        {
            std::string t = text;
            text.clear();
            return t;
        }
    };

    bool has(const std::string& text, const char* what) { return text.find(what) != std::string::npos; }

    CopterParams& five5Params()
    {
        static CopterParams p;
        p.resetAll();
        p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        return p;
    }
}

void test_params_table_is_consistent()
{
    for (int i = 0; i < PARAM_COUNT; ++i)
    {
        const ParamInfo& a = paramInfo(static_cast<ParamId>(i));
        TEST_ASSERT_EQUAL_INT_MESSAGE(i, findParam(a.name), a.name);
        TEST_ASSERT_TRUE_MESSAGE(strlen(a.text) > 0 && a.min <= a.max, a.name);
        for (int j = i + 1; j < PARAM_COUNT; ++j)
        {
            const ParamInfo& b = paramInfo(static_cast<ParamId>(j));
            TEST_ASSERT_TRUE_MESSAGE(strcmp(a.name, b.name) != 0, a.name);
            TEST_ASSERT_TRUE_MESSAGE(paramNameHash(a.name) != paramNameHash(b.name), a.name);   // ключи во флеше
        }
    }
    TEST_ASSERT_EQUAL_INT(PARAM_P_ROLL, findParam("P_Roll"));
    TEST_ASSERT_EQUAL_INT(-1, findParam("p_rol"));
    TEST_ASSERT_EQUAL_INT(-1, findParam("no_such_param"));
    TEST_ASSERT_EQUAL_INT(PARAM_F_YAW, pidParam(2, PidTerm::F));
    TEST_ASSERT_EQUAL_STRING("pid", paramGroupName(paramInfo(PARAM_P_ROLL).group));
    TEST_ASSERT_EQUAL_STRING("rates", paramGroupName(paramInfo(PARAM_ROLL_SRATE).group));

    // умолчания из модели — в границах для всего каталога
    uint8_t n = 0;
    const BuildSpec* cat = buildCatalog(n);
    CopterParams p;
    for (uint8_t b = 0; b < n; ++b)
    {
        p.begin(cat[b], 1000.0f, EscProtocol::DSHOT600);
        for (int i = 0; i < PARAM_COUNT; ++i)
        {
            const ParamInfo& info = paramInfo(static_cast<ParamId>(i));
            if (info.type == ParamType::STRING) continue;
            const float d = p.defaultValue(static_cast<ParamId>(i));
            TEST_ASSERT_TRUE_MESSAGE(d >= info.min && d <= info.max, info.name);
        }
    }
}

void test_params_set_get_bounds_and_enums()
{
    CopterParams& p = five5Params();
    char err[96] = {}, out[48];
    TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 0, " 50 ", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_P_ROLL));
    TEST_ASSERT_TRUE(p.isSet(PARAM_P_ROLL, 0));
    p.format(PARAM_P_ROLL, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("50", out);

    TEST_ASSERT_FALSE(p.parse(PARAM_P_ROLL, 0, "251", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("допустимо 0 - 250", err);
    TEST_ASSERT_FALSE(p.parse(PARAM_P_ROLL, 0, "5x", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ROLL_RC_RATE, 0, "0", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.setValue(PARAM_P_ROLL, CopterParams::PROFILES, 40.0f));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_P_ROLL));

    // равное умолчанию — снова умолчание
    TEST_ASSERT_TRUE(p.setValue(PARAM_P_ROLL, 0, p.defaultValue(PARAM_P_ROLL)));
    TEST_ASSERT_FALSE(p.isSet(PARAM_P_ROLL, 0));

    // выбор из списка — по имени, без учёта регистра
    TEST_ASSERT_EQUAL(static_cast<int>(TuneSource::MODEL), static_cast<int>(p.source()));
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "betaflight", err, sizeof(err)));
    TEST_ASSERT_EQUAL(static_cast<int>(TuneSource::BETAFLIGHT), static_cast<int>(p.source()));
    p.format(PARAM_TUNE_SOURCE, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("BETAFLIGHT", out);
    TEST_ASSERT_FALSE(p.parse(PARAM_TUNE_SOURCE, 0, "KISS", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("допустимо: MODEL, BETAFLIGHT", err);

    // строки: до 8 символов, «-» — пусто
    TEST_ASSERT_TRUE(p.parse(PARAM_PROFILE_NAME, 1, "race", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("race", p.text(PARAM_PROFILE_NAME, 1));
    TEST_ASSERT_EQUAL_STRING("", p.text(PARAM_PROFILE_NAME, 0));
    TEST_ASSERT_FALSE(p.parse(PARAM_PROFILE_NAME, 1, "123456789", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_PROFILE_NAME, 1, "-", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.isSet(PARAM_PROFILE_NAME, 1));
}

// 176c: треки моторами — встроенные проходят проверку формата, трек играется
// контроллером до конца, свой трек — кусками во флеш и после перезагрузки.
void test_motor_tracks_builtin_and_custom_upload()
{
    for (uint8_t i = 0; i < MOTOR_TRACK_COUNT; ++i)
    {
        MotorTrack t;
        auto fetch = +[](void* c, uint16_t chunk, uint16_t* len) -> const uint8_t* {
            const MotorTrackInfo* info = static_cast<const MotorTrackInfo*>(c);
            *len = info->size;
            return chunk == 0 ? info->data : nullptr;
        };
        TEST_ASSERT_TRUE_MESSAGE(t.start(fetch, const_cast<MotorTrackInfo*>(&MOTOR_TRACKS[i]), MOTOR_TRACKS[i].size,
                                         MOTOR_TRACKS[i].size, 220.0f, 1000.0f, false),
                                 MOTOR_TRACKS[i].name);
        // перенос октавами: каждая нота — в диапазоне
        for (uint8_t n = 40; n < 100; ++n)
        {
            const float hz = t.fold(n);
            TEST_ASSERT_TRUE(hz >= 220.0f * 0.999f && hz <= 1000.0f * 1.001f);
        }
    }
    RamFlash flash;
    KeyValueStore kv(flash);
    CopterParams& p = five5Params();
    CopterSettings s;
    p.applyTo(s);
    Bench b;
    b.ctl.configure(p.tune(), s);
    b.run(2.5f);
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    cli.setStore(&kv);
    TEST_ASSERT_NOT_NULL(cli.playTrack("nope", false));
    TEST_ASSERT_NOT_NULL(cli.playTrack("custom", false));   // своего ещё нет
    TEST_ASSERT_NULL(cli.playTrack("scale", false));
    TEST_ASSERT_TRUE(b.ctl.motorTrack()->isPlaying());
    b.run(0.3f);
    TEST_ASSERT_TRUE(b.out.motor[0] > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, b.out.motor[0], b.out.motor[3]);   // один голос — все четыре мотора
    const float first = b.ctl.motorMusic()->targetHz(0);
    b.run(0.5f);
    TEST_ASSERT_TRUE(b.ctl.motorMusic()->targetHz(0) > first);           // гамма идёт вверх
    // 30 нот по 0.5 с: через 16 с трек кончился, музыка выключилась сама
    b.run(16.0f);
    TEST_ASSERT_FALSE(b.ctl.motorMusic()->active());
    TEST_ASSERT_FALSE(b.ctl.motorTrack()->isPlaying());
    TEST_ASSERT_FALSE(b.out.spinning);

    // свой трек: 1 голос, 120 нот по 100 мс = 244 байта = 6 кусков
    std::vector<uint8_t> t = { 'T', 1, 100, 0, 120, 0 };
    for (int k = 0; k < 120; ++k)
    {
        t.push_back(static_cast<uint8_t>(60 + k % 12));
        t.push_back(1);
    }
    for (size_t off = 0, i = 0; off < t.size(); off += CopterCli::TRACK_CHUNK, ++i)
    {
        const uint8_t len = static_cast<uint8_t>(std::min<size_t>(CopterCli::TRACK_CHUNK, t.size() - off));
        TEST_ASSERT_NULL(cli.trackChunk(static_cast<uint16_t>(i), &t[off], len));
    }
    TEST_ASSERT_NOT_NULL(cli.trackSave(static_cast<uint16_t>(t.size() - 1)));   // длина не та — отказ
    TEST_ASSERT_NULL(cli.trackSave(static_cast<uint16_t>(t.size())));
    TEST_ASSERT_EQUAL_UINT16(t.size(), cli.customTrackSize());
    {
        KeyValueStore kv2(flash);   // «перезагрузка»
        cli.setStore(&kv2);
        TEST_ASSERT_EQUAL_UINT16(t.size(), cli.customTrackSize());
        TEST_ASSERT_NULL(cli.playTrackIndex(MOTOR_TRACK_COUNT + 1, true));   // custom, по кругу
        b.run(13.0f);                                                        // 12 с трека + круг
        TEST_ASSERT_TRUE(b.ctl.motorTrack()->isPlaying());
        // тумблер ARM: тишина, ARM — следующим включением
        b.rc.armSwitch = true;
        b.run(0.05f);
        TEST_ASSERT_FALSE(b.ctl.motorMusic()->active());
        TEST_ASSERT_FALSE(b.ctl.isArmed());
        b.rc.armSwitch = false;
        b.run(0.05f);
        b.rc.armSwitch = true;
        b.run(0.05f);
        TEST_ASSERT_TRUE(b.ctl.isArmed());
        TEST_ASSERT_NOT_NULL(cli.playTrack("scale", false));   // заармленному — нет
        cli.setStore(nullptr);
    }
}

// attitude_drag: сопротивление винтов, которое фильтр ориентации выучил в
// полёте, — в настройку и во флеш (контроллер при этом не пересчитывается:
// оценка в нём уже работает), а после включения — снова фильтру.
void test_params_attitude_drag_is_learned_saved_and_restored()
{
    RamFlash flash;
    {
        KeyValueStore kv(flash);
        CopterParams& p = five5Params();
        CopterSettings s;
        p.applyTo(s);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, s.dragCoef);   // не измерено
        Bench b;
        b.ctl.configure(p.tune(), s);
        TEST_ASSERT_EQUAL_FLOAT(0.3f, b.ctl.getAttitude().dragCoef());
        TEST_ASSERT_EQUAL_FLOAT(0.5f, b.ctl.getAttitude().dragSigma());
        TEST_ASSERT_FALSE(b.ctl.getAttitude().dragLearned());

        CliCapture port;
        CopterCli cli(p, b.ctl, port);
        cli.setStore(&kv);
        TEST_ASSERT_TRUE(p.learnDrag(0.4512f));
        TEST_ASSERT_EQUAL_FLOAT(451.0f, p.value(PARAM_ATTITUDE_DRAG));
        TEST_ASSERT_TRUE(cli.storeQuietly());
        // контроллер не тронут: настройка в нём прежняя (как и ориентация, высота, дом)
        TEST_ASSERT_EQUAL_FLOAT(0.0f, b.ctl.getSettings().dragCoef);

        // мелочь (меньше 5 %) флеш не трогает; ноль и «не число» — не значение
        TEST_ASSERT_FALSE(p.learnDrag(0.44f));
        TEST_ASSERT_FALSE(p.learnDrag(0.47f));
        TEST_ASSERT_FALSE(p.learnDrag(0.0f));
        TEST_ASSERT_FALSE(p.learnDrag(NAN));
        TEST_ASSERT_FALSE(p.learnDrag(3.0f));   // вне границ настройки
        TEST_ASSERT_EQUAL_FLOAT(451.0f, p.value(PARAM_ATTITUDE_DRAG));

        // у пилота несохранённая правка в CLI — чужое «save» за него не делаем
        TEST_ASSERT_TRUE(cli.enter());
        cli.execute("set small_angle = 60");
        TEST_ASSERT_TRUE(cli.hasUnsaved());
        TEST_ASSERT_TRUE(p.learnDrag(0.30f));
        TEST_ASSERT_FALSE(cli.storeQuietly());
    }
    {
        KeyValueStore kv(flash);   // «перезагрузка»
        CopterParams p;
        p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        TEST_ASSERT_TRUE(p.load(kv));
        TEST_ASSERT_EQUAL_FLOAT(451.0f, p.value(PARAM_ATTITUDE_DRAG));   // записанное до правки пилота
        TEST_ASSERT_EQUAL_FLOAT(25.0f, p.value(PARAM_SMALL_ANGLE));      // его правка не сохранена
        CopterSettings s;
        p.applyTo(s);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.451f, s.dragCoef);
        Bench b;
        b.ctl.configure(p.tune(), s);
        // следующий полёт начинается с выученного, и вера ему — ±15 %
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.451f, b.ctl.getAttitude().dragCoef());
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.15f, b.ctl.getAttitude().dragSigma());
        // вписано руками в CLI — то же самое
        CliCapture port;
        CopterCli cli(p, b.ctl, port);
        TEST_ASSERT_TRUE(cli.enter());
        cli.execute("set attitude_drag = 220");
        cli.execute("save");
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.22f, b.ctl.getAttitude().dragCoef());
    }
}

// Заданного больше, чем помещается в хранилище, — save отказывает, а не пишет за буфер,
// и прежняя запись цела.
void test_params_save_refuses_overflow()
{
    RamFlash flash;
    KeyValueStore kv(flash);
    CopterParams q;
    q.setValue(PARAM_P_ROLL, 0, 50.0f);
    TEST_ASSERT_TRUE(q.save(kv));
    // чужие ключи заняли почти всё
    static uint8_t junk[KeyValueStore::CAPACITY - 300] = {};
    TEST_ASSERT_TRUE(kv.put("other", "junk", junk, sizeof(junk)));
    CopterParams p;
    for (uint16_t i = 0; i < PARAM_COUNT; ++i)
    {
        const ParamId id = static_cast<ParamId>(i);
        const ParamInfo& info = paramInfo(id);
        if (info.type == ParamType::STRING) continue;
        const uint8_t slots = info.scope == ParamScope::MASTER ? 1 : CopterParams::PROFILES;
        for (uint8_t slot = 0; slot < slots; ++slot) p.setValue(id, slot, p.valueIn(id, slot) == info.min ? info.max : info.min);
    }
    TEST_ASSERT_FALSE(p.save(kv));
    CopterParams r;
    TEST_ASSERT_TRUE(r.load(kv));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, r.valueIn(PARAM_P_ROLL, 0));
}

// Большой diff BF (400+ строк: всё во всех профилях) сохраняется и читается
// после «перезагрузки»; повторный save без изменений флеш не пишет.
void test_params_big_diff_survives_reboot()
{
    RamFlash flash;
    size_t lines = 0;
    CopterParams p;
    for (uint16_t i = 0; i < PARAM_COUNT; ++i)
    {
        const ParamId id = static_cast<ParamId>(i);
        const ParamInfo& info = paramInfo(id);
        if (info.type == ParamType::STRING) continue;
        const uint8_t slots = info.scope == ParamScope::MASTER ? 1 : CopterParams::PROFILES;
        for (uint8_t slot = 0; slot < slots; ++slot, ++lines) p.setValue(id, slot, p.valueIn(id, slot) == info.min ? info.max : info.min);
    }
    TEST_ASSERT_TRUE(lines >= 400);
    {
        KeyValueStore kv(flash);
        kv.put("imu", "mount", "x", 1);
        TEST_ASSERT_TRUE(p.save(kv));
        TEST_ASSERT_TRUE(kv.commit());
        TEST_ASSERT_TRUE(kv.bytesUsed() > 2048);
        TEST_ASSERT_TRUE(p.save(kv));   // то же самое — образ не тронут
        TEST_ASSERT_FALSE(kv.isDirty());
    }
    KeyValueStore kv(flash);   // «перезагрузка»
    CopterParams q;
    TEST_ASSERT_TRUE(q.load(kv));
    for (uint16_t i = 0; i < PARAM_COUNT; ++i)
    {
        const ParamId id = static_cast<ParamId>(i);
        const ParamInfo& info = paramInfo(id);
        if (info.type == ParamType::STRING) continue;
        const uint8_t slots = info.scope == ParamScope::MASTER ? 1 : CopterParams::PROFILES;
        for (uint8_t slot = 0; slot < slots; ++slot) TEST_ASSERT_EQUAL_FLOAT(p.valueIn(id, slot), q.valueIn(id, slot));
    }
    TEST_ASSERT_TRUE(kv.contains("imu", "mount"));
}

void test_params_survive_flash_and_skip_unknown()
{
    RamFlash flash;
    {
        KeyValueStore kv(flash);
        kv.put("imu", "mount", "x", 1);   // чужие ключи рядом не мешают
        CopterParams& p = five5Params();
        char err[96];
        TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 0, "52", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 2, "61", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.parse(PARAM_PROFILE_NAME, 2, "wind", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.parse(PARAM_YAW_SRATE, 3, "50", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.selectPidProfile(2));
        TEST_ASSERT_TRUE(p.selectRateProfile(3));
        TEST_ASSERT_TRUE(p.save(kv));
        TEST_ASSERT_TRUE(kv.commit());
    }
    {
        KeyValueStore kv(flash);   // «перезагрузка»
        CopterParams p;
        p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        TEST_ASSERT_TRUE(p.load(kv));
        TEST_ASSERT_EQUAL(static_cast<int>(TuneSource::BETAFLIGHT), static_cast<int>(p.source()));
        TEST_ASSERT_EQUAL_UINT8(2, p.pidProfile());
        TEST_ASSERT_EQUAL_UINT8(3, p.rateProfile());
        TEST_ASSERT_EQUAL_FLOAT(52.0f, p.valueIn(PARAM_P_ROLL, 0));
        TEST_ASSERT_EQUAL_FLOAT(61.0f, p.value(PARAM_P_ROLL));
        TEST_ASSERT_EQUAL_FLOAT(45.0f, p.valueIn(PARAM_P_ROLL, 1));   // не задан — дефолт BF
        TEST_ASSERT_EQUAL_STRING("wind", p.text(PARAM_PROFILE_NAME, 2));
        TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_YAW_SRATE));
        TEST_ASSERT_TRUE(kv.contains("imu", "mount"));

        // defaults — ключа во флеше больше нет
        p.resetAll();
        TEST_ASSERT_TRUE(p.save(kv));
        TEST_ASSERT_FALSE(kv.contains(CopterParams::STORE_SPACE, CopterParams::STORE_KEY));
    }
    {
        // настройка, которой больше нет, пропускается; за границей — прижимается
        KeyValueStore kv(flash);
        uint8_t blob[3 + 7 + 7] = { CopterParams::STORE_VERSION, 0, 0 };
        const uint16_t gone = paramNameHash("no_such_param"), pr = paramNameHash("p_roll");
        const float big = 999.0f, any = 7.0f;
        blob[3] = static_cast<uint8_t>(gone);
        blob[4] = static_cast<uint8_t>(gone >> 8);
        blob[5] = 0;
        memcpy(blob + 6, &any, 4);
        blob[10] = static_cast<uint8_t>(pr);
        blob[11] = static_cast<uint8_t>(pr >> 8);
        blob[12] = 0;
        memcpy(blob + 13, &big, 4);
        TEST_ASSERT_TRUE(kv.put(CopterParams::STORE_SPACE, CopterParams::STORE_KEY, blob, sizeof(blob)));
        CopterParams p;
        p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        TEST_ASSERT_TRUE(p.load(kv));
        TEST_ASSERT_EQUAL_FLOAT(250.0f, p.value(PARAM_P_ROLL));
        // другая версия схемы — всё по умолчанию
        blob[0] = CopterParams::STORE_VERSION + 1;
        TEST_ASSERT_TRUE(kv.put(CopterParams::STORE_SPACE, CopterParams::STORE_KEY, blob, sizeof(blob)));
        TEST_ASSERT_FALSE(p.load(kv));
        TEST_ASSERT_FALSE(p.isSet(PARAM_P_ROLL, 0));
    }
}

// 003: модельная настройка 5" в единицах Betaflight и обратно.
void test_pid_in_betaflight_units()
{
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 45.0f * 0.032029f / 1000.0f, bfToGain(PidTerm::P, 0, 45.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 80.0f * 0.244381f * 2.5f / 1000.0f, bfToGain(PidTerm::I, 2, 80.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-12f, 30.0f * 0.000529f / 1000.0f, bfToGain(PidTerm::D, 1, 30.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-12f, 120.0f * 0.013754f * 0.01f / 1000.0f, bfToGain(PidTerm::F, 0, 120.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 37.0f, gainToBf(PidTerm::D, 0, bfToGain(PidTerm::D, 0, 37.0f)));

    CopterParams& p = five5Params();
    const CopterTune& m = p.modelTune();
    char msg[160];
    snprintf(msg, sizeof(msg), "freestyle5 в BF: P %.0f I %.0f D %.0f F %.0f; рысканье P %.0f I %.0f", p.defaultValue(PARAM_P_ROLL),
             p.defaultValue(PARAM_I_ROLL), p.defaultValue(PARAM_D_ROLL), p.defaultValue(PARAM_F_ROLL),
             p.defaultValue(PARAM_P_YAW), p.defaultValue(PARAM_I_YAW));
    TEST_MESSAGE(msg);
    // модель и BF — числа одного порядка (BF 4.5: P 45, I 80, D 40, F 120)
    TEST_ASSERT_TRUE_MESSAGE(p.defaultValue(PARAM_P_ROLL) >= 15.0f && p.defaultValue(PARAM_P_ROLL) <= 90.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(p.defaultValue(PARAM_I_ROLL) >= 10.0f && p.defaultValue(PARAM_I_ROLL) <= 160.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(p.defaultValue(PARAM_D_ROLL) >= 5.0f && p.defaultValue(PARAM_D_ROLL) <= 80.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(p.defaultValue(PARAM_F_ROLL) >= 5.0f && p.defaultValue(PARAM_F_ROLL) <= 250.0f, msg);
    TEST_ASSERT_EQUAL_FLOAT(roundf(gainToBf(PidTerm::P, 0, m.roll.p)), p.defaultValue(PARAM_P_ROLL));

    // не задано — модель как есть (без округления до целых BF)
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(m.roll.p, t.roll.p);
    TEST_ASSERT_TRUE(t.gainsFromModel);
    // своё число — только этот член
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 0, "50", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 50.0f * 0.032029f / 1000.0f, t.roll.p);
    TEST_ASSERT_EQUAL_FLOAT(m.roll.i, t.roll.i);
    TEST_ASSERT_EQUAL_FLOAT(m.pitch.p, t.pitch.p);
    TEST_ASSERT_FALSE(t.gainsFromModel);
    // расходы по стилю «фристайл»: 180..720 °/с, экспо 0.5 — в единицах BF Actual
    TEST_ASSERT_EQUAL_FLOAT(18.0f, p.value(PARAM_ROLL_RC_RATE));
    TEST_ASSERT_EQUAL_FLOAT(72.0f, p.value(PARAM_ROLL_SRATE));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_ROLL_EXPO));
    TEST_ASSERT_EQUAL_FLOAT(m.rates[0].apply(0.7f), t.rates[0].apply(0.7f));
    TEST_ASSERT_TRUE(p.parse(PARAM_ROLL_SRATE, 0, "100", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, p.tune().rates[0].apply(1.0f));
}

// 004: tune_source = BETAFLIGHT — дефолты BF 4.5 целиком.
void test_betaflight_source_takes_bf_45_defaults()
{
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    const uint16_t expect[3][4] = { { 45, 80, 40, 120 }, { 47, 84, 46, 125 }, { 45, 80, 0, 120 } };
    const uint16_t dMin[3] = { 30, 34, 0 };
    const CopterTune t = p.tune();
    const AxisGains* g[3] = { &t.roll, &t.pitch, &t.yaw };
    for (uint8_t a = 0; a < 3; ++a)
    {
        for (uint8_t k = 0; k < 4; ++k)
        {
            const PidTerm term = static_cast<PidTerm>(k);
            TEST_ASSERT_EQUAL_FLOAT(expect[a][k], p.defaultValue(pidParam(a, term)));
            // D из таблицы BF 4.5 — на резком движении, в покое — d_min
            const float want = term == PidTerm::D && dMin[a] ? dMin[a] : expect[a][k];
            TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(term, a, want), gainTerm(*g[a], term));
        }
        TEST_ASSERT_EQUAL_FLOAT(dMin[a], p.defaultValue(static_cast<ParamId>(PARAM_D_MIN_ROLL + a)));
        TEST_ASSERT_FLOAT_WITHIN(1e-9f, dMin[a] ? bfToGain(PidTerm::D, a, expect[a][2]) : 0.0f, t.pid.dMax[a]);
    }
    // I: relax RP 15 Гц SETPOINT, windup 85 %, limit 400
    TEST_ASSERT_EQUAL(static_cast<int>(ItermRelax::RP), static_cast<int>(t.pid.relax));
    TEST_ASSERT_EQUAL(static_cast<int>(ItermRelaxType::SETPOINT), static_cast<int>(t.pid.relaxType));
    TEST_ASSERT_EQUAL_FLOAT(15.0f, t.pid.relaxCutoffHz);
    TEST_ASSERT_EQUAL_FLOAT(0.85f, t.pid.itermWindup);
    TEST_ASSERT_EQUAL_FLOAT(400.0f, p.defaultValue(PARAM_ITERM_LIMIT));
    TEST_ASSERT_FALSE(t.gainsFromModel);
    TEST_ASSERT_EQUAL(static_cast<int>(TpaMode::D), static_cast<int>(t.pid.tpaMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, t.tpaAt(0.3f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.35f, t.tpaAt(1.0f));
    TEST_ASSERT_EQUAL_FLOAT(250.0f, t.gyroLpfHz);
    TEST_ASSERT_EQUAL_FLOAT(100.0f, t.yawLpfHz);
    TEST_ASSERT_EQUAL_FLOAT(0.4f, t.iLimit);
    // расходы Actual 70/670/0
    TEST_ASSERT_EQUAL_FLOAT(70.0f, t.rates[0].centerDps);
    TEST_ASSERT_EQUAL_FLOAT(670.0f, t.rates[2].maxDps);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.rates[1].expo);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 70.0f * 0.5f + 600.0f * 0.25f, t.rates[0].apply(0.5f));
    // модель осталась на месте: физика та же, что без BF
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().hoverThrust, t.hoverThrust);
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().minNotchHz, t.minNotchHz);

    // TPA только на D: P на полном газе не слабеет
    RateAxis axis;
    axis.configure(t.roll, 0.0f, 0.0f, 0.3f, 0.001f);
    axis.setTpaMode(TpaMode::D);
    axis.update(0.0f, 0.0f, 0.35f, 1.0f, true, false);
    axis.update(100.0f, 0.0f, 0.35f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, t.roll.p * 100.0f, axis.lastTerms().p);

    // обратно на модель
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "MODEL", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().roll.d, p.tune().roll.d);
    TEST_ASSERT_EQUAL(static_cast<int>(TpaMode::MODEL), static_cast<int>(p.tune().pid.tpaMode));
}

// 032: ползунки PID (simplified_*) — множители поверх модели и дефолтов BF;
// запас контура пересчитывается для того, что реально работает.
void test_simplified_pid_sliders_scale_gains_and_margin()
{
    CopterParams& p = five5Params();
    char err[96];
    const CopterTune& m = p.modelTune();
    // проверка контура на модельных PID — те же запасы, что насчитал deriveTune
    const LoopCheck base = checkLoop(p.tune());
    TEST_ASSERT_FLOAT_WITHIN(1.5f, m.gainMarginDb, base.gainMarginDb);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, m.phaseMarginDeg, base.phaseMarginDeg);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * m.crossoverHzRP, m.crossoverHzRP, base.crossoverHz);
    TEST_ASSERT_TRUE(p.tune().gainsFromModel);

    // общий ×1.5 — P, I, D, FF ×1.5 на всех осях (RPY), без округления модели
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_MASTER_MULTIPLIER, 0, "150", err, sizeof(err)));
    CopterTune t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.p * 1.5f, t.roll.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.i * 1.5f, t.roll.i);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.d * 1.5f, t.roll.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.ff * 1.5f, t.roll.ff);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.yaw.p * 1.5f, t.yaw.p);
    TEST_ASSERT_FALSE(t.gainsFromModel);
    // умолчание в таблице PID — уже с ползунком
    TEST_ASSERT_EQUAL_FLOAT(roundf(gainToBf(PidTerm::P, 0, m.roll.p) * 1.5f), p.defaultValue(PARAM_P_ROLL));
    // всё ×1.5 — |L| ×1.5 на всех частотах: запас по усилению −3.5 дБ, фаза та же
    const LoopCheck up = checkLoop(t);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, base.gainMarginDb - 20.0f * log10f(1.5f), up.gainMarginDb);

    // RP — рысканье не трогается; тангаж — свои P/I и D
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_PIDS_MODE, 0, "RP", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_PITCH_PI_GAIN, 0, "120", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_PITCH_D_GAIN, 0, "80", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_I_GAIN, 0, "50", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.yaw.p, t.yaw.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.pitch.p * 1.5f * 1.2f, t.pitch.p);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.pitch.i * 1.5f * 1.2f * 0.5f, t.pitch.i);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.pitch.d * 1.5f * 0.8f, t.pitch.d);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.d * 1.5f, t.roll.d);

    // заданное руками — как задано
    TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 0, "33", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::P, 0, 33.0f), p.tune().roll.p);

    // профили независимы: в профиле 1 ползунков нет
    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.roll.p, p.tune().roll.p);
    TEST_ASSERT_EQUAL_FLOAT(roundf(gainToBf(PidTerm::P, 0, m.roll.p)), p.defaultValue(PARAM_P_ROLL));
    TEST_ASSERT_TRUE(p.selectPidProfile(0));

    // OFF — PID только числами
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_PIDS_MODE, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, m.pitch.p, p.tune().pitch.p);

    // BETAFLIGHT: дефолты BF × ползунки; D на движении растёт от d_min по dmax_gain
    p.resetAll();
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_MASTER_MULTIPLIER, 0, "120", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_DMAX_GAIN, 0, "0", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(54.0f, p.defaultValue(PARAM_P_ROLL));       // 45 × 1.2
    TEST_ASSERT_EQUAL_FLOAT(36.0f, p.defaultValue(PARAM_D_MIN_ROLL));   // 30 × 1.2
    TEST_ASSERT_EQUAL_FLOAT(36.0f, p.defaultValue(PARAM_D_ROLL));       // без прибавки на движении
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_DMAX_GAIN, 0, "100", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(48.0f, p.defaultValue(PARAM_D_ROLL));       // 40 × 1.2
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::P, 0, 54.0f), p.tune().roll.p);
}

// 032: CLI предупреждает, если ползунки съели запас по усилению.
void test_cli_warns_when_gain_margin_is_low()
{
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("set simplified_master_multiplier = 110");
    TEST_ASSERT_FALSE(has(port.take(), "запас по усилению"));
    cli.execute("set simplified_master_multiplier = 200");   // +6 дБ к 12 — на грани
    cli.execute("set simplified_d_gain = 200");
    const std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# внимание: запас по усилению"), out.c_str());
    TEST_ASSERT_TRUE(checkLoop(p.tune()).gainMarginDb < MIN_GAIN_MARGIN_DB);
}

// 064: ползунки фильтров — срез модели × множитель; меньше срез — меньше запас по фазе.
void test_simplified_filter_sliders_scale_cutoffs()
{
    CopterParams& p = five5Params();
    char err[96];
    const CopterTune& m = p.modelTune();
    const LoopCheck base = checkLoop(p.tune());
    // срезы — целые Гц, как настройки BF
    TEST_ASSERT_FLOAT_WITHIN(0.5f, m.gyroLpfHz, p.tune().gyroLpfHz);
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER, 0, "50", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_DTERM_FILTER_MULTIPLIER, 0, "50", err, sizeof(err)));
    CopterTune t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(0.5f, m.gyroLpfHz * 0.5f, t.gyroLpfHz);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, m.dtermLpfHz * 0.5f, t.dtermLpfHz);
    const LoopCheck soft = checkLoop(t);
    TEST_ASSERT_TRUE(soft.phaseMarginDeg < base.phaseMarginDeg - 3.0f);
    // вверх — не выше 0.45 частоты цикла
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER, 0, "200", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, fminf(450.0f, m.gyroLpfHz * 2.0f), p.tune().gyroLpfHz);
    // OFF — срез модели
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_GYRO_FILTER, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_DTERM_FILTER, 0, "OFF", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(0.5f, m.gyroLpfHz, t.gyroLpfHz);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, m.dtermLpfHz, t.dtermLpfHz);
    // BETAFLIGHT: от их срезов (динамический PT1 250–500 Гц — нижний срез)
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_GYRO_FILTER, 0, "ON", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER, 0, "80", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 200.0f, p.tune().gyroLpfHz);
}

// 005: профили независимы, переключаются на ходу — и в полёте.
void test_profiles_are_independent_and_switch_on_the_fly()
{
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_P_ROLL, 1, "70", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ROLL_SRATE, 2, "90", err, sizeof(err)));
    const CopterTune t0 = p.tune();
    TEST_ASSERT_FALSE(p.isSet(PARAM_P_ROLL, 0));
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().roll.p, t0.roll.p);
    TEST_ASSERT_FALSE(p.selectPidProfile(4));

    Bench b;
    b.ctl.configure(t0);
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.throttle = 0.5f;
    b.run(0.5f);
    const uint32_t loops = b.ctl.getStatus().loops;

    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_TRUE(p.selectRateProfile(2));
    b.ctl.applyProfile(p.tune());
    TEST_ASSERT_TRUE(b.ctl.isArmed());                       // ARM, ориентация, счёт циклов — те же
    TEST_ASSERT_EQUAL_UINT32(loops, b.ctl.getStatus().loops);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::P, 0, 70.0f), b.ctl.getTune().roll.p);
    TEST_ASSERT_EQUAL_FLOAT(900.0f, b.ctl.getTune().rates[0].maxDps);
    TEST_ASSERT_EQUAL_FLOAT(t0.rates[1].maxDps, b.ctl.getTune().rates[1].maxDps);
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());

    // профиль 0 не тронут
    TEST_ASSERT_TRUE(p.selectPidProfile(0));
    TEST_ASSERT_EQUAL_FLOAT(t0.roll.p, p.tune().roll.p);
}

// ---------------- газ: пределы суммы, anti-gravity, throttle boost, TPA (016–020) ----------------

namespace
{
    // 5" из модели с заданными тонкостями PID-профиля.
    CopterTune fiveWith(const PidExtras& x)
    {
        CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
        t.pid = x;
        return t;
    }

    // ACRO, ARM, газ throttle 1 с — в воздухе.
    void armInAcro(Bench& b, float throttle)
    {
        b.rc.mode = CopterMode::ACRO;
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.rc.throttle = throttle;
        b.run(1.0f);
        TEST_ASSERT_TRUE(b.ctl.getStatus().airborne);
    }

    float motorAverage(const CopterOutputs& out)
    {
        float s = 0.0f;
        for (uint8_t i = 0; i < out.count; ++i) s += out.motor[i];
        return out.count ? s / out.count : 0.0f;
    }

    // Без TPA (кривая BF с точкой на полном газе): P — только ошибка и множители.
    PidExtras flatTpa()
    {
        PidExtras x;
        x.tpaMode = TpaMode::PD;
        x.tpaBreakpoint = 1.0f;
        return x;
    }
}

// 016: предел суммы PID — свой у крена и тангажа и у рысканья; в пределе I не копится.
void test_pidsum_limit_per_axis()
{
    PidExtras x;
    x.pidSumLimit = 0.5f;
    x.pidSumLimitYaw = 0.4f;
    RateAxis roll = makeAxis(0.01f, 0.0f, 0.0f, 0.0f);
    RateAxis yaw = makeAxis(0.01f, 0.0f, 0.0f, 0.0f);
    roll.setExtras(x, 0);
    yaw.setExtras(x, 2);
    // ошибка 100 °/с × P 0.01 = 1 — каждая ось упирается в свой предел
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, roll.update(100.0f, 0.0f, 1.0f, 1.0f, true, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.4f, yaw.update(-100.0f, 0.0f, 1.0f, 1.0f, true, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, roll.update(20.0f, 0.0f, 1.0f, 1.0f, true, false));
    RateAxis plain = makeAxis(0.01f, 0.0f, 0.0f, 0.0f);   // без настроек — ±1, как было
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, plain.update(300.0f, 0.0f, 1.0f, 1.0f, true, false));

    // P 0.3 + I дорастает до 0.2 — сумма в пределе, дальше I стоит; назад — сразу
    PidExtras y;
    y.relax = ItermRelax::OFF;
    y.relaxError = false;
    y.pidSumLimit = 0.5f;
    RateAxis pi = makeAxis(0.01f, 0.1f, 0.0f, 0.0f);
    pi.setExtras(y, 0);
    for (int i = 0; i < 300; ++i) pi.update(30.0f, 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.2f, pi.integral());
    const float held = pi.integral();
    pi.update(-30.0f, 0.0f, 1.0f, 1.0f, false, false);
    TEST_ASSERT_TRUE(pi.integral() < held - 0.002f);

    // реестр: модель — ±1000 (как было), BF — 500 и 400
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, p.defaultValue(PARAM_PIDSUM_LIMIT));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.tune().pid.pidSumLimitYaw);
    TEST_ASSERT_TRUE(p.parse(PARAM_PIDSUM_LIMIT_YAW, 0, "300", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_PIDSUM_LIMIT, 0, "50", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.3f, p.tune().pid.pidSumLimitYaw);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(500.0f, p.defaultValue(PARAM_PIDSUM_LIMIT));
    TEST_ASSERT_EQUAL_FLOAT(400.0f, p.defaultValue(PARAM_PIDSUM_LIMIT_YAW));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, p.tune().pid.pidSumLimit);
}

// 017: anti-gravity — рывок газом: I сильнее до 1 + gain/10 раз, P крена и
// тангажа — до +50 % при p_gain 100; газ ровный — всё как было.
void test_anti_gravity_boosts_i_and_p_on_throttle_punch()
{
    struct Punch
    {
        float p0 = 0, pMax = 0, pAfter = 0, iSteady = 0, iPunch = 0;
    };
    const auto punch = [](const PidExtras& x) {
        Punch r;
        Bench b;
        b.ctl.configure(fiveWith(x));
        armInAcro(b, 0.25f);
        b.sens.gyro[0] = -10.0f;   // ошибка крена +10 °/с
        b.run(0.05f);
        r.p0 = b.ctl.axisTerms(0).p;
        float i0 = b.ctl.axisTerms(0).i;
        b.run(0.01f);
        r.iSteady = b.ctl.axisTerms(0).i - i0;
        i0 = b.ctl.axisTerms(0).i;
        b.rc.throttle = 0.75f;
        for (int i = 0; i < 10; ++i)
        {
            b.run(0.001f);
            r.pMax = fmaxf(r.pMax, b.ctl.axisTerms(0).p);
        }
        r.iPunch = b.ctl.axisTerms(0).i - i0;
        b.run(1.5f);
        r.pAfter = b.ctl.axisTerms(0).p;
        return r;
    };

    PidExtras bf = flatTpa();   // дефолты BF 4.3+: 80, 5 Гц, 100 (у модели — то же без P)
    bf.antiGravityP = 1.0f;
    const Punch a = punch(bf);
    TEST_ASSERT_TRUE(a.p0 > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f * a.p0, 1.5f * a.p0, a.pMax);
    TEST_ASSERT_TRUE(a.iPunch > 5.0f * a.iSteady);
    TEST_ASSERT_FLOAT_WITHIN(0.01f * a.p0, a.p0, a.pAfter);

    PidExtras off = flatTpa();
    off.antiGravityI = 0.0f;
    const Punch o = punch(off);
    // P не растёт (0.5 % — переходный процесс режекторов, газ сдвинул обороты)
    TEST_ASSERT_FLOAT_WITHIN(0.005f * o.p0, o.p0, o.pMax);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * o.iSteady, o.iSteady, o.iPunch);

    // прежняя (I до ×4, ФНЧ 15 Гц) — рывок за 10 мс резче полного: сразу ×4, P не трогается
    PidExtras old = flatTpa();
    old.antiGravityI = 3.0f;
    old.antiGravityHz = 15.0f;
    const Punch m = punch(old);
    TEST_ASSERT_FLOAT_WITHIN(0.005f * m.p0, m.p0, m.pMax);
    char msg[160];
    snprintf(msg, sizeof(msg), "anti-gravity I in 10 ms punch / steady: BF %.2f, off %.2f, old %.2f", a.iPunch / a.iSteady,
             o.iPunch / o.iSteady, m.iPunch / m.iSteady);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE_MESSAGE(m.iPunch > 2.0f * m.iSteady && m.iPunch < 4.05f * m.iSteady, msg);

    // реестр: модель 80 / 5 Гц / 0, BF 80 / 5 Гц / 100
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(80.0f, p.defaultValue(PARAM_ANTI_GRAVITY_GAIN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.defaultValue(PARAM_ANTI_GRAVITY_P_GAIN));
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(8.0f, t.pid.antiGravityI);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, t.pid.antiGravityHz);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.antiGravityP);
    TEST_ASSERT_TRUE(p.parse(PARAM_ANTI_GRAVITY_P_GAIN, 0, "50", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ANTI_GRAVITY_CUTOFF_HZ, 0, "1", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, p.tune().pid.antiGravityP);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(8.0f, t.pid.antiGravityI);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, t.pid.antiGravityHz);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, t.pid.antiGravityP);   // задано руками — и в BF
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p.defaultValue(PARAM_ANTI_GRAVITY_P_GAIN));
}

// 018: throttle_boost — к газу со стика добавляется его быстрая часть:
// моторы догоняют рывок раньше, на ровном газе — как без добавки.
void test_throttle_boost_adds_the_fast_part_of_the_stick()
{
    PidExtras x;
    x.throttleBoost = 1.0f;   // throttle_boost 10
    Bench plain, boosted;
    boosted.ctl.configure(fiveWith(x));
    armInAcro(plain, 0.3f);
    armInAcro(boosted, 0.3f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, motorAverage(plain.out), motorAverage(boosted.out));
    plain.rc.throttle = boosted.rc.throttle = 0.5f;
    plain.run(0.01f);
    boosted.run(0.01f);
    TEST_ASSERT_TRUE(motorAverage(boosted.out) > motorAverage(plain.out) + 0.03f);
    TEST_ASSERT_EQUAL_FLOAT(plain.ctl.getStatus().throttle, boosted.ctl.getStatus().throttle);   // сам газ — без добавки
    plain.run(0.5f);
    boosted.run(0.5f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, motorAverage(plain.out), motorAverage(boosted.out));
    // вниз — так же быстрее
    plain.rc.throttle = boosted.rc.throttle = 0.3f;
    plain.run(0.01f);
    boosted.run(0.01f);
    TEST_ASSERT_TRUE(motorAverage(boosted.out) < motorAverage(plain.out) - 0.03f);

    // реестр: модель 0, BF 5 (×0.1)
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.tune().pid.throttleBoost);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, p.tune().pid.throttleBoostHz);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, p.tune().pid.throttleBoost);
    TEST_ASSERT_TRUE(p.parse(PARAM_THROTTLE_BOOST_CUTOFF, 0, "25", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(25.0f, p.tune().pid.throttleBoostHz);
}

// 019: TPA как в BF — PD или только D выше точки излома; MODEL — таблица модели.
void test_tpa_modes_like_betaflight()
{
    CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_EQUAL(static_cast<int>(TpaMode::MODEL), static_cast<int>(t.pid.tpaMode));
    TEST_ASSERT_EQUAL_FLOAT(t.tpa[5], t.tpaAt(0.5f));
    t.pid.tpaMode = TpaMode::D;
    t.pid.tpaRate = 0.5f;
    t.pid.tpaBreakpoint = 0.5f;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, t.tpaAt(0.4f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.75f, t.tpaAt(0.75f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, t.tpaAt(1.0f));

    // P слабеет в PD и MODEL, в D — нет; D — во всех
    const TpaMode modes[] = { TpaMode::PD, TpaMode::D, TpaMode::MODEL };
    for (TpaMode mode : modes)
    {
        PidExtras x;
        x.tpaMode = mode;
        RateAxis a = makeAxis(0.001f, 0.0f, 0.001f, 0.0f);
        a.setExtras(x, 0);
        a.update(0.0f, 0.0f, 0.5f, 1.0f, true, false);
        a.update(100.0f, 10.0f, 0.5f, 1.0f, true, false);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, (mode == TpaMode::D ? 1.0f : 0.5f) * 0.09f, a.lastTerms().p);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f * 10.0f, a.lastTerms().d);
    }

    // реестр: модель — MODEL, BF — D 65 % от 1350; точка в мкс газа
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(TpaMode::MODEL), p.defaultValue(PARAM_TPA_MODE));
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_MODE, 0, "PD", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_RATE, 0, "50", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_BREAKPOINT, 0, "1500", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_TPA_RATE, 0, "101", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_EQUAL(static_cast<int>(TpaMode::PD), static_cast<int>(t.pid.tpaMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, t.pid.tpaBreakpoint);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, t.tpaAt(1.0f));
    p.reset(PARAM_TPA_MODE, 0);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(TpaMode::D), p.defaultValue(PARAM_TPA_MODE));
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_MODE, 0, "MODEL", err, sizeof(err)));   // модельная таблица и на BF
    t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().tpa[10], t.tpaAt(1.0f));
}

// 020: tpa_low — на малом газе PD (D) слабее на tpa_low_rate; по умолчанию
// только до первого подъёма газа после ARM, с tpa_low_always — всегда.
void test_tpa_low_until_takeoff_or_always()
{
    CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, t.tpaLowAt(0.0f));   // модель: выкл
    t.pid.tpaLowRate = 0.2f;
    t.pid.tpaLowBreakpoint = 0.05f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, t.tpaLowAt(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.9f, t.tpaLowAt(0.025f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, t.tpaLowAt(0.05f));
    t.pid.tpaLowRate = -0.5f;   // меньше 0 — сильнее
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, t.tpaLowAt(0.0f));

    // в контроллере: P на нуле газа (ошибка постоянная) против P без поправки
    const auto pAtZero = [](bool always, bool rearm) {
        PidExtras x = flatTpa();
        x.tpaLowRate = 0.2f;
        x.tpaLowBreakpoint = 0.05f;
        x.tpaLowAlways = always;
        Bench b;
        b.ctl.configure(fiveWith(x));
        b.rc.mode = CopterMode::ACRO;
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.rc.throttle = 0.3f;   // взлёт
        b.run(0.2f);
        b.rc.throttle = 0.0f;
        b.run(0.3f);
        if (rearm)
        {
            b.rc.armSwitch = false;
            b.run(0.01f);
            b.rc.armSwitch = true;
            b.run(0.01f);
            TEST_ASSERT_TRUE(b.ctl.isArmed());
        }
        // ошибка маленькая: airmode поднимает газ смесителя на размах моторов
        b.sens.gyro[0] = -2.0f;
        b.run(0.05f);   // режекторы гироскопа отзвенели
        return b.ctl.axisTerms(0).p / (b.ctl.getTune().roll.p * 2.0f);
    };
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, pAtZero(false, false));   // взлетели — выкл
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.8f, pAtZero(false, true));    // заново ARM, газ не поднимали
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.8f, pAtZero(true, false));    // always — и после взлёта

    // реестр: модель — 0, BF — 20 % ниже 1050, OFF
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.tune().pid.tpaLowRate);
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_LOW_RATE, 0, "-30", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_TPA_LOW_ALWAYS, 0, "ON", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.3f, t.pid.tpaLowRate);
    TEST_ASSERT_TRUE(t.pid.tpaLowAlways);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.05f, t.pid.tpaLowBreakpoint);
    p.reset(PARAM_TPA_LOW_RATE, 0);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, p.tune().pid.tpaLowRate);
}

// ---------------- feedforward (021–025) ----------------

namespace
{
    // Одна ось, только FF: 1e-4 на °/с², I стоит (земля). Возвращает FF в °/с².
    RateAxis ffAxis(const PidExtras& x)
    {
        RateAxis a = makeAxis(0.0f, 0.0f, 0.0f, 1e-4f);
        a.setExtras(x, 0);
        return a;
    }

    float ffStep(RateAxis& a, float stickSp, float deflection, float raw, bool frame, float period)
    {
        FeedforwardInput in;
        in.stickSetpoint = stickSp;
        in.deflection = deflection;
        in.rawStick = raw;
        in.newFrame = frame;
        in.framePeriodS = period;
        a.setFeedforwardInput(in);
        a.update(stickSp, 0.0f, 1.0f, 1.0f, true, false);
        return a.lastTerms().ff / 1e-4f;
    }

    // «Лесенка» кадров 50 Гц: стик меняется только с кадром, за кадр +step
    // °/с (у alternate — то 0.5, то 1.5 шага: кадры приходят неровно).
    // Размах FF относительно среднего и среднее за последние 0.1 с из 0.4 с.
    void ffStairs(const PidExtras& x, bool alternate, float& ripple, float& mean)
    {
        RateAxis a = ffAxis(x);
        float lo = 1e9f, hi = -1e9f, sum = 0.0f, sp = 0.0f;
        int n = 0;
        for (int i = 0; i < 400; ++i)
        {
            const bool frame = i % 20 == 0;
            if (frame) sp += alternate ? ((i / 20) % 2 ? 15.0f : 5.0f) : 10.0f;
            const float f = ffStep(a, sp, 0.5f, sp / 670.0f, frame, 0.02f);
            if (i >= 300)
            {
                lo = fminf(lo, f);
                hi = fmaxf(hi, f);
                sum += f;
                ++n;
            }
        }
        mean = sum / n;
        ripple = (hi - lo) / mean;
    }
}

// 021: feedforward_transition — у центра стика FF слабее, линейно к нулю;
// дальше точки — как без неё.
void test_feedforward_transition_softens_center()
{
    PidExtras on;
    on.ffTransition = 0.5f;
    PidExtras off;
    RateAxis a = ffAxis(on), b = ffAxis(off);
    float at01 = 0, at01off = 0, at07 = 0, at07off = 0;
    for (int i = 0; i <= 200; ++i)
    {
        const float s = i / 200.0f;   // стик 0 -> 1 за 0.2 с
        const float fa = ffStep(a, 670.0f * s, s, s, true, 0.0f);
        const float fb = ffStep(b, 670.0f * s, s, s, true, 0.0f);
        if (i == 20) { at01 = fa; at01off = fb; }
        if (i == 140) { at07 = fa; at07off = fb; }
    }
    // на 0.1 — около 0.1/0.5 = 0.2 (ФНЧ помнит ещё меньшее отклонение)
    TEST_ASSERT_TRUE(at01off > 1000.0f);
    TEST_ASSERT_TRUE(at01 / at01off > 0.1f && at01 / at01off < 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, at07 / at07off);
}

// 022: feedforward_averaging — скорость стика средняя за N кадров: «лесенка»
// кадров 50 Гц без пульсаций, и неровные кадры — тоже; среднее то же.
void test_feedforward_averaging_smooths_frame_steps()
{
    float rOff, mOff, r2, m2, r4, m4, rAlt2, mAlt2, rAltOff, mAltOff;
    PidExtras off;
    ffStairs(off, false, rOff, mOff);
    PidExtras two;
    two.ffAveraging = 2;
    ffStairs(two, false, r2, m2);
    PidExtras four;
    four.ffAveraging = 4;
    ffStairs(four, false, r4, m4);
    ffStairs(two, true, rAlt2, mAlt2);
    ffStairs(off, true, rAltOff, mAltOff);
    char line[200];
    snprintf(line, sizeof(line), "ripple off %.2f, 2pt %.3f, 4pt %.3f, uneven off %.2f, uneven 2pt %.3f; mean %.0f %.0f %.0f",
             rOff, r2, r4, rAltOff, rAlt2, mOff, m2, m4);
    TEST_MESSAGE(line);
    TEST_ASSERT_TRUE_MESSAGE(rOff > 2.0f && rAltOff > 2.0f, line);
    TEST_ASSERT_TRUE_MESSAGE(r2 < 0.05f && r4 < 0.05f && rAlt2 < 0.05f, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(25.0f, 500.0f, mOff, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(25.0f, 500.0f, m2, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(25.0f, 500.0f, m4, line);
}

// 023: feedforward_smooth_factor — сглаживание между кадрами: пульсации
// «лесенки» меньше, среднее то же.
void test_feedforward_smooth_factor()
{
    float rOff, mOff, rS, mS, rStrong, mStrong;
    PidExtras off;
    ffStairs(off, false, rOff, mOff);
    PidExtras s;
    s.ffSmoothFactor = 0.25f;   // BF
    ffStairs(s, false, rS, mS);
    PidExtras strong;
    strong.ffSmoothFactor = 0.65f;
    ffStairs(strong, false, rStrong, mStrong);
    char line[160];
    snprintf(line, sizeof(line), "ripple off %.2f, 25 %.2f, 65 %.2f; mean %.0f %.0f %.0f", rOff, rS, rStrong, mOff, mS, mStrong);
    TEST_MESSAGE(line);
    TEST_ASSERT_TRUE_MESSAGE(rS < rOff * 0.9f && rStrong < rS * 0.6f, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(25.0f, 500.0f, mS, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(25.0f, 500.0f, mStrong, line);
}

// 024: feedforward_jitter_factor — медленное дрожание стика ±2 % (кадры
// 250 Гц) почти не даёт FF; резкий флик — как без него.
void test_feedforward_jitter_factor()
{
    const auto run = [](float jitter, bool flick) {
        PidExtras x;
        x.ffJitterFactor = jitter;
        RateAxis a = ffAxis(x);
        float raw = 0.0f, sum2 = 0.0f, peak = 0.0f;
        for (int i = 0; i < 1000; ++i)
        {
            const bool frame = i % 4 == 0;
            if (frame) raw = flick ? fminf(1.0f, i / 40.0f) : 0.02f * sinf(2.0f * PI_F * 2.0f * i / 1000.0f);
            const float f = ffStep(a, 670.0f * raw, fabsf(raw), raw, frame, 0.004f);
            sum2 += f * f;
            peak = fmaxf(peak, f);
        }
        return flick ? peak : sqrtf(sum2 / 1000.0f);
    };
    const float tremble = run(7.0f, false), trembleOff = run(0.0f, false);
    const float flick = run(7.0f, true), flickOff = run(0.0f, true);
    char line[160];
    snprintf(line, sizeof(line), "tremble rms %.1f vs %.1f; flick peak %.0f vs %.0f", tremble, trembleOff, flick, flickOff);
    TEST_MESSAGE(line);
    TEST_ASSERT_TRUE_MESSAGE(trembleOff > 50.0f && tremble < 0.25f * trembleOff, line);
    TEST_ASSERT_TRUE_MESSAGE(flick > 0.97f * flickOff, line);
}

// 025: feedforward_boost — добавка по ускорению стика: пока стик разгоняется,
// FF больше; на ровном движении — как без неё. Не больше самой скорости.
void test_feedforward_boost()
{
    PidExtras x;
    x.ffBoost = 15.0f;
    PidExtras off;
    RateAxis a = ffAxis(x), b = ffAxis(off);
    float sp = 0.0f, speed = 0.0f, accelRatio = 0, cruiseRatio = 0;
    for (int i = 0; i < 150; ++i)
    {
        if (i < 30) speed += 20.0f;   // разгон 20000 °/с³ 30 мс, дальше ровно
        sp += speed * 0.001f;
        const float fa = ffStep(a, sp, 0.5f, sp / 670.0f, true, 0.0f);
        const float fb = ffStep(b, sp, 0.5f, sp / 670.0f, true, 0.0f);
        if (i == 29) accelRatio = fa / fb;
        if (i == 149) cruiseRatio = fa / fb;
    }
    char line[120];
    snprintf(line, sizeof(line), "boost: accel x%.3f, cruise x%.4f", accelRatio, cruiseRatio);
    TEST_MESSAGE(line);
    TEST_ASSERT_TRUE_MESSAGE(accelRatio > 1.05f && accelRatio < 1.25f, line);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, 1.0f, cruiseRatio, line);

    // ступенька стика: добавка не больше самой скорости — FF не больше чем вдвое
    RateAxis c = ffAxis(x), d = ffAxis(off);
    ffStep(c, 0.0f, 0.0f, 0.0f, true, 0.0f);
    ffStep(d, 0.0f, 0.0f, 0.0f, true, 0.0f);
    const float fc = ffStep(c, 300.0f, 0.5f, 0.5f, true, 0.0f);
    const float fd = ffStep(d, 300.0f, 0.5f, 0.5f, true, 0.0f);
    TEST_ASSERT_TRUE(fc > fd && fc <= 2.0f * fd * 1.0001f);
}

// 021–025 в контроллере: jitter и прочее — только на часть уставки от
// стика; в ANGLE поправка горизонта идёт в FF как была. Кадры — по
// счётчику rc.frame.
void test_feedforward_touches_only_the_stick_part()
{
    const auto ffWhileTilting = [](float jitter) {
        PidExtras x = flatTpa();
        x.ffJitterFactor = jitter;
        x.ffSmoothFactor = 0.25f;
        Bench b;
        b.ctl.configure(fiveWith(x));
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.rc.throttle = 0.4f;
        b.run(0.3f);
        // стик неподвижен, коптер наклоняет — горизонт гонит уставку
        b.sens.gyro[0] = 40.0f;
        float sumFf = 0.0f;
        for (int i = 0; i < 100; ++i)
        {
            if (i % 4 == 0) ++b.rc.frame;
            b.out = b.ctl.update(b.sens, b.rc);
            sumFf += b.ctl.axisTerms(0).ff;
        }
        return sumFf;
    };
    const float plain = ffWhileTilting(0.0f), jitter = ffWhileTilting(7.0f);
    TEST_ASSERT_TRUE(fabsf(plain) > 1e-4f);
    TEST_ASSERT_FLOAT_WITHIN(fabsf(plain) * 1e-3f, plain, jitter);

    // ACRO: стик стоит на месте между кадрами (дрожь пальца ±1 %) — с jitter FF почти нет
    const auto trembleFf = [](float factor) {
        PidExtras x = flatTpa();
        x.ffJitterFactor = factor;
        Bench b;
        b.ctl.configure(fiveWith(x));
        b.rc.mode = CopterMode::ACRO;
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.rc.throttle = 0.4f;
        b.run(0.3f);
        float sum2 = 0.0f;
        for (int i = 0; i < 1000; ++i)
        {
            if (i % 4 == 0)
            {
                ++b.rc.frame;
                b.rc.roll = 0.01f * sinf(2.0f * PI_F * 1.5f * i / 1000.0f);
            }
            b.out = b.ctl.update(b.sens, b.rc);
            sum2 += b.ctl.axisTerms(0).ff * b.ctl.axisTerms(0).ff;
        }
        return sqrtf(sum2 / 1000.0f);
    };
    const float tremble = trembleFf(7.0f), trembleOff = trembleFf(0.0f);
    TEST_ASSERT_TRUE(trembleOff > 0.0f && tremble < 0.25f * trembleOff);
}

// 021–025 в реестре: имена BF, модель — всё выкл, BETAFLIGHT — 25 / 7 / 15.
void test_feedforward_params()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.ffTransition);
    TEST_ASSERT_EQUAL(1, t.pid.ffAveraging);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.ffSmoothFactor);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.ffJitterFactor);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.ffBoost);
    TEST_ASSERT_TRUE(p.parse(static_cast<ParamId>(findParam("feedforward_transition")), 0, "40", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(static_cast<ParamId>(findParam("feedforward_averaging")), 0, "3_POINT", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(static_cast<ParamId>(findParam("feedforward_smooth_factor")), 0, "65", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(static_cast<ParamId>(findParam("feedforward_jitter_factor")), 0, "10", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(static_cast<ParamId>(findParam("feedforward_boost")), 0, "20", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(static_cast<ParamId>(findParam("feedforward_smooth_factor")), 0, "96", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(static_cast<ParamId>(findParam("feedforward_averaging")), 0, "5_POINT", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, t.pid.ffTransition);
    TEST_ASSERT_EQUAL(3, t.pid.ffAveraging);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.65f, t.pid.ffSmoothFactor);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, t.pid.ffJitterFactor);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, t.pid.ffBoost);
    // во втором профиле — свои
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.valueIn(PARAM_FEEDFORWARD_BOOST, 1));

    CopterParams& q = five5Params();
    TEST_ASSERT_TRUE(q.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    t = q.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, t.pid.ffSmoothFactor);
    TEST_ASSERT_EQUAL_FLOAT(7.0f, t.pid.ffJitterFactor);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, t.pid.ffBoost);
    TEST_ASSERT_EQUAL(1, t.pid.ffAveraging);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.ffTransition);
}

// 026: feedforward_max_rate_limit — у края расхода упреждение наружу не
// больше P на оставшийся запас, за краем — ноль; к центру — как есть.
void test_feedforward_max_rate_limit()
{
    const auto ffAt = [](float limit, float from, float to) {
        RateAxis a = makeAxis(0.001f, 0.0f, 0.0f, 0.0001f);
        PidExtras x;
        x.ffMaxRateLimit = limit;
        a.setExtras(x, 0);
        a.setMaxRate(600.0f);
        a.update(from, from, 1.0f, 1.0f, true, false);
        a.update(to, from, 1.0f, 1.0f, true, false);
        return a.lastTerms().ff;
    };
    // без предела: FF = 0.0001 × (10 °/с за 1 мс) × доля ФНЧ 25 Гц
    const float free = ffAt(0.0f, 500.0f, 510.0f);
    TEST_ASSERT_TRUE(free > 0.1f);
    // предел 90 % — 540 °/с: запас 30 °/с, P 0.001 -> не больше 0.03
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.03f, ffAt(0.9f, 500.0f, 510.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ffAt(0.9f, 545.0f, 555.0f));       // за краем
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.03f, ffAt(0.9f, -500.0f, -510.0f));
    // далеко от края и к центру — не трогается
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ffAt(0.0f, 100.0f, 110.0f), ffAt(0.9f, 100.0f, 110.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ffAt(0.0f, 560.0f, 550.0f), ffAt(0.9f, 560.0f, 550.0f));

    // реестр: модель — 0 (перелёта нет и так), BF — 90; расход — из профиля расходов
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.tune().pid.ffMaxRateLimit);
    TEST_ASSERT_TRUE(p.parse(PARAM_FEEDFORWARD_MAX_RATE_LIMIT, 0, "100", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_FEEDFORWARD_MAX_RATE_LIMIT, 0, "151", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, p.tune().pid.ffMaxRateLimit);
    CopterParams& q = five5Params();
    TEST_ASSERT_TRUE(q.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(90.0f, q.defaultValue(PARAM_FEEDFORWARD_MAX_RATE_LIMIT));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.9f, q.tune().pid.ffMaxRateLimit);
}

// 027: yaw_lowpass_hz — ФНЧ выхода рысканья настройкой; не задан — частота
// модели (BF — 100 Гц); 0 — без фильтра; меняется со сменой профиля.
void test_yaw_lowpass_hz()
{
    CopterParams& p = five5Params();
    char err[96];
    const float model = p.modelTune().yawLpfHz;
    TEST_ASSERT_EQUAL_FLOAT(model, p.tune().yawLpfHz);
    TEST_ASSERT_EQUAL_FLOAT(roundf(model), p.defaultValue(PARAM_YAW_LOWPASS_HZ));
    TEST_ASSERT_TRUE(p.parse(PARAM_YAW_LOWPASS_HZ, 1, "0", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_YAW_LOWPASS_HZ, 0, "501", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.tune().yawLpfHz);
    CopterParams& q = five5Params();
    TEST_ASSERT_TRUE(q.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, q.tune().yawLpfHz);

    // выход рысканья через ФНЧ: 10 Гц — первый цикл ступеньки P — 6 %, 0 — весь
    const auto firstStep = [](float hz) {
        CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
        t.yawLpfHz = 100.0f;
        CopterController ctl;
        ctl.configure(t);
        t.yawLpfHz = hz;
        ctl.applyProfile(t);   // на ходу, как смена профиля
        RateAxis a;
        a.configure(t.yaw, 0.0f, ctl.getTune().yawLpfHz, 0.3f, 0.001f);
        a.update(0.0f, 0.0f, 1.0f, 1.0f, true, false);
        a.update(0.0f, -10.0f, 1.0f, 1.0f, true, false);
        return a.lastTerms().sum / a.lastTerms().p;
    };
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 1.0f - expf(-2.0f * 3.14159265f * 10.0f * 0.001f), firstStep(10.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, firstStep(0.0f));
}

// 028: integrated yaw — выход рысканья = интеграл суммы PID с утечкой;
// PID из модели пересчитаны (тот же контур), числа BF — как в BF (I без ×2.5).
void test_integrated_yaw()
{
    PidExtras x;
    x.integratedYaw = true;
    x.integratedYawRelax = 0.0f;
    RateAxis yaw = makeAxis(0.001f, 0.0f, 0.0f, 0.0f);
    yaw.setExtras(x, 2);
    // постоянная ошибка 10 °/с: P 0.01 -> выход растёт на 100 × 0.01 за секунду
    for (int i = 0; i < 100; ++i) yaw.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.1f, yaw.lastTerms().sum);
    for (int i = 0; i < 2000; ++i) yaw.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, yaw.lastTerms().sum);   // предел суммы
    // утечка 200 (16 1/с): выход встаёт на 100/16 × сумма
    x.integratedYawRelax = 200.0f;
    RateAxis leak = makeAxis(0.0001f, 0.0f, 0.0f, 0.0f);
    leak.setExtras(x, 2);
    for (int i = 0; i < 1000; ++i) leak.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.001f * 100.0f / 16.0f, leak.lastTerms().sum);
    // крен и тангаж — без интеграла
    RateAxis roll = makeAxis(0.001f, 0.0f, 0.0f, 0.0f);
    roll.setExtras(x, 0);
    roll.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.01f, roll.lastTerms().sum);

    // реестр
    CopterParams& p = five5Params();
    char err[96];
    const AxisGains model = p.modelTune().yaw;
    TEST_ASSERT_FALSE(p.tune().pid.integratedYaw);
    TEST_ASSERT_TRUE(p.parse(PARAM_USE_INTEGRATED_YAW, 0, "ON", err, sizeof(err)));
    CopterTune t = p.tune();
    TEST_ASSERT_TRUE(t.pid.integratedYaw);
    TEST_ASSERT_EQUAL_FLOAT(200.0f, t.pid.integratedYawRelax);
    const AxisGains conv = integratedYawGains(model, 200.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, (model.i + 16.0f * model.p) / 100.0f, conv.p);
    TEST_ASSERT_EQUAL_FLOAT(conv.p, t.yaw.p);
    TEST_ASSERT_EQUAL_FLOAT(conv.i, t.yaw.i);
    TEST_ASSERT_EQUAL_FLOAT(conv.d, t.yaw.d);
    TEST_ASSERT_EQUAL_FLOAT(conv.ff, t.yaw.ff);
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().roll.p, t.roll.p);   // крен не трогается
    // своё число — как в BF: i_yaw без множителя 2.5
    TEST_ASSERT_TRUE(p.parse(PARAM_I_YAW, 0, "80", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_P_YAW, 0, "45", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 80.0f * betaflight::I_SCALE / 1000.0f, t.yaw.i);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, bfToGain(PidTerm::P, 2, 45.0f), t.yaw.p);
    TEST_ASSERT_EQUAL_FLOAT(conv.d, t.yaw.d);   // незаданные — из модели, пересчитанные
    TEST_ASSERT_TRUE(p.parse(PARAM_INTEGRATED_YAW_RELAX, 0, "100", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_INTEGRATED_YAW_RELAX, 0, "256", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p.tune().pid.integratedYawRelax);
    TEST_ASSERT_EQUAL_FLOAT(integratedYawGains(model, 100.0f).d, p.tune().yaw.d);
    TEST_ASSERT_TRUE(p.parse(PARAM_USE_INTEGRATED_YAW, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, bfToGain(PidTerm::I, 2, 80.0f), p.tune().yaw.i);

    // включили на ходу (смена профиля) — выход без рывка
    RateAxis live = makeAxis(0.001f, 0.0f, 0.0f, 0.0f);
    live.setExtras(PidExtras(), 2);
    live.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    x.integratedYawRelax = 200.0f;
    live.setExtras(x, 2);
    live.update(10.0f, 0.0f, 1.0f, 1.0f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.01f, live.lastTerms().sum);
}

// 029: absolute control — потерянный угол копится и возвращается поправкой
// уставки; пока стик быстро движется, отставание рамы не копится.
void test_absolute_control()
{
    AbsoluteControl ac;
    ac.configure(11.0f, 0.001f);
    // уставка 0, рама 0.1 с крутится 10 °/с — потеряно 1°: поправка −gain × 1
    float corr = 0.0f;
    for (int i = 0; i < 100; ++i) corr = ac.update(0.0f, 10.0f, 10.0f, 90.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, -1.0f, ac.error());
    TEST_ASSERT_FLOAT_WITHIN(0.2f, -10.0f, corr);
    // пределы: ошибка — error_limit, поправка — limit
    for (int i = 0; i < 5000; ++i) corr = ac.update(0.0f, 10.0f, 10.0f, 90.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -20.0f, ac.error());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -90.0f, corr);
    // рама вернулась (уставка стоит, рама на месте) — ошибка та же: угол ещё не вернули
    ac.update(0.0f, 0.0f, 10.0f, 90.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -20.0f, ac.error());

    // быстрый стик: уставка 0 -> 500 °/с за 50 мс, рама отстаёт на 5 мс — не копится
    AbsoluteControl fast;
    fast.configure(11.0f, 0.001f);
    float peak = 0.0f;
    for (int i = 0; i < 50; ++i)
    {
        const float sp = 10.0f * i, gyro = i >= 5 ? 10.0f * (i - 5) : 0.0f;
        fast.update(sp, gyro, 10.0f, 90.0f, 20.0f);
        peak = fmaxf(peak, fabsf(fast.error()));
    }
    TEST_ASSERT_TRUE(peak < 0.05f);   // без полосы было бы ~2°

    // в контроллере: только в воздухе, крен — в ACRO; реестр
    CopterParams& p = five5Params();
    char err[96];
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.absGain);
    TEST_ASSERT_EQUAL_FLOAT(90.0f, t.pid.absLimit);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, t.pid.absErrorLimit);
    TEST_ASSERT_EQUAL_FLOAT(11.0f, t.pid.absCutoffHz);
    TEST_ASSERT_TRUE(p.parse(PARAM_ABS_CONTROL_GAIN, 0, "10", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ABS_CONTROL_LIMIT, 0, "120", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ABS_CONTROL_ERROR_LIMIT, 0, "30", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ABS_CONTROL_CUTOFF, 0, "6", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ABS_CONTROL_GAIN, 0, "21", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(10.0f, t.pid.absGain);
    TEST_ASSERT_EQUAL_FLOAT(120.0f, t.pid.absLimit);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, t.pid.absErrorLimit);
    TEST_ASSERT_EQUAL_FLOAT(6.0f, t.pid.absCutoffHz);

    // в воздухе: рама 0.2 с крутится по крену 10 °/с при стике в центре —
    // в ACRO потеряно 2°, уставка тянет назад на 20 °/с (P втрое больше);
    // в ANGLE угол держит горизонт — поправки нет
    const auto pWith = [](CopterMode mode, float gain) {
        PidExtras x;
        x.absGain = gain;
        Bench b;
        b.ctl.configure(fiveWith(x));
        armInAcro(b, 0.5f);
        b.rc.mode = mode;
        b.run(0.05f);
        b.sens.gyro[0] = 10.0f;
        b.run(0.2f);
        return b.ctl.axisTerms(0).p;
    };
    const float acroOff = pWith(CopterMode::ACRO, 0.0f), acroOn = pWith(CopterMode::ACRO, 10.0f);
    TEST_ASSERT_TRUE(acroOff < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f * fabsf(acroOff), 3.0f * acroOff, acroOn);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, pWith(CopterMode::ANGLE, 0.0f), pWith(CopterMode::ANGLE, 10.0f));
}

// 030: thrust_linear и motor_output_limit — настройкой; предел 80 % —
// команда регулятору не выше холостых + 80 % хода.
void test_thrust_linear_and_motor_output_limit()
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.05f + 0.95f * 0.8f, Mixer::withIdle(1.0f, 0.05f, 0.8f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.05f, Mixer::withIdle(0.0f, 0.05f, 0.8f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, Mixer::withIdle(1.0f, 0.05f));

    CopterParams& p = five5Params();
    char err[96];
    const float model = p.modelTune().thrustLinear;
    TEST_ASSERT_EQUAL_FLOAT(roundf(model * 100.0f), p.defaultValue(PARAM_THRUST_LINEAR));
    TEST_ASSERT_EQUAL_FLOAT(model, p.tune().thrustLinear);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.tune().motorOutputLimit);
    TEST_ASSERT_TRUE(p.parse(PARAM_THRUST_LINEAR, 0, "40", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_MOTOR_OUTPUT_LIMIT, 0, "80", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_MOTOR_OUTPUT_LIMIT, 0, "0", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_THRUST_LINEAR, 0, "151", err, sizeof(err)));
    CopterTune t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, t.thrustLinear);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, t.motorOutputLimit);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, t.idle + (1.0f - t.idle) * 0.8f, t.motorCommand(1.0f));
    CopterParams& q = five5Params();
    TEST_ASSERT_TRUE(q.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, q.defaultValue(PARAM_THRUST_LINEAR));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, q.tune().thrustLinear);

    // в полёте: полный газ и рывок стиком — ни один мотор не выше предела
    Bench b;
    b.ctl.configure(t);
    armInAcro(b, 1.0f);
    b.rc.roll = 1.0f;
    const float top = t.idle + (1.0f - t.idle) * 0.8f;
    float highest = 0.0f;
    for (int i = 0; i < 300; ++i)
    {
        b.run(0.001f);
        for (uint8_t m = 0; m < b.out.count; ++m) highest = fmaxf(highest, b.out.motor[m]);
    }
    TEST_ASSERT_TRUE(highest <= top + 1e-6f);
    TEST_ASSERT_TRUE(highest > top - 0.01f);
}

namespace
{
    float mixYaw(const Frame& f, const MixResult& r)
    {
        float y = 0.0f;
        for (uint8_t i = 0; i < f.count; ++i) y += r.motor[i] * f.mix[i].yaw;
        return y;
    }

    float mixSpan(const Frame& f, const MixResult& r)
    {
        float lo = 1.0f, hi = 0.0f;
        for (uint8_t i = 0; i < f.count; ++i)
        {
            lo = fminf(lo, r.motor[i]);
            hi = fmaxf(hi, r.motor[i]);
        }
        return hi - lo;
    }
}

// 040: mixer_type. Мелкие команды — одинаково во всех типах; на упоре
// LINEAR не урезает рысканье (газ в середину), LEGACY — урезает;
// DYNAMIC — LEGACY у середины газа и LINEAR на полном.
void test_mixer_types_legacy_linear_dynamic()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer legacy, linear, dynamic;
    linear.setType(MixerType::LINEAR);
    dynamic.setType(MixerType::DYNAMIC);
    MixInput small;
    small.throttle = 0.5f;
    small.roll = 0.1f;
    small.yaw = 0.05f;
    const MixResult a = legacy.mix(f, small), b = linear.mix(f, small), c = dynamic.mix(f, small);
    for (uint8_t i = 0; i < 4; ++i)
    {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, a.motor[i], b.motor[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, a.motor[i], c.motor[i]);
    }
    TEST_ASSERT_FALSE(b.saturated);

    MixInput big;
    big.throttle = 0.5f;
    big.roll = 0.3f;
    big.yaw = 0.3f;
    const MixResult la = legacy.mix(f, big), li = linear.mix(f, big);
    TEST_ASSERT_TRUE(la.saturated);
    TEST_ASSERT_TRUE(li.saturated);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, li.throttle);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mixSpan(f, li));
    TEST_ASSERT_TRUE(mixYaw(f, li) > mixYaw(f, la) + 0.05f);

    // DYNAMIC: у середины газа — LEGACY, на полном — LINEAR
    const MixResult dm = dynamic.mix(f, big);
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-5f, la.motor[i], dm.motor[i]);
    big.throttle = 1.0f;
    const MixResult lf = linear.mix(f, big), df = dynamic.mix(f, big);
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-5f, lf.motor[i], df.motor[i]);

    // LINEAR без airmode: газ внизу — команды ослаблены, моторы стоят
    linear.setAirmode(false);
    big.throttle = 0.0f;
    const MixResult off = linear.mix(f, big);
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, off.motor[i]);
}

// 039: EZLANDING — стики в нуле и газ внизу: разница моторов не больше
// ez_landing_limit, airmode коптер не подбрасывает; стик за порогом или
// скорость по GPS — полный ход; настройки — из реестра.
void test_mixer_ez_landing()
{
    const Frame f = buildFrame(FrameType::QUAD_X);
    Mixer m;
    m.setType(MixerType::EZLANDING);
    MixInput in;
    in.throttle = 0.0f;
    in.roll = 0.3f;
    in.stick = 0.0f;
    const MixResult calm = m.mix(f, in);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.15f, mixSpan(f, calm));
    TEST_ASSERT_TRUE(calm.throttle < 0.08f);
    in.stick = 0.125f;   // полпути до порога
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.575f, m.ezLimit(in));
    in.stick = 0.3f;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, mixSpan(f, m.mix(f, in)));
    in.stick = 0.0f;
    in.speedMs = 6.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, mixSpan(f, m.mix(f, in)));
    in.speedMs = -1.0f;
    Mixer plain;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, mixSpan(f, plain.mix(f, in)));

    CopterParams& p = five5Params();
    char err[96];
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_TRUE(s.mixerType == MixerType::LEGACY);
    TEST_ASSERT_TRUE(p.parse(PARAM_MIXER_TYPE, 0, "EZLANDING", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_EZ_LANDING_LIMIT, 0, "76", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_EZ_LANDING_LIMIT, 0, "10", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_EZ_LANDING_SPEED, 0, "30", err, sizeof(err)));
    p.applyTo(s);
    TEST_ASSERT_TRUE(s.mixerType == MixerType::EZLANDING);
    const CopterTune t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, t.ezLanding.threshold);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.10f, t.ezLanding.limit);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, t.ezLanding.speedMs);

    // в контроллере: газ и стики в нуле, раму качнуло — PID тянет назад;
    // с EZLANDING моторы расходятся заметно меньше, чем с LEGACY
    auto widestAfterKick = [&](const CopterSettings& cs) {
        Bench b;
        b.ctl.configure(t, cs);
        armInAcro(b, 0.3f);
        b.rc.throttle = 0.0f;
        b.run(0.2f);
        b.sens.gyro[0] = 200.0f;
        float widest = 0.0f;
        for (int i = 0; i < 50; ++i)
        {
            b.run(0.001f);
            float lo = 1.0f, hi = 0.0f;
            for (uint8_t k = 0; k < b.out.count; ++k)
            {
                lo = fminf(lo, b.out.motor[k]);
                hi = fmaxf(hi, b.out.motor[k]);
            }
            widest = fmaxf(widest, hi - lo);
        }
        return widest;
    };
    CopterSettings legacySet = s;
    legacySet.mixerType = MixerType::LEGACY;
    const float ezWide = widestAfterKick(s), legacyWide = widestAfterKick(legacySet);
    TEST_ASSERT_TRUE(ezWide > 0.0f);
    TEST_ASSERT_TRUE(ezWide < 0.6f * legacyWide);
}

// 041: dynamic idle — настройки BF в tune; регулятор поднимает холостые
// только по настоящим оборотам, не выше предела (до airmode — start_increase).
void test_dynamic_idle_params_and_limits()
{
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, p.tune().dynIdle.minRpm);   // по умолчанию выключен (как BF)
    TEST_ASSERT_FALSE(p.tune().dynIdle.enabled());
    TEST_ASSERT_TRUE(p.parse(PARAM_DYN_IDLE_MIN_RPM, 0, "35", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_DYN_IDLE_MIN_RPM, 0, "201", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_DYN_IDLE_MAX_INCREASE, 0, "120", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_DYN_IDLE_START_INCREASE, 0, "9", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_DYN_IDLE_D_GAIN, 0, "0", err, sizeof(err)));
    const CopterTune t = p.tune();
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3500.0f, t.dynIdle.minRpm);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.120f, t.dynIdle.maxIncrease);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.050f, t.dynIdle.startIncrease);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 50.0f, t.dynIdle.pGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, t.dynIdle.dGain);

    DynamicIdle d;
    const float slow[4] = { 40.0f, 58.0f, 60.0f, 61.0f };   // мотор 0 провалился (минимум — 58,3 Гц)
    const float fast[4] = { 70.0f, 70.0f, 70.0f, 70.0f };
    float out = 0.0f;
    for (int i = 0; i < 2000; ++i) out = d.update(t.dynIdle, slow, 4, true, false, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, t.dynIdle.startIncrease, out);   // до airmode — малый предел
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 40.0f, d.slowestHz());
    for (int i = 0; i < 2000; ++i) out = d.update(t.dynIdle, slow, 4, true, true, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, t.dynIdle.maxIncrease, out);     // в полёте — полный
    for (int i = 0; i < 3000; ++i) out = d.update(t.dynIdle, fast, 4, true, true, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out);                      // обороты выше минимума — добавки нет
    for (int i = 0; i < 100; ++i) d.update(t.dynIdle, slow, 4, true, true, 0.001f);
    TEST_ASSERT_TRUE(d.output() > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d.update(t.dynIdle, slow, 4, false, true, 0.001f));   // нет DShot
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d.output());
}

// 037: launch control — состояния: ARM с режимом в ACRO — ждёт; газ выше
// launch_trigger_throttle_percent — старт; газ вниз на земле — снова ждёт
// (launch_trigger_allow_reset); тумблер выключили — нет.
void test_launch_control_states()
{
    LaunchControl lc;
    lc.arm(true, true);
    TEST_ASSERT_TRUE(lc.state() == LaunchState::ACTIVE);
    lc.update(true, true, 0.19f, false);
    TEST_ASSERT_TRUE(lc.active());
    lc.update(true, true, 0.21f, false);
    TEST_ASSERT_TRUE(lc.state() == LaunchState::TRIGGERED);
    lc.update(true, true, 0.10f, true);   // в воздухе газ убрали — не взводится
    TEST_ASSERT_TRUE(lc.state() == LaunchState::TRIGGERED);
    lc.update(true, true, 0.0f, false);   // сел, газ вниз — снова ждёт
    TEST_ASSERT_TRUE(lc.active());
    lc.update(false, true, 0.0f, false);
    TEST_ASSERT_TRUE(lc.state() == LaunchState::OFF);
    lc.update(true, true, 0.0f, false);   // тумблер включили на земле — ждёт
    TEST_ASSERT_TRUE(lc.active());
    lc.update(true, false, 0.0f, false);  // ушли из ACRO
    TEST_ASSERT_FALSE(lc.active());
    lc.update(true, true, 0.0f, false);
    TEST_ASSERT_TRUE(lc.active());

    LaunchControlSettings noReset;
    noReset.allowReset = false;
    lc.configure(noReset);
    lc.arm(true, false);                  // не ACRO — не ждёт
    TEST_ASSERT_TRUE(lc.state() == LaunchState::OFF);
    lc.arm(true, true);
    lc.update(true, true, 0.5f, false);
    lc.update(true, true, 0.0f, false);
    TEST_ASSERT_TRUE(lc.state() == LaunchState::TRIGGERED);   // без reset — до DISARM
    lc.disarm();
    TEST_ASSERT_TRUE(lc.state() == LaunchState::OFF);
    TEST_ASSERT_EQUAL_STRING("ACTIVE", launchStateName(LaunchState::ACTIVE));
    TEST_ASSERT_EQUAL_STRING("TRIGGERED", launchStateName(LaunchState::TRIGGERED));
}

// 037: уставки — 100 °/с на половине стика (от расходов не зависят);
// PITCHONLY — только тангаж носом вниз; у launch_angle_limit медленнее, за
// ним — назад к пределу.
void test_launch_control_setpoints()
{
    LaunchControl lc;
    float sp[3];
    const float half[3] = { 0.25f, -0.5f, 1.0f };
    lc.setpoints(half, 0.0f, sp);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, sp[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, sp[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.0f, sp[2]);

    LaunchControlSettings po;
    po.mode = LaunchControlMode::PITCHONLY;
    po.angleLimitDeg = 30.0f;
    lc.configure(po);
    lc.setpoints(half, 0.0f, sp);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sp[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sp[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -100.0f, sp[1]);
    const float back[3] = { 0.0f, 0.5f, 0.0f };
    lc.setpoints(back, 0.0f, sp);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sp[1]);                // нос вверх — нет
    lc.setpoints(half, -25.0f, sp);                      // до предела 5° из окна 10°
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -(5.0f + 0.5f * 95.0f), sp[1]);
    lc.setpoints(half, -35.0f, sp);                      // за пределом на 5° — назад
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.0f * LaunchControl::BACK_GAIN, sp[1]);
    TEST_ASSERT_FALSE(lc.integrates(0));
    TEST_ASSERT_TRUE(lc.integrates(1));
    LaunchControlSettings full;
    full.mode = LaunchControlMode::FULL;
    lc.configure(full);
    TEST_ASSERT_TRUE(lc.integrates(0) && lc.integrates(2));
}

// 037: в контроллере — настройки из реестра, режим с тумблера; на земле
// моторы задние выше передних (рама наклоняется вперёд), коптер не
// взлетает и не разоружается сам; рывок газом — старт, обычный полёт.
void test_launch_control_in_controller()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterTune t0 = p.tune();
    TEST_ASSERT_TRUE(t0.launch.mode == LaunchControlMode::NORMAL);
    TEST_ASSERT_TRUE(t0.launch.allowReset);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.20f, t0.launch.triggerThrottle);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t0.launch.angleLimitDeg);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, t0.launch.gainBf);
    TEST_ASSERT_FALSE(p.parse(PARAM_LAUNCH_TRIGGER_THROTTLE_PERCENT, 0, "91", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_LAUNCH_CONTROL_MODE, 0, "PITCHONLY", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_LAUNCH_TRIGGER_THROTTLE_PERCENT, 0, "30", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_LAUNCH_ANGLE_LIMIT, 0, "45", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_LAUNCH_CONTROL_GAIN, 0, "80", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_LAUNCH_TRIGGER_ALLOW_RESET, 0, "OFF", err, sizeof(err)));
    const CopterTune t = p.tune();
    TEST_ASSERT_TRUE(t.launch.mode == LaunchControlMode::PITCHONLY);
    TEST_ASSERT_FALSE(t.launch.allowReset);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.30f, t.launch.triggerThrottle);
    TEST_ASSERT_EQUAL_FLOAT(45.0f, t.launch.angleLimitDeg);
    TEST_ASSERT_EQUAL_FLOAT(80.0f, t.launch.gainBf);
    TEST_ASSERT_TRUE(findBox(BOX_LAUNCH_CONTROL)->works);

    Bench b;
    b.ctl.configure(t);
    b.rc.mode = CopterMode::ACRO;
    b.rc.launchControl = true;
    TEST_ASSERT_TRUE(b.armAfterBoot());
    TEST_ASSERT_TRUE(b.ctl.getStatus().launch == LaunchState::ACTIVE);
    const Frame& f = t.frame;
    auto frontRear = [&](float& front, float& rear) {
        front = rear = 0.0f;
        for (uint8_t i = 0; i < b.out.count; ++i) (f.mix[i].pitch > 0.0f ? front : rear) += b.out.motor[i] * 0.5f;
    };
    b.rc.pitch = 0.5f;   // нос вверх в PITCHONLY не работает
    b.run(0.3f);
    float front = 0, rear = 0;
    frontRear(front, rear);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, front, rear);
    b.rc.pitch = -0.5f;  // от себя: рама не наклоняется (стенд) — I растёт, задние выше
    b.run(0.3f);
    frontRear(front, rear);
    TEST_ASSERT_TRUE(rear > front + 0.05f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b.ctl.axisTerms(0).i);
    b.rc.pitch = 0.0f;
    b.run(8.0f);         // дольше auto_disarm_delay — ждёт, не разоружился
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.ctl.getStatus().airborne);
    TEST_ASSERT_TRUE(b.ctl.getStatus().launch == LaunchState::ACTIVE);
    b.rc.throttle = 0.6f;
    b.run(0.5f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().launch == LaunchState::TRIGGERED);
    TEST_ASSERT_TRUE(b.ctl.getStatus().airborne);

    // OSD: LAUNCH, пока ждёт
    OsdData d;
    d.armed = true;
    d.launchControl = true;
    TEST_ASSERT_EQUAL_STRING("LAUNCH", OsdScreen::warningText(d));

    // не ACRO — режима нет
    Bench a;
    a.ctl.configure(t);
    a.rc.mode = CopterMode::ANGLE;
    a.rc.launchControl = true;
    TEST_ASSERT_TRUE(a.armAfterBoot());
    TEST_ASSERT_TRUE(a.ctl.getStatus().launch == LaunchState::OFF);
    p.resetAll();
}

void test_cli_set_get_diff_save_and_paste()
{
    RamFlash flash;
    KeyValueStore kv(flash);
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    cli.setStore(&kv);
    cli.setVersion("OpenPlane copter / test");

    TEST_ASSERT_TRUE(cli.enter());
    TEST_ASSERT_TRUE(has(port.take(), "help"));
    for (const char c : std::string("set p_roll = 50\r\n")) cli.feed(c);
    std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "set p_roll = 50"), out.c_str());   // эхо
    TEST_ASSERT_TRUE_MESSAGE(has(out, "p_roll = 50\r\n# "), out.c_str());
    TEST_ASSERT_TRUE(cli.hasUnsaved());
    // до save контроллер работает на старом
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().roll.p, b.ctl.getTune().roll.p);

    cli.execute("get roll");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "p_roll = 50\r\nДопустимо: 0 - 250, BF\r\nПо умолчанию: "), out.c_str());
    TEST_ASSERT_TRUE(has(out, "(из модели коптера)"));
    TEST_ASSERT_TRUE(has(out, "roll_srate = 72"));
    TEST_ASSERT_TRUE(has(out, "# P крена [PID-профиль]"));
    TEST_ASSERT_FALSE(has(out, "pitch"));

    cli.execute("set p_roll = 300");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: p_roll: допустимо 0 - 250###"));
    cli.execute("set nonsense = 1");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: нет настройки nonsense###"));
    cli.execute("set p_roll 5");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: set имя = значение###"));
    cli.execute("frobnicate");
    TEST_ASSERT_TRUE(has(port.take(), "нет команды frobnicate"));

    cli.execute("diff");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# diff\r\n\r\n# version\r\n# OpenPlane copter / test"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "\r\nprofile 0\r\n\r\n# profile 0\r\nset p_roll = 50\r\n"));
    TEST_ASSERT_TRUE(has(out, "rateprofile 0"));
    // P65: пустой раздел — «без изменений», а не голый заголовок
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# rateprofile 0\r\n# без изменений (всё по умолчанию"), out.c_str());
    TEST_ASSERT_FALSE(has(out, "# profile 0\r\n# без изменений"));
    TEST_ASSERT_FALSE(has(out, "i_roll"));
    TEST_ASSERT_FALSE(has(out, "profile 1"));
    cli.execute("dump all");
    out = port.take();
    TEST_ASSERT_TRUE(has(out, "set tune_source = MODEL"));
    TEST_ASSERT_TRUE(has(out, "# profile 3\r\n"));
    TEST_ASSERT_TRUE(has(out, "set i_roll = "));
    TEST_ASSERT_TRUE(has(out, "# выбранные профили\r\nprofile 0\r\nrateprofile 0"));

    // вставка diff из Betaflight: комментарии, batch, профили, чужие команды
    const char* bfDiff[] = {
        "# diff all",
        "# version",
        "# Betaflight / STM32F7X2 (S7X2) 4.5.1",
        "batch start",
        "feature -AIRMODE",
        "set tune_source = BETAFLIGHT",
        "profile 1",
        "# profile 1",
        "set profile_name = wind",
        "set d_pitch = 38",
        "set d_max_pitch = 50",
        "set no_such_bf_setting = 1",
        "rateprofile 1",
        "set roll_srate = 80",
        "batch end",
    };
    for (const char* line : bfDiff) cli.execute(line);
    out = port.take();
    TEST_ASSERT_TRUE(has(out, "# пропущено: feature — у нас это заголовок платы"));   // 163: железо BF в diff
    TEST_ASSERT_TRUE(has(out, "###ОШИБКА: нет настройки no_such_bf_setting###"));
    TEST_ASSERT_FALSE(has(out, "d_max_pitch###"));
    cli.execute("profile");
    TEST_ASSERT_TRUE(has(port.take(), "profile 1 # wind"));
    TEST_ASSERT_EQUAL_UINT8(1, p.pidProfile());
    TEST_ASSERT_EQUAL_FLOAT(38.0f, p.value(PARAM_D_PITCH));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_D_MAX_PITCH));
    TEST_ASSERT_EQUAL_FLOAT(80.0f, p.value(PARAM_ROLL_SRATE));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.valueIn(PARAM_P_ROLL, 0));
    // профиль переключился сразу (на дефолты BF профиля 1), set — заработает после save
    TEST_ASSERT_EQUAL_FLOAT(670.0f, b.ctl.getTune().rates[0].maxDps);

    cli.execute("status");
    TEST_ASSERT_EQUAL_INT(1, port.statusCalls);
    cli.execute("version");
    TEST_ASSERT_TRUE(has(port.take(), "# OpenPlane copter / test"));

    // save: во флеш, настройка пересчитана, CLI закрыт
    cli.execute("save");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "Сохранено"), out.c_str());
    TEST_ASSERT_FALSE(cli.active());
    TEST_ASSERT_EQUAL(static_cast<int>(TpaMode::D), static_cast<int>(b.ctl.getTune().pid.tpaMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, bfToGain(PidTerm::D, 1, 38.0f), b.ctl.getTune().pitch.d);
    TEST_ASSERT_TRUE(kv.contains(CopterParams::STORE_SPACE, CopterParams::STORE_KEY));

    // exit без save — отмена
    TEST_ASSERT_TRUE(cli.enter());
    cli.execute("set i_roll = 99");
    cli.execute("profile 0");
    cli.execute("exit");
    TEST_ASSERT_TRUE(has(port.take(), "Несохранённые изменения отменены."));
    TEST_ASSERT_EQUAL_UINT8(1, p.pidProfile());
    TEST_ASSERT_FALSE(p.isSet(PARAM_I_ROLL, 1));
    TEST_ASSERT_EQUAL_FLOAT(800.0f, b.ctl.getTune().rates[0].maxDps);

    // defaults nosave — в ОЗУ; defaults — и во флеш
    TEST_ASSERT_TRUE(cli.enter());
    cli.execute("defaults nosave");
    TEST_ASSERT_TRUE(cli.active());
    TEST_ASSERT_EQUAL(static_cast<int>(TuneSource::MODEL), static_cast<int>(p.source()));
    cli.execute("defaults");
    TEST_ASSERT_FALSE(cli.active());
    TEST_ASSERT_FALSE(kv.contains(CopterParams::STORE_SPACE, CopterParams::STORE_KEY));
    TEST_ASSERT_EQUAL_FLOAT(p.modelTune().roll.p, b.ctl.getTune().roll.p);

    // профиль за границей, длинная строка, заармленному — нельзя
    TEST_ASSERT_TRUE(cli.enter());
    cli.execute("profile 4");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: profile 0-3###"));
    for (int i = 0; i < 200; ++i) cli.feed('x');
    cli.feed('\n');
    TEST_ASSERT_TRUE(has(port.take(), "строка длиннее"));
    cli.feed('s');
    cli.feed('x');
    cli.feed('\b');
    cli.feed('e');
    cli.feed('t');
    cli.feed('\r');
    TEST_ASSERT_TRUE(has(port.take(), "tune_source = MODEL"));   // «set» после забоя
    // Studio раз в секунду шлёт "\x02live\n" — посреди набранной пилотом строки: молча мимо
    for (const char c : std::string("se\x02live\nt\r")) cli.feed(c);
    {
        const std::string out = port.take();
        TEST_ASSERT_FALSE(has(out, "live"));
        TEST_ASSERT_TRUE(has(out, "tune_source = MODEL"));
    }
    cli.execute("exit");
    TEST_ASSERT_TRUE(b.armAfterBoot());
    TEST_ASSERT_FALSE(cli.enter());
    TEST_ASSERT_TRUE(has(port.take(), "только без ARM"));
}

// ---- пульт: map, rxrange, aux (copter/RcSetup.h) ----

void test_rc_map_and_rxrange()
{
    RcConfig c;
    char err[96] = {}, m[9];
    c.formatMap(m, sizeof(m));
    TEST_ASSERT_EQUAL_STRING("AETR1234", m);
    TEST_ASSERT_TRUE(c.mapIsDefault());
    // по умолчанию: крен CH1, тангаж CH2, рысканье CH4, газ CH3, AUX1 — CH5
    TEST_ASSERT_EQUAL_UINT8(0, c.channelFor(0));
    TEST_ASSERT_EQUAL_UINT8(3, c.channelFor(2));
    TEST_ASSERT_EQUAL_UINT8(2, c.channelFor(3));
    TEST_ASSERT_EQUAL_UINT8(4, c.auxChannel(0));
    TEST_ASSERT_EQUAL_UINT8(8, c.auxChannel(4));   // после восьмого — по порядку

    TEST_ASSERT_TRUE(c.setMap("taer", err, sizeof(err)));   // 4 буквы, регистр не важен
    c.formatMap(m, sizeof(m));
    TEST_ASSERT_EQUAL_STRING("TAER1234", m);
    TEST_ASSERT_EQUAL_UINT8(0, c.channelFor(3));   // газ — CH1
    TEST_ASSERT_EQUAL_UINT8(1, c.channelFor(0));   // крен — CH2
    TEST_ASSERT_TRUE(c.setMap("AETR4321", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(7, c.auxChannel(0));
    TEST_ASSERT_FALSE(c.setMap("AATR1234", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("буква A дважды", err);
    TEST_ASSERT_FALSE(c.setMap("AETX1234", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.setMap("AET", err, sizeof(err)));
    c.formatMap(m, sizeof(m));
    TEST_ASSERT_EQUAL_STRING("AETR4321", m);   // ошибка не портит

    TEST_ASSERT_TRUE(c.setRange(3, 1020, 1980, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT16(1020, c.rangeLow(3));
    TEST_ASSERT_FALSE(c.rangeIsDefault(3));
    TEST_ASSERT_FALSE(c.setRange(4, 1000, 2000, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.setRange(0, 2000, 1000, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.setRange(0, 700, 2000, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.isDefault());
    c.reset();
    TEST_ASSERT_TRUE(c.isDefault());
}

namespace
{
    // Каналы приёмника: стики в центре, газ внизу, AUX — 1000.
    struct RxBench
    {
        uint16_t ch[10] = { 1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000 };
        RcConfig cfg;
        RxInput in;
        CopterRc read(bool link = true)
        {
            in.configure(cfg, 885, 2115);
            return in.read(ch, 10, link);
        }
    };

    void useDefaultSwitches(RcConfig& c)
    {
        AuxRange fb[RcConfig::AUX_SLOTS];
        // как CopterConfig::defaultAux: ARM — CH5 1700..2100, CH7: ANGLE / ALTHOLD / ACRO
        fb[0] = { BOX_ARM, 0, 1700, 2100, 0, 0 };
        fb[1] = { BOX_ANGLE, 2, 900, 1300, 0, 0 };
        fb[2] = { BOX_ALTHOLD, 2, 1300, 1700, 0, 0 };
        c.setFallback(fb, 3);
    }
}

void test_rx_input_modes_like_betaflight()
{
    RxBench b;
    useDefaultSwitches(b.cfg);
    char err[96];

    // пустая таблица — тумблеры прошивки
    CopterRc rc = b.read();
    TEST_ASSERT_TRUE(rc.linkOk);
    TEST_ASSERT_FALSE(rc.armSwitch);
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));
    TEST_ASSERT_TRUE(rc.armAssigned);
    b.ch[4] = 2000;
    b.ch[6] = 1500;
    rc = b.read();
    TEST_ASSERT_TRUE(rc.armSwitch);
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ALT_HOLD), static_cast<int>(rc.mode));
    b.ch[6] = 2000;
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ACRO), static_cast<int>(b.read().mode));
    b.ch[6] = 2150;   // выше 2100 — как 2099 (BF прижимает)
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ACRO), static_cast<int>(b.read().mode));

    // своя строка заменяет всю таблицу: ARM на CH6, ANGLE на CH7 посередине
    TEST_ASSERT_TRUE(b.cfg.parseAux("0 0 1 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(b.cfg.parseAux("1 1 2 1300 1700", err, sizeof(err)));
    b.ch[4] = 2000;
    b.ch[5] = 1000;
    b.ch[6] = 1000;
    rc = b.read();
    TEST_ASSERT_FALSE(rc.armSwitch);   // CH5 больше не ARM
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ACRO), static_cast<int>(rc.mode));
    b.ch[5] = 1900;
    b.ch[6] = 1500;
    rc = b.read();
    TEST_ASSERT_TRUE(rc.armSwitch);
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));
    TEST_ASSERT_TRUE(b.in.isActive(BOX_ANGLE));

    // приоритет: ALTHOLD > ANGLE > HORIZON; HORIZON — когда ANGLE нет
    TEST_ASSERT_TRUE(b.cfg.parseAux("2 2 2 900 2100", err, sizeof(err)));
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(b.read().mode));
    b.ch[6] = 1900;
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::HORIZON), static_cast<int>(b.read().mode));
    TEST_ASSERT_TRUE(b.cfg.parseAux("3 3 3 1700 2100", err, sizeof(err)));
    b.ch[7] = 2000;
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ALT_HOLD), static_cast<int>(b.read().mode));

    // шаг 25 мкс вниз, как в BF; границы
    TEST_ASSERT_TRUE(b.cfg.parseAux("4 28 4 1310 1999", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT16(1300, b.cfg.aux(4).startUs);
    TEST_ASSERT_EQUAL_UINT16(1975, b.cfg.aux(4).endUs);
    TEST_ASSERT_FALSE(b.cfg.parseAux("20 0 0 1700 2100", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 64 0 1700 2100", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 0 6 1700 2100", err, sizeof(err)));   // AUX7 — у приёмника 10 каналов
    TEST_ASSERT_EQUAL_STRING("канал 0-5 (AUX1-AUX6, у приёмника 10 каналов)", err);
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 0 0 800 2100", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 0 0 1700", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 0 0 1700 2100 2", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("0 0 0 1700 2100 0 0 9", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.cfg.parseAux("x", err, sizeof(err)));

    // AIR MODE, FAILSAFE, PREARM
    b.ch[8] = 1500;
    rc = b.read();
    TEST_ASSERT_TRUE(rc.airmode);
    TEST_ASSERT_FALSE(rc.failsafeSwitch);
    TEST_ASSERT_TRUE(b.cfg.parseAux("5 27 5 1700 2100", err, sizeof(err)));
    b.ch[9] = 2000;
    TEST_ASSERT_TRUE(b.read().failsafeSwitch);
    TEST_ASSERT_TRUE(b.read().prearm);   // PREARM нет в таблице
    TEST_ASSERT_TRUE(b.cfg.parseAux("6 36 5 900 1300", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.read().prearm);
    b.ch[9] = 1000;
    TEST_ASSERT_TRUE(b.read().prearm);

    // ARM нет в таблице
    TEST_ASSERT_TRUE(b.cfg.parseAux("0 0 0 900 900", err, sizeof(err)));
    TEST_ASSERT_FALSE(b.read().armAssigned);

    // импульс вне rx_min_usec..rx_max_usec: стик — связь потеряна, AUX — прежнее
    b.ch[7] = 1000;
    b.ch[6] = 1500;
    TEST_ASSERT_TRUE(b.read().linkOk);
    b.ch[6] = 600;
    rc = b.read();
    TEST_ASSERT_TRUE(rc.linkOk);
    TEST_ASSERT_EQUAL_UINT16(1500, b.in.auxUs(2));
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));
    b.ch[0] = 2200;
    TEST_ASSERT_FALSE(b.read().linkOk);
    b.ch[0] = 1500;
    TEST_ASSERT_FALSE(b.read(false).linkOk);
}

void test_rx_input_logic_linked_map_and_rxrange()
{
    // И: нужны обе строки; ИЛИ: хватит любой
    AuxRange t[RcConfig::AUX_SLOTS];
    t[0] = { BOX_ANGLE, 0, 1700, 2100, 1, 0 };
    t[1] = { BOX_ANGLE, 1, 1700, 2100, 1, 0 };
    t[2] = { BOX_HORIZON, 0, 1700, 2100, 0, 0 };
    t[3] = { BOX_HORIZON, 1, 1700, 2100, 0, 0 };
    t[4] = { BOX_AIRMODE, 0, 900, 900, 0, BOX_ANGLE };   // связан с ANGLE
    t[4].endUs = 2100;
    uint16_t aux[6] = { 2000, 1000, 1000, 1000, 1000, 1000 };
    uint64_t m = RxInput::evaluate(t, aux, 6);
    TEST_ASSERT_FALSE((m >> BOX_ANGLE) & 1u);
    TEST_ASSERT_TRUE((m >> BOX_HORIZON) & 1u);
    TEST_ASSERT_FALSE((m >> BOX_AIRMODE) & 1u);
    aux[1] = 2000;
    m = RxInput::evaluate(t, aux, 6);
    TEST_ASSERT_TRUE((m >> BOX_ANGLE) & 1u);
    TEST_ASSERT_TRUE((m >> BOX_AIRMODE) & 1u);

    // map TAER: газ с CH1, крен с CH2; rxrange растягивает концы
    RxBench b;
    char err[96];
    TEST_ASSERT_TRUE(b.cfg.setMap("TAER1234", err, sizeof(err)));
    b.ch[0] = 2000;   // газ вверх
    b.ch[1] = 2000;   // крен вправо
    b.ch[2] = 1500;
    CopterRc rc = b.read();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rc.throttle);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rc.roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rc.pitch);
    TEST_ASSERT_EQUAL_UINT8(0, b.in.throttleChannel());
    TEST_ASSERT_TRUE(b.cfg.setRange(3, 1100, 1900, err, sizeof(err)));   // газ 1100..1900
    b.ch[0] = 1500;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, b.read().throttle);
    b.ch[0] = 1900;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, b.read().throttle);
    b.ch[0] = 1100;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b.read().throttle);
    b.ch[1] = 1000;   // тангаж в BF-порядке — функция E, у TAER это CH3
    b.ch[2] = 2000;
    rc = b.read();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, rc.pitch);   // от себя — нос вниз
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, rc.roll);
}

void test_rc_tables_survive_flash()
{
    RamFlash flash;
    {
        KeyValueStore kv(flash);
        CopterParams& p = five5Params();
        char err[96];
        TEST_ASSERT_TRUE(p.rc().setMap("TAER1234", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.rc().setRange(1, 990, 2010, err, sizeof(err)));
        TEST_ASSERT_TRUE(p.rc().parseAux("0 0 1 1700 2100 0 0", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.rc().parseAux("7 36 3 1300 1700 1 1", err, sizeof(err)));
        TEST_ASSERT_TRUE(p.save(kv));
        TEST_ASSERT_TRUE(kv.commit());
        TEST_ASSERT_TRUE(kv.contains(CopterParams::STORE_SPACE, CopterParams::RC_KEY));
        TEST_ASSERT_FALSE(kv.contains(CopterParams::STORE_SPACE, CopterParams::STORE_KEY));   // set не трогали
    }
    {
        KeyValueStore kv(flash);
        CopterParams p;
        p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        TEST_ASSERT_TRUE(p.load(kv));
        char m[9];
        p.rc().formatMap(m, sizeof(m));
        TEST_ASSERT_EQUAL_STRING("TAER1234", m);
        TEST_ASSERT_EQUAL_UINT16(990, p.rc().rangeLow(1));
        TEST_ASSERT_EQUAL_UINT16(2010, p.rc().rangeHigh(1));
        TEST_ASSERT_EQUAL_UINT8(1, p.rc().aux(0).channel);
        const AuxRange& a = p.rc().aux(7);
        TEST_ASSERT_EQUAL_UINT8(BOX_PREARM, a.mode);
        TEST_ASSERT_EQUAL_UINT16(1300, a.startUs);
        TEST_ASSERT_EQUAL_UINT16(1700, a.endUs);
        TEST_ASSERT_EQUAL_UINT8(1, a.logic);
        TEST_ASSERT_EQUAL_UINT8(1, a.linked);
        // всё по умолчанию — ключа нет
        p.resetAll();
        TEST_ASSERT_TRUE(p.save(kv));
        TEST_ASSERT_FALSE(kv.contains(CopterParams::STORE_SPACE, CopterParams::RC_KEY));
    }
    // порченые данные — по умолчанию
    RcConfig c;
    uint8_t bad[1 + 8 + 16 + 1] = { RcConfig::STORE_VERSION, 0, 0, 3, 2, 4, 5, 6, 7 };   // CH1 дважды
    TEST_ASSERT_FALSE(c.deserialize(bad, sizeof(bad)));
    TEST_ASSERT_TRUE(c.isDefault());
    TEST_ASSERT_FALSE(c.deserialize(nullptr, 0));
}

// ---- описание коптера — тоже настройки ----

void test_copter_description_is_params()
{
    CopterParams& p = five5Params();
    char err[96], out[48];
    const CopterTune five = p.modelTune();
    TEST_ASSERT_EQUAL_STRING("freestyle5", p.buildSpec().id);
    TEST_ASSERT_EQUAL_FLOAT(680.0f, p.value(PARAM_COPTER_MASS_G));
    TEST_ASSERT_EQUAL_FLOAT(5.1f, p.value(PARAM_PROP_DIAMETER_IN));
    p.format(PARAM_PROP_DIAMETER_IN, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("5.1", out);   // не 5.100
    p.format(PARAM_MOTOR_STATOR_MM, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("22", out);
    TEST_ASSERT_EQUAL_STRING("copter", paramGroupName(paramInfo(PARAM_COPTER_BUILD).group));

    // другая сборка: умолчания описания — из неё, заданное руками остаётся
    TEST_ASSERT_TRUE(p.parse(PARAM_BATTERY_MAH, 0, "1500", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_COPTER_BUILD, 0, "race5", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(560.0f, p.value(PARAM_COPTER_MASS_G));
    TEST_ASSERT_EQUAL_FLOAT(1500.0f, p.value(PARAM_BATTERY_MAH));
    BuildSpec b = p.buildSpec();
    TEST_ASSERT_EQUAL_STRING("race5", b.id);
    TEST_ASSERT_EQUAL(static_cast<int>(FrameType::QUAD_X_STRETCHED), static_cast<int>(b.frame));
    TEST_ASSERT_EQUAL_UINT16(1500, b.battery.capacityMah);
    // модель — только по updateModel (save)
    TEST_ASSERT_EQUAL_FLOAT(five.massKg, p.modelTune().massKg);
    TEST_ASSERT_TRUE(p.updateModel());
    TEST_ASSERT_FALSE(p.updateModel());   // уже
    TEST_ASSERT_EQUAL(static_cast<int>(FrameType::QUAD_X_STRETCHED), static_cast<int>(p.modelTune().frame.type));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.560f, p.modelTune().massKg);

    // масса тяжелее — висение выше; другой винт — его масса заново по размеру
    TEST_ASSERT_TRUE(p.parse(PARAM_COPTER_MASS_G, 0, "900", err, sizeof(err)));
    const float hoverBefore = p.modelTune().hoverThrust;
    TEST_ASSERT_TRUE(p.updateModel());
    TEST_ASSERT_TRUE(p.modelTune().hoverThrust > hoverBefore);
    TEST_ASSERT_TRUE(p.buildSpec().prop.massG > 0.0f);
    TEST_ASSERT_TRUE(p.parse(PARAM_PROP_DIAMETER_IN, 0, "5.5", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.buildSpec().prop.massG);
    TEST_ASSERT_FALSE(p.parse(PARAM_COPTER_BUILD, 0, "dji", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_BATTERY_CELLS, 0, "15", err, sizeof(err)));

    // поправки прошивки (CopterConfig.h) — и к другой сборке
    CopterParams q;
    BuildSpec mine = *findBuild("freestyle5");
    mine.massG = 742;
    q.begin(mine, 1000.0f, EscProtocol::ONESHOT125, [](BuildSpec& s) { s.massG = 742; });
    TEST_ASSERT_EQUAL_FLOAT(742.0f, q.value(PARAM_COPTER_MASS_G));
    char g[64];
    TEST_ASSERT_TRUE(q.parse(PARAM_COPTER_BUILD, 0, "longrange7", g, sizeof(g)));
    TEST_ASSERT_EQUAL_FLOAT(742.0f, q.value(PARAM_COPTER_MASS_G));
    TEST_ASSERT_EQUAL_FLOAT(7.0f, q.value(PARAM_PROP_DIAMETER_IN));

    // описание из флеша — модель при загрузке
    RamFlash flash;
    KeyValueStore kv(flash);
    TEST_ASSERT_TRUE(q.save(kv));
    CopterParams r;
    r.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
    TEST_ASSERT_TRUE(r.load(kv));
    TEST_ASSERT_EQUAL_STRING("longrange7", r.buildSpec().id);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 7.0f, r.modelTune().prop.prop.diameterIn);

    // протокол приёмника: умолчание — от прошивки
    p.setTableDefault(PARAM_SERIALRX_PROVIDER, 2);
    p.format(PARAM_SERIALRX_PROVIDER, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("CRSF", out);
    p.setTableDefault(PARAM_SERIALRX_PROVIDER, 0);
    TEST_ASSERT_EQUAL_FLOAT(885.0f, p.value(PARAM_RX_MIN_USEC));
}

// P63: `serial` как в BF — что на каком UART; роли — настройки serial_*_uart.
// Плата как SpeedyBee F405 V4: UART1…6, у UART5 только RX; приёмник UART2,
// MSP UART4, телеметрия ESC UART5.
// 119 · iBUS: опрос «есть кто?» → эхо, тип → тип и размер, значение — в единицах FlySky.
void test_ibus_telemetry_answers_poll()
{
    RxTelemetryData d;
    d.volts = 16.42f;
    d.amps = 12.5f;
    d.cellVolts = 4.105f;
    d.armed = true;
    d.flight = TlmFlight::ALT_HOLD;
    d.gps = true;
    d.latitude = 55.7558;
    d.longitude = -37.6173;
    IbusTelemetry t;
    uint8_t out[IbusTelemetry::MAX_FRAME];
    const auto poll = [&](uint8_t cmd, uint8_t addr) -> uint8_t {
        uint8_t f[4] = { 4, static_cast<uint8_t>(cmd | addr), 0, 0 };
        const uint16_t sum = ibus::checksum(f, 2);
        f[2] = static_cast<uint8_t>(sum);
        f[3] = static_cast<uint8_t>(sum >> 8);
        uint8_t n = 0;
        for (uint8_t b : f) n = t.feed(b, d, out);
        return n;
    };
    // мусор на линии перед кадром не мешает (окно сдвигается)
    TEST_ASSERT_EQUAL_UINT8(0, t.feed(0x55, d, out));
    TEST_ASSERT_EQUAL_UINT8(0, poll(ibus::CMD_TYPE, 1));   // до «есть кто?» адресов у нас нет
    TEST_ASSERT_EQUAL_UINT8(4, poll(ibus::CMD_DISCOVER, 1));
    TEST_ASSERT_EQUAL_UINT8(0x81, out[1]);
    TEST_ASSERT_EQUAL_UINT16(ibus::checksum(out, 2), out[2] | out[3] << 8);
    TEST_ASSERT_EQUAL_UINT8(1, t.baseAddress());
    TEST_ASSERT_EQUAL_UINT8(ibus::SENSOR_COUNT, t.sensorCount());

    TEST_ASSERT_EQUAL_UINT8(6, poll(ibus::CMD_TYPE, 1));
    TEST_ASSERT_EQUAL_UINT8(ibus::EXTERNAL_VOLTAGE, out[2]);
    TEST_ASSERT_EQUAL_UINT8(2, out[3]);
    TEST_ASSERT_EQUAL_UINT8(6, poll(ibus::CMD_VALUE, 1));
    TEST_ASSERT_EQUAL_UINT16(1642, out[2] | out[3] << 8);
    TEST_ASSERT_EQUAL_UINT16(ibus::checksum(out, 4), out[4] | out[5] << 8);
    poll(ibus::CMD_VALUE, 3);   // ток, 0,01 А
    TEST_ASSERT_EQUAL_UINT16(1250, out[2] | out[3] << 8);
    poll(ibus::CMD_VALUE, 6);   // режим: удержание высоты = 2
    TEST_ASSERT_EQUAL_UINT16(2, out[2] | out[3] << 8);
    // широта — 4 байта, 1e-7°; долгота с минусом
    TEST_ASSERT_EQUAL_UINT8(6, poll(ibus::CMD_TYPE, 11));
    TEST_ASSERT_EQUAL_UINT8(ibus::GPS_LAT, out[2]);
    TEST_ASSERT_EQUAL_UINT8(4, out[3]);
    TEST_ASSERT_EQUAL_UINT8(8, poll(ibus::CMD_VALUE, 11));
    TEST_ASSERT_EQUAL_INT32(557558000, static_cast<int32_t>(out[2] | out[3] << 8 | out[4] << 16 | static_cast<uint32_t>(out[5]) << 24));
    poll(ibus::CMD_VALUE, 12);
    TEST_ASSERT_EQUAL_INT32(-376173000, static_cast<int32_t>(out[2] | out[3] << 8 | out[4] << 16 | static_cast<uint32_t>(out[5]) << 24));
    // чужой адрес и битая сумма — молчим
    TEST_ASSERT_EQUAL_UINT8(0, poll(ibus::CMD_VALUE, 0));
    const uint8_t bad[4] = { 4, 0xA1, 0x00, 0x00 };
    uint8_t n = 0;
    for (uint8_t b : bad) n = t.feed(b, d, out);
    TEST_ASSERT_EQUAL_UINT8(0, n);

    // первый опрошенный адрес 5 (до нас на шине датчик напряжения): адресов до 15 — 11
    IbusTelemetry late;
    uint8_t f[4] = { 4, 0x85, 0, 0 };
    const uint16_t sum = ibus::checksum(f, 2);
    f[2] = static_cast<uint8_t>(sum);
    f[3] = static_cast<uint8_t>(sum >> 8);
    for (uint8_t b : f) late.feed(b, d, out);
    TEST_ASSERT_EQUAL_UINT8(5, late.baseAddress());
    TEST_ASSERT_EQUAL_UINT8(11, late.sensorCount());
}

// 117 · Ответ FPort: [0x08][0x81][0x10][id][значение][CRC], без 0x7E по краям,
// 0x7E/0x7D внутри — парой; сумма от длины до CRC — 0xFF; датчики по кругу.
void test_fport_telemetry_reply_frame()
{
    uint8_t out[SmartPortTelemetry::FPORT_MAX_FRAME];
    uint8_t n = SmartPortTelemetry::fportFrame(sport::VFAS, 1680, out);
    TEST_ASSERT_EQUAL_UINT8(10, n);
    TEST_ASSERT_EQUAL_UINT8(0x08, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x81, out[1]);
    TEST_ASSERT_EQUAL_UINT8(0x10, out[2]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(sport::VFAS), out[3]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(sport::VFAS >> 8), out[4]);
    TEST_ASSERT_EQUAL_UINT8(1680 & 0xFF, out[5]);
    TEST_ASSERT_EQUAL_UINT8(1680 >> 8, out[6]);
    TEST_ASSERT_EQUAL_UINT8(0, sport::crc(out, 10));   // сумма вместе с CRC — 0xFF
    for (uint8_t i = 0; i < n; ++i) TEST_ASSERT_TRUE(out[i] != 0x7E);

    n = SmartPortTelemetry::fportFrame(sport::VFAS, 0x7E7D, out);
    TEST_ASSERT_TRUE(n >= 12);
    TEST_ASSERT_EQUAL_UINT8(0x7D, out[5]);
    TEST_ASSERT_EQUAL_UINT8(0x5D, out[6]);
    TEST_ASSERT_EQUAL_UINT8(0x7D, out[7]);
    TEST_ASSERT_EQUAL_UINT8(0x5E, out[8]);

    RxTelemetryData d;
    d.volts = 16.8f;
    d.amps = 3.4f;
    SmartPortTelemetry t;
    n = t.fportReply(d, out);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(sport::VFAS), out[3]);
    n = t.fportReply(d, out);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(sport::CURR), out[3]);
    TEST_ASSERT_EQUAL_UINT8(34, out[5]);
}

// 115b · SRXL2: датчики X-Bus по кругу (старшим байтом первым): 0x7E — напряжение
// 0,01 В, 0x34 — ток 0,1 А и мА·ч, «нет данных» — 0x7FFF/0xFFFF; настройки как в BF.
void test_srxl2_telemetry_sensors_and_params()
{
    RxTelemetryData d;
    d.volts = 16.8f;
    d.amps = 12.34f;
    d.mahDrawn = 456.0f;
    Srxl2Telemetry t;
    uint8_t s[Srxl2Telemetry::SENSOR];
    t.next(d, s);
    TEST_ASSERT_EQUAL_HEX8(0x7E, s[0]);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, (s[2] << 8) | s[3]);
    TEST_ASSERT_EQUAL_UINT16(1680, (s[4] << 8) | s[5]);
    TEST_ASSERT_EQUAL_UINT16(0x7FFF, (s[6] << 8) | s[7]);
    t.next(d, s);
    TEST_ASSERT_EQUAL_HEX8(0x34, s[0]);
    TEST_ASSERT_EQUAL_UINT16(123, (s[2] << 8) | s[3]);
    TEST_ASSERT_EQUAL_UINT16(456, (s[4] << 8) | s[5]);
    TEST_ASSERT_EQUAL_UINT16(0x7FFF, (s[8] << 8) | s[9]);
    t.next(d, s);
    TEST_ASSERT_EQUAL_HEX8(0x7E, s[0]);

    CopterParams p;
    p.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT300);
    char out[24];
    p.setValue(PARAM_SERIALRX_PROVIDER, 0, 7);
    p.format(PARAM_SERIALRX_PROVIDER, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("SRXL2", out);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_SPEKTRUM_SAT_BIND));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_SPEKTRUM_SAT_BIND_AUTORESET));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_SRXL2_UNIT_ID));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_SRXL2_BAUD_FAST));
    TEST_ASSERT_FALSE(p.setValue(PARAM_SRXL2_UNIT_ID, 0, 16));
}

// 115b · MSP по FPort: запрос v1 одним куском → ответ кадрами 0x32 по 6 байт
// (состояние + 5 данных), хвост — нули, сумма с CRC — 0xFF; номера кусков идут подряд.
void test_fport_msp_request_and_chunked_reply()
{
    MspChunks chunks;
    FportMsp link(chunks);
    const uint8_t wrong[5] = { 0x30, 0, 1, 0, 0 };
    TEST_ASSERT_FALSE(link.feed(wrong, 5));
    const uint8_t req[6] = { 0x30, 0x00, 0x01, 0x01, 0, 0 };   // v1, размер 0, MSP_API_VERSION, xor
    TEST_ASSERT_TRUE(link.feed(req, 6));
    TEST_ASSERT_EQUAL_UINT16(1, chunks.request().cmd);
    TEST_ASSERT_TRUE(chunks.wantsReply());

    const uint8_t data[7] = { 0, 1, 46, 0x7E, 4, 5, 6 };
    chunks.reply(true, data, sizeof data);   // 2 + 7 + xor = 10 байт → 2 куска
    uint8_t out[SmartPortTelemetry::FPORT_MAX_FRAME];
    uint8_t n = link.next(out);
    TEST_ASSERT_EQUAL_UINT8(10, n);
    TEST_ASSERT_EQUAL_HEX8(0x08, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x81, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x32, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x30, out[3]);   // начало, v1, номер 0
    TEST_ASSERT_EQUAL_UINT8(7, out[4]);     // размер
    TEST_ASSERT_EQUAL_UINT8(1, out[5]);     // команда
    TEST_ASSERT_EQUAL_UINT8(46, out[8]);
    TEST_ASSERT_EQUAL_UINT8(0, sport::crc(out, 10));

    n = link.next(out);
    TEST_ASSERT_TRUE(n >= 11);              // 0x7E внутри — парой
    TEST_ASSERT_EQUAL_HEX8(0x21, out[3]);   // продолжение, номер 1
    TEST_ASSERT_EQUAL_HEX8(0x7D, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x5E, out[5]);
    TEST_ASSERT_EQUAL_UINT8(4, out[6]);
    TEST_ASSERT_EQUAL_UINT8(0, link.next(out));
}

// 119 · SmartPort: отвечаем только на номер 0x1B, значения по кругу, CRC и подмена 0x7E/0x7D.
void test_smartport_telemetry_answers_poll()
{
    // CRC и подмена байтов: значение с 0x7E внутри
    uint8_t out[SmartPortTelemetry::MAX_FRAME];
    uint8_t n = SmartPortTelemetry::frame(sport::VFAS, 0x7E, out);
    TEST_ASSERT_EQUAL_UINT8(9, n);   // 8 байт + один подменённый
    TEST_ASSERT_EQUAL_UINT8(0x10, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x10, out[1]);
    TEST_ASSERT_EQUAL_UINT8(0x02, out[2]);
    TEST_ASSERT_EQUAL_UINT8(0x7D, out[3]);
    TEST_ASSERT_EQUAL_UINT8(0x5E, out[4]);
    // сумма по кадру вместе с CRC даёт 0xFF (правило FrSky)
    const uint8_t raw[8] = { 0x10, 0x10, 0x02, 0x7E, 0, 0, 0, out[8] };
    TEST_ASSERT_EQUAL_UINT8(0, sport::crc(raw, 8));

    RxTelemetryData d;
    d.volts = 16.8f;
    d.amps = 3.4f;
    d.percentLeft = 77.0f;
    d.armed = false;
    d.armReady = true;
    d.flight = TlmFlight::ANGLE;
    SmartPortTelemetry t;
    TEST_ASSERT_EQUAL_UINT8(0, t.feed(sport::START, d, out));
    TEST_ASSERT_EQUAL_UINT8(0, t.feed(0x0D, d, out));   // чужой датчик
    TEST_ASSERT_EQUAL_UINT8(0, t.feed(sport::SENSOR_ID, d, out));   // без 0x7E перед ним — не опрос
    const auto poll = [&]() -> uint32_t {
        t.feed(sport::START, d, out);
        const uint8_t len = t.feed(sport::SENSOR_ID, d, out);
        TEST_ASSERT_TRUE(len >= 8);   // CRC может удвоиться, ID и значение — нет
        return static_cast<uint32_t>(out[1] | out[2] << 8) << 16 | out[3] | out[4] << 8;
    };
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::VFAS) << 16 | 1680, poll());
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::CURR) << 16 | 34, poll());
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::FUEL) << 16 | 77, poll());
    poll();   // A4
    poll();   // ALT
    poll();   // VARIO
    poll();   // HEADING
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::T1) << 16 | 11, poll());   // можно ARM + ANGLE
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::T2) << 16 | 0, poll());
    // без GPS и дома координаты пропускаются — снова напряжение
    TEST_ASSERT_EQUAL_HEX32(static_cast<uint32_t>(sport::VFAS) << 16 | 1680, poll());

    // координаты FrSky: минуты × 10000, бит 31 — долгота, бит 30 — минус
    TEST_ASSERT_EQUAL_HEX32(33453480u, sport::coordinate(55.7558, false));
    TEST_ASSERT_EQUAL_HEX32(0xC0000000u | 22570380u, sport::coordinate(-37.6173, true));
    d.armed = true;
    d.flight = TlmFlight::RESCUE;
    TEST_ASSERT_EQUAL_INT32(5 + 10 + 1000, sport::modeDigits(d));
}

void test_cli_serial_ports_like_betaflight()
{
    CopterParams& p = five5Params();
    const float defaults[PORT_ROLES] = { 2, 0, 4, 5, 0, 0 };
    for (uint8_t i = 0; i < PORT_ROLES; ++i) p.setTableDefault(portParam(static_cast<PortRole>(i)), defaults[i]);
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    BoardUarts uarts;
    for (uint8_t n = 1; n <= 6; ++n) uarts.rx[n] = uarts.tx[n] = true;
    uarts.tx[5] = false;
    cli.setBoardUarts(uarts);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();

    cli.execute("serial");
    std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "serial 0 0 115200 57600 0 115200\r\nserial 1 64 115200 57600 0 115200\r\n"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "serial 3 1 115200 57600 0 115200\r\nserial 4 1024 115200 57600 0 115200\r\n"));
    TEST_ASSERT_TRUE(has(out, "serial 20 1 115200 57600 0 115200\r\n"));
    TEST_ASSERT_FALSE(has(out, "serial 6 "));   // UART7 на плате нет
    cli.execute("diff");
    out = port.take();
    TEST_ASSERT_FALSE_MESSAGE(has(out, "serial"), out.c_str());   // всё по умолчанию: ни serial, ни set serial_*

    // GPS на UART1, телеметрию ESC — снять, приёмник — на UART6
    cli.execute("serial 0 2 115200 57600 0 115200");
    TEST_ASSERT_TRUE(has(port.take(), "# UART1: после save и перезагрузки"));
    cli.execute("serial 4 0 115200 57600 0 115200");
    cli.execute("serial 5 64 115200 57600 0 115200");
    port.take();
    TEST_ASSERT_EQUAL_FLOAT(1, p.value(PARAM_SERIAL_GPS_UART));
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_SERIAL_ESC_UART));
    TEST_ASSERT_EQUAL_FLOAT(6, p.value(PARAM_SERIAL_RX_UART));
    TEST_ASSERT_TRUE(cli.hasUnsaved());
    cli.execute("diff");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# serial\r\nserial 0 2 115200 57600 0 115200\r\nserial 1 0 115200 57600 0 115200\r\n"),
                             out.c_str());
    TEST_ASSERT_TRUE(has(out, "serial 4 0 115200 57600 0 115200\r\nserial 5 64 115200 57600 0 115200\r\n"));
    TEST_ASSERT_FALSE(has(out, "serial 3 "));    // MSP на месте
    TEST_ASSERT_FALSE(has(out, "set serial_"));

    // ошибки: две функции на одном UART, VTX без TX, порта нет — карта не меняется
    cli.execute("serial 2 3 115200 57600 0 115200");
    TEST_ASSERT_TRUE(has(port.take(), "на одном UART — одна функция"));
    cli.execute("serial 4 2048 115200 57600 0 115200");
    TEST_ASSERT_TRUE(has(port.take(), "у UART5 не разведён TX"));
    cli.execute("serial 7 64");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: порта 7 нет на плате"));
    cli.execute("serial 30 64");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: порта 30 нет на плате"));
    TEST_ASSERT_EQUAL_FLOAT(1, p.value(PARAM_SERIAL_GPS_UART));
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_SERIAL_VTX_UART));

    // чужие биты (FrSky HUB 4, HoTT 8) — пропущены, своё применено; USB — только MSP
    cli.execute("serial 1 76 115200 57600 0 115200");
    TEST_ASSERT_TRUE(has(port.take(), "# serial UART2: функций 0xc у нас нет"));
    TEST_ASSERT_EQUAL_FLOAT(2, p.value(PARAM_SERIAL_RX_UART));
    cli.execute("serial 20 5 115200 57600 0 115200");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# serial USB: функций 0x4 у нас нет"), out.c_str());
    TEST_ASSERT_FALSE(has(out, "ОШИБКА"));

    // set serial_*: занятый UART — ошибка, значение прежнее; Tramp — бит 8192
    cli.execute("set serial_gps_uart = 2");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: serial_gps_uart: UART2 уже занят: приёмник"));
    TEST_ASSERT_EQUAL_FLOAT(1, p.value(PARAM_SERIAL_GPS_UART));
    cli.execute("set serial_vtx_uart = 6");
    cli.execute("set vtx_protocol = TRAMP");
    port.take();
    cli.execute("serial");
    TEST_ASSERT_TRUE(has(port.take(), "serial 5 8192 115200 57600 0 115200\r\n"));

    // 119: телеметрия iBUS (4096) на UART4 — роль и tlm_protocol = IBUS; SmartPort (32) — обратно
    cli.execute("serial 3 4096 115200 57600 0 115200");
    port.take();
    TEST_ASSERT_EQUAL_FLOAT(4, p.value(PARAM_SERIAL_TLM_UART));
    TEST_ASSERT_EQUAL_FLOAT(1, p.value(PARAM_TLM_PROTOCOL));
    cli.execute("serial");
    TEST_ASSERT_TRUE(has(port.take(), "serial 3 4096 115200 57600 0 115200\r\n"));
    cli.execute("serial 3 32 115200 57600 0 115200");
    port.take();
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_TLM_PROTOCOL));
    cli.execute("serial");
    TEST_ASSERT_TRUE(has(port.take(), "serial 3 32 115200 57600 0 115200\r\n"));
    cli.execute("serial 3 4128 115200 57600 0 115200");
    TEST_ASSERT_TRUE(has(port.take(), "SmartPort и iBUS сразу"));
    cli.execute("serial 3 0 115200 57600 0 115200");
    port.take();
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_SERIAL_TLM_UART));

    // diff Betaflight той же платы в batch: строки по одной, перестановка ролей без ошибок
    cli.execute("batch start");
    cli.execute("serial 0 64 115200 57600 0 115200");   // приёмник на UART1, где был GPS
    cli.execute("serial 1 2 115200 57600 0 115200");    // GPS — на UART2, где был приёмник
    cli.execute("serial 20 1 115200 57600 0 115200");
    cli.execute("batch end");
    out = port.take();
    TEST_ASSERT_FALSE_MESSAGE(has(out, "ОШИБКА"), out.c_str());
    TEST_ASSERT_EQUAL_FLOAT(1, p.value(PARAM_SERIAL_RX_UART));
    TEST_ASSERT_EQUAL_FLOAT(2, p.value(PARAM_SERIAL_GPS_UART));

    // сборка без таблицы UART: serial — честная ошибка, настройки — обычными set в dump
    CliCapture port2;
    CopterCli plain(p, b.ctl, port2);
    TEST_ASSERT_TRUE(plain.enter());
    port2.take();
    plain.execute("serial");
    TEST_ASSERT_TRUE(has(port2.take(), "###ОШИБКА: на этой сборке порты заданы платой"));
    plain.execute("dump");
    TEST_ASSERT_TRUE(has(port2.take(), "set serial_rx_uart = 1\r\n"));

    for (uint8_t i = 0; i < PORT_ROLES; ++i) p.setTableDefault(portParam(static_cast<PortRole>(i)), 0);
}

void test_cli_aux_map_rxrange_and_diff()
{
    CopterParams& p = five5Params();
    useDefaultSwitches(p.rc());
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();

    // пустая таблица: подсказка с тумблерами прошивки строками aux
    cli.execute("aux");
    std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# таблица aux пуста"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "# aux 0 0 0 1700 2100 0 0   — ARM"));
    TEST_ASSERT_TRUE(has(out, "# aux 2 3 2 1300 1700 0 0   — ALTHOLD"));

    cli.execute("aux 1 1 2 1300 1700 0 0");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "aux 1 1 2 1300 1700 0 0\r\n"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "# в таблице нет ARM — коптер не армится"));
    TEST_ASSERT_TRUE(cli.hasUnsaved());
    cli.execute("aux 0 0 1 1700 2100 0 0");
    TEST_ASSERT_FALSE(has(port.take(), "нет ARM"));
    cli.execute("aux 2 4 3 1700 2100 0 0");
    TEST_ASSERT_TRUE(has(port.take(), "# режим 4 ANTI GRAVITY у нас пока не действует — строка хранится"));
    cli.execute("aux 3 0 9 1700 2100 0 0");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: канал 0-5"));
    cli.execute("aux help");
    TEST_ASSERT_TRUE(has(port.take(), "# 28 — AIR MODE\r\n"));
    cli.execute("aux");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "aux 0 0 1 1700 2100 0 0   # ARM\r\n"), out.c_str());
    TEST_ASSERT_FALSE(has(out, "пуста"));

    cli.execute("map");
    TEST_ASSERT_TRUE(has(port.take(), "map AETR1234\r\n"));
    cli.execute("map TAER1234");
    TEST_ASSERT_TRUE(has(port.take(), "map TAER1234\r\n"));
    cli.execute("map TTER1234");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: буква T дважды###"));
    cli.execute("rxrange 3 1050 1950");
    TEST_ASSERT_TRUE(has(port.take(), "rxrange 3 1050 1950\r\n"));
    cli.execute("rxrange 3 1050");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: rxrange 0-3 мин макс###"));
    cli.execute("rxrange 5 1000 2000");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: rxrange 0-3"));
    cli.execute("rxrange");
    TEST_ASSERT_TRUE(has(port.take(), "rxrange 0 1000 2000\r\nrxrange 1 1000 2000\r\nrxrange 2 1000 2000\r\nrxrange 3 1050 1950\r\n"));

    // diff — как в BF: map, aux, rxrange перед # master
    cli.execute("set copter_mass_g = 742");
    port.take();
    cli.execute("diff");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "\r\n# map\r\nmap TAER1234\r\n\r\n# aux\r\naux 0 0 1 1700 2100 0 0\r\naux 1 1 2 1300 1700 0 0\r\n"
                                      "aux 2 4 3 1700 2100 0 0\r\n\r\n# rxrange\r\nrxrange 3 1050 1950\r\n\r\n# master\r\n"
                                      "set copter_mass_g = 742\r\n"),
                             out.c_str());
    cli.execute("dump");
    out = port.take();
    TEST_ASSERT_TRUE(has(out, "aux 19 0 0 900 900 0 0\r\n"));
    TEST_ASSERT_TRUE(has(out, "rxrange 0 1000 2000\r\n"));
    TEST_ASSERT_TRUE(has(out, "set copter_build = freestyle5\r\n"));
    TEST_ASSERT_TRUE(has(out, "set serialrx_provider = IBUS\r\n"));
    cli.execute("get copter_mass");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "По умолчанию: 680 (из сборки freestyle5)"), out.c_str());

    // defaults nosave — таблицы пусты
    cli.execute("defaults nosave");
    TEST_ASSERT_TRUE(p.rc().isDefault());
    cli.execute("exit");
    port.take();
}

// ---- 104: rxfail ----

// Строки rxfail как в BF: стики a/h, AUX h/s; умолчания, ошибки, флеш.
void test_rxfail_table_like_betaflight()
{
    RcConfig c;
    char err[96], row[32];
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::AUTO), static_cast<int>(c.rxfail(0).mode));
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::AUTO), static_cast<int>(c.rxfail(3).mode));
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::HOLD), static_cast<int>(c.rxfail(4).mode));
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::HOLD), static_cast<int>(c.rxfail(17).mode));
    c.formatRxfail(0, row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("rxfail 0 a", row);
    c.formatRxfail(5, row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("rxfail 5 h", row);
    TEST_ASSERT_FALSE(c.anyRxfail());
    TEST_ASSERT_EQUAL_UINT8(0, c.stickHoldMask());

    // стик — a или h; AUX — h или s значение (шаг 25 вниз)
    TEST_ASSERT_TRUE(c.parseRxfail("3 h", err, sizeof(err)));
    TEST_ASSERT_TRUE(c.parseRxfail("1 H", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(0x0A, c.stickHoldMask());
    TEST_ASSERT_FALSE(c.parseRxfail("0 s 1500", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("у стиков режим a (авто) или h (держать)", err);
    TEST_ASSERT_FALSE(c.parseRxfail("4 a", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseRxfail("4 s", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseRxfail("4 s 2300", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseRxfail("18 h", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseRxfail("4 s 1500 x", err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseRxfail("x", err, sizeof(err)));
    TEST_ASSERT_TRUE(c.parseRxfail("4 s 1990", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT16(1975, c.rxfail(4).us);
    c.formatRxfail(4, row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("rxfail 4 s 1975", row);
    TEST_ASSERT_TRUE(c.anyRxfail());
    TEST_ASSERT_FALSE(c.isDefault());

    // во флеш и обратно; старая запись без rxfail — умолчания
    uint8_t buf[RcConfig::STORE_MAX];
    const size_t n = c.serialize(buf, sizeof(buf));
    TEST_ASSERT_TRUE(n > 0);
    RcConfig back;
    TEST_ASSERT_TRUE(back.deserialize(buf, n));
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::SET), static_cast<int>(back.rxfail(4).mode));
    TEST_ASSERT_EQUAL_UINT16(1975, back.rxfail(4).us);
    TEST_ASSERT_EQUAL_UINT8(0x0A, back.stickHoldMask());
    TEST_ASSERT_TRUE(back.deserialize(buf, n - 1 - 3 * 3));   // без блока rxfail
    TEST_ASSERT_FALSE(back.anyRxfail());
    c.reset();
    TEST_ASSERT_TRUE(c.isDefault());
}

// AUX без связи: 0.3 с — прежнее, затем rxfail (HOLD — прежнее, SET —
// заданное); связь вернулась — снова с пульта. Испорченный импульс AUX при
// живой связи — так же.
void test_rx_input_rxfail_values()
{
    RxBench b;
    useDefaultSwitches(b.cfg);
    char err[96];
    TEST_ASSERT_TRUE(b.cfg.parseRxfail("6 s 1500", err, sizeof(err)));   // AUX3 (CH7): ALTHOLD
    TEST_ASSERT_TRUE(b.cfg.parseRxfail("2 h", err, sizeof(err)));
    b.in.configure(b.cfg, 885, 2115);
    b.ch[4] = 2000;   // ARM
    b.ch[5] = 1800;   // AUX2
    CopterRc rc = b.in.read(b.ch, 10, true, 1000);
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));
    TEST_ASSERT_EQUAL_UINT8(0x04, rc.stickHold);

    // приёмник без связи шлёт что попало — не верим
    b.ch[5] = 1100;
    b.ch[6] = 1000;
    rc = b.in.read(b.ch, 10, false, 1100);
    TEST_ASSERT_FALSE(rc.linkOk);
    TEST_ASSERT_EQUAL_UINT16(1800, b.in.auxUs(1));
    rc = b.in.read(b.ch, 10, false, 1399);
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));
    rc = b.in.read(b.ch, 10, false, 1400);   // 0.3 с — значение rxfail
    TEST_ASSERT_EQUAL_UINT16(1500, b.in.auxUs(2));
    TEST_ASSERT_EQUAL_UINT16(1800, b.in.auxUs(1));   // HOLD
    TEST_ASSERT_EQUAL_UINT16(2000, b.in.auxUs(0));   // ARM — держится
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ALT_HOLD), static_cast<int>(rc.mode));

    // связь вернулась
    rc = b.in.read(b.ch, 10, true, 1500);
    TEST_ASSERT_TRUE(rc.linkOk);
    TEST_ASSERT_EQUAL_UINT16(1100, b.in.auxUs(1));
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ANGLE), static_cast<int>(rc.mode));

    // испорченный импульс AUX3 при живой связи: таймер — заново
    b.ch[6] = 3000;
    rc = b.in.read(b.ch, 10, true, 2000);
    TEST_ASSERT_TRUE(rc.linkOk);
    TEST_ASSERT_EQUAL_UINT16(1000, b.in.auxUs(2));
    rc = b.in.read(b.ch, 10, true, 2300);
    TEST_ASSERT_EQUAL_UINT16(1500, b.in.auxUs(2));

    // без времени (nowMs = 0) — просто держится
    RxBench plain;
    TEST_ASSERT_TRUE(plain.cfg.parseRxfail("4 s 2000", err, sizeof(err)));
    plain.read(true);
    plain.ch[4] = 1700;
    plain.read(false);
    plain.read(false);
    TEST_ASSERT_EQUAL_UINT16(1000, plain.in.auxUs(0));
}

void test_cli_rxfail_and_diff()
{
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("rxfail");
    std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "rxfail 0 a\r\nrxfail 1 a\r\nrxfail 2 a\r\nrxfail 3 a\r\nrxfail 4 h\r\n"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "rxfail 17 h\r\n"));
    cli.execute("rxfail 7 s 1000");
    TEST_ASSERT_TRUE(has(port.take(), "rxfail 7 s 1000\r\n"));
    TEST_ASSERT_TRUE(cli.hasUnsaved());
    cli.execute("rxfail 3 h");
    port.take();
    cli.execute("rxfail 7");
    TEST_ASSERT_TRUE(has(port.take(), "rxfail 7 s 1000\r\n"));
    cli.execute("rxfail 0 s 1500");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: у стиков режим a (авто) или h (держать)###"));
    cli.execute("diff");
    out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "\r\n# rxfail\r\nrxfail 3 h\r\nrxfail 7 s 1000\r\n"), out.c_str());
    cli.execute("dump");
    TEST_ASSERT_TRUE(has(port.take(), "rxfail 0 a\r\n"));
    cli.execute("defaults nosave");
    TEST_ASSERT_TRUE(p.rc().isDefault());
    cli.execute("exit");
    port.take();
}

// ---- 158–159: MSP для конфигуратора Betaflight ----

namespace
{
    // Запрос v1: '$' 'M' '<' размер команда данные xor.
    std::vector<uint8_t> mspRequest(uint8_t cmd, std::vector<uint8_t> data = {})
    {
        std::vector<uint8_t> f = { '$', 'M', '<', static_cast<uint8_t>(data.size()), cmd };
        uint8_t x = static_cast<uint8_t>(data.size() ^ cmd);
        for (uint8_t b : data)
        {
            f.push_back(b);
            x ^= b;
        }
        f.push_back(x);
        return f;
    }

    struct MspBench
    {
        CopterParams& params = five5Params();
        Bench bench;
        CliCapture port;
        CopterCli cli{ params, bench.ctl, port };
        CopterMsp msp{ bench.ctl, params, cli };
        msp::Parser parser;
        uint32_t nowMs = 1000;
        bool fromDevice = false;   // запрос с порта очков («тихий», см. CopterMsp.h)

        MspBench()
        {
            bench.ctl.configure(params.tune());
            MspBoard b;
            b.boardName = "TESTBOARD";
            b.target = "OPENPLANE_F405";
            b.commit = "abcdef123";
            b.mcuType = 1;
            b.sensors = 0x23;
            msp.setBoard(b);
        }

        // Ответ на запрос: true — '>', данные — в payload.
        bool ask(uint8_t cmd, std::vector<uint8_t> data, std::vector<uint8_t>& payload)
        {
            const std::vector<uint8_t> req = mspRequest(cmd, data);
            bool done = false;
            for (uint8_t b : req) done = parser.feed(b);
            TEST_ASSERT_TRUE_MESSAGE(done, "кадр запроса не собрался");
            uint8_t out[600];
            const size_t n = msp.handle(parser, out, sizeof(out), nowMs, fromDevice);
            TEST_ASSERT_TRUE(n >= 6);
            TEST_ASSERT_EQUAL_UINT8('$', out[0]);
            TEST_ASSERT_EQUAL_UINT8('M', out[1]);
            TEST_ASSERT_EQUAL_UINT8(cmd, out[4]);
            uint8_t x = static_cast<uint8_t>(out[3] ^ out[4]);
            // jumbo (BF): размер 255, затем настоящий u16
            const bool jumbo = out[3] == 255;
            const size_t len = jumbo ? static_cast<size_t>(out[5] | out[6] << 8) : out[3];
            const size_t at = jumbo ? 7 : 5;
            if (jumbo) x ^= static_cast<uint8_t>(out[5] ^ out[6]);
            TEST_ASSERT_EQUAL_UINT32(at + len + 1, n);
            payload.assign(out + at, out + at + len);
            for (uint8_t b : payload) x ^= b;
            TEST_ASSERT_EQUAL_HEX8(x, out[at + len]);
            return out[2] == '>';
        }
        std::vector<uint8_t> get(uint8_t cmd)
        {
            std::vector<uint8_t> p;
            TEST_ASSERT_TRUE_MESSAGE(ask(cmd, {}, p), "ответ — ошибка");
            return p;
        }
    };

    uint16_t le16(const std::vector<uint8_t>& p, size_t at) { return static_cast<uint16_t>(p[at] | p[at + 1] << 8); }
    uint32_t le32(const std::vector<uint8_t>& p, size_t at)
    {
        return static_cast<uint32_t>(p[at] | p[at + 1] << 8 | p[at + 2] << 16 | static_cast<uint32_t>(p[at + 3]) << 24);
    }
}

// Кадры MSP: v1 (xor), v2 (CRC-8 DVB-S2), испорченные не принимаются.
void test_msp_frames_v1_v2()
{
    // CRC-8/DVB-S2: контрольное значение «123456789» — 0xBC
    uint8_t crc = 0;
    for (char c : std::string("123456789")) crc = msp::crc8DvbS2(crc, static_cast<uint8_t>(c));
    TEST_ASSERT_EQUAL_HEX8(0xBC, crc);

    msp::Parser p;
    bool done = false;
    for (uint8_t b : mspRequest(1)) done = p.feed(b);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT8(1, p.version);
    TEST_ASSERT_EQUAL_UINT16(1, p.cmd);
    TEST_ASSERT_EQUAL_UINT16(0, p.size);

    std::vector<uint8_t> bad = mspRequest(112, { 1, 2, 3 });
    bad.back() ^= 0xFF;
    done = false;
    for (uint8_t b : bad) done = done || p.feed(b);
    TEST_ASSERT_FALSE(done);
    TEST_ASSERT_EQUAL_UINT32(1, p.errors);

    // v2: '$' 'X' '<' флаг, команда u16, размер u16, данные, CRC
    const uint8_t data[2] = { 0xAA, 0x55 };
    uint8_t frame[32];
    const size_t n = msp::frame(frame, sizeof(frame), 2, 0x1F01, false, data, 2);
    TEST_ASSERT_EQUAL_UINT32(3 + 5 + 2 + 1, n);
    TEST_ASSERT_EQUAL_UINT8('X', frame[1]);
    TEST_ASSERT_EQUAL_UINT8('>', frame[2]);
    frame[2] = '<';   // тот же кадр как запрос
    done = false;
    for (size_t i = 0; i < n; ++i) done = p.feed(frame[i]);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT8(2, p.version);
    TEST_ASSERT_EQUAL_UINT16(0x1F01, p.cmd);
    TEST_ASSERT_EQUAL_UINT8(0x55, p.payload[1]);
    // мусор между кадрами не мешает
    done = false;
    for (uint8_t b : std::vector<uint8_t>{ 'x', '$', 'q' }) done = p.feed(b);
    for (uint8_t b : mspRequest(2)) done = p.feed(b);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT16(2, p.cmd);
    // ответ-ошибка: '!', без данных
    const size_t e = msp::frame(frame, sizeof(frame), 1, 200, true, data, 0);
    TEST_ASSERT_EQUAL_UINT32(6, e);
    TEST_ASSERT_EQUAL_UINT8('!', frame[2]);
}

// 158: как BF 4.5 — API 1.46, BTFL 4.5.0; в BOARD_INFO и BUILD_INFO — OpenPlane;
// состояние, режимы, флаги запрета ARM — номерами BF.
void test_msp_identity_and_status()
{
    MspBench m;
    std::vector<uint8_t> p = m.get(1);
    TEST_ASSERT_EQUAL_UINT8(0, p[0]);
    TEST_ASSERT_EQUAL_UINT8(1, p[1]);
    TEST_ASSERT_EQUAL_UINT8(46, p[2]);
    p = m.get(2);
    TEST_ASSERT_EQUAL_STRING("BTFL", std::string(p.begin(), p.end()).c_str());
    p = m.get(3);
    TEST_ASSERT_EQUAL_UINT8(4, p[0]);
    TEST_ASSERT_EQUAL_UINT8(5, p[1]);
    p = m.get(4);
    TEST_ASSERT_EQUAL_STRING("OPLN", std::string(p.begin(), p.begin() + 4).c_str());
    const std::string info(p.begin(), p.end());
    TEST_ASSERT_TRUE(info.find("OPENPLANE_F405") != std::string::npos);
    TEST_ASSERT_TRUE(info.find("TESTBOARD") != std::string::npos);
    p = m.get(5);
    TEST_ASSERT_EQUAL_UINT32(26, p.size());
    TEST_ASSERT_EQUAL_STRING("abcdef1", std::string(p.begin() + 19, p.end()).c_str());

    // STATUS_EX: цикл, датчики, профиль, 4 профиля, флаги запрета ARM (26 флагов BF)
    m.bench.run(0.1f);
    p = m.get(150);
    TEST_ASSERT_EQUAL_UINT16(1000, le16(p, 0));
    TEST_ASSERT_EQUAL_UINT16(0x23, le16(p, 4));
    TEST_ASSERT_EQUAL_UINT8(4, p[13]);
    const size_t at = 15 + 1 + p[15];
    TEST_ASSERT_EQUAL_UINT8(ARM_BLOCK_BF_COUNT, p[at]);
    TEST_ASSERT_EQUAL_HEX32(m.bench.ctl.getStatus().armBlockers & ARM_BLOCK_BF_MASK, le32(p, at + 1));

    // режимы: имена через ';', номера BF; ARM — первый
    p = m.get(116);
    const std::string names(p.begin(), p.end());
    TEST_ASSERT_EQUAL(0, names.find("ARM;ANGLE;"));
    TEST_ASSERT_TRUE(names.size() > 255);   // длиннее кадра v1 — jumbo, как у BF
    TEST_ASSERT_TRUE(names.find(";STICK COMMANDS DISABLE;") != std::string::npos);
    p = m.get(119);
    TEST_ASSERT_EQUAL_UINT8(BOX_ARM, p[0]);
    TEST_ASSERT_EQUAL_UINT8(BOX_ANGLE, p[1]);

    // незнакомая команда — '!'
    std::vector<uint8_t> none;
    TEST_ASSERT_FALSE(m.ask(241, {}, none));
    TEST_ASSERT_EQUAL_UINT32(1, m.msp.errors);
}

// 159: настройки через MSP — в реестр (единицы BF), запись — по EEPROM_WRITE;
// до неё и при запрете ARM конфигуратором — флаг MSP; при ARM — отказ.
// MSP_SET_MOTOR: вкладка «Моторы» конфигуратора BF; держится, пока он на связи.
void test_msp_set_motor()
{
    MspBench m;
    m.bench.run(2.5f);
    std::vector<uint8_t> data;
    const uint16_t values[8] = { 1100, 1000, 1000, 1500, 1000, 1000, 1000, 1000 };
    for (uint16_t v : values)
    {
        data.push_back(static_cast<uint8_t>(v & 0xFF));
        data.push_back(static_cast<uint8_t>(v >> 8));
    }
    std::vector<uint8_t> p;
    TEST_ASSERT_TRUE(m.ask(214, data, p));
    m.bench.run(0.1f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, m.bench.ctl.motorTestValue(0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, CopterController::MOTOR_TEST_MAX, m.bench.ctl.motorTestValue(3));   // 50 % → 30 %
    TEST_ASSERT_TRUE(m.bench.out.spinning);
    // конфигуратор спрашивает состояние — моторы крутятся дольше секунды
    for (int k = 0; k < 5; ++k)
    {
        m.get(101);
        m.bench.run(0.5f);
    }
    TEST_ASSERT_TRUE(m.bench.ctl.motorTestActive());
    m.bench.run(1.1f);   // замолчал — стоп
    TEST_ASSERT_FALSE(m.bench.ctl.motorTestActive());
    // все 1000 — стоп сразу
    TEST_ASSERT_TRUE(m.ask(214, data, p));
    std::vector<uint8_t> stop(16);
    for (size_t i = 0; i < 16; i += 2)
    {
        stop[i] = 1000 & 0xFF;
        stop[i + 1] = 1000 >> 8;
    }
    TEST_ASSERT_TRUE(m.ask(214, stop, p));
    TEST_ASSERT_FALSE(m.bench.ctl.motorTestActive());
    // CLI: motor как в BF
    m.cli.execute("#");
    m.cli.execute("motor 2 1150");
    std::string out = m.port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "motor 2: 1150 (5 с; не выше 1300)"), out.c_str());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.15f, m.bench.ctl.motorTestValue(2));
    m.cli.execute("motor 9 1100");
    TEST_ASSERT_TRUE(has(m.port.take(), "motor №(0-3 или 255 — все) 1000-2000"));
    m.cli.execute("motor 255 1000");
    TEST_ASSERT_FALSE(m.bench.ctl.motorTestActive());
    m.cli.execute("exit");
    m.port.take();
}

void test_msp_settings_roundtrip()
{
    MspBench m;
    // PID: P I D по осям — как в реестре
    std::vector<uint8_t> p = m.get(112);
    TEST_ASSERT_EQUAL_UINT32(15, p.size());   // 5 строк BF: крен, тангаж, рысканье, LEVEL, MAG
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(m.params.value(PARAM_P_ROLL)), p[0]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(m.params.value(PARAM_D_YAW)), p[8]);
    p[0] = 55;
    p[4] = 66;   // I тангажа
    TEST_ASSERT_TRUE(m.ask(202, p, p));
    TEST_ASSERT_EQUAL_FLOAT(55.0f, m.params.value(PARAM_P_ROLL));
    TEST_ASSERT_EQUAL_FLOAT(66.0f, m.params.value(PARAM_I_PITCH));
    TEST_ASSERT_TRUE(m.msp.hasUnsaved());
    TEST_ASSERT_TRUE(m.msp.blocksArming(m.nowMs));
    TEST_ASSERT_TRUE(m.ask(250, {}, p));   // EEPROM_WRITE
    TEST_ASSERT_FALSE(m.msp.hasUnsaved());

    // расходы: rc_rate, expo, srate (единицы BF ACTUAL), тип — ACTUAL
    p = m.get(111);
    TEST_ASSERT_EQUAL_UINT32(23, p.size());
    TEST_ASSERT_EQUAL_UINT8(3, p[22]);
    p[2] = 80;    // srate крена
    p[11] = 9;    // rc_rate рысканья
    TEST_ASSERT_TRUE(m.ask(204, p, p));
    TEST_ASSERT_EQUAL_FLOAT(80.0f, m.params.value(PARAM_ROLL_SRATE));
    TEST_ASSERT_EQUAL_FLOAT(9.0f, m.params.value(PARAM_YAW_RC_RATE));

    // режимы: строка 0 — ARM на AUX1 1700..2100 (шаги 32..48)
    TEST_ASSERT_TRUE(m.ask(35, { 0, BOX_ARM, 0, 32, 48 }, p));
    TEST_ASSERT_EQUAL_UINT8(BOX_ARM, m.params.rc().aux(0).mode);
    TEST_ASSERT_EQUAL_UINT16(1700, m.params.rc().aux(0).startUs);
    TEST_ASSERT_EQUAL_UINT16(2100, m.params.rc().aux(0).endUs);
    p = m.get(34);
    TEST_ASSERT_EQUAL_UINT32(20 * 4, p.size());
    TEST_ASSERT_EQUAL_UINT8(32, p[2]);

    // failsafe и arming: туда и обратно
    p = m.get(75);
    TEST_ASSERT_EQUAL_UINT32(8, p.size());
    p[0] = 20;   // failsafe_delay
    p[7] = 1;    // DROP
    TEST_ASSERT_TRUE(m.ask(76, p, p));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, m.params.value(PARAM_FAILSAFE_DELAY));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.params.value(PARAM_FAILSAFE_PROCEDURE));
    TEST_ASSERT_TRUE(m.ask(62, { 7, 0, 40 }, p));
    TEST_ASSERT_EQUAL_FLOAT(7.0f, m.params.value(PARAM_AUTO_DISARM_DELAY));

    // P39 (д): GPS Rescue и коэффициенты автопилота — как BF 2025.12 (вкладки Failsafe/GPS конфигуратора)
    {
        const float hover0 = m.params.value(PARAM_AUTOPILOT_HOVER_THROTTLE);
        m.params.setValue(PARAM_AUTOPILOT_HOVER_THROTTLE, 0, 0);
        std::vector<uint8_t> g = m.get(135);
        TEST_ASSERT_EQUAL_UINT32(26, g.size());
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_GPS_RESCUE_MAX_ANGLE)), le16(g, 0));
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_GPS_RESCUE_RETURN_ALT)), le16(g, 2));
        const uint16_t hoverUs = le16(g, 12);   // AUTO — газ висения из описания коптера
        TEST_ASSERT_TRUE(hoverUs > 1100 && hoverUs < 1700);
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_GPS_RESCUE_MIN_START_DIST)), le16(g, 22));
        // назад без правок — AUTO остаётся 0; новые высота возврата и газ висения — пишутся
        TEST_ASSERT_TRUE(m.ask(225, g, p));
        TEST_ASSERT_EQUAL_FLOAT(0.0f, m.params.value(PARAM_AUTOPILOT_HOVER_THROTTLE));
        g[2] = 55;
        g[3] = 0;
        g[12] = static_cast<uint8_t>(1320 & 0xFF);
        g[13] = static_cast<uint8_t>(1320 >> 8);
        TEST_ASSERT_TRUE(m.ask(225, g, p));
        TEST_ASSERT_EQUAL_FLOAT(55.0f, m.params.value(PARAM_GPS_RESCUE_RETURN_ALT));
        TEST_ASSERT_EQUAL_FLOAT(1320.0f, m.params.value(PARAM_AUTOPILOT_HOVER_THROTTLE));
        TEST_ASSERT_EQUAL_UINT16(1320, le16(m.get(135), 12));
        // старый конфигуратор (API 1.42): только первые 16 байт — остальное не трогается
        const float climb0 = m.params.value(PARAM_GPS_RESCUE_ASCEND_RATE);
        TEST_ASSERT_TRUE(m.ask(225, std::vector<uint8_t>(g.begin(), g.begin() + 16), p));
        TEST_ASSERT_EQUAL_FLOAT(climb0, m.params.value(PARAM_GPS_RESCUE_ASCEND_RATE));
        m.params.setValue(PARAM_AUTOPILOT_HOVER_THROTTLE, 0, hover0);
        m.params.setValue(PARAM_GPS_RESCUE_RETURN_ALT, 0, 30);

        std::vector<uint8_t> pid = m.get(136);
        TEST_ASSERT_EQUAL_UINT32(14, pid.size());
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_AUTOPILOT_ALTITUDE_P)), le16(pid, 0));
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_AUTOPILOT_POSITION_P)), le16(pid, 6));
        const float posP0 = m.params.value(PARAM_AUTOPILOT_POSITION_P);
        pid[6] = 42;
        pid[7] = 0;
        TEST_ASSERT_TRUE(m.ask(226, pid, p));
        TEST_ASSERT_EQUAL_FLOAT(42.0f, m.params.value(PARAM_AUTOPILOT_POSITION_P));
        m.params.setValue(PARAM_AUTOPILOT_POSITION_P, 0, posP0);

        std::vector<uint8_t> gc = m.get(132);
        TEST_ASSERT_EQUAL_UINT32(6, gc.size());
        TEST_ASSERT_EQUAL_UINT8(1, gc[0]);   // UBLOX
        TEST_ASSERT_TRUE(m.ask(223, gc, p));
    }
    TEST_ASSERT_EQUAL_FLOAT(40.0f, m.params.value(PARAM_SMALL_ANGLE));

    // карта каналов: TAER (газ — CH1)
    TEST_ASSERT_TRUE(m.ask(65, { 1, 2, 3, 0, 4, 5, 6, 7 }, p));
    char map[9];
    m.params.rc().formatMap(map, sizeof(map));
    TEST_ASSERT_EQUAL_STRING("TAER1234", map);
    TEST_ASSERT_FALSE(m.ask(65, { 0, 0, 3, 1, 4, 5, 6, 7 }, p));   // канал дважды

    // приёмник: CRSF у BF — 9; моторы: полюса и bidir
    TEST_ASSERT_EQUAL_UINT8(7, m.get(44)[0]);   // iBUS
    TEST_ASSERT_TRUE(m.ask(222, { 0x2E, 0x04, 0xD0, 0x07, 0xE8, 0x03, 12, 1 }, p));
    TEST_ASSERT_EQUAL_FLOAT(12.0f, m.params.value(PARAM_MOTOR_POLES));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.params.value(PARAM_DSHOT_BIDIR));
    p = m.get(94);
    TEST_ASSERT_EQUAL_UINT32(61, p.size());
    TEST_ASSERT_EQUAL_UINT8(100, p[55]);   // vbat_sag_compensation
    TEST_ASSERT_TRUE(m.ask(95, p, p));     // записать то же — ничего не меняется
    p = m.get(92);
    TEST_ASSERT_EQUAL_UINT32(49, p.size());
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(lroundf(m.bench.ctl.getTune().gyroLpfHz)), le16(p, 20));
    TEST_ASSERT_EQUAL_UINT8(1, m.get(90)[3]);   // OneShot125

    // имя: SET_NAME / NAME
    TEST_ASSERT_TRUE(m.ask(11, { '7', 'i', 'n' }, p));
    p = m.get(10);
    TEST_ASSERT_EQUAL_STRING("7in", std::string(p.begin(), p.end()).c_str());

    // профиль: SELECT_SETTING 2 и расходов 0x81
    TEST_ASSERT_TRUE(m.ask(210, { 2 }, p));
    TEST_ASSERT_EQUAL_UINT8(2, m.params.pidProfile());
    TEST_ASSERT_TRUE(m.ask(210, { 0x81 }, p));
    TEST_ASSERT_EQUAL_UINT8(1, m.params.rateProfile());

    // конфигуратор запретил ARM — флаг, пока он на связи (3 с тишины — снят)
    TEST_ASSERT_TRUE(m.ask(250, {}, p));
    TEST_ASSERT_TRUE(m.ask(99, { 1 }, p));
    TEST_ASSERT_TRUE(m.msp.blocksArming(m.nowMs + 1000));
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs + 3500));
    TEST_ASSERT_TRUE(m.ask(99, { 0 }, p));
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs));

    // перезагрузка: ответ, потом takeReboot; в DFU — режим 1
    uint8_t mode = 9;
    TEST_ASSERT_TRUE(m.ask(68, { 1 }, p));
    TEST_ASSERT_TRUE(m.msp.takeReboot(mode));
    TEST_ASSERT_EQUAL_UINT8(1, mode);
    TEST_ASSERT_FALSE(m.msp.takeReboot(mode));

    // при ARM — настройки не меняются
    TEST_ASSERT_TRUE(m.bench.armAfterBoot());
    TEST_ASSERT_FALSE(m.ask(202, std::vector<uint8_t>(15, 30), p));
    TEST_ASSERT_FALSE(m.ask(250, {}, p));
    TEST_ASSERT_TRUE(m.ask(101, {}, p));   // читать — можно
    m.params.resetAll();
}

// 163: настоящий diff all из BF 4.5 — понятное применяется, железо BF —
// комментарием, defaults nosave не трогает описание коптера, сводка в конце.
void test_cli_pastes_betaflight_diff()
{
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_COPTER_MASS_G, 0, "1350", err, sizeof(err)));   // описание — наше
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    static const char* const DIFF[] = {
        "# version",
        "# Betaflight / STM32F405 (S405) 4.5.1 Nov 11 2024 / 11:46:43 (77d01ba3b) MSP API: 1.46",
        "# config rev: 1e1a8c4",
        "# start the command batch",
        "batch start",
        "# reset configuration to default settings",
        "defaults nosave",
        "board_name GETFUNF405V3",
        "manufacturer_id GTFN",
        "mcu_id 003300293233510936363331",
        "signature ",
        "# name: 7inch",
        "resource MOTOR 1 B06",
        "timer B06 AF2",
        "dma ADC 1 1",
        "feature -RX_PARALLEL_PWM",
        "serial 1 64 115200 57600 0 115200",
        "beeper -GYRO_CALIBRATED",
        "# map",
        "map TAER1234",
        "# aux",
        "aux 0 0 0 1700 2100 0 0",
        "aux 1 1 1 1300 1700 0 0",
        "# rxfail",
        "rxfail 4 h",
        "# master",
        "set gyro_high_fsr = OFF",
        "set dshot_bidir = ON",
        "set motor_pwm_protocol = DSHOT300",
        "set motor_poles = 12",
        "set small_angle = 180",
        "set craft_name = 7inch",
        "profile 0",
        "# profile 0",
        "set p_roll = 52",
        "set d_min_roll = 32",
        "set simplified_pids_mode = OFF",
        "rateprofile 0",
        "# rateprofile 0",
        "set roll_srate = 75",
        "# restore original profile selection",
        "profile 0",
        "rateprofile 0",
        "# end the command batch",
        "batch end",
    };
    std::string out;
    for (const char* line : DIFF)
    {
        cli.execute(line);
        out += port.take();
    }
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# пропущено: resource — у нас это заголовок платы"), out.c_str());
    TEST_ASSERT_FALSE_MESSAGE(has(out, "###ОШИБКА: нет команды resource"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "###ОШИБКА: нет настройки gyro_high_fsr###"));   // каждую — видно сразу
    TEST_ASSERT_TRUE_MESSAGE(has(out, "# вставлено: применено 19 строк; не перенесено 10: board_name, manufacturer_id, mcu_id, "
                                      "signature, resource, timer, dma, feature, serial, gyro_high_fsr\r\n"),
                             out.c_str());
    TEST_ASSERT_EQUAL(static_cast<int>(EscProtocol::DSHOT300), static_cast<int>(p.escProtocol()));   // 073: протокол — настройка
    TEST_ASSERT_EQUAL_FLOAT(52.0f, p.value(PARAM_P_ROLL));
    TEST_ASSERT_EQUAL_FLOAT(32.0f, p.value(PARAM_D_MIN_ROLL));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_SIMPLIFIED_PIDS_MODE));   // ползунки BF выключены — PID числами
    TEST_ASSERT_EQUAL_FLOAT(75.0f, p.value(PARAM_ROLL_SRATE));
    TEST_ASSERT_EQUAL_FLOAT(12.0f, p.value(PARAM_MOTOR_POLES));
    TEST_ASSERT_EQUAL_FLOAT(180.0f, p.value(PARAM_SMALL_ANGLE));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_BEEPER_OFF_FLAGS));   // beeper -GYRO_CALIBRATED
    TEST_ASSERT_EQUAL_STRING("7inch", p.text(PARAM_CRAFT_NAME, 0));
    TEST_ASSERT_EQUAL_UINT8(BOX_ANGLE, p.rc().aux(1).mode);
    TEST_ASSERT_EQUAL(static_cast<int>(RxfailMode::HOLD), static_cast<int>(p.rc().rxfail(4).mode));
    TEST_ASSERT_EQUAL_FLOAT(1350.0f, p.value(PARAM_COPTER_MASS_G));   // defaults nosave описание не тронул

    // вне batch — как раньше: незнакомое — ошибка
    cli.execute("resource MOTOR 1 B06");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: нет команды resource"));
    cli.execute("defaults nosave");
    TEST_ASSERT_TRUE(p.rc().isDefault());
    cli.execute("exit");
    port.take();
    p.resetAll();
}

// 031: vbat_sag_compensation — доля поправки на просадку: 100 % — моторы на
// севшей батарее отвечают как на полной, 0 — без поправки.
void test_vbat_sag_compensation_percent()
{
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p.value(PARAM_VBAT_SAG_COMPENSATION));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, p.tune().vbatSagCompensation);
    TEST_ASSERT_TRUE(p.parse(PARAM_VBAT_SAG_COMPENSATION, p.pidProfile(), "50", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, p.tune().vbatSagCompensation);
    p.resetAll();

    // контроллер: одна и та же команда на полной и на просевшей батарее
    auto motorAt = [](float sag, float volts) {
        Bench b;
        CopterTune t = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600);
        t.vbatSagCompensation = sag;
        b.ctl.configure(t);
        b.sens.batteryVolts = t.volts;   // ARM — на полной (просевшую не армят)
        TEST_ASSERT_TRUE(b.armAfterBoot());
        b.sens.batteryVolts = volts;     // под газом просела
        b.rc.throttle = 0.5f;
        b.run(2.0f);
        return b.out.motor[0];
    };
    const float full = deriveTune(*findBuild("freestyle5"), 1000.0f, EscProtocol::DSHOT600).volts;
    const float m100 = motorAt(1.0f, full * 0.85f), m0 = motorAt(0.0f, full * 0.85f), m50 = motorAt(0.5f, full * 0.85f);
    const float ref = motorAt(1.0f, full);
    char why[96];
    snprintf(why, sizeof(why), "ref %.4f m0 %.4f m50 %.4f m100 %.4f", ref, m0, m50, m100);
    TEST_MESSAGE(why);
    TEST_ASSERT_TRUE_MESSAGE(m100 > m50 && m50 > m0, why);            // поправка растёт с процентом
    TEST_ASSERT_FLOAT_WITHIN(0.01f, ref, m0);                          // 0 % — как на полной (без поправки)
    TEST_ASSERT_FLOAT_WITHIN(0.02f, (m100 + m0) * 0.5f, m50);          // 50 % — посередине
}

// ---- батарея (copter/Battery.h) ----

namespace
{
    // мВ на пине при напряжении батареи v (делитель 1:11)
    float pinMv(float v) { return v * 1000.0f / 11.0f; }

    void feed(BatteryMonitor& b, float volts, float currentMv, float seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f); ++i) b.update(pinMv(volts), currentMv, 0.01f);
    }

    BatteryConfig liion6s()
    {
        BatteryConfig c;
        c.vbatScale = 110;
        c.ibataScale = 100;   // 10 мВ на ампер (4-в-1 BLS 100A)
        c.currentSensor = true;
        c.cells = 6;
        c.capacityMah = 4000;
        c.minCellVolts = 2.80f;
        c.warningCellVolts = 3.10f;
        c.maxCellVolts = 4.25f;
        return c;
    }
}

// 033–036: ANGLE, HORIZON, ACRO TRAINER и профиль по батарее — настройки
// профиля; у модели наклон и сила выравнивания — точные, без округления.
void test_angle_horizon_trainer_params()
{
    CopterParams& p = five5Params();
    char err[96];
    const CopterTune model = p.modelTune();
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(model.maxAngleDeg, t.maxAngleDeg);
    TEST_ASSERT_EQUAL_FLOAT(model.levelGain, t.levelGain);
    TEST_ASSERT_EQUAL_FLOAT(roundf(model.maxAngleDeg), p.defaultValue(PARAM_ANGLE_LIMIT));
    TEST_ASSERT_EQUAL_FLOAT(roundf(model.levelGain * 10.0f), p.defaultValue(PARAM_ANGLE_P_GAIN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.pid.angleFf);            // модель — как раньше, без упреждения
    TEST_ASSERT_EQUAL_FLOAT(1.0f, t.pid.angleEarthRef);
    TEST_ASSERT_EQUAL_FLOAT(0.75f, t.pid.horizonStrength);
    TEST_ASSERT_EQUAL_FLOAT(135.0f, t.pid.horizonLimitDeg);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, t.pid.acroTrainerLimitDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 7.5f, t.pid.acroTrainerGain);

    TEST_ASSERT_TRUE(p.parse(PARAM_ANGLE_LIMIT, 0, "35", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ANGLE_P_GAIN, 0, "65", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ANGLE_FEEDFORWARD, 0, "80", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_HORIZON_DELAY_MS, 0, "250", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ACRO_TRAINER_ANGLE_LIMIT, 0, "90", err, sizeof(err)));
    t = p.tune();
    TEST_ASSERT_EQUAL_FLOAT(35.0f, t.maxAngleDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 6.5f, t.levelGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, t.pid.angleFf);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, t.pid.horizonDelayS);
    // другой профиль — свои
    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_EQUAL_FLOAT(model.maxAngleDeg, p.tune().maxAngleDeg);

    // BF: 60°, 50, упреждение 50 %
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, p.defaultValue(PARAM_ANGLE_LIMIT));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.defaultValue(PARAM_ANGLE_P_GAIN));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.defaultValue(PARAM_ANGLE_FEEDFORWARD));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, p.tune().pid.angleFf);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, p.tune().levelGain);

    // auto_profile_cell_count: 4S — профиль 3, 6S — профиль 2, 3S — нет
    TEST_ASSERT_TRUE(p.parse(PARAM_AUTO_PROFILE_CELL_COUNT, 2, "6", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_AUTO_PROFILE_CELL_COUNT, 3, "4", err, sizeof(err)));
    TEST_ASSERT_EQUAL(2, p.profileForCells(6));
    TEST_ASSERT_EQUAL(3, p.profileForCells(4));
    TEST_ASSERT_EQUAL(-1, p.profileForCells(3));
    TEST_ASSERT_EQUAL(-1, p.profileForCells(0));
    p.resetAll();
}

// auto_profile_cell_count: банок по напряжению при подключении — как BF.
void test_battery_detects_cells_on_plug_in()
{
    BatteryMonitor b;
    b.configure(liion6s());
    TEST_ASSERT_EQUAL(0u, b.plugEvents());
    feed(b, 25.0f, 0.0f, 1.0f);
    TEST_ASSERT_EQUAL(6, b.detectedCells());
    TEST_ASSERT_EQUAL(1u, b.plugEvents());
    feed(b, 24.0f, 0.0f, 1.0f);   // та же батарея — не новое подключение
    TEST_ASSERT_EQUAL(1u, b.plugEvents());
    feed(b, 0.0f, 0.0f, 3.0f);    // сняли
    feed(b, 16.4f, 0.0f, 1.0f);   // 4S
    TEST_ASSERT_EQUAL(4, b.detectedCells());
    TEST_ASSERT_EQUAL(2u, b.plugEvents());
}

// ACRO TRAINER — режим с тумблера.
void test_acro_trainer_box()
{
    RcConfig cfg;
    char err[64];
    TEST_ASSERT_TRUE(cfg.parseAux("0 0 0 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(cfg.parseAux("1 47 1 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(findBox(BOX_ACRO_TRAINER)->works);
}

// 133–136: автомат GPS Rescue без физики — начало, проверки, высота возврата.
void test_gps_rescue_logic()
{
    GpsRescue r;
    GpsRescueSettings s;
    r.configure(s);
    GpsInput g;
    g.fresh = true;
    g.fix = true;
    g.sats = 12;
    g.home = true;
    g.northM = 100.0f;
    g.headingTrusted = true;
    g.headingDeg = 0.0f;   // нос на север, дом — на юге
    r.track(g, 25.0f, 0.01f);
    g.fresh = false;
    r.track(g, 12.0f, 0.01f);
    TEST_ASSERT_TRUE(r.gpsOk());
    // MAX_ALT: наибольшая высота полёта (25) + initial_climb (10)
    r.start(12.0f, true);
    TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::CLIMB), static_cast<int>(r.phase()));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, r.targetAltitude());
    RescueCommand c = r.update(12.0f, 0.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, s.ascendRate, c.climbRate);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, GpsRescue::MAX_YAW_RATE, fabsf(c.yawRateDps));   // поворот на дом (180°) — на пределе
    // набрал — домой: нос на юг, наклон вперёд
    r.track(g, 35.0f, 0.01f);
    r.update(35.0f, 0.0f, 0.01f);
    TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::FLY_HOME), static_cast<int>(r.phase()));
    g.headingDeg = 180.0f;
    g.fresh = true;
    r.track(g, 35.0f, 0.01f);
    c = r.update(35.0f, 0.0f, 0.01f);
    TEST_ASSERT_TRUE(c.pitchDeg < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, c.yawRateDps);

    // FIXED_ALT и CURRENT_ALT
    s.altMode = RescueAltMode::FIXED_ALT;
    r.configure(s);
    r.start(12.0f, true);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, r.targetAltitude());
    s.altMode = RescueAltMode::CURRENT_ALT;
    r.configure(s);
    r.start(12.0f, true);
    TEST_ASSERT_EQUAL_FLOAT(22.0f, r.targetAltitude());

    // ближе min_start_dist — сразу посадка
    g.northM = 10.0f;
    r.track(g, 12.0f, 0.01f);
    r.start(12.0f, true);
    TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::LAND), static_cast<int>(r.phase()));
    c = r.update(12.0f, 0.0f, 0.01f);
    TEST_ASSERT_TRUE(c.climbRate < 0.0f);

    // мало спутников — не начинается; GPS замолчал в пути — прерван (FS_ONLY: по потере связи)
    g.northM = 100.0f;
    g.sats = 5;
    r.track(g, 12.0f, 0.01f);
    r.start(12.0f, true);
    TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::ABORT), static_cast<int>(r.phase()));
    TEST_ASSERT_EQUAL(static_cast<int>(RescueFail::LOW_SATS), static_cast<int>(r.failure()));
    g.sats = 12;
    r.track(g, 40.0f, 0.01f);
    r.start(40.0f, true);
    g.fresh = false;
    for (int i = 0; i < 250; ++i)
    {
        r.track(g, 40.0f, 0.01f);
        r.update(40.0f, 0.0f, 0.01f);
    }
    TEST_ASSERT_EQUAL(static_cast<int>(RescueFail::GPS_LOST), static_cast<int>(r.failure()));
    // с тумблера (не failsafe) и FS_ONLY — проверок в пути нет
    g.fresh = true;
    r.track(g, 40.0f, 0.01f);
    g.fresh = false;
    r.start(40.0f, false);
    for (int i = 0; i < 250; ++i)
    {
        r.track(g, 40.0f, 0.01f);
        r.update(40.0f, 0.0f, 0.01f);
    }
    TEST_ASSERT_TRUE(r.phase() != RescuePhase::ABORT);
    TEST_ASSERT_EQUAL_STRING("FLY_HOME", rescuePhaseName(RescuePhase::FLY_HOME));
    TEST_ASSERT_EQUAL_STRING("NO_PROGRESS", rescueFailName(RescueFail::NO_PROGRESS));
}

// gps_rescue_* в реестре — в единицах BF (см/с), в CopterSettings — м/с.
void test_gps_rescue_params()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(7.5f, s.rescue.groundSpeed);
    TEST_ASSERT_EQUAL(static_cast<int>(RescueSanity::FS_ONLY), static_cast<int>(s.rescue.sanity));
    TEST_ASSERT_TRUE(p.parse(PARAM_GPS_RESCUE_GROUND_SPEED, 0, "1200", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GPS_RESCUE_ALT_MODE, 0, "FIXED_ALT", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GPS_RESCUE_RETURN_ALT, 0, "60", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GPS_RESCUE_ALLOW_ARMING_WITHOUT_FIX, 0, "ON", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_GPS_RESCUE_MAX_ANGLE, 0, "80", err, sizeof(err)));
    p.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(12.0f, s.rescue.groundSpeed);
    TEST_ASSERT_EQUAL(static_cast<int>(RescueAltMode::FIXED_ALT), static_cast<int>(s.rescue.altMode));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, s.rescue.returnAltM);
    TEST_ASSERT_TRUE(s.rescue.allowArmingWithoutFix);
    TEST_ASSERT_TRUE(findBox(BOX_GPS_RESCUE)->works);
    p.resetAll();
}

void test_battery_voltage_current_and_mah()
{
    BatteryMonitor b;
    b.configure(liion6s());
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::NOT_PRESENT), static_cast<int>(b.state()));
    feed(b, 25.2f, 100.0f, 36.0f);   // 10 А, 36 с — 100 мА·ч
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.2f, b.volts());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.2f, b.cellVolts());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, b.amps());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, b.mahDrawn());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 97.5f, b.percentLeft());
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(b.state()));
    TEST_ASSERT_EQUAL_STRING("OK", batteryStateName(b.state()));

    // смещение датчика: 50 мВ при нуле ампер; ниже нуля — не бывает
    BatteryConfig c = liion6s();
    c.ibataOffsetMv = 50.0f;
    b.configure(c);
    feed(b, 25.2f, 150.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 10.0f, b.amps());
    feed(b, 25.2f, 0.0f, 2.0f);   // ibat_lpf_period 10 — ФНЧ 1 Гц
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b.amps());
}

// P14: сопротивление по просадке — ЭДС уходит (разряд), ток гуляет стиками, шум АЦП
namespace
{
    float flightAmps(float t) { return 20.0f + 12.0f * sinf(6.2832f * 0.7f * t) + (fmodf(t, 4.0f) < 1.0f ? 15.0f : 0.0f); }
    float adcNoise(int i) { return 0.03f * static_cast<float>((i * 7919) % 101 - 50) / 50.0f; }
}

void test_battery_resistance_from_sag()
{
    BatteryResistance r;
    const float R = 0.025f;
    for (int i = 0; i < 6000; ++i)   // 60 с, 100 Гц
    {
        const float t = i * 0.01f;
        const float amps = flightAmps(t);
        r.update(16.6f - 0.012f * t - R * amps + adcNoise(i), amps, 0.01f);
    }
    TEST_ASSERT_TRUE(r.valid());
    TEST_ASSERT_FLOAT_WITHIN(0.0025f, R, r.ohms());
    TEST_ASSERT_TRUE(r.excitedSeconds() > 30.0f);

    // висение ровным газом: ток не гуляет — оценки нет, а не «ноль Ом»
    BatteryResistance hover;
    for (int i = 0; i < 6000; ++i) hover.update(16.0f - 0.01f * i * 0.01f + adcNoise(i), 15.0f + 0.3f * sinf(i * 0.05f), 0.01f);
    TEST_ASSERT_FALSE(hover.valid());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, hover.ohms());

    // мусор не ломает: отрицательный ток, ноль вольт, dt = 0
    hover.update(0.0f, 10.0f, 0.01f);
    hover.update(16.0f, -1.0f, 0.01f);
    hover.update(16.0f, 10.0f, 0.0f);
    TEST_ASSERT_FALSE(hover.valid());
}

void test_battery_monitor_resistance_resets_on_new_pack()
{
    BatteryMonitor b;
    b.configure(liion6s());   // 10 мВ на ампер
    const float R = 0.040f;
    for (int i = 0; i < 3000; ++i)
    {
        const float amps = flightAmps(i * 0.01f);
        b.update(pinMv(24.0f - R * amps), amps * 10.0f, 0.01f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.004f, R, b.resistanceOhms());

    // сняли батарею, поставили другую — оценка заново
    feed(b, 0.0f, 0.0f, 1.0f);
    feed(b, 24.5f, 50.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, b.resistanceOhms());

    // без датчика тока — не считается
    BatteryConfig c = liion6s();
    c.currentSensor = false;
    BatteryMonitor v;
    v.configure(c);
    for (int i = 0; i < 3000; ++i) v.update(pinMv(24.0f - R * flightAmps(i * 0.01f)), flightAmps(i * 0.01f) * 10.0f, 0.01f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.resistanceOhms());
}

void test_battery_warning_critical_hysteresis_and_sag()
{
    BatteryMonitor b;
    b.configure(liion6s());
    feed(b, 22.0f, 0.0f, 1.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(b.state()));

    // провал под газом на 0.3 с — не тревога: ниже порога нужно 2 с подряд
    // (vbat_duration_for_warning 20)
    feed(b, 15.0f, 0.0f, 0.3f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(b.state()));
    feed(b, 22.0f, 0.0f, 3.0f);

    feed(b, 18.0f, 0.0f, 6.0f);   // 3.00 В на банку
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(b.state()));
    feed(b, 16.2f, 0.0f, 6.0f);   // 2.70
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::CRITICAL), static_cast<int>(b.state()));
    feed(b, 16.79f, 0.0f, 6.0f);  // не выше минимума 16.8 — всё ещё CRITICAL
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::CRITICAL), static_cast<int>(b.state()));
    feed(b, 18.0f, 0.0f, 6.0f);   // 3.00 — выше минимума: WARNING (как в BF)
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(b.state()));
    feed(b, 18.6f, 0.0f, 6.0f);   // 3.10 — ровно порог, не выше
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(b.state()));
    feed(b, 19.5f, 0.0f, 6.0f);   // 3.25
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(b.state()));

    // только USB — батареи нет; подключили полную — сразу OK, без «критично» по дороге
    feed(b, 0.0f, 0.0f, 1.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::NOT_PRESENT), static_cast<int>(b.state()));
    feed(b, 25.0f, 0.0f, 0.05f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(b.state()));

    // без датчика тока — ампер нет, остаток — по напряжению
    BatteryConfig c = liion6s();
    c.currentSensor = false;
    b.configure(c);
    feed(b, 6.0f * 3.525f, 300.0f, 20.0f);
    TEST_ASSERT_FALSE(b.hasCurrent());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b.amps());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 50.0f, b.percentLeft());
}

// 124–126: настройки батареи BF — делитель, батарея есть или USB, «не
// полная», задержки и гистерезис, тревога по расходу, use_vbat_alerts,
// vbat_cutoff_percent, калибровка по мультиметру.
void test_battery_betaflight_settings()
{
    BatteryMonitor b;
    BatteryConfig c = liion6s();
    c.vbatDivider = 20;   // вдвое больший делитель — вдвое меньше вольт
    b.configure(c);
    feed(b, 25.2f, 0.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.6f, b.volts());
    c.vbatDivider = 10;
    c.vbatMultiplier = 2;
    b.configure(c);
    feed(b, 50.4f, 0.0f, 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 25.2f, b.volts());

    // battery_meter NONE — напряжения нет
    c = liion6s();
    c.voltageSensor = false;
    b.configure(c);
    feed(b, 25.2f, 0.0f, 1.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::NOT_PRESENT), static_cast<int>(b.state()));

    // 1S: 4.2 В — батарея; 5 В USB через делитель — нет
    BatteryMonitor one;
    c = liion6s();
    c.cells = 1;
    one.configure(c);
    feed(one, 4.2f, 0.0f, 0.5f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(one.state()));
    feed(one, 5.0f, 0.0f, 0.5f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::NOT_PRESENT), static_cast<int>(one.state()));
    TEST_ASSERT_EQUAL_UINT8(1, one.cells());

    // полная ли при подключении (vbat_full_cell_voltage 4.10)
    BatteryMonitor f;
    f.configure(liion6s());
    feed(f, 25.0f, 0.0f, 0.5f);
    TEST_ASSERT_TRUE(f.wasFullWhenPluggedIn());
    feed(f, 0.0f, 0.0f, 0.5f);
    TEST_ASSERT_FALSE(f.wasFullWhenPluggedIn());
    feed(f, 24.0f, 0.0f, 0.5f);
    TEST_ASSERT_FALSE(f.wasFullWhenPluggedIn());

    // без задержек (как у BF) — сразу, порог — минус vbat_hysteresis
    BatteryMonitor d;
    c = liion6s();
    c.warningDelayS = c.criticalDelayS = 0.0f;
    c.hysteresisVolts = 0.3f;
    d.configure(c);
    feed(d, 20.0f, 0.0f, 0.5f);
    feed(d, 18.4f, 0.0f, 10.0f);   // ниже 18.6, но не ниже 18.3
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(d.state()));
    feed(d, 18.2f, 0.0f, 10.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(d.state()));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, d.throttleLimit());   // vbat_cutoff_percent 100 — нет

    // по расходу: 100 мА·ч при 10 А; use_vbat_alerts OFF — молчит
    BatteryMonitor m;
    c = liion6s();
    c.capacityMah = 100.0f;
    c.useCbatAlerts = true;
    c.useVbatAlerts = false;
    m.configure(c);
    feed(m, 25.2f, 100.0f, 31.0f);   // 86 мА·ч — осталось 14 %
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(m.state()));
    feed(m, 25.2f, 100.0f, 2.0f);    // 92 — 8 %
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(m.state()));
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(m.stateByConsumption()));
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(m.stateByVoltage()));
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::OK), static_cast<int>(m.alertState()));
    feed(m, 25.2f, 100.0f, 4.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::CRITICAL), static_cast<int>(m.state()));

    // vbat_cutoff_percent 50: с первого CRITICAL газ за 10 с до половины
    BatteryMonitor l;
    c = liion6s();
    c.lvcPercent = 50.0f;
    l.configure(c);
    feed(l, 20.0f, 0.0f, 0.5f);
    feed(l, 16.0f, 0.0f, 3.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::WARNING), static_cast<int>(l.state()));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, l.throttleLimit());
    feed(l, 16.0f, 0.0f, 3.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryState::CRITICAL), static_cast<int>(l.state()));
    feed(l, 16.0f, 0.0f, 5.0f);
    TEST_ASSERT_TRUE(l.throttleLimit() < 0.85f && l.throttleLimit() > 0.6f);
    feed(l, 18.0f, 0.0f, 10.0f);   // поднялось — ограничение остаётся до новой батареи
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, l.throttleLimit());

    // калибровка: делитель на деле 1:10, а стоит 110 — мультиметр 22.9 В
    BatteryMonitor k;
    k.configure(liion6s());
    for (int i = 0; i < 300; ++i) k.update(22.9f * 1000.0f / 10.0f, 50.0f, 0.01f);   // 5 А при 100
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, k.vbatScaleFor(22.9f));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 50.0f, k.ibataScaleFor(10.0f));   // на деле 10 А — 5 мВ/А
    TEST_ASSERT_EQUAL_FLOAT(0.0f, k.ibataScaleFor(0.0f));
}

// Реестр -> монитор: force_battery_cell_count, bat_capacity, делитель,
// current_meter из BF (VIRTUAL принимается, тока не даёт), задержки.
void test_battery_params_like_betaflight()
{
    CopterParams& p = five5Params();
    char err[96];
    BatteryConfig c = p.batteryConfig();
    TEST_ASSERT_EQUAL_UINT8(p.buildSpec().battery.cells, c.cells);
    TEST_ASSERT_EQUAL_FLOAT(p.value(PARAM_BATTERY_MAH), c.capacityMah);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.10f, c.fullCellVolts);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, c.warningDelayS);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.0f, c.detectCellVolts);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, c.displayLpfPeriod);
    TEST_ASSERT_TRUE(c.voltageSensor);
    TEST_ASSERT_TRUE(p.parse(PARAM_FORCE_BATTERY_CELL_COUNT, 0, "6", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_BAT_CAPACITY, 0, "2200", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_VBAT_DIVIDER, 0, "12", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_CURRENT_METER, 0, "VIRTUAL", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_BATTERY_METER, 0, "NONE", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_VBAT_DURATION_FOR_WARNING, 0, "0", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_VBAT_CUTOFF_PERCENT, 0, "60", err, sizeof(err)));
    c = p.batteryConfig();
    TEST_ASSERT_EQUAL_UINT8(6, c.cells);
    TEST_ASSERT_EQUAL_FLOAT(2200.0f, c.capacityMah);
    TEST_ASSERT_EQUAL_FLOAT(12.0f, c.vbatDivider);
    TEST_ASSERT_FALSE(c.currentSensor);
    TEST_ASSERT_FALSE(c.voltageSensor);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.warningDelayS);
    TEST_ASSERT_EQUAL_FLOAT(60.0f, c.lvcPercent);
    // полная банка — по химии
    TEST_ASSERT_TRUE(p.parse(PARAM_BATTERY_CHEMISTRY, 0, "LIHV", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(425.0f, p.value(PARAM_VBAT_FULL_CELL_VOLTAGE));
    p.resetAll();
}

// vbat_cutoff_percent в контроллере: газ со стика ×, в ALT_HOLD — нет.
void test_throttle_limit_scales_stick_throttle()
{
    Bench b;
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.throttle = 0.6f;
    b.run(0.5f);
    const float full = b.ctl.getStatus().throttle;
    b.ctl.setThrottleLimit(0.5f);
    b.run(0.5f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, full * 0.5f, b.ctl.getStatus().throttle);
    b.ctl.setThrottleLimit(2.0f);   // прижимается к 1
    b.run(0.5f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, full, b.ctl.getStatus().throttle);
}

void test_battery_chemistry_params()
{
    CopterParams& p = five5Params();
    char err[96], out[48];
    TEST_ASSERT_EQUAL(static_cast<int>(BatteryChemistry::LIPO), static_cast<int>(p.chemistry()));
    TEST_ASSERT_EQUAL_FLOAT(330.0f, p.value(PARAM_VBAT_MIN_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_FLOAT(350.0f, p.value(PARAM_VBAT_WARNING_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_FLOAT(430.0f, p.value(PARAM_VBAT_MAX_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_STRING("power", paramGroupName(paramInfo(PARAM_IBATA_SCALE).group));

    // Li-ion: пороги — его, модель тяги — 3.5 В на банку под нагрузкой
    const float liPoVolts = p.modelTune().volts;
    TEST_ASSERT_TRUE(p.parse(PARAM_BATTERY_CHEMISTRY, 0, "liion", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(280.0f, p.value(PARAM_VBAT_MIN_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_FLOAT(310.0f, p.value(PARAM_VBAT_WARNING_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_FLOAT(425.0f, p.value(PARAM_VBAT_MAX_CELL_VOLTAGE));
    TEST_ASSERT_EQUAL_FLOAT(3.5f, p.buildSpec().battery.voltsPerCellLoaded);
    TEST_ASSERT_TRUE(p.updateModel());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 21.0f, p.modelTune().volts);
    TEST_ASSERT_TRUE(p.modelTune().volts < liPoVolts);
    TEST_ASSERT_EQUAL_UINT8(6, p.modelTune().cells);

    // заданный руками порог остаётся при смене химии
    TEST_ASSERT_TRUE(p.parse(PARAM_VBAT_WARNING_CELL_VOLTAGE, 0, "320", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_IBATA_SCALE, 0, "100", err, sizeof(err)));
    p.setTableDefault(PARAM_CURRENT_METER, 1);
    const BatteryConfig c = p.batteryConfig();
    TEST_ASSERT_EQUAL_FLOAT(100.0f, c.ibataScale);
    TEST_ASSERT_TRUE(c.currentSensor);
    TEST_ASSERT_EQUAL_UINT8(6, c.cells);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.80f, c.minCellVolts);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.20f, c.warningCellVolts);
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.20f, s.minCellVolts);   // ниже без нагрузки — не армить
    p.format(PARAM_BATTERY_CHEMISTRY, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("LIION", out);
    TEST_ASSERT_EQUAL_STRING("Li-ion", chemistryName(p.chemistry()));
    p.setTableDefault(PARAM_CURRENT_METER, 0);
}

// ---- видеопередатчик (copter/Vtx.h) ----

namespace
{
    // Провод управления с передатчиком-эмулятором (helpers/VtxEmulator.h).
    struct FakeVtx : public VtxPort
    {
        VtxEmulator dev;
        bool echo = false;   // линия возвращает наши же байты (полудуплекс без отключения приёма)
        uint32_t baud = 0;
        bool twoStop = false;
        std::vector<uint8_t> toFc;
        size_t readPos = 0;

        void open(uint32_t b, bool two) override
        {
            baud = b;
            twoStop = two;
        }

        void send(const uint8_t* data, uint8_t n) override
        {
            if (echo) toFc.insert(toFc.end(), data, data + n);
            const std::vector<uint8_t> r = dev.receive(data, n, baud, twoStop);
            toFc.insert(toFc.end(), r.begin(), r.end());
        }

        int read() override { return readPos < toFc.size() ? toFc[readPos++] : -1; }
    };

    void spin(VtxController& c, uint32_t& now, uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += 10)
        {
            now += 10;
            c.update(now);
        }
    }
}

void test_vtx_band_table_is_this_transmitter()
{
    TEST_ASSERT_EQUAL_UINT16(5865, vtxFrequency(1, 1));   // A1
    TEST_ASSERT_EQUAL_UINT16(5945, vtxFrequency(3, 8));   // E8
    TEST_ASSERT_EQUAL_UINT16(5917, vtxFrequency(5, 8));   // R8
    TEST_ASSERT_EQUAL_UINT16(5362, vtxFrequency(6, 1));   // L1 (у продавца D)
    TEST_ASSERT_EQUAL_UINT16(4990, vtxFrequency(7, 1));   // X1
    TEST_ASSERT_EQUAL_UINT16(6100, vtxFrequency(9, 8));   // G8
    TEST_ASSERT_EQUAL_UINT16(5613, vtxFrequency(10, 8));  // S8
    TEST_ASSERT_EQUAL_UINT16(0, vtxFrequency(11, 1));
    TEST_ASSERT_EQUAL_UINT16(0, vtxFrequency(1, 9));
    uint8_t band = 0, ch = 0;
    TEST_ASSERT_TRUE(vtxBandChannel(5658, band, ch));
    TEST_ASSERT_EQUAL_UINT8(5, band);
    TEST_ASSERT_EQUAL_UINT8(1, ch);
    TEST_ASSERT_FALSE(vtxBandChannel(5999, band, ch));
    TEST_ASSERT_TRUE(vtxBandCommonGoggles(6));    // L — Cobra X принимает
    TEST_ASSERT_FALSE(vtxBandCommonGoggles(7));   // X — нет
    TEST_ASSERT_EQUAL_UINT16(4000, dbmToMw(36));
    TEST_ASSERT_EQUAL_UINT16(25, dbmToMw(14));
}

void test_vtx_smartaudio_21_power_cap_and_pit()
{
    FakeVtx vtx;
    VtxController c(vtx);
    c.setProtocol(VtxProtocol::AUTO);
    uint32_t now = 0;
    spin(c, now, 300);
    TEST_ASSERT_TRUE(c.state().online);
    TEST_ASSERT_EQUAL(static_cast<int>(VtxProtocol::SMARTAUDIO), static_cast<int>(c.state().protocol));
    TEST_ASSERT_EQUAL_UINT8(21, c.state().version);
    TEST_ASSERT_EQUAL_UINT8(6, c.levelCount());            // таблица — от самого VTX
    TEST_ASSERT_EQUAL_UINT16(4000, c.levelMw(6));
    TEST_ASSERT_EQUAL_UINT16(400, c.levelMw(3));

    // R1 и самый сильный уровень, но потолок «в городе» 400 мВт
    VtxRequest r;
    r.band = 5;
    r.channel = 1;
    r.frequencyMhz = vtxFrequency(5, 1);
    r.powerLevel = 6;
    c.setMaxPowerMw(400);
    c.request(r);
    spin(c, now, 2000);
    TEST_ASSERT_EQUAL_UINT16(5658, vtx.dev.freq);
    TEST_ASSERT_FALSE(vtx.dev.userFreq);                       // A–R — номером канала
    TEST_ASSERT_EQUAL_UINT8(26, vtx.dev.dbm);                  // 400 мВт, не 4 Вт
    TEST_ASSERT_EQUAL_UINT16(400, c.state().powerMw);
    TEST_ASSERT_EQUAL_UINT8(3, c.effectiveLevel());

    // кнопкой на передатчике подняли до 4 Вт — прошивка опускает обратно
    vtx.dev.dbm = 36;
    spin(c, now, 2500);
    TEST_ASSERT_EQUAL_UINT8(26, vtx.dev.dbm);

    // за городом — без потолка
    c.setMaxPowerMw(0);
    spin(c, now, 2000);
    TEST_ASSERT_EQUAL_UINT8(36, vtx.dev.dbm);

    // PIT и обратно
    r.pit = true;
    c.request(r);
    spin(c, now, 2000);
    TEST_ASSERT_TRUE(vtx.dev.pit);
    TEST_ASSERT_TRUE(c.state().pit);
    r.pit = false;
    c.request(r);
    spin(c, now, 2000);
    TEST_ASSERT_FALSE(vtx.dev.pit);

    // X-полоса (4.9 ГГц) — номера канала у SmartAudio для неё нет: частотой
    r.band = 7;
    r.channel = 3;
    r.frequencyMhz = vtxFrequency(7, 3);
    c.request(r);
    spin(c, now, 2000);
    TEST_ASSERT_EQUAL_UINT16(5050, vtx.dev.freq);
    TEST_ASSERT_TRUE(vtx.dev.userFreq);
    TEST_ASSERT_EQUAL_UINT16(5050, c.state().frequencyMhz);

    // VTX CONTROL DISABLE — ничего не шлём
    const int framesBefore = vtx.dev.frames;
    r.control = false;
    r.powerLevel = 1;
    c.request(r);
    spin(c, now, 3000);
    TEST_ASSERT_EQUAL(framesBefore, vtx.dev.frames);
    TEST_ASSERT_EQUAL_UINT8(36, vtx.dev.dbm);
}

void test_vtx_smartaudio_v1_and_echo_on_the_wire()
{
    FakeVtx vtx;
    vtx.dev.saVersion = 1;
    vtx.echo = true;
    VtxController c(vtx);
    c.setProtocol(VtxProtocol::SMARTAUDIO);
    uint32_t now = 0;
    spin(c, now, 300);
    TEST_ASSERT_TRUE(c.state().online);
    TEST_ASSERT_EQUAL_UINT8(1, c.state().version);
    TEST_ASSERT_EQUAL_UINT8(4, c.levelCount());   // 25, 200, 500, 800
    VtxRequest r;
    r.band = 1;
    r.channel = 4;
    r.frequencyMhz = vtxFrequency(1, 4);
    r.powerLevel = 3;
    c.request(r);
    spin(c, now, 3000);
    TEST_ASSERT_EQUAL_UINT16(5805, vtx.dev.freq);
    TEST_ASSERT_EQUAL_UINT8(2, vtx.dev.powerIndex);   // 500 мВт — значение 25 у v1
    TEST_ASSERT_EQUAL_UINT16(500, c.state().powerMw);
}

void test_vtx_auto_finds_tramp_and_offline_without_vtx()
{
    FakeVtx vtx;
    vtx.dev.kind = VtxEmulator::TRAMP;
    vtx.dev.trampMax = 1600;
    VtxController c(vtx);
    c.setProtocol(VtxProtocol::AUTO);
    uint32_t now = 0;
    spin(c, now, 300);
    TEST_ASSERT_FALSE(c.state().online);   // сначала пробует SmartAudio
    spin(c, now, 1500);
    TEST_ASSERT_TRUE(c.state().online);
    TEST_ASSERT_EQUAL(static_cast<int>(VtxProtocol::TRAMP), static_cast<int>(c.state().protocol));
    TEST_ASSERT_EQUAL_UINT8(8, c.levelCount());   // 25 … 1600: не выше, чем умеет
    TEST_ASSERT_EQUAL_UINT16(1600, c.levelMw(8));
    VtxRequest r;
    r.band = 4;
    r.channel = 2;
    r.frequencyMhz = vtxFrequency(4, 2);
    r.powerLevel = 8;
    c.setMaxPowerMw(600);
    c.request(r);
    spin(c, now, 4000);
    TEST_ASSERT_EQUAL_UINT16(5760, vtx.dev.freq);
    TEST_ASSERT_EQUAL_UINT16(600, vtx.dev.trampMw);
    TEST_ASSERT_EQUAL_UINT16(600, c.state().powerMw);
    r.pit = true;
    c.request(r);
    spin(c, now, 3000);
    TEST_ASSERT_TRUE(vtx.dev.pit);

    // передатчика нет — не в сети, но и не виснет, пробует дальше
    FakeVtx none;
    none.dev.kind = VtxEmulator::ABSENT;
    VtxController d(none);
    d.setProtocol(VtxProtocol::AUTO);
    spin(d, now, 5000);
    TEST_ASSERT_FALSE(d.state().online);
    TEST_ASSERT_EQUAL_UINT8(0, d.levelCount());
    // NONE — порт не трогается
    FakeVtx untouched;
    VtxController e(untouched);
    e.setProtocol(VtxProtocol::NONE);
    spin(e, now, 1000);
    TEST_ASSERT_EQUAL_UINT32(0, untouched.baud);
}

void test_vtx_ranges_from_switches()
{
    RcConfig c;
    char err[96];
    // мощность с трёхпозиционного AUX3: вверх 2, вниз 6; полоса R — с AUX4
    TEST_ASSERT_TRUE(c.parseVtx("0 2 0 0 2 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_TRUE(c.parseVtx("1 2 0 0 6 1700 2100", 10, 12, err, sizeof(err)));
    TEST_ASSERT_TRUE(c.parseVtx("2 3 5 3 0 1500 2100", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("10 2 0 0 2 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("0 9 0 0 2 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("0 2 11 0 2 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("0 2 0 9 2 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("0 2 0 0 13 900 1300", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.parseVtx("0 2 0 0 2 900", 10, 12, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.isDefault());
    char row[48];
    RcConfig::formatVtx(1, c.vtx(1), row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("vtx 1 2 0 0 6 1700 2100", row);

    RxInput in;
    in.configure(c, 885, 2115);
    uint16_t ch[10] = { 1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000 };
    in.read(ch, 10, true);
    VtxSelection sel = in.vtxSelection();
    TEST_ASSERT_EQUAL_UINT8(2, sel.power);
    TEST_ASSERT_EQUAL_UINT8(0, sel.band);
    ch[6] = 2000;   // AUX3 вниз
    ch[7] = 1800;   // AUX4 — полоса R, канал 3
    in.read(ch, 10, true);
    sel = in.vtxSelection();
    TEST_ASSERT_EQUAL_UINT8(6, sel.power);
    TEST_ASSERT_EQUAL_UINT8(5, sel.band);
    TEST_ASSERT_EQUAL_UINT8(3, sel.channel);
    ch[6] = 1500;   // середина — ни одна строка мощности
    in.read(ch, 10, true);
    TEST_ASSERT_EQUAL_UINT8(0, in.vtxSelection().power);

    // во флеш и обратно; старая запись (без строк vtx) читается
    uint8_t blob[RcConfig::STORE_MAX];
    const size_t n = c.serialize(blob, sizeof(blob));
    RcConfig d;
    TEST_ASSERT_TRUE(d.deserialize(blob, n));
    TEST_ASSERT_EQUAL_UINT8(6, d.vtx(1).power);
    TEST_ASSERT_EQUAL_UINT16(1500, d.vtx(2).startUs);
    TEST_ASSERT_TRUE(d.deserialize(blob, n - (1 + 3 * 7)));   // обрезано до таблицы aux
    TEST_ASSERT_FALSE(d.anyVtx());

    // USER1–USER4, VTX PIT MODE и VTX CONTROL DISABLE — действуют
    TEST_ASSERT_TRUE(findBox(BOX_USER1)->works);
    TEST_ASSERT_TRUE(findBox(BOX_USER4)->works);
    TEST_ASSERT_TRUE(findBox(BOX_VTX_PIT_MODE)->works);
    TEST_ASSERT_TRUE(findBox(BOX_VTX_CONTROL_DISABLE)->works);
}

void test_cli_vtx_and_params()
{
    CopterParams& p = five5Params();
    TEST_ASSERT_EQUAL_FLOAT(5.0f, p.value(PARAM_VTX_BAND));   // R1, самый слабый, без потолка
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_VTX_CHANNEL));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_VTX_POWER));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_VTX_MAX_POWER_MW));
    TEST_ASSERT_EQUAL_STRING("vtx", paramGroupName(paramInfo(PARAM_VTX_POWER).group));
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("vtx");
    TEST_ASSERT_TRUE(has(port.take(), "# строк vtx нет"));
    cli.execute("vtx 0 2 0 0 6 1700 2100");
    TEST_ASSERT_TRUE(has(port.take(), "vtx 0 2 0 0 6 1700 2100\r\n"));
    cli.execute("vtx 0 2 0 0 99 1700 2100");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: полоса 0-10, канал 0-8, мощность 0-12"));
    cli.execute("set vtx_max_power_mw = 400");
    port.take();
    cli.execute("diff");
    const std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "\r\n# vtx\r\nvtx 0 2 0 0 6 1700 2100\r\n\r\n# master\r\nset vtx_max_power_mw = 400\r\n"),
                             out.c_str());
    char err[96];
    TEST_ASSERT_TRUE(p.parse(PARAM_VTX_PROTOCOL, 0, "smartaudio", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_VTX_PROTOCOL, 0, "msp", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_VTX_LOW_POWER_DISARM, 0, "until_first_arm", err, sizeof(err)));
    cli.execute("defaults nosave");
    TEST_ASSERT_FALSE(p.rc().anyVtx());
    cli.execute("exit");
}

// ---- 121/122: подстройки в полёте (adjrange) ----

void test_adjrange_table_parse_and_store()
{
    AdjRangeTable t;
    char err[96];
    TEST_ASSERT_FALSE(t.any());
    TEST_ASSERT_TRUE(t.parse("0 0 1 1700 2100 18 2 0 0", 6, err, sizeof(err)));     // ROLL P шагом с AUX3
    TEST_ASSERT_TRUE(t.parse("29 0 0 900 2100 12 3 0 0", 6, err, sizeof(err)));     // RATE PROFILE
    TEST_ASSERT_TRUE(t.parse("5 0 1 1310 1690 15 2 40 20", 6, err, sizeof(err)));   // вниз к шагу 25 мкс
    TEST_ASSERT_EQUAL_UINT16(1300, t.range(5).startUs);
    TEST_ASSERT_EQUAL_UINT16(1675, t.range(5).endUs);
    TEST_ASSERT_FALSE(t.parse("30 0 1 1700 2100 18 2 0 0", 6, err, sizeof(err)));   // № строки
    TEST_ASSERT_FALSE(t.parse("0 0 6 1700 2100 18 2 0 0", 6, err, sizeof(err)));    // канала нет
    TEST_ASSERT_FALSE(t.parse("0 0 1 800 2100 18 2 0 0", 6, err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("0 0 1 1700 2100 37 2 0 0", 6, err, sizeof(err)));    // функции нет
    TEST_ASSERT_FALSE(t.parse("0 0 1 1700 2100 18 2 0 2001", 6, err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("0 0 1 1700 2100 18 2 0", 6, err, sizeof(err)));
    char row[64];
    AdjRangeTable::format(5, t.range(5), row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("adjrange 5 0 1 1300 1675 15 2 40 20", row);

    uint8_t blob[AdjRangeTable::STORE_MAX];
    const size_t n = t.serialize(blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT32(2 + 3 * AdjRangeTable::ROW_BYTES, n);
    AdjRangeTable d;
    TEST_ASSERT_TRUE(d.deserialize(blob, n));
    TEST_ASSERT_EQUAL_UINT8(ADJ_RATE_PROFILE, d.range(29).function);
    TEST_ASSERT_EQUAL_UINT16(40, d.range(5).center);
    TEST_ASSERT_EQUAL_UINT16(20, d.range(5).scale);
    TEST_ASSERT_EQUAL_UINT8(2, d.range(0).adjChannel);
    blob[0] = 9;   // не та версия — пусто
    TEST_ASSERT_FALSE(d.deserialize(blob, n));
    TEST_ASSERT_FALSE(d.any());
    TEST_ASSERT_TRUE(t.parse("0 0 0 900 900 0 0 0 0", 6, err, sizeof(err)));        // стереть строку
    TEST_ASSERT_FALSE(t.range(0).used());
}

void test_adjrange_step_absolute_and_profiles()
{
    CopterParams& p = five5Params();
    AdjRangeTable& t = p.adjRanges();
    char err[96];
    const uint8_t AUX = 6;
    TEST_ASSERT_TRUE(t.parse("0 0 0 1700 2100 18 1 0 0", AUX, err, sizeof(err)));    // AUX1 вверх: ROLL P шагом с AUX2
    TEST_ASSERT_TRUE(t.parse("1 0 5 1700 2100 9 2 77 20", AUX, err, sizeof(err)));   // AUX6 вверх: YAW P = 77 ± 20 с AUX3
    TEST_ASSERT_TRUE(t.parse("2 0 0 900 2100 12 3 0 0", AUX, err, sizeof(err)));     // RATE PROFILE на AUX4 — всегда
    TEST_ASSERT_TRUE(t.parse("3 0 4 1700 2100 36 3 0 0", AUX, err, sizeof(err)));    // PID PROFILE тем же AUX4, пока AUX5 вверх
    TEST_ASSERT_TRUE(t.parse("4 0 0 900 2100 29 1 0 0", AUX, err, sizeof(err)));     // PID AUDIO — у нас нет, молчит
    InflightAdjuster a;
    uint16_t aux[AUX] = { 1000, 1500, 1500, 1000, 1000, 1000 };
    const float p0 = p.value(PARAM_P_ROLL);
    uint32_t now = 1000;
    InflightAdjuster::Event ev = a.update(t, p, aux, AUX, true, now);
    TEST_ASSERT_FALSE(ev.shown);   // профиль на AUX4 внизу — первый, он и стоит
    aux[1] = 2000;                 // крутилка вверх, но строка не включена
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_FALSE(ev.shown);
    TEST_ASSERT_EQUAL_FLOAT(p0, p.value(PARAM_P_ROLL));

    // шагом: сразу +1, держат — ещё через 0.5 с, середина — снова сразу
    aux[0] = 2000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_TRUE(ev.shown && ev.changed && !ev.profile);
    TEST_ASSERT_EQUAL_UINT8(ADJ_ROLL_P, ev.function);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(p0) + 1, ev.value);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1, p.value(PARAM_P_ROLL));
    ev = a.update(t, p, aux, AUX, true, now += 100);
    TEST_ASSERT_FALSE(ev.shown);
    ev = a.update(t, p, aux, AUX, true, now += 400);
    TEST_ASSERT_TRUE(ev.changed);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 2, p.value(PARAM_P_ROLL));
    aux[1] = 1500;
    TEST_ASSERT_FALSE(a.update(t, p, aux, AUX, true, now += 10).shown);
    aux[1] = 1000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1, p.value(PARAM_P_ROLL));
    // в границе: показать, но не менять
    const float pMax = paramInfo(PARAM_P_ROLL).max;
    TEST_ASSERT_TRUE(p.setValue(PARAM_P_ROLL, p.activeSlot(PARAM_P_ROLL), pMax));
    aux[1] = 1500;
    a.update(t, p, aux, AUX, true, now += 10);
    aux[1] = 2000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_TRUE(ev.shown && !ev.changed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(pMax), ev.value);
    aux[0] = 1000;
    aux[1] = 1500;

    // абсолютно: центр 77, ± 20 по краям
    aux[5] = 2000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_TRUE(ev.changed);
    TEST_ASSERT_EQUAL_UINT8(ADJ_YAW_P, ev.function);
    TEST_ASSERT_EQUAL_FLOAT(77.0f, p.value(pidParam(2, PidTerm::P)));
    aux[2] = 2000;
    a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_EQUAL_FLOAT(97.0f, p.value(pidParam(2, PidTerm::P)));
    aux[2] = 1250;
    a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_EQUAL_FLOAT(67.0f, p.value(pidParam(2, PidTerm::P)));
    TEST_ASSERT_FALSE(a.update(t, p, aux, AUX, true, now += 10).shown);   // ручку не трогали
    TEST_ASSERT_EQUAL_INT(57, InflightAdjuster::absoluteValue(t.range(1), 900));   // за краем — как край
    aux[5] = 1000;

    // профили: три положения тумблера
    TEST_ASSERT_EQUAL_UINT8(0, InflightAdjuster::selectPosition(1000));
    TEST_ASSERT_EQUAL_UINT8(1, InflightAdjuster::selectPosition(1500));
    TEST_ASSERT_EQUAL_UINT8(2, InflightAdjuster::selectPosition(2000));
    aux[3] = 2000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_TRUE(ev.changed && ev.profile);
    TEST_ASSERT_EQUAL_UINT8(ADJ_RATE_PROFILE, ev.function);
    TEST_ASSERT_EQUAL_INT(3, ev.value);
    TEST_ASSERT_EQUAL_UINT8(2, p.rateProfile());
    aux[3] = 1500;
    aux[4] = 2000;
    ev = a.update(t, p, aux, AUX, true, now += 10);
    TEST_ASSERT_EQUAL_UINT8(1, p.rateProfile());
    TEST_ASSERT_EQUAL_UINT8(1, p.pidProfile());
    TEST_ASSERT_EQUAL_UINT8(ADJ_PID_PROFILE, ev.function);
    TEST_ASSERT_EQUAL_INT(2, ev.value);
    // без связи (CLI, меню) — ничего
    aux[3] = 1000;
    TEST_ASSERT_FALSE(a.update(t, p, aux, AUX, false, now += 10).shown);
    TEST_ASSERT_EQUAL_UINT8(1, p.rateProfile());
    TEST_ASSERT_EQUAL_UINT8(1, p.pidProfile());
}

void test_cli_adjrange_diff_and_flash()
{
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("adjrange");
    TEST_ASSERT_TRUE(has(port.take(), "# подстроек нет"));
    cli.execute("adjrange 0 0 1 1700 2100 18 2 0 0");
    TEST_ASSERT_TRUE(has(port.take(), "adjrange 0 0 1 1700 2100 18 2 0 0\r\n"));
    cli.execute("adjrange 0 0 1 1700 2100 99 2 0 0");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: функция 0-36"));
    cli.execute("adjrange help");
    const std::string help = port.take();
    TEST_ASSERT_TRUE(has(help, "36 PID PROFILE (тумблер на 3 положения)\r\n"));
    TEST_ASSERT_TRUE(has(help, "29 PID AUDIO (нет)\r\n"));
    cli.execute("adjrange");
    TEST_ASSERT_TRUE(has(port.take(), "adjrange 0 0 1 1700 2100 18 2 0 0  # ROLL P\r\n"));
    cli.execute("diff");
    const std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "\r\n# adjrange\r\nadjrange 0 0 1 1700 2100 18 2 0 0\r\n"), out.c_str());

    RamFlash flash;
    KeyValueStore kv(flash);
    TEST_ASSERT_TRUE(p.save(kv));
    CopterParams r;
    r.load(kv);   // false — обычных настроек нет, таблица читается всё равно
    TEST_ASSERT_EQUAL_UINT8(ADJ_ROLL_P, r.adjRanges().range(0).function);
    cli.execute("defaults nosave");
    TEST_ASSERT_FALSE(p.adjRanges().any());
    TEST_ASSERT_TRUE(p.save(kv));   // пусто — ключ стёрт
    r.load(kv);
    TEST_ASSERT_FALSE(r.adjRanges().any());
    cli.execute("exit");
}

// ---- 155: LED-лента WS2812 ----

void test_led_parse_format_like_bf()
{
    using namespace copter::led;
    LedConfig c;
    char err[96] = {};
    TEST_ASSERT_TRUE(parseLed("7,0:N:FB:2", c, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(7, c.x);
    TEST_ASSERT_EQUAL_UINT8(DIR_N, c.directions);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(Function::FLIGHT_MODE), static_cast<uint8_t>(c.function));
    TEST_ASSERT_EQUAL_UINT8(OV_BLINK, c.overlays);
    char out[40];
    formatLed(c, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("7,0:N:FB:2", out);
    // функция не первой буквой, надстройки в любом порядке — как в BF
    TEST_ASSERT_TRUE(parseLed("15,15:ESWD:WIA:13", c, err, sizeof(err)));
    formatLed(c, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("15,15:ESWD:AIW:13", out);
    TEST_ASSERT_TRUE(parseLed("0,0::C:0", c, err, sizeof(err)));
    TEST_ASSERT_FALSE(c.used());
    TEST_ASSERT_FALSE(parseLed("16,0::C:0", c, err, sizeof(err)));
    TEST_ASSERT_FALSE(parseLed("1,1:Q:C:0", c, err, sizeof(err)));
    TEST_ASSERT_FALSE(parseLed("1,1::CF:0", c, err, sizeof(err)));   // две функции
    TEST_ASSERT_FALSE(parseLed("1,1::C:16", c, err, sizeof(err)));
    // число для Studio ("@led") — то же, что packLed в core/ledStrip.ts
    TEST_ASSERT_TRUE(parseLed("15,15:NESWUD:RTYOBVIW:15", c, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT32(15u | (15u << 4) | (63u << 8) | (6u << 14) | (127u << 17) | (15u << 24), packLed(c));
}

void test_led_hsv_like_bf()
{
    using namespace copter::led;
    TEST_ASSERT_TRUE(toRgb(defaultColor(RED)) == (Rgb{ 255, 0, 0 }));
    TEST_ASSERT_TRUE(toRgb(defaultColor(GREEN)) == (Rgb{ 0, 255, 0 }));
    TEST_ASSERT_TRUE(toRgb(defaultColor(BLUE)) == (Rgb{ 0, 0, 255 }));
    TEST_ASSERT_TRUE(toRgb(defaultColor(WHITE)) == (Rgb{ 255, 255, 255 }));   // s = 255 — белый, как в BF
    TEST_ASSERT_TRUE(toRgb(defaultColor(BLACK)) == (Rgb{ 0, 0, 0 }));
    const Rgb y = toRgb(defaultColor(YELLOW));
    TEST_ASSERT_EQUAL_UINT8(255, y.r);
    TEST_ASSERT_EQUAL_UINT8(255, y.g);
    TEST_ASSERT_EQUAL_UINT8(0, y.b);
}

void test_led_render_status()
{
    using namespace copter::led;
    LedStripConfig cfg;
    char err[96];
    TEST_ASSERT_TRUE(cfg.parseLedCommand("0 0,0:N:F:0", err, sizeof(err)));
    TEST_ASSERT_TRUE(cfg.parseLedCommand("1 1,0::A:0", err, sizeof(err)));
    TEST_ASSERT_TRUE(cfg.parseLedCommand("2 2,0::L:0", err, sizeof(err)));
    TEST_ASSERT_TRUE(cfg.parseLedCommand("4 4,0::C:10", err, sizeof(err)));   // 3 — пустой, тёмный
    TEST_ASSERT_EQUAL_UINT8(5, cfg.count());
    Settings s;
    Inputs in;
    in.mode = LedMode::ANGLE;
    in.batteryPercent = 100;
    Renderer r;
    Rgb out[MAX_LEDS];
    TEST_ASSERT_EQUAL_UINT8(5, r.render(cfg, s, in, 0, out));
    TEST_ASSERT_TRUE(out[0] == toRgb(defaultColor(CYAN)));    // ANGLE, нос — голубой
    TEST_ASSERT_TRUE(out[1] == toRgb(defaultColor(GREEN)));   // нет ARM — зелёный
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(GREEN)));   // батарея полная — зелёный
    TEST_ASSERT_TRUE(out[3] == Rgb());
    TEST_ASSERT_TRUE(out[4] == toRgb(defaultColor(BLUE)));
    in.armed = true;
    in.batteryPercent = 0;
    in.mode = LedMode::ORIENTATION;
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[0] == toRgb(defaultColor(WHITE)));   // ACRO, нос — белый
    TEST_ASSERT_TRUE(out[1] == toRgb(defaultColor(BLUE)));    // ARM — синий
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(RED)));     // батарея пустая — красный
    // mode_color меняет цвет режима, color — палитру
    TEST_ASSERT_TRUE(cfg.parseModeCommand("0 0 2", err, sizeof(err)));
    TEST_ASSERT_TRUE(cfg.parseColorCommand("10 0,0,128", err, sizeof(err)));
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[0] == toRgb(defaultColor(RED)));
    TEST_ASSERT_TRUE(out[4] == (Rgb{ 128, 0, 0 }));
    // яркость 50 % и LEDLOW
    s.brightness = 50;
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_EQUAL_UINT8(64, out[1].r);   // ARM — цвет 10, его перекрасили в 0,0,128
    in.ledLow = true;
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[1] == Rgb());
}

void test_led_overlays_and_profiles()
{
    using namespace copter::led;
    LedStripConfig cfg;
    char err[96];
    TEST_ASSERT_TRUE(cfg.parseLedCommand("0 0,0::CB:2", err, sizeof(err)));    // мигает красным
    TEST_ASSERT_TRUE(cfg.parseLedCommand("1 0,0:E:CI:6", err, sizeof(err)));   // поворотник вправо
    TEST_ASSERT_TRUE(cfg.parseLedCommand("2 0,0::CW:6", err, sizeof(err)));    // тревоги
    Settings s;
    Inputs in;
    Renderer r;
    Rgb out[MAX_LEDS];
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[0] == toRgb(defaultColor(RED)));
    TEST_ASSERT_TRUE(out[1] == toRgb(defaultColor(GREEN)));
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(GREEN)));
    r.render(cfg, s, in, 300, out);   // вторая половина мигания — фон (чёрный)
    TEST_ASSERT_TRUE(out[0] == Rgb());
    in.roll = 0.8f;
    in.failsafe = true;
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[1] == toRgb(defaultColor(ORANGE)));
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(LIGHT_BLUE)));
    in.failsafe = false;
    in.armBlocked = true;
    r.render(cfg, s, in, 0, out);
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(YELLOW)));
    // профили RACE и BEACON — вся лента одним цветом
    s.profile = Profile::RACE;
    r.render(cfg, s, in, 0, out);
    for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(out[i] == toRgb(defaultColor(ORANGE)));
    s.profile = Profile::BEACON;
    r.render(cfg, s, in, 100, out);
    TEST_ASSERT_TRUE(out[0] == toRgb(defaultColor(WHITE)));
    r.render(cfg, s, in, 300, out);   // 50 % от 500 мс
    TEST_ASSERT_TRUE(out[0] == Rgb());
    s.beaconArmedOnly = true;
    r.render(cfg, s, in, 100, out);
    TEST_ASSERT_TRUE(out[0] == Rgb());
    // вспышка с пищалкой — поверх всего
    s.visualBeeper = true;
    in.beeper = true;
    r.render(cfg, s, in, 300, out);
    TEST_ASSERT_TRUE(out[2] == toRgb(defaultColor(WHITE)));
}

void test_led_ws2812_encode()
{
    using namespace copter::led;
    const Ticks t = ticksFor(84000000u);   // TIM2..5 у F405
    TEST_ASSERT_EQUAL_UINT16(105, t.period);
    TEST_ASSERT_TRUE(t.zero * 1000u / 84u > 300 && t.zero * 1000u / 84u < 450);    // ~0.4 мкс
    TEST_ASSERT_TRUE(t.one * 1000u / 84u > 700 && t.one * 1000u / 84u < 900);      // ~0.8 мкс
    const Rgb leds[2] = { Rgb{ 0xFF, 0x00, 0x01 }, Rgb{ 0, 0x80, 0 } };
    uint32_t buf[100] = {};
    TEST_ASSERT_EQUAL(50, static_cast<int>(encode(leds, 2, ColorOrder::GRB, t, buf, 100)));
    // GRB: сначала зелёный (0x00), потом красный (0xFF), синий (0x01), старший бит вперёд
    for (int i = 0; i < 8; ++i) TEST_ASSERT_EQUAL_UINT32(t.zero, buf[i]);
    for (int i = 8; i < 16; ++i) TEST_ASSERT_EQUAL_UINT32(t.one, buf[i]);
    TEST_ASSERT_EQUAL_UINT32(t.zero, buf[16]);
    TEST_ASSERT_EQUAL_UINT32(t.one, buf[23]);
    TEST_ASSERT_EQUAL_UINT32(t.one, buf[24]);   // второй: G = 0x80
    TEST_ASSERT_EQUAL_UINT32(0, buf[48]);
    TEST_ASSERT_EQUAL_UINT32(0, buf[49]);
    encode(leds, 1, ColorOrder::RGB, t, buf, 100);
    TEST_ASSERT_EQUAL_UINT32(t.one, buf[0]);    // RGB: красный первым
    TEST_ASSERT_EQUAL(2 * 32 + 2, static_cast<int>(encode(leds, 2, ColorOrder::GRBW, t, buf, 100)));
    TEST_ASSERT_EQUAL_UINT8(3, ledsFit(100, ColorOrder::GRBW));
    TEST_ASSERT_EQUAL(3 * 32 + 2, static_cast<int>(encode(leds, 5, ColorOrder::GRBW, t, buf, 100)));   // не больше буфера
}

void test_cli_led_diff_and_flash()
{
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("led 0 7,0:N:FB:2");
    TEST_ASSERT_TRUE(has(port.take(), "led 0 7,0:N:FB:2\r\n"));
    cli.execute("led 1 99,0::C:0");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: x и y"));
    cli.execute("color 15 200,0,64");
    TEST_ASSERT_TRUE(has(port.take(), "color 15 200,0,64\r\n"));
    cli.execute("mode_color 6 1 12");
    TEST_ASSERT_TRUE(has(port.take(), "mode_color 6 1 12\r\n"));
    cli.execute("mode_color 6 9 12");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА"));
    cli.execute("set ledstrip_profile = RACE");
    port.take();
    cli.execute("diff");
    const std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "\r\n# led\r\nled 0 7,0:N:FB:2\r\n"), out.c_str());
    TEST_ASSERT_TRUE(has(out, "\r\n# color\r\ncolor 15 200,0,64\r\n"));
    TEST_ASSERT_TRUE(has(out, "\r\n# mode_color\r\nmode_color 6 1 12\r\n"));
    TEST_ASSERT_FALSE(has(out, "led 1 "));
    TEST_ASSERT_TRUE(has(out, "set ledstrip_profile = RACE"));

    RamFlash flash;
    KeyValueStore kv(flash);
    TEST_ASSERT_TRUE(p.save(kv));
    CopterParams r;
    r.load(kv);
    char row[48];
    r.ledStrip().formatLedRow(0, row, sizeof(row));
    TEST_ASSERT_EQUAL_STRING("led 0 7,0:N:FB:2", row);
    TEST_ASSERT_EQUAL_UINT16(200, r.ledStrip().color(15).h);
    TEST_ASSERT_EQUAL_UINT8(12, r.ledStrip().specialColor(copter::led::SC_ARMED));
    // diff BF переносится строками led/color/mode_color, а не пропускается
    cli.execute("batch start");
    cli.execute("led 3 3,3:S:AT:0");
    cli.execute("batch end");
    TEST_ASSERT_FALSE(has(port.take(), "# пропущено: led"));
    TEST_ASSERT_EQUAL_UINT8(4, p.ledStrip().count());
    cli.execute("defaults nosave");
    TEST_ASSERT_TRUE(p.ledStrip().isDefault());
    TEST_ASSERT_TRUE(p.save(kv));
    r.load(kv);
    TEST_ASSERT_TRUE(r.ledStrip().isDefault());
    cli.execute("exit");
}

// ---- дом по GPS и телеметрия CRSF ----

namespace
{
    GpsFix fixAt(double lat, double lon, uint8_t sats = 12)
    {
        GpsFix f;
        f.valid = true;
        f.satellites = sats;
        f.latitude = lat;
        f.longitude = lon;
        f.altitudeM = 150.0f;
        return f;
    }
}

void test_gps_home_distance_and_direction()
{
    GpsHome h;
    h.setMinimumSats(8);
    const double lat0 = 55.75, lon0 = 37.61;
    h.update(fixAt(lat0, lon0), false);
    TEST_ASSERT_FALSE(h.hasHome());   // дом — при ARM
    h.update(fixAt(lat0, lon0, 6), true);
    TEST_ASSERT_FALSE(h.hasHome());   // спутников мало
    h.update(fixAt(lat0, lon0), true);
    TEST_ASSERT_TRUE(h.hasHome());
    TEST_ASSERT_TRUE(h.homeSetInFlight());   // фиксы были и до него — поставлен уже заармленным

    // 100 м на север: дом — на юге (180°)
    const double dLat = 100.0 / 6371000.0 * 180.0 / 3.14159265358979;
    h.update(fixAt(lat0 + dLat, lon0), true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, h.distanceM());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 180.0f, h.bearingHomeDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 180.0f, fabsf(h.relativeHomeDeg(0.0f)));   // нос на север — дом за спиной
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, h.relativeHomeDeg(180.0f));          // нос на юг — дом прямо

    // 200 м на восток от дома: дом — на западе (270°)
    const double dLon = 200.0 / (6371000.0 * cos(lat0 * 3.14159265358979 / 180.0)) * 180.0 / 3.14159265358979;
    h.update(fixAt(lat0, lon0 + dLon), true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 200.0f, h.distanceM());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 270.0f, h.bearingHomeDeg());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, -90.0f, h.relativeHomeDeg(0.0f));   // налево

    // DISARM дом не стирает; новый ARM — новый дом, сразу (фикс хороший)
    h.update(fixAt(lat0, lon0 + dLon), false);
    TEST_ASSERT_TRUE(h.hasHome());
    h.update(fixAt(lat0, lon0 + dLon), true);
    TEST_ASSERT_TRUE(h.hasHome());
    TEST_ASSERT_FALSE(h.homeSetInFlight());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, h.distanceM());
}

void test_gps_last_good_point()
{
    GpsHome h;
    TEST_ASSERT_FALSE(h.hasLastGood());
    TEST_ASSERT_FALSE(h.located().valid);
    h.update(fixAt(55.75, 37.61), true);
    GpsFix lost;   // перевернулся в траве: фикса нет, спутников 3
    lost.satellites = 3;
    lost.latitude = 0.0;
    h.update(lost, true);
    TEST_ASSERT_TRUE(h.hasLastGood());
    const GpsFix w = h.located();
    TEST_ASSERT_FALSE(w.valid);
    TEST_ASSERT_EQUAL_UINT8(3, w.satellites);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.speedMs);
    TEST_ASSERT_TRUE(fabs(w.latitude - 55.75) < 1e-9);
    TEST_ASSERT_TRUE(fabs(w.longitude - 37.61) < 1e-9);
    // фикс вернулся — снова текущий
    h.update(fixAt(55.76, 37.62), false);
    TEST_ASSERT_TRUE(h.located().valid);
    TEST_ASSERT_TRUE(fabs(h.located().latitude - 55.76) < 1e-9);
}

void test_osd_coordinates_after_fix_lost()
{
    CopterParams p;
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_GPS_LAT_POS, 0, static_cast<float>(osdPos(1, 3))));
    const OsdLayout l = osdLayoutFrom(p);
    OsdScreen s;
    s.setRows(13);
    OsdData d;
    d.armed = true;
    d.gpsPresent = true;
    d.latitude = 55.75;
    d.longitude = 37.61;
    auto row = [&s](uint8_t r) {
        std::string t;
        for (uint8_t c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(s.at(r, c));
        return t;
    };
    s.compose(d, l, nullptr);
    TEST_ASSERT_FALSE(has(row(3), "55.75"));   // ни фикса, ни последней точки
    d.gpsLastKnown = true;                       // фикс пропал — последняя точка видна
    d.blink = false;
    s.compose(d, l, nullptr);
    TEST_ASSERT_TRUE_MESSAGE(has(row(3), "55.7500000"), row(3).c_str());
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(3, 1));     // значок мигает
    d.blink = true;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::LAT, s.at(3, 1));
}

void test_crsf_telemetry_frames()
{
    CrsfTelemetryData d;
    d.volts = 25.2f;
    d.amps = 12.3f;
    d.mahDrawn = 1234;
    d.percentLeft = 69;
    uint8_t f[CrsfTelemetry::MAX_FRAME];

    // батарея: C8 0A 08 | 00 FC | 00 7B | 00 04 D2 | 45 | CRC
    uint8_t n = CrsfTelemetry::build(0, d, f);
    TEST_ASSERT_EQUAL_UINT8(12, n);
    const uint8_t battery[] = { 0xC8, 0x0A, 0x08, 0x00, 0xFC, 0x00, 0x7B, 0x00, 0x04, 0xD2, 0x45 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(battery, f, sizeof(battery));
    TEST_ASSERT_EQUAL_HEX8(crsfCrc(f + 2, 9), f[11]);

    // ориентация: тангаж 10° = 0.1745 рад -> 1745; крен −20° -> −3491; курс 270° -> −90° -> −15708
    d.pitchDeg = 10;
    d.rollDeg = -20;
    d.yawDeg = 270;
    n = CrsfTelemetry::build(1, d, f);
    TEST_ASSERT_EQUAL_UINT8(10, n);
    TEST_ASSERT_EQUAL_HEX8(0x1E, f[2]);
    TEST_ASSERT_EQUAL_INT16(1745, static_cast<int16_t>((f[3] << 8) | f[4]));
    TEST_ASSERT_EQUAL_INT16(-3491, static_cast<int16_t>((f[5] << 8) | f[6]));
    TEST_ASSERT_EQUAL_INT16(-15708, static_cast<int16_t>((f[7] << 8) | f[8]));

    // режим: строка с нулём; без ARM — «*», failsafe — «!FS!»
    CrsfTelemetry::modeName(d.mode, sizeof(d.mode), "ANGL", false, false);
    TEST_ASSERT_EQUAL_STRING("ANGL*", d.mode);
    n = CrsfTelemetry::build(2, d, f);
    TEST_ASSERT_EQUAL_UINT8(4 + 6, n);
    TEST_ASSERT_EQUAL_HEX8(0x21, f[2]);
    TEST_ASSERT_EQUAL_STRING("ANGL*", reinterpret_cast<const char*>(f + 3));
    CrsfTelemetry::modeName(d.mode, sizeof(d.mode), "ACRO", true, true);
    TEST_ASSERT_EQUAL_STRING("!FS!", d.mode);

    // вариометр: см/с
    d.climbMs = -1.5f;
    n = CrsfTelemetry::build(3, d, f);
    TEST_ASSERT_EQUAL_HEX8(0x07, f[2]);
    TEST_ASSERT_EQUAL_INT16(-150, static_cast<int16_t>((f[3] << 8) | f[4]));

    // GPS — только с фиксом
    TEST_ASSERT_EQUAL_UINT8(0, CrsfTelemetry::build(4, d, f));
    d.gps = true;
    d.latitude = 55.75;
    d.longitude = 37.61;
    d.speedMs = 10.0f;      // 36 км/ч -> 360
    d.courseDeg = 90.0f;    // 9000
    d.altitudeM = 150.0f;   // 1150
    d.satellites = 12;
    n = CrsfTelemetry::build(4, d, f);
    TEST_ASSERT_EQUAL_UINT8(19, n);
    TEST_ASSERT_EQUAL_HEX8(0x02, f[2]);
    TEST_ASSERT_EQUAL_INT32(557500000, static_cast<int32_t>((f[3] << 24) | (f[4] << 16) | (f[5] << 8) | f[6]));
    TEST_ASSERT_EQUAL_UINT16(360, static_cast<uint16_t>((f[11] << 8) | f[12]));
    TEST_ASSERT_EQUAL_UINT16(9000, static_cast<uint16_t>((f[13] << 8) | f[14]));
    TEST_ASSERT_EQUAL_UINT16(1150, static_cast<uint16_t>((f[15] << 8) | f[16]));
    TEST_ASSERT_EQUAL_UINT8(12, f[17]);
    TEST_ASSERT_EQUAL_HEX8(crsfCrc(f + 2, 16), f[18]);

    // по кругу: без GPS — четыре вида, пятый пропускается
    CrsfTelemetry t;
    d.gps = false;
    uint8_t types[8];
    for (int i = 0; i < 8; ++i)
    {
        TEST_ASSERT_TRUE(t.next(d, f) > 0);
        types[i] = f[2];
    }
    const uint8_t expected[8] = { 0x08, 0x1E, 0x21, 0x07, 0x08, 0x1E, 0x21, 0x07 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, types, 8);
}

// ---- сглаживание стиков и мёртвые зоны (copter/RcSmoothing.h) ----

void test_rc_smoothing_cutoff_follows_frame_rate()
{
    // как в BF: частота кадров × 1.5 / (1 + factor/10), не ниже 15 Гц
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 93.75f, RcSmoothing::autoCutoff(250.0f, 30));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 56.25f, RcSmoothing::autoCutoff(150.0f, 30));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 187.5f, RcSmoothing::autoCutoff(500.0f, 30));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, RcSmoothing::autoCutoff(30.0f, 30));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 125.0f, RcSmoothing::autoCutoff(250.0f, 20));

    RcSmoothing r;
    RcSmoothingSettings s;
    r.configure(s, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 93.75f, r.setpointCutoffHz());   // до измерения — 250 Гц
    r.track(1.0f / 150.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 150.0f, r.frameRateHz());
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 56.25f, r.setpointCutoffHz());
    r.track(1.0f / 155.0f);                                          // дрожь меньше 10 % — не пересчитывать
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 56.25f, r.setpointCutoffHz());
    s.setpointCutoffHz = 40;
    s.autoFactorThrottle = 60;
    r.configure(s, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT(40.0f, r.setpointCutoffHz());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 150.0f * 1.5f / 7.0f, r.throttleCutoffHz());

    // PT3: −3 дБ на срезе — синус 50 Гц через срез 50 Гц
    Pt3 f;
    f.configure(50.0f, 0.0001f);
    float peak = 0.0f;
    for (int i = 0; i < 20000; ++i)
    {
        const float y = f.apply(sinf(2.0f * PI_F * 50.0f * i * 0.0001f));
        if (i > 10000) peak = fmaxf(peak, fabsf(y));
    }
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.7071f, peak);

    // ступенька кадров: без сглаживания — ступенька, со сглаживанием — плавно
    RcSmoothingSettings off;
    off.enabled = false;
    RcSmoothing raw;
    raw.configure(off, 0.001f);
    float st[4] = { 0.5f, 0.0f, 0.0f, 0.3f };
    raw.apply(st);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, st[0]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, raw.setpointCutoffHz());
    RcSmoothing smooth;
    smooth.configure(RcSmoothingSettings(), 0.001f);
    float sm[4] = { 0.5f, 0.0f, 0.0f, 0.3f };
    smooth.apply(sm);
    TEST_ASSERT_TRUE(sm[0] > 0.0f && sm[0] < 0.25f);   // три PT1 по 184 Гц за 1 мс: 0.5 × 0.685³
}

void test_deadband_zeroes_center_and_keeps_full_stick()
{
    TEST_ASSERT_EQUAL_FLOAT(0.3f, applyDeadband(0.3f, 0));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, applyDeadband(0.015f, 10));       // 10 из 500 = 0.02
    TEST_ASSERT_EQUAL_FLOAT(0.0f, applyDeadband(-0.02f, 10));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, applyDeadband(1.0f, 10));          // упор — полный
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, applyDeadband(-1.0f, 32));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.49f / 0.98f, applyDeadband(0.51f, 10));

    // в контроллере: крен в мёртвой зоне — уставка ноль, рысканье — своя зона
    CopterSettings s;
    s.rcSmoothing.enabled = false;
    s.rcSmoothing.deadband = 10;
    s.rcSmoothing.yawDeadband = 50;
    RcSmoothing r;
    r.configure(s.rcSmoothing, 0.001f);
    float st[4] = { 0.015f, 0.05f, 0.08f, 0.5f };
    r.apply(st);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, st[0]);
    TEST_ASSERT_TRUE(st[1] > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, st[2]);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, st[3]);                            // газ — без зоны
}

// ---- OSD (copter/Osd.h, hal/Max7456.h) ----

void test_osd_arrows_and_warnings()
{
    TEST_ASSERT_EQUAL_HEX8(0x68, osdArrow(0.0f));     // вперёд — «север» шрифта
    TEST_ASSERT_EQUAL_HEX8(0x64, osdArrow(90.0f));    // направо
    TEST_ASSERT_EQUAL_HEX8(0x60, osdArrow(180.0f));   // назад
    TEST_ASSERT_EQUAL_HEX8(0x60, osdArrow(-180.0f));
    TEST_ASSERT_EQUAL_HEX8(0x6C, osdArrow(-90.0f));   // налево
    TEST_ASSERT_EQUAL_HEX8(0x67, osdArrow(20.0f));    // чуть правее — соседняя

    {
        // перед полётом (P08): одна строка до ARM, после ARM — пусто
        OsdData p;
        OsdScreen scr;
        scr.compose(p);
        char row[OsdScreen::COLS + 1] = {};
        auto line = [&](uint8_t y, uint8_t x, uint8_t len) {
            for (uint8_t i = 0; i < len; ++i) row[i] = static_cast<char>(scr.at(y, static_cast<uint8_t>(x + i)));
            row[len] = 0;
            return row;
        };
        TEST_ASSERT_EQUAL_STRING("BATT OK  RX OK", line(8, 1, 14));
        p.batteryNotFull = true;
        p.gpsPresent = true;
        p.linkLost = true;
        scr.compose(p);
        TEST_ASSERT_EQUAL_STRING("NOT FULL  GPS WAIT  NO RADIO", line(8, 1, 28));
        p.batteryState = 3;
        p.gpsFix = true;
        p.linkLost = false;
        scr.compose(p);
        TEST_ASSERT_EQUAL_STRING("BATT LOW  GPS OK  RX OK", line(8, 1, 23));
        p.armed = true;
        scr.compose(p);
        TEST_ASSERT_EQUAL_STRING("                       ", line(8, 1, 23));
    }

    OsdData d;
    d.armed = true;
    TEST_ASSERT_NULL(OsdScreen::warningText(d));
    d.batteryState = 2;
    TEST_ASSERT_EQUAL_STRING("LOW BATTERY", OsdScreen::warningText(d));
    d.batteryState = 3;
    TEST_ASSERT_EQUAL_STRING("BATT CRITICAL", OsdScreen::warningText(d));
    d.linkLost = true;
    TEST_ASSERT_EQUAL_STRING("RXLOSS", OsdScreen::warningText(d));
    d.failsafe = true;
    TEST_ASSERT_EQUAL_STRING("FAILSAFE", OsdScreen::warningText(d));
    d.rescueAbort = true;   // возврат не удался — садится на месте
    TEST_ASSERT_EQUAL_STRING("RESCUE FAIL", OsdScreen::warningText(d));
    // GPS Rescue летит домой — в строке режима RESC вместо !FS!
    OsdScreen rs;
    OsdData r;
    r.armed = true;
    r.failsafe = true;
    r.rescue = true;
    rs.compose(r);
    char top[OsdScreen::COLS + 1] = {};
    for (uint8_t c = 0; c < OsdScreen::COLS; ++c) top[c] = static_cast<char>(rs.at(0, c));
    TEST_ASSERT_NOT_NULL(strstr(top, "RESC"));
    TEST_ASSERT_NULL(strstr(top, "!FS!"));
    OsdData ground;
    ground.armed = false;
    TEST_ASSERT_EQUAL_STRING("DISARMED", OsdScreen::warningText(ground));
    ground.armBlock = "THROTTLE";
    TEST_ASSERT_EQUAL_STRING("THROTTLE", OsdScreen::warningText(ground));
}

void test_osd_screen_layout()
{
    OsdScreen s;
    s.setRows(16);
    OsdData d;
    d.armed = true;
    d.mode = "ANGL";
    d.linkQuality = 100;
    d.volts = 25.2f;
    d.cellVolts = 4.2f;
    d.hasCurrent = true;
    d.amps = 12.3f;
    d.mahDrawn = 1234;
    d.flightSeconds = 133;
    d.altitudeM = 12.4f;
    d.gpsPresent = true;
    d.satellites = 12;
    d.home = true;
    d.homeDistanceM = 1260;
    d.homeRelativeDeg = 90;
    d.vtxMw = 400;
    s.compose(d);
    auto row = [&s](uint8_t r) {
        std::string t;
        for (uint8_t c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(s.at(r, c));
        return t;
    };
    TEST_ASSERT_EQUAL_HEX8(osdsym::LINK_QUALITY, s.at(0, 1));
    TEST_ASSERT_TRUE(has(row(0), "100"));
    TEST_ASSERT_TRUE(has(row(0), "ANGL"));
    TEST_ASSERT_EQUAL_HEX8(osdsym::SAT_L, s.at(0, 24));
    TEST_ASSERT_TRUE(has(row(0), "12"));
    TEST_ASSERT_TRUE(has(row(1), "400MW"));
    TEST_ASSERT_EQUAL_HEX8(osdsym::CROSSHAIR, s.at(6, 14));
    TEST_ASSERT_EQUAL_HEX8(osdArrow(90), s.at(11, 1));
    TEST_ASSERT_TRUE(has(row(11), "1.3KM"));
    TEST_ASSERT_TRUE(has(row(11), "12"));
    TEST_ASSERT_TRUE_MESSAGE(has(row(12), "25.2"), row(12).c_str());
    TEST_ASSERT_TRUE(has(row(12), "4.20"));
    TEST_ASSERT_TRUE(has(row(12), "02:13"));
    TEST_ASSERT_TRUE(has(row(10), "12.3"));
    TEST_ASSERT_TRUE(has(row(10), "1234"));
    // текст — заглавными (в шрифте только они; 0x60–0x6F — это стрелки)
    OsdScreen t;
    t.print(0, 0, "Angl");
    TEST_ASSERT_EQUAL_HEX8('A', t.at(0, 0));
    TEST_ASSERT_EQUAL_HEX8('N', t.at(0, 1));

    // NTSC — 13 строк: умолчание BF в них помещается
    s.setRows(13);
    d.batteryState = 2;
    s.compose(d);
    TEST_ASSERT_TRUE(has(row(12), "25.2"));
    TEST_ASSERT_TRUE(has(row(9), "LOW BATTERY"));
}

// Раскладка как в BF: osd_*_pos, видимость, NTSC, мигание тревог, выключенные предупреждения.
void test_osd_layout_from_bf_positions()
{
    // кодировка позиции: x + 32·y, 0x0800 — показан, 0x0400 — шестой бит x
    TEST_ASSERT_EQUAL_UINT16(2433, osdPos(1, 12));
    TEST_ASSERT_EQUAL_UINT8(1, osdPosX(2433));
    TEST_ASSERT_EQUAL_UINT8(12, osdPosY(2433));
    TEST_ASSERT_TRUE(osdPosVisible(2433));
    TEST_ASSERT_FALSE(osdPosVisible(385));
    TEST_ASSERT_TRUE(osdPosVisible(385 | 0x1000));   // профиль 2 BF — тоже показан
    TEST_ASSERT_EQUAL_UINT8(40, osdPosX(osdPos(40, 3)));

    CopterParams p;
    TEST_ASSERT_EQUAL_FLOAT(2433.0f, p.value(PARAM_OSD_VBAT_POS));               // умолчание BF
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_VBAT_POS, 0, 2090.0f));                // x10 y1, показан
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_CROSSHAIRS_POS, 0, 206.0f));           // спрятан
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_THROTTLE_POS, 0, 2145.0f));            // x1 y3 — включили
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_TIM_2_POS, 0, 2529.0f));               // y15 — на NTSC не видно
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_WARN_BATT_WARNING, 0, 0.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_ALT_ALARM, 0, 50.0f));
    const OsdLayout l = osdLayoutFrom(p);
    TEST_ASSERT_EQUAL_UINT16(2090, l.pos[OSD_MAIN_BATT_VOLTAGE]);
    TEST_ASSERT_EQUAL_UINT16(50, l.altAlarmM);
    TEST_ASSERT_FALSE(l.warn(OSD_WARN_BATT_WARNING));
    TEST_ASSERT_TRUE(l.warn(OSD_WARN_BATT_CRITICAL));

    OsdScreen s;
    s.setRows(13);
    OsdData d;
    d.armed = true;
    d.volts = 14.8f;
    d.cellVolts = 3.7f;
    d.throttle = 0.42f;
    d.altitudeM = 60.0f;
    d.flightSeconds = 75;
    auto row = [&s](uint8_t r) {
        std::string t;
        for (uint8_t c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(s.at(r, c));
        return t;
    };
    s.compose(d, l, nullptr);
    TEST_ASSERT_TRUE_MESSAGE(has(row(1), "14.8"), row(1).c_str());
    TEST_ASSERT_EQUAL_HEX8('1', s.at(1, 10));
    TEST_ASSERT_FALSE(has(row(12), "14.8"));                 // старое место пусто
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(6, 14));                // прицел спрятан
    TEST_ASSERT_EQUAL_HEX8(osdsym::THROTTLE, s.at(3, 1));
    TEST_ASSERT_TRUE(has(row(3), "42"));
    for (uint8_t r = 0; r < 13; ++r) TEST_ASSERT_FALSE(has(row(r), "01:15"));   // строка 15 — за краем NTSC
    s.setRows(16);
    s.compose(d, l, nullptr);
    TEST_ASSERT_TRUE(has(row(15), "01:15"));

    // тревога высоты: выше osd_alt_alarm — мигает
    TEST_ASSERT_EQUAL_HEX8(osdsym::ALTITUDE, s.at(11, 23));
    d.blink = false;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(11, 23));
    d.blink = true;

    // предупреждения: LOW BATTERY выключено — не показывается, CRITICAL — да
    d.batteryState = 2;
    TEST_ASSERT_NULL(OsdScreen::warningText(d, l));
    d.batteryState = 3;
    TEST_ASSERT_EQUAL_STRING("BATT CRITICAL", OsdScreen::warningText(d, l));
    // связь хуже osd_link_quality_alarm (80) — LINK QUALITY
    d.batteryState = 1;
    d.linkQuality = 60;
    TEST_ASSERT_EQUAL_STRING("LINK QUALITY", OsdScreen::warningText(d, l));
    // новые элементы: мощность, вариометр, координаты, имя
    OsdLayout all;
    for (uint8_t e = 0; e < OSD_ELEMENT_COUNT; ++e) all.pos[e] = static_cast<uint16_t>(all.pos[e] | OSD_VISIBLE);
    d.hasCurrent = true;
    d.amps = 10.0f;
    d.climbMs = -1.25f;
    d.gpsFix = true;
    d.latitude = 55.7512345;
    d.longitude = 37.6184321;
    d.craftName = "Seven";
    s.compose(d, all, nullptr);
    TEST_ASSERT_TRUE_MESSAGE(has(row(10), "148"), row(10).c_str());        // 14.8 В × 10 А
    TEST_ASSERT_TRUE(has(row(10), "-1.2"));
    TEST_ASSERT_TRUE(has(row(3), "55.7512345"));
    TEST_ASSERT_TRUE(has(row(4), "37.6184321"));
    TEST_ASSERT_TRUE(has(row(12), "SEVEN"));
}

// RSSI (113): канал пульта со scale/offset/invert, битые кадры, dBm CRSF.
void test_rssi_sources()
{
    Rssi r;
    uint16_t ch[16];
    for (uint16_t& c : ch) c = 1500;
    r.update(ch, 16, 0, 0, 0, true, 100);
    TEST_ASSERT_EQUAL_INT16(-1, r.percent());                // источника нет
    TEST_ASSERT_TRUE(r.source() == RssiSource::NONE);

    // CRSF: −130…0 dBm → 0…100 %; связи нет — 0
    r.update(ch, 16, -65, 0, 0, true, 100);
    TEST_ASSERT_TRUE(r.source() == RssiSource::PROTOCOL);
    TEST_ASSERT_EQUAL_INT16(50, r.percent());
    r.update(ch, 16, -65, 0, 0, false, 100);
    TEST_ASSERT_EQUAL_INT16(0, r.percent());
    TEST_ASSERT_EQUAL_INT16(0, Rssi::fromDbm(-140));

    // канал важнее протокола: AUX4 (канал 8) = 1750 мкс → 75 %
    RssiConfig c;
    c.channel = 8;
    r.configure(c);
    ch[7] = 1750;
    r.update(ch, 16, -65, 0, 0, true, 100);
    TEST_ASSERT_TRUE(r.source() == RssiSource::CHANNEL);
    TEST_ASSERT_EQUAL_INT16(75, r.percent());
    c.scale = 120;
    c.offset = -10;
    r.configure(c);
    TEST_ASSERT_EQUAL_INT16(80, r.fromChannel(1750));         // 75·1.2 − 10
    TEST_ASSERT_EQUAL_INT16(100, r.fromChannel(2100));        // не больше 100
    c.invert = true;
    r.configure(c);
    TEST_ASSERT_EQUAL_INT16(20, r.fromChannel(1750));
    c.channel = 20;                                           // такого канала нет — протокол
    r.configure(c);
    r.update(ch, 16, -65, 0, 0, true, 100);
    TEST_ASSERT_TRUE(r.source() == RssiSource::PROTOCOL);

    // битые кадры за полсекунды: 90 целых и 10 битых — 90 %
    RssiConfig f;
    f.frameErrors = true;
    r.configure(f);
    r.update(ch, 16, 0, 1000, 50, true, 1000);
    TEST_ASSERT_TRUE(r.source() == RssiSource::FRAME_ERRORS);
    r.update(ch, 16, 0, 1045, 55, true, 1300);
    TEST_ASSERT_EQUAL_INT16(50, r.percent());                 // окно ещё не закрыто — прежнее
    r.update(ch, 16, 0, 1090, 60, true, 1500);
    TEST_ASSERT_EQUAL_INT16(90, r.percent());
    r.update(ch, 16, 0, 1090, 60, false, 1600);               // связи нет — сразу 0
    TEST_ASSERT_EQUAL_INT16(0, r.percent());

    // OSD: элемент rssi_value и предупреждение RSSI LOW (osd_rssi_alarm 20)
    OsdData d;
    d.armed = true;
    d.rssi = 15;
    OsdLayout l;
    TEST_ASSERT_EQUAL_STRING("RSSI LOW", OsdScreen::warningText(d, l));
    d.linkQuality = 50;
    TEST_ASSERT_EQUAL_STRING("LINK QUALITY", OsdScreen::warningText(d, l));   // LQ важнее
    d.linkQuality = -1;
    l.warnings = static_cast<uint16_t>(l.warnings & ~(1u << OSD_WARN_RSSI));
    TEST_ASSERT_EQUAL_STRING(nullptr, OsdScreen::warningText(d, l));
    l.pos[OSD_RSSI_VALUE] = static_cast<uint16_t>(osdPos(6, 0) | OSD_VISIBLE);
    OsdScreen s;
    d.rssi = 64;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::RSSI, s.at(0, 6));
    TEST_ASSERT_EQUAL_HEX8('6', s.at(0, 7));

    // настройки BF и умолчания
    CopterParams p;
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p.value(PARAM_RSSI_SCALE));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, p.value(PARAM_OSD_RSSI_ALARM));
    TEST_ASSERT_TRUE(p.setValue(PARAM_RSSI_CHANNEL, 0, 8));
    TEST_ASSERT_EQUAL_UINT8(8, p.rssiConfig().channel);
    TEST_ASSERT_EQUAL_UINT8(20, osdLayoutFrom(p).rssiAlarm);
}

// Защита по току (copter/EscGuard.h): регулятор 45 А длительно / 55 А пик на
// мотор, 4 мотора, батарея 1300 мА·ч 100C (130 А), 5 с выше длительного.
void test_esc_guard_overload()
{
    EscGuardConfig c;
    c.escContinuousA = 45.0f;
    c.escBurstA = 55.0f;
    c.overloadS = 5.0f;
    c.batteryC = 100.0f;
    c.batteryMah = 1300.0f;
    c.motors = 4;
    TEST_ASSERT_EQUAL_FLOAT(130.0f, c.batteryMaxA());
    EscGuard g;
    g.configure(c);
    g.resetFlight();
    const float dt = 0.01f;
    auto run = [&](float amps, float seconds) {
        for (int i = 0; i < static_cast<int>(lroundf(seconds / dt)); ++i) g.update(true, true, amps, dt);
    };
    // 50 А на мотор (200 А общий) — выше длительного: 4.9 с ещё можно
    run(200.0f, 4.9f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    run(200.0f, 0.2f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::ESC), static_cast<int>(g.state()));
    TEST_ASSERT_EQUAL_STRING("ESC OVERLOAD", overloadText(g.state()));
    // ток упал — предупреждение держится 2 с, потом гаснет
    run(40.0f, 1.5f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::ESC), static_cast<int>(g.state()));
    run(40.0f, 0.6f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    TEST_ASSERT_EQUAL_UINT16(1, g.flightStats().escEvents);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, g.flightStats().maxMotorA);
    // выше пикового (60 А на мотор): не от одного выброса, а через 0.3 с
    run(240.0f, 0.1f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    run(40.0f, 0.1f);
    run(240.0f, 0.35f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::ESC), static_cast<int>(g.state()));
    TEST_ASSERT_EQUAL_UINT16(2, g.flightStats().escEvents);
    run(40.0f, 2.5f);
    // батарея: 150 А > 130 А, а на мотор 37.5 А — регулятору нормально
    run(150.0f, 5.1f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::BATTERY), static_cast<int>(g.state()));
    TEST_ASSERT_EQUAL_STRING("BATT OVERLOAD", overloadText(g.state()));
    // первая перегрузка (200 А) была и батареи тоже — регулятор показывался первым
    TEST_ASSERT_EQUAL_UINT16(2, g.flightStats().batteryEvents);
    TEST_ASSERT_TRUE(g.flightStats().batterySeconds > 0.0f && g.flightStats().batterySeconds < 0.4f);
    // ток по мотору известен (EDT) — берётся он, а не среднее
    run(40.0f, 2.5f);
    for (int i = 0; i < 40; ++i) g.update(true, true, 120.0f, dt, 70.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::ESC), static_cast<int>(g.state()));
    TEST_ASSERT_EQUAL_FLOAT(70.0f, g.flightStats().maxMotorA);
    // DISARM или нет датчика тока — молчит; ARM — статистика с нуля
    g.update(false, true, 400.0f, dt);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    for (int i = 0; i < 1000; ++i) g.update(true, false, 400.0f, dt);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    g.resetFlight();
    TEST_ASSERT_EQUAL_UINT16(0, g.flightStats().escEvents);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, g.flightStats().maxMotorA);
    // не задано — не следит; пиковый по умолчанию — 1.25 × длительного
    EscGuard off;
    for (int i = 0; i < 1000; ++i) off.update(true, true, 1000.0f, dt);
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(off.state()));
    EscGuardConfig noBurst;
    noBurst.escContinuousA = 40.0f;
    TEST_ASSERT_EQUAL_FLOAT(50.0f, noBurst.burstA());
    TEST_ASSERT_FALSE(noBurst.watchesBattery());
}

// Настройки защиты по току, OSD-предупреждение и строка статистики.
void test_esc_guard_params_and_osd()
{
    CopterParams& p = five5Params();
    char err[96];
    EscGuardConfig c = p.escGuardConfig(4);
    TEST_ASSERT_FALSE(c.watchesEsc());   // по умолчанию не следит: тока регулятора не знаем
    TEST_ASSERT_FALSE(c.watchesBattery());
    TEST_ASSERT_EQUAL_FLOAT(5.0f, c.overloadS);
    TEST_ASSERT_TRUE(p.parse(PARAM_ESC_CURRENT_A, 0, "45", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ESC_OVERLOAD_TIME, 0, "30", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_BATTERY_C_RATING, 0, "100", err, sizeof(err)));
    c = p.escGuardConfig(4);
    TEST_ASSERT_EQUAL_FLOAT(45.0f, c.escContinuousA);
    TEST_ASSERT_EQUAL_FLOAT(56.25f, c.burstA());
    TEST_ASSERT_EQUAL_FLOAT(3.0f, c.overloadS);
    TEST_ASSERT_EQUAL_FLOAT(p.value(PARAM_BATTERY_MAH) * 0.1f, c.batteryMaxA());
    TEST_ASSERT_EQUAL_STRING("copter", paramGroupName(paramInfo(PARAM_ESC_CURRENT_A).group));
    TEST_ASSERT_FALSE(p.parse(PARAM_ESC_CURRENT_A, 0, "900", err, sizeof(err)));
    p.parse(PARAM_ESC_CURRENT_A, 0, "0", err, sizeof(err));
    p.parse(PARAM_ESC_OVERLOAD_TIME, 0, "50", err, sizeof(err));
    p.parse(PARAM_BATTERY_C_RATING, 0, "0", err, sizeof(err));

    // OSD: важнее LOW BATTERY, но не важнее BATT CRITICAL; только в ARM
    OsdData d;
    d.armed = true;
    d.batteryState = 2;
    d.overload = overloadText(Overload::ESC);
    TEST_ASSERT_EQUAL_STRING("ESC OVERLOAD", OsdScreen::warningText(d));
    d.batteryState = 3;
    TEST_ASSERT_EQUAL_STRING("BATT CRITICAL", OsdScreen::warningText(d));
    d.batteryState = 1;
    OsdLayout l = osdLayoutFrom(p);
    TEST_ASSERT_TRUE(l.warn(OSD_WARN_OVERLOAD));
    TEST_ASSERT_TRUE(p.parse(PARAM_OSD_WARN_OVERLOAD, 0, "OFF", err, sizeof(err)));
    l = osdLayoutFrom(p);
    TEST_ASSERT_NULL(OsdScreen::warningText(d, l));
    p.parse(PARAM_OSD_WARN_OVERLOAD, 0, "ON", err, sizeof(err));
    d.armed = false;
    TEST_ASSERT_EQUAL_STRING("DISARMED", OsdScreen::warningText(d));

    // после посадки: сколько раз было
    OsdStats st;
    OsdData f;
    f.armed = true;
    f.flightSeconds = 30;
    f.escOverloads = 2;
    f.batteryOverloads = 1;
    st.update(f, 0);
    f.armed = false;
    st.update(f, 100);
    TEST_ASSERT_TRUE(st.isShowing());
    OsdScreen s;
    s.setRows(16);
    s.compose(f, OsdLayout(), &st);
    std::string t;
    for (uint8_t r = 0; r < 16; ++r)
        for (uint8_t col = 0; col < OsdScreen::COLS; ++col) t += static_cast<char>(s.at(r, col));
    TEST_ASSERT_TRUE(has(t, "OVERLOAD"));
    TEST_ASSERT_TRUE(has(t, "ESC2 BAT1"));
    // без перегрузок строки нет
    OsdStats clean;
    OsdData q;
    q.armed = true;
    q.flightSeconds = 30;
    clean.update(q, 0);
    q.armed = false;
    clean.update(q, 100);
    s.compose(q, OsdLayout(), &clean);
    t.clear();
    for (uint8_t r = 0; r < 16; ++r)
        for (uint8_t col = 0; col < OsdScreen::COLS; ++col) t += static_cast<char>(s.at(r, col));
    TEST_ASSERT_FALSE(has(t, "OVERLOAD"));
}

// P04b: ограничение тока current_limit_a — потолок моторов плавно вниз и
// обратно, не ниже 30 %; в очках CURRENT LIMIT; по умолчанию выключено.
void test_current_limit()
{
    EscGuardConfig c;
    c.currentLimitA = 100.0f;
    EscGuard g;
    g.configure(c);
    g.resetFlight();
    const float dt = 0.01f;
    auto run = [&](float amps, float seconds) {
        for (int i = 0; i < static_cast<int>(lroundf(seconds / dt)); ++i) g.update(true, true, amps, dt);
    };
    run(90.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, g.outputScale());
    TEST_ASSERT_FALSE(g.limiting());
    // 125 А — на 25 % выше: −100 %/с, за 0.2 с потолок 0.8
    run(125.0f, 0.2f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, g.outputScale());
    TEST_ASSERT_TRUE(g.limiting());
    // перегрузка не про регулятор и батарею: их не задали
    TEST_ASSERT_EQUAL(static_cast<int>(Overload::NONE), static_cast<int>(g.state()));
    // долго выше — не ниже 30 %
    run(300.0f, 3.0f);
    TEST_ASSERT_EQUAL_FLOAT(EscGuard::LIMIT_MIN, g.outputScale());
    // у самого предела (ниже на 3 %) — держит; ниже на 10 % — возвращается +50 %/с
    run(97.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(EscGuard::LIMIT_MIN, g.outputScale());
    run(80.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, g.outputScale());
    run(80.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, g.outputScale());
    TEST_ASSERT_TRUE(g.flightStats().limitSeconds > 3.0f);
    // DISARM и нет датчика — без ограничения
    run(300.0f, 0.5f);
    g.update(false, true, 300.0f, dt);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, g.outputScale());
    run(300.0f, 0.5f);
    g.update(true, false, 300.0f, dt);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, g.outputScale());

    // настройка: по умолчанию 0 — выключено, группа «Питание»
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.escGuardConfig(4).currentLimitA);
    TEST_ASSERT_EQUAL_STRING("power", paramGroupName(paramInfo(PARAM_CURRENT_LIMIT_A).group));
    TEST_ASSERT_TRUE(p.parse(PARAM_CURRENT_LIMIT_A, 0, "120", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(120.0f, p.escGuardConfig(4).currentLimitA);
    p.parse(PARAM_CURRENT_LIMIT_A, 0, "0", err, sizeof(err));

    // контроллер: потолок моторов на полном газу
    Bench b;
    TEST_ASSERT_TRUE(b.armAfterBoot());
    b.rc.throttle = 1.0f;
    b.run(0.3f);
    float full = 0.0f;
    for (uint8_t i = 0; i < b.out.count; ++i) full = fmaxf(full, b.out.motor[i]);
    TEST_ASSERT_TRUE(full > 0.95f);
    b.ctl.setOutputScale(0.5f);
    b.run(0.05f);
    const float idle = b.ctl.getTune().idle;
    for (uint8_t i = 0; i < b.out.count; ++i) TEST_ASSERT_TRUE(b.out.motor[i] <= idle + (1.0f - idle) * 0.5f + 1e-4f);

    // OSD: CURRENT LIMIT идёт тем же местом, что ESC OVERLOAD
    OsdData d;
    d.armed = true;
    d.overload = "CURRENT LIMIT";
    TEST_ASSERT_EQUAL_STRING("CURRENT LIMIT", OsdScreen::warningText(d));
}

// P04b: VTX без ARM и обдува — через минуту на мощности VTX HOT; PIT, 25 мВт,
// ARM — тихо; Tramp сказал «горячо» — сразу.
void test_vtx_heat_watch()
{
    VtxState st;
    st.online = true;
    st.powerMw = 400;
    VtxHeatWatch w;
    w.update(false, st, 0);
    TEST_ASSERT_FALSE(w.warn());
    w.update(false, st, 59000);
    TEST_ASSERT_FALSE(w.warn());
    w.update(false, st, 60000);
    TEST_ASSERT_TRUE(w.warn());
    // ARM — обдув, тихо; DISARM — минута заново
    w.update(true, st, 61000);
    TEST_ASSERT_FALSE(w.warn());
    w.update(false, st, 62000);
    TEST_ASSERT_FALSE(w.warn());
    w.update(false, st, 120500);
    TEST_ASSERT_FALSE(w.warn());
    w.update(false, st, 122000);
    TEST_ASSERT_TRUE(w.warn());
    // PIT или 25 мВт — не греется
    st.pit = true;
    w.update(false, st, 200000);
    TEST_ASSERT_FALSE(w.warn());
    st.pit = false;
    st.powerMw = 25;
    w.update(false, st, 400000);
    TEST_ASSERT_FALSE(w.warn());
    // температура известна (Tramp) — выше 70 °C сразу
    st.temperatureC = 72.0f;
    w.update(false, st, 400100);
    TEST_ASSERT_TRUE(w.warn());
    // нет передатчика — молчит
    VtxState none;
    w.update(false, none, 500000);
    TEST_ASSERT_FALSE(w.warn());

    // OSD: только без ARM, важнее «BATT < FULL», выключается osd_warn_vtx_hot
    OsdData d;
    d.vtxHot = true;
    d.batteryNotFull = true;
    TEST_ASSERT_EQUAL_STRING("VTX HOT", OsdScreen::warningText(d));
    d.armed = true;
    TEST_ASSERT_NULL(OsdScreen::warningText(d));
    d.armed = false;
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_TRUE(osdLayoutFrom(p).warn(OSD_WARN_VTX_HOT));
    TEST_ASSERT_TRUE(p.parse(PARAM_OSD_WARN_VTX_HOT, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("BATT < FULL", OsdScreen::warningText(d, osdLayoutFrom(p)));
    p.parse(PARAM_OSD_WARN_VTX_HOT, 0, "ON", err, sizeof(err));
}

// Статистика после полёта: копится в ARM, показывается после DISARM, уходит по стику.
// OSD 147/149: горизонт, шкалы, таймер с включения, температура и обороты регуляторов
void test_osd_horizon_timer_and_esc()
{
    OsdLayout l;
    for (uint8_t e = 0; e < OSD_ELEMENT_COUNT; ++e) l.pos[e] = static_cast<uint16_t>(l.pos[e] & ~OSD_PROFILE_MASK);
    TEST_ASSERT_FALSE(osdPosVisible(OsdLayout().pos[OSD_AH]));   // по умолчанию спрятаны, как в BF
    l.pos[OSD_AH] = osdPos(14, 6);
    l.pos[OSD_CROSSHAIRS] = osdPos(14, 6);
    OsdData d;
    d.armed = true;
    OsdScreen s;
    // ровно: 9 знаков в строке 6, линия посередине знака (0x84), прицел поверх
    s.compose(d, l, nullptr);
    for (int i = -4; i <= 4; ++i)
    {
        if (i) TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 4, s.at(6, static_cast<uint8_t>(14 + i)));
    }
    TEST_ASSERT_EQUAL_HEX8(osdsym::CROSSHAIR, s.at(6, 14));
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(6, 9));
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(6, 19));
    // нос вверх на osd_ah_max_pit (20°) — линия на 4 строки ниже; больше — там же
    d.pitchDeg = 20.0f;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 4, s.at(10, 10));
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(6, 10));
    d.pitchDeg = 60.0f;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 4, s.at(10, 10));
    // нос вниз на 2.5° = полстроки вверх: линия у низа знака строкой выше
    d.pitchDeg = -2.5f;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 8, s.at(5, 10));
    // крен вправо: правый край выше левого, середина на месте
    d.pitchDeg = 0.0f;
    d.rollDeg = 30.0f;
    s.compose(d, l, nullptr);
    int leftRow = -1, rightRow = -1;
    for (uint8_t r = 0; r < 16; ++r)
    {
        const uint8_t a = s.at(r, 10), b = s.at(r, 18);
        if (a >= osdsym::AH_BAR9_0 && a <= osdsym::AH_BAR9_0 + 8) leftRow = r;
        if (b >= osdsym::AH_BAR9_0 && b <= osdsym::AH_BAR9_0 + 8) rightRow = r;
    }
    TEST_ASSERT_TRUE(rightRow >= 0 && leftRow > rightRow);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 7, s.at(6, 13));   // знак левее середины — чуть ниже
    // osd_ah_invert — наоборот
    l.ahInvert = true;
    s.compose(d, l, nullptr);
    for (uint8_t r = 0; r < 16; ++r)
    {
        const uint8_t a = s.at(r, 10);
        if (a >= osdsym::AH_BAR9_0 && a <= osdsym::AH_BAR9_0 + 8) TEST_ASSERT_TRUE(r < 6);
    }
    l.ahInvert = false;
    // крен 80° при osd_ah_max_rol 40 — наклон как при 40°: линия в пределах ±4 строк
    d.rollDeg = 80.0f;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_BAR9_0 + 2, s.at(4, 18));   // 40°: −2,24 строки
    d.rollDeg = 0.0f;

    // шкалы: ±7 знаков, 7 строк, в середине — стрелки внутрь
    l.pos[OSD_AH_SBAR] = osdPos(14, 6);
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_LEFT, s.at(6, 7));
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_RIGHT, s.at(6, 21));
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_DECORATION, s.at(3, 7));
    TEST_ASSERT_EQUAL_HEX8(osdsym::AH_DECORATION, s.at(9, 21));
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(10, 21));

    // таймер 1 — с включения
    l.pos[OSD_TIM_1] = osdPos(1, 1);
    d.onSeconds = 125;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::ON_M, s.at(1, 1));
    TEST_ASSERT_EQUAL_HEX8('0', s.at(1, 2));
    TEST_ASSERT_EQUAL_HEX8('2', s.at(1, 3));
    TEST_ASSERT_EQUAL_HEX8('0', s.at(1, 5));
    TEST_ASSERT_EQUAL_HEX8('5', s.at(1, 6));

    // температура: нет EDT — пусто; есть — °C; выше osd_esc_temp_alarm — мигает
    l.pos[OSD_ESC_TMP] = osdPos(23, 9);
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(9, 23));
    d.hasEscTemp = true;
    d.escTempC = 72;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8('7', s.at(9, 23));
    TEST_ASSERT_EQUAL_HEX8(osdsym::TEMP_C, s.at(9, 25));
    l.escTempAlarm = 70;
    d.blink = false;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(9, 23));
    d.blink = true;

    // обороты: строка на мотор, молчащий — «---»
    l.pos[OSD_ESC_RPM] = osdPos(1, 5);
    d.escRpmCount = 4;
    d.escRpm[0] = 12345;
    d.escRpm[1] = 0;
    d.escRpm[2] = OsdData::NO_RPM;
    d.escRpm[3] = 9800;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8('1', s.at(5, 1));
    TEST_ASSERT_EQUAL_HEX8(osdsym::RPM, s.at(5, 6));
    TEST_ASSERT_EQUAL_HEX8('0', s.at(6, 1));
    TEST_ASSERT_EQUAL_HEX8('-', s.at(7, 1));
    TEST_ASSERT_EQUAL_HEX8('9', s.at(8, 1));
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(9, 1));

    // подстройка в полёте: что и значение
    l.pos[OSD_ADJUSTMENT_RANGE] = osdPos(6, 4);
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(' ', s.at(4, 6));
    d.adjustName = "ROLL P";
    d.adjustValue = 46;
    s.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8('R', s.at(4, 6));
    TEST_ASSERT_EQUAL_HEX8('4', s.at(4, 13));
    TEST_ASSERT_EQUAL_HEX8('6', s.at(4, 14));
    d.adjustName = nullptr;

    // настройки BF
    CopterParams p;
    TEST_ASSERT_EQUAL_FLOAT(206.0f, p.value(PARAM_OSD_AH_POS));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, p.value(PARAM_OSD_AH_MAX_PIT));
    TEST_ASSERT_EQUAL_FLOAT(40.0f, p.value(PARAM_OSD_AH_MAX_ROL));
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_AH_INVERT, 0, 1.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_ESC_TEMP_ALARM, 0, 85.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_ESC_RPM_POS, 0, 2209.0f));
    const OsdLayout pl = osdLayoutFrom(p);
    TEST_ASSERT_TRUE(pl.ahInvert);
    TEST_ASSERT_EQUAL_UINT8(85, pl.escTempAlarm);
    TEST_ASSERT_EQUAL_UINT16(2209, pl.pos[OSD_ESC_RPM]);
    TEST_ASSERT_EQUAL_INT(PARAM_OSD_TIM_1_POS, findParam("osd_tim_1_pos"));
}

void test_osd_stats_after_flight()
{
    OsdStats st;
    OsdData d;
    d.armed = true;
    d.linkQuality = 100;
    d.hasCurrent = true;
    d.gpsFix = true;
    d.home = true;
    for (uint32_t i = 0; i < 100; ++i)
    {
        d.flightSeconds = i / 10;
        d.altitudeM = static_cast<float>(i % 50);
        d.speedKmh = static_cast<float>(i);
        d.homeDistanceM = 3.0f * static_cast<float>(i);
        d.volts = 16.0f - 0.02f * static_cast<float>(i);
        d.amps = i == 50 ? 55.0f : 10.0f;
        d.mahDrawn = 5.0f * static_cast<float>(i);
        d.linkQuality = i == 70 ? 41 : 100;
        st.update(d, i * 100);
        TEST_ASSERT_FALSE(st.isShowing());
    }
    d.armed = false;
    d.volts = 15.2f;
    st.update(d, 10000);
    TEST_ASSERT_TRUE(st.isShowing());
    TEST_ASSERT_EQUAL_FLOAT(49.0f, st.maxAltM);
    TEST_ASSERT_EQUAL_FLOAT(99.0f, st.maxSpeedKmh);
    TEST_ASSERT_EQUAL_FLOAT(297.0f, st.maxDistM);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.02f, st.minVolts);
    TEST_ASSERT_EQUAL_FLOAT(55.0f, st.maxAmps);
    TEST_ASSERT_EQUAL_INT16(41, st.minLq);

    OsdScreen s;
    s.setRows(16);
    OsdLayout l;
    s.compose(d, l, &st);
    auto screen = [&s]() {
        std::string t;
        for (uint8_t r = 0; r < 16; ++r)
            for (uint8_t c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(s.at(r, c));
        return t;
    };
    TEST_ASSERT_TRUE(has(screen(), "--- STATS ---"));
    TEST_ASSERT_TRUE(has(screen(), "MAX ALTITUDE"));
    TEST_ASSERT_TRUE(has(screen(), "99KM/H"));
    TEST_ASSERT_TRUE(has(screen(), "MIN LINK"));
    TEST_ASSERT_FALSE(has(screen(), "END BATTERY"));   // osd_stat_endbatt выключена по умолчанию
    l.stats = static_cast<uint16_t>(l.stats | (1u << OSD_STAT_END_BATT));
    s.compose(d, l, &st);
    TEST_ASSERT_TRUE(has(screen(), "15.2V"));

    // газ вверх — обычный экран
    d.exitStats = true;
    st.update(d, 11000);
    TEST_ASSERT_FALSE(st.isShowing());
    // случайный ARM на столе короче секунды — без статистики
    OsdStats bench;
    OsdData b;
    b.armed = true;
    bench.update(b, 0);
    b.armed = false;
    bench.update(b, 500);
    TEST_ASSERT_FALSE(bench.isShowing());
    // новый полёт — всё заново; через минуту статистика уходит сама
    d.exitStats = false;
    d.armed = true;
    d.flightSeconds = 5;
    d.speedKmh = 7.0f;
    st.update(d, 20000);
    TEST_ASSERT_EQUAL_FLOAT(7.0f, st.maxSpeedKmh);
    d.armed = false;
    st.update(d, 21000);
    TEST_ASSERT_TRUE(st.isShowing());
    st.update(d, 21000 + OsdStats::SHOW_MS + 1);
    TEST_ASSERT_FALSE(st.isShowing());
}

void test_osd_chip_driver()
{
    Osd7456Emulator chip;
    Max7456 osd(chip, 10);
    TEST_ASSERT_TRUE(osd.begin());
    TEST_ASSERT_TRUE(osd.isPal());
    TEST_ASSERT_EQUAL_UINT8(16, osd.rows());
    TEST_ASSERT_EQUAL_HEX8(0x48, chip.vm0);         // PAL + OSD
    TEST_ASSERT_EQUAL_HEX8(0x0F, chip.osdbl);       // уровень чёрного — автоматически
    TEST_ASSERT_EQUAL(1, chip.resets);

    OsdScreen s;
    s.setRows(osd.rows());
    s.print(0, 3, "ANGL");
    uint16_t total = 0;
    for (int i = 0; i < 20; ++i) total = static_cast<uint16_t>(total + osd.flush(s, 40));
    TEST_ASSERT_EQUAL_UINT16(480, total);           // первый раз — весь экран (пробелы тоже)
    TEST_ASSERT_EQUAL_STRING("   ANGL                       ", chip.row(0).c_str());
    TEST_ASSERT_EQUAL_UINT16(0, osd.flush(s, 40));  // ничего не поменялось — ничего не пишем
    s.print(0, 3, "ACRO");
    const int before = chip.charWrites;
    for (int i = 0; i < 20; ++i) osd.flush(s, 40);
    TEST_ASSERT_EQUAL(3, chip.charWrites - before); // A остаётся, CRO — три символа
    TEST_ASSERT_EQUAL_STRING("   ACRO                       ", chip.row(0).c_str());

    // камера NTSC — заметит и перенастроит
    chip.palSignal = false;
    osd.check();
    TEST_ASSERT_FALSE(osd.isPal());
    TEST_ASSERT_EQUAL_UINT8(13, osd.rows());
    TEST_ASSERT_EQUAL_HEX8(0x08, chip.vm0);

    // чипа нет
    Osd7456Emulator none;
    none.connected = false;
    Max7456 absent(none, 10);
    TEST_ASSERT_FALSE(absent.begin());
    TEST_ASSERT_EQUAL_UINT16(0, absent.flush(s, 40));
    Max7456 noCs(chip, -1);
    TEST_ASSERT_FALSE(noCs.begin());
}

// ---- пищалка (copter/Beeper.h) ----

namespace
{
    // Сколько тиков по 10 мс пищит из n (и какой рисунок, строкой «#.»).
    std::string listen(Beeper& b, const BeeperInputs& in, int ticks)
    {
        std::string s;
        for (int i = 0; i < ticks; ++i) s += b.tick(in) ? '#' : '.';
        return s;
    }
}

void test_beeper_events_and_alarms()
{
    Beeper b;
    BeeperInputs quiet;
    TEST_ASSERT_EQUAL_STRING("....", listen(b, quiet, 4).c_str());

    b.event(BeeperCondition::ARMING);   // один длинный — 0.5 с
    const std::string arm = listen(b, quiet, 60);
    TEST_ASSERT_EQUAL(50, static_cast<int>(std::count(arm.begin(), arm.end(), '#')));
    TEST_ASSERT_FALSE(b.busy());

    b.event(BeeperCondition::DISARMING);   // два коротких
    TEST_ASSERT_EQUAL_STRING("############..........############......", listen(b, quiet, 40).c_str());

    // батарея: WARNING — короткий раз в 2 с, CRITICAL — часто
    BeeperInputs low;
    low.batteryWarning = true;
    const std::string warn = listen(b, low, 400);
    TEST_ASSERT_EQUAL(20, static_cast<int>(std::count(warn.begin(), warn.end(), '#')));
    low.batteryCritical = true;
    const std::string crit = listen(b, low, 200);
    TEST_ASSERT_TRUE(std::count(crit.begin(), crit.end(), '#') >= 90);
    // всё хорошо — замолчал
    TEST_ASSERT_EQUAL_STRING("..........", listen(b, quiet, 10).c_str());

    // «поиск модели» главнее всего и не глушится; BEEPER MUTE глушит остальное
    BeeperInputs findMe;
    findMe.findMe = true;
    findMe.muted = true;
    findMe.batteryCritical = true;
    const std::string loud = listen(b, findMe, 100);
    TEST_ASSERT_TRUE(std::count(loud.begin(), loud.end(), '#') >= 40);
    BeeperInputs muted;
    muted.muted = true;
    muted.batteryCritical = true;
    TEST_ASSERT_EQUAL_STRING("..........", listen(b, muted, 10).c_str());
}

// 086: turtle mode — какая сторона рамы крутится от стика.
void test_turtle_mix_picks_side()
{
    const Frame f = buildFrame(FrameType::QUAD_X);   // 1 задний правый, 2 передний правый, 3 задний левый, 4 передний левый
    TurtleSettings s;
    s.expo = 0.0f;
    s.otherMotors = 0.0f;
    float m[MAX_MOTORS];
    auto spins = [&](bool a, bool b, bool c, bool d) {
        const bool want[4] = { a, b, c, d };
        for (int i = 0; i < 4; ++i)
        {
            if (want[i]) TEST_ASSERT_TRUE_MESSAGE(m[i] > 0.9f, "этот мотор должен крутиться");
            else TEST_ASSERT_EQUAL_FLOAT_MESSAGE(MOTOR_STOP, m[i], "этот мотор должен стоять");
        }
    };
    TEST_ASSERT_FALSE(turtleMix(f, 0.1f, 0.0f, 0.0f, s, m));   // мёртвая зона
    spins(false, false, false, false);
    TEST_ASSERT_TRUE(turtleMix(f, 1.0f, 0.0f, 0.0f, s, m));    // крен вправо — правые
    spins(true, true, false, false);
    turtleMix(f, -1.0f, 0.0f, 0.0f, s, m);                     // влево — левые
    spins(false, false, true, true);
    turtleMix(f, 0.0f, -1.0f, 0.0f, s, m);                     // от себя — передние
    spins(false, true, false, true);
    turtleMix(f, 0.0f, 1.0f, 0.0f, s, m);                      // на себя — задние
    spins(true, false, true, false);
    turtleMix(f, 0.7f, -0.7f, 0.0f, s, m);                     // вперёд-вправо — один угол
    spins(false, true, false, false);
    turtleMix(f, 0.985f, -0.174f, 0.0f, s, m);                 // 10° от крена — ещё ось
    spins(true, true, false, false);
    // рысканье сильнее — пара моторов одного вращения (по диагонали), другой знак — другая пара
    turtleMix(f, 0.2f, 0.0f, 1.0f, s, m);
    const bool pairA = m[0] > 0.0f;
    TEST_ASSERT_TRUE(pairA == (m[3] > 0.0f) && pairA != (m[1] > 0.0f) && pairA != (m[2] > 0.0f));
    turtleMix(f, 0.0f, 0.0f, -1.0f, s, m);
    TEST_ASSERT_TRUE((m[0] > 0.0f) != pairA && (m[1] > 0.0f) == pairA);
    // экспо: полстика — заметно меньше трети силы
    s.expo = 0.35f;
    turtleMix(f, 0.5f, 0.0f, 0.0f, s, m);
    const float x = (0.5f - TURTLE_STICK_DEADBAND) / (1.0f - TURTLE_STICK_DEADBAND);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.65f * x + 0.35f * x * x * x, m[0]);
    // crashflip_motor_percent — остальные крутятся с этой долей
    s.expo = 0.0f;
    s.otherMotors = 0.5f;
    turtleMix(f, 1.0f, 0.0f, 0.0f, s, m);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, m[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, m[3]);
    // кадр DShot мотору, который стоит в turtle mode, — «стоп», а не холостые
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, dshot::throttleValue(MOTOR_STOP, true));
    TEST_ASSERT_EQUAL_UINT16(dshot::MIN_THROTTLE, dshot::throttleValue(0.0f, true));
}

// 083: очередь команд DShot — повтор, пауза после, только при стоящих моторах.
void test_dshot_command_queue()
{
    using Q = dshot::CommandQueue;
    Q q;
    uint8_t who = 0;
    TEST_ASSERT_FALSE(q.push(0, 0));
    TEST_ASSERT_FALSE(q.push(0, dshot::MIN_THROTTLE));
    TEST_ASSERT_TRUE(q.push(Q::ALL, dshot::SPIN_DIRECTION_2));
    TEST_ASSERT_TRUE(q.push(1, dshot::SAVE_SETTINGS));
    TEST_ASSERT_TRUE(q.push(2, dshot::BEEP1));
    TEST_ASSERT_EQUAL_UINT8(Q::CAPACITY - 3, q.freeSlots());
    uint32_t t = 1000;
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t, false, who));   // крутятся — ждёт
    t += 5000;
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t, true, who));    // стоят только 5 мс
    t += 5000;
    for (int k = 0; k < 10; ++k, t += 125)
    {
        TEST_ASSERT_EQUAL_UINT16(dshot::SPIN_DIRECTION_2, q.step(t, true, who));
        TEST_ASSERT_EQUAL_UINT8(Q::ALL, who);
    }
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t, true, who));    // пауза 1 мс
    t += 1000;
    int saves = 0;
    for (; saves < 20 && q.step(t, true, who) == dshot::SAVE_SETTINGS; t += 125)
    {
        ++saves;
        TEST_ASSERT_EQUAL_UINT8(1, who);   // только мотору 2 (№ 1)
    }
    TEST_ASSERT_EQUAL(10, saves);
    // после «сохранить» — 50 мс тишины (регулятор пишет флеш)
    t += 40000;
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t, true, who));
    t += 11000;
    TEST_ASSERT_EQUAL_UINT16(dshot::BEEP1, q.step(t, true, who));   // пищалка — один кадр
    TEST_ASSERT_EQUAL_UINT8(2, who);
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t + 125, true, who));
    TEST_ASSERT_TRUE(q.pending());                                  // пищит — 260 мс
    q.step(t + 261000, true, who);
    TEST_ASSERT_FALSE(q.pending());

    // моторы закрутились посреди команды — потом она уходит целиком заново
    t += 300000;
    q.push(Q::ALL, dshot::SPIN_DIRECTION_NORMAL);
    for (int k = 0; k < 3; ++k, t += 125) TEST_ASSERT_EQUAL_UINT16(dshot::SPIN_DIRECTION_NORMAL, q.step(t, true, who));
    TEST_ASSERT_EQUAL_UINT16(dshot::STOP, q.step(t, false, who));
    t += Q::START_DELAY_US;
    int n = 0;
    for (; n < 20 && q.step(t, true, who) == dshot::SPIN_DIRECTION_NORMAL; t += 125) ++n;
    TEST_ASSERT_EQUAL(10, n);
    // очистка
    q.push(Q::ALL, dshot::BEEP1);
    q.clear();
    TEST_ASSERT_FALSE(q.pending());
    TEST_ASSERT_EQUAL_UINT8(Q::CAPACITY, q.freeSlots());
    for (int k = 0; k < Q::CAPACITY; ++k) TEST_ASSERT_TRUE(q.push(0, dshot::BEEP1));
    TEST_ASSERT_FALSE(q.push(0, dshot::BEEP1));   // полна
    TEST_ASSERT_EQUAL_UINT8(10, dshot::commandRepeats(dshot::SPIN_DIRECTION_REVERSED));
    TEST_ASSERT_EQUAL_UINT8(1, dshot::commandRepeats(dshot::BEEP1));
}

// 086: ARM на спине — только с режимом FLIP OVER AFTER CRASH и регуляторами
// DShot; моторы наоборот, стик выбирает сторону; ни удара, ни автодисарма;
// выход — DISARM; без связи — DISARM.
void test_turtle_mode_arms_upside_down()
{
    CopterSettings s;
    s.turtleAvailable = true;
    Bench b(s);
    b.sens.accel[2] = -1.0f;   // лежит на спине
    b.run(2.5f);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_TRUE(b.ctl.getStatus().armBlockers & ARM_BLOCK_TILT);
    b.rc.armSwitch = false;
    b.rc.flipOverAfterCrash = true;
    b.run(0.01f);
    TEST_ASSERT_EQUAL_HEX32(0, b.ctl.getStatus().armBlockers);
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_TRUE(b.ctl.getStatus().turtle);
    TEST_ASSERT_TRUE(b.out.spinning);
    TEST_ASSERT_TRUE(b.out.reversed);
    for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_FLOAT(MOTOR_STOP, b.out.motor[i]);   // стик в центре
    b.rc.roll = 1.0f;
    b.run(0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, b.out.motor[0]);   // правые — в полную силу
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, b.out.motor[1]);
    TEST_ASSERT_EQUAL_FLOAT(MOTOR_STOP, b.out.motor[2]);
    b.rc.roll = 0.3f;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.out.motor[0] > b.ctl.getTune().idle && b.out.motor[0] < 0.3f);
    b.rc.roll = 0.0f;
    b.run(6.0f);   // лежит дольше автодисарма и проверки «вверх ногами»
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.ctl.getStatus().crashed);
    TEST_ASSERT_FALSE(b.ctl.getStatus().runawayCheck);
    b.rc.flipOverAfterCrash = false;   // режим запомнен при ARM
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().turtle);
    b.rc.armSwitch = false;
    b.run(0.01f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(b.ctl.getStatus().turtle);
    TEST_ASSERT_FALSE(b.out.reversed);
    // связь пропала — DISARM (как на земле)
    b.rc.flipOverAfterCrash = true;
    b.rc.armSwitch = true;
    b.run(0.01f);
    TEST_ASSERT_TRUE(b.ctl.getStatus().turtle);
    b.rc.linkOk = false;
    b.run(0.5f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());

    // без DShot тумблер ничего не даёт: на спине не армится
    Bench plain;
    plain.sens.accel[2] = -1.0f;
    plain.rc.flipOverAfterCrash = true;
    plain.run(2.5f);
    TEST_ASSERT_TRUE(plain.ctl.getStatus().armBlockers & ARM_BLOCK_TILT);
    // стоит ровно и армится с режимом без DShot — обычный полёт
    Bench upright;
    upright.rc.flipOverAfterCrash = true;
    TEST_ASSERT_TRUE(upright.armAfterBoot());
    TEST_ASSERT_FALSE(upright.ctl.getStatus().turtle);
    TEST_ASSERT_FALSE(upright.out.reversed);

    // режим 35 с тумблера; пищалка в turtle mode
    RcConfig cfg;
    char err[64];
    TEST_ASSERT_TRUE(cfg.parseAux("0 35 1 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(findBox(BOX_FLIP_OVER_AFTER_CRASH)->works);
    RxInput in;
    in.configure(cfg, 885, 2115);
    uint16_t ch[8] = { 1500, 1500, 1000, 1500, 1000, 2000, 1000, 1000 };
    TEST_ASSERT_TRUE(in.read(ch, 8, true).flipOverAfterCrash);
    ch[5] = 1000;
    TEST_ASSERT_FALSE(in.read(ch, 8, true).flipOverAfterCrash);
    Beeper beeper;
    BeeperInputs flip;
    flip.crashFlip = true;
    const std::string tune = listen(beeper, flip, 100);
    TEST_ASSERT_EQUAL(16, static_cast<int>(std::count(tune.begin(), tune.end(), '#')));
}

namespace
{
    struct FakeEsc : public IEscCommands
    {
        std::vector<std::pair<uint8_t, uint16_t>> sent;
        bool dshot = true;
        bool commandsAvailable() const override { return dshot; }
        bool queueCommand(uint8_t m, uint16_t c) override
        {
            sent.push_back({ m, c });
            return true;
        }
        bool commandsPending() const override { return !sent.empty(); }
        uint8_t commandsFree() const override { return static_cast<uint8_t>(16 - sent.size()); }
    };

    // Кадр MSP v2 ('$X<'): флаг, команда u16, размер u16, данные, CRC-8 DVB-S2.
    std::vector<uint8_t> mspV2Request(uint16_t cmd, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> f = { '$', 'X', '<', 0, static_cast<uint8_t>(cmd & 0xFF), static_cast<uint8_t>(cmd >> 8),
                                   static_cast<uint8_t>(data.size() & 0xFF), static_cast<uint8_t>(data.size() >> 8) };
        f.insert(f.end(), data.begin(), data.end());
        uint8_t crc = 0;
        for (size_t i = 3; i < f.size(); ++i) crc = msp::crc8DvbS2(crc, f[i]);
        f.push_back(crc);
        return f;
    }
}

// 083/084: команды регуляторам — dshotprog в CLI (как в BF) и
// MSP2_SEND_DSHOT_COMMAND (мастер направления моторов конфигуратора BF):
// только DShot, без ARM, без проверки моторов, все команды или ни одной.
void test_dshotprog_cli_and_msp()
{
    MspBench m;
    FakeEsc esc;
    m.bench.run(2.5f);
    m.cli.execute("#");
    m.port.take();
    m.cli.execute("dshotprog 0 1");
    TEST_ASSERT_TRUE(has(m.port.take(), "регуляторы не DShot"));
    m.cli.setEscCommands(&esc);
    TEST_ASSERT_TRUE(m.cli.dshotCommandsAvailable());
    m.cli.execute("dshotprog 2 8 12");
    std::string out = m.port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "Command Sent: 8") && has(out, "Command Sent: 12"), out.c_str());
    TEST_ASSERT_EQUAL(2, static_cast<int>(esc.sent.size()));
    TEST_ASSERT_EQUAL_UINT8(2, esc.sent[0].first);
    TEST_ASSERT_EQUAL_UINT16(dshot::SPIN_DIRECTION_2, esc.sent[0].second);
    TEST_ASSERT_EQUAL_UINT16(dshot::SAVE_SETTINGS, esc.sent[1].second);
    m.cli.execute("dshotprog 255 1");
    TEST_ASSERT_EQUAL_UINT8(255, esc.sent[2].first);
    m.cli.execute("dshotprog 7 1");   // у квадро моторы 0–3
    TEST_ASSERT_TRUE(has(m.port.take(), "нет такого мотора"));
    m.cli.execute("dshotprog 0 1 60");   // 60 — газ: не уходит ничего
    TEST_ASSERT_TRUE(has(m.port.take(), "команда — 1…47"));
    m.cli.execute("dshotprog");
    TEST_ASSERT_TRUE(has(m.port.take(), "dshotprog №(0-3 или 255 — все)"));
    TEST_ASSERT_EQUAL(3, static_cast<int>(esc.sent.size()));
    m.cli.execute("motor 0 1100");
    m.cli.execute("dshotprog 0 1");
    TEST_ASSERT_TRUE(has(m.port.take(), "идёт проверка моторов"));
    m.bench.ctl.stopMotorTest();
    m.cli.execute("exit");

    // MSP2_SEND_DSHOT_COMMAND: тип, мотор, число команд, команды
    const std::vector<uint8_t> req = mspV2Request(0x3003, { 0, 1, 2, dshot::SPIN_DIRECTION_1, dshot::SAVE_SETTINGS });
    bool done = false;
    for (uint8_t c : req) done = m.parser.feed(c);
    TEST_ASSERT_TRUE(done);
    uint8_t reply[64];
    size_t n = m.msp.handle(m.parser, reply, sizeof(reply), m.nowMs);
    TEST_ASSERT_TRUE(n >= 9);
    TEST_ASSERT_EQUAL_UINT8('>', reply[2]);
    TEST_ASSERT_EQUAL(5, static_cast<int>(esc.sent.size()));
    TEST_ASSERT_EQUAL_UINT8(1, esc.sent[3].first);
    TEST_ASSERT_EQUAL_UINT16(dshot::SPIN_DIRECTION_1, esc.sent[3].second);
    // заармлен — отказ
    m.bench.rc.armSwitch = true;
    m.bench.run(0.01f);
    TEST_ASSERT_TRUE(m.bench.ctl.isArmed());
    for (uint8_t c : req) done = m.parser.feed(c);
    n = m.msp.handle(m.parser, reply, sizeof(reply), m.nowMs);
    TEST_ASSERT_EQUAL_UINT8('!', reply[2]);
    TEST_ASSERT_EQUAL(5, static_cast<int>(esc.sent.size()));
    const uint16_t beep = dshot::BEEP1;
    TEST_ASSERT_EQUAL_STRING("только без ARM", m.cli.queueDshot(0, &beep, 1));
}

// ---- 107/108: условия пищалки как beeper в BF ----

void test_beeper_conditions_like_betaflight()
{
    // имена и номера BF: бит = номер − 1, 24 условия
    TEST_ASSERT_EQUAL(24, BEEPER_CONDITION_COUNT);
    TEST_ASSERT_EQUAL_STRING("GYRO_CALIBRATED", beeperConditionName(BeeperCondition::GYRO_CALIBRATED));
    TEST_ASSERT_EQUAL_STRING("ON_USB", beeperConditionName(BeeperCondition::ON_USB));
    TEST_ASSERT_EQUAL_STRING("ARMING_GPS_NO_FIX", beeperConditionName(BeeperCondition::ARMING_GPS_NO_FIX));
    TEST_ASSERT_EQUAL_HEX32(1u << 0, beeperBit(BeeperCondition::GYRO_CALIBRATED));
    TEST_ASSERT_EQUAL_HEX32(1u << 9, beeperBit(BeeperCondition::RX_SET));
    TEST_ASSERT_EQUAL_HEX32(0x202, DSHOT_BEACON_ALLOWED);   // RX_LOST | RX_SET
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::RX_LOST), static_cast<int>(beeperConditionByName("rx_lost")));
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::COUNT), static_cast<int>(beeperConditionByName("ALL")));
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::NONE), static_cast<int>(beeperConditionByName("RX_LOS")));

    Beeper b;
    BeeperInputs quiet;
    // выключенное событие не пищит, включённое — да
    b.setOffFlags(beeperBit(BeeperCondition::GYRO_CALIBRATED));
    b.event(BeeperCondition::GYRO_CALIBRATED);
    TEST_ASSERT_FALSE(b.busy());
    b.event(BeeperCondition::SYSTEM_INIT);
    TEST_ASSERT_TRUE(b.busy());
    // второе событие ждёт первое, ARM — сразу
    b.event(BeeperCondition::READY_BEEP);
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::SYSTEM_INIT), static_cast<int>(b.playing()));
    listen(b, quiet, 49);
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::READY_BEEP), static_cast<int>(b.playing()));
    b.event(BeeperCondition::ARMING_GPS_FIX);
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::ARMING_GPS_FIX), static_cast<int>(b.playing()));
    listen(b, quiet, 100);
    TEST_ASSERT_FALSE(b.busy());

    // MULTI_BEEPS: профиль 3 — три коротких
    b.event(BeeperCondition::MULTI_BEEPS, 3);
    const std::string three = listen(b, quiet, 80);
    const std::string want = "#####" + std::string(15, '.') + "#####" + std::string(15, '.') + "#####" + std::string(35, '.');
    TEST_ASSERT_EQUAL_STRING(want.substr(0, 80).c_str(), three.c_str());

    // нет связи (а была) — RX_LOST; failsafe сажает — RX_LOST_LANDING, другой рисунок
    BeeperInputs lost;
    lost.rxLost = true;
    const std::string rx = listen(b, lost, 120);
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::RX_LOST), static_cast<int>(b.playing()));
    TEST_ASSERT_TRUE(std::count(rx.begin(), rx.end(), '#') >= 70);
    lost.rxLostLanding = true;
    listen(b, lost, 1);
    TEST_ASSERT_EQUAL(static_cast<int>(BeeperCondition::RX_LOST_LANDING), static_cast<int>(b.playing()));
    // RX_LOST выключили — тревоги нет
    b.setOffFlags(beeperBit(BeeperCondition::RX_LOST) | beeperBit(BeeperCondition::RX_LOST_LANDING));
    TEST_ASSERT_EQUAL_STRING("..........", listen(b, lost, 10).c_str());
    b.setOffFlags(0);

    // ON_USB выключен: без батареи молчит всё, кроме «поиска модели»
    b.setOffFlags(beeperBit(BeeperCondition::ON_USB));
    BeeperInputs usb;
    usb.usbOnly = true;
    usb.batteryCritical = true;
    TEST_ASSERT_EQUAL_STRING("..........", listen(b, usb, 10).c_str());
    usb.usbOnly = false;
    TEST_ASSERT_TRUE(listen(b, usb, 20).find('#') != std::string::npos);
    b.setOffFlags(0);

    // 108: режим GPS BEEP SATELLITE COUNT — столько коротких, сколько спутников, пауза 1.5 с
    BeeperInputs sats;
    sats.gpsCount = true;
    sats.gpsFix = true;
    sats.gpsSats = 7;
    listen(b, quiet, 30);   // тишина — прошлое отыграло
    const std::string count = listen(b, sats, 255);
    int beeps = 0;
    for (size_t i = 0; i < count.size(); ++i)
    {
        if (count[i] == '#' && (i == 0 || count[i - 1] == '.')) ++beeps;
    }
    TEST_ASSERT_EQUAL_MESSAGE(7, beeps, count.c_str());
    TEST_ASSERT_EQUAL_STRING(std::string(130, '.').c_str(), count.substr(125, 130).c_str());
    sats.gpsSats = 9;   // новое число — со следующего круга
    listen(b, sats, 5);
    const std::string nine = listen(b, sats, 255);
    beeps = 0;
    for (size_t i = 0; i < nine.size(); ++i)
    {
        if (nine[i] == '#' && (i == 0 || nine[i - 1] == '.')) ++beeps;
    }
    TEST_ASSERT_EQUAL_MESSAGE(9, beeps, nine.c_str());
    sats.gpsFix = false;   // без фикса — один длинный
    listen(b, sats, 250);
    const std::string noFix = listen(b, sats, 190);
    TEST_ASSERT_EQUAL(40, static_cast<int>(std::count(noFix.begin(), noFix.end(), '#')));

    // «послушать»: выключенное тоже, тревога — два круга и тишина
    Beeper p;
    p.setOffFlags(BEEPER_ALL_MASK);
    TEST_ASSERT_TRUE(p.preview(BeeperCondition::BAT_LOW));
    const std::string preview = listen(p, quiet, 450);
    TEST_ASSERT_EQUAL(20, static_cast<int>(std::count(preview.begin(), preview.end(), '#')));
    TEST_ASSERT_FALSE(p.busy());
    TEST_ASSERT_FALSE(p.preview(BeeperCondition::CAM_CONNECTION_OPEN));   // такого писка у нас нет
}

// 109: DShot-маяк — когда регуляторам «пискни».
void test_dshot_beacon_timing()
{
    DshotBeacon beacon;
    TEST_ASSERT_FALSE(beacon.enabled(BeeperCondition::RX_LOST));   // как в BF: по умолчанию выключен
    beacon.configure(0, 3);
    TEST_ASSERT_TRUE(beacon.enabled(BeeperCondition::RX_SET));
    TEST_ASSERT_FALSE(beacon.enabled(BeeperCondition::BAT_LOW));

    // летали, DISARM в 10 с, связь пропала: маяк — через 1.2 с, потом раз в 0.5 с
    uint32_t now = 9000;
    for (; now < 10000; ++now) TEST_ASSERT_EQUAL(0, beacon.update(now, true, true, false, false));
    std::vector<uint32_t> sent;
    for (; now < 13000; ++now)
    {
        const uint8_t c = beacon.update(now, false, false, true, false);
        if (c)
        {
            TEST_ASSERT_EQUAL(3, c);   // BEACON3
            sent.push_back(now);
        }
    }
    TEST_ASSERT_EQUAL(4, static_cast<int>(sent.size()));
    TEST_ASSERT_EQUAL_UINT32(11200, sent[0]);
    TEST_ASSERT_EQUAL_UINT32(11700, sent[1]);
    // ARM отложен 1.2 с после маяка; пилот включил ARM — маяк молчит
    TEST_ASSERT_TRUE(beacon.holdArm(now));
    for (int i = 0; i < 1500; ++i, ++now) TEST_ASSERT_EQUAL(0, beacon.update(now, false, true, true, false));
    TEST_ASSERT_FALSE(beacon.holdArm(now));
    // связь есть, тумблер BEEPER — тоже маяк; выключили в настройке — нет
    TEST_ASSERT_EQUAL(3, beacon.update(now, false, false, false, true));
    beacon.configure(beeperBit(BeeperCondition::RX_SET), 3);
    now += 1000;
    TEST_ASSERT_EQUAL(0, beacon.update(now, false, false, false, true));
    // тон прижат к 1..5
    beacon.configure(0, 9);
    TEST_ASSERT_EQUAL(5, beacon.toneCommand());
}

// ---- 176: мелодия по тумблеру ----

void test_dshot_tone_lanes_polyphony()
{
    using namespace dshot;
    ToneLanes lanes;
    TEST_ASSERT_FALSE(lanes.push(0, 6));   // только BEACON1..5
    TEST_ASSERT_FALSE(lanes.push(9, 1));
    // разные моторы — разные тоны в одном кадре
    TEST_ASSERT_TRUE(lanes.push(0, 1));
    TEST_ASSERT_TRUE(lanes.push(1, 5));
    TEST_ASSERT_EQUAL(STOP, lanes.step(0, 1000, false));   // очередь занята / моторы крутятся — ждём
    TEST_ASSERT_TRUE(lanes.waiting(0));
    TEST_ASSERT_EQUAL(1, lanes.step(0, 2000, true));
    TEST_ASSERT_EQUAL(5, lanes.step(1, 2000, true));
    TEST_ASSERT_EQUAL(STOP, lanes.step(2, 2000, true));
    // мотор 0 пищит 260 мс: новый тон ждёт, следующий заменяет ждущий; мотор 2 — сразу
    TEST_ASSERT_TRUE(lanes.push(0, 2));
    TEST_ASSERT_TRUE(lanes.push(0, 3));
    TEST_ASSERT_TRUE(lanes.push(2, 4));
    TEST_ASSERT_EQUAL(STOP, lanes.step(0, 100000, true));
    TEST_ASSERT_EQUAL(4, lanes.step(2, 100000, true));
    TEST_ASSERT_EQUAL(3, lanes.step(0, 262000, true));
    TEST_ASSERT_EQUAL(STOP, lanes.step(0, 263000, true));
    // всем
    TEST_ASSERT_TRUE(lanes.push(ToneLanes::ALL, 2));
    TEST_ASSERT_EQUAL(2, lanes.step(5, 300000, true));
    lanes.clear();
    TEST_ASSERT_FALSE(lanes.waiting(7));
}

void test_melody_rtttl_parse()
{
    Melody m;
    MelodyError e;
    // b=120: четверть 500 мс; d=8 — 250; точка — ×1.5; # — полутон
    TEST_ASSERT_TRUE(parseRtttl("t:d=8,o=5,b=120:c,4e,g.,a#6,p,2c7,b#4,h", m, &e));
    TEST_ASSERT_EQUAL(8, m.count);
    TEST_ASSERT_EQUAL_UINT16(523, m.notes[0].hz);   // C5
    TEST_ASSERT_EQUAL_UINT16(250, m.notes[0].ms);
    TEST_ASSERT_EQUAL_UINT8(72, m.notes[0].key);
    TEST_ASSERT_EQUAL_UINT16(659, m.notes[1].hz);   // E5
    TEST_ASSERT_EQUAL_UINT16(500, m.notes[1].ms);
    TEST_ASSERT_EQUAL_UINT16(784, m.notes[2].hz);   // G5
    TEST_ASSERT_EQUAL_UINT16(375, m.notes[2].ms);
    TEST_ASSERT_EQUAL_UINT16(1865, m.notes[3].hz);  // A#6
    TEST_ASSERT_EQUAL_UINT16(0, m.notes[4].hz);     // пауза
    TEST_ASSERT_EQUAL_UINT16(250, m.notes[4].ms);
    TEST_ASSERT_EQUAL_UINT16(2093, m.notes[5].hz);  // C7
    TEST_ASSERT_EQUAL_UINT16(1000, m.notes[5].ms);
    TEST_ASSERT_EQUAL_UINT16(523, m.notes[6].hz);   // B#4 = C5
    TEST_ASSERT_EQUAL_UINT16(988, m.notes[7].hz);   // H = B5
    TEST_ASSERT_EQUAL_UINT32(250 + 500 + 375 + 250 + 250 + 1000 + 250 + 250, m.totalMs());
    // точка после октавы, пробелы, заглавные; без имени и без умолчаний (d=4, o=6, b=63)
    TEST_ASSERT_TRUE(parseRtttl("D=4,O=4,B=60: 8A4. , C", m));
    TEST_ASSERT_EQUAL_UINT16(440, m.notes[0].hz);
    TEST_ASSERT_EQUAL_UINT16(750, m.notes[0].ms);
    TEST_ASSERT_EQUAL_UINT16(262, m.notes[1].hz);
    TEST_ASSERT_TRUE(parseRtttl("a", m));
    TEST_ASSERT_EQUAL_UINT16(1760, m.notes[0].hz);
    TEST_ASSERT_EQUAL_UINT16(240000 / 63 / 4, m.notes[0].ms);
    TEST_ASSERT_TRUE(parseRtttl(MELODY_DEFAULT, m));

    // ошибки: что и с какого символа
    TEST_ASSERT_FALSE(parseRtttl("x:d=4,o=5,b=100:c,k,e", m, &e));
    TEST_ASSERT_EQUAL(0, m.count);
    TEST_ASSERT_EQUAL(18, static_cast<int>(e.at));
    TEST_ASSERT_EQUAL_STRING("нота — c d e f g a b или p", e.text);
    TEST_ASSERT_FALSE(parseRtttl("x:d=3:c", m, &e));
    TEST_ASSERT_EQUAL_STRING("d — 1, 2, 4, 8, 16 или 32", e.text);
    TEST_ASSERT_FALSE(parseRtttl("x:q=3:c", m, &e));
    TEST_ASSERT_FALSE(parseRtttl("x:b=5:c", m, &e));
    TEST_ASSERT_FALSE(parseRtttl("x:o=5:c9", m, &e));
    TEST_ASSERT_FALSE(parseRtttl("x:o=5:c e", m, &e));
    TEST_ASSERT_EQUAL_STRING("ноты — через запятую", e.text);
    TEST_ASSERT_FALSE(parseRtttl("a:b:c:d", m, &e));
    TEST_ASSERT_FALSE(parseRtttl("x:d=4:", m, &e));
    TEST_ASSERT_EQUAL_STRING("нет ни одной ноты", e.text);
    TEST_ASSERT_FALSE(parseRtttl("x:d=4:p#", m, &e));
    std::string many = "x:d=32:c";
    for (int i = 0; i < 64; ++i) many += ",c";
    TEST_ASSERT_FALSE(parseRtttl(many.c_str(), m, &e));
    TEST_ASSERT_EQUAL_STRING("больше 64 нот", e.text);

    // тоны маяка: от низкой ноты до высокой — 1..5, пауза — 0, одна высота — 3
    TEST_ASSERT_TRUE(parseRtttl("x:o=5:c,e,g,c6,p", m));
    TEST_ASSERT_EQUAL(1, melodyBeaconTone(m, m.notes[0]));
    TEST_ASSERT_EQUAL(2, melodyBeaconTone(m, m.notes[1]));   // 4/12·4 = 1.33 -> 1+1
    TEST_ASSERT_EQUAL(3, melodyBeaconTone(m, m.notes[2]));   // 7/12·4 = 2.33 -> 1+2
    TEST_ASSERT_EQUAL(5, melodyBeaconTone(m, m.notes[3]));
    TEST_ASSERT_EQUAL(0, melodyBeaconTone(m, m.notes[4]));
    TEST_ASSERT_TRUE(parseRtttl("x:o=5:c,c", m));
    TEST_ASSERT_EQUAL(3, melodyBeaconTone(m, m.notes[0]));
}

void test_melody_player_switch_arm_and_motors()
{
    Melody m;
    TEST_ASSERT_TRUE(parseRtttl("x:d=4,o=5,b=600:c,p,p,e", m));   // по 100 мс
    MelodyPlayer pl;
    pl.setMelody(m);
    pl.configure(true);
    auto run = [&](uint32_t& now, int ticks, bool armed, bool armSw, bool sw, std::vector<uint16_t>* hz = nullptr,
                   std::vector<uint8_t>* tones = nullptr) {
        for (int i = 0; i < ticks; ++i, now += 10)
        {
            const MelodyOut o = pl.tick(now, armed, armSw, sw);
            if (hz) hz->push_back(o.active ? o.hz : 0xFFFF);
            if (tones && o.dshotTone) tones->push_back(o.dshotTone);
        }
    };
    uint32_t now = 1000;
    // в ARM тумблер не играет
    std::vector<uint16_t> hz;
    run(now, 100, true, true, true, &hz);
    for (uint16_t h : hz) TEST_ASSERT_EQUAL_UINT16(0xFFFF, h);
    TEST_ASSERT_FALSE(pl.isPlaying());
    // DISARM, тумблер включён: сразу играет — нота 80 мс + 20 мс тишины, пауза, нота
    hz.clear();
    std::vector<uint8_t> tones;
    run(now, 45, false, false, true, &hz, &tones);
    TEST_ASSERT_EQUAL_UINT16(523, hz[1]);
    TEST_ASSERT_EQUAL_UINT16(523, hz[9]);
    TEST_ASSERT_EQUAL_UINT16(0, hz[10]);    // промежуток в конце ноты
    TEST_ASSERT_EQUAL_UINT16(0, hz[15]);    // пауза
    TEST_ASSERT_EQUAL_UINT16(0, hz[25]);
    TEST_ASSERT_EQUAL_UINT16(659, hz[31]);
    // моторами — не раньше 1.2 с после DISARM: пока тонов нет
    TEST_ASSERT_TRUE(tones.empty());
    TEST_ASSERT_FALSE(pl.holdArm(now));
    // конец мелодии — пауза 1 с и снова (только пока тумблер включён)
    hz.clear();
    run(now, 120, false, false, true, &hz, &tones);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, hz[50]);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, hz[95]);
    TEST_ASSERT_EQUAL_UINT16(523, hz[96]);
    TEST_ASSERT_EQUAL_UINT16(523, hz[100]);
    // через 1.2 с после DISARM — тоны моторами (C — 1, E — 5); ARM ждёт 1.2 с
    TEST_ASSERT_EQUAL(1, static_cast<int>(tones.size()));
    TEST_ASSERT_EQUAL(1, tones[0]);
    run(now, 30, false, false, true, nullptr, &tones);
    TEST_ASSERT_EQUAL(2, static_cast<int>(tones.size()));
    TEST_ASSERT_EQUAL(5, tones[1]);
    TEST_ASSERT_TRUE(pl.holdArm(now));
    // пилот держит ARM — не играет; 1.2 с после тонов — ARM можно
    hz.clear();
    run(now, 130, false, true, true, &hz);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, hz[129]);
    TEST_ASSERT_FALSE(pl.isPlaying());
    TEST_ASSERT_FALSE(pl.holdArm(now));
    // играет — включили ARM: замолчал сразу
    run(now, 5, false, false, true);
    TEST_ASSERT_TRUE(pl.isPlaying());
    run(now, 1, false, true, true);
    TEST_ASSERT_FALSE(pl.isPlaying());
    // тумблер выключили — замолчал
    run(now, 1, false, false, true);
    TEST_ASSERT_TRUE(pl.isPlaying());
    run(now, 1, false, false, false);
    TEST_ASSERT_FALSE(pl.isPlaying());
    // «послушать» — один раз, без повтора; без моторов (при включении)
    TEST_ASSERT_TRUE(pl.playOnce(false, false));
    tones.clear();
    hz.clear();
    run(now, 200, false, false, false, &hz, &tones);
    TEST_ASSERT_EQUAL_UINT16(523, hz[1]);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, hz[150]);
    TEST_ASSERT_TRUE(tones.empty());
    TEST_ASSERT_FALSE(pl.playOnce(true));   // в ARM — нет
    TEST_ASSERT_TRUE(pl.playOnce(false));
    pl.stop();
    TEST_ASSERT_FALSE(pl.isPlaying());
}

void test_melody_param_cli_and_storage()
{
    CopterParams& p = five5Params();
    TEST_ASSERT_EQUAL_STRING(MELODY_DEFAULT, p.text(PARAM_BEEPER_MELODY, 0));
    TEST_ASSERT_FALSE(p.isSet(PARAM_BEEPER_MELODY, 0));
    char error[96] = {};
    // длинная (больше 16 букв) — целиком
    std::string tune = "song:d=8,o=5,b=140:";
    while (tune.size() + 4 <= MELODY_TEXT_MAX) tune += "c6,";
    tune += "e";
    TEST_ASSERT_TRUE(tune.size() > 100 && tune.size() <= MELODY_TEXT_MAX);
    TEST_ASSERT_TRUE_MESSAGE(p.parse(PARAM_BEEPER_MELODY, 0, tune.c_str(), error, sizeof(error)), error);
    TEST_ASSERT_EQUAL_STRING(tune.c_str(), p.text(PARAM_BEEPER_MELODY, 0));
    // не RTTTL — ошибка с номером символа, прежняя цела
    TEST_ASSERT_FALSE(p.parse(PARAM_BEEPER_MELODY, 0, "x:d=4:c,z", error, sizeof(error)));
    TEST_ASSERT_EQUAL_STRING("мелодия RTTTL, символ 9: нота — c d e f g a b или p", error);
    TEST_ASSERT_EQUAL_STRING(tune.c_str(), p.text(PARAM_BEEPER_MELODY, 0));
    // длиннее 128 — нет
    TEST_ASSERT_FALSE(p.parse(PARAM_BEEPER_MELODY, 0, (tune + ",c,c").c_str(), error, sizeof(error)));
    TEST_ASSERT_EQUAL_STRING("не длиннее 128 символов", error);

    // во флеш и обратно — целиком
    RamFlash flash;
    KeyValueStore kv(flash);
    TEST_ASSERT_TRUE(p.parse(PARAM_BEEPER_MELODY_MOTORS, 0, "ON", error, sizeof(error)));
    TEST_ASSERT_TRUE(p.save(kv));
    CopterParams q;
    TEST_ASSERT_TRUE(q.load(kv));
    TEST_ASSERT_EQUAL_STRING(tune.c_str(), q.text(PARAM_BEEPER_MELODY, 0));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, q.value(PARAM_BEEPER_MELODY_MOTORS));

    // CLI: diff показывает строку целиком; melody — «послушать» через порт
    struct MelodyPort : CliCapture
    {
        int plays = 0, stops = 0;
        bool melodyPreview(bool start) override
        {
            ++(start ? plays : stops);
            return true;
        }
    };
    Bench b;
    b.ctl.configure(p.tune());
    MelodyPort port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("diff");
    TEST_ASSERT_TRUE(has(port.take(), (std::string("set beeper_melody = ") + tune + "\r\n").c_str()));
    cli.execute("melody");
    TEST_ASSERT_TRUE(has(port.take(), "melody: song:"));
    cli.execute("melody stop");
    TEST_ASSERT_EQUAL(1, port.plays);
    TEST_ASSERT_EQUAL(1, port.stops);
    // своя по умолчанию — то же, что пусто
    cli.execute((std::string("set beeper_melody = ") + MELODY_DEFAULT).c_str());
    TEST_ASSERT_FALSE(p.isSet(PARAM_BEEPER_MELODY, 0));
    // режим MELODY — в списке режимов
    TEST_ASSERT_NOT_NULL(findBox(BOX_MELODY));
    TEST_ASSERT_EQUAL_STRING("MELODY", findBox(BOX_MELODY)->name);
}

// ---- 105: команды стиками ----

namespace
{
    // Стики в мкс (как в конфигураторе): газ, рыск, тангаж (верх — от себя), крен.
    CopterRc sticks(int thr, int yaw, int pit, int rol, bool armAssigned = true)
    {
        CopterRc rc;
        rc.linkOk = true;
        rc.throttle = (thr - 1000) / 1000.0f;
        rc.yaw = (yaw - 1500) / 500.0f;
        rc.pitch = -(pit - 1500) / 500.0f;
        rc.roll = (rol - 1500) / 500.0f;
        rc.armAssigned = armAssigned;
        return rc;
    }

    // Держать положение seconds; первая команда (или NONE).
    StickCommand hold(StickCommands& s, CopterRc rc, float seconds, bool armed = false, bool level = true,
                      bool disabled = false, int* count = nullptr)
    {
        StickCommand first;
        for (int i = 0; i < static_cast<int>(seconds * 1000.0f); ++i)
        {
            CopterRc r = rc;
            const StickCommand c = s.update(r, armed, false, level, disabled, 0.001f);
            if (c.action != StickAction::NONE)
            {
                if (first.action == StickAction::NONE) first = c;
                if (count) ++*count;
            }
        }
        return first;
    }
}

void test_stick_commands_like_betaflight()
{
    StickCommands s;
    const int LO = 1000, CE = 1500, HI = 2000;
    // калибровка гироскопа: газ низ, рыск влево, тангаж на себя
    int n = 0;
    StickCommand c = hold(s, sticks(LO, LO, LO, CE), 1.0f, false, true, false, &n);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::CALIBRATE_GYRO), static_cast<int>(c.action));
    TEST_ASSERT_EQUAL(1, n);   // один раз, пока стик не сдвинули
    // меньше 50 мс — не команда
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::NONE), static_cast<int>(hold(s, sticks(LO, LO, LO, CE), 0.03f).action));
    // профили PID: крен влево — 1, тангаж от себя — 2, крен вправо — 3
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    c = hold(s, sticks(LO, LO, CE, LO), 0.2f);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::PID_PROFILE), static_cast<int>(c.action));
    TEST_ASSERT_EQUAL(0, c.value);
    c = hold(s, sticks(LO, LO, HI, CE), 0.2f);
    TEST_ASSERT_EQUAL(1, c.value);
    c = hold(s, sticks(LO, LO, CE, HI), 0.2f);
    TEST_ASSERT_EQUAL(2, c.value);
    // save; калибровка акселерометра — газ верх
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::SAVE), static_cast<int>(hold(s, sticks(LO, LO, LO, HI), 0.2f).action));
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::CALIBRATE_ACC), static_cast<int>(hold(s, sticks(HI, LO, LO, CE), 0.2f).action));
    // ANGLE: газ верх + тангаж от себя — горизонт носом вниз, с повтором раз в 0.25 с
    n = 0;
    c = hold(s, sticks(HI, CE, HI, CE), 1.0f, false, true, false, &n);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::TRIM), static_cast<int>(c.action));
    TEST_ASSERT_EQUAL(1, c.trimPitch);
    TEST_ASSERT_EQUAL(0, c.trimRoll);
    TEST_ASSERT_EQUAL(4, n);
    c = hold(s, sticks(HI, CE, CE, LO), 0.2f);
    TEST_ASSERT_EQUAL(-1, c.trimRoll);
    // ACRO: те же положения — профиль расходов
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    c = hold(s, sticks(HI, CE, CE, LO), 0.2f, false, false);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::RATE_PROFILE), static_cast<int>(c.action));
    TEST_ASSERT_EQUAL(3, c.value);
    // ARM, режим STICK COMMANDS DISABLE, нет связи — ничего
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    TEST_ASSERT_EQUAL(0, static_cast<int>(hold(s, sticks(LO, LO, LO, CE), 0.5f, true).action));
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    TEST_ASSERT_EQUAL(0, static_cast<int>(hold(s, sticks(LO, LO, LO, CE), 0.5f, false, true, true).action));
    CopterRc lost = sticks(LO, LO, LO, CE);
    lost.linkOk = false;
    TEST_ASSERT_EQUAL(0, static_cast<int>(hold(s, lost, 0.5f).action));
    // min_check / max_check: 1100 — уже не «низ», если min_check 1050
    hold(s, sticks(CE, CE, CE, CE), 0.1f);
    TEST_ASSERT_EQUAL(0, static_cast<int>(hold(s, sticks(1100, LO, LO, CE), 0.2f).action));
    s.configure(1150, 1900);
    TEST_ASSERT_EQUAL(static_cast<int>(StickAction::CALIBRATE_GYRO), static_cast<int>(hold(s, sticks(1100, LO, LO, CE), 0.2f).action));
}

// ARM стиками, когда ARM нет в таблице режимов: через контроллер со всеми проверками.
void test_stick_arming_without_arm_switch()
{
    Bench b;
    StickCommands s;
    auto run = [&](CopterRc rc, float seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 1000.0f); ++i)
        {
            CopterRc r = rc;
            s.update(r, b.ctl.isArmed(), b.ctl.getStatus().airborne, true, false, 0.001f);
            b.out = b.ctl.update(b.sens, r);
        }
    };
    const int LO = 1000, CE = 1500, HI = 2000;
    run(sticks(LO, CE, CE, CE, false), 2.5f);
    TEST_ASSERT_TRUE(s.usingSticksToArm());
    TEST_ASSERT_EQUAL_HEX32(0, b.ctl.getStatus().armBlockers);   // не NO_ARM_SWITCH — ARM стиками
    run(sticks(LO, HI, CE, CE, false), 0.4f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());   // меньше 0.5 с
    run(sticks(LO, HI, CE, CE, false), 0.2f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());
    run(sticks(LO, CE, CE, CE, false), 0.5f);
    TEST_ASSERT_TRUE(b.ctl.isArmed());   // отпустили — ARM остался
    run(sticks(LO, LO, CE, CE, false), 0.6f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());   // DISARM стиками на земле
    TEST_ASSERT_TRUE(s.disarmPosition());   // держат — DISARM_REPEAT
    // газ не внизу — ARM стиками нельзя (это не положение ARM)
    run(sticks(CE, HI, CE, CE, false), 1.0f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    // ARM в таблице есть — стики не армят
    run(sticks(LO, CE, CE, CE, true), 0.2f);
    run(sticks(LO, HI, CE, CE, true), 1.0f);
    TEST_ASSERT_FALSE(b.ctl.isArmed());
    TEST_ASSERT_FALSE(s.usingSticksToArm());
}

// CLI beeper / beacon как в BF; в diff — строками, а не set.
void test_cli_beeper_and_beacon()
{
    CopterParams& p = five5Params();
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("beeper -RX_LOST");
    TEST_ASSERT_EQUAL_STRING("beeper -RX_LOST\r\n", port.take().c_str());
    cli.execute("beeper -on_usb");
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(beeperBit(BeeperCondition::RX_LOST) | beeperBit(BeeperCondition::ON_USB)),
                            p.value(PARAM_BEEPER_OFF_FLAGS));
    cli.execute("beeper RX_LOST");
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(beeperBit(BeeperCondition::ON_USB)), p.value(PARAM_BEEPER_OFF_FLAGS));
    cli.execute("beeper -ALL");
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(BEEPER_ALL_MASK), p.value(PARAM_BEEPER_OFF_FLAGS));
    cli.execute("beeper ALL");
    cli.execute("beeper -ON_USB");
    port.take();
    cli.execute("beeper NO_SUCH");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: beeper: нет условия NO_SUCH"));
    cli.execute("beeper");
    std::string list = port.take();
    TEST_ASSERT_TRUE(has(list, "beeper GYRO_CALIBRATED\r\n"));
    TEST_ASSERT_TRUE(has(list, "beeper -ON_USB\r\n"));
    // маяк: только RX_LOST и RX_SET, по умолчанию оба выключены
    cli.execute("beacon");
    TEST_ASSERT_EQUAL_STRING("beacon -RX_LOST\r\nbeacon -RX_SET\r\n", port.take().c_str());
    cli.execute("beacon BAT_LOW");
    TEST_ASSERT_TRUE(has(port.take(), "###ОШИБКА: beacon: нет условия BAT_LOW"));
    cli.execute("beacon RX_LOST");
    port.take();
    cli.execute("diff");
    const std::string diff = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(diff, "\r\n# beeper\r\nbeeper -ON_USB\r\n\r\n# beacon\r\nbeacon RX_LOST\r\n"), diff.c_str());
    TEST_ASSERT_FALSE(has(diff, "beeper_off_flags"));
    TEST_ASSERT_FALSE(has(diff, "beacon RX_SET"));
    // help знает обе
    cli.execute("help");
    TEST_ASSERT_TRUE(has(port.take(), "beacon [-]RX_LOST|RX_SET"));
    p.resetAll();
}

// MSP_BEEPER_CONFIG / MSP_SET_BEEPER_CONFIG (вкладка конфигуратора BF) и min/max_check в RX_CONFIG.
void test_msp_beeper_config()
{
    MspBench m;
    std::vector<uint8_t> r = m.get(184);
    TEST_ASSERT_EQUAL(9, static_cast<int>(r.size()));
    TEST_ASSERT_EQUAL_HEX32(0, le32(r, 0));
    TEST_ASSERT_EQUAL_UINT8(1, r[4]);
    TEST_ASSERT_EQUAL_HEX32(DSHOT_BEACON_ALLOWED, le32(r, 5));
    std::vector<uint8_t> p;
    TEST_ASSERT_TRUE(m.ask(185, { 0x05, 0x00, 0x00, 0xFF, 4, 0x00, 0x02, 0x00, 0x00 }, p));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, m.params.value(PARAM_BEEPER_OFF_FLAGS));   // старший байт — не условия
    TEST_ASSERT_EQUAL_FLOAT(4.0f, m.params.value(PARAM_BEEPER_DSHOT_BEACON_TONE));
    TEST_ASSERT_EQUAL_FLOAT(512.0f, m.params.value(PARAM_DSHOT_BEACON_OFF_FLAGS));   // RX_SET выключен, RX_LOST — маяк
    r = m.get(44);
    TEST_ASSERT_EQUAL_UINT16(1900, le16(r, 1));
    TEST_ASSERT_EQUAL_UINT16(1050, le16(r, 5));
    m.params.resetAll();
}

// serialrx_provider в MSP_RX_CONFIG — номерами BF (SPEK1024 0, SPEK2048 1, SBUS 2, IBUS 7, CRSF 9, FPORT 12, SRXL2 13, GHST 14).
void test_msp_rx_config_provider_uses_bf_numbers()
{
    MspBench m;
    const uint8_t bf[] = { 7, 2, 9, 14, 12, 0, 1, 13 };
    for (uint8_t ours = 0; ours < 8; ++ours)
    {
        m.params.setValue(PARAM_SERIALRX_PROVIDER, 0, ours);
        TEST_ASSERT_EQUAL_UINT8(bf[ours], m.get(44)[0]);
    }
    std::vector<uint8_t> payload = m.get(44);
    std::vector<uint8_t> p;
    payload[0] = 12;
    TEST_ASSERT_TRUE(m.ask(45, payload, p));
    TEST_ASSERT_EQUAL_FLOAT(4.0f, m.params.value(PARAM_SERIALRX_PROVIDER));
    payload[0] = 3;   // SUMD — не умеем: протокол не меняется
    TEST_ASSERT_TRUE(m.ask(45, payload, p));
    TEST_ASSERT_EQUAL_FLOAT(4.0f, m.params.value(PARAM_SERIALRX_PROVIDER));
    m.params.resetAll();
}

namespace
{
    // Кадр CRSF с пульта: 0xC8 длина тип 0xC8 0xEA состояние данные… CRC.
    std::vector<uint8_t> crsfMspFrame(uint8_t type, uint8_t status, const std::vector<uint8_t>& data)
    {
        std::vector<uint8_t> f = { CRSF_ADDRESS_FC, static_cast<uint8_t>(data.size() + 5), type, CRSF_ADDRESS_FC,
                                   CRSF_ADDRESS_RADIO, status };
        f.insert(f.end(), data.begin(), data.end());
        f.push_back(crsfCrc(f.data() + 2, static_cast<uint8_t>(f.size() - 2)));
        return f;
    }

    // Все куски ответа: проверить кадры, склеить MSP-часть (без байтов состояния).
    std::vector<uint8_t> crsfMspReply(CrsfMsp& c, std::vector<uint8_t>& statuses)
    {
        std::vector<uint8_t> msg;
        uint8_t f[CrsfMsp::MAX_FRAME];
        uint8_t n;
        while ((n = c.next(f)) != 0)
        {
            TEST_ASSERT_TRUE(n <= CrsfMsp::MAX_FRAME);
            TEST_ASSERT_EQUAL_UINT8(n - 2, f[1]);
            TEST_ASSERT_EQUAL_HEX8(CRSF_FRAME_MSP_RESP, f[2]);
            TEST_ASSERT_EQUAL_HEX8(CRSF_ADDRESS_RADIO, f[3]);
            TEST_ASSERT_EQUAL_HEX8(CRSF_ADDRESS_FC, f[4]);
            TEST_ASSERT_EQUAL_HEX8(crsfCrc(f + 2, static_cast<uint8_t>(n - 3)), f[n - 1]);
            statuses.push_back(f[5]);
            msg.insert(msg.end(), f + 6, f + n - 1);
        }
        return msg;
    }

    bool crsfFeed(CrsfMsp& c, const std::vector<uint8_t>& f) { return c.feed(f.data(), static_cast<uint8_t>(f.size())); }
}

// 188: MSP через CRSF — запрос с пульта, ответ кусками, запись с пульта, VTX Admin.
void test_crsf_msp_from_radio()
{
    MspBench m;
    CrsfMsp c;
    msp::Writer w;

    // MSP_API_VERSION, v1, один кусок: состояние = первый (0x10) | v1 (0x20) | номер 0
    TEST_ASSERT_TRUE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x30, { 0, 1, 1 })));   // + xor в конце
    TEST_ASSERT_TRUE(c.wantsReply());
    TEST_ASSERT_EQUAL_UINT16(1, c.request().cmd);
    TEST_ASSERT_TRUE(m.msp.process(c.request(), w, m.nowMs));
    c.reply(true, w.buf, w.length);
    std::vector<uint8_t> st;
    std::vector<uint8_t> r = crsfMspReply(c, st);
    TEST_ASSERT_EQUAL(1, static_cast<int>(st.size()));
    TEST_ASSERT_EQUAL_HEX8(0x30, st[0] & 0xF0);
    TEST_ASSERT_EQUAL(6, static_cast<int>(r.size()));   // размер, команда, 3 байта, xor
    TEST_ASSERT_EQUAL_UINT8(3, r[0]);
    TEST_ASSERT_EQUAL_UINT8(1, r[1]);
    TEST_ASSERT_EQUAL_UINT8(46, r[4]);
    TEST_ASSERT_EQUAL_HEX8(3 ^ 1 ^ 0 ^ 1 ^ 46, r[5]);

    // длинный ответ (BOXNAMES) — несколькими кусками, «первый» только у первого, номера подряд
    TEST_ASSERT_TRUE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x31, { 0, 116 })));
    w = msp::Writer();
    TEST_ASSERT_TRUE(m.msp.process(c.request(), w, m.nowMs));
    TEST_ASSERT_TRUE(w.length > 2 * CrsfMsp::CHUNK);
    c.reply(true, w.buf, w.length);
    st.clear();
    r = crsfMspReply(c, st);
    TEST_ASSERT_TRUE(st.size() >= 3);
    TEST_ASSERT_TRUE((st[0] & 0x10) != 0);
    for (size_t i = 1; i < st.size(); ++i)
    {
        TEST_ASSERT_EQUAL_HEX8(0, st[i] & 0x10);
        TEST_ASSERT_EQUAL_UINT8((st[i - 1] + 1) & 0x0F, st[i] & 0x0F);
    }
    TEST_ASSERT_EQUAL_UINT8(255, r[0]);   // длиннее 254 — jumbo: 255, команда, размер u16
    TEST_ASSERT_EQUAL_UINT16(w.length, le16(r, 2));
    TEST_ASSERT_EQUAL(static_cast<int>(w.length) + 5, static_cast<int>(r.size()));
    TEST_ASSERT_EQUAL_MEMORY(w.buf, r.data() + 4, w.length);

    // запись PID с пульта кусками по 8 байт (так шлёт Lua): 15 байт + xor
    std::vector<uint8_t> pid = m.get(112);
    pid[0] = 61;
    std::vector<uint8_t> body = { static_cast<uint8_t>(pid.size()), 202 };
    body.insert(body.end(), pid.begin(), pid.end());
    uint8_t x = 0;
    for (uint8_t b : body) x ^= b;
    body.push_back(x);
    bool done = false;
    uint8_t seq = 5;
    for (size_t at = 0; at < body.size(); at += 7, seq = static_cast<uint8_t>((seq + 1) & 0x0F))
    {
        const std::vector<uint8_t> part(body.begin() + static_cast<long>(at),
                                        body.begin() + static_cast<long>(std::min(body.size(), at + 7)));
        TEST_ASSERT_FALSE(done);
        done = crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, static_cast<uint8_t>(0x20 | (at ? 0 : 0x10) | seq), part));
    }
    TEST_ASSERT_TRUE(done);
    w = msp::Writer();
    TEST_ASSERT_TRUE(m.msp.process(c.request(), w, m.nowMs));
    TEST_ASSERT_EQUAL_FLOAT(61.0f, m.params.value(PARAM_P_ROLL));

    // кусок пропал — запрос не собирается, ждём новый первый
    const uint32_t dropped = c.dropped;
    TEST_ASSERT_FALSE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x30, { 15, 202, 1, 2, 3 })));
    TEST_ASSERT_FALSE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x02, { 4, 5, 6 })));
    TEST_ASSERT_EQUAL_UINT32(dropped + 1, c.dropped);

    // незнакомая команда — ответ с битом ошибки
    TEST_ASSERT_TRUE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x30, { 0, 199 })));
    w = msp::Writer();
    c.reply(m.msp.process(c.request(), w, m.nowMs), w.buf, w.length);
    st.clear();
    crsfMspReply(c, st);
    TEST_ASSERT_EQUAL_HEX8(0x80, st[0] & 0x80);

    // VTX Admin ELRS: запись 0x7C без ответа — R3 (номер 4·8+2), уровень 2
    TEST_ASSERT_TRUE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_WRITE, 0x30, { 4, 89, 34, 0, 2, 0 })));
    TEST_ASSERT_FALSE(c.wantsReply());
    w = msp::Writer();
    TEST_ASSERT_TRUE(m.msp.process(c.request(), w, m.nowMs));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, m.params.value(PARAM_VTX_BAND));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, m.params.value(PARAM_VTX_CHANNEL));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, m.params.value(PARAM_VTX_POWER));
    TEST_ASSERT_TRUE(m.msp.blocksArming(m.nowMs));   // до MSP_EEPROM_WRITE — ARM нельзя
    VtxState vs;
    vs.online = true;
    vs.protocol = VtxProtocol::TRAMP;
    m.msp.setVtx(&vs, 5);
    std::vector<uint8_t> v = m.get(88);
    TEST_ASSERT_EQUAL_UINT8(0, v[0]);   // vtx_protocol = NONE — «не поддерживается»
    m.params.setValue(PARAM_VTX_PROTOCOL, 0, 0.0f);
    v = m.get(88);
    TEST_ASSERT_EQUAL(15, static_cast<int>(v.size()));
    TEST_ASSERT_EQUAL_UINT8(4, v[0]);   // Tramp
    TEST_ASSERT_EQUAL_UINT8(5, v[1]);
    TEST_ASSERT_EQUAL_UINT8(3, v[2]);
    TEST_ASSERT_EQUAL_UINT8(2, v[3]);
    TEST_ASSERT_EQUAL_UINT16(5732, le16(v, 5));
    TEST_ASSERT_EQUAL_UINT8(5, v[14]);
    // частота числом
    TEST_ASSERT_TRUE(m.ask(89, { 0xA8, 0x16 }, v));   // 5800
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.params.value(PARAM_VTX_BAND));
    TEST_ASSERT_EQUAL_FLOAT(5800.0f, m.params.value(PARAM_VTX_FREQ));
    TEST_ASSERT_FALSE(m.ask(89, { 0xFF, 0xFF }, v));
    TEST_ASSERT_TRUE(m.ask(250, {}, v));
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs));
    m.params.resetAll();
}

namespace
{
    uint16_t g16(const uint8_t* p, size_t at) { return static_cast<uint16_t>(p[at] | p[at + 1] << 8); }
    uint32_t g32(const uint8_t* p, size_t at) { return static_cast<uint32_t>(g16(p, at) | static_cast<uint32_t>(g16(p, at + 2)) << 16); }
}

// 115b: телеметрия GHST — кадры 0x89, длина 12, CRC по типу и данным; поля по описанию Ghost.
void test_ghst_telemetry_frames()
{
    GhstTelemetryData d;
    d.volts = 16.42f;
    d.amps = 23.5f;
    d.mahDrawn = 1234.0f;
    d.armed = false;
    uint8_t f[GhstTelemetry::MAX_FRAME];

    TEST_ASSERT_EQUAL_UINT8(14, GhstTelemetry::build(0, d, f));
    TEST_ASSERT_EQUAL_HEX8(ghst::ADDRESS_RX, f[0]);
    TEST_ASSERT_EQUAL_UINT8(12, f[1]);
    TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_PACK, f[2]);
    TEST_ASSERT_EQUAL_HEX8(crsfCrc(f + 2, 11), f[13]);
    TEST_ASSERT_EQUAL_UINT16(1642, g16(f, 3));     // 10 мВ
    TEST_ASSERT_EQUAL_UINT16(2350, g16(f, 5));     // 10 мА
    TEST_ASSERT_EQUAL_UINT16(123, g16(f, 7));      // 10 мА·ч
    TEST_ASSERT_EQUAL_HEX8(0x01, f[10]);            // DISARMED
    d.armed = true;
    d.cellVoltage = true;
    d.cellVolts = 4.05f;
    GhstTelemetry::build(0, d, f);
    TEST_ASSERT_EQUAL_UINT16(405, g16(f, 3));
    TEST_ASSERT_EQUAL_HEX8(0x00, f[10]);

    // без координат GPS-кадров нет, без компаса и баро — курса/высоты тоже
    TEST_ASSERT_EQUAL_UINT8(0, GhstTelemetry::build(1, d, f));
    TEST_ASSERT_EQUAL_UINT8(0, GhstTelemetry::build(2, d, f));
    TEST_ASSERT_EQUAL_UINT8(0, GhstTelemetry::build(3, d, f));
    GhstTelemetry t;
    for (int i = 0; i < 5; ++i)
    {
        TEST_ASSERT_EQUAL_UINT8(14, t.next(d, f));
        TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_PACK, f[2]);
    }

    d.gps = true;
    d.latitude = 55.7558;
    d.longitude = -37.6173;
    d.altitudeM = 180.4f;
    d.speedMs = 12.34f;
    d.courseDeg = -90.0f;
    d.satellites = 14;
    d.homeSet = true;
    d.homeDistM = 1234.0f;
    d.homeBearingDeg = 271.6f;
    GhstTelemetry::build(1, d, f);
    TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_GPS_PRIMARY, f[2]);
    TEST_ASSERT_EQUAL_INT32(557558000, static_cast<int32_t>(g32(f, 3)));
    TEST_ASSERT_EQUAL_INT32(-376173000, static_cast<int32_t>(g32(f, 7)));
    TEST_ASSERT_EQUAL_INT16(180, static_cast<int16_t>(g16(f, 11)));
    GhstTelemetry::build(2, d, f);
    TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_GPS_SECONDARY, f[2]);
    TEST_ASSERT_EQUAL_UINT16(1234, g16(f, 3));     // см/с
    TEST_ASSERT_EQUAL_UINT16(2700, g16(f, 5));     // −90° → 270.0
    TEST_ASSERT_EQUAL_UINT8(14, f[7]);
    TEST_ASSERT_EQUAL_UINT16(123, g16(f, 8));      // по 10 м
    TEST_ASSERT_EQUAL_UINT16(272, g16(f, 10));
    TEST_ASSERT_EQUAL_HEX8(0x03, f[12]);            // фикс + дом

    d.hasMag = true;
    d.hasBaro = true;
    d.yawDeg = 359.96f;
    d.heightM = -12.6f;
    d.climbMs = 3.0f;                               // 300 см/с → предел байта 127
    GhstTelemetry::build(3, d, f);
    TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_MAGBARO, f[2]);
    TEST_ASSERT_EQUAL_UINT16(3599, g16(f, 3));
    TEST_ASSERT_EQUAL_INT16(-13, static_cast<int16_t>(g16(f, 5)));
    TEST_ASSERT_EQUAL_INT8(127, static_cast<int8_t>(f[7]));
    TEST_ASSERT_EQUAL_HEX8(0x07, f[12]);
    d.climbMs = -0.5f;
    GhstTelemetry::build(3, d, f);
    TEST_ASSERT_EQUAL_INT8(-50, static_cast<int8_t>(f[7]));

    // по кругу: батарея, GPS-1, GPS-2, курс/высота
    const uint8_t order[] = { ghst::FRAME_PACK, ghst::FRAME_GPS_PRIMARY, ghst::FRAME_GPS_SECONDARY, ghst::FRAME_MAGBARO };
    GhstTelemetry t2;
    for (int i = 0; i < 8; ++i)
    {
        t2.next(d, f);
        TEST_ASSERT_EQUAL_HEX8(order[i % 4], f[2]);
    }
}

// 115b: MSP по GHST — запрос кусками по 10 байт (0x21), ответ кадрами 0x28 по 6 байт.
void test_ghst_msp_from_radio()
{
    MspBench m;
    MspChunks core;
    GhstMsp gh(core);
    MspChunks& g = core;
    msp::Writer w;
    const auto frame = [](uint8_t type, const std::vector<uint8_t>& chunk) {
        std::vector<uint8_t> f = { ghst::ADDRESS_FC, 12, type };
        f.insert(f.end(), chunk.begin(), chunk.end());
        f.resize(13, 0);
        f.push_back(crsfCrc(f.data() + 2, 11));
        return f;
    };
    const auto feed = [&](const std::vector<uint8_t>& f) { return gh.feed(f.data(), static_cast<uint8_t>(f.size())); };

    // MSP_API_VERSION v1: состояние 0x30, размер 0, команда 1
    TEST_ASSERT_TRUE(feed(frame(ghst::FRAME_MSP_REQ, { 0x30, 0, 1 })));
    TEST_ASSERT_TRUE(g.wantsReply());
    TEST_ASSERT_EQUAL_UINT16(1, g.request().cmd);
    TEST_ASSERT_TRUE(m.msp.process(g.request(), w, m.nowMs));
    g.reply(true, w.buf, w.length);

    std::vector<uint8_t> msg, st;
    uint8_t f[GhstMsp::MAX_FRAME];
    uint8_t n;
    while ((n = gh.next(f)) != 0)
    {
        TEST_ASSERT_EQUAL_UINT8(14, n);
        TEST_ASSERT_EQUAL_HEX8(ghst::ADDRESS_RX, f[0]);
        TEST_ASSERT_EQUAL_HEX8(ghst::FRAME_MSP_RESP, f[2]);
        TEST_ASSERT_EQUAL_HEX8(crsfCrc(f + 2, 11), f[13]);
        for (int i = 9; i < 13; ++i) TEST_ASSERT_EQUAL_HEX8(0, f[i]);   // после 6 байт куска — нули
        st.push_back(f[3]);
        msg.insert(msg.end(), f + 4, f + 9);
    }
    // ответ v1: размер 3, команда 1, 3 байта, xor = 6 байт → два куска по 5
    TEST_ASSERT_EQUAL(2, static_cast<int>(st.size()));
    TEST_ASSERT_EQUAL_HEX8(0x30, st[0] & 0xF0);
    TEST_ASSERT_EQUAL_HEX8(0x20, st[1] & 0xF0);
    TEST_ASSERT_EQUAL_UINT8((st[0] + 1) & 0x0F, st[1] & 0x0F);
    TEST_ASSERT_EQUAL_UINT8(3, msg[0]);
    TEST_ASSERT_EQUAL_UINT8(1, msg[1]);
    TEST_ASSERT_EQUAL_UINT8(46, msg[4]);
    TEST_ASSERT_EQUAL_HEX8(3 ^ 1 ^ 0 ^ 1 ^ 46, msg[5]);

    // запись (0x22) — без ответа; чужой адрес и чужой тип — мимо
    TEST_ASSERT_TRUE(feed(frame(ghst::FRAME_MSP_WRITE, { 0x31, 0, 1 })));
    TEST_ASSERT_FALSE(g.wantsReply());
    std::vector<uint8_t> other = frame(ghst::FRAME_MSP_REQ, { 0x32, 0, 1 });
    other[0] = 0x89;
    TEST_ASSERT_FALSE(feed(other));
    TEST_ASSERT_FALSE(feed(frame(0x10, { 0x33, 0, 1 })));
}

namespace
{
    // Запрос MSP v2 с пульта одним куском (так шлёт наш Lua-скрипт) -> ответ (данные без заголовка v2).
    bool crsfMspV2(MspBench& m, CrsfMsp& c, uint16_t cmd, const std::vector<uint8_t>& data, std::vector<uint8_t>& out)
    {
        std::vector<uint8_t> body = { 0, static_cast<uint8_t>(cmd), static_cast<uint8_t>(cmd >> 8),
                                      static_cast<uint8_t>(data.size()), static_cast<uint8_t>(data.size() >> 8) };
        body.insert(body.end(), data.begin(), data.end());
        TEST_ASSERT_TRUE(crsfFeed(c, crsfMspFrame(CRSF_FRAME_MSP_REQ, 0x50, body)));
        msp::Writer w;
        const bool ok = m.msp.process(c.request(), w, m.nowMs);
        c.reply(ok, w.buf, w.length);
        std::vector<uint8_t> st;
        const std::vector<uint8_t> r = crsfMspReply(c, st);
        TEST_ASSERT_TRUE(r.size() >= 5);
        TEST_ASSERT_EQUAL_UINT16(cmd, le16(r, 1));
        TEST_ASSERT_EQUAL_UINT16(r.size() - 5, le16(r, 3));
        out.assign(r.begin() + 5, r.end());
        return (st[0] & 0x80) == 0;
    }

    std::vector<uint8_t> nameBytes(const char* name, int32_t value = 0, bool withValue = false)
    {
        std::vector<uint8_t> d;
        if (withValue)
        {
            for (int i = 0; i < 4; ++i) d.push_back(static_cast<uint8_t>(static_cast<uint32_t>(value) >> (8 * i)));
        }
        d.insert(d.end(), name, name + strlen(name));
        return d;
    }
}

// Свой Lua-скрипт EdgeTX (tools/edgetx): настройка по имени (MSP2 0x4F00/0x4F01),
// имя модели пульта (0x4F02) — в живой кадр для «Перед полётом».
void test_crsf_msp_param_by_name_and_tx_model()
{
    MspBench m;
    CrsfMsp c;
    std::vector<uint8_t> r;

    // INT: тип 0, знаков 0, значение, границы
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F00, nameBytes("gps_rescue_return_alt"), r));
    TEST_ASSERT_EQUAL(14, static_cast<int>(r.size()));
    TEST_ASSERT_EQUAL_UINT8(0, r[0]);
    TEST_ASSERT_EQUAL_UINT8(0, r[1]);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(m.params.value(PARAM_GPS_RESCUE_RETURN_ALT)), static_cast<int32_t>(le32(r, 2)));
    TEST_ASSERT_EQUAL_INT32(5, static_cast<int32_t>(le32(r, 6)));
    TEST_ASSERT_EQUAL_INT32(1000, static_cast<int32_t>(le32(r, 10)));

    // ENUM: имена значений через запятую; имя без учёта регистра
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F00, nameBytes("TRAINING_LIMITS"), r));
    TEST_ASSERT_EQUAL_UINT8(2, r[0]);
    TEST_ASSERT_EQUAL_STRING("OFF,ON", std::string(r.begin() + 14, r.end()).c_str());

    // запись: ответ — новое значение; без сохранения ARM нельзя, как после MSP_SET_*
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F01, nameBytes("training_max_alt", 35, true), r));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, m.params.value(PARAM_TRAINING_MAX_ALT));
    TEST_ASSERT_EQUAL_INT32(35, static_cast<int32_t>(le32(r, 2)));
    TEST_ASSERT_TRUE(m.msp.hasUnsaved());
    // вне границ и незнакомое имя — ошибка, значение не меняется
    TEST_ASSERT_FALSE(crsfMspV2(m, c, 0x4F01, nameBytes("training_max_alt", 501, true), r));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, m.params.value(PARAM_TRAINING_MAX_ALT));
    TEST_ASSERT_FALSE(crsfMspV2(m, c, 0x4F00, nameBytes("no_such_param"), r));

    // FLOAT — в тысячных
    for (int i = 0; i < PARAM_COUNT; ++i)
    {
        const ParamInfo& info = paramInfo(static_cast<ParamId>(i));
        if (info.type != ParamType::FLOAT || info.scope != ParamScope::MASTER) continue;
        TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F00, nameBytes(info.name), r));
        TEST_ASSERT_EQUAL_UINT8(1, r[0]);
        TEST_ASSERT_EQUAL_UINT8(3, r[1]);
        TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(lroundf(info.max * 1000.0f)), static_cast<int32_t>(le32(r, 10)));
        break;
    }

    // ARM: читать можно, писать нельзя
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 250, {}, r));   // EEPROM_WRITE: иначе ARM запрещён
    TEST_ASSERT_TRUE(m.bench.armAfterBoot());
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F00, nameBytes("training_max_alt"), r));
    TEST_ASSERT_FALSE(crsfMspV2(m, c, 0x4F01, nameBytes("training_max_alt", 40, true), r));
    TEST_ASSERT_EQUAL_FLOAT(35.0f, m.params.value(PARAM_TRAINING_MAX_ALT));
    m.bench.rc.armSwitch = false;
    m.bench.run(0.01f);

    // имя модели пульта: ответ — имя коптера; кавычки выбрасываются (живой кадр — JSON)
    m.params.setText(PARAM_CRAFT_NAME, 0, "SEVEN");
    TEST_ASSERT_EQUAL_STRING("", m.msp.txModelName());
    TEST_ASSERT_TRUE(crsfMspV2(m, c, 0x4F02, nameBytes("Se\"ven 7in long name!"), r));
    TEST_ASSERT_EQUAL_STRING("SEVEN", std::string(r.begin(), r.end()).c_str());
    TEST_ASSERT_EQUAL_STRING("Seven 7in long n", m.msp.txModelName());
}


// P09: учебные ограничения — настройки, логика, OSD.
void test_training_limits_params_and_logic()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_FALSE(s.training.enabled);   // по умолчанию выключены: включает Studio новичку
    TEST_ASSERT_EQUAL_FLOAT(50.0f, s.training.maxAltM);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, s.training.maxDistM);
    TEST_ASSERT_TRUE(p.parse(PARAM_TRAINING_LIMITS, 0, "ON", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_TRAINING_MAX_SPEED, 0, "36", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_TRAINING_MAX_ANGLE, 0, "90", err, sizeof(err)));
    p.applyTo(s);
    TEST_ASSERT_TRUE(s.training.enabled);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, s.training.maxSpeedMs);
    p.resetAll();

    TrainingSettings t;
    t.enabled = true;
    t.maxAltM = 20.0f;
    t.maxDistM = 100.0f;
    t.maxAngleDeg = 30.0f;
    t.maxSpeedMs = 10.0f;
    TrainingLimits l;
    l.configure(t);
    const float dt = 0.001f;

    // наклон: не больше предела; быстрее предела скорости — плавно меньше
    l.update(5.0f, true, 10.0f, 0.0f, true, 5.0f, true, dt);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, l.angleCap(60.0f));
    TEST_ASSERT_EQUAL_FLOAT(25.0f, l.angleCap(25.0f));
    for (int i = 0; i < 1000; ++i) l.update(5.0f, true, 10.0f, 0.0f, true, 15.0f, true, dt);
    TEST_ASSERT_TRUE(l.flags() & TRAINING_SPEED);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 30.0f * TrainingLimits::SPEED_MIN_K, l.angleCap(60.0f));
    for (int i = 0; i < 1000; ++i) l.update(5.0f, true, 10.0f, 0.0f, true, 5.0f, true, dt);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, l.angleCap(60.0f));

    // высота: далеко от потолка — газ не трогаем; у потолка на подъёме — срезан;
    // вниз — можно всегда; без барометра — предела нет
    TEST_ASSERT_EQUAL_FLOAT(0.9f, l.limitThrust(0.9f, 2.0f, 0.3f, 1.0f));
    l.update(19.0f, true, 10.0f, 0.0f, true, 0.0f, true, dt);
    TEST_ASSERT_TRUE(l.flags() & TRAINING_ALT);
    TEST_ASSERT_TRUE(l.limitThrust(0.9f, 3.0f, 0.3f, 1.0f) < 0.3f);
    TEST_ASSERT_EQUAL_FLOAT(0.1f, l.limitThrust(0.1f, 3.0f, 0.3f, 1.0f));
    TEST_ASSERT_TRUE(l.limitClimb(5.0f) < 1.5f);
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, l.limitClimb(-2.0f));
    l.update(19.0f, false, 10.0f, 0.0f, true, 0.0f, true, dt);
    TEST_ASSERT_EQUAL_FLOAT(0.9f, l.limitThrust(0.9f, 3.0f, 0.3f, 1.0f));
    TEST_ASSERT_FALSE(l.flags() & TRAINING_ALT);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, l.rescueCeilingM());

    // круг: у края — FENCE; не успеет остановиться — возврат; назад до 80 %
    // и не наружу — пилот; без дома — круга нет
    l.update(5.0f, true, 92.0f, 0.0f, true, 0.0f, true, dt);
    TEST_ASSERT_EQUAL_STRING("FENCE", trainingText(l.flags()));
    TEST_ASSERT_FALSE(l.wantReturn());
    l.update(5.0f, true, 70.0f, 12.0f, true, 12.0f, true, dt);   // 70 + 144/8 = 88 — успеет
    TEST_ASSERT_FALSE(l.wantReturn());
    l.update(5.0f, true, 85.0f, 12.0f, true, 12.0f, true, dt);   // 85 + 18 > 100
    TEST_ASSERT_TRUE(l.wantReturn());
    TEST_ASSERT_EQUAL_STRING("FENCE RETURN", trainingText(l.flags()));
    l.update(5.0f, true, 75.0f, 2.0f, true, 2.0f, true, dt);
    TEST_ASSERT_TRUE(l.wantReturn());   // внутри, но ещё летит наружу
    l.update(5.0f, true, 75.0f, -5.0f, true, 5.0f, true, dt);
    TEST_ASSERT_FALSE(l.wantReturn());
    l.update(5.0f, true, 150.0f, 5.0f, false, 5.0f, false, dt);
    TEST_ASSERT_FALSE(l.wantReturn());

    // выключены — ничего не держат
    t.enabled = false;
    l.configure(t);
    l.update(30.0f, true, 300.0f, 10.0f, true, 30.0f, true, dt);
    TEST_ASSERT_EQUAL(0, l.flags());
    TEST_ASSERT_EQUAL_FLOAT(60.0f, l.angleCap(60.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, l.rescueCeilingM());

    // OSD: в полёте, важнее LOW BATTERY; выключается osd_warn_training
    OsdData d;
    d.armed = true;
    d.training = "FENCE RETURN";
    d.batteryState = 2;
    TEST_ASSERT_EQUAL_STRING("FENCE RETURN", OsdScreen::warningText(d));
    TEST_ASSERT_TRUE(osdLayoutFrom(p).warn(OSD_WARN_TRAINING));
    TEST_ASSERT_TRUE(p.parse(PARAM_OSD_WARN_TRAINING, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("LOW BATTERY", OsdScreen::warningText(d, osdLayoutFrom(p)));
    p.resetAll();
}

// P44: геозабор — настройки, логика, радар и предупреждения в очках.
void test_geofence_params_logic_and_osd()
{
    CopterParams& p = five5Params();
    char err[96];
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_FALSE(s.geofence.enabled);
    TEST_ASSERT_EQUAL_FLOAT(200.0f, s.geofence.radiusM);
    TEST_ASSERT_EQUAL_FLOAT(120.0f, s.geofence.ceilingM);
    TEST_ASSERT_EQUAL(static_cast<int>(GeofenceNoGps::RETURN), static_cast<int>(s.geofence.noGps));
    TEST_ASSERT_TRUE(p.parse(PARAM_GEOFENCE, 0, "ON", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GEOFENCE_RADIUS, 0, "100", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GEOFENCE_NO_GPS, 0, "LAND", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_GEOFENCE_NO_GPS, 0, "FLY", err, sizeof(err)));
    p.applyTo(s);
    TEST_ASSERT_TRUE(s.geofence.circle());
    TEST_ASSERT_EQUAL(static_cast<int>(GeofenceNoGps::LAND), static_cast<int>(s.geofence.noGps));
    p.resetAll();

    GeofenceSettings g;
    g.enabled = true;
    g.radiusM = 100.0f;
    g.ceilingM = 30.0f;
    Geofence f;
    f.configure(g);
    f.reset();
    const float dt = 0.001f;

    // внутри, медленно — ничего; к краю быстро — наклон меньше
    f.update(10.0f, true, 20.0f, 2.0f, 2.0f, true, true, dt);
    TEST_ASSERT_EQUAL(0, f.flags());
    TEST_ASSERT_EQUAL_FLOAT(40.0f, f.angleCap(40.0f));
    TEST_ASSERT_EQUAL_FLOAT(80.0f, f.marginM());
    for (int i = 0; i < 1000; ++i) f.update(10.0f, true, 30.0f, 18.0f, 18.0f, true, true, dt);   // 30 + 7.2 + 54 < 100
    TEST_ASSERT_FALSE(f.wantReturn());
    TEST_ASSERT_TRUE(f.angleCap(40.0f) < 30.0f);   // тормозной путь при 2 м/с² — 81 м, а до края 70
    // точка остановки за краем — автомат, стики не слушаются
    f.update(10.0f, true, 55.0f, 16.0f, 16.0f, true, true, dt);   // 55 + 6.4 + 42.7 > 100
    TEST_ASSERT_TRUE(f.wantReturn());
    TEST_ASSERT_EQUAL_STRING("FENCE RETURN", geofenceText(f.flags()));
    // назад: внутри 80 %, но ещё наружу — держит; к дому — отпускает
    f.update(10.0f, true, 70.0f, 1.0f, 1.0f, true, true, dt);
    TEST_ASSERT_TRUE(f.wantReturn());
    f.update(10.0f, true, 70.0f, -3.0f, 3.0f, true, true, dt);
    TEST_ASSERT_FALSE(f.wantReturn());
    f.update(10.0f, true, 85.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_EQUAL_STRING("FENCE", geofenceText(f.flags()));
    f.update(10.0f, true, 101.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_TRUE(f.flags() & FENCE_OUTSIDE);
    TEST_ASSERT_TRUE(f.marginM() < 0.0f);
    f.update(10.0f, true, 60.0f, -2.0f, 2.0f, true, true, dt);
    TEST_ASSERT_FALSE(f.wantReturn());

    // потолок: газ срезан у потолка, без барометра — нет
    f.update(27.0f, true, 10.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_EQUAL_STRING("FENCE ALT", geofenceText(f.flags()));
    TEST_ASSERT_TRUE(f.limitThrust(0.9f, 3.0f, 0.3f, 1.0f) < 0.3f);
    TEST_ASSERT_TRUE(f.limitClimb(5.0f) < 3.0f);   // 3 м до потолка — не быстрее 2.6 м/с
    TEST_ASSERT_EQUAL_FLOAT(30.0f, f.rescueCeilingM());
    f.update(27.0f, false, 10.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_EQUAL_FLOAT(0.9f, f.limitThrust(0.9f, 3.0f, 0.3f, 1.0f));

    // GPS пропал: сразу FENCE NO GPS и наклон стиком наименьший; висел в 30 м
    // от дома — назад (RETURN), когда пилот в худшем случае мог бы достать до края; вернулся, внутри — пилоту не сразу, а через 2 с честного GPS
    f.reset();
    f.update(10.0f, true, 30.0f, 0.0f, 0.0f, true, true, dt);
    // худший случай: 30 м + разгон 8 м/с² — точка остановки за краем через ~2.1 с
    // после последнего фикса (потерю видно через 0.5 с)
    for (int i = 0; i < 1400; ++i) f.update(10.0f, true, 30.0f, 0.0f, 0.0f, false, true, dt);
    TEST_ASSERT_EQUAL_STRING("FENCE NO GPS", geofenceText(f.flags()));
    TEST_ASSERT_FALSE(f.wantReturn());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f * Geofence::MIN_ANGLE_K, f.angleCap(40.0f));
    for (int i = 0; i < 300; ++i) f.update(10.0f, true, 30.0f, 0.0f, 0.0f, false, true, dt);
    TEST_ASSERT_TRUE(f.wantReturn());
    for (int i = 0; i < 1000; ++i) f.update(10.0f, true, 30.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_TRUE(f.wantReturn());
    for (int i = 0; i < 1100; ++i) f.update(10.0f, true, 30.0f, 0.0f, 0.0f, true, true, dt);
    TEST_ASSERT_FALSE(f.wantReturn());
    // GPS пропал на скорости к краю — сразу назад, не ждать 3 с
    f.update(10.0f, true, 50.0f, 15.0f, 15.0f, true, true, dt);
    for (int i = 0; i < 100; ++i) f.update(10.0f, true, 50.0f, 15.0f, 15.0f, false, true, dt);
    TEST_ASSERT_TRUE(f.wantReturn());
    for (int i = 0; i < 2100; ++i) f.update(10.0f, true, 30.0f, -3.0f, 3.0f, true, true, dt);
    TEST_ASSERT_FALSE(f.wantReturn());
    // вернуть нечем — сесть; на земле — всё снято
    f.forceLand();
    f.update(10.0f, true, 30.0f, 0.0f, 0.0f, false, true, dt);
    TEST_ASSERT_EQUAL_STRING("FENCE LAND", geofenceText(f.flags()));
    f.update(0.0f, true, 30.0f, 0.0f, 0.0f, false, false, dt);
    TEST_ASSERT_FALSE(f.wantLand());
    // WARN — только предупреждение
    g.noGps = GeofenceNoGps::WARN;
    f.configure(g);
    f.reset();
    for (int i = 0; i < 5000; ++i) f.update(10.0f, true, 30.0f, 0.0f, 0.0f, false, true, dt);
    TEST_ASSERT_FALSE(f.wantReturn());
    TEST_ASSERT_FALSE(f.wantLand());
    // выключен — ничего
    g.enabled = false;
    f.configure(g);
    f.update(200.0f, true, 300.0f, 20.0f, 20.0f, false, true, dt);
    TEST_ASSERT_EQUAL(0, f.flags());
    TEST_ASSERT_EQUAL_FLOAT(40.0f, f.angleCap(40.0f));

    // OSD: важнее перегрузки и LOW BATTERY; выключается osd_warn_geofence
    OsdData d;
    d.armed = true;
    d.fence = "FENCE RETURN";
    d.overload = "ESC OVERLOAD";
    d.batteryState = 2;
    TEST_ASSERT_EQUAL_STRING("FENCE RETURN", OsdScreen::warningText(d));
    TEST_ASSERT_TRUE(p.parse(PARAM_OSD_WARN_GEOFENCE, 0, "OFF", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("ESC OVERLOAD", OsdScreen::warningText(d, osdLayoutFrom(p)));
    p.resetAll();

    // радар и расстояние: забор 100 м, коптер в 60 м к северу, нос на север —
    // дом сзади (внизу рамки), край впереди (вверху)
    d = OsdData();
    d.armed = true;
    d.home = true;
    d.fenceRadiusM = 100.0f;
    d.homeDistanceM = 60.0f;
    d.homeRelativeDeg = 180.0f;
    OsdScreen scr;
    scr.compose(d, osdLayoutFrom(p), nullptr);
    const OsdLayout l = osdLayoutFrom(p);
    const uint8_t mx = osdPosX(l.pos[OSD_FENCE_MAP]), my = osdPosY(l.pos[OSD_FENCE_MAP]);
    char line[200];
    int n = 0;
    for (int r = 0; r < OsdScreen::FENCE_MAP_ROWS; ++r)
    {
        line[n++] = '|';
        for (int c = 0; c < OsdScreen::FENCE_MAP_COLS; ++c)
        {
            const uint8_t ch = scr.at(static_cast<uint8_t>(my + r), static_cast<uint8_t>(mx + c));
            line[n++] = ch == osdsym::HOME ? 'H' : ch >= 0x60 && ch < 0x70 ? '^' : static_cast<char>(ch);
        }
        line[n++] = '|';
    }
    line[n] = 0;
    TEST_MESSAGE(line);
    // те же знаки рисует Studio (core/geofence.ts, fenceMap)
    TEST_ASSERT_EQUAL_STRING("|         ||  .....  || .. ^ .. ||..  H  ..|| .     . |", line);
    // нос — стрелка вверх в середине; дом — ниже; край — точки выше середины, ниже — нет
    TEST_ASSERT_EQUAL_HEX8(osdArrow(0.0f), scr.at(static_cast<uint8_t>(my + 2), static_cast<uint8_t>(mx + 4)));
    bool homeBelow = false, edgeAbove = false, edgeBelow = false;
    for (int r = 0; r < OsdScreen::FENCE_MAP_ROWS; ++r)
        for (int c = 0; c < OsdScreen::FENCE_MAP_COLS; ++c)
        {
            const uint8_t ch = scr.at(static_cast<uint8_t>(my + r), static_cast<uint8_t>(mx + c));
            if (ch == osdsym::HOME && r > 2) homeBelow = true;
            // по курсу (средний столбец): край впереди, сзади — нет (там дом)
            if (ch == '.' && r < 2 && c == 4) edgeAbove = true;
            if (ch == '.' && r > 2 && c == 4) edgeBelow = true;
        }
    TEST_ASSERT_TRUE(homeBelow);
    TEST_ASSERT_TRUE(edgeAbove);
    TEST_ASSERT_FALSE(edgeBelow);
    // расстояние до края: 40 м, стрелка вперёд
    const uint8_t fx = osdPosX(l.pos[OSD_FENCE]), fy = osdPosY(l.pos[OSD_FENCE]);
    TEST_ASSERT_EQUAL_HEX8(osdArrow(0.0f), scr.at(fy, fx));
    TEST_ASSERT_EQUAL('4', scr.at(fy, static_cast<uint8_t>(fx + 1)));
    TEST_ASSERT_EQUAL('0', scr.at(fy, static_cast<uint8_t>(fx + 2)));
    // из дома весь круг в рамке: точки со всех четырёх сторон
    d.homeDistanceM = 0.0f;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL('.', scr.at(my, static_cast<uint8_t>(mx + 4)));
    TEST_ASSERT_EQUAL('.', scr.at(static_cast<uint8_t>(my + 4), static_cast<uint8_t>(mx + 4)));
    TEST_ASSERT_EQUAL('.', scr.at(static_cast<uint8_t>(my + 2), mx));
    TEST_ASSERT_EQUAL('.', scr.at(static_cast<uint8_t>(my + 2), static_cast<uint8_t>(mx + 8)));
    // без забора или до ARM — ни радара, ни расстояния
    d.fenceRadiusM = 0.0f;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL(' ', scr.at(my, static_cast<uint8_t>(mx + 4)));
    TEST_ASSERT_EQUAL(' ', scr.at(fy, fx));
}

// Поле и запретные зоны геозабора (P44 б): таблица geozone, забор по
// ближайшей стороне, ARM только внутри, радар со сторонами, CLI и флеш.
namespace
{
    // точка в n м к северу и e м к востоку от 56° с. ш., 44° в. д.
    double polyLat(double n) { return 56.0 + n / 111194.92664; }
    double polyLon(double e) { return 44.0 + e / (111194.92664 * cos(56.0 * 3.14159265358979323846 / 180.0)); }
    std::string polyPoint(int zone, int i, double n, double e)
    {
        char s[96];
        snprintf(s, sizeof(s), "%d %d %.7f %.7f", zone, i, polyLat(n), polyLon(e));
        return s;
    }
}

void test_geofence_polygon_zones()
{
    GeoZoneTable t;
    char err[96];
    TEST_ASSERT_TRUE(t.isDefault());
    TEST_ASSERT_FALSE(t.parse("0 0 56 44", err, sizeof(err)));   // сначала тип
    TEST_ASSERT_TRUE(t.parse("0 FIELD", err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("8 FIELD", err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("0 1 56 44", err, sizeof(err)));   // точки по порядку
    TEST_ASSERT_TRUE(t.parse("0 0 56 44", err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("0 1 91 44", err, sizeof(err)));
    TEST_ASSERT_FALSE(t.parse("0 1 56 44x", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("меньше 3 точек", t.problem(0));
    // поле 200 м на север × 300 м на восток
    TEST_ASSERT_TRUE(t.parse(polyPoint(0, 1, 200, 0).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(0, 2, 200, 300).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(0, 3, 0, 300).c_str(), err, sizeof(err)));
    TEST_ASSERT_NULL(t.problem(0));
    // «бантик» — стороны пересекаются, такая зона не действует
    TEST_ASSERT_TRUE(t.parse("1 NOFLY", err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(1, 0, 10, 10).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(1, 1, 30, 30).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(1, 2, 10, 30).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(1, 3, 30, 10).c_str(), err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("стороны пересекаются", t.problem(1));
    // градусы точно до 1e-7 (без double), минус, округление 8-го знака
    TEST_ASSERT_TRUE(t.parse("1 0 -56.12345678 -0.5", err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT32(-561234568, t.zone(1).pts[0].latE7);
    TEST_ASSERT_EQUAL_INT32(-5000000, t.zone(1).pts[0].lonE7);
    TEST_ASSERT_TRUE(t.parse("1 clear", err, sizeof(err)));
    TEST_ASSERT_FALSE(t.used(1));
    std::vector<std::string> lines;
    t.formatZone(0, [&](const char* l) { lines.push_back(l); });
    TEST_ASSERT_EQUAL(5, lines.size());
    TEST_ASSERT_EQUAL_STRING("geozone 0 FIELD", lines[0].c_str());
    TEST_ASSERT_EQUAL_STRING("geozone 0 0 56.0000000 44.0000000", lines[1].c_str());
    char deg[16];
    GeoZoneTable::formatDegrees(-5000001, deg, sizeof(deg));
    TEST_ASSERT_EQUAL_STRING("-0.5000001", deg);
    uint8_t blob[GeoZoneTable::STORE_MAX];
    const size_t len = t.serialize(blob, sizeof(blob));
    TEST_ASSERT_EQUAL(2 + 2 + 4 * 8, len);
    GeoZoneTable back;
    TEST_ASSERT_TRUE(back.deserialize(blob, len));
    TEST_ASSERT_EQUAL(4, back.zone(0).count);
    TEST_ASSERT_EQUAL_INT32(t.zone(0).pts[2].lonE7, back.zone(0).pts[2].lonE7);
    blob[3] = 99;   // точек больше, чем может быть, — мусор не берём
    TEST_ASSERT_FALSE(back.deserialize(blob, len));
    TEST_ASSERT_TRUE(back.isDefault());

    // ---- забор: поле без круга, дом в 20 м от южного края ----
    GeofenceSettings g;
    g.enabled = true;
    g.radiusM = 0.0f;
    g.ceilingM = 0.0f;
    g.zones = &t;
    TEST_ASSERT_TRUE(g.area());
    Geofence f;
    f.configure(g);
    TEST_ASSERT_TRUE(f.hasPolygons());
    TEST_ASSERT_TRUE(f.armOutside());   // место ещё неизвестно — не армить
    f.updatePosition(polyLat(20), polyLon(150), 0, 0);
    TEST_ASSERT_FALSE(f.armOutside());
    f.reset();
    f.update(0, false, 0, 0, 0, true, true, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.0f, f.marginM());
    TEST_ASSERT_TRUE(f.polygonNearer());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 180.0f, f.edgeBearingDeg());   // ближний край — южный
    // летит на север 10 м/с: за 40 м до северного края успевает (тормозной путь 20.7 м)
    f.updatePosition(polyLat(160), polyLon(150), 10, 0);
    f.update(0, false, 0, 0, 10, true, true, 0.01f);
    TEST_ASSERT_FALSE(f.wantReturn());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, f.edgeBearingDeg());
    // за 19 м — уже нет: автомат ведёт назад
    f.updatePosition(polyLat(181), polyLon(150), 10, 0);
    f.update(0, false, 0, 0, 10, true, true, 0.01f);
    TEST_ASSERT_TRUE(f.wantReturn());
    TEST_ASSERT_TRUE(f.flags() & FENCE_RETURN);
    TEST_ASSERT_TRUE(f.angleCap(30.0f) < 30.0f);
    // вернулся вглубь, летит к дому — пилоту
    f.updatePosition(polyLat(120), polyLon(150), -5, 0);
    f.update(0, false, 0, 0, 5, true, true, 0.01f);
    TEST_ASSERT_FALSE(f.wantReturn());
    // ветром вынесло за край
    f.updatePosition(polyLat(210), polyLon(150), 0, 0);
    f.update(0, false, 0, 0, 0, true, true, 0.01f);
    TEST_ASSERT_TRUE(f.flags() & FENCE_OUTSIDE);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, -10.0f, f.marginM());
    TEST_ASSERT_TRUE(f.armOutside());

    // GPS пропал: худший случай считается от последнего запаса до стороны
    f.configure(g);
    f.updatePosition(polyLat(100), polyLon(150), 0, 0);
    f.reset();
    f.update(0, false, 0, 0, 0, true, true, 0.01f);
    for (int i = 0; i < 150; ++i) f.update(0, false, 0, 0, 0, false, true, 0.01f);
    TEST_ASSERT_FALSE(f.wantReturn());   // 1.5 с, запас 100 м — ещё не достать
    f.updatePosition(polyLat(180), polyLon(150), 0, 0);
    f.reset();
    f.update(0, false, 0, 0, 0, true, true, 0.01f);
    for (int i = 0; i < 150; ++i) f.update(0, false, 0, 0, 0, false, true, 0.01f);
    TEST_ASSERT_TRUE(f.wantReturn());    // запас 20 м — уже мог достать

    // ---- запретная зона 20 × 40 м посреди поля ----
    TEST_ASSERT_TRUE(t.parse("2 NOFLY", err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(2, 0, 60, 140).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(2, 1, 100, 140).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(2, 2, 100, 160).c_str(), err, sizeof(err)));
    TEST_ASSERT_TRUE(t.parse(polyPoint(2, 3, 60, 160).c_str(), err, sizeof(err)));
    f.configure(g);
    TEST_ASSERT_EQUAL(2, f.polygonCount());
    TEST_ASSERT_TRUE(f.polygonNoFly(1));
    f.updatePosition(polyLat(30), polyLon(150), 0, 0);
    f.reset();
    f.update(0, false, 0, 0, 0, true, true, 0.01f);
    f.updatePosition(polyLat(41), polyLon(150), 10, 0);   // к зоне 10 м/с, до неё 19 м
    f.update(0, false, 0, 0, 10, true, true, 0.01f);
    TEST_ASSERT_TRUE(f.wantReturn());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, f.edgeBearingDeg());
    // прямая отсюда через зону — нельзя (P44 б2), вдоль поля — можно, за край — нельзя
    TEST_ASSERT_TRUE(f.lineBlocked(60.0f, 0.0f));
    TEST_ASSERT_FALSE(f.lineBlocked(0.0f, 100.0f));
    TEST_ASSERT_TRUE(f.lineBlocked(0.0f, 200.0f));
    f.updatePosition(polyLat(80), polyLon(150), 0, 0);    // внутри зоны — не армить
    TEST_ASSERT_TRUE(f.armOutside());
    TEST_ASSERT_TRUE(f.marginM() < 0.0f);
    // круг и поле вместе: ближе круг — стрелка от дома
    g.radiusM = 50.0f;
    f.configure(g);
    f.updatePosition(polyLat(30), polyLon(150), 0, 0);
    f.reset();
    f.update(0, false, 45.0f, 0, 0, true, true, 0.01f);
    TEST_ASSERT_FALSE(f.polygonNearer());
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 5.0f, f.marginM());

    // ---- радар: сторона в 40 м впереди — строка точек над коптером, расстояние 40 ----
    CopterParams& p = five5Params();
    const OsdLayout l = osdLayoutFrom(p);
    OsdData d;
    d.armed = true;
    d.fencePolygon = true;
    d.fenceMarginM = 40.0f;
    d.fenceEdgeRelDeg = 0.0f;
    d.fenceScaleM = 100.0f;
    d.fenceEdgeCount = 1;
    const float edge[4] = { 40.0f, -200.0f, 40.0f, 200.0f };
    memcpy(d.fenceEdges[0], edge, sizeof(edge));
    OsdScreen scr;
    scr.compose(d, l, nullptr);
    const uint8_t mx = osdPosX(l.pos[OSD_FENCE_MAP]), my = osdPosY(l.pos[OSD_FENCE_MAP]);
    for (int c = 0; c < OsdScreen::FENCE_MAP_COLS; ++c)
    {
        TEST_ASSERT_EQUAL('.', scr.at(static_cast<uint8_t>(my + 1), static_cast<uint8_t>(mx + c)));
        TEST_ASSERT_EQUAL(' ', scr.at(my, static_cast<uint8_t>(mx + c)));
        TEST_ASSERT_EQUAL(' ', scr.at(static_cast<uint8_t>(my + 4), static_cast<uint8_t>(mx + c)));
    }
    TEST_ASSERT_EQUAL_HEX8(osdArrow(0.0f), scr.at(static_cast<uint8_t>(my + 2), static_cast<uint8_t>(mx + 4)));
    const uint8_t fx = osdPosX(l.pos[OSD_FENCE]), fy = osdPosY(l.pos[OSD_FENCE]);
    TEST_ASSERT_EQUAL_HEX8(osdArrow(0.0f), scr.at(fy, fx));
    TEST_ASSERT_EQUAL('4', scr.at(fy, static_cast<uint8_t>(fx + 1)));

    // ---- CLI: geozone, diff, save, «перезагрузка» ----
    RamFlash flash;
    {
        KeyValueStore kv(flash);
        CopterParams& cp = five5Params();
        Bench b;
        CliCapture port;
        CopterCli cli(cp, b.ctl, port);
        cli.setStore(&kv);
        TEST_ASSERT_TRUE(cli.enter());
        cli.execute("geozone 0 FIELD");
        for (int i = 0; i < 4; ++i)
        {
            const double n[4] = { 0, 200, 200, 0 }, e[4] = { 0, 0, 300, 300 };
            cli.execute(("geozone " + polyPoint(0, i, n[i], e[i])).c_str());
        }
        cli.execute("geozone 0 9 56 44");
        TEST_ASSERT_TRUE(has(port.take(), "по порядку"));
        cli.execute("geozone");
        TEST_ASSERT_TRUE(has(port.take(), "зона 0: годится"));
        cli.execute("diff");
        const std::string diff = port.take();
        TEST_ASSERT_TRUE(has(diff, "# geozone\r\ngeozone clear\r\ngeozone 0 FIELD\r\ngeozone 0 0 56.0000000 44.0000000"));
        cli.execute("save");
    }
    {
        KeyValueStore kv(flash);
        CopterParams cp;
        cp.begin(*findBuild("freestyle5"), 1000.0f, EscProtocol::ONESHOT125);
        cp.load(kv);
        TEST_ASSERT_EQUAL(4, cp.zones().zone(0).count);
        TEST_ASSERT_NULL(cp.zones().problem(0));
        CopterSettings s;
        cp.applyTo(s);
        TEST_ASSERT_FALSE(s.geofence.polygons());   // geofence выключен — поле не действует
        TEST_ASSERT_TRUE(cp.parse(PARAM_GEOFENCE, 0, "ON", err, sizeof(err)));
        cp.applyTo(s);
        TEST_ASSERT_TRUE(s.geofence.polygons());
        cp.resetAll();
        TEST_ASSERT_TRUE(cp.zones().isDefault());
    }
    TEST_ASSERT_EQUAL_STRING("FENCE", armBlockCode(ARM_BLOCK_FENCE));
}

// P45 а: след для возврата — запись по 3 м, прореживание, петли, высота пути.
void test_rescue_trail_record_thin_cut()
{
    RescueTrail t;
    t.record(0, 0, 0);
    t.record(1, 0, 0.5f);   // ближе 3 м — не пишется
    TEST_ASSERT_EQUAL(1, t.size());
    t.record(3.2f, 0, 0);
    t.record(3.2f, 0, 3.5f);   // вверх на 3.5 м — тоже точка
    TEST_ASSERT_EQUAL(3, t.size());
    float n, e, a;
    t.point(2, n, e, a);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 3.2f, n);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 3.5f, a);
    // 1.5 км на север: след не длиннее SIZE, первая точка — у дома, новая — последняя
    t.reset();
    for (int i = 0; i <= 500; ++i) t.record(i * 3.0f, 0, 10.0f);
    TEST_ASSERT_TRUE(t.size() <= RescueTrail::SIZE);
    TEST_ASSERT_TRUE(t.size() > RescueTrail::SIZE / 2);
    t.point(0, n, e, a);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, n);
    t.point(static_cast<uint8_t>(t.size() - 1), n, e, a);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 1500.0f, n);
    // новые точки — подробно (по 3 м), старые — реже
    float n2, e2, a2;
    t.point(static_cast<uint8_t>(t.size() - 2), n2, e2, a2);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 3.0f, n - n2);
    // туда и обратно: петля срезается — от конца сразу к точке у начала
    t.reset();
    for (int i = 0; i <= 10; ++i) t.record(i * 3.0f, 0, 10.0f);
    for (int i = 9; i >= 1; --i) t.record(i * 3.0f, 1.0f, 10.0f);
    const uint8_t cut = t.cutLoop(static_cast<uint8_t>(t.size() - 1), 6.0f, 1.0f, 10.0f);
    TEST_ASSERT_EQUAL(1, cut);
    TEST_ASSERT_EQUAL(t.size() - 1, t.cutLoop(static_cast<uint8_t>(t.size() - 1), 6.0f, 1.0f, 20.0f));   // по высоте далеко — нет
    // высота пути: 100 м на 20 м, потом вниз до 3 м
    t.reset();
    for (int i = 0; i <= 40; ++i) t.record(i * 3.0f, 0, 20.0f);
    for (int k = 18; k >= 3; k -= 3) t.record(120.0f, 0, static_cast<float>(k));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 20.0f, t.maxAltRecent(50.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 3.0f, t.maxAltAhead(static_cast<uint8_t>(t.size() - 1), 0.0f));
}

namespace
{
    // Полёт для следа: 30 м на север на 20 м, вниз до 3 м, 30 м на восток на 3 м.
    void trailFlight(GpsRescue& r, GpsInput& g, float lowAlt)
    {
        g.fix = true;
        g.sats = 12;
        g.home = true;
        g.headingTrusted = true;
        auto at = [&](float n, float e, float alt) {
            g.fresh = true;
            g.northM = n;
            g.eastM = e;
            r.track(g, alt, 0.1f, true);
        };
        for (int n = 0; n <= 30; ++n) at(static_cast<float>(n), 0, 20.0f);
        for (float alt = 20.0f; alt >= lowAlt; alt -= 1.0f) at(30.0f, 0, alt);
        for (int e = 0; e <= 30; ++e) at(30.0f, static_cast<float>(e), lowAlt);
    }

    // Возврат по следу «телепортом» — коптер ровно в точке, к которой идёт.
    int walkTrail(GpsRescue& r, GpsInput& g, float& alt)
    {
        int steps = 0;
        while (r.phase() == RescuePhase::TRAIL && steps < 300)
        {
            float n, e, a;
            r.trail().point(r.trailIndex(), n, e, a);
            g.fresh = true;
            g.northM = n;
            g.eastM = e;
            alt = a;
            r.track(g, alt, 0.1f, true);
            r.update(alt, 0, 0.1f);
            ++steps;
        }
        return steps;
    }
}

// Залетел под кроны (ниже, чем летал на последних 100 м) — домой сначала по
// следу до места, где был высоко, потом вверх и напрямую; над полем — как BF.
void test_gps_rescue_trail_under_canopy()
{
    {
        GpsRescue r;
        GpsInput g;
        trailFlight(r, g, 3.0f);
        r.start(3.0f, true);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::TRAIL), static_cast<int>(r.phase()));
        float alt = 3.0f;
        const int steps = walkTrail(r, g, alt);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::CLIMB), static_cast<int>(r.phase()));
        TEST_ASSERT_TRUE(steps > 10);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, 30.0f, g.northM);   // вышел там, где спускался
        TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, g.eastM);
        TEST_ASSERT_TRUE(alt >= 17.5f);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 30.0f, r.targetAltitude());   // 20 + initial_climb 10
    }
    {
        // весь полёт на 20 м — по следу незачем
        GpsRescue r;
        GpsInput g;
        trailFlight(r, g, 20.0f);
        r.start(20.0f, true);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::CLIMB), static_cast<int>(r.phase()));
        // но прямая домой через запретную зону — по следу (P44 б2)
        r.stop();
        r.setDirectBlocked(true);
        r.start(20.0f, true);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::TRAIL), static_cast<int>(r.phase()));
        r.setDirectBlocked(false);
        float alt = 20.0f;
        walkTrail(r, g, alt);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::CLIMB), static_cast<int>(r.phase()));   // сразу, как прямая свободна
        TEST_ASSERT_TRUE(g.eastM > 25.0f);
    }
    {
        // rth_breadcrumbs OFF — как BF
        GpsRescue r;
        GpsRescueSettings s;
        s.breadcrumbs = false;
        r.configure(s);
        GpsInput g;
        trailFlight(r, g, 3.0f);
        r.start(3.0f, true);
        TEST_ASSERT_EQUAL(static_cast<int>(RescuePhase::CLIMB), static_cast<int>(r.phase()));
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 30.0f, r.targetAltitude());   // MAX_ALT
    }
    {
        // P45 б: FIXED_ALT 5 м, а на последних 100 м летал на 20 — не ниже 30
        GpsRescue r;
        GpsRescueSettings s;
        s.altMode = RescueAltMode::FIXED_ALT;
        s.returnAltM = 5.0f;
        r.configure(s);
        GpsInput g;
        trailFlight(r, g, 20.0f);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 30.0f, r.returnAltitude(20.0f));
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 25.0f, r.returnAltitude(20.0f, 25.0f));   // потолок важнее
        s.pathM = 0.0f;
        r.configure(s);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, r.returnAltitude(20.0f));
        // и без следа (не в воздухе) — как раньше
        GpsRescue r2;
        r2.configure(s);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, r2.returnAltitude(20.0f));
    }
}

// Меню в очках стиками (CMS): вход, отпустить в центр, ходить, менять, выйти.
void test_osd_menu_by_sticks()
{
    CopterParams& p = five5Params();
    OsdMenu m;
    OsdMenu::Exit last = OsdMenu::Exit::NONE;
    auto run = [&](CopterRc rc, float seconds, bool armed = false) {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f); ++i)
        {
            const OsdMenu::Exit e = m.update(rc, armed, 0.01f, p);
            if (e != OsdMenu::Exit::NONE) last = e;
        }
    };
    const int LO = 1000, CE = 1500, HI = 2000;
    // газ в центре, рыск влево, тангаж от себя — 0.5 с
    run(sticks(CE, LO, HI, CE), 0.3f);
    TEST_ASSERT_FALSE(m.isOpen());
    run(sticks(CE, LO, HI, CE), 0.3f);
    TEST_ASSERT_TRUE(m.isOpen());
    // пока стики не в центре — не листается и не выходит назад
    run(sticks(CE, LO, HI, CE), 1.0f);
    TEST_ASSERT_TRUE(m.isOpen());
    TEST_ASSERT_EQUAL(0, m.cursorRow());
    run(sticks(CE, CE, CE, CE), 0.1f);

    // экран: заголовок и строки
    OsdScreen scr;
    scr.setRows(16);
    m.draw(scr, p);
    char row[OsdScreen::COLS + 1] = {};
    for (int c = 0; c < OsdScreen::COLS; ++c) row[c] = static_cast<char>(scr.at(0, c));
    TEST_ASSERT_NOT_NULL(strstr(row, "MENU"));
    TEST_ASSERT_EQUAL('>', scr.at(2, 1));

    // вниз на PID, вправо — внутрь, крен вправо — P крена +1
    run(sticks(CE, CE, LO, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL(1, m.cursorRow());
    run(sticks(CE, CE, CE, HI), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::PAGE_PID), m.currentPage());
    const float p0 = p.value(PARAM_P_ROLL);
    run(sticks(CE, CE, CE, HI), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1.0f, p.value(PARAM_P_ROLL));
    // держать — повтор: 0.4 с до первого, потом раз в 0.15 с
    run(sticks(CE, CE, CE, LO), 1.0f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1.0f - 5.0f, p.value(PARAM_P_ROLL));
    // рыск влево — назад в главное, курсор на PID
    run(sticks(CE, LO, CE, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::PAGE_MAIN), m.currentPage());
    TEST_ASSERT_EQUAL(1, m.cursorRow());
    // вверх с первой строки — на последнюю (EXIT), выше — SAVE+EXIT
    run(sticks(CE, CE, HI, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    run(sticks(CE, CE, HI, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    run(sticks(CE, CE, HI, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL(7, m.cursorRow());
    run(sticks(CE, CE, CE, HI), 0.05f);
    TEST_ASSERT_FALSE(m.isOpen());
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::Exit::SAVE), static_cast<int>(last));

    // ARM или потеря связи — закрыть без сохранения; с ARM не открывается
    last = OsdMenu::Exit::NONE;
    run(sticks(CE, CE, CE, CE), 0.1f);
    run(sticks(CE, LO, HI, CE), 1.0f, true);
    TEST_ASSERT_FALSE(m.isOpen());
    run(sticks(CE, LO, HI, CE), 0.6f);
    TEST_ASSERT_TRUE(m.isOpen());
    CopterRc lost = sticks(CE, CE, CE, CE);
    lost.linkOk = false;
    run(lost, 0.05f);
    TEST_ASSERT_FALSE(m.isOpen());
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::Exit::DISCARD), static_cast<int>(last));

    // VTX: полоса буквой; в главном рыск влево — выйти без сохранения
    run(sticks(CE, LO, HI, CE), 0.6f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    for (int i = 0; i < 4; ++i)
    {
        run(sticks(CE, CE, LO, CE), 0.05f);
        run(sticks(CE, CE, CE, CE), 0.05f);
    }
    run(sticks(CE, CE, CE, HI), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::PAGE_VTX), m.currentPage());
    p.setValue(PARAM_VTX_BAND, 0, 5);
    m.draw(scr, p);
    TEST_ASSERT_EQUAL('R', scr.at(2, OsdScreen::COLS - 2));
    run(sticks(CE, LO, CE, CE), 0.05f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    run(sticks(CE, LO, CE, CE), 0.05f);
    TEST_ASSERT_FALSE(m.isOpen());
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::Exit::DISCARD), static_cast<int>(last));
}

// P39 (д): страница AUTOPILOT в меню очков — POS HOLD / ALT HOLD; газ висения AUTO <-> 1050.
void test_osd_menu_autopilot_page()
{
    CopterParams& p = five5Params();
    const float hover0 = p.value(PARAM_AUTOPILOT_HOVER_THROTTLE);
    const float posRate0 = p.value(PARAM_POS_HOLD_ADJUST_RATE);
    p.setValue(PARAM_AUTOPILOT_HOVER_THROTTLE, 0, 0);
    OsdMenu m;
    const int LO = 1000, CE = 1500, HI = 2000;
    auto run = [&](CopterRc rc, float seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f); ++i) m.update(rc, false, 0.01f, p);
    };
    auto tap = [&](CopterRc rc) {
        run(rc, 0.05f);
        run(sticks(CE, CE, CE, CE), 0.05f);
    };
    run(sticks(CE, LO, HI, CE), 0.6f);
    run(sticks(CE, CE, CE, CE), 0.05f);
    for (int i = 0; i < 6; ++i) tap(sticks(CE, CE, LO, CE));
    tap(sticks(CE, CE, CE, HI));
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::PAGE_AUTOPILOT), m.currentPage());

    OsdScreen scr;
    scr.setRows(16);
    auto rowText = [&](int r) {
        std::string t;
        for (int c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(scr.at(r, c));
        return t;
    };
    m.draw(scr, p);
    TEST_ASSERT_NOT_NULL(strstr(rowText(0).c_str(), "AUTOPILOT"));
    TEST_ASSERT_NOT_NULL(strstr(rowText(2).c_str(), "ALT RATE"));

    // POS RATE (3-я строка) +1
    tap(sticks(CE, CE, LO, CE));
    tap(sticks(CE, CE, LO, CE));
    tap(sticks(CE, CE, CE, HI));
    TEST_ASSERT_EQUAL_FLOAT(posRate0 + 1.0f, p.value(PARAM_POS_HOLD_ADJUST_RATE));

    // HOVER THR: 0 пишется AUTO, вправо — сразу 1050, потом шагом 5; влево с 1050 — снова AUTO
    for (int i = 0; i < 3; ++i) tap(sticks(CE, CE, LO, CE));
    TEST_ASSERT_EQUAL(5, m.cursorRow());
    m.draw(scr, p);
    TEST_ASSERT_NOT_NULL(strstr(rowText(7).c_str(), "HOVER THR"));
    TEST_ASSERT_NOT_NULL(strstr(rowText(7).c_str(), "AUTO"));
    tap(sticks(CE, CE, CE, HI));
    TEST_ASSERT_EQUAL_FLOAT(1050.0f, p.value(PARAM_AUTOPILOT_HOVER_THROTTLE));
    tap(sticks(CE, CE, CE, HI));
    TEST_ASSERT_EQUAL_FLOAT(1055.0f, p.value(PARAM_AUTOPILOT_HOVER_THROTTLE));
    tap(sticks(CE, CE, CE, LO));
    tap(sticks(CE, CE, CE, LO));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_AUTOPILOT_HOVER_THROTTLE));

    // 17 строк: вниз до последней (POS A) — список прокручивается
    for (int i = 0; i < 11; ++i) tap(sticks(CE, CE, LO, CE));
    TEST_ASSERT_EQUAL(16, m.cursorRow());
    m.draw(scr, p);
    TEST_ASSERT_EQUAL('^', scr.at(1, OsdScreen::COLS - 2));
    // назад — в главное на строку AUTOPILOT
    tap(sticks(CE, LO, CE, CE));
    TEST_ASSERT_EQUAL(static_cast<int>(OsdMenu::PAGE_MAIN), m.currentPage());
    TEST_ASSERT_EQUAL(6, m.cursorRow());
    p.setValue(PARAM_AUTOPILOT_HOVER_THROTTLE, 0, hover0);
    p.setValue(PARAM_POS_HOLD_ADJUST_RATE, 0, posRate0);
}

namespace
{
    // Амплитуда синуса hz после фильтра (установившаяся), частота отсчётов fs.
    template <typename F>
    float sineGain(F&& filter, float hz, float fs = 1000.0f)
    {
        float peak = 0.0f;
        const int n = static_cast<int>(fs * 2.0f);
        for (int i = 0; i < n; ++i)
        {
            const float y = filter(sinf(2.0f * PI_F * hz * i / fs));
            if (i > n / 2) peak = fmaxf(peak, fabsf(y));
        }
        return peak;
    }
}

// 054–059: ФНЧ всех типов BF, динамический срез по газу, режекторы, настройки и MSP.
void test_filter_chain_like_betaflight()
{
    // −3 дБ на срезе у каждого типа (PT2/PT3 — с поправкой частоты звена)
    const LpfType types[] = { LpfType::PT1, LpfType::BIQUAD, LpfType::PT2, LpfType::PT3 };
    float above[4];
    for (int i = 0; i < 4; ++i)
    {
        Lowpass f;
        f.configure(types[i], 100.0f, 0.001f);
        TEST_ASSERT_FLOAT_WITHIN(0.06f, 0.707f, sineGain([&](float x) { return f.apply(x); }, 100.0f));
        f.configure(types[i], 100.0f, 0.001f);
        above[i] = sineGain([&](float x) { return f.apply(x); }, 300.0f);
    }
    // выше среза: порядок выше — срезает круче
    TEST_ASSERT_TRUE(above[2] < above[0] && above[3] < above[2]);
    Lowpass off;
    off.configure(LpfType::PT2, 0.0f, 0.001f);
    TEST_ASSERT_EQUAL_FLOAT(0.3f, off.apply(0.3f));

    // динамический срез: газ 0 — min, 1 — max, 0.5 при expo 5 — 62.5 % пути
    const DynLpf dyn{ 250.0f, 450.0f, 5 };
    TEST_ASSERT_EQUAL_FLOAT(250.0f, dynLpfHz(dyn, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(450.0f, dynLpfHz(dyn, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 375.0f, dynLpfHz(dyn, 0.5f));
    FilterSpec spec;
    spec.valid = true;
    spec.gyro1 = { LpfType::PT1, 250.0f };
    spec.gyroDyn = dyn;
    spec.gyroNotch[0] = { 200.0f, 160.0f };   // Q = 200·160 / (200² − 160²) ≈ 2.2
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.222f, spec.gyroNotch[0].q());
    GyroFilter g;
    g.configure(1000.0f, 150.0f, 4.0f, 3, 80.0f);
    g.configureChain(spec);
    TEST_ASSERT_EQUAL_FLOAT(250.0f, g.lpf1Hz());
    g.setThrottle(1.0f);
    TEST_ASSERT_EQUAL_FLOAT(450.0f, g.lpf1Hz());
    // режектор: на центре гасит в разы сильнее, чем ФНЧ сам по себе
    g.setThrottle(0.0f);
    const float withNotch = sineGain([&](float x) { float r[3] = { x, 0, 0 }; g.apply(r); return r[0]; }, 200.0f);
    TEST_ASSERT_TRUE(withNotch < 0.15f);

    // настройки: модель — PT2 на её срезе без динамики; BF — PT1 250–450 (не выше 0.45 цикла) + PT1 450
    CopterParams& p = five5Params();
    char err[96];
    TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(LpfType::PT2), p.value(PARAM_GYRO_LPF1_TYPE));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, p.modelTune().gyroLpfHz, p.value(PARAM_GYRO_LPF1_STATIC_HZ));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_GYRO_LPF1_DYN_MIN_HZ));
    const LoopCheck base = checkLoop(p.tune());
    TEST_ASSERT_TRUE(p.parse(PARAM_GYRO_LPF1_TYPE, 0, "PT3", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GYRO_NOTCH1_HZ, 0, "90", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GYRO_NOTCH1_CUTOFF, 0, "60", err, sizeof(err)));
    CopterTune t = p.tune();
    TEST_ASSERT_EQUAL(static_cast<int>(LpfType::PT3), static_cast<int>(t.filters.gyro1.type));
    TEST_ASSERT_TRUE(t.filters.gyroNotch[0].on());
    // режектор у полосы контура съедает запас по фазе — модель это видит
    TEST_ASSERT_TRUE(checkLoop(t).phaseMarginDeg < base.phaseMarginDeg - 3.0f);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(250.0f, p.value(PARAM_GYRO_LPF1_DYN_MIN_HZ));
    TEST_ASSERT_EQUAL_FLOAT(450.0f, p.value(PARAM_GYRO_LPF1_DYN_MAX_HZ));
    TEST_ASSERT_EQUAL_FLOAT(75.0f, p.value(PARAM_DTERM_LPF1_DYN_MIN_HZ));
    TEST_ASSERT_EQUAL_FLOAT(150.0f, p.value(PARAM_DTERM_LPF2_STATIC_HZ));
    // ползунок D — в своём профиле: профиль 2 с множителем 50 — срезы вдвое ниже, профиль 1 как был
    TEST_ASSERT_TRUE(p.selectPidProfile(1));
    TEST_ASSERT_TRUE(p.parse(PARAM_SIMPLIFIED_DTERM_FILTER_MULTIPLIER, 1, "50", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(38.0f, p.value(PARAM_DTERM_LPF1_DYN_MIN_HZ));
    TEST_ASSERT_EQUAL_FLOAT(75.0f, p.valueIn(PARAM_DTERM_LPF1_DYN_MIN_HZ, 0));
    TEST_ASSERT_EQUAL_FLOAT(38.0f, p.tune().dtermLpfHz);
    p.selectPidProfile(0);

    // контроллер: срез гироскопа идёт за газом и в полёте
    CopterParams& q = five5Params();
    TEST_ASSERT_TRUE(q.parse(PARAM_GYRO_LPF1_DYN_MIN_HZ, 0, "150", err, sizeof(err)));
    TEST_ASSERT_TRUE(q.parse(PARAM_GYRO_LPF1_DYN_MAX_HZ, 0, "300", err, sizeof(err)));
    CopterTune qt = q.tune();
    TEST_ASSERT_TRUE(qt.filters.gyroDyn.on());
    TEST_ASSERT_EQUAL_FLOAT(150.0f, qt.gyroLpfHz);
}
// 060: спектр гироскопа — синус 180 Гц в шуме: пик 180 ± 5 Гц (и на цикле 8 кГц — с усреднением отсчётов).
void test_gyro_spectrum_finds_vibration_peak()
{
    const float rates[] = { 1000.0f, 8000.0f };
    for (float fs : rates)
    {
        GyroSpectrum sp;
        DynNotchSpec d;
        d.count = 2;
        sp.configure(fs, d);
        uint32_t seed = 12345;
        for (int i = 0; i < static_cast<int>(fs); ++i)
        {
            seed = seed * 1664525u + 1013904223u;
            const float noise = 5.0f * ((seed >> 8) / 8388608.0f - 1.0f);
            const float x[3] = { 20.0f * sinf(2 * PI_F * 180.0f * i / fs) + noise + 30.0f, noise, 0.0f };
            sp.push(x);
        }
        char msg[96];
        snprintf(msg, sizeof(msg), "%.0f Hz loop: peak %.1f Hz, analysis %.0f Hz", fs, sp.center(0, 0), sp.analysisHz());
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(5.0f, 180.0f, sp.center(0, 0), msg);
        TEST_ASSERT_TRUE_MESSAGE(sp.analysisHz() >= 2.2f * 600.0f || fs <= 1000.0f, msg);
        // для приложения: самая сильная полоса — у 180 Гц
        uint8_t best = 0;
        for (uint8_t k = 1; k < SDFT_BINS; ++k)
        {
            if (sp.binPower(k) > sp.binPower(best)) best = k;
        }
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(sp.binWidthHz(), 180.0f, sp.binHz(best), msg);
    }
}

// 061: динамический режектор находит вибрацию, которой нет в модели оборотов, и срезает её.
void test_dyn_notch_cuts_unmodelled_vibration()
{
    GyroFilter f;
    f.configure(1000.0f, 0.0f, 4.0f, 3, 80.0f);
    FilterSpec spec;
    spec.dynNotch.count = 1;
    spec.dynNotch.q = 5.0f;
    spec.dynNotch.maxHz = 450.0f;
    spec.rpm.harmonics = 0;
    f.configureChain(spec);
    TEST_ASSERT_EQUAL_UINT8(1, f.dynNotchCount());
    float peak = 0;
    for (int i = 0; i < 3000; ++i)
    {
        float r[3] = { 40.0f * sinf(2 * PI_F * 230.0f * i / 1000.0f) + 10.0f, 0, 0 };
        f.apply(r);
        if (i > 2000) peak = fmaxf(peak, fabsf(r[0] - 10.0f));
    }
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 230.0f, f.dynNotchHz(0, 0));
    TEST_ASSERT_TRUE(peak < 6.0f);   // 40 °/с -> меньше 15 %
    // count = 0 — режектор выключен, вибрация проходит
    spec.dynNotch.count = 0;
    f.configureChain(spec);
    peak = 0;
    for (int i = 0; i < 3000; ++i)
    {
        float r[3] = { 40.0f * sinf(2 * PI_F * 230.0f * i / 1000.0f), 0, 0 };
        f.apply(r);
        if (i > 2000) peak = fmaxf(peak, fabsf(r[0]));
    }
    TEST_ASSERT_TRUE(peak > 35.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.dynNotchHz(0, 0));
}

// 062: веса гармоник и плавное включение выше rpm_filter_min_hz.
void test_rpm_filter_weights_and_fade()
{
    RpmFilterSpec r;
    r.minHz = 100.0f;
    r.fadeHz = 50.0f;
    r.weights[1] = 0.5f;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.weightAt(0, 90.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, r.weightAt(0, 125.0f));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, r.weightAt(0, 200.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, r.weightAt(1, 300.0f));
    r.harmonics = 1;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.weightAt(1, 300.0f));

    // вес 50 % — вибрация срезана наполовину; ниже min — не тронута
    GyroFilter f;
    f.configure(1000.0f, 0.0f, 4.0f, 3, 80.0f);
    FilterSpec spec;
    spec.rpm.harmonics = 1;
    spec.rpm.weights[0] = 0.5f;
    spec.rpm.minHz = 100.0f;
    spec.rpm.fadeHz = 0.0f;
    spec.rpm.lpfHz = 0.0f;
    f.configureChain(spec);
    auto residual = [&f](float hz) {
        f.setRotationHz(hz);
        float peak = 0;
        for (int i = 0; i < 2000; ++i)
        {
            float x[3] = { 40.0f * sinf(2 * PI_F * hz * i / 1000.0f), 0, 0 };
            f.apply(x);
            if (i > 1500) peak = fmaxf(peak, fabsf(x[0]));
        }
        return peak;
    };
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 20.0f, residual(150.0f));
    TEST_ASSERT_EQUAL_FLOAT(150.0f, f.notchCenter(0));
    TEST_ASSERT_TRUE(residual(80.0f) > 38.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.notchCenter(0));
}

// 063: режекторы на каждый мотор — у двух моторов на разных оборотах срезаны обе вибрации.
void test_rpm_filter_per_motor()
{
    GyroFilter f;
    f.configure(1000.0f, 0.0f, 5.0f, 3, 80.0f);
    const float hz[2] = { 150.0f, 190.0f };
    f.setMotorHz(hz, 2);
    TEST_ASSERT_EQUAL_UINT8(2, f.motorCount());
    TEST_ASSERT_EQUAL_FLOAT(150.0f, f.motorNotchHz(0, 0));
    TEST_ASSERT_EQUAL_FLOAT(380.0f, f.motorNotchHz(1, 1));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, f.motorNotchHz(2, 0));
    float peak = 0;
    for (int i = 0; i < 3000; ++i)
    {
        const float t = i / 1000.0f;
        float r[3] = { 30.0f * sinf(2 * PI_F * 150.0f * t), 30.0f * sinf(2 * PI_F * 190.0f * t), 0 };
        f.apply(r);
        if (i > 2000) peak = fmaxf(peak, fmaxf(fabsf(r[0]), fabsf(r[1])));
    }
    TEST_ASSERT_TRUE(peak < 2.0f);
    // ФНЧ оборотов (rpm_filter_lpf_hz): скачок оборотов — режектор догоняет плавно
    FilterSpec spec;
    spec.rpm.lpfHz = 100.0f;
    spec.rpm.minHz = 80.0f;
    f.configureChain(spec);
    const float a[1] = { 150.0f }, b[1] = { 250.0f };
    f.setMotorHz(a, 1);
    f.setMotorHz(b, 1);
    TEST_ASSERT_TRUE(f.motorRotationHz(0) > 150.0f && f.motorRotationHz(0) < 200.0f);
    for (int i = 0; i < 100; ++i) f.setMotorHz(b, 1);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 250.0f, f.motorRotationHz(0));
}

// 073, 075, 076: протокол регуляторов, холостые, min_command и порядок выходов — настройки.
void test_esc_protocol_idle_and_motor_order_params()
{
    CopterParams& p = five5Params();
    char err[96], out[32];
    // протокол: умолчание — из файла платы (begin), имя — как в BF; другой — модель заново
    const EscProtocol board = p.escProtocol();
    p.format(PARAM_MOTOR_PWM_PROTOCOL, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING(board == EscProtocol::DSHOT600 ? "DSHOT600" : "ONESHOT125", out);
    const float delayBefore = p.modelTune().escDelayS;
    TEST_ASSERT_TRUE(p.parse(PARAM_MOTOR_PWM_PROTOCOL, 0, "PWM", err, sizeof(err)));
    TEST_ASSERT_EQUAL(static_cast<int>(EscProtocol::PWM), static_cast<int>(p.escProtocol()));
    TEST_ASSERT_TRUE(p.updateModel());
    TEST_ASSERT_TRUE(p.modelTune().escDelayS > delayBefore);
    TEST_ASSERT_FALSE(p.parse(PARAM_MOTOR_PWM_PROTOCOL, 0, "PROSHOT1000", err, sizeof(err)));
    p.reset(PARAM_MOTOR_PWM_PROTOCOL, 0);
    TEST_ASSERT_TRUE(p.updateModel());
    TEST_ASSERT_EQUAL(static_cast<int>(board), static_cast<int>(p.escProtocol()));

    // холостые: умолчание — модель (по винту), заданное — в tune().idle
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, p.modelTune().idle, p.tune().idle);
    TEST_ASSERT_EQUAL_FLOAT(roundf(p.modelTune().idle * 10000.0f), p.value(PARAM_DSHOT_IDLE_VALUE));
    TEST_ASSERT_TRUE(p.parse(PARAM_DSHOT_IDLE_VALUE, 0, "700", err, sizeof(err)));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.07f, p.tune().idle);
    p.reset(PARAM_DSHOT_IDLE_VALUE, 0);

    // min_command: «стоп» аналоговых в той же доле; частота PWM — не выше 490
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, p.value(PARAM_MIN_COMMAND));
    TEST_ASSERT_EQUAL_FLOAT(1050.0f, stopPulseUs(EscProtocol::PWM, 1050.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 131.25f, stopPulseUs(EscProtocol::ONESHOT125, 1050.0f));
    TEST_ASSERT_EQUAL_FLOAT(125.0f, stopPulseUs(EscProtocol::ONESHOT125));
    TEST_ASSERT_EQUAL_UINT32(480, analogRateHz(EscProtocol::PWM, 480));
    TEST_ASSERT_EQUAL_UINT32(490, analogRateHz(EscProtocol::PWM, 4000));
    TEST_ASSERT_EQUAL_UINT32(2000, analogRateHz(EscProtocol::ONESHOT125, 480));
    TEST_ASSERT_EQUAL_UINT32(0, analogRateHz(EscProtocol::DSHOT600));

    // порядок выходов: как в BF, не названные — по порядку, по порядку — пусто
    TEST_ASSERT_EQUAL_UINT8(2, p.motorOutput(2));
    TEST_ASSERT_TRUE(p.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, "1, 0,3", err, sizeof(err)));
    p.format(PARAM_MOTOR_OUTPUT_REORDERING, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("1,0,3,2,4,5,6,7", out);   // строка BF: 8 чисел, остальные — свободные выходы
    TEST_ASSERT_EQUAL_UINT8(1, p.motorOutput(0));
    TEST_ASSERT_EQUAL_UINT8(0, p.motorOutput(1));
    TEST_ASSERT_EQUAL_UINT8(3, p.motorOutput(2));
    TEST_ASSERT_TRUE(p.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, "0,1,2,3,4,5,6,7", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.isSet(PARAM_MOTOR_OUTPUT_REORDERING, 0));
    TEST_ASSERT_FALSE(p.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, "1,1,2,3", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, "0,8", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, "a", err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(3, p.motorOutput(3));
    // yaw_motors_reversed (BF) — наши props_out
    TEST_ASSERT_EQUAL(PARAM_PROPS_OUT, findParam("yaw_motors_reversed"));
}

// 060–063: настройки BF dyn_notch_* и rpm_filter_* — в цепочку; rpm_filter_weights — строкой как в BF.
void test_dyn_notch_and_rpm_filter_params()
{
    CopterParams& p = five5Params();
    char err[96], out[32];
    const CopterTune m = p.tune();
    TEST_ASSERT_EQUAL_UINT8(1, m.filters.dynNotch.count);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, m.filters.dynNotch.q);
    TEST_ASSERT_EQUAL_UINT8(3, m.filters.rpm.harmonics);
    // модель: Q и нижний край — свои, плавного включения нет
    TEST_ASSERT_FLOAT_WITHIN(0.01f, roundf(p.modelTune().notchQ * 100.0f) / 100.0f, m.filters.rpm.q);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.filters.rpm.fadeHz);
    p.format(PARAM_RPM_FILTER_WEIGHTS, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("100,100,100", out);
    TEST_ASSERT_FALSE(p.isSet(PARAM_RPM_FILTER_WEIGHTS, 0));

    TEST_ASSERT_TRUE(p.parse(PARAM_RPM_FILTER_WEIGHTS, 0, "100, 50,0", err, sizeof(err)));
    p.format(PARAM_RPM_FILTER_WEIGHTS, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("100,50,0", out);
    TEST_ASSERT_FALSE(p.parse(PARAM_RPM_FILTER_WEIGHTS, 0, "100,50", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_RPM_FILTER_WEIGHTS, 0, "100,50,101", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_DYN_NOTCH_COUNT, 0, "3", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_DYN_NOTCH_MAX_HZ, 0, "1000", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_RPM_FILTER_Q, 0, "800", err, sizeof(err)));
    const CopterTune t = p.tune();
    TEST_ASSERT_EQUAL_UINT8(3, t.filters.dynNotch.count);
    TEST_ASSERT_EQUAL_FLOAT(480.0f, t.filters.dynNotch.maxHz);   // не выше половины цикла
    TEST_ASSERT_EQUAL_FLOAT(0.5f, t.filters.rpm.weights[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.filters.rpm.weights[2]);
    TEST_ASSERT_EQUAL_FLOAT(8.0f, t.filters.rpm.q);
    // как пишет BF — то же, что умолчание
    TEST_ASSERT_TRUE(p.parse(PARAM_RPM_FILTER_WEIGHTS, 0, "100,100,100", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.isSet(PARAM_RPM_FILTER_WEIGHTS, 0));
    // три режектора на оси — в проверке контура худший случай: запас по фазе меньше
    TEST_ASSERT_TRUE(checkLoop(t).phaseMarginDeg < checkLoop(m).phaseMarginDeg - 1.0f);

    // источник BETAFLIGHT: умолчания RPM-фильтра — как в BF
    p.reset(PARAM_RPM_FILTER_Q, 0);
    TEST_ASSERT_TRUE(p.parse(PARAM_TUNE_SOURCE, 0, "BETAFLIGHT", err, sizeof(err)));
    TEST_ASSERT_EQUAL_FLOAT(500.0f, p.value(PARAM_RPM_FILTER_Q));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p.value(PARAM_RPM_FILTER_MIN_HZ));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_RPM_FILTER_FADE_RANGE_HZ));
}

// 060–062: MSP_FILTER_CONFIG — поля динамического режектора и RPM-фильтра (порядок BF 4.5).
void test_msp_filter_config_dyn_notch_and_rpm()
{
    MspBench m;
    std::vector<uint8_t> p = m.get(92);
    TEST_ASSERT_EQUAL_UINT32(49, p.size());
    TEST_ASSERT_EQUAL_UINT16(500, p[39] | p[40] << 8);   // dyn_notch_q
    TEST_ASSERT_EQUAL_UINT8(3, p[43]);                   // rpm_filter_harmonics
    TEST_ASSERT_EQUAL_UINT8(1, p[48]);                   // dyn_notch_count
    p[43] = 2;
    p[44] = 90;      // rpm_filter_min_hz
    p[45] = 0x58;    // dyn_notch_max_hz = 600
    p[46] = 0x02;
    p[48] = 3;
    TEST_ASSERT_TRUE(m.ask(93, p, p));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, m.params.value(PARAM_RPM_FILTER_HARMONICS));
    TEST_ASSERT_EQUAL_FLOAT(90.0f, m.params.value(PARAM_RPM_FILTER_MIN_HZ));
    TEST_ASSERT_EQUAL_FLOAT(600.0f, m.params.value(PARAM_DYN_NOTCH_MAX_HZ));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, m.params.value(PARAM_DYN_NOTCH_COUNT));
}


// ---- OSD в цифровых очках: MSP DisplayPort (copter/DisplayPort.h, telemetry/MspPort.h) ----

namespace
{
    // UART порта очков: что «пришло» — из rx; что полётник записал — в буфер
    // передачи (capacity байт, как SERIAL_TX_BUFFER_SIZE), оттуда drain() — на
    // провод (tx). capacity = −1 — порт не говорит, сколько места: всё сразу на провод.
    struct WireUart : public IUartPort
    {
        std::vector<uint8_t> rx;
        size_t rxAt = 0;
        std::vector<uint8_t> tx;
        std::vector<uint8_t> buffer;
        int capacity = -1;
        uint32_t baud = 0;

        void begin(uint32_t b) override { baud = b; }
        int available() override { return static_cast<int>(rx.size() - rxAt); }
        int read() override { return rxAt < rx.size() ? rx[rxAt++] : -1; }
        size_t write(uint8_t v) override { return write(&v, 1); }
        size_t write(const uint8_t* b, size_t n) override
        {
            std::vector<uint8_t>& to = capacity < 0 ? tx : buffer;
            to.insert(to.end(), b, b + n);
            return n;
        }
        int availableForWrite() override { return capacity < 0 ? -1 : capacity - static_cast<int>(buffer.size()); }
        void push(const std::vector<uint8_t>& bytes) { rx.insert(rx.end(), bytes.begin(), bytes.end()); }
        // UART передал ещё n байт из буфера
        void drain(size_t n)
        {
            if (n > buffer.size()) n = buffer.size();
            tx.insert(tx.end(), buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(n));
        }
        std::vector<uint8_t> take()
        {
            std::vector<uint8_t> t;
            t.swap(tx);
            return t;
        }
    };

    // Приёмник пачки DisplayPort без UART: room()/queue(), как у MspPort.
    struct BatchSink
    {
        std::vector<uint8_t> bytes;
        size_t space = 100000;
        int frames = 0;
        size_t room() const { return space; }
        bool queue(const uint8_t* f, size_t n)
        {
            if (n > space) return false;
            bytes.insert(bytes.end(), f, f + n);
            space -= n;
            ++frames;
            return true;
        }
    };

    std::string screenRow(const OsdScreen& s, uint8_t row)
    {
        std::string t;
        for (uint8_t c = 0; c < s.colCount(); ++c) t += static_cast<char>(s.at(row, c));
        return t;
    }

    // Экран дошёл до очков символ в символ.
    void assertShown(const OsdScreen& s, const DisplayPortGoggles& g)
    {
        TEST_ASSERT_EQUAL_UINT8(s.colCount(), g.cols);
        TEST_ASSERT_EQUAL_UINT8(s.rowCount(), g.rows);
        for (uint8_t r = 0; r < s.rowCount(); ++r)
        {
            TEST_ASSERT_EQUAL_STRING_MESSAGE(screenRow(s, r).c_str(), g.row(r).c_str(), "строка экрана в очках не та");
        }
    }

    // Экран -> пачка -> очки, одним махом.
    void showOnGoggles(DisplayPort& dp, const OsdScreen& s, DisplayPortGoggles& g, uint32_t nowMs)
    {
        BatchSink sink;
        TEST_ASSERT_TRUE(dp.render(s, nowMs));
        dp.drain(sink);
        TEST_ASSERT_FALSE(dp.pending());
        g.feed(sink.bytes);
    }

    OsdData flyingData()
    {
        OsdData d;
        d.armed = true;
        d.mode = "ANGL";
        d.linkQuality = 99;
        d.volts = 24.6f;
        d.cellVolts = 4.1f;
        d.hasCurrent = true;
        d.amps = 12.3f;
        d.mahDrawn = 456.0f;
        d.flightSeconds = 133;
        d.altitudeM = 42.0f;
        d.gpsPresent = true;
        d.gpsFix = true;
        d.satellites = 14;
        d.home = true;
        d.homeDistanceM = 125.0f;
        d.homeRelativeDeg = 90.0f;
        d.vtxMw = 400;
        return d;
    }
}

// Записанные кадры — побайтно по описанию протокола (документация BF,
// «DisplayPort MSP Extensions»): MSP v1 от полётника, команда 182.
void test_displayport_frames_on_the_wire()
{
    OsdScreen s;
    s.setCanvas(30, 16);
    s.print(1, 2, "AB");
    DisplayPort dp;
    dp.configure(0, 0, 12);
    TEST_ASSERT_TRUE(dp.render(s, 1000));
    const uint8_t first[] = {
        '$', 'M', '>', 1, 182, 0, 0xB7,                       // HEARTBEAT
        '$', 'M', '>', 1, 182, 2, 0xB5,                       // CLEAR_SCREEN
        '$', 'M', '>', 6, 182, 3, 1, 2, 0, 'A', 'B', 0xB3,    // WRITE_STRING: строка 1, столбец 2, атрибут 0, «AB» без нуля в конце
        '$', 'M', '>', 1, 182, 4, 0xB3,                       // DRAW_SCREEN
    };
    TEST_ASSERT_EQUAL_UINT32(sizeof(first), dp.batchLength());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(first, dp.batchData(), sizeof(first));

    // пока пачка не ушла в порт — следующая не собирается
    TEST_ASSERT_TRUE(dp.pending());
    TEST_ASSERT_FALSE(dp.render(s, 1200));
    BatchSink sink;
    dp.drain(sink);
    TEST_ASSERT_FALSE(dp.pending());
    TEST_ASSERT_EQUAL(4, sink.frames);
    TEST_ASSERT_EQUAL_UINT32(4, dp.frames);
    TEST_ASSERT_EQUAL_UINT32(1, dp.batches);

    // osd_framerate_hz = 12: раньше 83 мс — рано; HEARTBEAT — раз в секунду, не в каждой пачке
    TEST_ASSERT_FALSE(dp.render(s, 1050));
    TEST_ASSERT_TRUE(dp.render(s, 1100));
    const uint8_t next[] = {
        '$', 'M', '>', 1, 182, 2, 0xB5,
        '$', 'M', '>', 6, 182, 3, 1, 2, 0, 'A', 'B', 0xB3,
        '$', 'M', '>', 1, 182, 4, 0xB3,
    };
    TEST_ASSERT_EQUAL_UINT32(sizeof(next), dp.batchLength());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(next, dp.batchData(), sizeof(next));
    dp.drain(sink);
    TEST_ASSERT_TRUE(dp.render(s, 2000));
    TEST_ASSERT_EQUAL_HEX8(0, dp.batchData()[5]);   // снова HEARTBEAT первым
    dp.drain(sink);

    // пустой экран (режим OSD DISABLE): стереть и показать пустое
    OsdScreen empty;
    TEST_ASSERT_TRUE(dp.render(empty, 2200));
    const uint8_t blank[] = { '$', 'M', '>', 1, 182, 2, 0xB5, '$', 'M', '>', 1, 182, 4, 0xB3 };
    TEST_ASSERT_EQUAL_UINT32(sizeof(blank), dp.batchLength());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(blank, dp.batchData(), sizeof(blank));
    dp.drain(sink);

    // экран больше не наш — RELEASE, один раз
    TEST_ASSERT_TRUE(dp.release());
    const uint8_t released[] = { '$', 'M', '>', 1, 182, 1, 0xB6 };
    TEST_ASSERT_EQUAL_UINT32(sizeof(released), dp.batchLength());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(released, dp.batchData(), sizeof(released));
    dp.drain(sink);
    TEST_ASSERT_TRUE(dp.release());
    TEST_ASSERT_FALSE(dp.pending());   // второй раз слать нечего
    // вернули — рисуем сразу, с HEARTBEAT
    TEST_ASSERT_TRUE(dp.render(s, 2210));
    TEST_ASSERT_EQUAL_HEX8(0, dp.batchData()[5]);

    // медленный порт: 1 Гц
    DisplayPort slow;
    slow.configure(0, 0, 1);
    TEST_ASSERT_TRUE(slow.render(s, 0));
    slow.drain(sink);
    TEST_ASSERT_FALSE(slow.render(s, 900));
    TEST_ASSERT_TRUE(slow.render(s, 1000));
}

// Тот же экран, что собрал Osd.h, виден в очках — аналоговый размер и HD.
void test_displayport_shows_the_same_screen_in_goggles()
{
    const OsdData d = flyingData();
    const uint8_t canvases[][2] = { { 30, 16 }, { 30, 13 }, { 50, 18 }, { 53, 20 }, { 60, 22 } };
    for (const auto& canvas : canvases)
    {
        const uint8_t cols = canvas[0], rows = canvas[1];
        OsdLayout l;
        if (cols > 30)
        {
            // раскладка под большой экран: позиции правее 31-го столбца — шестой бит x (0x0400)
            l.pos[OSD_ALTITUDE] = osdPos(static_cast<uint8_t>(cols - 8), static_cast<uint8_t>(rows - 2));
            l.pos[OSD_FLYTIME] = osdPos(static_cast<uint8_t>(cols - 7), static_cast<uint8_t>(rows - 1));
            l.pos[OSD_GPS_SATS] = osdPos(static_cast<uint8_t>(cols - 6), 0);
        }
        OsdScreen s;
        s.setCanvas(cols, rows);
        s.compose(d, l, nullptr);
        DisplayPort dp;
        DisplayPortGoggles g;
        g.resize(cols, rows);
        showOnGoggles(dp, s, g, 0);
        assertShown(s, g);
        TEST_ASSERT_TRUE_MESSAGE(g.clean(), g.text().c_str());
        TEST_ASSERT_EQUAL(1, g.clears);
        TEST_ASSERT_EQUAL(1, g.draws);
        TEST_ASSERT_EQUAL(1, g.heartbeats);
        TEST_ASSERT_TRUE(g.longestString <= 30);
        if (cols > 30)
        {
            // элемент у правого края большого экрана дошёл
            TEST_ASSERT_EQUAL_HEX8(osdsym::FLY_TIME, static_cast<uint8_t>(g.row(static_cast<uint8_t>(rows - 1))[cols - 7]));
            TEST_ASSERT_EQUAL_STRING("02:13", g.row(static_cast<uint8_t>(rows - 1)).substr(cols - 6, 5).c_str());
        }
    }

    // статистика после полёта и меню — посередине большого экрана
    OsdStats stats;
    OsdData flown = flyingData();
    stats.update(flown, 0);
    flown.armed = false;
    stats.update(flown, 1000);
    TEST_ASSERT_TRUE(stats.isShowing());
    OsdScreen hd;
    hd.setCanvas(53, 20);
    hd.compose(flown, OsdLayout(), &stats);
    TEST_ASSERT_EQUAL_UINT8(11, hd.centerOffset());
    TEST_ASSERT_EQUAL_STRING("--- STATS ---", screenRow(hd, 4).substr(11 + 8, 13).c_str());
    TEST_ASSERT_EQUAL_STRING("FLY TIME", screenRow(hd, 5).substr(11 + 2, 8).c_str());
    DisplayPort dp;
    DisplayPortGoggles g;
    g.resize(53, 20);
    showOnGoggles(dp, hd, g, 0);
    assertShown(hd, g);
    TEST_ASSERT_TRUE(g.clean());

    // самый плотный экран 60 × 22 помещается в пачку целиком
    OsdScreen full;
    full.setCanvas(60, 22);
    for (uint8_t r = 0; r < 22; ++r)
    {
        for (uint8_t c = 0; c < 60; ++c) full.put(r, c, static_cast<uint8_t>('A' + (r + c) % 26));
    }
    DisplayPort big;
    DisplayPortGoggles wide;
    wide.resize(60, 22);
    showOnGoggles(big, full, wide, 0);
    TEST_ASSERT_TRUE(big.batchLength() <= DisplayPort::BATCH_SIZE);
    assertShown(full, wide);
    TEST_ASSERT_TRUE(wide.clean());
    TEST_ASSERT_EQUAL(44, wide.strings);   // 22 строки по два кадра в 30 символов
}

// Как строка экрана режется на кадры: пробелы в хвосте не передаются,
// короткий пропуск — внутри кадра, длинный — новый кадр, значки шрифта — как есть.
void test_displayport_strings_and_adjust()
{
    OsdScreen s;
    s.setCanvas(53, 20);
    s.print(0, 1, "LQ99");
    s.print(0, 8, "ANGL");        // пропуск 3 — тем же кадром
    s.print(0, 40, "SAT12");      // пропуск 28 — новый кадр
    s.put(2, 5, 0x01);            // значки шрифта BF — любые байты, кроме нуля
    s.put(2, 6, 0x9C);
    s.put(2, 7, 0xFF);
    DisplayPort dp;
    DisplayPortGoggles g;
    g.resize(53, 20);
    showOnGoggles(dp, s, g, 0);
    assertShown(s, g);
    TEST_ASSERT_EQUAL(3, g.strings);
    TEST_ASSERT_EQUAL_UINT32(11, g.longestString);   // «LQ99   ANGL»
    TEST_ASSERT_TRUE(g.clean());
    // кадры: heartbeat 7 + clear 7 + (10+11) + (10+5) + (10+3) + draw 7
    TEST_ASSERT_EQUAL_UINT32(7 + 7 + 21 + 15 + 13 + 7, dp.batchLength());

    // displayport_msp_col_adjust / _row_adjust: сдвиг влево и вверх; что вышло за край — не шлётся
    OsdScreen t;
    t.setCanvas(30, 16);
    t.print(0, 5, "TOP");         // уйдёт за верхний край
    t.print(3, 1, "HELLO");       // первая буква уйдёт за левый край
    t.print(5, 10, "MID");
    DisplayPort shifted;
    shifted.configure(-2, -1, 12);
    DisplayPortGoggles sg;
    showOnGoggles(shifted, t, sg, 0);
    TEST_ASSERT_TRUE(sg.clean());
    TEST_ASSERT_EQUAL(2, sg.strings);
    TEST_ASSERT_EQUAL_STRING("ELLO", sg.row(2).substr(0, 4).c_str());
    TEST_ASSERT_EQUAL_STRING("MID", sg.row(4).substr(8, 3).c_str());
    TEST_ASSERT_EQUAL_STRING(std::string(30, ' ').c_str(), sg.row(0).c_str());
}

// Куда рисовать: osd_displayport_device, чип на плате и что сказали очки.
void test_osd_route_chip_goggles_and_canvas()
{
    OsdRouteInput in;
    in.chipPresent = true;
    in.chipRows = 13;   // камера NTSC
    in.portPresent = true;
    // AUTO: чип есть, на порту тихо — только чип, экран по камере
    OsdRoute r = osdRoute(in);
    TEST_ASSERT_TRUE(r.chip);
    TEST_ASSERT_FALSE(r.msp);
    TEST_ASSERT_EQUAL_UINT8(30, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(13, r.canvas.rows);
    TEST_ASSERT_FALSE(r.canvas.hd);
    // на порту кто-то спросил — рисуем и туда; размер ещё аналоговый
    in.deviceSeen = true;
    r = osdRoute(in);
    TEST_ASSERT_TRUE(r.chip);
    TEST_ASSERT_TRUE(r.msp);
    TEST_ASSERT_EQUAL_UINT8(13, r.canvas.rows);
    // очки сказали свой размер — HD, что бы ни стояло в настройках
    in.deviceCols = 53;
    in.deviceRows = 20;
    r = osdRoute(in);
    TEST_ASSERT_TRUE(r.canvas.hd);
    TEST_ASSERT_EQUAL_UINT8(53, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(20, r.canvas.rows);
    // больше, чем умеем, — прижать к 60 × 22
    in.deviceCols = 80;
    in.deviceRows = 40;
    r = osdRoute(in);
    TEST_ASSERT_EQUAL_UINT8(OsdScreen::MAX_COLS, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(OsdScreen::MAX_ROWS, r.canvas.rows);

    // MSP: только очки, даже если чип на плате есть и никто не спрашивал
    OsdRouteInput msp;
    msp.device = OsdDevice::MSP;
    msp.chipPresent = true;
    msp.portPresent = true;
    r = osdRoute(msp);
    TEST_ASSERT_FALSE(r.chip);
    TEST_ASSERT_TRUE(r.msp);
    TEST_ASSERT_EQUAL_UINT8(30, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(16, r.canvas.rows);
    // vcd_video_system = HD: размер из osd_canvas_width / osd_canvas_height
    msp.video = VideoSystem::HD;
    msp.canvasCols = 50;
    msp.canvasRows = 18;
    r = osdRoute(msp);
    TEST_ASSERT_TRUE(r.canvas.hd);
    TEST_ASSERT_EQUAL_UINT8(50, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(18, r.canvas.rows);
    msp.video = VideoSystem::NTSC;
    r = osdRoute(msp);
    TEST_ASSERT_FALSE(r.canvas.hd);
    TEST_ASSERT_EQUAL_UINT8(13, r.canvas.rows);
    // порта для очков на плате нет — слать некуда
    msp.portPresent = false;
    TEST_ASSERT_FALSE(osdRoute(msp).msp);

    // MAX7456: только чип, очки не трогаем, хоть они и спрашивают; HD к чипу не относится
    OsdRouteInput chip;
    chip.device = OsdDevice::MAX7456;
    chip.video = VideoSystem::HD;
    chip.chipPresent = true;
    chip.portPresent = true;
    chip.deviceSeen = true;
    chip.deviceCols = 53;
    chip.deviceRows = 20;
    r = osdRoute(chip);
    TEST_ASSERT_TRUE(r.chip);
    TEST_ASSERT_FALSE(r.msp);
    TEST_ASSERT_EQUAL_UINT8(30, r.canvas.cols);
    TEST_ASSERT_EQUAL_UINT8(16, r.canvas.rows);
    // NONE — никуда
    chip.device = OsdDevice::NONE;
    r = osdRoute(chip);
    TEST_ASSERT_FALSE(r.chip);
    TEST_ASSERT_FALSE(r.msp);
    // AUTO без чипа и без очков — ничего не шлём, пока не объявятся
    OsdRouteInput bare;
    bare.portPresent = true;
    r = osdRoute(bare);
    TEST_ASSERT_FALSE(r.chip);
    TEST_ASSERT_FALSE(r.msp);
}

// Экран больше аналогового: чип показывает свои 30 × 16, гасится, когда OSD ушёл в очки.
void test_osd_big_canvas_and_chip()
{
    OsdScreen s;
    TEST_ASSERT_EQUAL_UINT8(30, s.colCount());
    TEST_ASSERT_EQUAL_UINT8(16, s.rowCount());
    s.setCanvas(53, 20);
    s.print(19, 45, "RIGHT");
    s.print(0, 3, "ANGL");
    TEST_ASSERT_EQUAL_UINT8('R', s.at(19, 45));
    s.print(19, 50, "TOOLONG");   // за правым краем — обрезается
    TEST_ASSERT_EQUAL_UINT8('O', s.at(19, 52));
    TEST_ASSERT_EQUAL_UINT8(' ', s.at(19, 53));
    s.setCanvas(200, 200);
    TEST_ASSERT_EQUAL_UINT8(OsdScreen::MAX_COLS, s.colCount());
    TEST_ASSERT_EQUAL_UINT8(OsdScreen::MAX_ROWS, s.rowCount());
    s.setCanvas(53, 20);

    Osd7456Emulator chip;
    Max7456 osd(chip, 10);
    TEST_ASSERT_TRUE(osd.begin());
    for (int i = 0; i < 20; ++i) osd.flush(s, 40);
    TEST_ASSERT_EQUAL_STRING("   ANGL                       ", chip.row(0).c_str());
    TEST_ASSERT_EQUAL_STRING(std::string(30, ' ').c_str(), chip.row(15).c_str());

    // OSD ушёл в очки (osd_displayport_device = MSP) — чип пуст; вернули — рисует снова
    const int before = chip.charWrites;
    osd.blank();
    osd.blank();
    TEST_ASSERT_EQUAL(before, chip.charWrites);
    TEST_ASSERT_EQUAL_UINT8(0, chip.memory[3]);
    for (int i = 0; i < 20; ++i) osd.flush(s, 40);
    TEST_ASSERT_EQUAL_STRING("   ANGL                       ", chip.row(0).c_str());

    // vcd_video_system: NTSC насильно при камере PAL, затем снова по камере
    TEST_ASSERT_TRUE(osd.isPal());
    osd.forceStandard(2);
    osd.check();
    TEST_ASSERT_FALSE(osd.isPal());
    TEST_ASSERT_EQUAL_UINT8(13, osd.rows());
    osd.forceStandard(0);
    osd.check();
    TEST_ASSERT_TRUE(osd.isPal());
    chip.palSignal = false;
    osd.forceStandard(1);
    osd.check();
    TEST_ASSERT_TRUE(osd.isPal());

    // меню — блок в 30 столбцов посередине большого экрана
    CopterParams& p = five5Params();
    OsdMenu menu;
    const CopterRc open = sticks(1500, 1000, 2000, 1500);   // газ в центре, рыск влево, тангаж от себя
    for (int i = 0; i < 100 && !menu.isOpen(); ++i) menu.update(open, false, 0.01f, p);
    TEST_ASSERT_TRUE(menu.isOpen());
    OsdScreen hd;
    hd.setCanvas(53, 20);
    menu.draw(hd, p);
    const std::string title = screenRow(hd, 0);
    const size_t at = title.find("MENU");
    TEST_ASSERT_TRUE(at != std::string::npos);
    TEST_ASSERT_TRUE_MESSAGE(at >= 11 && at < 11 + 30, title.c_str());
    TEST_ASSERT_EQUAL_UINT8('>', hd.at(2, 12));
    TEST_ASSERT_EQUAL_STRING("PITCH MOVE  ROLL SET  YAW BACK", screenRow(hd, 19).substr(11, 30).c_str());
}

// Порт очков: отвечает на их опрос, кадры OSD не рвутся и не мешаются с
// ответами даже на медленном UART.
void test_msp_port_answers_goggles_and_never_tears_frames()
{
    MspBench m;
    m.bench.run(2.5f);
    WireUart uart;
    MspPort port(uart);
    uint32_t now = 0;
    auto answer = [&](const msp::Parser& in, uint8_t* out, size_t capacity) { return m.msp.handle(in, out, capacity, now, true); };

    // до begin() порт молчит и ничего не читает
    uart.push(DisplayPortGoggles::request(101));
    port.poll(now, answer);
    TEST_ASSERT_FALSE(port.seen());
    TEST_ASSERT_TRUE(uart.tx.empty());
    uart.rx.clear();
    uart.rxAt = 0;

    port.begin();
    TEST_ASSERT_EQUAL_UINT32(115200, uart.baud);
    TEST_ASSERT_FALSE(port.seen());

    OsdScreen s;
    s.setCanvas(53, 20);
    OsdLayout l;
    l.pos[OSD_FLYTIME] = osdPos(45, 19);
    s.compose(flyingData(), l, nullptr);
    DisplayPort dp;
    DisplayPortGoggles g;
    g.resize(53, 20);

    uart.capacity = 1024;   // буфер передачи UART, как на плате; уходит по 9 байт за такт
    for (int tick = 0; tick < 3000; ++tick, ++now)
    {
        if (tick % 50 == 0) dp.render(s, now);
        if (tick % 100 == 3) uart.push(DisplayPortGoggles::request(101));   // MSP_STATUS — ARM
        if (tick % 250 == 7) uart.push(DisplayPortGoggles::request(130));   // MSP_BATTERY_STATE
        if (tick == 500) uart.push({ 0x00, 0xFF, '$', 'M', '<', 0, 101, 0x33 });   // мусор и битая сумма — мимо
        port.poll(now, answer);
        dp.drain(port);
        uart.drain(9);
        g.feed(uart.take());
    }
    TEST_ASSERT_TRUE_MESSAGE(g.clean(), g.text().c_str());
    assertShown(s, g);
    TEST_ASSERT_TRUE(g.draws >= 20);
    TEST_ASSERT_TRUE(g.heartbeats >= 2);
    TEST_ASSERT_EQUAL(30, g.replyCount[101]);
    TEST_ASSERT_EQUAL(12, g.replyCount[130]);
    TEST_ASSERT_EQUAL(0, static_cast<int>(g.errorCount.size()));
    TEST_ASSERT_EQUAL_UINT32(42, port.requests);
    TEST_ASSERT_EQUAL_UINT32(1, port.parseErrors());
    TEST_ASSERT_EQUAL_UINT32(0, port.dropped);
    TEST_ASSERT_EQUAL_UINT32(42, m.msp.deviceFrames);
    TEST_ASSERT_EQUAL_UINT32(0, m.msp.frames);   // «конфигуратор на связи» не считается
    TEST_ASSERT_TRUE(port.seen());
    TEST_ASSERT_TRUE(port.alive(now));
    TEST_ASSERT_FALSE(port.alive(now + MspPort::ALIVE_MS + 1000));

    // тесный и медленный UART (буфер 48 байт, 4 байта за такт): что не влезло
    // целиком — не пишется вовсе; на проводе по-прежнему только целые кадры
    uart.capacity = 48;
    const int drawsBefore = g.draws;
    for (int tick = 0; tick < 4000; ++tick, ++now)
    {
        if (tick % 50 == 0) dp.render(s, now);
        if (tick % 10 == 3) uart.push(DisplayPortGoggles::request(101));
        port.poll(now, answer);
        dp.drain(port);
        uart.drain(4);
        g.feed(uart.take());
    }
    TEST_ASSERT_TRUE_MESSAGE(g.clean(), g.text().c_str());
    TEST_ASSERT_TRUE(port.dropped > 0);           // часть ответов не влезла — очки спросят ещё раз
    TEST_ASSERT_TRUE(g.replyCount[101] > 30);     // но часть дошла
    TEST_ASSERT_TRUE(g.draws > drawsBefore);      // и экран, хоть и реже, обновляется
    assertShown(s, g);
}

void test_msp_port_queue_and_rx_budget()
{
    WireUart uart;
    MspPort port(uart);
    const std::vector<uint8_t> frame(60, 0x55);
    // порт не открыт — писать некуда
    TEST_ASSERT_EQUAL_UINT32(0, port.room());
    TEST_ASSERT_FALSE(port.queue(frame.data(), frame.size()));
    port.begin();
    TEST_ASSERT_EQUAL_UINT32(MspPort::UNLIMITED, port.room());   // UART не говорит, сколько места
    // кадр — целиком или никак: очередью служит буфер передачи UART
    uart.capacity = 100;
    TEST_ASSERT_EQUAL_UINT32(100, port.room());
    TEST_ASSERT_TRUE(port.queue(frame.data(), frame.size()));
    TEST_ASSERT_EQUAL_UINT32(40, port.room());
    TEST_ASSERT_FALSE(port.queue(frame.data(), frame.size()));   // 60 в 40 не влезет — не пишется и куском
    TEST_ASSERT_EQUAL_UINT32(60, uart.buffer.size());
    uart.drain(30);
    TEST_ASSERT_TRUE(port.queue(frame.data(), frame.size()));
    TEST_ASSERT_EQUAL_UINT32(120, port.sentBytes);
    uart.drain(1000);
    TEST_ASSERT_EQUAL_UINT32(120, uart.take().size());

    // за такт читается не больше RX_PER_POLL байт — остальное в следующий
    uart.capacity = -1;
    for (int i = 0; i < 40; ++i) uart.push(DisplayPortGoggles::request(1));   // 240 байт запросов
    int answered = 0;
    uint16_t lastSize = 0;
    auto count = [&](const msp::Parser& in, uint8_t* out, size_t capacity) {
        ++answered;
        lastSize = in.size;
        const uint8_t one = in.size ? in.payload[in.size - 1] : 7;
        return msp::frame(out, capacity, in.version, in.cmd, false, &one, 1);
    };
    port.poll(0, count);
    TEST_ASSERT_EQUAL(16, answered);   // 96 байт = 16 запросов по 6
    port.poll(1, count);
    port.poll(2, count);
    TEST_ASSERT_EQUAL(40, answered);
    TEST_ASSERT_EQUAL_UINT16(1, port.lastCommand);
    TEST_ASSERT_EQUAL_UINT32(40 * 7, uart.take().size());

    // запрос с данными доходит до обработчика целиком (до REQUEST_MAX байт)
    std::vector<uint8_t> data(MspPort::REQUEST_MAX);
    for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>(i + 1);
    uart.push(DisplayPortGoggles::request(45, data));
    for (int i = 0; i < 3; ++i) port.poll(3 + i, count);
    TEST_ASSERT_EQUAL(41, answered);
    TEST_ASSERT_EQUAL_UINT16(MspPort::REQUEST_MAX, lastSize);
    const std::vector<uint8_t> echoed = uart.take();
    TEST_ASSERT_EQUAL_UINT32(7, echoed.size());
    TEST_ASSERT_EQUAL_UINT8(MspPort::REQUEST_MAX, echoed[5]);   // последний байт данных — не обрезан
    // длиннее — кадр проглатывается целиком (ошибка), следующий запрос разбирается как ни в чём не бывало
    data.assign(200, '$');   // данные, похожие на начало кадра, поток не сбивают
    uart.push(DisplayPortGoggles::request(45, data));
    uart.push(DisplayPortGoggles::request(2));
    for (int i = 0; i < 4; ++i) port.poll(10 + i, count);
    TEST_ASSERT_EQUAL(42, answered);
    TEST_ASSERT_EQUAL_UINT32(1, port.parseErrors());
    TEST_ASSERT_EQUAL_UINT16(2, port.lastCommand);
    TEST_ASSERT_EQUAL_UINT32(42, port.requests);

    // UART занят — ответ не ждёт и не рвётся: пропадает целиком, счётчик растёт
    uart.take();
    uart.capacity = 10;
    uart.buffer.assign(8, 0);
    uart.push(DisplayPortGoggles::request(1));
    port.poll(20, count);
    TEST_ASSERT_EQUAL(43, answered);
    TEST_ASSERT_EQUAL_UINT32(1, port.dropped);
    TEST_ASSERT_EQUAL_UINT32(8, uart.buffer.size());
}

// DJI V1 / Vista без WTFOS (P37): раскладка OSD из MSP_OSD_CONFIG и биты режимов на постоянных местах.
void test_msp_osd_config_for_dji_and_configurator()
{
    MspBench m;
    m.bench.rc.mode = CopterMode::ANGLE;
    m.bench.run(2.5f);
    std::vector<uint8_t> p;

    // конфигуратор: раскладка BF 4.5 (80 элементов), позиции — как в настройках
    p = m.get(84);
    TEST_ASSERT_EQUAL_UINT8(1, p[0] & 1u);
    TEST_ASSERT_EQUAL_UINT8(0, p[1]);   // vcd_video_system = AUTO
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(m.params.value(PARAM_OSD_RSSI_ALARM)), p[3]);
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_OSD_CAP_ALARM)), le16(p, 4));
    TEST_ASSERT_EQUAL_UINT8(80, p[7]);
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_OSD_FLYMODE_POS)), le16(p, 10 + 2 * 7));
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(m.params.value(PARAM_OSD_LINK_QUALITY_POS)), le16(p, 10 + 2 * 46));
    TEST_ASSERT_EQUAL_UINT16(0, le16(p, 10 + 2 * 20));   // профиля PID на экране у нас нет
    size_t at = 10 + 2 * 80;
    TEST_ASSERT_EQUAL_UINT8(31, p[at]);
    TEST_ASSERT_EQUAL_UINT8(1, p[at + 1 + 11]);   // макс. высота
    TEST_ASSERT_EQUAL_UINT8(0, p[at + 1 + 0]);    // дата и время — нет
    at += 1 + 31;
    TEST_ASSERT_EQUAL_UINT8(2, p[at]);
    at += 1 + 4;
    const uint16_t warnLow = le16(p, at);
    TEST_ASSERT_EQUAL_UINT8(20, p[at + 2]);
    TEST_ASSERT_EQUAL_UINT32((1u << 0) | (1u << 3) | (1u << 9) | (1u << 14), le32(p, at + 3) & ((1u << 0) | (1u << 3) | (1u << 9) | (1u << 14)));
    TEST_ASSERT_EQUAL_UINT16(warnLow, le32(p, at + 3) & 0xFFFF);
    TEST_ASSERT_EQUAL_UINT32(at + 3 + 4 + 2 + 1 + 2 + 2 + 2, p.size());

    // запись с вкладки OSD: позиция элемента, строка статистики, общие настройки
    TEST_ASSERT_TRUE(m.ask(85, { 1, 0x67, 0x08 }, p));   // напряжение: x 7, y 3, показан
    TEST_ASSERT_EQUAL_FLOAT(0x867, m.params.value(PARAM_OSD_VBAT_POS));
    TEST_ASSERT_TRUE(m.ask(85, { 11, 0, 0, 0 }, p));      // экран 0: макс. высота выключена
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.params.value(PARAM_OSD_STAT_MAX_ALT));
    TEST_ASSERT_TRUE(m.ask(85, { 20, 0x01, 0x08 }, p));   // элемента нет у нас — молча принят
    TEST_ASSERT_FALSE(m.ask(85, { 90, 0x01, 0x08 }, p));
    TEST_ASSERT_TRUE(m.ask(85, { 0xFF, 3, 1, 30, 0xDC, 0x05, 0, 0, 200, 0, 0x01, 0, 0x01, 0, 0, 0, 1, 0, 24, 11, 70, 0 }, p));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, m.params.value(PARAM_VCD_VIDEO_SYSTEM));
    TEST_ASSERT_EQUAL_FLOAT(30.0f, m.params.value(PARAM_OSD_RSSI_ALARM));
    TEST_ASSERT_EQUAL_FLOAT(1500.0f, m.params.value(PARAM_OSD_CAP_ALARM));
    TEST_ASSERT_EQUAL_FLOAT(200.0f, m.params.value(PARAM_OSD_ALT_ALARM));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.params.value(PARAM_OSD_WARN_ARMING_DISABLE));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, m.params.value(PARAM_OSD_WARN_BATT_CRITICAL));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.params.value(PARAM_OSD_WARN_OVERLOAD));   // своё — не трогается
    TEST_ASSERT_EQUAL_FLOAT(70.0f, m.params.value(PARAM_OSD_LINK_QUALITY_ALARM));
    TEST_ASSERT_TRUE(m.msp.hasUnsaved());

    // очки DJI: 57 элементов (как INAV), экран 30 × 16, «показан» во всех профилях
    m.fromDevice = true;
    m.params.setValue(PARAM_OSD_FLYMODE_POS, 0, 0x0800 | 13 | (2 << 5));
    m.params.setValue(PARAM_OSD_ALTITUDE_POS, 0, 0x0800 | 0x400 | 8 | (18 << 5));   // x 40, y 18 — за краем SD
    m.params.setValue(PARAM_OSD_CRAFT_NAME_POS, 0, 5 | (5 << 5));                   // спрятан
    p = m.get(84);
    TEST_ASSERT_EQUAL_UINT8(57, p[7]);
    TEST_ASSERT_EQUAL_UINT16(0x3800 | 13 | (2 << 5), le16(p, 10 + 2 * 7));
    TEST_ASSERT_EQUAL_UINT16(0x3800 | 29 | (15 << 5), le16(p, 10 + 2 * 15));
    TEST_ASSERT_EQUAL_UINT16(0, le16(p, 10 + 2 * 8));
    TEST_ASSERT_EQUAL_UINT32(10 + 2 * 57 + 1 + 31 + 1 + 4 + 2 + 1 + 4 + 2 + 1 + 2 + 2, p.size());

    // биты режимов для очков: 0 ARM, 1 ANGLE, 2 HORIZON, 3 HEADFREE, ни одного — ACRO.
    // До ARM — с тумблеров: ANGLE на AUX1, HORIZON на AUX2, HEADFREE на AUX3
    RcConfig rcCfg;
    char err[64];
    TEST_ASSERT_TRUE(rcCfg.parseAux("0 1 0 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(rcCfg.parseAux("1 2 1 1700 2100 0 0", err, sizeof(err)));
    TEST_ASSERT_TRUE(rcCfg.parseAux("2 6 2 1700 2100 0 0", err, sizeof(err)));
    RxInput rxIn;
    rxIn.configure(rcCfg, 885, 2115);
    uint16_t ch[10] = { 1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000, 1000, 1000 };
    rxIn.read(ch, 10, true);
    m.msp.setRx(&rxIn, ch, 10);
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(1u << 1, le32(p, 6));
    ch[4] = 1000;
    ch[5] = 2000;
    rxIn.read(ch, 10, true);
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(1u << 2, le32(p, 6));
    ch[6] = 2000;
    rxIn.read(ch, 10, true);
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(1u << 3, le32(p, 6));
    ch[5] = 1000;   // ACRO: HEADFREE в ACRO не действует
    rxIn.read(ch, 10, true);
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(0, le32(p, 6));
    // в ARM — режим контроллера
    m.bench.rc.mode = CopterMode::HORIZON;
    m.bench.rc.armSwitch = true;
    m.bench.run(0.05f);
    TEST_ASSERT_TRUE(m.bench.ctl.isArmed());
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(1u | (1u << 2), le32(p, 6));
    m.bench.rc.armSwitch = false;
    m.bench.run(0.05f);
}

// Что очки спрашивают у полётника и что им нельзя.
void test_msp_from_goggles_canvas_gps_and_safety()
{
    MspBench m;
    m.bench.run(2.5f);
    std::vector<uint8_t> p;

    // размер экрана очков — не настройка: в «несохранённые» не попадает, ARM не запрещает
    m.fromDevice = true;
    TEST_ASSERT_EQUAL_UINT8(0, m.msp.deviceCanvasCols());
    TEST_ASSERT_TRUE(m.ask(188, { 53, 20 }, p));
    TEST_ASSERT_EQUAL_UINT8(53, m.msp.deviceCanvasCols());
    TEST_ASSERT_EQUAL_UINT8(20, m.msp.deviceCanvasRows());
    TEST_ASSERT_FALSE(m.msp.hasUnsaved());
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs));
    TEST_ASSERT_FALSE(m.ask(188, { 0, 20 }, p));
    TEST_ASSERT_FALSE(m.ask(188, { 53 }, p));
    TEST_ASSERT_EQUAL_UINT8(53, m.msp.deviceCanvasCols());
    // MSP_OSD_CANVAS — экран, который сейчас рисуется
    p = m.get(189);
    TEST_ASSERT_EQUAL_UINT32(2, p.size());
    TEST_ASSERT_EQUAL_UINT8(30, p[0]);
    TEST_ASSERT_EQUAL_UINT8(16, p[1]);
    m.msp.setOsdCanvas(53, 20);
    p = m.get(189);
    TEST_ASSERT_EQUAL_UINT8(53, p[0]);
    TEST_ASSERT_EQUAL_UINT8(20, p[1]);

    // ARM очки узнают из MSP_STATUS: первый флаг режимов — ARM
    uint8_t boxes = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(BOX_ARM), static_cast<int>(boxTable(boxes)[0].id));
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(0, le32(p, 6) & 1u);
    m.bench.rc.armSwitch = true;
    m.bench.run(0.05f);
    TEST_ASSERT_TRUE(m.bench.ctl.isArmed());
    p = m.get(101);
    TEST_ASSERT_EQUAL_UINT32(1, le32(p, 6) & 1u);
    m.bench.rc.armSwitch = false;
    m.bench.run(0.05f);
    TEST_ASSERT_FALSE(m.bench.ctl.isArmed());

    // GPS: MSP_RAW_GPS и MSP_COMP_GPS по раскладке BF
    p = m.get(106);
    TEST_ASSERT_EQUAL_UINT32(18, p.size());
    TEST_ASSERT_EQUAL_UINT8(0, p[0]);   // GPS не подключён — фикса нет
    GpsHome home;
    GpsFix fix;
    fix.valid = true;
    fix.satellites = 14;
    fix.latitude = 55.7558;
    fix.longitude = -37.6173;
    fix.altitudeM = 156.0f;
    fix.speedMs = 12.5f;
    fix.courseDeg = 271.5f;
    fix.accuracyM = 1.2f;
    home.update(fix, true);            // ARM — дом здесь
    fix.latitude += 0.001;             // 111 м на север
    home.update(fix, true);
    m.msp.setGps(&home);
    p = m.get(106);
    TEST_ASSERT_EQUAL_UINT8(1, p[0]);
    TEST_ASSERT_EQUAL_UINT8(14, p[1]);
    TEST_ASSERT_INT32_WITHIN(2, 557568000, static_cast<int32_t>(le32(p, 2)));
    TEST_ASSERT_INT32_WITHIN(2, -376173000, static_cast<int32_t>(le32(p, 6)));
    TEST_ASSERT_EQUAL_UINT16(156, le16(p, 10));
    TEST_ASSERT_EQUAL_UINT16(1250, le16(p, 12));
    TEST_ASSERT_EQUAL_UINT16(2715, le16(p, 14));
    TEST_ASSERT_EQUAL_UINT16(24, le16(p, 16));
    p = m.get(107);
    TEST_ASSERT_EQUAL_UINT32(5, p.size());
    TEST_ASSERT_UINT16_WITHIN(2, 111, le16(p, 0));
    TEST_ASSERT_EQUAL_UINT16(180, le16(p, 2));   // дом на юге
    TEST_ASSERT_EQUAL_UINT8(1, p[4]);

    // с порта очков нельзя: крутить моторы, слать команды DShot, запрещать ARM, перезагружать
    std::vector<uint8_t> spin;
    for (int i = 0; i < 8; ++i)
    {
        spin.push_back(1100 & 0xFF);
        spin.push_back(1100 >> 8);
    }
    TEST_ASSERT_FALSE(m.ask(214, spin, p));
    TEST_ASSERT_FALSE(m.bench.ctl.motorTestActive());
    TEST_ASSERT_FALSE(m.ask(99, { 1 }, p));
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs));
    TEST_ASSERT_FALSE(m.ask(68, { 0 }, p));
    uint8_t mode = 9;
    TEST_ASSERT_FALSE(m.msp.takeReboot(mode));

    // конфигуратор запустил проверку моторов и пропал — очки своим опросом её не держат
    m.fromDevice = false;
    TEST_ASSERT_TRUE(m.ask(214, spin, p));
    m.bench.run(0.1f);
    TEST_ASSERT_TRUE(m.bench.ctl.motorTestActive());
    m.fromDevice = true;
    for (int k = 0; k < 4; ++k)
    {
        m.get(101);
        m.bench.run(0.5f);
    }
    TEST_ASSERT_FALSE(m.bench.ctl.motorTestActive());
    // и запрет ARM от конфигуратора снимается, когда тот замолчал, хоть очки и спрашивают
    m.fromDevice = false;
    TEST_ASSERT_TRUE(m.ask(99, { 1 }, p));
    TEST_ASSERT_TRUE(m.msp.blocksArming(m.nowMs));
    m.fromDevice = true;
    m.nowMs += CopterMsp::ARMING_HOLD_MS + 500;
    m.get(101);
    TEST_ASSERT_FALSE(m.msp.blocksArming(m.nowMs));
}

// Передатчик на MSP (HDZero, Walksnail): читает MSP_VTX_CONFIG с порта очков.
void test_msp_adjustment_ranges()
{
    MspBench m;
    std::vector<uint8_t> pl;
    // № 3: AUX2 1700..2100, PITCH P абсолютно с AUX3, центр 40, масштаб 20
    TEST_ASSERT_TRUE(m.ask(53, { 3, 0, 1, 32, 48, ADJ_PITCH_P, 2, 40, 0, 20, 0 }, pl));
    TEST_ASSERT_EQUAL_UINT16(1700, m.params.adjRanges().range(3).startUs);
    TEST_ASSERT_EQUAL_UINT16(40, m.params.adjRanges().range(3).center);
    TEST_ASSERT_FALSE(m.ask(53, { 3, 0, 1, 32, 48, 99, 2 }, pl));   // функции нет
    pl = m.get(52);
    TEST_ASSERT_EQUAL_UINT32(AdjRangeTable::SLOTS * 10, pl.size());
    const uint8_t want[10] = { 0, 1, 32, 48, ADJ_PITCH_P, 2, 40, 0, 20, 0 };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, pl.data() + 30, 10);
    TEST_ASSERT_EQUAL_UINT8(0, pl[4]);   // пустая строка
}

void test_msp_vtx_follows_the_request()
{
    MspBench m;
    m.bench.run(2.5f);
    m.params.setValue(PARAM_VTX_BAND, 0, 5.0f);       // R
    m.params.setValue(PARAM_VTX_CHANNEL, 0, 1.0f);
    m.params.setValue(PARAM_VTX_POWER, 0, 3.0f);
    m.params.setValue(PARAM_VTX_LOW_POWER_DISARM, 0, 1.0f);
    std::vector<uint8_t> p;

    // передатчика нет (vtx_protocol = NONE) — как раньше: «не поддерживается», не готов
    p = m.get(88);
    TEST_ASSERT_EQUAL_HEX8(0, p[0]);
    TEST_ASSERT_EQUAL_UINT8(0, p[7]);

    MspVtxLink link;
    VtxRequest want;
    want.band = 5;
    want.channel = 3;                 // тумблером выбрали R3
    want.frequencyMhz = vtxFrequency(5, 3);
    want.powerLevel = 1;              // без ARM — слабее (vtx_low_power_disarm)
    want.pit = true;
    TEST_ASSERT_FALSE(link.online());
    TEST_ASSERT_FALSE(link.changed(want, 1));   // его ещё нет — слать некому
    link.polled();                              // спросил MSP_VTX_CONFIG
    TEST_ASSERT_TRUE(link.online());
    TEST_ASSERT_TRUE(link.changed(want, 1));    // первый раз — послать
    TEST_ASSERT_FALSE(link.changed(want, 1));   // ничего не менялось
    m.msp.setMspVtx(link.online(), want);

    // самому передатчику (порт очков) — что нужно сейчас
    m.fromDevice = true;
    p = m.get(88);
    TEST_ASSERT_EQUAL_UINT8(5, p[0]);           // VTXDEV_MSP
    TEST_ASSERT_EQUAL_UINT8(5, p[1]);
    TEST_ASSERT_EQUAL_UINT8(3, p[2]);
    TEST_ASSERT_EQUAL_UINT8(1, p[3]);
    TEST_ASSERT_EQUAL_UINT8(1, p[4]);           // PIT
    TEST_ASSERT_EQUAL_UINT16(vtxFrequency(5, 3), le16(p, 5));
    TEST_ASSERT_EQUAL_UINT8(1, p[7]);           // готов
    TEST_ASSERT_EQUAL_UINT8(1, p[8]);           // vtx_low_power_disarm
    // конфигуратору и пульту — что записано в настройках (иначе Lua сохранил бы «слабее» насовсем)
    m.fromDevice = false;
    p = m.get(88);
    TEST_ASSERT_EQUAL_UINT8(5, p[0]);
    TEST_ASSERT_EQUAL_UINT8(1, p[2]);
    TEST_ASSERT_EQUAL_UINT8(3, p[3]);
    TEST_ASSERT_EQUAL_UINT8(1, p[4]);

    // кадр без запроса — тот же ответ, MSP v1 '>'
    uint8_t frame[48];
    const size_t n = m.msp.vtxConfigFrame(frame, sizeof(frame));
    TEST_ASSERT_TRUE(n > 6);
    DisplayPortGoggles vtxDevice;
    vtxDevice.feed(frame, n);
    TEST_ASSERT_TRUE(vtxDevice.clean());
    TEST_ASSERT_EQUAL(1, vtxDevice.replyCount[88]);
    TEST_ASSERT_EQUAL_UINT8(3, vtxDevice.replies[88][2]);
    TEST_ASSERT_EQUAL_UINT8(1, vtxDevice.replies[88][4]);

    // сменили канал / сняли PIT / заармили (мощность) — каждый раз новый кадр
    want.channel = 4;
    want.frequencyMhz = vtxFrequency(5, 4);
    TEST_ASSERT_TRUE(link.changed(want, 1));
    want.pit = false;
    TEST_ASSERT_TRUE(link.changed(want, 1));
    want.powerLevel = 3;
    TEST_ASSERT_TRUE(link.changed(want, 1));
    TEST_ASSERT_TRUE(link.changed(want, 0));    // vtx_low_power_disarm выключили
    TEST_ASSERT_FALSE(link.changed(want, 0));
    // режим VTX CONTROL DISABLE — не трогаем
    want.control = false;
    want.channel = 8;
    TEST_ASSERT_FALSE(link.changed(want, 0));

    // VTX Admin ExpressLRS: канал с пульта (MSP_SET_VTX_CONFIG) — в настройки, как и раньше
    m.fromDevice = false;
    TEST_ASSERT_TRUE(m.ask(89, { 34, 0, 2, 0 }, p));   // (5−1)·8 + (3−1) = 34 → R3, уровень 2
    TEST_ASSERT_EQUAL_FLOAT(5.0f, m.params.value(PARAM_VTX_BAND));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, m.params.value(PARAM_VTX_CHANNEL));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, m.params.value(PARAM_VTX_POWER));
}

// Настройки вывода OSD — имена и значения как в BF.
void test_osd_output_params()
{
    CopterParams& p = five5Params();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_OSD_DISPLAYPORT_DEVICE));   // AUTO
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_VCD_VIDEO_SYSTEM));         // AUTO
    TEST_ASSERT_EQUAL_FLOAT(53.0f, p.value(PARAM_OSD_CANVAS_WIDTH));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, p.value(PARAM_OSD_CANVAS_HEIGHT));
    TEST_ASSERT_EQUAL_FLOAT(12.0f, p.value(PARAM_OSD_FRAMERATE_HZ));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_DISPLAYPORT_MSP_COL_ADJUST));
    TEST_ASSERT_EQUAL_STRING("osd_displayport_device", paramInfo(PARAM_OSD_DISPLAYPORT_DEVICE).name);
    TEST_ASSERT_EQUAL_STRING("vcd_video_system", paramInfo(PARAM_VCD_VIDEO_SYSTEM).name);
    TEST_ASSERT_EQUAL_STRING("osd_canvas_width", paramInfo(PARAM_OSD_CANVAS_WIDTH).name);
    TEST_ASSERT_EQUAL_STRING("osd_canvas_height", paramInfo(PARAM_OSD_CANVAS_HEIGHT).name);
    TEST_ASSERT_EQUAL_STRING("displayport_msp_col_adjust", paramInfo(PARAM_DISPLAYPORT_MSP_COL_ADJUST).name);
    TEST_ASSERT_EQUAL_STRING("displayport_msp_row_adjust", paramInfo(PARAM_DISPLAYPORT_MSP_ROW_ADJUST).name);
    TEST_ASSERT_EQUAL_STRING("osd_framerate_hz", paramInfo(PARAM_OSD_FRAMERATE_HZ).name);
    // номера значений — как в BF: 0 NONE, 1 AUTO, 2 MAX7456, 3 MSP; 0 AUTO, 1 PAL, 2 NTSC, 3 HD
    TEST_ASSERT_EQUAL(3, static_cast<int>(OsdDevice::MSP));
    TEST_ASSERT_EQUAL(2, static_cast<int>(OsdDevice::MAX7456));
    TEST_ASSERT_EQUAL(3, static_cast<int>(VideoSystem::HD));

    // строки diff из BF для цифровых очков принимаются как есть
    Bench bench;
    CliCapture port;
    CopterCli cli(p, bench.ctl, port);
    cli.execute("#");
    cli.execute("set osd_displayport_device = MSP");
    cli.execute("set vcd_video_system = HD");
    cli.execute("set osd_canvas_width = 50");
    cli.execute("set osd_canvas_height = 18");
    cli.execute("set displayport_msp_col_adjust = -2");
    port.take();
    TEST_ASSERT_EQUAL_FLOAT(3.0f, p.value(PARAM_OSD_DISPLAYPORT_DEVICE));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, p.value(PARAM_VCD_VIDEO_SYSTEM));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, p.value(PARAM_OSD_CANVAS_WIDTH));
    TEST_ASSERT_EQUAL_FLOAT(18.0f, p.value(PARAM_OSD_CANVAS_HEIGHT));
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, p.value(PARAM_DISPLAYPORT_MSP_COL_ADJUST));
    cli.execute("get osd_displayport_device");
    const std::string out = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(out, "osd_displayport_device = MSP"), out.c_str());
    TEST_ASSERT_TRUE_MESSAGE(has(out, "NONE, AUTO, MAX7456, MSP"), out.c_str());
    cli.execute("exit");
    port.take();
    five5Params();   // вернуть умолчания для следующих тестов
}

// ---------------- 128, 130–132: оценка положения, компас, POS HOLD ----------------
namespace
{
    // Коптер летит по прямой/с ускорением; GPS — 10 Гц, фикс описывает то, что
    // было delayS назад. Оси «от включения» повёрнуты на bootDeg от севера.
    struct EstRun
    {
        PositionEstimator est;
        double n = 0, e = 0, vn = 0, ve = 0;
        float bootDeg = 0;       // курс носа при включении (рысканье гироскопа 0)
        float delayS = 0.1f;
        bool compass = false;
        float compassErrDeg = 0;
        bool gpsOn = true;
        uint8_t sats = 12;
        long step = 0;
        double histN[400] = {}, histE[400] = {}, histVn[400] = {}, histVe[400] = {};

        // seconds с ускорением (aN, aE) в земных осях, цикл 1 кГц
        void run(double seconds, double aN, double aE)
        {
            const float dt = 0.001f;
            const long count = std::lround(seconds * 1000.0);
            for (long i = 0; i < count; ++i, ++step)
            {
                vn += aN * dt;
                ve += aE * dt;
                n += vn * dt;
                e += ve * dt;
                histN[step % 400] = n;
                histE[step % 400] = e;
                histVn[step % 400] = vn;
                histVe[step % 400] = ve;
                // акселерометр — в осях «от включения»
                const double b = bootDeg * 0.017453293;
                const float ax = static_cast<float>(aN * std::cos(b) + aE * std::sin(b));
                const float ay = static_cast<float>(-aN * std::sin(b) + aE * std::cos(b));
                GpsInput g;
                g.fix = true;
                g.sats = sats;
                g.home = true;
                g.headingTrusted = compass;
                g.headingDeg = bootDeg + compassErrDeg;
                if (gpsOn && step % 100 == 0)
                {
                    const long back = std::min(step, std::lround(delayS * 1000.0));
                    const long at = (step - back) % 400;
                    g.fresh = true;
                    g.northM = static_cast<float>(histN[at]);
                    g.eastM = static_cast<float>(histE[at]);
                    g.velN = static_cast<float>(histVn[at]);
                    g.velE = static_cast<float>(histVe[at]);
                }
                est.update(ax, ay, 0.0f, g, true, dt);
            }
        }

        double error() const { return std::hypot(est.north() - n, est.east() - e); }
    };
}

// Задержка GPS: на 15 м/с фикс отстаёт от коптера на 1.5 м (0.1 с), а оценка —
// нет: фикс сравнивается с тем, где оценка была 0.1 с назад. Не знать о
// задержке (configure(0)) — отстать на те же полтора метра.
void test_position_estimator_compensates_gps_delay()
{
    for (int aware = 1; aware >= 0; --aware)
    {
        EstRun r;
        r.compass = true;
        r.est.configure(aware ? 0.1f : 0.0f);
        r.run(1.0, 0.0, 0.0);
        r.run(5.0, 3.0, 0.0);     // разгон до 15 м/с на север
        r.run(10.0, 0.0, 0.0);    // и летит
        TEST_ASSERT_TRUE(r.est.valid());
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, r.est.velN());
        if (aware) TEST_ASSERT_TRUE(r.error() < 0.15);
        else TEST_ASSERT_FLOAT_WITHIN(0.3, 1.5, r.error());
        // торможение: скорость оценки идёт за акселерометром, а не ждёт GPS
        r.run(0.5, -6.0, 0.0);
        if (aware) TEST_ASSERT_FLOAT_WITHIN(0.2f, 12.0f, r.est.velN());
    }
}

// GPS замолчал — оценка годится ещё полторы секунды (акселерометр ведёт
// дальше), потом — нет. Мало спутников или нет дома — не годится сразу.
void test_position_estimator_gps_loss_and_quality()
{
    EstRun r;
    r.compass = true;
    r.run(3.0, 1.0, 0.5);
    TEST_ASSERT_TRUE(r.est.valid());
    r.gpsOn = false;
    r.run(1.0, 1.0, 0.5);
    TEST_ASSERT_TRUE(r.est.valid());
    TEST_ASSERT_TRUE(r.error() < 0.3);   // секунду без GPS — по акселерометру
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(r.est.valid());
    r.gpsOn = true;
    r.run(0.5, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.est.valid());
    TEST_ASSERT_TRUE(r.error() < 0.5);
    // спутников меньше gps_minimum_sats
    r.est.setMinSats(10);
    r.sats = 7;
    r.run(0.3, 0.0, 0.0);
    TEST_ASSERT_FALSE(r.est.valid());
    // далеко от прежней оценки (переставили дом) — оценка встаёт в новую точку, а не ползёт к ней
    r.sats = 12;
    r.n += 500.0;
    for (int i = 0; i < 400; ++i) r.histN[i] += 500.0;
    r.run(0.3, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.est.valid());
    TEST_ASSERT_TRUE(r.error() < 1.0);
}

// Курс без компаса: коптер включили носом на 70°, гироскоп считает это
// нулём. Разгон и торможение — приращения скорости по GPS и по акселерометру
// расходятся ровно на этот угол: курс выучен. До манёвра источника нет.
void test_position_estimator_learns_heading_from_flight()
{
    EstRun r;
    r.bootDeg = 70.0f;
    r.run(2.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(static_cast<int>(HeadingSource::NONE), static_cast<int>(r.est.headingSource()));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, r.est.headingDeg());   // рысканье гироскопа, как есть
    r.run(1.5, 2.0, 1.0);
    r.run(1.0, -2.0, 0.0);
    TEST_ASSERT_EQUAL(static_cast<int>(HeadingSource::GPS), static_cast<int>(r.est.headingSource()));
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 70.0f, r.est.headingDeg());
    // и оценка положения теперь с акселерометром: в манёвре не отстаёт
    r.run(2.0, 0.0, 3.0);
    TEST_ASSERT_TRUE(r.error() < 0.3);
    // на земле (airborne = false) не учится: толчки при переноске — не полёт
    PositionEstimator ground;
    GpsInput g;
    g.fix = g.home = g.fresh = true;
    g.sats = 12;
    for (int i = 0; i < 3000; ++i)
    {
        g.fresh = i % 100 == 0;
        g.velN = i * 0.002f;
        ground.update(2.0f, 0.0f, 0.0f, g, false, 0.001f);
    }
    TEST_ASSERT_FALSE(ground.gpsHeadingKnown());
}

// Компас есть: курс — по нему сразу. Врёт на 90° — после первого же манёвра
// полёт с ним расходится: компасу веры нет, курс — по GPS; сошлись — снова верим.
void test_position_estimator_rejects_lying_compass()
{
    EstRun r;
    r.bootDeg = 30.0f;
    r.compass = true;
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(static_cast<int>(HeadingSource::MAG), static_cast<int>(r.est.headingSource()));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 30.0f, r.est.headingDeg());
    r.run(2.0, 2.0, 0.0);
    TEST_ASSERT_FALSE(r.est.magDisagrees());   // честный компас манёвром подтверждён
    r.compassErrDeg = 90.0f;
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.est.magDisagrees());
    TEST_ASSERT_EQUAL(static_cast<int>(HeadingSource::GPS), static_cast<int>(r.est.headingSource()));
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 30.0f, r.est.headingDeg());
    r.compassErrDeg = 5.0f;
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(r.est.magDisagrees());
    TEST_ASSERT_EQUAL(static_cast<int>(HeadingSource::MAG), static_cast<int>(r.est.headingSource()));
}

// POS HOLD: что можно и чего нельзя, знаки наклона, стики.
void test_position_hold_checks_and_stick_directions()
{
    PosHoldSettings s;
    PositionHold hold;
    hold.configure(s, 0.001f);
    {
        PositionEstimator none;
        TEST_ASSERT_EQUAL(static_cast<int>(PosHoldFail::NO_GPS), static_cast<int>(hold.check(none)));
    }
    // курс выучен по полёту, компаса нет
    EstRun r;
    r.bootDeg = 90.0f;   // нос на восток
    r.run(1.0, 2.0, 1.0);
    r.run(1.0, -2.0, -1.0);
    r.run(2.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldFail::NO_HEADING), static_cast<int>(hold.check(r.est)));
    TEST_ASSERT_EQUAL_STRING("POSHOLD NO MAG", posHoldFailText(hold.check(r.est)));
    s.withoutMag = true;
    hold.configure(s, 0.001f);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldFail::NONE), static_cast<int>(hold.check(r.est)));

    hold.start(r.est, 0.0f, 0.0f);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldPhase::HOLD), static_cast<int>(hold.phase()));
    // стоит в точке — ровно
    PosHoldCommand c = hold.update(r.est, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(2.5f, 0.0f, c.pitchDeg);
    TEST_ASSERT_FLOAT_WITHIN(2.5f, 0.0f, c.rollDeg);
    // стик вперёд (тангаж от себя) — нос вниз; вправо — крен вправо
    for (int i = 0; i < 5; ++i) c = hold.update(r.est, 0.0f, -1.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldPhase::MOVE), static_cast<int>(hold.phase()));
    TEST_ASSERT_TRUE(c.pitchDeg < -10.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.5f, 0.0f, c.rollDeg);
    TEST_ASSERT_TRUE(c.pitchDeg > -27.0f);   // разгон по стику — половина autopilot_max_angle
    hold.start(r.est, 0.0f, 0.0f);
    for (int i = 0; i < 100; ++i) c = hold.update(r.est, 1.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_TRUE(c.rollDeg > 10.0f);
    // учебный предел наклона
    hold.start(r.est, 0.0f, 0.0f);
    for (int i = 0; i < 100; ++i) c = hold.update(r.est, 0.0f, -1.0f, 8.0f, 0.0f, 0.001f);
    TEST_ASSERT_TRUE(c.pitchDeg > -8.5f);
    // стик в мёртвой зоне не действует; pos_hold_deadband = 0 — стики не действуют вовсе
    hold.start(r.est, 0.0f, 0.0f);
    hold.update(r.est, 0.04f, -0.04f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldPhase::HOLD), static_cast<int>(hold.phase()));
    s.deadband = 0.0f;
    hold.configure(s, 0.001f);
    hold.update(r.est, 1.0f, -1.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldPhase::HOLD), static_cast<int>(hold.phase()));

    // точка осталась позади на 3 м к северу, нос на восток: север — слева, крен влево
    s.deadband = 0.05f;
    hold.configure(s, 0.001f);
    hold.start(r.est, 0.0f, 0.0f);
    r.n -= 3.0;
    for (int i = 0; i < 400; ++i) r.histN[i] -= 3.0;
    r.run(4.0, 0.0, 0.0);
    c = hold.update(r.est, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_TRUE(c.rollDeg < -5.0f);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, 0.0f, c.pitchDeg);
    // унесло дальше 10 м — отказ до выключения режима
    r.n -= 12.0;
    for (int i = 0; i < 400; ++i) r.histN[i] -= 12.0;
    r.run(4.0, 0.0, 0.0);
    hold.update(r.est, 0.0f, 0.0f, 0.0f, 0.0f, 0.001f);
    TEST_ASSERT_FALSE(hold.active());
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldFail::DRIFT), static_cast<int>(hold.check(r.est)));
    TEST_ASSERT_EQUAL_STRING("POSHOLD FAIL", posHoldFailText(hold.check(r.est)));
    hold.clearFail();
    TEST_ASSERT_EQUAL(static_cast<int>(PosHoldFail::NONE), static_cast<int>(hold.check(r.est)));
}

// Компас: установка датчика как align_mag в BF, наклон не мешает курсу,
// склонение, без калибровки или с чужим полем — не верим.
void test_declination_from_gps()
{
    // узлы сетки и точки между ними — против полной модели WMM-2025 на 2027.5
    // (tools/gen_declination.py: declination(model, lat, lon))
    const struct
    {
        double lat, lon;
        float deg, tol;
    } pts[] = {
        { 56.3, 44.0, 13.79f, 0.4f },      // Нижний Новгород
        { 55.75, 37.6, 12.21f, 0.4f },     // Москва
        { 40.7, -74.0, -12.44f, 0.5f },    // Нью-Йорк
        { -33.9, 151.2, 12.85f, 0.5f },    // Сидней
        { 0.0, 0.0, -3.71f, 0.3f },        // узел
        { 50.0, 180.0, declinationAt(50.0, -180.0), 0.01f },   // долгота 180 = −180
    };
    for (const auto& p : pts) TEST_ASSERT_FLOAT_WITHIN(p.tol, p.deg, declinationAt(p.lat, p.lon));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, declinationAt(10.0, -170.0), declinationAt(10.0, 190.0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, declinationAt(80.0, 30.0), declinationAt(89.9, 30.0));   // выше 80 — край сетки
    for (double lat = -80.0; lat <= 80.0; lat += 3.7)   // нигде не выходит за ±180 и не NaN
        for (double lon = -180.0; lon < 180.0; lon += 7.3)
        {
            const float d = declinationAt(lat, lon);
            TEST_ASSERT_TRUE(d == d && d >= -180.0f && d <= 180.0f);
        }

    // пересчёт: первый фикс — сразу, потом — после 10 км
    AutoDeclination a;
    TEST_ASSERT_FALSE(a.update(false, 56.3, 44.0));
    TEST_ASSERT_FALSE(a.valid());
    TEST_ASSERT_TRUE(a.update(true, 56.3, 44.0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, declinationAt(56.3, 44.0), a.value());
    TEST_ASSERT_FALSE(a.update(true, 56.35, 44.05));   // ~6.5 км
    TEST_ASSERT_FALSE(a.update(false, 60.0, 30.0));    // фикса нет — держим последнее
    TEST_ASSERT_FLOAT_WITHIN(0.01f, declinationAt(56.3, 44.0), a.value());
    TEST_ASSERT_TRUE(a.update(true, 56.4, 44.0));      // ~11 км
    TEST_ASSERT_FLOAT_WITHIN(0.01f, declinationAt(56.4, 44.0), a.value());
}

void test_compass_alignment_tilt_and_trust()
{
    // align_mag: поле датчика -> оси рамы (X нос, Y влево, Z вверх)
    const float in[3] = { 1.0f, 2.0f, 3.0f };
    const struct
    {
        MagAlign a;
        float x, y, z;
    } table[] = {
        { MagAlign::BOARD_DEFAULT, 1, 2, 3 },     { MagAlign::CW0, 1, 2, 3 },        { MagAlign::CW90, 2, -1, 3 },
        { MagAlign::CW180, -1, -2, 3 },     { MagAlign::CW270, -2, 1, 3 },     { MagAlign::CW0FLIP, -1, 2, -3 },
        { MagAlign::CW90FLIP, 2, 1, -3 },   { MagAlign::CW180FLIP, 1, -2, -3 }, { MagAlign::CW270FLIP, -2, -1, -3 },
    };
    for (const auto& t : table)
    {
        float out[3];
        alignMag(t.a, in, out);
        TEST_ASSERT_EQUAL_FLOAT(t.x, out[0]);
        TEST_ASSERT_EQUAL_FLOAT(t.y, out[1]);
        TEST_ASSERT_EQUAL_FLOAT(t.z, out[2]);
    }

    // поле Земли в средних широтах: 20 мкТл к северу, 45 вниз
    // коптер носом на восток: север слева (+Y), вниз — это −Z датчика
    AttitudeQuat level;
    const float gyro0[3] = { 0, 0, 0 }, accelLevel[3] = { 0, 0, 1 };
    level.update(gyro0, accelLevel, 0.001f);
    Compass c;
    CompassSettings s;
    const float east[3] = { 0.0f, 20.0f, -45.0f };
    c.configure(s);
    c.update(east, level);
    TEST_ASSERT_FALSE(c.calibrated());
    TEST_ASSERT_FALSE(c.trusted());                        // не откалиброван — не верим
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 90.0f, c.headingDeg(0.0f));
    // калибровка: железо рядом сдвинуло поле на (30, −12, 8)
    s.zero[0] = 30.0f;
    s.zero[1] = -12.0f;
    s.zero[2] = 8.0f;
    c.configure(s);
    const float shifted[3] = { 30.0f, 8.0f, -37.0f };
    c.update(shifted, level);
    TEST_ASSERT_TRUE(c.trusted());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 90.0f, c.headingDeg(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 49.2f, c.fieldUT());
    // курс — поправка к рысканью гироскопа: нос повернул на 30° — курс 120
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 120.0f, c.headingDeg(30.0f));
    // склонение +10°: магнитный север восточнее истинного
    s.declinationDeg = 10.0f;
    c.configure(s);
    c.update(shifted, level);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, c.headingDeg(0.0f));
    TEST_ASSERT_FALSE(c.declinationFromGps());
    // склонение по GPS (mag_declination_auto) важнее ручного, пока включено
    c.setAutoDeclination(-5.0f);
    c.update(shifted, level);
    TEST_ASSERT_TRUE(c.declinationFromGps());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 85.0f, c.headingDeg(0.0f));
    s.autoDeclination = false;   // OFF — снова ручное, даже когда по GPS уже посчитано
    c.configure(s);
    c.update(shifted, level);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, c.headingDeg(0.0f));
    s.autoDeclination = true;
    s.declinationDeg = 0.0f;
    c = Compass();

    // крен 40° вправо, нос на север: курс по плоскому atan2(Y, X) ушёл бы на
    // десятки градусов (вертикальное поле вдвое больше горизонтального)
    AttitudeQuat rolled;
    const float r40 = 40.0f * 0.017453293f;
    const float accelRolled[3] = { 0.0f, sinf(r40), cosf(r40) };   // правый борт вниз — левый (+Y) вверх
    rolled.update(gyro0, accelRolled, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f, rolled.rollDeg());
    // поле в земных осях (20 север, 0, 45 вниз) -> в оси рамы (X нос, Y влево, Z вверх)
    const float d = 45.0f, hN = 20.0f;
    const float rolledField[3] = { hN + s.zero[0], -(d * sinf(r40)) + s.zero[1], -(d * cosf(r40)) + s.zero[2] };
    c.configure(s);
    c.update(rolledField, rolled);
    const float h = c.headingDeg(rolled.yawDeg());
    TEST_ASSERT_TRUE(h < 1.0f || h > 359.0f);

    // установка: датчик повёрнут на 90° по часовой — align_mag = CW90 возвращает курс
    s.align = MagAlign::CW90;
    s.zero[0] = s.zero[1] = 0.0f;
    s.zero[2] = 0.001f;
    c.configure(s);
    // нос на север: поле в раме (20, 0, −45); датчик видит его как (0, 20, −45)
    const float turned[3] = { 0.0f, 20.0f, -45.0f };
    c.update(turned, level);
    const float hn = c.headingDeg(0.0f);
    TEST_ASSERT_TRUE(hn < 1.0f || hn > 359.0f);

    // рядом силовой провод: поле 150 мкТл — не верим
    const float strong[3] = { 120.0f, 80.0f, -45.0f };
    for (int i = 0; i < 100; ++i) c.update(strong, level);
    TEST_ASSERT_FALSE(c.trusted());
    // датчик пропал
    for (int i = 0; i < 100; ++i) c.update(turned, level);
    TEST_ASSERT_TRUE(c.trusted());
    c.lost();
    TEST_ASSERT_FALSE(c.trusted());
}

// Настройки BF 2025 в реестре: имена, умолчания, во что превращаются;
// режим POS HOLD — бокс 11, старше ALTHOLD; предупреждение OSD.
void test_poshold_althold_params_modes_and_osd()
{
    auto setByName = [](CopterParams& params, const char* name, float v) {
        const int id = findParam(name);
        return id >= 0 && params.setValue(static_cast<ParamId>(id), 0, v);
    };
    CopterParams p;
    const struct
    {
        const char* name;
        float def;
    } defaults[] = {
        { "alt_hold_adjust_rate", 50 },      { "alt_hold_deadband", 20 },        { "pos_hold_deadband", 5 },
        { "pos_hold_without_mag", 0 },       { "pos_hold_adjust_rate", 50 },     { "autopilot_max_angle", 50 },
        { "autopilot_position_p", 30 },      { "autopilot_position_i", 30 },     { "autopilot_position_d", 30 },
        { "autopilot_position_a", 30 },      { "autopilot_position_cutoff", 80 }, { "autopilot_altitude_p", 15 },
        { "autopilot_altitude_i", 15 },      { "autopilot_altitude_d", 15 },     { "autopilot_altitude_f", 15 },
        { "autopilot_throttle_min", 1100 },  { "autopilot_throttle_max", 1700 }, { "autopilot_hover_throttle", 0 },
        { "align_mag", 0 },                  { "mag_declination", 0 },           { "mag_zero_x", 0 },
        { "mag_scale_z", 1000 },             { "osd_warn_poshold", 1 },
    };
    for (const auto& d : defaults)
    {
        const int id = findParam(d.name);
        TEST_ASSERT_TRUE_MESSAGE(id >= 0, d.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(d.def, p.value(static_cast<ParamId>(id)), d.name);
    }
    // имена BF — с большой буквой в конце (autopilot_position_P): регистр не важен
    TEST_ASSERT_EQUAL(PARAM_AUTOPILOT_POSITION_P, findParam("autopilot_position_P"));
    TEST_ASSERT_EQUAL_STRING("autopilot", paramGroupName(paramTable()[PARAM_POS_HOLD_DEADBAND].group));

    // умолчания реестра — те же, что у структур (на них летает симулятор)
    CopterSettings s;
    const CopterSettings plain;
    p.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(plain.alt.maxClimb, s.alt.maxClimb);
    TEST_ASSERT_EQUAL_FLOAT(plain.alt.maxDescent, s.alt.maxDescent);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.deadband, s.alt.deadband);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.posGain, s.alt.posGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.velGain, s.alt.velGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.hoverIGain, s.alt.hoverIGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.ffGain, s.alt.ffGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.throttleMin, s.alt.throttleMin);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.alt.throttleMax, s.alt.throttleMax);
    TEST_ASSERT_EQUAL_FLOAT(plain.posHold.adjustRate, s.posHold.adjustRate);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.posHold.deadband, s.posHold.deadband);
    TEST_ASSERT_FALSE(s.posHold.withoutMag);
    TEST_ASSERT_EQUAL_FLOAT(plain.posHold.maxAngleDeg, s.posHold.maxAngleDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, plain.posHold.cutoffHz, s.posHold.cutoffHz);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.hoverThrottle);
    TEST_ASSERT_EQUAL_UINT8(8, s.posHoldMinSats);

    char err[96];
    TEST_ASSERT_TRUE(setByName(p, "alt_hold_adjust_rate", 30));
    TEST_ASSERT_TRUE(setByName(p, "alt_hold_deadband", 40));
    TEST_ASSERT_TRUE(setByName(p, "autopilot_altitude_P", 30));
    TEST_ASSERT_TRUE(setByName(p, "autopilot_hover_throttle", 1275));
    TEST_ASSERT_TRUE(setByName(p, "pos_hold_without_mag", 1));
    TEST_ASSERT_TRUE(setByName(p, "pos_hold_deadband", 0));
    TEST_ASSERT_TRUE(setByName(p, "autopilot_max_angle", 35));
    TEST_ASSERT_TRUE(setByName(p, "gps_minimum_sats", 10));
    p.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, s.alt.maxClimb);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.8f, s.alt.maxDescent);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, s.alt.deadband);   // 40 % хода — по 20 % в стороны
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f * plain.alt.posGain, s.alt.posGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.275f, s.hoverThrottle);
    TEST_ASSERT_TRUE(s.posHold.withoutMag);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.posHold.deadband);
    TEST_ASSERT_EQUAL_FLOAT(35.0f, s.posHold.maxAngleDeg);
    TEST_ASSERT_EQUAL_UINT8(10, s.posHoldMinSats);

    // компас
    TEST_ASSERT_TRUE(setByName(p, "align_mag", 8));
    TEST_ASSERT_TRUE(setByName(p, "mag_declination", 125));
    TEST_ASSERT_TRUE(setByName(p, "mag_zero_y", -153));
    TEST_ASSERT_TRUE(setByName(p, "mag_scale_x", 1100));
    const CompassSettings cs = p.compassSettings();
    TEST_ASSERT_EQUAL(static_cast<int>(MagAlign::CW270FLIP), static_cast<int>(cs.align));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.5f, cs.declinationDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -15.3f, cs.zero[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.1f, cs.scale[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, cs.scale[2]);

    // режим: бокс 11 «POS HOLD», как в BF 2025; старше ALTHOLD и ANGLE
    const BoxInfo* box = findBox(BOX_POSHOLD);
    TEST_ASSERT_NOT_NULL(box);
    TEST_ASSERT_EQUAL_UINT8(11, box->id);
    TEST_ASSERT_EQUAL_STRING("POS HOLD", box->name);
    TEST_ASSERT_TRUE(box->works);
    TEST_ASSERT_EQUAL_UINT8(BOX_POSHOLD, boxForMode(CopterMode::POS_HOLD));
    TEST_ASSERT_EQUAL_STRING("POS_HOLD", copterModeName(CopterMode::POS_HOLD));
    TEST_ASSERT_TRUE(altitudeMode(CopterMode::POS_HOLD));
    TEST_ASSERT_FALSE(altitudeMode(CopterMode::ANGLE));
    RxBench b;
    b.ch[4] = 2000;
    TEST_ASSERT_TRUE(b.cfg.parseAux("2 3 2 1300 2100", err, sizeof(err)));    // ALTHOLD на AUX3
    TEST_ASSERT_TRUE(b.cfg.parseAux("3 11 2 1700 2100", err, sizeof(err)));   // POS HOLD — верх того же тумблера
    b.ch[6] = 1500;
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::ALT_HOLD), static_cast<int>(b.read().mode));
    b.ch[6] = 1900;
    TEST_ASSERT_EQUAL(static_cast<int>(CopterMode::POS_HOLD), static_cast<int>(b.read().mode));

    // OSD: в полёте, важнее перегрузки и LOW BATTERY, но не важнее BATT CRITICAL; выключается
    OsdData d;
    d.armed = true;
    d.posHold = posHoldFailText(PosHoldFail::NO_GPS);
    d.batteryState = 2;
    CopterParams q;
    TEST_ASSERT_EQUAL_STRING("POSHOLD NO GPS", OsdScreen::warningText(d, osdLayoutFrom(q)));
    d.batteryState = 3;
    TEST_ASSERT_EQUAL_STRING("BATT CRITICAL", OsdScreen::warningText(d, osdLayoutFrom(q)));
    d.batteryState = 2;
    TEST_ASSERT_TRUE(setByName(q, "osd_warn_poshold", 0));
    TEST_ASSERT_EQUAL_STRING("LOW BATTERY", OsdScreen::warningText(d, osdLayoutFrom(q)));
}

// ALT HOLD как в BF 2025: стик отпущен на скорости — сначала остановиться,
// высота запоминается там, где встал; газ — в пределах autopilot_throttle_*.
void test_altitude_controller_brakes_then_holds_and_limits_throttle()
{
    AltitudeController c;
    AltitudeController::Settings s;
    c.configure(s, 0.3f);
    c.reset(0.0f, 0.3f);
    c.update(0.0f, 0.0f, 0.0f, true, 1.0f, 0.001f);
    // набор по стику 4 м/с, на 10 м стик отпущен: цель ещё едет за коптером
    c.update(10.0f, 4.0f, 4.0f, true, 1.0f, 0.001f);
    c.update(10.5f, 3.5f, 0.0f, true, 1.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.5f, c.getTarget());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, c.climbTarget());   // просит остановиться, а не вернуться
    c.update(11.4f, 1.0f, 0.0f, true, 1.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 11.4f, c.getTarget());
    // остановился — высота запомнена; дальше держит её
    c.update(11.6f, 0.2f, 0.0f, true, 1.0f, 0.001f);
    c.update(11.3f, 0.0f, 0.0f, true, 1.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 11.6f, c.getTarget());
    TEST_ASSERT_TRUE(c.climbTarget() > 0.1f);

    // предел газа сверху: 0.7 (autopilot_throttle_max 1700), но не ниже 1.4 газа висения
    AltitudeController heavy;
    heavy.configure(s, 0.6f);
    heavy.reset(0.0f, 0.6f);
    heavy.setTarget(0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.84f, heavy.update(-20.0f, -3.0f, 0.0f, true, 1.0f, 0.001f));
    AltitudeController light;
    light.configure(s, 0.2f);
    light.reset(0.0f, 0.2f);
    light.setTarget(0.0f);
    TEST_ASSERT_TRUE(light.update(-20.0f, -3.0f, 0.0f, true, 1.0f, 0.001f) <= 0.7f + 1e-4f);
    // снизу: не выше четверти газа висения — на земле тяга падает так, что посадка видна
    const float low = light.update(20.0f, 3.0f, 0.0f, true, 1.0f, 0.001f);
    TEST_ASSERT_TRUE(low >= 0.05f - 1e-4f && low < 0.11f);
}

static copter::GyroSample gyroOf(float gx, float gy, float gz, bool ok = true)
{
    copter::GyroSample s;
    s.gyro[0] = gx;
    s.gyro[1] = gy;
    s.gyro[2] = gz;
    s.accel[2] = 1.0f;
    s.ok = ok;
    return s;
}

// P42: два гироскопа — FIRST/SECOND/BOTH, запасной при отказе, второго нет — настройка ни при чём
void test_gyro_select_modes_and_fallback()
{
    using namespace copter;
    const GyroSample a = gyroOf(10, 20, 30), b = gyroOf(12, 22, 32);
    GyroPick p = pickGyro(GyroToUse::FIRST, a, true, &b, true, GyroAgree::YES);
    TEST_ASSERT_TRUE(p.ok);
    TEST_ASSERT_EQUAL_UINT8(1, p.used);
    TEST_ASSERT_EQUAL_FLOAT(10, p.gyro[0]);
    p = pickGyro(GyroToUse::SECOND, a, true, &b, true, GyroAgree::YES);
    TEST_ASSERT_EQUAL_UINT8(2, p.used);
    TEST_ASSERT_EQUAL_FLOAT(22, p.gyro[1]);
    p = pickGyro(GyroToUse::BOTH, a, true, &b, true, GyroAgree::YES);
    TEST_ASSERT_EQUAL_UINT8(3, p.used);
    TEST_ASSERT_EQUAL_FLOAT(31, p.gyro[2]);
    TEST_ASSERT_EQUAL_FLOAT(1, p.accel[2]);
    TEST_ASSERT_FALSE(p.fallback);
    // первый умер — второй, с отметкой «запасной»
    p = pickGyro(GyroToUse::FIRST, a, false, &b, true, GyroAgree::YES);
    TEST_ASSERT_TRUE(p.ok && p.fallback);
    TEST_ASSERT_EQUAL_UINT8(2, p.used);
    p = pickGyro(GyroToUse::BOTH, a, true, &b, false, GyroAgree::YES);
    TEST_ASSERT_TRUE(p.ok && p.fallback);
    TEST_ASSERT_EQUAL_UINT8(1, p.used);
    // оба мёртвы — ok = false (запрет ARM)
    p = pickGyro(GyroToUse::BOTH, a, false, &b, false, GyroAgree::YES);
    TEST_ASSERT_FALSE(p.ok);
    TEST_ASSERT_EQUAL_UINT8(0, p.used);
    // второго нет на плате: SECOND и BOTH — это первый, без «запасного»
    p = pickGyro(GyroToUse::SECOND, a, true, nullptr, false, GyroAgree::UNKNOWN);
    TEST_ASSERT_TRUE(p.ok);
    TEST_ASSERT_FALSE(p.fallback);
    TEST_ASSERT_EQUAL_UINT8(1, p.used);
}

// Второй не проверен вращением — пока первый жив, его не берут; «повёрнутый» — никогда
void test_gyro_select_agreement_gates_second()
{
    using namespace copter;
    const GyroSample a = gyroOf(10, 20, 30), b = gyroOf(12, 22, 32);
    GyroPick p = pickGyro(GyroToUse::BOTH, a, true, &b, true, GyroAgree::UNKNOWN);
    TEST_ASSERT_EQUAL_UINT8(1, p.used);
    TEST_ASSERT_FALSE(p.fallback);   // не отказ — просто ждём движения
    p = pickGyro(GyroToUse::SECOND, a, true, &b, true, GyroAgree::NO);
    TEST_ASSERT_EQUAL_UINT8(1, p.used);
    // первый мёртв с включения: непроверенный второй — единственный гироскоп
    p = pickGyro(GyroToUse::FIRST, a, false, &b, true, GyroAgree::UNKNOWN);
    TEST_ASSERT_TRUE(p.ok);
    TEST_ASSERT_EQUAL_UINT8(2, p.used);
    // «повёрнутый» второй при мёртвом первом — не летим
    p = pickGyro(GyroToUse::FIRST, a, false, &b, true, GyroAgree::NO);
    TEST_ASSERT_FALSE(p.ok);

    // проверка осей: медленно — не решает; одинаково — YES; второй повёрнут на 90° — NO
    GyroAgreement same, rotated;
    const float slow[3] = { 5, 0, 0 };
    for (int i = 0; i < 1000; ++i) TEST_ASSERT_EQUAL(GyroAgree::UNKNOWN, same.update(slow, slow));
    const float roll[3] = { 200, 3, -2 }, roll2[3] = { 196, 5, 0 }, asPitch[3] = { 3, 200, -2 };
    for (int i = 0; i < GyroAgreement::DECIDE_SAMPLES - 1; ++i) same.update(roll, roll2);
    TEST_ASSERT_EQUAL(GyroAgree::UNKNOWN, same.state());
    TEST_ASSERT_EQUAL(GyroAgree::YES, same.update(roll, roll2));
    for (int i = 0; i < 2 * GyroAgreement::DECIDE_SAMPLES; ++i) same.update(roll, asPitch);
    TEST_ASSERT_EQUAL(GyroAgree::YES, same.state());   // решение — до перезагрузки
    for (int i = 0; i < GyroAgreement::DECIDE_SAMPLES; ++i) rotated.update(roll, asPitch);
    TEST_ASSERT_EQUAL(GyroAgree::NO, rotated.state());
}

// Застывшие показания — гироскоп мёртв; ожил — снова жив
void test_gyro_stuck_detector()
{
    using namespace copter;
    GyroStuckDetector d;
    const GyroSample dead = gyroOf(-0.06f, -0.06f, -0.06f);
    for (int i = 0; i < GyroStuckDetector::STUCK_SAMPLES; ++i) TEST_ASSERT_TRUE(d.update(dead));
    TEST_ASSERT_FALSE(d.update(dead));
    TEST_ASSERT_TRUE(d.update(gyroOf(0.1f, -0.2f, 0.05f)));
    TEST_ASSERT_FALSE(d.update(gyroOf(1, 2, 3, false)));   // не ответил при включении
    // настройка: имя BF, умолчание FIRST
    TEST_ASSERT_EQUAL(PARAM_GYRO_TO_USE, findParam("gyro_to_use"));
    CopterParams params;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, params.value(PARAM_GYRO_TO_USE));
}

// ---------- подмена GPS (copter/GpsIntegrity.h, P43 а) ----------
namespace
{
    // Коптер летит по заданному ускорению (север/восток), такт 500 Гц, фикс 10 Гц
    // с шумом; подмена — сдвиг точки и скорость увода поверх правды.
    struct SpoofRun
    {
        GpsIntegrity gi;
        double n = 0.0, e = 0.0, vn = 0.0, ve = 0.0, alt = 30.0;
        double fakeN = 0.0, fakeE = 0.0, fakeVn = 0.0, fakeVe = 0.0, fakeAlt = 0.0;
        double t = 0.0;
        long step = 0;
        bool accelOk = true, armed = true, gpsOn = true, baroOk = true;
        uint8_t receiver = 1;
        bool windOk = false;
        double windN = 3.0, windE = -2.0;
        uint32_t seed = 12345;
        double noise(double s)
        {
            seed = seed * 1103515245u + 12345u;
            return s * (static_cast<double>((seed >> 8) & 0xFFFF) / 32768.0 - 1.0);
        }
        // aN, aE — истинное ускорение; fakeA* — ускорение увода (только в GPS)
        void run(double seconds, double aN, double aE, double fakeAn = 0.0, double fakeAe = 0.0)
        {
            const double dt = 0.002;
            for (double s = 0.0; s < seconds - 1e-9; s += dt)
            {
                vn += aN * dt;
                ve += aE * dt;
                n += vn * dt;
                e += ve * dt;
                fakeVn += fakeAn * dt;
                fakeVe += fakeAe * dt;
                fakeN += fakeVn * dt;
                fakeE += fakeVe * dt;
                t += dt;
                GpsIntegrityInput in;
                in.accelOk = accelOk;
                // в осях «от включения»: нос при включении смотрел на 70° — сверке курс не нужен
                const double c = 0.342, sn = 0.940;
                const double ax = aN * c + aE * sn, ay = -aN * sn + aE * c;
                in.accelX = static_cast<float>(ax + noise(0.3));   // вибрация после ФНЧ
                in.accelY = static_cast<float>(ay + noise(0.3));
                in.baroOk = baroOk;
                in.baroAltM = static_cast<float>(alt + 150.0 + noise(0.3));
                in.receiverSpoof = receiver;
                in.windOk = windOk;
                in.windN = static_cast<float>(windN);
                in.windE = static_cast<float>(windE);
                in.armed = armed;
                if (gpsOn && ++step % 50 == 0)
                {
                    in.fresh = true;
                    in.fix = true;
                    const double gn = n + fakeN + noise(0.5), ge = e + fakeE + noise(0.5);
                    in.latitude = 55.75 + gn / 111194.93;
                    in.longitude = 37.62 + ge / (111194.93 * 0.5628);
                    in.velN = static_cast<float>(vn + fakeVn + noise(0.15));
                    in.velE = static_cast<float>(ve + fakeVe + noise(0.15));
                    in.altitudeM = static_cast<float>(alt + 180.0 + fakeAlt + noise(2.0));
                }
                gi.update(in, static_cast<float>(dt));
            }
        }
        // энергичный честный полёт: разгоны, торможения, вираж
        void honestFlight()
        {
            run(2.0, 0.0, 0.0);
            run(3.0, 5.0, 0.0);
            run(2.0, 0.0, 0.0);
            run(2.0, -4.0, 6.0);
            run(1.0, 0.0, 0.0);
            run(3.0, -3.0, -4.0);
            run(2.0, 8.0, 0.0);
            run(2.0, -2.0, 0.0);
        }
    };
}

// Честный GPS — ни при энергичном полёте, ни без курса подмены нет; доверие высокое.
void test_gps_integrity_honest_flight()
{
    SpoofRun r;
    r.honestFlight();
    TEST_ASSERT_FALSE(r.gi.spoofed());
    TEST_ASSERT_TRUE(r.gi.trust() > 20);
    SpoofRun blind;
    blind.accelOk = false;   // ориентации нет: сверка только скачков по A_MAX
    blind.honestFlight();
    TEST_ASSERT_FALSE(blind.gi.spoofed());
    // ветру верят, и он ровный — тоже чисто
    SpoofRun wind;
    wind.windOk = true;
    wind.honestFlight();
    wind.honestFlight();
    TEST_ASSERT_FALSE(wind.gi.spoofed());
    TEST_ASSERT_EQUAL(0, wind.gi.detections());
}

// Скачок на километр — JUMP сразу; в воздухе не снимается, на земле — через CLEAR_S чистого.
void test_gps_integrity_jump_latches_until_landed()
{
    SpoofRun r;
    r.run(5.0, 0.0, 0.0);
    r.fakeN = 1000.0;
    r.run(0.2, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.gi.spoofed());
    TEST_ASSERT_EQUAL(GpsSpoof::JUMP, r.gi.reason());
    TEST_ASSERT_EQUAL(0, r.gi.trust());
    TEST_ASSERT_EQUAL_STRING("JUMP", gpsSpoofName(r.gi.reason()));
    r.fakeN = 0.0;   // подменщик «отпустил» — в воздухе GPS не возвращается
    r.run(30.0, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.gi.spoofed());
    r.armed = false;
    r.run(GpsIntegrity::CLEAR_S - 1.0f, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.gi.spoofed());
    r.run(2.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(r.gi.spoofed());
    TEST_ASSERT_EQUAL(1, r.gi.detections());
    // без курса скачок на 1 км тоже виден
    SpoofRun b;
    b.accelOk = false;
    b.run(5.0, 0.0, 0.0);
    b.fakeE = -1000.0;
    b.run(0.2, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::JUMP, b.gi.reason());
}

// Глушение, потом подмена: фикс пропал на 5 с и вернулся в 300 м — JUMP;
// вернулся на месте — чисто.
void test_gps_integrity_jam_then_spoof()
{
    SpoofRun r;
    r.run(5.0, 0.0, 0.0);
    r.gpsOn = false;
    r.run(5.0, 0.0, 0.0);
    r.gpsOn = true;
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(r.gi.spoofed());
    r.gpsOn = false;
    r.run(5.0, 0.0, 0.0);
    r.fakeE = 300.0;
    r.gpsOn = true;
    r.run(0.5, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::JUMP, r.gi.reason());
}

// Увод: GPS разгоняется на 2 м/с², акселерометр — нет — VELOCITY;
// и наоборот: удержание тянет коптер (акселерометр чувствует), GPS стоит.
void test_gps_integrity_velocity_drift()
{
    SpoofRun r;
    r.run(5.0, 0.0, 0.0);
    r.run(2.0, 0.0, 0.0, 0.0, 2.0);   // 4 м/с на восток за 2 с только в GPS
    r.run(1.0, 0.0, 0.0);
    TEST_ASSERT_TRUE(r.gi.spoofed());
    TEST_ASSERT_EQUAL(GpsSpoof::VELOCITY, r.gi.reason());
    SpoofRun h;
    h.run(5.0, 0.0, 0.0);
    h.run(2.0, -2.0, 0.0, 2.0, 0.0);   // коптер разгоняется на юг, а GPS этого не видит
    h.run(1.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::VELOCITY, h.gi.reason());
    // выключено: считает, но не защёлкивает
    SpoofRun off;
    off.gi.configure(false);
    off.run(5.0, 0.0, 0.0);
    off.run(2.0, 0.0, 0.0, 0.0, 2.0);
    TEST_ASSERT_FALSE(off.gi.spoofed());
    TEST_ASSERT_TRUE(off.gi.trust() < 50);
}

// Медленный увод тоньше акселерометра виден по ветру; высота против барометра; флаг приёмника.
void test_gps_integrity_wind_altitude_receiver()
{
    SpoofRun w;
    w.windOk = true;
    w.run(15.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(w.gi.spoofed());
    w.windN += 7.0;   // скорость GPS подменили на 7 м/с — фильтр видит это как ветер
    w.run(GpsIntegrity::WIND_HOLD_S - 1.0f, 0.0, 0.0);
    TEST_ASSERT_FALSE(w.gi.spoofed());
    w.run(2.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::WIND, w.gi.reason());
    // ветер только начал учиться — не сверяем (разгон оценки с нуля)
    SpoofRun warm;
    warm.windOk = true;
    warm.run(1.0, 0.0, 0.0);
    warm.windN += 7.0;
    warm.run(8.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(warm.gi.spoofed());

    SpoofRun a;
    a.run(10.0, 0.0, 0.0);
    a.alt += 20.0;   // честный подъём — барометр и GPS вместе
    a.run(5.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(a.gi.spoofed());
    a.fakeAlt = 60.0;
    a.run(1.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(a.gi.spoofed());
    a.run(2.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::ALTITUDE, a.gi.reason());

    SpoofRun rx;
    rx.run(5.0, 0.0, 0.0);
    rx.receiver = 2;
    rx.run(2.0, 0.0, 0.0);
    TEST_ASSERT_FALSE(rx.gi.spoofed());
    rx.run(2.0, 0.0, 0.0);
    TEST_ASSERT_EQUAL(GpsSpoof::RECEIVER, rx.gi.reason());
}

// Настройка и OSD: gps_spoof_detect (ON), osd_warn_gps_spoof, GPS SPOOF — даже без ARM.
void test_gps_integrity_params_and_osd()
{
    CopterParams params;
    TEST_ASSERT_EQUAL(PARAM_GPS_SPOOF_DETECT, findParam("gps_spoof_detect"));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, params.value(PARAM_GPS_SPOOF_DETECT));
    CopterSettings s;
    s.gpsSpoofDetect = false;
    params.applyTo(s);
    TEST_ASSERT_TRUE(s.gpsSpoofDetect);
    TEST_ASSERT_EQUAL(PARAM_OSD_WARN_GPS_SPOOF, findParam("osd_warn_gps_spoof"));
    OsdData d;
    d.gpsSpoof = true;
    TEST_ASSERT_EQUAL_STRING("GPS SPOOF", OsdScreen::warningText(d));
    d.armed = true;
    d.posHold = "POSHOLD NO GPS";
    TEST_ASSERT_EQUAL_STRING("GPS SPOOF", OsdScreen::warningText(d));
}

// Домой вслепую (copter/DeadReckonHome.h): коптер летит на север 5 м/с по
// модели, ветер 1 м/с на восток; GPS честный — путь сходится. Потом ложная
// точка уезжает на восток ещё 6 м/с — путь разошёлся (за 7 с отношение
// больше 1); старт «медленный увод» берёт точку и ветер за 10 с до
// обнаружения и оказывается там, где коптер на самом деле. Дальше: нос на
// дом, наклон вперёд под скорость, время вышло — посадка.
void test_dead_reckon_home_unit()
{
    DeadReckonHome dr;
    GpsRescueSettings rs;
    DeadReckonSettings ds;
    ds.maxS = 30.0f;
    dr.configure(ds, rs);
    dr.resetFlight();
    TEST_ASSERT_FALSE(dr.available());
    DeadReckonInput in;
    in.modelOk = true;
    in.headingOk = true;
    in.headingOffsetDeg = 0.0f;
    in.airX = 5.0f;   // нос и рысканье — на север
    in.windE = 1.0f;
    in.windSigma = 0.2f;
    in.dragCoef = 0.3f;
    in.dragSigma = 0.1f;
    const float dt = 0.01f;
    double n = 100.0, e = 0.0;   // где коптер на самом деле
    double fakeE = 0.0, fakeV = 0.0;
    float worstHonest = 0.0f;
    int disagreeAt = -1;
    for (int i = 0; i < 4000; ++i)   // 40 с
    {
        n += 5.0 * dt;
        e += 1.0 * dt;
        if (i >= 2500)
        {
            fakeV = fmin(6.0, fakeV + 3.0 * dt);
            fakeE += fakeV * dt;
        }
        in.gpsGood = i % 10 == 0 && disagreeAt < 0;   // подмену увидели — GPS выключен (как в контроллере)
        in.gpsN = static_cast<float>(n);
        in.gpsE = static_cast<float>(e + fakeE);
        dr.track(in, dt);
        if (i < 2500 && dr.pathRatio() > worstHonest) worstHonest = dr.pathRatio();
        if (disagreeAt < 0 && i > 2500 && dr.pathRatio() > 1.0f) disagreeAt = i;
    }
    TEST_ASSERT_TRUE(dr.available());
    TEST_ASSERT_TRUE(worstHonest > 0.0f && worstHonest < 0.5f);
    TEST_ASSERT_TRUE(disagreeAt > 2500 && disagreeAt < 3200);   // за 7 с
    dr.start(true, 30.0f);
    TEST_ASSERT_TRUE(dr.active());
    TEST_ASSERT_EQUAL(static_cast<int>(DeadReckonPhase::CLIMB), static_cast<int>(dr.phase()));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, static_cast<float>(n), dr.northM());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, static_cast<float>(e), dr.eastM());   // а не e + fakeE
    TEST_ASSERT_TRUE(dr.errorM() > 3.0f && dr.errorM() < 20.0f);
    // на подъёме: нос разворачивается к дому (он на юге — поворот), набор высоты
    RescueCommand c = dr.update(10.0f, 0.0f, dt);
    TEST_ASSERT_TRUE(fabsf(c.yawRateDps) > 30.0f);
    TEST_ASSERT_EQUAL_FLOAT(rs.ascendRate, c.climbRate);
    c = dr.update(30.0f, 0.0f, dt);
    TEST_ASSERT_EQUAL(static_cast<int>(DeadReckonPhase::FLY_HOME), static_cast<int>(dr.phase()));
    // нос на юг (рысканье 180): тангаж вперёд под скорость
    in.airX = 0.0f;
    dr.track(in, dt);
    c = dr.update(30.0f, 180.0f, dt);
    TEST_ASSERT_TRUE(c.pitchDeg < -10.0f && c.pitchDeg > -45.0f);
    // ветер на восток сносит: нужно воздухом на запад — нос на юг, запад справа: крен вправо
    TEST_ASSERT_TRUE(c.rollDeg > 1.0f);
    // время вышло — посадка
    for (int i = 0; i < 3100; ++i) dr.track(in, dt);
    c = dr.update(30.0f, 180.0f, dt);
    TEST_ASSERT_TRUE(dr.landing());
    TEST_ASSERT_EQUAL_FLOAT(-rs.descendRate, c.climbRate);
    dr.resetFlight();
    TEST_ASSERT_FALSE(dr.available());
}

// Полёт вслепую: настройка, OSD, причина прерывания GPS Rescue.
void test_dead_reckon_params_and_osd()
{
    CopterParams params;
    TEST_ASSERT_EQUAL(PARAM_DEADRECK_MAX_S, findParam("deadreck_max_s"));
    TEST_ASSERT_EQUAL_FLOAT(120.0f, params.value(PARAM_DEADRECK_MAX_S));
    params.setValue(PARAM_DEADRECK_MAX_S, 0, 0.0f);
    CopterSettings s;
    params.applyTo(s);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, s.deadReck.maxS);
    OsdData d;
    d.rescue = true;
    d.rescueBlind = true;
    TEST_ASSERT_EQUAL_STRING("BLIND RTH", OsdScreen::warningText(d));
    TEST_ASSERT_EQUAL_STRING("GPS_SPOOF", rescueFailName(RescueFail::GPS_SPOOF));
    TEST_ASSERT_TRUE(gpsFailure(RescueFail::GPS_SPOOF) && gpsFailure(RescueFail::GPS_LOST));
    TEST_ASSERT_FALSE(gpsFailure(RescueFail::NO_PROGRESS));
}

// 066/068/070: acc_calibration строкой как в BF ("x,y,z,флаг", 1/2048 g), прочие — числами.
void test_imu_align_params_text_and_settings()
{
    CopterParams& p = five5Params();
    char err[128], out[32];
    p.format(PARAM_ACC_CALIBRATION, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("0,0,0,0", out);
    TEST_ASSERT_TRUE(p.parse(PARAM_ACC_CALIBRATION, 0, "41,-20,61,1", err, sizeof(err)));
    p.format(PARAM_ACC_CALIBRATION, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_STRING("41,-20,61,1", out);
    TEST_ASSERT_FALSE(p.parse(PARAM_ACC_CALIBRATION, 0, "1000,0,0,1", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ACC_CALIBRATION, 0, "1,2,3", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ACC_CALIBRATION, 0, "1,2,3,2", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_ALIGN_BOARD_YAW, 0, "90", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_GYRO_OFFSET_YAW, 0, "-150", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_IMU_DCM_KI, 0, "300", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.parse(PARAM_ALIGN_BOARD_PITCH, 0, "400", err, sizeof(err)));
    CopterSettings s;
    p.applyTo(s);
    TEST_ASSERT_EQUAL_INT16(90, s.imuAlign.alignYawDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 41.0f / 2048.0f, s.imuAlign.accZeroG[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -20.0f / 2048.0f, s.imuAlign.accZeroG[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.5f, s.imuAlign.gyroOffsetYawDps);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, s.dcmKp);   // умолчание 5000 — прежние 2 с
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.03f, s.dcmKi);
    // нули — то же, что умолчание (пустая строка)
    TEST_ASSERT_TRUE(p.parse(PARAM_ACC_CALIBRATION, 0, "0,0,0,0", err, sizeof(err)));
    TEST_ASSERT_FALSE(p.isSet(PARAM_ACC_CALIBRATION, 0));
    TEST_ASSERT_EQUAL_FLOAT(125.0f, p.value(PARAM_GYRO_CALIB_DURATION));
    TEST_ASSERT_EQUAL_FLOAT(48.0f, p.value(PARAM_GYRO_CALIB_NOISE_LIMIT));
    p.resetAll();
}

// align_board_*: плата повёрнута на раме — гироскоп и акселерометр в осях рамы.
void test_imu_align_rotates_board_to_frame()
{
    ImuAlign a;
    ImuAlignSettings s;
    float g[3], acc[3];
    // без поворота и нулей — как есть
    a.configure(s);
    TEST_ASSERT_FALSE(a.rotates());
    const float g0[3] = { 1, 2, 3 }, a0[3] = { 0.1f, 0.2f, 0.9f };
    a.apply(g0, a0, g, acc);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, g[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.2f, acc[1]);
    // стрелка платы вправо (по часовой, 90): крен рамы вправо плата видит по своей −Y
    s.alignYawDeg = 90;
    a.configure(s);
    const float rollRight[3] = { 0, -10, 0 };
    const float flat[3] = { 0, 0, 1 };
    a.apply(rollRight, flat, g, acc);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, g[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, acc[2]);
    // «верх» по оси X платы — это правый борт рамы
    const float boardNoseRight[3] = { 0.5f, 0, 0.866f };   // ось X платы смотрит вправо от рамы
    a.apply(g0, boardNoseRight, g, acc);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, acc[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.5f, acc[1]);   // Y рамы — влево: «верх» сместился вправо
    // плата под камеру: передний край вверх на 10°, рама ровно — после поворота ровно
    ImuAlignSettings t;
    t.alignPitchDeg = 10;
    a.configure(t);
    float up[3];
    a.levelUpInBoard(up);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, sinf(10.0f * 3.14159265f / 180.0f), up[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, cosf(10.0f * 3.14159265f / 180.0f), up[2]);
    a.apply(g0, up, g, acc);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, acc[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, acc[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, acc[2]);
    // 360 — то же, что 0
    ImuAlignSettings full;
    full.alignYawDeg = 360;
    a.configure(full);
    TEST_ASSERT_FALSE(a.rotates());
    // нуль акселерометра вычитается в осях платы, gyro_offset_yaw добавляется к рысканью
    ImuAlignSettings z;
    z.accZeroG[0] = 0.05f;
    z.gyroOffsetYawDps = 1.5f;
    a.configure(z);
    const float still[3] = { 0, 0, 0 }, biased[3] = { 0.05f, 0, 1 };
    a.apply(still, biased, g, acc);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, acc[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, g[2]);
}

// Калибровка нуля акселерометра: ровно и неподвижно 0.5 с — нуль = среднее − «верх».
void test_acc_zero_calibrator()
{
    ImuAlign align;
    align.configure(ImuAlignSettings());
    AccZeroCalibrator c;
    TEST_ASSERT_FALSE(c.running());
    c.start();
    const float acc[3] = { 0.02f, -0.01f, 1.03f }, still[3] = { 0.3f, -0.2f, 0.1f };
    AccZeroCalibrator::State st = AccZeroCalibrator::State::RUNNING;
    int ticks = 0;
    while (st == AccZeroCalibrator::State::RUNNING && ticks < 2000)
    {
        st = c.feed(acc, still, 0.001f, align);
        ++ticks;
    }
    TEST_ASSERT_EQUAL(static_cast<int>(AccZeroCalibrator::State::DONE), static_cast<int>(st));
    TEST_ASSERT_INT_WITHIN(2, 500, ticks);
    TEST_ASSERT_EQUAL_INT16(41, c.result()[0]);
    TEST_ASSERT_EQUAL_INT16(-20, c.result()[1]);
    TEST_ASSERT_EQUAL_INT16(61, c.result()[2]);
    char text[24];
    formatAccCalibration(c.result(), true, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("41,-20,61,1", text);
    int16_t back[3];
    bool done = false;
    TEST_ASSERT_TRUE(parseAccCalibration(text, back, done));
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_INT16(-20, back[1]);
    // повернули — не удалась
    c.start();
    const float spin[3] = { 0, 0, 30 };
    c.feed(acc, still, 0.001f, align);
    TEST_ASSERT_EQUAL(static_cast<int>(AccZeroCalibrator::State::FAILED), static_cast<int>(c.feed(acc, spin, 0.001f, align)));
    // стоит с наклоном 30° — не удалась
    c.start();
    const float tilted[3] = { 0.5f, 0, 0.866f };
    for (int i = 0; i < 600 && c.running(); ++i) c.feed(tilted, still, 0.001f, align);
    TEST_ASSERT_EQUAL(static_cast<int>(AccZeroCalibrator::State::FAILED), static_cast<int>(c.getState()));
    // плата под камеру на 10° и align_board_pitch = 10: «ровно» — для рамы, нуль ≈ 0
    ImuAlignSettings t;
    t.alignPitchDeg = 10;
    align.configure(t);
    float up[3];
    align.levelUpInBoard(up);
    c.start();
    for (int i = 0; i < 600 && c.running(); ++i) c.feed(up, still, 0.001f, align);
    TEST_ASSERT_EQUAL(static_cast<int>(AccZeroCalibrator::State::DONE), static_cast<int>(c.getState()));
    TEST_ASSERT_INT_WITHIN(1, 0, c.result()[0]);
    TEST_ASSERT_INT_WITHIN(1, 0, c.result()[2]);
}

// Контроллер берёт поворот платы и нуль: плата наклонена на 5° по тангажу и
// нуль это снимает — горизонт ровный; gyro_offset_yaw — рысканье не уплывает.
void test_controller_applies_board_alignment()
{
    const float tilt = 5.0f * 3.14159265f / 180.0f;
    Bench raw;
    raw.sens.accel[0] = sinf(tilt);
    raw.sens.accel[2] = cosf(tilt);
    raw.run(2.0f);
    TEST_ASSERT_TRUE(fabsf(raw.ctl.getStatus().pitch) > 4.0f);
    CopterSettings s;
    s.imuAlign.accZeroG[0] = sinf(tilt);
    s.imuAlign.accZeroG[2] = cosf(tilt) - 1.0f;
    Bench zeroed(s);
    zeroed.sens.accel[0] = sinf(tilt);
    zeroed.sens.accel[2] = cosf(tilt);
    zeroed.run(2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, zeroed.ctl.getStatus().pitch);
    // тот же наклон как align_board_pitch: плата наклонена — рама ровно
    CopterSettings a;
    a.imuAlign.alignPitchDeg = 5;
    Bench aligned(a);
    aligned.sens.accel[0] = sinf(tilt);
    aligned.sens.accel[2] = cosf(tilt);
    aligned.run(2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, aligned.ctl.getStatus().pitch);
    // гироскоп уходит по рысканью на −1.5 °/с, gyro_offset_yaw = +1.5 — курс стоит (Махони, без MEKF)
    CopterSettings y;
    y.attitudeEkf = false;
    y.imuAlign.gyroOffsetYawDps = 1.5f;
    Bench yaw(y);
    yaw.sens.gyro[2] = -1.5f;
    yaw.run(0.5f);
    const float y0 = yaw.ctl.getStatus().yaw;
    yaw.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, y0, yaw.ctl.getStatus().yaw);
}

// imu_dcm_kp / imu_dcm_ki: Махони с интегралом сам выбирает смещение гироскопа.
void test_mahony_integral_removes_gyro_bias()
{
    float level[3] = { 0, 0, 1 }, biased[3] = { 2.0f, 0, 0 };   // крен уходит на 2 °/с
    AttitudeQuat p;
    p.configure(2.0f, 0.2f);
    p.update(biased, level, 0.001f);
    p.setGrounded(false);
    for (int i = 0; i < 30000; ++i) p.update(biased, level, 0.001f);
    const float onlyP = fabsf(p.rollDeg());   // установившаяся ошибка ≈ 2 / 0.5 рад = 4°
    TEST_ASSERT_TRUE(onlyP > 3.0f);
    AttitudeQuat pi;
    pi.configure(2.0f, 0.2f);
    pi.setMahonyGains(0.5f, 5.0f, 0.1f);
    pi.update(biased, level, 0.001f);
    pi.setGrounded(false);
    for (int i = 0; i < 30000; ++i) pi.update(biased, level, 0.001f);
    TEST_ASSERT_TRUE(fabsf(pi.rollDeg()) < 0.3f);
    // сильнее kp — меньше ошибка без интеграла
    AttitudeQuat strong;
    strong.configure(2.0f, 0.2f);
    strong.setMahonyGains(2.0f, 20.0f, 0.0f);
    strong.update(biased, level, 0.001f);
    strong.setGrounded(false);
    for (int i = 0; i < 30000; ++i) strong.update(biased, level, 0.001f);
    TEST_ASSERT_TRUE(fabsf(strong.rollDeg()) < onlyP * 0.35f);
    // MEKF их не берёт: kp = 0 не отключает ему акселерометр
    AttitudeQuat ekf;
    ekf.configure(2.0f, 0.2f);
    ekf.setEkf(true);
    ekf.setMahonyGains(0.0f, 0.0f, 0.0f);
    float tilted[3];
    accelFor(20.0f, 0.0f, tilted);
    ekf.update(level, level, 0.001f);
    const float zero[3] = { 0, 0, 0 };
    ekf.setGrounded(true);
    for (int i = 0; i < 3000; ++i) ekf.update(zero, tilted, 0.001f);
    TEST_ASSERT_TRUE(ekf.rollDeg() > 10.0f);
}

// MSP 38/43 (поворот платы для конфигуратора BF) и 205 (калибровка акселерометра).
// P55: NO_ACC_CAL снимают три позы или (поворот чипа из файла платы + нуль на ровном).
void test_mount_calibration_missing_rule()
{
    TEST_ASSERT_FALSE(mountCalibrationMissing(false, false, false, false));   // плата не требует
    TEST_ASSERT_TRUE(mountCalibrationMissing(true, false, false, false));
    TEST_ASSERT_FALSE(mountCalibrationMissing(true, true, false, false));      // три позы 'o'
    TEST_ASSERT_TRUE(mountCalibrationMissing(true, false, false, true));       // нуль без файла платы — мало
    TEST_ASSERT_TRUE(mountCalibrationMissing(true, false, true, false));       // файл платы без нуля — мало
    TEST_ASSERT_FALSE(mountCalibrationMissing(true, false, true, true));       // как у BF
}

void test_msp_board_alignment_and_acc_calibration()
{
    MspBench m;
    std::vector<uint8_t> p;
    TEST_ASSERT_TRUE(m.ask(43, { 0x00, 0x00, 0xF6, 0xFF, 0x5A, 0x00 }, p));   // 0, −10, 90
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, m.params.value(PARAM_ALIGN_BOARD_PITCH));
    TEST_ASSERT_EQUAL_FLOAT(90.0f, m.params.value(PARAM_ALIGN_BOARD_YAW));
    std::vector<uint8_t> r = m.get(38);
    TEST_ASSERT_EQUAL(6, static_cast<int>(r.size()));
    TEST_ASSERT_EQUAL_INT16(-10, static_cast<int16_t>(le16(r, 2)));
    TEST_ASSERT_EQUAL_INT16(90, static_cast<int16_t>(le16(r, 4)));
    TEST_ASSERT_FALSE(m.msp.takeAccCalibration());
    m.get(205);
    TEST_ASSERT_TRUE(m.msp.takeAccCalibration());
    TEST_ASSERT_FALSE(m.msp.takeAccCalibration());
    m.params.resetAll();
}

// P64: конфигуратор BF (App 2025.12, Configurator 10.10) подключается — та же
// цепочка запросов, что у них в serial_backend.js, и вкладка «Настройка»: на
// каждый — ответ, нужные для подключения — без «!» и не короче, чем он читает.
namespace
{
    // Запрос v1 или v2 (команда > 254), ответ разобран: '>' / '!' в dir.
    bool bfExchange(MspBench& m, uint16_t cmd, const std::vector<uint8_t>& data, std::vector<uint8_t>& payload, char& dir)
    {
        const std::vector<uint8_t> req = cmd <= 254 ? mspRequest(static_cast<uint8_t>(cmd), data) : mspV2Request(cmd, data);
        bool done = false;
        for (uint8_t b : req) done = m.parser.feed(b);
        if (!done) return false;
        uint8_t out[600];
        const size_t n = m.msp.handle(m.parser, out, sizeof(out), m.nowMs);
        if (n < 6 || out[0] != '$') return false;
        dir = static_cast<char>(out[2]);
        if (out[1] == 'M')
        {
            const bool jumbo = out[3] == 255;
            const size_t len = jumbo ? static_cast<size_t>(out[5] | out[6] << 8) : out[3];
            const size_t at = jumbo ? 7 : 5;
            if (out[4] != cmd || at + len + 1 != n) return false;
            payload.assign(out + at, out + at + len);
            return true;
        }
        const uint16_t code = static_cast<uint16_t>(out[4] | out[5] << 8);
        const size_t len = static_cast<size_t>(out[6] | out[7] << 8);
        if (code != cmd || 8 + len + 1 != n) return false;
        uint8_t crc = 0;
        for (size_t i = 3; i < 8 + len; ++i) crc = msp::crc8DvbS2(crc, out[i]);
        if (crc != out[8 + len]) return false;
        payload.assign(out + 8, out + 8 + len);
        return true;
    }
}

void test_msp_bf_configurator_connects()
{
    MspBench m;
    MspBoard b;
    b.boardName = "speedybee-f405v4-quad";
    b.target = "OPENPLANE_F405";
    b.mcuType = 1;
    b.sensors = 0x23;
    b.gyroAlign = "CW90_DEG";
    m.msp.setBoard(b);
    m.params.setText(PARAM_CRAFT_NAME, 0, "SEVEN");

    struct Step
    {
        uint16_t cmd;
        std::vector<uint8_t> data;
        size_t minLen;   // столько читает конфигуратор (API 1.46)
        bool mustBeOk;
    };
    const Step steps[] = {
        // подключение
        { 1, {}, 3, true }, { 2, {}, 4, true }, { 3, {}, 3, true }, { 5, {}, 26, true }, { 4, {}, 0, true },
        { 101, {}, 11, true }, { 160, {}, 12, true },
        { 0x3006, { 5 }, 2, true }, { 0x3006, { 2 }, 2, true }, { 0x3006, { 1 }, 2, true },
        { 99, { 1, 0 }, 0, true }, { 246, { 0x10, 0x20, 0x30, 0x40, 0, 0 }, 0, true },
        // после подключения
        { 36, {}, 4, true }, { 32, {}, 13, true }, { 80, {}, 11, true }, { 70, {}, 13, true }, { 79, {}, 11, true },
        // раз в 250 мс
        { 110, {}, 9, true }, { 130, {}, 11, true }, { 116, {}, 1, true }, { 150, {}, 24, true },
        // вкладка «Настройка»
        { 240, {}, 4, true }, { 0x300C, {}, 0, false }, { 42, {}, 2, true }, { 126, {}, 7, true }, { 108, {}, 6, true },
    };
    char msg[64];
    for (const Step& st : steps)
    {
        std::vector<uint8_t> p;
        char dir = 0;
        snprintf(msg, sizeof(msg), "команда %u", static_cast<unsigned>(st.cmd));
        TEST_ASSERT_TRUE_MESSAGE(bfExchange(m, st.cmd, st.data, p, dir), msg);
        if (!st.mustBeOk) continue;
        TEST_ASSERT_EQUAL_CHAR_MESSAGE('>', dir, msg);
        TEST_ASSERT_TRUE_MESSAGE(p.size() >= st.minLen, msg);
        if (st.cmd == 4)
        {
            // BOARD_INFO — поля по порядку, как их читает конфигуратор
            size_t at = 4 + 2 + 1 + 1;
            for (int t = 0; t < 3; ++t) at += 1 + p.at(at);
            at += 32 + 1 + 1 + 2 + 4;
            TEST_ASSERT_TRUE_MESSAGE(p.size() >= at, "BOARD_INFO короче, чем читает конфигуратор");
        }
        if (st.cmd == 0x3006)
        {
            TEST_ASSERT_EQUAL_UINT8(st.data[0], p[0]);
            TEST_ASSERT_EQUAL_UINT32(p.size(), 2u + p[1]);
            if (st.data[0] == 2) TEST_ASSERT_EQUAL_STRING_LEN("SEVEN", reinterpret_cast<const char*>(&p[2]), 5);
            if (st.data[0] == 5) TEST_ASSERT_EQUAL_UINT8(0, p[1]);   // ключа сборки нет — облако BF не спрашивается
        }
        if (st.cmd == 126) TEST_ASSERT_EQUAL_UINT8(2, p[0]);   // CW90_DEG
        if (st.cmd == 70 || st.cmd == 79) TEST_ASSERT_EQUAL_UINT8(0, p[0]);   // флеш и карту по MSP не читаем
    }
    TEST_ASSERT_FALSE(m.msp.hasUnsaved());   // подключение ничего не поменяло

    // имя модели и ящик — запись из вкладок конфигуратора
    std::vector<uint8_t> p;
    char dir = 0;
    TEST_ASSERT_TRUE(bfExchange(m, 0x3007, { 2, 3, 'Q', '7', 'X' }, p, dir));
    TEST_ASSERT_EQUAL_CHAR('>', dir);
    TEST_ASSERT_EQUAL_STRING("Q7X", m.params.text(PARAM_CRAFT_NAME, 0));
    TEST_ASSERT_TRUE(bfExchange(m, 0x3007, { 1, 2, 'D', 'R' }, p, dir));
    TEST_ASSERT_EQUAL_CHAR('!', dir);   // имени пилота у нас нет
    TEST_ASSERT_TRUE(bfExchange(m, 81, { 2, 1, 1, 2, 0, 1 }, p, dir));
    TEST_ASSERT_EQUAL_CHAR('>', dir);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, m.params.value(PARAM_BLACKBOX_DEVICE));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, m.params.value(PARAM_BLACKBOX_SAMPLE_RATE));
    TEST_ASSERT_TRUE(bfExchange(m, 80, {}, p, dir));
    TEST_ASSERT_EQUAL_UINT8(2, p[1]);
    TEST_ASSERT_EQUAL_UINT8(2, p[3]);   // 1/2
    TEST_ASSERT_EQUAL_UINT8(1, p[6]);
    TEST_ASSERT_TRUE(bfExchange(m, 81, { 7 }, p, dir));
    TEST_ASSERT_EQUAL_CHAR('!', dir);
    TEST_ASSERT_TRUE(m.msp.hasUnsaved());

    TEST_ASSERT_EQUAL_UINT8(0, bfAlignCode(nullptr));
    TEST_ASSERT_EQUAL_UINT8(8, bfAlignCode("CW270_DEG_FLIP"));
    TEST_ASSERT_EQUAL_UINT8(9, bfAlignCode("CUSTOM"));
    m.params.resetAll();
}

// 065: gyro_hardware_lpf — задержка чипа в модели контура (запас фазы растёт с полосой).
// 092: телеметрия регуляторов по проводу TLM (KISS/BLHeli_32).
namespace
{
    std::vector<uint8_t> kissFrame(uint8_t tempC, uint16_t centiVolts, uint16_t centiAmps, uint16_t mah, uint16_t erpm100)
    {
        std::vector<uint8_t> f = { tempC,
                                   static_cast<uint8_t>(centiVolts >> 8), static_cast<uint8_t>(centiVolts),
                                   static_cast<uint8_t>(centiAmps >> 8), static_cast<uint8_t>(centiAmps),
                                   static_cast<uint8_t>(mah >> 8), static_cast<uint8_t>(mah),
                                   static_cast<uint8_t>(erpm100 >> 8), static_cast<uint8_t>(erpm100) };
        f.push_back(copter::escsensor::crc8(f.data(), 9));
        return f;
    }
}

void test_esc_sensor_frame_crc_and_resync()
{
    using namespace copter;
    const uint8_t check[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    TEST_ASSERT_EQUAL_HEX8(0xF4, escsensor::crc8(check, 9));   // CRC-8, полином 0x07

    EscSensorParser p;
    const std::vector<uint8_t> f = kissFrame(41, 1652, 1234, 321, 450);
    bool got = false;
    p.feed(0x55);   // мусор перед кадром: CRC не сойдётся, сдвиг на байт
    for (uint8_t b : f) got = p.feed(b);
    TEST_ASSERT_TRUE(got);
    TEST_ASSERT_EQUAL(1u, p.crcErrorCount());
    TEST_ASSERT_EQUAL(41, p.frame().temperatureC);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 16.52f, p.frame().volts);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.34f, p.frame().amps);
    TEST_ASSERT_EQUAL(321, p.frame().mah);
    TEST_ASSERT_EQUAL_UINT32(45000, p.frame().erpm);

    std::vector<uint8_t> bad = f;
    bad[3] ^= 0x01;
    got = false;
    p.reset();
    for (uint8_t b : bad) got = got || p.feed(b);
    TEST_ASSERT_FALSE(got);
}

void test_esc_sensor_polls_motors_in_turn()
{
    using namespace copter;
    EscSensor s;
    TEST_ASSERT_EQUAL(-1, s.tick(0));   // не настроен — никого не спрашивает
    s.configure(4, 0.5f);
    TEST_ASSERT_TRUE(s.enabled());
    TEST_ASSERT_EQUAL(-1, s.tick(100));
    for (uint8_t b : kissFrame(30, 1680, 1000, 10, 50)) s.feed(b);   // никого не спрашивали — шум
    TEST_ASSERT_FALSE(s.motor(0).seen);
    TEST_ASSERT_EQUAL(-1, s.tick(100 + EscSensor::BOOT_MS - 10));   // регуляторы ещё грузятся
    uint32_t t = 100 + EscSensor::BOOT_MS;
    for (uint8_t round = 0; round < 2; ++round)
        for (int8_t m = 0; m < 4; ++m, t += 10)
        {
            TEST_ASSERT_EQUAL(m, s.tick(t));
            if (m == 3 && round == 1) continue;   // четвёртый во втором круге молчит
            for (uint8_t b : kissFrame(static_cast<uint8_t>(30 + m), 1680 - m, static_cast<uint16_t>(1000 * (m + 1)), static_cast<uint16_t>(10 * (m + 1)), 50))
                s.feed(b);
        }
    TEST_ASSERT_EQUAL(0, s.tick(t));   // круг замкнулся; ответа M4 не было
    TEST_ASSERT_EQUAL_UINT32(1, s.motor(3).misses);
    TEST_ASSERT_EQUAL_UINT32(2, s.motor(0).frames);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 50.0f, s.missPercent(3));
    TEST_ASSERT_TRUE(s.allFresh());   // ответ M4 из первого круга ещё свежий
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.5f, s.totalAmps());   // 10+20+30+40 + esc_sensor_current_offset
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 40.0f, s.maxAmps());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 16.785f, s.averageVolts());
    TEST_ASSERT_EQUAL(33, s.maxTemperatureC());
    TEST_ASSERT_EQUAL_UINT32(100, s.totalMah());
    TEST_ASSERT_EQUAL_UINT32(5000, s.motor(2).data.erpm);

    // кадр, начатый для одного мотора, не уходит следующему
    const std::vector<uint8_t> f = kissFrame(50, 1600, 500, 1, 1);
    for (uint8_t i = 0; i < 5; ++i) s.feed(f[i]);
    TEST_ASSERT_EQUAL(1, s.tick(t + 10));
    for (uint8_t i = 5; i < 10; ++i) s.feed(f[i]);
    TEST_ASSERT_EQUAL(31, s.motor(1).data.temperatureC);

    // через секунду без ответов — значений нет
    s.tick(t + 10 + EscSensor::STALE_MS + 50);
    TEST_ASSERT_EQUAL(0, s.freshCount());
    TEST_ASSERT_FALSE(s.allFresh());
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, s.totalAmps());
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, s.averageVolts());
}

void test_battery_from_esc_sensor()
{
    using namespace copter;
    CopterParams p;
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_ESC_SENSOR_HALFDUPLEX));
    TEST_ASSERT_EQUAL_FLOAT(0, p.value(PARAM_ESC_SENSOR_CURRENT_OFFSET));
    TEST_ASSERT_FALSE(p.batteryConfig().voltageFromEsc);
    TEST_ASSERT_TRUE(p.setValue(PARAM_BATTERY_METER, 0, 2));   // ESC
    TEST_ASSERT_TRUE(p.setValue(PARAM_CURRENT_METER, 0, 3));   // ESC
    BatteryConfig c = p.batteryConfig();
    TEST_ASSERT_TRUE(c.voltageFromEsc);
    TEST_ASSERT_TRUE(c.currentFromEsc);
    TEST_ASSERT_FALSE(c.voltageSensor);
    TEST_ASSERT_FALSE(c.currentSensor);

    c.cells = 4;
    BatteryMonitor b;
    b.configure(c);
    TEST_ASSERT_TRUE(b.hasCurrent());
    b.setEscReading(16.6f, 20.0f);
    for (int i = 0; i < 360; ++i) b.update(0.0f, 0.0f, 0.01f);   // пины АЦП не важны
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 16.6f, b.volts());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, b.amps());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 20.0f, b.mahDrawn());   // 20 А x 3.6 с
    b.setEscReading(-1.0f, -1.0f);   // регуляторы замолчали — 0 А, не минус
    for (int i = 0; i < 200; ++i) b.update(0.0f, 0.0f, 0.01f);
    TEST_ASSERT_TRUE(b.amps() >= 0.0f && b.amps() < 1.0f);
}

void test_gyro_hardware_lpf_delay_in_loop_model()
{
    CopterParams& p = five5Params();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.value(PARAM_GYRO_HARDWARE_LPF));   // NORMAL, как в BF
    TEST_ASSERT_EQUAL_STRING("EXPERIMENTAL", paramInfo(PARAM_GYRO_HARDWARE_LPF).options[3]);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, imu::DEFAULT_CHIP_DELAY_S, p.tune().gyroChipDelayS);   // чип неизвестен
    static constexpr imu::HardwareLpfSpec chip[imu::HARDWARE_LPF_COUNT] = { { 188, 1900 }, { 256, 980 }, { 256, 980 }, { 3600, 170 } };
    p.setGyroChipFilter(chip);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0005f, p.tune().gyroChipDelayS);   // NORMAL — те же 0.5 мс
    const float pmNormal = checkLoop(p.tune()).phaseMarginDeg;
    p.setValue(PARAM_GYRO_HARDWARE_LPF, 0, 3);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0005f * 170.0f / 1900.0f, p.tune().gyroChipDelayS);
    TEST_ASSERT_TRUE(checkLoop(p.tune()).phaseMarginDeg > pmNormal);
    p.setValue(PARAM_GYRO_HARDWARE_LPF, 0, 0);
    p.setGyroChipFilter(nullptr);
}

// ---- 094 · ESC passthrough: 4-way interface и загрузчик BLHeli ----
namespace
{
    namespace e4 = copter::esc4way;

    // Поддельный загрузчик BLHeli на регуляторе: флеш, EEPROM (Atmel), ответы по протоколу.
    struct FakeBlEsc
    {
        uint16_t signature = 0xE8B2;   // EFM8BB2 (BLHeli_S, Bluejay)
        std::vector<uint8_t> flash = std::vector<uint8_t>(0x10000, 0x00);
        std::vector<uint8_t> eeprom = std::vector<uint8_t>(512, 0x00);
        bool silent = false;           // нет регулятора на ножке
        bool connected = false;
        bool ran = false;              // RUN: ушёл в свою прошивку
        bool corruptRead = false;      // портит байт ответа на чтение
        uint16_t address = 0;
        uint16_t bufferLength = 0;
        bool awaitBuffer = false;
        std::vector<uint8_t> buffer;
        std::vector<uint8_t> commands;   // первые байты принятых команд
        bool arm() const { return e4::modeForSignature(signature) == e4::MODE_ARM_BLB; }
        bool atmel() const { return e4::modeForSignature(signature) == e4::MODE_ATM_BLB; }
    };

    struct FakeEscWire : e4::IOneWire
    {
        std::vector<FakeBlEsc> escs;
        int current = -1;
        std::deque<uint8_t> rx;

        uint8_t count() const override { return static_cast<uint8_t>(escs.size()); }
        bool select(uint8_t esc) override
        {
            current = esc;
            rx.clear();
            return true;
        }
        int16_t receive(uint32_t) override
        {
            if (rx.empty()) return -1;
            const uint8_t b = rx.front();
            rx.pop_front();
            return b;
        }
        void reply(uint8_t b) { rx.push_back(b); }

        void send(const uint8_t* d, uint16_t n) override
        {
            if (current < 0) return;
            FakeBlEsc& e = escs[static_cast<size_t>(current)];
            if (e.silent || n < 2) return;
            // приветствие: … 0x0D «BLHeli» CRC(«BLHeli»)
            if (n >= 9 && d[n - 9] == 0x0D && memcmp(d + n - 8, "BLHeli", 6) == 0)
            {
                uint16_t crc = 0;
                for (int i = 0; i < 6; ++i) crc = e4::crcBoot(crc, d[n - 8 + i]);
                if (static_cast<uint16_t>(d[n - 2] | d[n - 1] << 8) != crc) return;
                e.connected = true;
                e.ran = false;
                for (uint8_t b : { uint8_t('4'), uint8_t('7'), uint8_t('1'), uint8_t('d'), uint8_t(e.signature >> 8),
                                   uint8_t(e.signature & 0xFF), uint8_t(6), uint8_t(4), uint8_t(e4::bl::SUCCESS) })
                    reply(b);
                return;
            }
            if (!e.connected) return;
            uint16_t crc = 0;
            for (uint16_t i = 0; i + 2 < n; ++i) crc = e4::crcBoot(crc, d[i]);
            if (static_cast<uint16_t>(d[n - 2] | d[n - 1] << 8) != crc)
            {
                reply(e4::bl::ERROR_CRC);
                return;
            }
            if (e.awaitBuffer)
            {
                e.awaitBuffer = false;
                e.buffer.assign(d, d + n - 2);
                reply(e.buffer.size() == e.bufferLength ? e4::bl::SUCCESS : e4::bl::ERROR_COMMAND);
                return;
            }
            e.commands.push_back(d[0]);
            const uint16_t pageSize = e.arm() ? 1024 : 512;
            switch (d[0])
            {
                case e4::bl::SET_ADDRESS:
                    e.address = static_cast<uint16_t>(d[2] << 8 | d[3]);
                    reply(e4::bl::SUCCESS);
                    break;
                case e4::bl::SET_BUFFER:
                    e.bufferLength = static_cast<uint16_t>(d[2] << 8 | d[3]);
                    e.awaitBuffer = true;   // молча
                    break;
                case e4::bl::READ_FLASH_SIL:
                case e4::bl::READ_FLASH_ATM:
                case 0x04:
                {
                    // 0x04: у ARM — сверка, у Atmel — чтение EEPROM
                    if (d[0] == 0x04 && e.arm())
                    {
                        const bool same = std::equal(e.buffer.begin(), e.buffer.end(), e.flash.begin() + e.address);
                        reply(same ? e4::bl::SUCCESS : e4::bl::ERROR_VERIFY);
                        break;
                    }
                    if ((d[0] == e4::bl::READ_FLASH_ATM || d[0] == 0x04) != e.atmel())
                    {
                        reply(e4::bl::ERROR_COMMAND);
                        break;
                    }
                    const std::vector<uint8_t>& mem = d[0] == 0x04 ? e.eeprom : e.flash;
                    const uint16_t count = d[1] ? d[1] : 256;
                    uint16_t c = 0;
                    for (uint16_t i = 0; i < count; ++i)
                    {
                        uint8_t b = mem[(e.address + i) % mem.size()];
                        c = e4::crcBoot(c, b);
                        if (e.corruptRead && i == 3) b ^= 0x10;
                        reply(b);
                    }
                    reply(static_cast<uint8_t>(c & 0xFF));
                    reply(static_cast<uint8_t>(c >> 8));
                    reply(e4::bl::SUCCESS);
                    break;
                }
                case e4::bl::PROG_FLASH:
                    std::copy(e.buffer.begin(), e.buffer.end(), e.flash.begin() + e.address);
                    reply(e4::bl::SUCCESS);
                    break;
                case e4::bl::PROG_EEPROM:
                    if (!e.atmel())
                    {
                        reply(e4::bl::ERROR_COMMAND);
                        break;
                    }
                    std::copy(e.buffer.begin(), e.buffer.end(), e.eeprom.begin() + e.address);
                    reply(e4::bl::SUCCESS);
                    break;
                case e4::bl::ERASE_FLASH:
                    std::fill(e.flash.begin() + e.address, e.flash.begin() + e.address + pageSize, 0xFF);
                    reply(e4::bl::SUCCESS);
                    break;
                case e4::bl::RUN:
                    e.connected = false;
                    e.ran = true;
                    break;
                default:   // KEEP_ALIVE и неизвестные
                    reply(e4::bl::ERROR_COMMAND);
                    break;
            }
        }
    };

    // Кадр 4-way от компьютера: 0x2F cmd addrH addrL len params CRC16 XMODEM (старший первым).
    std::vector<uint8_t> fourWayFrame(uint8_t cmd, uint16_t addr, std::vector<uint8_t> params = { 0 })
    {
        std::vector<uint8_t> f = { e4::PC_ESCAPE, cmd, uint8_t(addr >> 8), uint8_t(addr & 0xFF), uint8_t(params.size() & 0xFF) };
        f.insert(f.end(), params.begin(), params.end());
        uint16_t crc = 0;
        for (uint8_t b : f) crc = e4::crcXmodem(crc, b);
        f.push_back(uint8_t(crc >> 8));
        f.push_back(uint8_t(crc & 0xFF));
        return f;
    }

    struct FourWayReply
    {
        uint8_t cmd = 0;
        uint16_t addr = 0;
        std::vector<uint8_t> params;
        uint8_t ack = 0xFF;
    };

    // Отправить кадр, разобрать и проверить ответ (0x2E, длина, CRC).
    FourWayReply fourWayAsk(e4::FourWay& fw, const std::vector<uint8_t>& frame)
    {
        for (size_t i = 0; i + 1 < frame.size(); ++i) TEST_ASSERT_FALSE(fw.feed(frame[i]));
        TEST_ASSERT_TRUE(fw.feed(frame.back()));
        const uint8_t* r = fw.reply();
        const size_t n = fw.replyLength();
        TEST_ASSERT_TRUE(n >= 9);
        TEST_ASSERT_EQUAL_HEX8(e4::FC_ESCAPE, r[0]);
        const size_t len = r[4] ? r[4] : 256;
        TEST_ASSERT_EQUAL_UINT32(5 + len + 3, n);
        uint16_t crc = 0;
        for (size_t i = 0; i < n - 2; ++i) crc = e4::crcXmodem(crc, r[i]);
        TEST_ASSERT_EQUAL_HEX16(crc, static_cast<uint16_t>(r[n - 2] << 8 | r[n - 1]));
        FourWayReply out;
        out.cmd = r[1];
        out.addr = static_cast<uint16_t>(r[2] << 8 | r[3]);
        out.params.assign(r + 5, r + 5 + len);
        out.ack = r[5 + len];
        return out;
    }
    FourWayReply fourWayAsk(e4::FourWay& fw, uint8_t cmd, uint16_t addr = 0, std::vector<uint8_t> params = { 0 })
    {
        return fourWayAsk(fw, fourWayFrame(cmd, addr, params));
    }
}

// CRC обоих протоколов, приветствие загрузчика (известная константа F4 7D), режим по подписи.
void test_esc4way_crc_hello_and_modes()
{
    uint16_t crc = 0;
    for (char c : std::string("123456789")) crc = e4::crcXmodem(crc, static_cast<uint8_t>(c));
    TEST_ASSERT_EQUAL_HEX16(0x31C3, crc);   // CRC-16/XMODEM
    crc = 0;
    for (char c : std::string("123456789")) crc = e4::crcBoot(crc, static_cast<uint8_t>(c));
    TEST_ASSERT_EQUAL_HEX16(0xBB3D, crc);   // CRC-16/ARC

    uint8_t h[e4::BlBootloader::HELLO_ZEROS + 9];
    e4::BlBootloader::hello(h);
    TEST_ASSERT_EQUAL_HEX8(0, h[0]);
    TEST_ASSERT_EQUAL_HEX8(0x0D, h[e4::BlBootloader::HELLO_ZEROS]);
    TEST_ASSERT_EQUAL_MEMORY("BLHeli", h + e4::BlBootloader::HELLO_ZEROS + 1, 6);
    TEST_ASSERT_EQUAL_HEX8(0xF4, h[sizeof(h) - 2]);
    TEST_ASSERT_EQUAL_HEX8(0x7D, h[sizeof(h) - 1]);

    TEST_ASSERT_EQUAL_UINT8(e4::MODE_SIL_BLB, e4::modeForSignature(0xE8B2));   // EFM8BB2
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_SIL_BLB, e4::modeForSignature(0xF330));   // C8051F330
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_ATM_BLB, e4::modeForSignature(0x9307));   // ATmega8
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_ARM_BLB, e4::modeForSignature(0x1F06));   // AM32 / BLHeli_32
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_NONE, e4::modeForSignature(0));
}

// Сеанс как у ESC Configurator с BLHeli_S: имя, версии, подключение к ESC 2,
// чтение настроек, запись, стирание страницы, сброс, выход.
void test_esc4way_session_silabs()
{
    FakeEscWire wire;
    wire.escs.resize(2);
    for (size_t i = 0; i < 0x70; ++i) wire.escs[1].flash[0x1A00 + i] = static_cast<uint8_t>(i * 3);
    e4::FourWay fw(wire);

    FourWayReply r = fourWayAsk(fw, e4::cmd::GET_NAME);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_STRING_LEN("m4wFCIntf", reinterpret_cast<const char*>(r.params.data()), 9);
    TEST_ASSERT_EQUAL_UINT32(9, r.params.size());
    r = fourWayAsk(fw, e4::cmd::PROTOCOL_GET_VERSION);
    TEST_ASSERT_EQUAL_UINT8(e4::PROTOCOL_VERSION, r.params[0]);
    r = fourWayAsk(fw, e4::cmd::GET_VERSION);
    TEST_ASSERT_EQUAL_UINT32(2, r.params.size());
    TEST_ASSERT_EQUAL_UINT8(200, r.params[0]);
    r = fourWayAsk(fw, e4::cmd::TEST_ALIVE);   // никто не подключён — ок
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);

    // подключение: подпись младшим первым, вход, режим SiLabs
    r = fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 1 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_UINT32(4, r.params.size());
    TEST_ASSERT_EQUAL_HEX8(0xB2, r.params[0]);
    TEST_ASSERT_EQUAL_HEX8(0xE8, r.params[1]);
    TEST_ASSERT_EQUAL_UINT8('d', r.params[2]);
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_SIL_BLB, r.params[3]);
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_SIL_BLB, fw.mode());

    // чтение настроек (0x1A00, 0x70 байт) — с адресом в ответе
    r = fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x1A00, { 0x70 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_HEX16(0x1A00, r.addr);
    TEST_ASSERT_EQUAL_UINT32(0x70, r.params.size());
    TEST_ASSERT_EQUAL_MEMORY(&wire.escs[1].flash[0x1A00], r.params.data(), 0x70);
    // 256 байт: длина 0
    r = fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x0000, { 0 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_UINT32(256, r.params.size());

    // стирание страницы 13 (13 × 512 = 0x1A00) и запись 16 байт — только у ESC 2
    r = fourWayAsk(fw, e4::cmd::DEVICE_PAGE_ERASE, 0, { 13 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_HEX8(0xFF, wire.escs[1].flash[0x1A00]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, wire.escs[1].flash[0x1BFF]);
    TEST_ASSERT_EQUAL_HEX8(0x00, wire.escs[1].flash[0x1C00]);
    std::vector<uint8_t> data(16);
    for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>(0xA0 + i);
    r = fourWayAsk(fw, e4::cmd::DEVICE_WRITE, 0x1A00, data);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_MEMORY(data.data(), &wire.escs[1].flash[0x1A00], 16);
    TEST_ASSERT_EQUAL_HEX8(0x00, wire.escs[0].flash[0x1A00]);
    // запись 256 байт: длина 0 в кадре
    std::vector<uint8_t> big(256, 0x5A);
    r = fourWayAsk(fw, e4::cmd::DEVICE_WRITE, 0x0400, big);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_HEX8(0x5A, wire.escs[1].flash[0x04FF]);

    // жив (keep alive), у SiLabs нет сверки и EEPROM
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::TEST_ALIVE).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, e4::cmd::DEVICE_VERIFY, 0, data).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, e4::cmd::DEVICE_READ_EEPROM, 0, { 16 }).ack);

    // сброс: регулятор запускает прошивку; выход — флаг перезагрузки
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_RESET, 0, { 1 }).ack);
    TEST_ASSERT_TRUE(wire.escs[1].ran);
    TEST_ASSERT_FALSE(wire.escs[0].ran);
    TEST_ASSERT_FALSE(fw.exitRequested());
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::EXIT).ack);
    TEST_ASSERT_TRUE(fw.exitRequested());
}

// Ошибки: CRC кадра, нет такого мотора, регулятор молчит, мусор между кадрами,
// неизвестная команда, плохой режим, чтение без подключения, порченый ответ.
void test_esc4way_errors()
{
    FakeEscWire wire;
    wire.escs.resize(2);
    wire.escs[0].silent = true;
    e4::FourWay fw(wire);

    std::vector<uint8_t> bad = fourWayFrame(e4::cmd::TEST_ALIVE, 0);
    bad.back() ^= 1;
    FourWayReply r = fourWayAsk(fw, bad);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CRC, r.ack);
    TEST_ASSERT_EQUAL_UINT32(1, fw.crcErrors);

    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CHANNEL, fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 4 }).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::D_GENERAL_ERROR, fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 0 }).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_NONE, fw.mode());
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, e4::cmd::DEVICE_READ, 0, { 16 }).ack);

    // мусор до кадра — пропускается
    for (uint8_t b : { 0x00, 0x24, 0x4D }) TEST_ASSERT_FALSE(fw.feed(b));
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::PROTOCOL_GET_VERSION).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, e4::cmd::DEVICE_ERASE_ALL).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, 0x55).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_PARAM, fourWayAsk(fw, e4::cmd::SET_MODE, 0, { 7 }).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::SET_MODE, 0, { e4::MODE_SIL_BLB }).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_SIL_BLB, fw.mode());

    // порченый байт в ответе регулятора — CRC не сошлась, ошибка
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 1 }).ack);
    wire.escs[1].corruptRead = true;
    TEST_ASSERT_EQUAL_UINT8(e4::ack::D_GENERAL_ERROR, fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x1A00, { 16 }).ack);
    wire.escs[1].corruptRead = false;
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x1A00, { 16 }).ack);
    // регулятор пропал — TEST_ALIVE с ошибкой
    wire.escs[1].silent = true;
    TEST_ASSERT_EQUAL_UINT8(e4::ack::D_GENERAL_ERROR, fourWayAsk(fw, e4::cmd::TEST_ALIVE).ack);
    TEST_ASSERT_FALSE(fw.exitRequested());
}

// ARM (AM32/BLHeli_32): страница 1024, сверка; Atmel: своя команда чтения, EEPROM.
void test_esc4way_arm_and_atmel()
{
    FakeEscWire wire;
    wire.escs.resize(2);
    wire.escs[0].signature = 0x1F06;
    wire.escs[1].signature = 0x9307;
    e4::FourWay fw(wire);

    FourWayReply r = fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 0 });
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_ARM_BLB, r.params[3]);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_PAGE_ERASE, 0, { 3 }).ack);
    TEST_ASSERT_EQUAL_HEX8(0xFF, wire.escs[0].flash[0x0C00]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, wire.escs[0].flash[0x0FFF]);
    TEST_ASSERT_EQUAL_HEX8(0x00, wire.escs[0].flash[0x1000]);
    std::vector<uint8_t> data = { 1, 2, 3, 4, 5, 6, 7, 8 };
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_WRITE, 0x0C00, data).ack);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_VERIFY, 0x0C00, data).ack);
    data[7] = 9;
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_VERIFY_ERROR, fourWayAsk(fw, e4::cmd::DEVICE_VERIFY, 0x0C00, data).ack);
    r = fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x0C00, { 8 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_UINT8(8, r.params[7]);

    r = fourWayAsk(fw, e4::cmd::DEVICE_INIT_FLASH, 0, { 1 });
    TEST_ASSERT_EQUAL_UINT8(e4::MODE_ATM_BLB, r.params[3]);
    wire.escs[1].flash[0x10] = 0x42;
    r = fourWayAsk(fw, e4::cmd::DEVICE_READ, 0x0010, { 1 });   // READ_FLASH_ATM — иначе фейк ответит ошибкой
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_HEX8(0x42, r.params[0]);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, fourWayAsk(fw, e4::cmd::DEVICE_WRITE_EEPROM, 0x0020, { 7, 8, 9 }).ack);
    r = fourWayAsk(fw, e4::cmd::DEVICE_READ_EEPROM, 0x0020, { 3 });
    TEST_ASSERT_EQUAL_UINT8(e4::ack::OK, r.ack);
    TEST_ASSERT_EQUAL_UINT8(9, r.params[2]);
    TEST_ASSERT_EQUAL_UINT8(e4::ack::I_INVALID_CMD, fourWayAsk(fw, e4::cmd::DEVICE_PAGE_ERASE, 0, { 1 }).ack);
}

// MSP_SET_PASSTHROUGH: ответ — число моторов, порт уходит под 4-way; не с очков,
// не при ARM, не «последовательный порт насквозь».
void test_msp_set_passthrough()
{
    MspBench m;
    std::vector<uint8_t> p;
    const uint8_t motors = m.bench.ctl.getTune().frame.count;
    TEST_ASSERT_TRUE(motors > 0);
    TEST_ASSERT_TRUE(m.ask(245, {}, p));
    TEST_ASSERT_EQUAL_UINT32(1, p.size());
    TEST_ASSERT_EQUAL_UINT8(motors, p[0]);
    TEST_ASSERT_TRUE(m.msp.takePassthrough());
    TEST_ASSERT_FALSE(m.msp.takePassthrough());
    TEST_ASSERT_TRUE(m.ask(245, { 0xFF, 0 }, p));
    TEST_ASSERT_EQUAL_UINT8(motors, p[0]);
    TEST_ASSERT_TRUE(m.msp.takePassthrough());

    TEST_ASSERT_TRUE(m.ask(245, { 0xFE, 2 }, p));   // порт насквозь — нет
    TEST_ASSERT_EQUAL_UINT8(0, p[0]);
    TEST_ASSERT_FALSE(m.msp.takePassthrough());

    m.fromDevice = true;   // очки
    TEST_ASSERT_TRUE(m.ask(245, {}, p));
    TEST_ASSERT_EQUAL_UINT8(0, p[0]);
    TEST_ASSERT_FALSE(m.msp.takePassthrough());
    m.fromDevice = false;

    // через CRSF (process без handle) — нет
    msp::Parser crsf;
    for (uint8_t b : mspRequest(245)) crsf.feed(b);
    msp::Writer w;
    TEST_ASSERT_TRUE(m.msp.process(crsf, w, m.nowMs));
    TEST_ASSERT_EQUAL_UINT8(0, w.buf[0]);
    TEST_ASSERT_FALSE(m.msp.takePassthrough());

    TEST_ASSERT_TRUE(m.bench.armAfterBoot());
    TEST_ASSERT_TRUE(m.ask(245, {}, p));
    TEST_ASSERT_EQUAL_UINT8(0, p[0]);
    TEST_ASSERT_FALSE(m.msp.takePassthrough());
}

// ---------------- 156: управление камерой ----------------

void test_camera_pwm_keys_like_bf()
{
    using namespace copter::cam;
    PwmConfig c;
    // 3.3 В · 45 к / (45 к + 47 к) — ENTER; DOWN — кнопка без резистора, 0 В; покой — опорное
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 1.614f, keyVolts(c, Key::ENTER));
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.0f, keyVolts(c, Key::DOWN));
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 3.3f, keyVolts(c, Key::NONE));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, dutyForVolts(c, 3.3f));
    c.inverted = true;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, dutyForVolts(c, 3.3f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, dutyForVolts(c, 0.0f));

    uint16_t r[KEY_COUNT];
    TEST_ASSERT_TRUE(parseResistances("100, 200,300,400,0", r));
    TEST_ASSERT_EQUAL_UINT16(200, r[1]);
    TEST_ASSERT_FALSE(parseResistances("1,2,3,4", r));
    TEST_ASSERT_FALSE(parseResistances("1,2,3,4,5,6", r));
    TEST_ASSERT_FALSE(parseResistances("1,2,3,4,10000", r));
    TEST_ASSERT_EQUAL(Key::RIGHT, keyFromName("right"));
    TEST_ASSERT_EQUAL(Key::NONE, keyFromName("rig"));

    // жест: газ в центре, рыск вправо — ENTER через 50 мс; держишь — нажатия раздельно
    PwmKeys k;
    k.configure(PwmConfig());
    Sticks s;
    s.yaw = 1;
    uint32_t t = 1000;
    k.update(t, &s);
    k.update(t + 40, &s);
    TEST_ASSERT_EQUAL(Key::NONE, k.pressed());
    k.update(t + 50, &s);
    TEST_ASSERT_EQUAL(Key::ENTER, k.pressed());
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 1.614f / 3.3f, k.duty());
    k.update(t + 229, &s);
    TEST_ASSERT_EQUAL(Key::ENTER, k.pressed());
    k.update(t + 230, &s);   // 180 мс прошло — отпущена
    TEST_ASSERT_EQUAL(Key::NONE, k.pressed());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, k.duty());
    k.update(t + 379, &s);
    TEST_ASSERT_EQUAL(Key::NONE, k.pressed());
    k.update(t + 380, &s);   // пауза 150 мс — второе нажатие
    TEST_ASSERT_EQUAL(Key::ENTER, k.pressed());

    // газ внизу + тангаж от себя — UP на 2 с + 180 мс, один раз
    PwmKeys m;
    m.configure(PwmConfig());
    Sticks up;
    up.thr = -1;
    up.pit = 1;
    m.update(0, &up);
    m.update(50, &up);
    TEST_ASSERT_EQUAL(Key::UP, m.pressed());
    m.update(2229, &up);
    TEST_ASSERT_EQUAL(Key::UP, m.pressed());
    m.update(2230, &up);
    TEST_ASSERT_EQUAL(Key::NONE, m.pressed());
    m.update(5000, &up);
    TEST_ASSERT_EQUAL(Key::NONE, m.pressed());
    // нет жестов (ARM) — ничего
    m.update(6000, nullptr);
    m.update(7000, nullptr);
    TEST_ASSERT_EQUAL(Key::NONE, m.pressed());
    // газ вверху — не жест
    Sticks hi;
    hi.thr = 1;
    hi.rol = -1;
    uint32_t h = 0;
    TEST_ASSERT_EQUAL(Key::NONE, PwmKeys::gesture(hi, h));
}

namespace
{
    // Ответ камеры RunCam: 0xCC, данные, CRC8 DVB-S2.
    void camReply(copter::cam::RcDevice& d, std::initializer_list<uint8_t> body, uint32_t now)
    {
        uint8_t f[8];
        size_t n = 0;
        f[n++] = 0xCC;
        for (uint8_t b : body) f[n++] = b;
        f[n] = copter::cam::rcdev::crc(f, n);
        ++n;
        for (size_t i = 0; i < n; ++i) d.feed(f[i], now);
    }

}

void test_camera_rcdevice_handshake()
{
    using namespace copter::cam;
    RcDevice d;
    RcDevice::Config c;
    c.attempts = 2;
    c.intervalMs = 100;
    d.begin(c, 0);
    RcDevice::Inputs in;
    in.linkOk = true;
    uint8_t out[RcDevice::OUT_MAX];
    size_t n = d.update(0, in, out);
    TEST_ASSERT_EQUAL_UINT32(3, n);
    TEST_ASSERT_EQUAL_HEX8(0xCC, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1]);
    TEST_ASSERT_EQUAL_HEX8(rcdev::crc(out, 2), out[2]);
    TEST_ASSERT_EQUAL_UINT32(0, d.update(50, in, out));
    TEST_ASSERT_EQUAL_UINT32(3, d.update(100, in, out));   // вторая попытка
    TEST_ASSERT_EQUAL_UINT32(0, d.update(200, in, out));
    TEST_ASSERT_EQUAL(RcDevice::State::NOT_FOUND, d.status());

    d.begin(c, 0);
    d.update(0, in, out);
    camReply(d, { 0x01, 0x0F, 0x00, 0x99 }, 10);   // CRC неверный: 0x99 — лишний байт данных
    TEST_ASSERT_EQUAL(RcDevice::State::PROBING, d.status());
    d.begin(c, 0);
    d.update(0, in, out);
    d.feed(0x55, 5);   // шум до заголовка
    camReply(d, { 0x01, 0x0F, 0x00 }, 10);
    TEST_ASSERT_EQUAL(RcDevice::State::READY, d.status());
    TEST_ASSERT_EQUAL_UINT8(1, d.protocolVersion());
    TEST_ASSERT_EQUAL_HEX16(0x000F, d.features());
    TEST_ASSERT_FALSE(d.supports(rcdev::START_RECORDING));
    TEST_ASSERT_TRUE(d.supports(rcdev::POWER_BUTTON));
}

void test_camera_rcdevice_boxes()
{
    using namespace copter::cam;
    RcDevice d;
    d.begin(RcDevice::Config(), 0);
    RcDevice::Inputs in;
    in.linkOk = true;
    in.box[0] = true;   // тумблер включён ещё при загрузке
    uint8_t out[RcDevice::OUT_MAX];
    d.update(0, in, out);
    camReply(d, { 0x01, rcdev::Feature::POWER_BUTTON | rcdev::Feature::WIFI_BUTTON, 0x00 }, 5);
    TEST_ASSERT_EQUAL_UINT32(0, d.update(10, in, out));   // не нажатие
    in.box[0] = false;
    TEST_ASSERT_EQUAL_UINT32(0, d.update(20, in, out));
    in.box[0] = true;
    size_t n = d.update(30, in, out);
    const uint8_t wifi[] = { 0xCC, 0x01, 0x00 };
    TEST_ASSERT_EQUAL_UINT32(4, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(wifi, out, 3);
    TEST_ASSERT_EQUAL_UINT32(0, d.update(40, in, out));   // один раз
    // с ARM: Wi-Fi ждёт DISARM, запись (кнопка питания) — сразу
    in.box[0] = false;
    d.update(50, in, out);
    in.armed = true;
    in.box[0] = true;
    TEST_ASSERT_EQUAL_UINT32(0, d.update(60, in, out));
    in.box[1] = true;
    d.update(70, in, out);   // CAMERA2 был «включён при загрузке» — сначала выключить
    in.box[1] = false;
    d.update(80, in, out);
    in.box[1] = true;
    n = d.update(90, in, out);
    TEST_ASSERT_EQUAL_UINT32(4, n);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[2]);
    in.armed = false;
    n = d.update(100, in, out);   // Wi-Fi после DISARM, тумблер всё ещё включён
    TEST_ASSERT_EQUAL_UINT32(4, n);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[2]);
    // режима камера не умеет — тумблер молчит
    in.box[2] = false;
    d.update(110, in, out);
    in.box[2] = true;
    TEST_ASSERT_EQUAL_UINT32(0, d.update(120, in, out));
    TEST_ASSERT_FALSE(d.camera(rcdev::CHANGE_MODE));
    TEST_ASSERT_TRUE(d.camera(rcdev::POWER_BUTTON));
    TEST_ASSERT_EQUAL_UINT32(4, d.update(130, in, out));
}

void test_camera_rcdevice_five_key_menu()
{
    using namespace copter::cam;
    RcDevice d;
    d.begin(RcDevice::Config(), 0);
    RcDevice::Inputs in;
    in.linkOk = true;
    uint8_t out[RcDevice::OUT_MAX];
    d.update(0, in, out);
    camReply(d, { 0x01, rcdev::Feature::FIVE_KEY, 0x00 }, 5);
    // рыск вправо (газ в центре) — открыть меню
    in.sticks.yaw = 1;
    size_t n = d.update(10, in, out);
    const uint8_t open[] = { 0xCC, 0x04, 0x01 };
    TEST_ASSERT_EQUAL_UINT32(4, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(open, out, 3);
    TEST_ASSERT_EQUAL_UINT32(0, d.update(20, in, out));   // ждём ответа
    camReply(d, { 0x01 }, 25);
    TEST_ASSERT_TRUE(d.inMenu());
    TEST_ASSERT_EQUAL_UINT32(0, d.update(30, in, out));   // тот же рыск — не SET: сначала в центр
    in.sticks = Sticks();
    TEST_ASSERT_EQUAL_UINT32(0, d.update(40, in, out));
    in.sticks.rol = -1;
    n = d.update(50, in, out);
    TEST_ASSERT_EQUAL_HEX8(0x02, out[1]);   // нажата
    TEST_ASSERT_EQUAL_HEX8(0x02, out[2]);   // LEFT
    camReply(d, {}, 55);
    TEST_ASSERT_EQUAL_UINT32(0, d.update(60, in, out));   // держит — ничего
    in.sticks = Sticks();
    n = d.update(70, in, out);
    TEST_ASSERT_EQUAL_UINT32(3, n);
    TEST_ASSERT_EQUAL_HEX8(0x03, out[1]);   // отпущена
    // ответа нет — повтор через 400 мс, два раза, потом сдаёмся
    TEST_ASSERT_EQUAL_UINT32(3, d.update(470, in, out));
    TEST_ASSERT_EQUAL_UINT32(3, d.update(870, in, out));
    TEST_ASSERT_EQUAL_UINT32(0, d.update(1270, in, out));
    // с ARM меню молчит
    in.armed = true;
    in.sticks.pit = 1;
    TEST_ASSERT_EQUAL_UINT32(0, d.update(1300, in, out));
    in.armed = false;
    in.sticks = Sticks();
    in.sticks.yaw = 1;
    n = d.update(1310, in, out);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[2]);   // в меню рыск вправо — SET
    camReply(d, {}, 1315);
    in.sticks = Sticks();
    d.update(1320, in, out);
    camReply(d, {}, 1325);
    // рыск влево — закрыть
    in.sticks.yaw = -1;
    n = d.update(1330, in, out);
    const uint8_t close[] = { 0xCC, 0x04, 0x02 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(close, out, 3);
    camReply(d, { 0x01 }, 1335);
    TEST_ASSERT_FALSE(d.inMenu());
}

void test_camera_params_boxes_cli()
{
    using namespace copter;
    // номера режимов BF: FPV ANGLE MIX — 30, CAMERA CONTROL 1–3 — 32–34
    TEST_ASSERT_EQUAL_STRING("FPV ANGLE MIX", findBox(30)->name);
    TEST_ASSERT_EQUAL_STRING("CAMERA CONTROL 1", findBox(32)->name);
    TEST_ASSERT_EQUAL_STRING("CAMERA CONTROL 3", findBox(34)->name);

    CopterParams& p = five5Params();
    char err[128] = {};
    TEST_ASSERT_TRUE(p.parse(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0, "450, 270,150,68,0", err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("450,270,150,68,0", p.text(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0));
    TEST_ASSERT_FALSE(p.parse(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0, "1,2,3", err, sizeof(err)));
    TEST_ASSERT_TRUE(has(err, "пять чисел"));
    TEST_ASSERT_TRUE(p.parse(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0, "9999,9999,9999,9999,9999", err, sizeof(err)));
    TEST_ASSERT_TRUE(p.parse(PARAM_CAMERA_CONTROL_INVERTED, 0, "ON", err, sizeof(err)));
    cam::PwmConfig c = p.cameraControl();
    TEST_ASSERT_EQUAL_UINT16(9999, c.buttonResistance[4]);
    TEST_ASSERT_TRUE(c.inverted);
    TEST_ASSERT_EQUAL_UINT16(330, c.refVoltage);
    TEST_ASSERT_EQUAL_UINT16(180, c.keyDelayMs);
    p.reset(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0);
    p.reset(PARAM_CAMERA_CONTROL_INVERTED, 0);
    TEST_ASSERT_EQUAL_UINT16(450, p.cameraControl().buttonResistance[0]);

    // serial: бит 16384 — камера RunCam, как FUNCTION_RCDEVICE у BF
    BoardUarts uarts;
    for (uint8_t n = 1; n <= 6; ++n) uarts.rx[n] = uarts.tx[n] = true;
    PortMap m;
    SerialLineResult r;
    TEST_ASSERT_TRUE(parseSerialLine("2 16384 115200 57600 0 115200", uarts, m, r, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(3, m[PortRole::RCDEVICE]);
    TEST_ASSERT_EQUAL_UINT32(0, r.ignored);
    TEST_ASSERT_EQUAL_UINT32(SerialFunction::RCDEVICE, m.functions(3, 0));
    TEST_ASSERT_EQUAL(PARAM_SERIAL_RCDEVICE_UART, portParam(PortRole::RCDEVICE));

    // CLI camera: без камеры, провод CC, RunCam
    Bench b;
    b.ctl.configure(p.tune());
    CliCapture port;
    CopterCli cli(p, b.ctl, port);
    TEST_ASSERT_TRUE(cli.enter());
    port.take();
    cli.execute("camera");
    TEST_ASSERT_TRUE(has(port.take(), "нет"));
    cam::Camera camera;
    cli.setCamera(&camera);
    camera.keys.configure(cam::PwmConfig());
    camera.pwmReady = true;
    cam::Camera::Inputs in;
    in.linkOk = true;
    uint8_t out[cam::RcDevice::OUT_MAX];
    camera.tick(100, in, out);
    cli.execute("camera key left 20");
    std::string text = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(text, "LEFT 1.20"), text.c_str());   // 3.3 · 27/(27+47)
    TEST_ASSERT_EQUAL(cam::Key::LEFT, camera.keys.pressed());
    camera.tick(299, in, out);
    TEST_ASSERT_EQUAL(cam::Key::LEFT, camera.keys.pressed());
    camera.tick(300, in, out);   // 180 + 20 мс
    TEST_ASSERT_EQUAL(cam::Key::NONE, camera.keys.pressed());
    cli.execute("camera key middle");
    TEST_ASSERT_TRUE(has(port.take(), "ENTER|LEFT"));
    cli.execute("camera wifi");
    TEST_ASSERT_TRUE(has(port.take(), "не на связи"));
    camera.uartOpen = true;
    camera.device.begin(cam::RcDevice::Config(), 300);
    TEST_ASSERT_EQUAL_UINT32(3, camera.tick(301, in, out));
    camReply(camera.device, { 0x01, 0x03, 0x00 }, 302);
    cli.execute("camera");
    text = port.take();
    TEST_ASSERT_TRUE_MESSAGE(has(text, "RunCam: READY (протокол 1, features 0x0003"), text.c_str());
    cli.execute("camera mode");
    TEST_ASSERT_TRUE(has(port.take(), "не умеет mode"));
    cli.execute("camera power");
    TEST_ASSERT_TRUE(has(port.take(), "power отправлено"));
    TEST_ASSERT_EQUAL_UINT32(4, camera.tick(303, in, out));
    TEST_ASSERT_EQUAL_HEX8(0x01, out[2]);
}

// P15: вибрации за полёт — RMS разницы сырого и фильтрованного гироскопа по
// миллиону тактов (блоки float не теряют точность), температура — наибольшая
void test_flight_wear_vibration_and_esc_temperature()
{
    copter::FlightWear w;
    TEST_ASSERT_FALSE(w.hasVibration());
    TEST_ASSERT_FALSE(w.hasEscTemperature());
    const float filt[3] = { 100.0f, -50.0f, 10.0f };
    for (uint32_t i = 0; i < 1000000; ++i)
    {
        // ±3 по крену и ±4 по тангажу: длина вектора 5 °/с
        const float s = (i & 1) ? 1.0f : -1.0f;
        const float raw[3] = { filt[0] + 3.0f * s, filt[1] - 4.0f * s, filt[2] };
        w.addGyro(raw, filt);
    }
    TEST_ASSERT_TRUE(w.hasVibration());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, w.vibrationDps());
    const float bad[3] = { NAN, 0.0f, 0.0f };
    w.addGyro(bad, filt);   // NaN не портит сумму
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, w.vibrationDps());
    w.addEscTemperature(-1);
    TEST_ASSERT_FALSE(w.hasEscTemperature());
    w.addEscTemperature(41);
    w.addEscTemperature(67);
    w.addEscTemperature(55);
    TEST_ASSERT_EQUAL(67, w.escTemperatureC());
    w.reset();
    TEST_ASSERT_FALSE(w.hasVibration());
    TEST_ASSERT_FALSE(w.hasEscTemperature());
    for (uint32_t i = 0; i < copter::FlightWear::MIN_SAMPLES - 1; ++i) w.addGyro(filt, filt);
    TEST_ASSERT_FALSE(w.hasVibration());   // ARM на столе — не пишем
}

// ---- P17: запас до возврата (copter/ReturnBudget.h) ----
namespace
{
    ReturnBudgetSettings rbSettings()
    {
        ReturnBudgetSettings s;   // 7.5 м/с, 45°, 30 м, подъём 7.5, снижение 1.5
        s.capacityMah = 1300.0f;
        s.marginPct = 5.0f;
        s.cells = 6;
        s.minCellVolts = 3.3f;
        return s;
    }

    ReturnBudgetInput rbFlying(float distM, float amps = 20.0f)
    {
        ReturnBudgetInput in;
        in.armed = true;
        in.home = true;
        in.homeDistM = distM;
        in.bearingHomeDeg = 0.0f;   // дом на севере
        in.altAboveHomeM = 30.0f;   // уже на высоте возврата
        in.dragK = 0.3f;
        in.currentSensor = true;
        in.amps = amps;
        in.volts = 24.0f;
        return in;
    }

    void rbRun(ReturnBudget& b, const ReturnBudgetSettings& s, const ReturnBudgetInput& in, float seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f + 0.5f); ++i) b.update(s, in, 0.01f);
    }
}

void test_return_budget_calm_and_unknown()
{
    const ReturnBudgetSettings s = rbSettings();
    ReturnBudget b;
    // без ARM, без дома, без датчика тока, пока учится, — ничего не утверждает
    ReturnBudgetInput in = rbFlying(300.0f);
    in.armed = false;
    rbRun(b, s, in, 6.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::UNKNOWN);
    in = rbFlying(300.0f);
    rbRun(b, s, in, 4.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::UNKNOWN);   // < LEARN_S
    rbRun(b, s, in, 2.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);
    ReturnBudget nh;
    in.home = false;
    rbRun(nh, s, in, 6.0f);
    TEST_ASSERT_TRUE(nh.verdict() == ReturnVerdict::UNKNOWN);
    ReturnBudget nc;
    in = rbFlying(300.0f);
    in.currentSensor = false;
    rbRun(nc, s, in, 6.0f);
    TEST_ASSERT_TRUE(nc.verdict() == ReturnVerdict::UNKNOWN);

    // штиль, висим (наклон 0): ток висения 20 А; путь 300 м за 40 с при 7.5 м/с,
    // снижение 30 м за 20 с. Наклон возврата atan(0.3·7.5/g) ≈ 12.9° → ток ×1.04
    const ReturnBudgetResult& r = b.result();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.5f, r.homeSpeedMs);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 20.0f, r.hoverAmps);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.8f, r.returnAmps);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 60.0f, r.homeSeconds);
    const float homeMah = (r.returnAmps * 40.0f + 20.0f * 20.0f) / 3.6f;
    TEST_ASSERT_FLOAT_WITHIN(1.0f, homeMah, r.homeMah);
    TEST_ASSERT_TRUE(r.limit == ReturnLimit::CAPACITY);   // спада напряжения ещё нет (< 150 мА·ч)
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1235.0f - homeMah, r.reserveMah);
    TEST_ASSERT_INT_WITHIN(2, static_cast<int>((1235.0f - homeMah) * 3.6f / 20.0f), r.reserveSeconds);

    // ниже высоты возврата — подъём ×1.5 и дольше
    ReturnBudget lo;
    in = rbFlying(300.0f);
    in.altAboveHomeM = 0.0f;
    rbRun(lo, s, in, 6.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 64.0f, lo.result().homeSeconds);   // + 30 м за 4 с
    TEST_ASSERT_TRUE(lo.result().homeMah > r.homeMah + (20.0f * 1.5f * 4.0f) / 3.6f - 1.0f);

    // DISARM — всё заново
    in.armed = false;
    lo.update(s, in, 0.01f);
    TEST_ASSERT_TRUE(lo.verdict() == ReturnVerdict::UNKNOWN);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, lo.result().hoverAmps);
}

void test_return_budget_wind()
{
    const ReturnBudgetSettings s = rbSettings();
    // дом на севере; ветер с севера (дует на юг) 5 м/с — встречный
    ReturnBudget head, tail, calm;
    ReturnBudgetInput in = rbFlying(500.0f);
    rbRun(calm, s, in, 6.0f);
    in.windN = -5.0f;
    rbRun(head, s, in, 6.0f);
    in.windN = 5.0f;
    rbRun(tail, s, in, 6.0f);
    // скорость по земле прежняя (7.5), но против ветра — больше воздушная, больше наклон и ток
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, head.result().airSpeedMs);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.5f, tail.result().airSpeedMs);
    TEST_ASSERT_TRUE(head.result().homeMah > calm.result().homeMah);
    TEST_ASSERT_TRUE(tail.result().homeMah < calm.result().homeMah);

    // неуверенность ветра считается встречной
    ReturnBudget unsure;
    in.windN = 0.0f;
    in.windSigma = 2.0f;
    rbRun(unsure, s, in, 6.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 9.5f, unsure.result().airSpeedMs);

    // gps_rescue_max_angle 45°, kdrag 0.3 → не быстрее g/0.3 ≈ 32.7 м/с по воздуху;
    // встречный 30 м/с — по земле только 2.7 м/с
    ReturnBudget storm;
    in.windSigma = 0.0f;
    in.windN = -30.0f;
    rbRun(storm, s, in, 6.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 9.80665f / 0.3f - 30.0f, storm.result().homeSpeedMs);
    TEST_ASSERT_TRUE(storm.verdict() == ReturnVerdict::TURN || storm.verdict() == ReturnVerdict::OK);

    // встречный 33 м/с — домой не долететь: NO RETURN, но только через 2 с подряд
    ReturnBudget hopeless;
    in.windN = -33.0f;
    rbRun(hopeless, s, in, 6.0f);   // 5 с учится, 1 с — ещё не подтверждено
    TEST_ASSERT_TRUE(hopeless.verdict() == ReturnVerdict::OK);
    rbRun(hopeless, s, in, 1.1f);
    TEST_ASSERT_TRUE(hopeless.verdict() == ReturnVerdict::NO_RETURN);
    TEST_ASSERT_EQUAL_STRING("NO RETURN", returnWarningText(hopeless.verdict()));
    // ветер стих — сразу снимается
    in.windN = 0.0f;
    rbRun(hopeless, s, in, 0.1f);
    TEST_ASSERT_TRUE(hopeless.verdict() == ReturnVerdict::OK);
}

void test_return_budget_turn_and_hysteresis()
{
    const ReturnBudgetSettings s = rbSettings();
    ReturnBudget b;
    ReturnBudgetInput in = rbFlying(800.0f);   // ≈ 107 с пути + 20 с снижения ≈ 740 мА·ч
    rbRun(b, s, in, 6.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);
    in.mahDrawn = 600.0f;                       // 1235 − 600 < 740 — пора
    rbRun(b, s, in, 1.5f);
    TEST_ASSERT_TRUE(b.result().reserveMah < 0.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);   // ещё не подтверждено
    rbRun(b, s, in, 1.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::TURN);
    TEST_ASSERT_EQUAL_STRING("RTH NOW", returnWarningText(b.verdict()));
    TEST_ASSERT_TRUE(b.result().reserveSeconds < 0);
    // повернули домой: запас чуть больше нуля — RTH NOW держится (не мигать на границе)
    in.homeDistM = 650.0f;
    rbRun(b, s, in, 0.5f);
    TEST_ASSERT_TRUE(b.result().reserveSeconds >= 0 && b.result().reserveSeconds < 10);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::TURN);
    in.homeDistM = 500.0f;
    rbRun(b, s, in, 0.5f);
    TEST_ASSERT_TRUE(b.result().reserveSeconds >= 10);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);

    // ближе gps_rescue_min_start_dist Rescue не летит — и не предупреждаем
    ReturnBudget near;
    in = rbFlying(10.0f);
    in.mahDrawn = 1300.0f;
    rbRun(near, s, in, 9.0f);
    TEST_ASSERT_TRUE(near.result().reserveMah < 0.0f);
    TEST_ASSERT_TRUE(near.verdict() == ReturnVerdict::OK);
}

void test_return_budget_voltage_sag()
{
    // ёмкость не задана — по просадке: 6S, R = 20 мОм, 20 А.
    ReturnBudgetSettings s = rbSettings();
    s.capacityMah = 0.0f;
    ReturnBudget b;
    ReturnBudgetInput in = rbFlying(300.0f);
    in.ohms = 0.020f;
    in.volts = 25.2f - 20.0f * 0.020f;   // без нагрузки 25.2 В
    rbRun(b, s, in, 6.0f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::UNKNOWN);   // спад ещё не выучен, ёмкости нет
    // 500 мА·ч — без нагрузки 24.2 В: спад 1 В на 500 мА·ч
    in.mahDrawn = 500.0f;
    in.volts = 24.2f - 20.0f * 0.020f;
    rbRun(b, s, in, 20.0f);
    const ReturnBudgetResult& r = b.result();
    TEST_ASSERT_TRUE(r.limit == ReturnLimit::VOLTAGE);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);
    const float loaded = 24.2f - r.returnAmps * 0.020f;
    TEST_ASSERT_FLOAT_WITHIN(0.02f, (loaded - 0.002f * r.homeMah) / 6.0f, r.endCellVolts);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, (loaded - 6.0f * 3.3f) / 0.002f - r.homeMah, r.reserveMah);

    // с ёмкостью — берётся то, что раньше кончится
    ReturnBudgetSettings both = rbSettings();
    ReturnBudget c;
    in.mahDrawn = 0.0f;
    in.volts = 25.2f - 20.0f * 0.020f;
    rbRun(c, both, in, 6.0f);
    in.mahDrawn = 500.0f;
    in.volts = 21.0f;                      // батарея устала: без нагрузки 21.4 В — спад 3.8 В на 500 мА·ч
    rbRun(c, both, in, 20.0f);
    TEST_ASSERT_TRUE(c.result().limit == ReturnLimit::VOLTAGE);
    TEST_ASSERT_TRUE(c.result().reserveMah < 1235.0f - 500.0f - c.result().homeMah);
}

void test_return_budget_osd_crsf_params()
{
    // настройки — из GPS Rescue и батареи
    CopterParams p;
    TEST_ASSERT_TRUE(p.setValue(PARAM_RTH_ENERGY_MARGIN, 0, 12.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_GPS_RESCUE_GROUND_SPEED, 0, 1000.0f));
    TEST_ASSERT_TRUE(p.setValue(PARAM_BAT_CAPACITY, 0, 1500.0f));
    const ReturnBudgetSettings s = p.returnBudgetSettings(6);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.0f, s.marginPct);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, s.groundSpeed);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1500.0f, s.capacityMah);
    TEST_ASSERT_EQUAL_UINT8(6, s.cells);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.3f, s.minCellVolts);
    TEST_ASSERT_EQUAL_UINT16(osdPos(8, 11), static_cast<uint16_t>(p.value(PARAM_OSD_RTH_RESERVE_POS)));

    // OSD: ⌂+03:20; минус мигает; WIND — против ветра не долететь
    const OsdLayout l = osdLayoutFrom(p);
    OsdScreen scr;
    scr.setRows(13);
    auto row = [&scr](uint8_t r) {
        std::string t;
        for (uint8_t c = 0; c < OsdScreen::COLS; ++c) t += static_cast<char>(scr.at(r, c));
        return t;
    };
    OsdData d;
    d.armed = true;
    d.rthVerdict = 1;
    d.rthReserveS = 200;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_EQUAL_HEX8(osdsym::HOME, scr.at(11, 8));
    TEST_ASSERT_TRUE_MESSAGE(has(row(11), "+03:20"), row(11).c_str());
    TEST_ASSERT_NULL(OsdScreen::warningText(d, l));
    d.rthVerdict = 2;
    d.rthReserveS = -40;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_TRUE_MESSAGE(has(row(11), "-00:40"), row(11).c_str());
    TEST_ASSERT_EQUAL_STRING("RTH NOW", OsdScreen::warningText(d, l));
    d.blink = false;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_FALSE(has(row(11), "-00:40"));
    d.blink = true;
    d.rthVerdict = 3;
    scr.compose(d, l, nullptr);
    TEST_ASSERT_TRUE_MESSAGE(has(row(11), "WIND"), row(11).c_str());
    TEST_ASSERT_EQUAL_STRING("NO RETURN", OsdScreen::warningText(d, l));
    d.rescue = true;                        // уже летит домой — не напоминаем
    TEST_ASSERT_FALSE(OsdScreen::warningText(d, l) && strcmp(OsdScreen::warningText(d, l), "NO RETURN") == 0);
    d.rescue = false;
    d.rthVerdict = 0;                       // неизвестно — пусто
    scr.compose(d, l, nullptr);
    TEST_ASSERT_FALSE(has(row(11), "WIND"));
    d.rthVerdict = 2;
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_WARN_RTH, 0, 0.0f));
    TEST_ASSERT_NULL(OsdScreen::warningText(d, osdLayoutFrom(p)));

    // пульт: к режиму через пробел, в 16 знаков
    CrsfTelemetryData t;
    CrsfTelemetry::modeName(t.mode, sizeof(t.mode), "ANGL", true, false);
    CrsfTelemetry::appendWarning(t.mode, sizeof(t.mode), returnWarningText(ReturnVerdict::TURN));
    TEST_ASSERT_EQUAL_STRING("ANGL RTH NOW", t.mode);
    CrsfTelemetry::modeName(t.mode, sizeof(t.mode), "ANGL", true, false);
    CrsfTelemetry::appendWarning(t.mode, sizeof(t.mode), returnWarningText(ReturnVerdict::NO_RETURN));
    TEST_ASSERT_EQUAL_STRING("ANGL NO RETURN", t.mode);
    CrsfTelemetry::appendWarning(t.mode, sizeof(t.mode), returnWarningText(ReturnVerdict::OK));
    TEST_ASSERT_EQUAL_STRING("ANGL NO RETURN", t.mode);
}

// P17b: запас до дома в чёрный ящик (смены вердикта, наименьший за полёт) и в статистику OSD.
void test_return_budget_flight_log_and_stats()
{
    const ReturnBudgetSettings s = rbSettings();
    ReturnBudget b;
    ReturnFlightLog log;
    std::vector<std::string> events;
    char t[200];
    auto run = [&](const ReturnBudgetInput& in, float seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 100.0f + 0.5f); ++i)
        {
            b.update(s, in, 0.01f);
            if (log.update(in.armed, b.result(), t, sizeof(t))) events.push_back(t);
        }
    };
    ReturnBudgetInput in = rbFlying(800.0f);
    run(in, 6.0f);                              // выучился — OK, событий нет (не было плохого)
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::OK);
    TEST_ASSERT_EQUAL(0, static_cast<int>(events.size()));
    TEST_ASSERT_TRUE(log.hasMin());
    const int32_t okMin = log.minReserveSeconds();
    TEST_ASSERT_TRUE(okMin > 0);
    in.mahDrawn = 600.0f;                       // пора домой
    run(in, 2.5f);
    TEST_ASSERT_TRUE(b.verdict() == ReturnVerdict::TURN);
    TEST_ASSERT_EQUAL(1, static_cast<int>(events.size()));
    TEST_ASSERT_TRUE_MESSAGE(has(events[0], "запас до дома: RTH NOW -"), events[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(has(events[0], "не хватает ") && has(events[0], "(ёмкость)"), events[0].c_str());
    TEST_ASSERT_TRUE(log.minReserveSeconds() < 0);
    TEST_ASSERT_TRUE(log.minReserveMah() < 0.0f);
    in.homeDistM = 500.0f;                      // повернул домой — снова хватает
    run(in, 0.5f);
    TEST_ASSERT_EQUAL(2, static_cast<int>(events.size()));
    TEST_ASSERT_TRUE_MESSAGE(has(events[1], "запас до дома: снова есть +"), events[1].c_str());
    in.windN = -40.0f;                          // встречный сильнее коптера (может ~33 м/с)
    run(in, 2.5f);
    TEST_ASSERT_EQUAL(3, static_cast<int>(events.size()));
    TEST_ASSERT_TRUE_MESSAGE(has(events[2], "запас до дома: NO RETURN"), events[2].c_str());
    TEST_ASSERT_EQUAL_UINT16(2, log.turnCount());
    const int32_t worst = log.minReserveSeconds();

    // DISARM: итог остаётся до следующего ARM
    in.armed = false;
    run(in, 0.1f);
    TEST_ASSERT_TRUE(log.summary(t, sizeof(t)));
    char want[32];
    formatReserve(want, sizeof(want), worst);
    TEST_ASSERT_TRUE_MESSAGE(has(t, (std::string("запас до дома: наименьший ") + want).c_str()), t);
    TEST_ASSERT_TRUE_MESSAGE(has(t, "RTH NOW: 2"), t);
    in.armed = true;                            // новый полёт — с чистого листа
    in.windN = 0.0f;
    in.mahDrawn = 0.0f;
    run(in, 1.0f);                              // ещё учится — UNKNOWN
    TEST_ASSERT_FALSE(log.hasMin());
    TEST_ASSERT_FALSE(log.summary(t, sizeof(t)));
    TEST_ASSERT_EQUAL_UINT16(0, log.turnCount());

    formatReserve(want, sizeof(want), -40);
    TEST_ASSERT_EQUAL_STRING("-00:40", want);
    formatReserve(want, sizeof(want), 200);
    TEST_ASSERT_EQUAL_STRING("+03:20", want);

    // статистика OSD: наименьший запас за полёт, только когда он считался
    CopterParams p;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, p.value(PARAM_OSD_STAT_MIN_RTH_RESERVE));
    TEST_ASSERT_EQUAL(PARAM_OSD_STAT_MIN_RTH_RESERVE, findParam("osd_stat_min_rth_reserve"));
    const OsdLayout l = osdLayoutFrom(p);
    TEST_ASSERT_TRUE(l.stat(OSD_STAT_MIN_RTH_RESERVE));
    OsdStats st;
    OsdData d;
    d.armed = true;
    d.flightSeconds = 60;
    d.rthVerdict = 1;
    d.rthReserveS = 200;
    st.update(d, 0);
    d.rthVerdict = 2;
    d.rthReserveS = -40;
    st.update(d, 10);
    d.rthVerdict = 1;
    d.rthReserveS = 30;
    st.update(d, 20);
    d.rthVerdict = 3;                           // NO RETURN — секунд нет, минимум не трогаем
    d.rthReserveS = -500;
    st.update(d, 30);
    d.armed = false;
    st.update(d, 40);
    TEST_ASSERT_TRUE(st.hasRthReserve);
    TEST_ASSERT_EQUAL_INT32(-40, st.minRthReserveS);
    OsdScreen scr;
    auto screen = [&scr](uint8_t rows) {
        std::string all;
        for (uint8_t r = 0; r < rows; ++r)
            for (uint8_t c = 0; c < OsdScreen::COLS; ++c) all += static_cast<char>(scr.at(r, c));
        return all;
    };
    scr.setRows(13);                            // NTSC: все строки статистики влезают
    scr.compose(d, l, &st);
    TEST_ASSERT_TRUE_MESSAGE(has(screen(13), "MIN RTH RESERVE -00:40"), screen(13).c_str());
    TEST_ASSERT_TRUE(p.setValue(PARAM_OSD_STAT_MIN_RTH_RESERVE, 0, 0.0f));
    scr.compose(d, osdLayoutFrom(p), &st);
    TEST_ASSERT_FALSE(has(screen(13), "MIN RTH"));
    // без GPS/датчика тока — строки нет
    OsdStats none;
    OsdData q;
    q.armed = true;
    q.flightSeconds = 30;
    none.update(q, 0);
    q.armed = false;
    none.update(q, 100);
    scr.compose(q, l, &none);
    TEST_ASSERT_FALSE(has(screen(13), "MIN RTH"));
}

// ---------- 162: MAVLink для коптера ----------

namespace
{
    // Все кадры, что отдаст next() за время [from, to] шагом 10 мс (по 2 за шаг).
    struct MavCapture
    {
        std::vector<Mavlink::Message> msgs;
        Mavlink::Parser parser;

        void pump(MavlinkLink& link, const MavlinkData& d, const CopterParams& p, uint32_t from, uint32_t to,
                  size_t room = 1024)
        {
            uint8_t frame[MavlinkLink::MAX_FRAME];
            for (uint32_t t = from; t <= to; t += 10)
            {
                for (int i = 0; i < 2; ++i)
                {
                    const size_t n = link.next(d, p, t, frame, room);
                    if (!n) break;
                    for (size_t k = 0; k < n; ++k)
                        if (parser.feed(frame[k])) msgs.push_back(parser.message());
                }
            }
        }

        int count(uint32_t id) const
        {
            int n = 0;
            for (const auto& m : msgs) n += m.msgid == id;
            return n;
        }

        const Mavlink::Message* last(uint32_t id) const
        {
            for (auto it = msgs.rbegin(); it != msgs.rend(); ++it)
                if (it->msgid == id) return &*it;
            return nullptr;
        }

        bool text(const char* s) const
        {
            for (const auto& m : msgs)
            {
                if (m.msgid != Mavlink::Msg::STATUSTEXT) continue;
                char t[51];
                m.chars(1, 50, t);
                if (strstr(t, s)) return true;
            }
            return false;
        }
    };

    // Кадр «от станции» (sysid 255) в link.
    void mavSend(MavlinkLink& link, uint32_t msgid, const Mavlink::Payload& p, uint32_t now = 0)
    {
        Mavlink::Encoder gcs(255, 190);
        uint8_t frame[Mavlink::MAX_FRAME];
        const size_t n = gcs.encode(frame, msgid, p);
        for (size_t i = 0; i < n; ++i) link.feed(frame[i], now);
    }

    MavlinkData mavQuad()
    {
        MavlinkData d;
        d.motorCount = 4;
        d.imuOk = true;
        d.flight = TlmFlight::ANGLE;
        d.rollDeg = 10.0f;
        d.pitchDeg = -5.0f;
        d.yawDeg = 270.0f;
        d.rates[2] = 90.0f;
        d.volts = 16.4f;
        d.amps = 12.5f;
        d.mahDrawn = 321.0f;
        d.percentLeft = 77.0f;
        d.hasCurrent = true;
        d.battery = BatteryState::OK;
        d.rcCount = 8;
        for (uint8_t i = 0; i < 8; ++i) d.rc[i] = 1500;
        d.linkOk = true;
        d.rssiPercent = 100;
        d.motor[0] = 0.5f;
        return d;
    }
}

void test_mavlink_copter_streams()
{
    CopterParams p;
    MavlinkLink link;
    MavlinkData d = mavQuad();
    link.reset(0);
    MavCapture c;
    c.pump(link, d, p, 0, 2000);

    // приветствие, затем потоки примерно своей частотой
    TEST_ASSERT_TRUE(c.text("OpenPlane copter online"));
    TEST_ASSERT_INT_WITHIN(1, 3, c.count(Mavlink::Msg::HEARTBEAT));
    TEST_ASSERT_INT_WITHIN(2, 20, c.count(Mavlink::Msg::ATTITUDE));
    TEST_ASSERT_INT_WITHIN(1, 10, c.count(Mavlink::Msg::VFR_HUD));
    TEST_ASSERT_GREATER_OR_EQUAL(2, c.count(Mavlink::Msg::BATTERY_STATUS));
    TEST_ASSERT_GREATER_OR_EQUAL(4, c.count(Mavlink::Msg::RC_CHANNELS));
    // без GPS и дома — ни координат, ни дома
    TEST_ASSERT_EQUAL(0, c.count(Mavlink::Msg::GLOBAL_POSITION_INT));
    TEST_ASSERT_EQUAL(0, c.count(Mavlink::Msg::GPS_RAW_INT));
    TEST_ASSERT_EQUAL(0, c.count(Mavlink::Msg::HOME_POSITION));
    TEST_ASSERT_EQUAL(3, link.heartbeatsSent());

    // HEARTBEAT: квадро ArduPilot, ANGLE — STABILIZE, без ARM — STANDBY
    const Mavlink::Message* hb = c.last(Mavlink::Msg::HEARTBEAT);
    TEST_ASSERT_NOT_NULL(hb);
    TEST_ASSERT_EQUAL_UINT32(mavlink::STABILIZE, hb->u32(0));
    TEST_ASSERT_EQUAL_UINT8(2, hb->u8(4));    // QUADROTOR
    TEST_ASSERT_EQUAL_UINT8(3, hb->u8(5));    // ARDUPILOTMEGA
    TEST_ASSERT_EQUAL_UINT8(1 | 64 | 16, hb->u8(6));
    TEST_ASSERT_EQUAL_UINT8(3, hb->u8(7));

    // ATTITUDE: радианы, рысканье −180…180
    const Mavlink::Message* at = c.last(Mavlink::Msg::ATTITUDE);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f * 0.0174533f, at->f32(4));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -5.0f * 0.0174533f, at->f32(8));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -90.0f * 0.0174533f, at->f32(12));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 90.0f * 0.0174533f, at->f32(24));

    // SYS_STATUS: напряжение, ток, остаток
    const Mavlink::Message* ss = c.last(Mavlink::Msg::SYS_STATUS);
    TEST_ASSERT_EQUAL_UINT16(16400, ss->u16(14));
    TEST_ASSERT_EQUAL_INT16(1250, ss->i16(16));
    TEST_ASSERT_EQUAL_INT8(77, static_cast<int8_t>(ss->u8(30)));
    TEST_ASSERT_TRUE(ss->u32(8) & 0x10000);   // приёмник исправен
    // BATTERY_STATUS: мА·ч
    TEST_ASSERT_EQUAL_INT32(321, static_cast<int32_t>(c.last(Mavlink::Msg::BATTERY_STATUS)->u32(0)));
    // SERVO_OUTPUT_RAW: мотор 1 — 1500 мкс, лишние — 0
    const Mavlink::Message* so = c.last(Mavlink::Msg::SERVO_OUTPUT_RAW);
    TEST_ASSERT_EQUAL_UINT16(1500, so->u16(4));
    TEST_ASSERT_EQUAL_UINT16(1000, so->u16(6));
    TEST_ASSERT_EQUAL_UINT16(0, so->u16(12));
    // RC_CHANNELS: 8 каналов, сила 254
    const Mavlink::Message* rc = c.last(Mavlink::Msg::RC_CHANNELS);
    TEST_ASSERT_EQUAL_UINT16(1500, rc->u16(4));
    TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, rc->u16(4 + 2 * 8));
    TEST_ASSERT_EQUAL_UINT8(8, rc->u8(40));
    TEST_ASSERT_EQUAL_UINT8(254, rc->u8(41));

    // GPS и дом: координаты, высота от старта, дом
    d.gps = d.gpsFix = d.gpsPresent = true;
    d.latitude = 55.751244;
    d.longitude = 37.618423;
    d.altitudeM = 150.0f;
    d.heightM = 12.5f;
    d.satellites = 14;
    d.homeSet = true;
    d.homeLatitude = 55.75;
    d.homeLongitude = 37.61;
    d.homeAltitudeM = 140.0f;
    d.armed = true;
    d.flight = TlmFlight::RESCUE;
    d.motorCount = 6;
    MavCapture g;
    g.pump(link, d, p, 2010, 7100);
    const Mavlink::Message* gp = g.last(Mavlink::Msg::GLOBAL_POSITION_INT);
    TEST_ASSERT_NOT_NULL(gp);
    TEST_ASSERT_EQUAL_INT32(557512440, static_cast<int32_t>(gp->u32(4)));
    TEST_ASSERT_EQUAL_INT32(12500, static_cast<int32_t>(gp->u32(16)));
    TEST_ASSERT_EQUAL_UINT8(3, g.last(Mavlink::Msg::GPS_RAW_INT)->u8(28));
    TEST_ASSERT_EQUAL_UINT8(14, g.last(Mavlink::Msg::GPS_RAW_INT)->u8(29));
    const Mavlink::Message* home = g.last(Mavlink::Msg::HOME_POSITION);
    TEST_ASSERT_NOT_NULL(home);
    TEST_ASSERT_EQUAL_INT32(557500000, static_cast<int32_t>(home->u32(0)));
    // возврат — RTL, AUTO + ARMED, CRITICAL; шесть моторов — гекса
    hb = g.last(Mavlink::Msg::HEARTBEAT);
    TEST_ASSERT_EQUAL_UINT32(mavlink::RTL, hb->u32(0));
    TEST_ASSERT_EQUAL_UINT8(13, hb->u8(4));
    TEST_ASSERT_EQUAL_UINT8(1 | 4 | 16 | 64 | 128, hb->u8(6));
    TEST_ASSERT_EQUAL_UINT8(5, hb->u8(7));

    // режимы ArduCopter
    TEST_ASSERT_EQUAL_UINT32(mavlink::ACRO, mavlink::customMode(TlmFlight::ACRO));
    TEST_ASSERT_EQUAL_UINT32(mavlink::ALT_HOLD, mavlink::customMode(TlmFlight::ALT_HOLD));
    TEST_ASSERT_EQUAL_UINT32(mavlink::POSHOLD, mavlink::customMode(TlmFlight::POS_HOLD));
    TEST_ASSERT_EQUAL_UINT32(mavlink::LAND, mavlink::customMode(TlmFlight::FAILSAFE));
    TEST_ASSERT_EQUAL_UINT32(mavlink::ACRO, mavlink::customMode(TlmFlight::TURTLE));
}

void test_mavlink_copter_room_and_commands()
{
    CopterParams p;
    MavlinkLink link;
    const MavlinkData d = mavQuad();
    link.reset(0);
    // нет места в UART — кадра нет, номер кадра не потерян
    uint8_t frame[MavlinkLink::MAX_FRAME];
    TEST_ASSERT_EQUAL(0, link.next(d, p, 0, frame, 20));
    const size_t n = link.next(d, p, 0, frame, 1024);
    TEST_ASSERT_GREATER_THAN(0, n);
    TEST_ASSERT_EQUAL_UINT8(0, frame[4]);   // первый кадр — номер 0
    MavCapture skip;
    skip.pump(link, d, p, 0, 100);

    // станция: HEARTBEAT GCS — связь есть 3 с
    Mavlink::Payload hb;
    hb.u32(0).u8(6).u8(8).u8(0).u8(0).u8(3);
    mavSend(link, Mavlink::Msg::HEARTBEAT, hb, 1000);
    TEST_ASSERT_TRUE(link.gcsConnected(2000));
    TEST_ASSERT_FALSE(link.gcsConnected(4500));

    // ARM со станции — DENIED и строка
    Mavlink::Payload arm;
    arm.f32(1).f32(0).f32(0).f32(0).f32(0).f32(0).f32(0).u16(mavlink::CMD_COMPONENT_ARM_DISARM).u8(1).u8(1).u8(0);
    mavSend(link, Mavlink::Msg::COMMAND_LONG, arm);
    MavCapture c;
    c.pump(link, d, p, 200, 220);
    const Mavlink::Message* ack = c.last(Mavlink::Msg::COMMAND_ACK);
    TEST_ASSERT_NOT_NULL(ack);
    TEST_ASSERT_EQUAL_UINT16(mavlink::CMD_COMPONENT_ARM_DISARM, ack->u16(0));
    TEST_ASSERT_EQUAL_UINT8(mavlink::RESULT_DENIED, ack->u8(2));
    TEST_ASSERT_EQUAL_UINT8(255, ack->u8(8));
    TEST_ASSERT_TRUE(c.text("only from the transmitter"));

    // смена режима — тоже нет; REQUEST_MESSAGE HOME — принят (дома нет — кадр не придёт)
    Mavlink::Payload mode;
    mode.f32(1).f32(mavlink::POSHOLD).f32(0).f32(0).f32(0).f32(0).f32(0).u16(mavlink::CMD_DO_SET_MODE).u8(1).u8(1).u8(0);
    mavSend(link, Mavlink::Msg::COMMAND_LONG, mode);
    MavCapture m;
    m.pump(link, d, p, 300, 300);
    TEST_ASSERT_EQUAL_UINT8(mavlink::RESULT_DENIED, m.last(Mavlink::Msg::COMMAND_ACK)->u8(2));
    Mavlink::Payload req;
    req.f32(Mavlink::Msg::BATTERY_STATUS).f32(0).f32(0).f32(0).f32(0).f32(0).f32(0)
        .u16(mavlink::CMD_REQUEST_MESSAGE).u8(1).u8(1).u8(0);
    mavSend(link, Mavlink::Msg::COMMAND_LONG, req, 400);
    MavCapture r;
    r.pump(link, d, p, 400, 420);
    TEST_ASSERT_EQUAL_UINT8(mavlink::RESULT_ACCEPTED, r.last(Mavlink::Msg::COMMAND_ACK)->u8(2));
    TEST_ASSERT_EQUAL(1, r.count(Mavlink::Msg::BATTERY_STATUS));
    // чужой системе — не отвечаем
    Mavlink::Payload other;
    other.f32(1).f32(0).f32(0).f32(0).f32(0).f32(0).f32(0).u16(mavlink::CMD_COMPONENT_ARM_DISARM).u8(7).u8(1).u8(0);
    mavSend(link, Mavlink::Msg::COMMAND_LONG, other);
    MavCapture o;
    o.pump(link, d, p, 500, 500);
    TEST_ASSERT_EQUAL(0, o.count(Mavlink::Msg::COMMAND_ACK));

    // миссии: «0 точек»
    Mavlink::Payload ml;
    ml.u8(1).u8(1).u8(0);
    mavSend(link, Mavlink::Msg::MISSION_REQUEST_LIST, ml);
    MavCapture mc;
    mc.pump(link, d, p, 600, 600);
    TEST_ASSERT_NOT_NULL(mc.last(Mavlink::Msg::MISSION_COUNT));
    TEST_ASSERT_EQUAL_UINT16(0, mc.last(Mavlink::Msg::MISSION_COUNT)->u16(0));
}

void test_mavlink_copter_params_read_only()
{
    CopterParams p;
    MavlinkLink link;
    const MavlinkData d = mavQuad();
    link.reset(0);
    MavCapture warm;
    warm.pump(link, d, p, 0, 50);

    // видны настройки с именем до 16 символов, без строк
    const uint16_t count = mavlink::visibleParamCount();
    TEST_ASSERT_GREATER_THAN(100, count);
    TEST_ASSERT_LESS_THAN(PARAM_COUNT, count);
    TEST_ASSERT_TRUE(mavlink::paramVisible(PARAM_P_ROLL));
    TEST_ASSERT_FALSE(mavlink::paramVisible(PARAM_SERIAL_RCDEVICE_UART));   // 20 символов
    TEST_ASSERT_EQUAL(PARAM_P_ROLL, mavlink::paramAt(static_cast<uint16_t>(mavlink::paramIndexOf(PARAM_P_ROLL))));

    // список целиком — между потоками
    Mavlink::Payload list;
    list.u8(1).u8(1);
    mavSend(link, Mavlink::Msg::PARAM_REQUEST_LIST, list);
    MavCapture c;
    c.pump(link, d, p, 100, 100 + 10 * count + 2000);
    TEST_ASSERT_FALSE(link.paramListActive());
    TEST_ASSERT_EQUAL(count, c.count(Mavlink::Msg::PARAM_VALUE));
    // потоки при этом не остановились
    TEST_ASSERT_GREATER_THAN(10, c.count(Mavlink::Msg::ATTITUDE));
    std::set<uint16_t> seen;
    for (const auto& m : c.msgs)
    {
        if (m.msgid != Mavlink::Msg::PARAM_VALUE) continue;
        TEST_ASSERT_EQUAL_UINT16(count, m.u16(4));
        seen.insert(m.u16(6));
    }
    TEST_ASSERT_EQUAL(count, seen.size());

    // чтение по имени: p_roll
    Mavlink::Payload read;
    read.i16(-1).u8(1).u8(1).chars("p_roll", 16);
    mavSend(link, Mavlink::Msg::PARAM_REQUEST_READ, read);
    MavCapture r;
    r.pump(link, d, p, 9000, 9000);
    const Mavlink::Message* pv = r.last(Mavlink::Msg::PARAM_VALUE);
    TEST_ASSERT_NOT_NULL(pv);
    char name[17];
    pv->chars(8, 16, name);
    TEST_ASSERT_EQUAL_STRING("p_roll", name);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, p.value(PARAM_P_ROLL), pv->f32(0));

    // запись — отвергается: ответ прежним значением и строка
    const float before = p.value(PARAM_P_ROLL);
    Mavlink::Payload set;
    set.f32(before + 20).u8(1).u8(1).chars("p_roll", 16).u8(9);
    mavSend(link, Mavlink::Msg::PARAM_SET, set);
    MavCapture s;
    s.pump(link, d, p, 9100, 9120);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, before, s.last(Mavlink::Msg::PARAM_VALUE)->f32(0));
    TEST_ASSERT_TRUE(s.text("read-only"));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, before, p.value(PARAM_P_ROLL));
}

void test_mavlink_copter_events_and_port()
{
    CopterParams p;
    MavlinkLink link;
    MavlinkData d = mavQuad();
    link.reset(0);
    link.observe(d);   // первый снимок — без событий
    MavCapture c0;
    c0.pump(link, d, p, 0, 50);
    TEST_ASSERT_FALSE(c0.text("ARMED"));

    d.armed = true;
    link.observe(d);
    d.flight = TlmFlight::ALT_HOLD;
    link.observe(d);
    d.linkOk = false;
    d.flight = TlmFlight::RESCUE;
    link.observe(d);
    MavCapture c;
    c.pump(link, d, p, 60, 200);
    TEST_ASSERT_TRUE(c.text("ARMED"));
    TEST_ASSERT_TRUE(c.text("Mode ALT HOLD"));
    TEST_ASSERT_TRUE(c.text("RC link lost"));
    TEST_ASSERT_TRUE(c.text("GPS Rescue"));

    d.linkOk = true;
    d.flight = TlmFlight::ANGLE;
    d.battery = BatteryState::WARNING;
    d.returnVerdict = ReturnVerdict::TURN;
    link.observe(d);
    MavCapture b;
    b.pump(link, d, p, 300, 400);
    d.battery = BatteryState::CRITICAL;
    link.observe(d);
    b.pump(link, d, p, 410, 500);
    TEST_ASSERT_TRUE(b.text("RC link restored"));
    TEST_ASSERT_TRUE(b.text("Battery low"));
    TEST_ASSERT_TRUE(b.text("RTH NOW"));
    TEST_ASSERT_TRUE(b.text("Battery critical"));
    // батарея CRIT — датчик «неисправен» в SYS_STATUS
    MavCapture ss;
    ss.pump(link, d, p, 1500, 1600);
    TEST_ASSERT_FALSE(ss.last(Mavlink::Msg::SYS_STATUS)->u32(8) & 0x2000000);

    // скорость: 57600 по умолчанию, вне списка — тоже
    TEST_ASSERT_EQUAL_UINT32(57600, mavlink::baud(p.value(PARAM_MAVLINK_BAUD)));
    TEST_ASSERT_EQUAL_UINT32(115200, mavlink::baud(4));
    TEST_ASSERT_EQUAL_UINT32(57600, mavlink::baud(42));

    // serial: бит 512 — MAVLink, как FUNCTION_TELEMETRY_MAVLINK у BF
    char err[96];
    BoardUarts uarts;
    for (uint8_t n = 1; n <= 6; ++n) uarts.rx[n] = uarts.tx[n] = true;
    PortMap m;
    SerialLineResult r;
    TEST_ASSERT_TRUE(parseSerialLine("3 512 115200 57600 0 115200", uarts, m, r, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(4, m[PortRole::MAVLINK]);
    TEST_ASSERT_EQUAL_UINT32(0, r.ignored);
    TEST_ASSERT_EQUAL_UINT32(SerialFunction::TELEMETRY_MAVLINK, m.functions(4, 0));
    TEST_ASSERT_EQUAL(PARAM_SERIAL_MAVLINK_UART, portParam(PortRole::MAVLINK));
    // без TX станция не получит ответа
    uarts.tx[5] = false;
    TEST_ASSERT_FALSE(parseSerialLine("4 512", uarts, m, r, err, sizeof(err)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_frames_have_expected_motor_counts);
    RUN_TEST(test_frames_are_balanced_and_normalized);
    RUN_TEST(test_quad_x_follows_betaflight_order);
    RUN_TEST(test_props_out_reverses_every_motor);
    RUN_TEST(test_coaxial_pairs_share_an_arm_and_counter_rotate);
    RUN_TEST(test_describe_motor_in_words);
    RUN_TEST(test_mixer_passes_small_commands_unchanged);
    RUN_TEST(test_mixer_airmode_keeps_authority_at_zero_throttle);
    RUN_TEST(test_mixer_cuts_yaw_before_roll_and_pitch);
    RUN_TEST(test_mixer_scales_roll_and_pitch_together);
    RUN_TEST(test_thrust_linearization_and_idle);
    RUN_TEST(test_pt1_reaches_63_percent_in_one_time_constant);
    RUN_TEST(test_pt2_is_minus_3db_at_cutoff);
    RUN_TEST(test_notch_removes_center_and_keeps_low_frequencies);
    RUN_TEST(test_biquad_lowpass);
    RUN_TEST(test_analog_esc_pulses);
    RUN_TEST(test_dshot_frame_and_crc);
    RUN_TEST(test_dshot_telemetry_decoding);
    RUN_TEST(test_dshot_edt_frames);
    RUN_TEST(test_dshot_bit_timing);
    RUN_TEST(test_propulsion_matches_bench_data_for_5_inch);
    RUN_TEST(test_every_catalog_build_gets_a_sane_tune);
    RUN_TEST(test_whoop_warns_about_vibration_alias_at_1khz);
    RUN_TEST(test_bad_builds_get_warnings);
    RUN_TEST(test_slower_esc_protocol_narrows_the_loop);
    RUN_TEST(test_rate_curve);
    RUN_TEST(test_rates_types);
    RUN_TEST(test_throttle_curve);
    RUN_TEST(test_rate_axis_p_and_i);
    RUN_TEST(test_rate_axis_integral_holds_on_ground_and_in_saturation);
    RUN_TEST(test_rate_axis_relaxes_integral_on_large_error);
    RUN_TEST(test_rate_axis_d_max_rises_on_fast_motion);
    RUN_TEST(test_iterm_relax_axes_types_and_inc);
    RUN_TEST(test_iterm_rotation_turns_with_the_frame);
    RUN_TEST(test_iterm_windup_scales_integral);
    RUN_TEST(test_pid_extras_from_params);
    RUN_TEST(test_rate_axis_d_on_measurement_and_feedforward);
    RUN_TEST(test_attitude_starts_from_accelerometer);
    RUN_TEST(test_attitude_integrates_full_flip_and_yaw);
    RUN_TEST(test_attitude_accelerometer_pulls_slowly_and_only_near_1g);
    RUN_TEST(test_attitude_trust_fades_with_gps_accel_or_tilt);
    RUN_TEST(test_attitude_ekf_finds_gyro_bias_on_the_ground);
    RUN_TEST(test_attitude_forgets_bias_after_gyro_recalibration);
    RUN_TEST(test_attitude_ekf_thrust_is_not_gravity_and_gps_acceleration_helps);
    RUN_TEST(test_attitude_ekf_learns_rotor_drag_from_gps_velocity);
    RUN_TEST(test_attitude_ekf_rotor_drag_stands_still_in_hover_and_without_gps);
    RUN_TEST(test_attitude_ekf_learned_drag_keeps_horizon_in_long_tilt_without_gps);
    RUN_TEST(test_attitude_ekf_compass_finds_yaw_bias);
    RUN_TEST(test_attitude_ekf_compass_never_touches_the_horizon);
    RUN_TEST(test_attitude_ekf_compass_interference_is_gated);
    RUN_TEST(test_attitude_ekf_compass_returns_after_long_outage);
    RUN_TEST(test_attitude_ekf_unobservable_states_do_not_drift);
    RUN_TEST(test_attitude_ekf_covariance_stays_valid_in_float);
    RUN_TEST(test_attitude_ekf_saturated_gyro_raises_uncertainty);
    RUN_TEST(test_chirp_sweeps_frequency_and_respects_limits);
    RUN_TEST(test_sysid_fft_finds_a_sine);
    RUN_TEST(test_sysid_recovers_a_known_plant_in_closed_loop);
    RUN_TEST(test_autotune_margins_of_a_reference_loop);
    RUN_TEST(test_autotune_synthesis_on_a_known_plant);
    RUN_TEST(test_vertical_estimator_fuses_baro_and_accel);
    RUN_TEST(test_vertical_estimator_without_baro_learns_bias_on_ground);
    RUN_TEST(test_altitude_controller);
    RUN_TEST(test_notch_centers_follow_rotation_and_blades);
    RUN_TEST(test_gyro_filter_removes_motor_vibration);
    RUN_TEST(test_arm_requires_settling_then_arms_with_switch);
    RUN_TEST(test_arm_blockers);
    RUN_TEST(test_headfree_rotates_sticks_by_heading);
    RUN_TEST(test_fpv_angle_mix_rotates_roll_and_yaw_into_camera_axes);
    RUN_TEST(test_pinio_box_and_config_like_bf);
    RUN_TEST(test_motor_test_only_disarmed_and_times_out);
    RUN_TEST(test_motor_test_sliders_per_motor);
    RUN_TEST(test_motor_music_tracks_notes_by_rpm);
    RUN_TEST(test_motor_music_fast_loop);
    RUN_TEST(test_motor_music_open_loop_without_telemetry);
    RUN_TEST(test_motor_music_in_controller_only_disarmed);
    RUN_TEST(test_motor_tracks_builtin_and_custom_upload);
    RUN_TEST(test_link_loss_on_ground_disarms_and_needs_switch_toggle);
    RUN_TEST(test_arm_block_bits_are_betaflight_flags);
    RUN_TEST(test_small_angle_setting);
    RUN_TEST(test_auto_disarm_on_the_ground);
    RUN_TEST(test_arm_after_failsafe_waits_for_recovery_delay);
    RUN_TEST(test_safety_params_reach_the_controller);
    RUN_TEST(test_mode_names_and_settings);
    RUN_TEST(test_params_table_is_consistent);
    RUN_TEST(test_params_set_get_bounds_and_enums);
    RUN_TEST(test_params_save_refuses_overflow);
    RUN_TEST(test_params_big_diff_survives_reboot);
    RUN_TEST(test_params_survive_flash_and_skip_unknown);
    RUN_TEST(test_params_attitude_drag_is_learned_saved_and_restored);
    RUN_TEST(test_pid_in_betaflight_units);
    RUN_TEST(test_betaflight_source_takes_bf_45_defaults);
    RUN_TEST(test_simplified_pid_sliders_scale_gains_and_margin);
    RUN_TEST(test_cli_warns_when_gain_margin_is_low);
    RUN_TEST(test_simplified_filter_sliders_scale_cutoffs);
    RUN_TEST(test_profiles_are_independent_and_switch_on_the_fly);
    RUN_TEST(test_pidsum_limit_per_axis);
    RUN_TEST(test_anti_gravity_boosts_i_and_p_on_throttle_punch);
    RUN_TEST(test_throttle_boost_adds_the_fast_part_of_the_stick);
    RUN_TEST(test_tpa_modes_like_betaflight);
    RUN_TEST(test_tpa_low_until_takeoff_or_always);
    RUN_TEST(test_feedforward_transition_softens_center);
    RUN_TEST(test_feedforward_averaging_smooths_frame_steps);
    RUN_TEST(test_feedforward_smooth_factor);
    RUN_TEST(test_feedforward_jitter_factor);
    RUN_TEST(test_feedforward_boost);
    RUN_TEST(test_feedforward_touches_only_the_stick_part);
    RUN_TEST(test_feedforward_params);
    RUN_TEST(test_feedforward_max_rate_limit);
    RUN_TEST(test_yaw_lowpass_hz);
    RUN_TEST(test_integrated_yaw);
    RUN_TEST(test_absolute_control);
    RUN_TEST(test_thrust_linear_and_motor_output_limit);
    RUN_TEST(test_mixer_types_legacy_linear_dynamic);
    RUN_TEST(test_mixer_ez_landing);
    RUN_TEST(test_dynamic_idle_params_and_limits);
    RUN_TEST(test_launch_control_states);
    RUN_TEST(test_launch_control_setpoints);
    RUN_TEST(test_launch_control_in_controller);
    RUN_TEST(test_cli_set_get_diff_save_and_paste);
    RUN_TEST(test_rc_map_and_rxrange);
    RUN_TEST(test_rx_input_modes_like_betaflight);
    RUN_TEST(test_rx_input_logic_linked_map_and_rxrange);
    RUN_TEST(test_rc_tables_survive_flash);
    RUN_TEST(test_copter_description_is_params);
    RUN_TEST(test_cli_aux_map_rxrange_and_diff);
    RUN_TEST(test_ibus_telemetry_answers_poll);
    RUN_TEST(test_smartport_telemetry_answers_poll);
    RUN_TEST(test_fport_telemetry_reply_frame);
    RUN_TEST(test_fport_msp_request_and_chunked_reply);
    RUN_TEST(test_srxl2_telemetry_sensors_and_params);
    RUN_TEST(test_cli_serial_ports_like_betaflight);
    RUN_TEST(test_rxfail_table_like_betaflight);
    RUN_TEST(test_rx_input_rxfail_values);
    RUN_TEST(test_cli_rxfail_and_diff);
    RUN_TEST(test_msp_frames_v1_v2);
    RUN_TEST(test_msp_identity_and_status);
    RUN_TEST(test_msp_settings_roundtrip);
    RUN_TEST(test_msp_set_motor);
    RUN_TEST(test_angle_horizon_trainer_params);
    RUN_TEST(test_battery_detects_cells_on_plug_in);
    RUN_TEST(test_acro_trainer_box);
    RUN_TEST(test_gps_rescue_logic);
    RUN_TEST(test_gps_rescue_params);
    RUN_TEST(test_training_limits_params_and_logic);
    RUN_TEST(test_geofence_params_logic_and_osd);
    RUN_TEST(test_geofence_polygon_zones);
    RUN_TEST(test_rescue_trail_record_thin_cut);
    RUN_TEST(test_gps_rescue_trail_under_canopy);
    RUN_TEST(test_cli_pastes_betaflight_diff);
    RUN_TEST(test_vbat_sag_compensation_percent);
    RUN_TEST(test_battery_voltage_current_and_mah);
    RUN_TEST(test_battery_resistance_from_sag);
    RUN_TEST(test_battery_monitor_resistance_resets_on_new_pack);
    RUN_TEST(test_battery_warning_critical_hysteresis_and_sag);
    RUN_TEST(test_battery_chemistry_params);
    RUN_TEST(test_esc_guard_overload);
    RUN_TEST(test_esc_guard_params_and_osd);
    RUN_TEST(test_current_limit);
    RUN_TEST(test_vtx_heat_watch);
    RUN_TEST(test_battery_betaflight_settings);
    RUN_TEST(test_battery_params_like_betaflight);
    RUN_TEST(test_throttle_limit_scales_stick_throttle);
    RUN_TEST(test_vtx_band_table_is_this_transmitter);
    RUN_TEST(test_vtx_smartaudio_21_power_cap_and_pit);
    RUN_TEST(test_vtx_smartaudio_v1_and_echo_on_the_wire);
    RUN_TEST(test_vtx_auto_finds_tramp_and_offline_without_vtx);
    RUN_TEST(test_vtx_ranges_from_switches);
    RUN_TEST(test_cli_vtx_and_params);
    RUN_TEST(test_adjrange_table_parse_and_store);
    RUN_TEST(test_adjrange_step_absolute_and_profiles);
    RUN_TEST(test_cli_adjrange_diff_and_flash);
    RUN_TEST(test_gps_home_distance_and_direction);
    RUN_TEST(test_gps_last_good_point);
    RUN_TEST(test_osd_coordinates_after_fix_lost);
    RUN_TEST(test_crsf_telemetry_frames);
    RUN_TEST(test_rssi_sources);
    RUN_TEST(test_rc_smoothing_cutoff_follows_frame_rate);
    RUN_TEST(test_deadband_zeroes_center_and_keeps_full_stick);
    RUN_TEST(test_osd_arrows_and_warnings);
    RUN_TEST(test_osd_screen_layout);
    RUN_TEST(test_osd_layout_from_bf_positions);
    RUN_TEST(test_osd_horizon_timer_and_esc);
    RUN_TEST(test_osd_stats_after_flight);
    RUN_TEST(test_osd_chip_driver);
    RUN_TEST(test_beeper_events_and_alarms);
    RUN_TEST(test_turtle_mix_picks_side);
    RUN_TEST(test_dshot_command_queue);
    RUN_TEST(test_turtle_mode_arms_upside_down);
    RUN_TEST(test_dshotprog_cli_and_msp);
    RUN_TEST(test_beeper_conditions_like_betaflight);
    RUN_TEST(test_dshot_beacon_timing);
    RUN_TEST(test_dshot_tone_lanes_polyphony);
    RUN_TEST(test_melody_rtttl_parse);
    RUN_TEST(test_melody_player_switch_arm_and_motors);
    RUN_TEST(test_melody_param_cli_and_storage);
    RUN_TEST(test_stick_commands_like_betaflight);
    RUN_TEST(test_stick_arming_without_arm_switch);
    RUN_TEST(test_cli_beeper_and_beacon);
    RUN_TEST(test_msp_beeper_config);
    RUN_TEST(test_msp_rx_config_provider_uses_bf_numbers);
    RUN_TEST(test_crsf_msp_from_radio);
    RUN_TEST(test_ghst_telemetry_frames);
    RUN_TEST(test_ghst_msp_from_radio);
    RUN_TEST(test_crsf_msp_param_by_name_and_tx_model);
    RUN_TEST(test_osd_menu_by_sticks);
    RUN_TEST(test_osd_menu_autopilot_page);
    RUN_TEST(test_filter_chain_like_betaflight);
    RUN_TEST(test_gyro_spectrum_finds_vibration_peak);
    RUN_TEST(test_dyn_notch_cuts_unmodelled_vibration);
    RUN_TEST(test_rpm_filter_weights_and_fade);
    RUN_TEST(test_esc_protocol_idle_and_motor_order_params);
    RUN_TEST(test_imu_align_params_text_and_settings);
    RUN_TEST(test_imu_align_rotates_board_to_frame);
    RUN_TEST(test_acc_zero_calibrator);
    RUN_TEST(test_controller_applies_board_alignment);
    RUN_TEST(test_mahony_integral_removes_gyro_bias);
    RUN_TEST(test_msp_board_alignment_and_acc_calibration);
    RUN_TEST(test_msp_bf_configurator_connects);
    RUN_TEST(test_mount_calibration_missing_rule);
    RUN_TEST(test_rpm_filter_per_motor);
    RUN_TEST(test_dyn_notch_and_rpm_filter_params);
    RUN_TEST(test_msp_filter_config_dyn_notch_and_rpm);
    RUN_TEST(test_displayport_frames_on_the_wire);
    RUN_TEST(test_displayport_shows_the_same_screen_in_goggles);
    RUN_TEST(test_displayport_strings_and_adjust);
    RUN_TEST(test_osd_route_chip_goggles_and_canvas);
    RUN_TEST(test_osd_big_canvas_and_chip);
    RUN_TEST(test_msp_port_answers_goggles_and_never_tears_frames);
    RUN_TEST(test_msp_port_queue_and_rx_budget);
    RUN_TEST(test_msp_from_goggles_canvas_gps_and_safety);
    RUN_TEST(test_msp_osd_config_for_dji_and_configurator);
    RUN_TEST(test_msp_adjustment_ranges);
    RUN_TEST(test_msp_vtx_follows_the_request);
    RUN_TEST(test_osd_output_params);
    RUN_TEST(test_position_estimator_compensates_gps_delay);
    RUN_TEST(test_position_estimator_gps_loss_and_quality);
    RUN_TEST(test_position_estimator_learns_heading_from_flight);
    RUN_TEST(test_position_estimator_rejects_lying_compass);
    RUN_TEST(test_position_hold_checks_and_stick_directions);
    RUN_TEST(test_declination_from_gps);
    RUN_TEST(test_compass_alignment_tilt_and_trust);
    RUN_TEST(test_poshold_althold_params_modes_and_osd);
    RUN_TEST(test_altitude_controller_brakes_then_holds_and_limits_throttle);
    RUN_TEST(test_gyro_select_modes_and_fallback);
    RUN_TEST(test_gyro_select_agreement_gates_second);
    RUN_TEST(test_gyro_stuck_detector);
    RUN_TEST(test_gps_integrity_honest_flight);
    RUN_TEST(test_gps_integrity_jump_latches_until_landed);
    RUN_TEST(test_gps_integrity_jam_then_spoof);
    RUN_TEST(test_gps_integrity_velocity_drift);
    RUN_TEST(test_gps_integrity_wind_altitude_receiver);
    RUN_TEST(test_gps_integrity_params_and_osd);
    RUN_TEST(test_dead_reckon_home_unit);
    RUN_TEST(test_dead_reckon_params_and_osd);
    RUN_TEST(test_gyro_hardware_lpf_delay_in_loop_model);
    RUN_TEST(test_esc_sensor_frame_crc_and_resync);
    RUN_TEST(test_esc_sensor_polls_motors_in_turn);
    RUN_TEST(test_battery_from_esc_sensor);
    RUN_TEST(test_esc4way_crc_hello_and_modes);
    RUN_TEST(test_esc4way_session_silabs);
    RUN_TEST(test_esc4way_errors);
    RUN_TEST(test_esc4way_arm_and_atmel);
    RUN_TEST(test_msp_set_passthrough);
    RUN_TEST(test_led_parse_format_like_bf);
    RUN_TEST(test_led_hsv_like_bf);
    RUN_TEST(test_led_render_status);
    RUN_TEST(test_led_overlays_and_profiles);
    RUN_TEST(test_led_ws2812_encode);
    RUN_TEST(test_camera_pwm_keys_like_bf);
    RUN_TEST(test_camera_rcdevice_handshake);
    RUN_TEST(test_camera_rcdevice_boxes);
    RUN_TEST(test_camera_rcdevice_five_key_menu);
    RUN_TEST(test_camera_params_boxes_cli);
    RUN_TEST(test_cli_led_diff_and_flash);
    RUN_TEST(test_flight_wear_vibration_and_esc_temperature);
    RUN_TEST(test_return_budget_calm_and_unknown);
    RUN_TEST(test_return_budget_wind);
    RUN_TEST(test_return_budget_turn_and_hysteresis);
    RUN_TEST(test_return_budget_voltage_sag);
    RUN_TEST(test_return_budget_osd_crsf_params);
    RUN_TEST(test_return_budget_flight_log_and_stats);
    RUN_TEST(test_mavlink_copter_streams);
    RUN_TEST(test_mavlink_copter_room_and_commands);
    RUN_TEST(test_mavlink_copter_params_read_only);
    RUN_TEST(test_mavlink_copter_events_and_port);
    return UNITY_END();
}
