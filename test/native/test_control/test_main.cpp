// ============================================================
// CONTROL: закрылки, микшер (знаки, реверс, флапероны), газ, ARM
// (автомат тумблера и проверки датчиков режима), таблица выходов.
//
// Запуск: pio test -e native -f native/test_control
// ============================================================

#include <Arduino.h>
#include <unity.h>

#include "autopilot/Autopilot.h"
#include "control/ArmingManager.h"
#include "control/BatteryMonitor.h"
#include "control/Beeper.h"
#include "control/BatteryMonitor.h"
#include "control/Beeper.h"
#include "control/ControlCommand.h"
#include "control/ControlMixer.h"
#include "control/EscSignal.h"
#include "control/FlapsController.h"
#include "control/FlightOutputState.h"
#include "control/FlightOutputs.h"
#include "control/LightController.h"
#include "control/PyroController.h"
#include "control/MotorReverse.h"
#include "control/ThrottleManager.h"
#include "rc/RcChannelState.h"
#include "helpers/TestSupport.h"

void setUp() { resetWorld(); }
void tearDown() {}

static RcChannelState rcWith(uint8_t channel, uint16_t value)
{
    RcChannelState rc;
    rc.set(channel, value);
    return rc;
}

// ------------------------------------------------------------
// Структуры данных
// ------------------------------------------------------------

void test_command_and_output_state_defaults()
{
    const ControlCommand command;
    TEST_ASSERT_EQUAL_INT16(0, command.roll);
    TEST_ASSERT_EQUAL_INT16(0, command.pitch);
    TEST_ASSERT_EQUAL_INT16(0, command.yaw);
    TEST_ASSERT_EQUAL_INT16(0, command.flaps);

    const FlightOutputState state;
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.aileronLeft);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.aileronRight);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.elevator);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.rudder);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_MIN, state.throttle);
}

// ------------------------------------------------------------
// FlapsController
// ------------------------------------------------------------

void test_flaps_first_call_jumps_to_target()
{
    FlapsController deployedAtBoot;
    TEST_ASSERT_EQUAL_INT16(Config::FLAPS_DEPLOYED_US, deployedAtBoot.update(Config::FLAPS_DEPLOYED_US, 5000));

    FlapsController retractedAtBoot;
    TEST_ASSERT_EQUAL_INT16(0, retractedAtBoot.update(0, 5000));
}

void test_flaps_move_at_limited_rate()
{
    FlapsController flaps;
    flaps.update(0, 0);

    // Полный ход за FLAPS_TRANSITION_MS: за 100 мс — десятая часть.
    uint32_t now = 0;
    for (int i = 0; i < 10; ++i)
    {
        now += 10;
        flaps.update(Config::FLAPS_DEPLOYED_US, now);
    }
    TEST_ASSERT_INT16_WITHIN(1, Config::FLAPS_DEPLOYED_US / 10, flaps.getPosition());

    for (int i = 0; i < 200; ++i)
    {
        now += 10;
        flaps.update(Config::FLAPS_DEPLOYED_US, now);
    }
    TEST_ASSERT_EQUAL_INT16(Config::FLAPS_DEPLOYED_US, flaps.getPosition());   // не дальше цели

    now += 10;
    flaps.update(0, now);
    TEST_ASSERT_LESS_THAN_INT16(Config::FLAPS_DEPLOYED_US, flaps.getPosition());
}

void test_flaps_do_not_jump_after_long_pause()
{
    FlapsController flaps;
    flaps.update(0, 0);
    // 10 с без вызовов (калибровка из консоли) — один шаг не больше 20 мс хода.
    const int16_t position = flaps.update(Config::FLAPS_DEPLOYED_US, 10000);
    TEST_ASSERT_INT16_WITHIN(1, Config::FLAPS_DEPLOYED_US * 20 / Config::FLAPS_TRANSITION_MS, position);
}

// ------------------------------------------------------------
// ControlMixer
// ------------------------------------------------------------

void test_sticks_to_command_signs()
{
    ControlMixer mixer;

    ControlCommand c = mixer.fromSticks(rcWith(Channels::AILERON, 2000));
    TEST_ASSERT_EQUAL_INT16(500, c.roll);          // стик вправо — крен вправо

    c = mixer.fromSticks(rcWith(Channels::ELEVATOR, 2000));
    TEST_ASSERT_EQUAL_INT16(-500, c.pitch);        // от себя — нос вниз

    c = mixer.fromSticks(rcWith(Channels::RUDDER, 1000));
    TEST_ASSERT_EQUAL_INT16(-Config::RUDDER_MAX_US, c.yaw);   // влево — нос влево

    c = mixer.fromSticks(RcChannelState());
    TEST_ASSERT_EQUAL_INT16(0, c.roll);
    TEST_ASSERT_EQUAL_INT16(0, c.pitch);
    TEST_ASSERT_EQUAL_INT16(0, c.yaw);
    TEST_ASSERT_EQUAL_INT16(0, c.flaps);
}

void test_mixer_moves_flaps_smoothly_to_any_target()
{
    ControlMixer mixer;
    TEST_ASSERT_EQUAL_INT16(0, mixer.updateFlaps(0, 0));   // включение — убраны

    uint32_t now = 0;
    int16_t flaps = 0;
    for (int i = 0; i < 150; ++i)
    {
        now += 10;
        flaps = mixer.updateFlaps(Config::FLAPS_DEPLOYED_US, now);
    }
    TEST_ASSERT_EQUAL_INT16(Config::FLAPS_DEPLOYED_US, flaps);
    TEST_ASSERT_EQUAL_INT16(Config::FLAPS_DEPLOYED_US, mixer.getFlaps());

    // Воздушный тормоз — цель ниже нуля: элероны вверх, тот же темп.
    for (int i = 0; i < 300; ++i)
    {
        now += 10;
        flaps = mixer.updateFlaps(-Config::AIRBRAKE_US, now);
    }
    TEST_ASSERT_EQUAL_INT16(-Config::AIRBRAKE_US, flaps);

    ControlCommand c;
    c.flaps = flaps;
    const FlightOutputState out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_LEFT_REVERSED ? 1500 + Config::AIRBRAKE_US : 1500 - Config::AIRBRAKE_US,
                             out.aileronLeft);   // левый вверх
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_RIGHT_REVERSED ? 1500 + Config::AIRBRAKE_US : 1500 - Config::AIRBRAKE_US,
                             out.aileronRight);  // и правый вверх
}

void test_mix_applies_physical_signs_and_servo_reversal()
{
    ControlMixer mixer;
    ControlCommand c;

    c.roll = 200;   // крен вправо: левый элерон вниз, правый вверх
    FlightOutputState out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_LEFT_REVERSED ? 1300 : 1700, out.aileronLeft);
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_RIGHT_REVERSED ? 1700 : 1300, out.aileronRight);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, out.elevator);

    c = ControlCommand();
    c.pitch = 100;  // руль высоты реверсирован в Config
    out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::ELEVATOR_REVERSED ? 1400 : 1600, out.elevator);

    c = ControlCommand();
    c.yaw = -300;
    out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::RUDDER_REVERSED ? 1800 : 1200, out.rudder);
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_MIN, out.throttle);   // газ микшер не трогает
}

void test_mix_clamps_commands_and_outputs()
{
    ControlMixer mixer;
    ControlCommand c;
    c.roll = 900;
    c.pitch = -900;
    c.yaw = 900;
    const FlightOutputState out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_LEFT_REVERSED ? 1000 : 2000, out.aileronLeft);
    TEST_ASSERT_EQUAL_UINT16(Config::ELEVATOR_REVERSED ? 2000 : 1000, out.elevator);
    // Руль направления упирается в свой ход (на той же серве — колесо).
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER + (Config::RUDDER_REVERSED ? -Config::RUDDER_MAX_US : Config::RUDDER_MAX_US),
                             out.rudder);
}

// Флапероны: при полном крене опускающийся элерон упирается в край,
// а поднимающийся продолжает — дифференциал элеронов.
void test_flaperons_add_roll_on_top_of_flaps()
{
    // Импульс для "задняя кромка вниз на down мкс" с учётом реверса серво.
    auto pwm = [](int32_t down, bool reversed) {
        return static_cast<uint16_t>(constrain(1500 + (reversed ? -down : down), 1000, 2000));
    };

    ControlMixer mixer;
    ControlCommand c;
    c.flaps = Config::FLAPS_DEPLOYED_US;
    FlightOutputState out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(pwm(Config::FLAPS_DEPLOYED_US, Config::AILERON_LEFT_REVERSED), out.aileronLeft);
    TEST_ASSERT_EQUAL_UINT16(pwm(Config::FLAPS_DEPLOYED_US, Config::AILERON_RIGHT_REVERSED), out.aileronRight);

    c.roll = 500;
    out = mixer.mix(c);
    TEST_ASSERT_EQUAL_UINT16(Config::AILERON_LEFT_REVERSED ? 1000 : 2000, out.aileronLeft);   // упор
    TEST_ASSERT_EQUAL_UINT16(pwm(Config::FLAPS_DEPLOYED_US - 500, Config::AILERON_RIGHT_REVERSED), out.aileronRight);
}

// ------------------------------------------------------------
// ThrottleManager
// ------------------------------------------------------------

void test_throttle_passes_clamped_stick_or_failsafe()
{
    ThrottleManager throttle;
    TEST_ASSERT_EQUAL_UINT16(1400, throttle.update(rcWith(Channels::THROTTLE, 1400), false));
    TEST_ASSERT_EQUAL_UINT16(2000, throttle.update(rcWith(Channels::THROTTLE, 2100), false));
    TEST_ASSERT_EQUAL_UINT16(Config::FAILSAFE_THROTTLE, throttle.update(rcWith(Channels::THROTTLE, 1800), true));
}

// ------------------------------------------------------------
// ArmingManager
// ------------------------------------------------------------

static RcChannelState armRc(bool switchOn, uint16_t throttle = 1000)
{
    RcChannelState rc;
    rc.set(Channels::ARM, switchOn ? 2000 : 1000);
    rc.set(Channels::THROTTLE, throttle);
    return rc;
}

void test_switch_on_at_boot_does_not_arm()
{
    ArmingManager arming;
    arming.update(armRc(true), false);
    TEST_ASSERT_FALSE(arming.isArmed());

    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());
    TEST_ASSERT_NULL(arming.getLastRefusalReason());
    TEST_ASSERT_TRUE(contains(takeSerial(), "ArmingManager: ARM"));
}

void test_disarm_immediately_when_switch_off()
{
    ArmingManager arming;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());

    arming.update(armRc(false, 1800), false);   // газ не важен для DISARM
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_TRUE(contains(takeSerial(), "DISARM"));
}

void test_throttle_up_refuses_and_needs_new_off_on_cycle()
{
    ArmingManager arming;
    arming.update(armRc(false), false);
    arming.update(armRc(true, 1500), false);
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_EQUAL_STRING("газ не на минимуме", arming.getLastRefusalReason());

    // Газ убрали, тумблер не трогали — ARM не происходит.
    arming.update(armRc(true, 1000), false);
    TEST_ASSERT_FALSE(arming.isArmed());

    arming.update(armRc(false), false);
    TEST_ASSERT_NULL(arming.getLastRefusalReason());
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());
}

void test_link_loss_neither_arms_nor_disarms()
{
    ArmingManager arming;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());

    arming.update(armRc(false), true);   // failsafe-кадр — тумблер не читается
    TEST_ASSERT_TRUE(arming.isArmed());
}

void test_stabilized_modes_require_responding_imu_without_preflight_problem()
{
    FakeImu imu;
    FakeBaro baro;
    Autopilot autopilot(&imu, &baro);
    ArmingManager arming(&autopilot);

    autopilot.setMode(MODE_STABILIZE);
    imu.available = false;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_TRUE(contains(arming.getLastRefusalReason(), "IMU не отвечает"));

    imu.available = true;
    imu.preflightProblem = "IMU: самолёт двигали";
    arming.update(armRc(false), false);
    autopilot.setMode(MODE_AUTO_TAKEOFF);
    arming.update(armRc(true), false);
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_EQUAL_STRING("IMU: самолёт двигали", arming.getLastRefusalReason());

    // Хвостовое колесо: автовзлёту нужна калибровка шасси (стоянка).
    imu.preflightProblem = nullptr;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_TRUE(contains(arming.getLastRefusalReason(), "нет калибровки шасси"));

    imu.park(10.0f);
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());

    // Носовому колесу калибровка не обязательна.
    FakeImu noseImu;
    Autopilot nose(&noseImu, &baro);
    nose.setLandingGear(Config::LandingGear::NOSE_WHEEL);
    nose.setMode(MODE_AUTO_TAKEOFF);
    ArmingManager noseArming(&nose);
    noseArming.update(armRc(false), false);
    noseArming.update(armRc(true), false);
    TEST_ASSERT_TRUE(noseArming.isArmed());
}

void test_alt_hold_requires_barometer_and_manual_needs_nothing()
{
    FakeImu imu;
    FakeBaro baro;
    Autopilot autopilot(&imu, &baro);
    ArmingManager arming(&autopilot);

    autopilot.setMode(MODE_ALT_HOLD);
    baro.available = false;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_TRUE(contains(arming.getLastRefusalReason(), "барометр"));

    // MANUAL армится без единого рабочего датчика.
    imu.available = false;
    autopilot.setMode(MODE_MANUAL);
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());
}

void test_sensors_absent_from_build_do_not_block_arming()
{
    Autopilot autopilot;   // без датчиков
    ArmingManager arming(&autopilot);
    autopilot.setMode(MODE_STABILIZE);
    arming.update(armRc(false), false);
    arming.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming.isArmed());

    Autopilot altHold;
    altHold.setMode(MODE_ALT_HOLD);
    ArmingManager arming2(&altHold);
    arming2.update(armRc(false), false);
    arming2.update(armRc(true), false);
    TEST_ASSERT_TRUE(arming2.isArmed());
}

// ------------------------------------------------------------
// FlightOutputs
// ------------------------------------------------------------

void test_output_table_matches_servo_channels()
{
    TEST_ASSERT_EQUAL_STRING("aileronLeft", FlightOutputs::outputInfo(ServoChannel::AILERON_LEFT).key);
    TEST_ASSERT_EQUAL_STRING("aileronRight", FlightOutputs::outputInfo(ServoChannel::AILERON_RIGHT).key);
    TEST_ASSERT_EQUAL_STRING("elevator", FlightOutputs::outputInfo(ServoChannel::ELEVATOR).key);
    TEST_ASSERT_EQUAL_STRING("esc", FlightOutputs::outputInfo(ServoChannel::ESC).key);
    TEST_ASSERT_EQUAL_STRING("rudder", FlightOutputs::outputInfo(ServoChannel::RUDDER).key);
    TEST_ASSERT_FALSE(FlightOutputs::outputInfo(ServoChannel::RUDDER).required);
    TEST_ASSERT_EQUAL_STRING("aux1", FlightOutputs::outputInfo(ServoChannel::AUX1).key);
    TEST_ASSERT_EQUAL_STRING("aux2", FlightOutputs::outputInfo(ServoChannel::AUX2).key);
    TEST_ASSERT_FALSE(FlightOutputs::outputInfo(ServoChannel::AUX1).required);
    TEST_ASSERT_FALSE(FlightOutputs::outputInfo(ServoChannel::AUX2).required);

    FlightOutputState s;
    s.aileronLeft = 1001;
    s.aileronRight = 1002;
    s.elevator = 1003;
    s.throttle = 1004;
    s.rudder = 1005;
    s.aux1 = 1006;
    s.aux2 = 1007;
    for (uint8_t ch = 0; ch < ServoChannel::COUNT; ++ch)
    {
        // У ESC — импульс регулятора, а не газ (двунаправленный: 1500 = стоп).
        const uint16_t expected = ch == ServoChannel::ESC ? escUs(1001 + ch) : 1001 + ch;
        TEST_ASSERT_EQUAL_UINT16(expected, FlightOutputs::valueOf(s, ch));
    }
}

void test_outputs_begin_attaches_all_and_reports_required()
{
    FakeBoard board;
    FlightOutputs outputs(board);
    TEST_ASSERT_TRUE(outputs.begin());
    for (uint8_t ch = 0; ch < ServoChannel::COUNT; ++ch)
    {
        TEST_ASSERT_TRUE(outputs.isAttached(ch));
        TEST_ASSERT_EQUAL_UINT16(Config::PWM_MIN, board.servos[ch].minUs);
        TEST_ASSERT_EQUAL_UINT16(Config::PWM_MAX, board.servos[ch].maxUs);
    }
    TEST_ASSERT_FALSE(outputs.isAttached(ServoChannel::COUNT));
    TEST_ASSERT_TRUE(contains(takeSerial(), "aileronLeft(GPIO4)=OK"));

    // Необязательный руль направления не мешает, обязательный ESC — да.
    FakeBoard noRudder;
    noRudder.servos[ServoChannel::RUDDER].attachResult = false;
    FlightOutputs outputs2(noRudder);
    TEST_ASSERT_TRUE(outputs2.begin());

    FakeBoard noEsc;
    noEsc.servos[ServoChannel::ESC].attachResult = false;
    FlightOutputs outputs3(noEsc);
    TEST_ASSERT_FALSE(outputs3.begin());
    TEST_ASSERT_TRUE(contains(takeSerial(), "esc(GPIO7)=FAIL"));
}

void test_outputs_write_and_failsafe()
{
    FakeBoard board;
    FlightOutputs outputs(board);
    outputs.begin();

    FlightOutputState s;
    s.aileronLeft = 1100;
    s.throttle = 1600;
    outputs.write(s);
    TEST_ASSERT_EQUAL_UINT16(1100, board.servos[ServoChannel::AILERON_LEFT].lastUs);
    TEST_ASSERT_EQUAL_UINT16(escUs(1600), board.servos[ServoChannel::ESC].lastUs);
    TEST_ASSERT_EQUAL_UINT16(1600, outputs.getLastState().throttle);

    s.motorReverse = true;   // тот же газ назад: 1500 - 60% от 500 (с MOTOR_REVERSED — вперёд)
    outputs.write(s);
    TEST_ASSERT_EQUAL_UINT16(Config::MOTOR_REVERSED ? 1800 : 1200, board.servos[ServoChannel::ESC].lastUs);

    outputs.setFailsafe();
    TEST_ASSERT_EQUAL_UINT16(Config::FAILSAFE_AILERON, board.servos[ServoChannel::AILERON_LEFT].lastUs);
    TEST_ASSERT_EQUAL_UINT16(Config::FAILSAFE_AILERON, board.servos[ServoChannel::AILERON_RIGHT].lastUs);
    TEST_ASSERT_EQUAL_UINT16(Config::FAILSAFE_ELEVATOR, board.servos[ServoChannel::ELEVATOR].lastUs);
    TEST_ASSERT_EQUAL_UINT16(Config::FAILSAFE_RUDDER, board.servos[ServoChannel::RUDDER].lastUs);
    TEST_ASSERT_EQUAL_UINT16(escUs(Config::FAILSAFE_THROTTLE), board.servos[ServoChannel::ESC].lastUs);
}

void test_pulse_self_test_reports_match_mismatch_and_missing()
{
    FakeBoard board;
    FlightOutputs outputs(board);
    outputs.begin();
    outputs.setFailsafe();
    takeSerial();

    board.servos[ServoChannel::AILERON_LEFT].pulse = 1505;   // в допуске ±15
    board.servos[ServoChannel::AILERON_RIGHT].pulse = 1000;  // провод не туда
    board.servos[ServoChannel::ELEVATOR].pulse = -1;         // нет импульса
    board.servos[ServoChannel::ESC].pulse = 1000;
    board.servos[ServoChannel::RUDDER].pulse = 1500;
    outputs.printPulseSelfTest();

    const std::string log = takeSerial();
    TEST_ASSERT_TRUE(contains(log, "элерон L GPIO4: 1505 / 1500  OK"));
    TEST_ASSERT_TRUE(contains(log, "элерон R GPIO5: 1000 / 1500  НЕ СОВПАДАЕТ"));
    TEST_ASSERT_TRUE(contains(log, "руль выс GPIO6: нет импульса / 1500  НЕ СОВПАДАЕТ"));
}

// ------------------------------------------------------------
// ESC: газ -> импульс, реверс
// ------------------------------------------------------------

void test_esc_signal_bidirectional_mapping()
{
    TEST_ASSERT_TRUE(Config::ESC_BIDIRECTIONAL);   // основной ESC — BLHeli 80A в 3D
    TEST_ASSERT_EQUAL_UINT16(1500, EscSignal::stopUs());
    TEST_ASSERT_EQUAL_UINT16(1500, EscSignal::pulseUs(1000, false));
    TEST_ASSERT_EQUAL_UINT16(1500, EscSignal::pulseUs(1000, true));
    // направление «вперёд» на пине — с учётом MOTOR_REVERSED (здесь — явно false)
    TEST_ASSERT_EQUAL_UINT16(1750, EscSignal::pulseUs(1500, false, false));
    TEST_ASSERT_EQUAL_UINT16(2000, EscSignal::pulseUs(2000, false, false));
    TEST_ASSERT_EQUAL_UINT16(1250, EscSignal::pulseUs(1500, true, false));
    TEST_ASSERT_EQUAL_UINT16(1000, EscSignal::pulseUs(2000, true, false));
    TEST_ASSERT_EQUAL_UINT16(1250, EscSignal::pulseUs(1500, false, true));   // MOTOR_REVERSED
    // Вне диапазона — обрезается, а не переворачивается.
    TEST_ASSERT_EQUAL_UINT16(1500, EscSignal::pulseUs(900, true, false));
    TEST_ASSERT_EQUAL_UINT16(2000, EscSignal::pulseUs(2100, false, false));
}

void test_motor_reverse_changes_only_when_disarmed_and_blocks_arm_while_settling()
{
    MotorReverse reverse;
    TEST_ASSERT_FALSE(reverse.isReversed());
    TEST_ASSERT_NULL(reverse.armBlockReason(0));   // при включении ничего не ждём

    reverse.update(true, true, 100);               // ARM — тумблер не действует
    TEST_ASSERT_FALSE(reverse.isReversed());
    TEST_ASSERT_TRUE(reverse.isPending());
    TEST_ASSERT_TRUE(contains(takeSerial(), "реверс НЕ переключён"));
    reverse.update(true, true, 102);               // предупреждение — один раз
    TEST_ASSERT_EQUAL_STRING("", takeSerial().c_str());

    reverse.update(true, false, 1000);             // DISARM — переключается
    TEST_ASSERT_TRUE(reverse.isReversed());
    TEST_ASSERT_FALSE(reverse.isPending());
    if (Config::REVERSE_SETTLE_MS > 0)
    {
        TEST_ASSERT_NOT_NULL(reverse.armBlockReason(1000));
        TEST_ASSERT_NOT_NULL(reverse.armBlockReason(1000 + Config::REVERSE_SETTLE_MS - 1));
    }
    TEST_ASSERT_NULL(reverse.armBlockReason(1000 + Config::REVERSE_SETTLE_MS));   // 0 — паузы нет вовсе

    reverse.update(false, true, 5000);             // и обратно — тоже только без ARM
    TEST_ASSERT_TRUE(reverse.isReversed());
    reverse.update(true, true, 5002);              // тумблер вернули — ждать нечего
    TEST_ASSERT_FALSE(reverse.isPending());
    takeSerial();
}

void test_arming_refuses_with_external_block_reason()
{
    ArmingManager arming;
    arming.update(armRc(false), false);
    arming.update(armRc(true), false, "мотор крутится");
    TEST_ASSERT_FALSE(arming.isArmed());
    TEST_ASSERT_EQUAL_STRING("мотор крутится", arming.getLastRefusalReason());
    TEST_ASSERT_TRUE(contains(takeSerial(), "ARM отклонён — мотор крутится"));

    // Газ не внизу — эта причина главнее.
    arming.update(armRc(false), false);
    arming.update(armRc(true, 1500), false, "мотор крутится");
    TEST_ASSERT_EQUAL_STRING("газ не на минимуме", arming.getLastRefusalReason());

    arming.update(armRc(false), false);
    arming.update(armRc(true), false, nullptr);
    TEST_ASSERT_TRUE(arming.isArmed());
    takeSerial();
}

// ------------------------------------------------------------
// Реверс одной строкой (Config.h) — помощники, через которые идут флаги
// ------------------------------------------------------------

void test_reverse_helpers_mirror_around_centre()
{
    TEST_ASSERT_EQUAL_UINT16(1200, Config::directedUs(1200, false));
    TEST_ASSERT_EQUAL_UINT16(1800, Config::directedUs(1200, true));
    TEST_ASSERT_EQUAL_UINT16(1500, Config::directedUs(1500, true));
    TEST_ASSERT_EQUAL_UINT16(2000, RcInput::reversed(1000));
    TEST_ASSERT_EQUAL_UINT16(1250, RcInput::reversed(1750));
    TEST_ASSERT_EQUAL_UINT16(1000, RcInput::reversed(2100));   // вне диапазона — обрезается
    TEST_ASSERT_FALSE(Config::CHANNEL_REVERSED[Channels::THROTTLE]);
}

void test_motor_reversed_swaps_forward_and_backward()
{
    // Как поменять два провода мотора: "вперёд" уходит ниже нейтрали.
    TEST_ASSERT_EQUAL_UINT16(1250, EscSignal::pulseUs(1500, false, true));
    TEST_ASSERT_EQUAL_UINT16(1750, EscSignal::pulseUs(1500, true, true));
    TEST_ASSERT_EQUAL_UINT16(1500, EscSignal::pulseUs(1000, false, true));   // стоп — стоп
    TEST_ASSERT_EQUAL_UINT16(EscSignal::pulseUs(1500, Config::MOTOR_REVERSED, false), EscSignal::pulseUs(1500, false));
}

// ------------------------------------------------------------
// Огни (control/LightController.h)
// ------------------------------------------------------------

namespace
{
    LightController::Settings lightSettings(Config::LightMode mode)
    {
        LightController::Settings s;
        s.mode = mode;
        s.dimPct = 40;
        s.findMe = true;
        s.findMeDelayMs = 10000;
        return s;
    }

    // Сколько раз выход зажёгся (фронт 0 -> >0) за durationMs с шагом 2 мс.
    unsigned lightFlashes(LightController& l, const LightController::Inputs& in, uint32_t& t, uint32_t durationMs)
    {
        unsigned rises = 0;
        uint8_t prev = l.getDuty();
        for (uint32_t end = t + durationMs; t < end; t += 2)
        {
            const uint8_t d = l.update(in, t);
            if (d && !prev) rises++;
            prev = d;
        }
        return rises;
    }
}

void test_light_modes_on_dim_off_and_switch()
{
    LightController::Inputs in;
    LightController on(lightSettings(Config::LightMode::ON));
    TEST_ASSERT_EQUAL_UINT8(255, on.update(in, 1000));
    LightController dim(lightSettings(Config::LightMode::DIM));
    TEST_ASSERT_EQUAL_UINT8(102, dim.update(in, 1000));   // 40 % от 255
    LightController off(lightSettings(Config::LightMode::OFF));
    TEST_ASSERT_EQUAL_UINT8(0, off.update(in, 1000));

    // Тумблер привязан: горит, только пока включён.
    in.switchBound = true;
    TEST_ASSERT_EQUAL_UINT8(0, on.update(in, 1002));
    in.switchOn = true;
    TEST_ASSERT_EQUAL_UINT8(255, on.update(in, 1004));
    TEST_ASSERT_EQUAL_UINT8(0, LightController::pctToDuty(0));
    TEST_ASSERT_EQUAL_UINT8(255, LightController::pctToDuty(150));
}

void test_light_strobe_is_double_flash_per_second()
{
    LightController l(lightSettings(Config::LightMode::STROBE));
    LightController::Inputs in;
    uint32_t t = 10000;
    TEST_ASSERT_EQUAL_UINT(10, lightFlashes(l, in, t, 5000));   // 5 с — 5 двойных вспышек
    // Вспышка 60 мс: на 30-й мс периода горит, на 100-й — пауза.
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 20030));
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, 20100));
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 20180));
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, 20500));
}

void test_light_status_follows_arm_and_autopilot()
{
    LightController l(lightSettings(Config::LightMode::STATUS));
    LightController::Inputs in;
    uint32_t t = 0;
    TEST_ASSERT_EQUAL_UINT(2, lightFlashes(l, in, t, 4000));    // DISARM — раз в 2 с
    in.armed = true;
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 4002));
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 4700));           // пилот рулит — горит
    in.autonomous = true;
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, 4700));             // автопилот — мигает 1 Гц
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 5200));
}

void test_light_failsafe_in_air_beats_switch_and_off_mode()
{
    LightController l(lightSettings(Config::LightMode::OFF));
    LightController::Inputs in;
    in.armed = true;
    in.switchBound = true;   // тумблер выключен
    uint32_t t = 0;
    TEST_ASSERT_EQUAL_UINT(0, lightFlashes(l, in, t, 2000));
    in.linkLost = true;
    TEST_ASSERT_EQUAL_UINT(8, lightFlashes(l, in, t, 2000));   // строб 2 раза в секунду
    TEST_ASSERT_TRUE(l.getPattern() == LightController::Pattern::FAILSAFE);
    in.linkLost = false;
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, t));

    // Без «найди меня» потеря связи свет не трогает.
    LightController::Settings s = lightSettings(Config::LightMode::OFF);
    s.findMe = false;
    LightController quiet(s);
    in.linkLost = true;
    t = 0;
    TEST_ASSERT_EQUAL_UINT(0, lightFlashes(quiet, in, t, 2000));
}

void test_light_find_me_after_landing_and_lost_link_on_ground()
{
    LightController l(lightSettings(Config::LightMode::OFF));
    LightController::Inputs in;
    uint32_t t = 0;

    // ARM на столе на 5 с — не полёт: после DISARM темно.
    in.armed = true;
    lightFlashes(l, in, t, 5000);
    in.armed = false;
    TEST_ASSERT_EQUAL_UINT(0, lightFlashes(l, in, t, 15000));

    // Полёт 60 с, посадка: 10 с темно, потом тройные вспышки.
    in.armed = true;
    lightFlashes(l, in, t, 60000);
    in.armed = false;
    TEST_ASSERT_EQUAL_UINT(0, lightFlashes(l, in, t, 9900));
    TEST_ASSERT_EQUAL_UINT(6, lightFlashes(l, in, t, 2100));
    TEST_ASSERT_TRUE(l.getPattern() == LightController::Pattern::FIND_ME);
    in.armed = true;                       // новый ARM гасит
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, t));
    in.armed = false;
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, t + 20000));

    // Связь потеряна на земле: через 10 с — «найди меня».
    LightController g(lightSettings(Config::LightMode::OFF));
    in.linkLost = true;
    t = 100000;
    TEST_ASSERT_EQUAL_UINT(0, lightFlashes(g, in, t, 9900));
    TEST_ASSERT_GREATER_THAN(0, lightFlashes(g, in, t, 1200));
    in.linkLost = false;
    TEST_ASSERT_EQUAL_UINT8(0, g.update(in, t));
}

void test_light_test_runs_only_disarmed_and_ends()
{
    LightController l(lightSettings(Config::LightMode::OFF));
    LightController::Inputs in;
    l.update(in, 1000);
    TEST_ASSERT_TRUE(l.startTest(1000));
    TEST_ASSERT_EQUAL_UINT8(255, l.update(in, 1500));
    TEST_ASSERT_EQUAL_UINT8(102, l.update(in, 2500));
    uint32_t t = 3000;
    TEST_ASSERT_EQUAL_UINT(4, lightFlashes(l, in, t, 1600));   // 2 двойные вспышки
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, 4950));
    TEST_ASSERT_TRUE(l.getPattern() == LightController::Pattern::OFF);

    in.armed = true;
    l.update(in, 5000);
    TEST_ASSERT_FALSE(l.startTest(5000));
    TEST_ASSERT_EQUAL_UINT8(0, l.update(in, 5100));
}

void test_flight_outputs_write_light_only_on_change()
{
    FakeBoard board;
    FlightOutputs outputs(board);
    outputs.setLight(0);
    outputs.setLight(0);
    outputs.setLight(200);
    outputs.setLight(200);
    TEST_ASSERT_EQUAL_UINT(2, board.lightWrites);
    TEST_ASSERT_EQUAL_UINT8(200, board.light);
    TEST_ASSERT_EQUAL_UINT8(200, outputs.getLight());
}

// ------------------------------------------------------------
// Запал (control/PyroController.h)
// ------------------------------------------------------------

namespace
{
    PyroController::Settings pyroSettings()
    {
        PyroController::Settings s;
        s.pulseMs = 1000;
        s.holdMs = 1000;
        s.armedOnly = true;
        s.failsafeMs = 0;
        return s;
    }

    // Гоняет контроллер с шагом 2 мс, возвращает, сколько мс ключ был открыт.
    uint32_t pyroOnMs(PyroController& p, const PyroController::Inputs& in, uint32_t& t, uint32_t durationMs)
    {
        uint32_t on = 0;
        for (const uint32_t end = t + durationMs; t < end; t += 2)
        {
            if (p.update(in, t)) on += 2;
        }
        return on;
    }

    PyroController::Inputs pyroArmed(bool switchOn)
    {
        PyroController::Inputs in;
        in.armed = true;
        in.switchBound = true;
        in.switchOn = switchOn;
        return in;
    }
}

void test_pyro_switch_on_at_boot_never_fires()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    // Включили плату с поднятым тумблером, потом ARM — держим 10 с.
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(true), t, 10000));
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::SAFE);
    // Не привязан к тумблеру — тоже никогда.
    PyroController unbound(pyroSettings());
    PyroController::Inputs in = pyroArmed(true);
    in.switchBound = false;
    t = 0;
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(unbound, in, t, 10000));
    TEST_ASSERT_EQUAL_UINT16(0, unbound.getFireCount());
}

void test_pyro_hold_gives_one_pulse_of_exact_length_then_locks()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    pyroOnMs(p, pyroArmed(false), t, 100);
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::READY);
    // Держим 0.9 с — нет, ещё 0.1 с — импульс ровно 1000 мс, один раз.
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(true), t, 998));
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::HOLD);
    TEST_ASSERT_TRUE(p.holdLeftMs(t) > 0);
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(p, pyroArmed(true), t, 5000));
    TEST_ASSERT_EQUAL_UINT16(1, p.getFireCount());
    TEST_ASSERT_TRUE(p.getLastCause() == PyroController::Cause::SWITCH);
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::SPENT);
    // Опустили и подняли снова — заблокирован до сброса.
    pyroOnMs(p, pyroArmed(false), t, 100);
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(true), t, 5000));
    // Сброс — только в DISARM.
    TEST_ASSERT_FALSE(p.reset(true));
    TEST_ASSERT_TRUE(p.reset(false));
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::SAFE);
}

void test_pyro_glitches_and_garbage_in_channel_do_not_fire()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    pyroOnMs(p, pyroArmed(false), t, 100);
    // Мусор: тумблер «включён» кусками по 0.8 с с провалами в один кадр.
    for (int i = 0; i < 20; ++i)
    {
        TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(true), t, 800));
        TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(false), t, 2));
    }
    // Дребезг через кадр — 10 с.
    for (int i = 0; i < 2500; ++i)
    {
        TEST_ASSERT_FALSE(p.update(pyroArmed(i % 2 == 0), t));
        t += 4;
    }
    TEST_ASSERT_EQUAL_UINT16(0, p.getFireCount());
}

void test_pyro_disarmed_switch_and_arm_with_switch_up_do_not_fire()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    PyroController::Inputs in = pyroArmed(false);
    in.armed = false;
    pyroOnMs(p, in, t, 100);
    in.switchOn = true;                                     // DISARM, ARMED_ONLY — нет
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, in, t, 3000));
    in.armed = true;                                        // ARM с поднятым тумблером — нет
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, in, t, 3000));
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::SAFE);
    in.switchOn = false;
    pyroOnMs(p, in, t, 100);
    in.switchOn = true;                                     // опустили и подняли в ARM — да
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(p, in, t, 3000));

    // Без ARMED_ONLY — и на земле (пилот выбрал сам).
    PyroController::Settings s = pyroSettings();
    s.armedOnly = false;
    PyroController ground(s);
    in.armed = false;
    in.switchOn = false;
    t = 0;
    pyroOnMs(ground, in, t, 100);
    in.switchOn = true;
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(ground, in, t, 3000));
}

void test_pyro_link_loss_does_not_fire_unless_pilot_chose_failsafe()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    pyroOnMs(p, pyroArmed(false), t, 100);
    pyroOnMs(p, pyroArmed(true), t, 900);                    // держим 0.9 с
    PyroController::Inputs lost = pyroArmed(true);          // каналы «застыли» поднятыми
    lost.linkLost = true;
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, lost, t, 60000));
    // Связь вернулась с поднятым тумблером — сначала опустить.
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(p, pyroArmed(true), t, 5000));
    TEST_ASSERT_EQUAL_UINT16(0, p.getFireCount());

    // PYRO_FAILSAFE_MS = 3 с: в ARM — импульс через 3 с, на земле — нет.
    PyroController::Settings s = pyroSettings();
    s.failsafeMs = 3000;
    PyroController fs(s);
    PyroController::Inputs ground = lost;
    ground.armed = false;
    t = 0;
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(fs, ground, t, 10000));
    TEST_ASSERT_EQUAL_UINT32(0, pyroOnMs(fs, lost, t, 2998));
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(fs, lost, t, 10000));
    TEST_ASSERT_TRUE(fs.getLastCause() == PyroController::Cause::FAILSAFE);
    TEST_ASSERT_EQUAL_UINT16(1, fs.getFireCount());
}

void test_pyro_studio_test_only_disarmed_and_repeatable()
{
    PyroController p(pyroSettings());
    uint32_t t = 0;
    PyroController::Inputs in;
    p.update(in, t);
    TEST_ASSERT_FALSE(p.startTest(true, t));                // ARM — нет
    TEST_ASSERT_TRUE(p.startTest(false, t));
    TEST_ASSERT_FALSE(p.startTest(false, t));               // идёт импульс
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(p, in, t, 3000));
    TEST_ASSERT_TRUE(p.getState() == PyroController::State::SAFE);   // не блокирует
    TEST_ASSERT_TRUE(p.startTest(false, t));
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(p, in, t, 3000));
    // Импульс доводится до конца, даже если в это время ARM/потеря связи.
    TEST_ASSERT_TRUE(p.startTest(false, t));
    PyroController::Inputs armedLost = pyroArmed(false);
    armedLost.linkLost = true;
    TEST_ASSERT_EQUAL_UINT32(1000, pyroOnMs(p, armedLost, t, 3000));
}

void test_flight_outputs_write_pyro_only_on_change()
{
    FakeBoard board;
    FlightOutputs outputs(board);
    outputs.setPyro(false);
    outputs.setPyro(false);
    TEST_ASSERT_EQUAL_UINT(1, board.pyroWrites);            // первая запись — LOW
    outputs.setPyro(true);
    outputs.setPyro(true);
    TEST_ASSERT_EQUAL_UINT(2, board.pyroWrites);
    TEST_ASSERT_TRUE(board.pyro);
    TEST_ASSERT_TRUE(outputs.getPyro());
}

// ------------------------------------------------------------
// Батарея: делители, поправка под мультиметр, ток, мА·ч
// ------------------------------------------------------------

static BatteryMonitor::Settings carrierBattery()
{
    BatteryMonitor::Settings s;
    s.voltDivider = 6.6f;        // 56k/10k
    s.voltTrim = 1.0f;
    s.currentDivider = 25.0f / 15.0f;
    s.ampsPerVolt = 40.0f;
    s.ampsOffsetV = 0.5f;
    return s;
}

void test_battery_divider_trim_and_smoothing()
{
    BatteryMonitor::Settings s = carrierBattery();
    s.voltTrim = 1.02f;
    BatteryMonitor b(s);
    TEST_ASSERT_FALSE(b.hasSample());
    TEST_ASSERT_FALSE(b.present());
    b.update(1900, 300, 0);                                // 1,9 В на пине ×6,6 = 12,54 В
    TEST_ASSERT_TRUE(b.present());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.54f, b.rawVolts());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.54f * 1.02f, b.volts());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, b.sensorVolts());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, b.amps());     // на нуле датчика
    // Скачок сглаживается: за 2 с (20 шагов) — почти дошёл.
    for (uint32_t t = 100; t <= 2000; t += 100) b.update(1800, 300, t);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 11.88f, b.rawVolts());
    TEST_ASSERT_TRUE(b.rawVolts() > 11.88f);
    // Только USB: на делителе почти ноль — батареи нет.
    BatteryMonitor usb(carrierBattery());
    usb.update(50, 0, 0);
    TEST_ASSERT_TRUE(usb.hasSample());
    TEST_ASSERT_FALSE(usb.present());
}

void test_battery_current_offset_scale_and_mah()
{
    BatteryMonitor b(carrierBattery());
    TEST_ASSERT_TRUE(b.hasCurrentSensor());
    // 0,6 В на пине ×5/3 = 1,0 В на выходе датчика → (1,0 − 0,5) × 40 = 20 А.
    b.update(1900, 600, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, b.amps());
    for (uint32_t t = 100; t <= 36000; t += 100) b.update(1900, 600, t);   // 36 с
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, b.mah());                       // 20 А × 0,01 ч
    // Пауза дольше секунды (калибровка) не добавляет мА·ч.
    const float before = b.mah();
    b.update(1900, 600, 60000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, before, b.mah());
    // Ниже нуля датчика — не отрицательный ток.
    BatteryMonitor low(carrierBattery());
    low.update(1900, 150, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, low.amps());
    // Датчика нет (0 А/В) — ток ноль, выход датчика всё равно виден.
    BatteryMonitor::Settings none = carrierBattery();
    none.ampsPerVolt = 0.0f;
    BatteryMonitor n(none);
    n.update(1900, 600, 0);
    TEST_ASSERT_FALSE(n.hasCurrentSensor());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, n.amps());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, n.sensorVolts());
}

void test_battery_detects_cells()
{
    TEST_ASSERT_EQUAL_UINT8(0, BatteryMonitor::detectCells(1.0f));
    TEST_ASSERT_EQUAL_UINT8(1, BatteryMonitor::detectCells(4.2f));
    TEST_ASSERT_EQUAL_UINT8(2, BatteryMonitor::detectCells(8.4f));
    TEST_ASSERT_EQUAL_UINT8(3, BatteryMonitor::detectCells(12.6f));
    TEST_ASSERT_EQUAL_UINT8(4, BatteryMonitor::detectCells(16.8f));
    TEST_ASSERT_EQUAL_UINT8(4, BatteryMonitor::detectCells(13.2f));   // 4S уже на 3,3 В
    TEST_ASSERT_EQUAL_UINT8(6, BatteryMonitor::detectCells(25.2f));
    TEST_ASSERT_EQUAL_UINT8(12, BatteryMonitor::detectCells(80.0f));
}

// Пин battery, мВ, для заданных вольт на банку (делитель carrierBattery).
static uint32_t pinForCell(float cellV, uint8_t cells, float divider)
{
    return static_cast<uint32_t>(cellV * cells / divider * 1000.0f + 0.5f);
}

static void feed(BatteryMonitor& b, uint32_t pinMv, uint32_t& t, uint32_t untilMs)
{
    for (; t <= untilMs; t += 100) b.update(pinMv, 300, t);
}

void test_battery_low_warn_crit_hold_and_latch()
{
    const BatteryMonitor::Settings s = carrierBattery();
    const float d = s.voltDivider;
    BatteryMonitor b(s);
    uint32_t t = 0;
    feed(b, pinForCell(4.15f, 3, d), t, 900);
    TEST_ASSERT_EQUAL_UINT8(0, b.cells());                 // ещё секунда не прошла
    feed(b, pinForCell(4.15f, 3, d), t, 1500);
    TEST_ASSERT_EQUAL_UINT8(3, b.cells());
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 4.15f, b.cellVolts());
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::NONE, b.alarm());

    // Просадка ниже CRIT на 2 с (полный газ) — не тревога.
    feed(b, pinForCell(3.1f, 3, d), t, 3500);
    feed(b, pinForCell(4.0f, 3, d), t, 6000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::NONE, b.alarm());

    // 3,45 В на банку: WARN не раньше 5 с.
    feed(b, pinForCell(3.45f, 3, d), t, 9000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::NONE, b.alarm());
    feed(b, pinForCell(3.45f, 3, d), t, 13000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::WARN, b.alarm());
    // 3,2 В — CRIT; газ сбросили, напряжение подросло — тревога держится.
    feed(b, pinForCell(3.2f, 3, d), t, 20000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::CRIT, b.alarm());
    feed(b, pinForCell(3.7f, 3, d), t, 25000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::CRIT, b.alarm());

    // Сняли батарею — всё сброшено; новая 4S определяется заново.
    feed(b, 50, t, 28000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::NONE, b.alarm());
    TEST_ASSERT_EQUAL_UINT8(0, b.cells());
    feed(b, pinForCell(4.1f, 4, d), t, 32000);
    TEST_ASSERT_EQUAL_UINT8(4, b.cells());
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::NONE, b.alarm());
}

void test_battery_fixed_cells_and_disabled_thresholds()
{
    BatteryMonitor::Settings s = carrierBattery();
    s.cells = 4;                    // банки заданы: 3S-напряжение 4S-батареи — это 3,1 В на банку
    s.warnCellV = 0.0f;             // WARN выключен
    BatteryMonitor b(s);
    uint32_t t = 0;
    feed(b, pinForCell(4.15f, 3, s.voltDivider), t, 1500);
    TEST_ASSERT_EQUAL_UINT8(4, b.cells());
    feed(b, pinForCell(4.15f, 3, s.voltDivider), t, 9000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::CRIT, b.alarm());   // 12,45 В / 4 = 3,11 В

    s.cells = 0;
    s.warnCellV = 3.5f;
    s.critCellV = 0.0f;
    BatteryMonitor w(s);
    t = 0;
    feed(w, pinForCell(3.0f, 3, s.voltDivider), t, 10000);
    TEST_ASSERT_EQUAL(BatteryMonitor::Alarm::WARN, w.alarm());   // CRIT выключен — дальше WARN не идёт
}

void test_beeper_battery_patterns()
{
    using A = BatteryMonitor::Alarm;
    // WARN: два писка по 100 мс раз в 3 с.
    Beeper w;
    uint32_t edges = 0, onMs = 0;
    bool prev = false;
    for (uint32_t t = 0; t < 6000; t += 10)
    {
        const bool on = w.update(false, true, false, t, A::WARN);
        if (on) onMs += 10;
        if (on && !prev) edges++;
        prev = on;
    }
    TEST_ASSERT_EQUAL_UINT32(4, edges);
    TEST_ASSERT_EQUAL_UINT32(400, onMs);
    // CRIT: 5 Гц без перерыва, громче просьбы «где я».
    Beeper c;
    TEST_ASSERT_TRUE(c.update(true, false, false, 0, A::CRIT));
    TEST_ASSERT_FALSE(c.update(true, false, false, 100, A::CRIT));
    TEST_ASSERT_TRUE(c.update(true, false, false, 200, A::CRIT));
    // Тумблер «где я» важнее WARN: 2 Гц, а не двойной писк.
    Beeper r;
    TEST_ASSERT_TRUE(r.update(true, false, false, 150, A::WARN));
    TEST_ASSERT_FALSE(r.update(true, false, false, 300, A::WARN));
    // Проверка из Studio — поверх всего.
    Beeper p;
    TEST_ASSERT_TRUE(p.startTest(false, 0));
    TEST_ASSERT_FALSE(p.update(false, false, false, Beeper::TEST_HALF_MS + 10, A::CRIT));
}

void test_beeper_studio_test_three_beeps_only_disarmed()
{
    Beeper b;
    TEST_ASSERT_FALSE(b.startTest(true, 0));            // ARM — нет
    TEST_ASSERT_TRUE(b.startTest(false, 1000));
    TEST_ASSERT_FALSE(b.startTest(false, 1000));        // уже пищит
    uint32_t onMs = 0;
    uint32_t edges = 0;
    bool prev = false;
    for (uint32_t t = 1000; t < 3000; t += 10)
    {
        const bool on = b.update(false, false, false, t);
        if (on) onMs += 10;
        if (on && !prev) edges++;
        prev = on;
    }
    TEST_ASSERT_EQUAL_UINT32(Beeper::TEST_BEEPS, edges);
    TEST_ASSERT_EQUAL_UINT32(Beeper::TEST_BEEPS * Beeper::TEST_HALF_MS, onMs);
    TEST_ASSERT_FALSE(b.isTesting());
    // ARM посреди проверки — замолкает сразу.
    TEST_ASSERT_TRUE(b.startTest(false, 5000));
    TEST_ASSERT_TRUE(b.update(false, false, false, 5000));
    TEST_ASSERT_FALSE(b.update(false, true, false, 5010));
    TEST_ASSERT_FALSE(b.isTesting());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_command_and_output_state_defaults);
    RUN_TEST(test_flaps_first_call_jumps_to_target);
    RUN_TEST(test_flaps_move_at_limited_rate);
    RUN_TEST(test_flaps_do_not_jump_after_long_pause);
    RUN_TEST(test_sticks_to_command_signs);
    RUN_TEST(test_mixer_moves_flaps_smoothly_to_any_target);
    RUN_TEST(test_mix_applies_physical_signs_and_servo_reversal);
    RUN_TEST(test_mix_clamps_commands_and_outputs);
    RUN_TEST(test_flaperons_add_roll_on_top_of_flaps);
    RUN_TEST(test_throttle_passes_clamped_stick_or_failsafe);
    RUN_TEST(test_switch_on_at_boot_does_not_arm);
    RUN_TEST(test_disarm_immediately_when_switch_off);
    RUN_TEST(test_throttle_up_refuses_and_needs_new_off_on_cycle);
    RUN_TEST(test_link_loss_neither_arms_nor_disarms);
    RUN_TEST(test_stabilized_modes_require_responding_imu_without_preflight_problem);
    RUN_TEST(test_alt_hold_requires_barometer_and_manual_needs_nothing);
    RUN_TEST(test_sensors_absent_from_build_do_not_block_arming);
    RUN_TEST(test_output_table_matches_servo_channels);
    RUN_TEST(test_outputs_begin_attaches_all_and_reports_required);
    RUN_TEST(test_outputs_write_and_failsafe);
    RUN_TEST(test_esc_signal_bidirectional_mapping);
    RUN_TEST(test_reverse_helpers_mirror_around_centre);
    RUN_TEST(test_motor_reversed_swaps_forward_and_backward);
    RUN_TEST(test_motor_reverse_changes_only_when_disarmed_and_blocks_arm_while_settling);
    RUN_TEST(test_arming_refuses_with_external_block_reason);
    RUN_TEST(test_pulse_self_test_reports_match_mismatch_and_missing);
    RUN_TEST(test_light_modes_on_dim_off_and_switch);
    RUN_TEST(test_light_strobe_is_double_flash_per_second);
    RUN_TEST(test_light_status_follows_arm_and_autopilot);
    RUN_TEST(test_light_failsafe_in_air_beats_switch_and_off_mode);
    RUN_TEST(test_light_find_me_after_landing_and_lost_link_on_ground);
    RUN_TEST(test_light_test_runs_only_disarmed_and_ends);
    RUN_TEST(test_flight_outputs_write_light_only_on_change);
    RUN_TEST(test_pyro_switch_on_at_boot_never_fires);
    RUN_TEST(test_pyro_hold_gives_one_pulse_of_exact_length_then_locks);
    RUN_TEST(test_pyro_glitches_and_garbage_in_channel_do_not_fire);
    RUN_TEST(test_pyro_disarmed_switch_and_arm_with_switch_up_do_not_fire);
    RUN_TEST(test_pyro_link_loss_does_not_fire_unless_pilot_chose_failsafe);
    RUN_TEST(test_pyro_studio_test_only_disarmed_and_repeatable);
    RUN_TEST(test_flight_outputs_write_pyro_only_on_change);
    RUN_TEST(test_battery_divider_trim_and_smoothing);
    RUN_TEST(test_battery_current_offset_scale_and_mah);
    RUN_TEST(test_beeper_studio_test_three_beeps_only_disarmed);
    RUN_TEST(test_battery_detects_cells);
    RUN_TEST(test_battery_low_warn_crit_hold_and_latch);
    RUN_TEST(test_battery_fixed_cells_and_disabled_thresholds);
    RUN_TEST(test_beeper_battery_patterns);
    return UNITY_END();
}
