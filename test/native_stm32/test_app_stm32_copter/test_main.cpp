// ============================================================
// Прошивка мультикоптера целиком (src/stm32/main_copter.cpp) на Matek
// H743-WING: ICM-42688-P (SPI1) и DPS310 (I2C2) на плате, приёмник iBUS
// на USART6 (PC7), моторы — площадки S1–S4 (PB0, PB1, PA0, PA1),
// регуляторы OneShot125, батарея 6S на делителе PC0.
//
// Проверяется склейка с железом: что вывелось из описания коптера,
// импульсы «стоп» до ARM, ARM только после калибровки установки IMU,
// холостые после ARM, режимы с тумблера, потеря связи на земле, консоль,
// проверка моторов с подтверждением и CLI как в Betaflight (флеш): aux,
// map, протокол приёмника, status/tasks, смена сборки, протокол
// настроек для приложения (@params/@set/@save).
//
// Запуск: pio test -e native-stm32 -f native_stm32/test_app_stm32_copter
// ============================================================

#define BOARD_MATEK_H743
#define SENSOR_KIT SENSOR_KIT_MATEK_H743
#define VEHICLE_MULTIROTOR
#include "../../../src/stm32/main_copter.cpp"

#include <unity.h>

#include <cctype>
#include <string>
#include <vector>

#include "helpers/ChipEmulators.h"
#include "helpers/DisplayPortGoggles.h"
#include "helpers/TestSupport.h"

void setUp() {}
void tearDown() {}

namespace
{
    World world;
    std::string bootLog;
    chips::Icm42688 imuChip;
    chips::Spl06 baroChip;   // DPS310 — те же регистры

    const int16_t MOTORS[] = { PB0, PB1, PA0, PA1 };

    HardwareSerial& port(uint32_t rxPin)
    {
        HardwareSerial* p = fake::uartByRx(rxPin);
        TEST_ASSERT_NOT_NULL_MESSAGE(p, "UART с таким RX не создан");
        return *p;
    }

    void wireUpBoard()
    {
        imuChip.rotationCwDeg = 90;   // плата повёрнута стрелкой вправо
        imuChip.attach(SPI, static_cast<uint8_t>(PC15));
        imuChip.install();
        baroChip.attach(Wire, 0x76);
        baroChip.install();
        fake::gpio().analogMv[PC0] = 25200 / 11;   // 6S, 25.2 В через делитель 1:11
    }

    void tick(const RcChannels* rc)
    {
        imuChip.update(world);
        baroChip.update(world);
        if (rc && millis() % 7 == 0) port(PC7).pushRx(ibusFrame(*rc));   // кадр iBUS ~каждые 7 мс
        fake::runTask(*fake::findTask("flight"), 1);
    }

    void run(const RcChannels& rc, double seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 1000); ++i) tick(&rc);
    }

    void runWithoutLink(double seconds)
    {
        for (int i = 0; i < static_cast<int>(seconds * 1000); ++i) tick(nullptr);
    }

    long pulse(int16_t pin) { return fake::timerPulseUs(static_cast<uint32_t>(pin)); }
}

void test_boot_derives_tune_and_holds_escs_at_stop()
{
    imuChip.update(world);
    baroChip.update(world);
    setup();
    const std::string log = takeSerial();
    bootLog = log;
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "Коптер: freestyle5"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "регуляторы OneShot125, цикл 1000 Гц"));
    TEST_ASSERT_TRUE(contains(log, "Тяговооружённость"));
    TEST_ASSERT_TRUE(contains(log, "ICM42688: подключён"));
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "Фильтр в чипе гироскопа: NORMAL, ~250 Гц, ~500 мкс"), log.c_str());
    TEST_ASSERT_EQUAL(0x11, imuChip.spi.lastWrite(0x52));   // UI-фильтр ODR/4 (065)
    TEST_ASSERT_TRUE(contains(log, "DPS310: подключён"));
    TEST_ASSERT_FALSE_MESSAGE(contains(log, "ОШИБКА"), log.c_str());
    TEST_ASSERT_EQUAL_UINT8(4, motors.attached());
    for (int16_t pin : MOTORS) TEST_ASSERT_EQUAL(125, pulse(pin));   // OneShot125: «стоп»
    TEST_ASSERT_EQUAL(-1, pulse(PA2));   // пятый выход квадро не нужен
    TEST_ASSERT_EQUAL_UINT32(2000, Stm32MotorOutput::outputRateHz(copter::EscProtocol::ONESHOT125));
    TEST_ASSERT_FALSE(copterController.isArmed());
}

void test_arm_waits_for_mount_calibration()
{
    RcChannels rc;
    run(rc, 2.5);
    rc.set(Channels::ARM, 2000);
    run(rc, 0.2);
    TEST_ASSERT_FALSE(copterController.isArmed());
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_NO_ACC_CAL);
    Serial.pushRx("s");
    run(rc, 0.01);
    const std::string status = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(status, "  - NO_ACC_CAL: не откалибрована установка платы"), status.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(status, "Arming disable flags: NO_ACC_CAL ARMSWITCH\r\n"), status.c_str());
    TEST_ASSERT_TRUE(contains(status, "Батарея 25."));
    rc.set(Channels::ARM, 1000);
    run(rc, 0.2);
}

void test_three_poses_then_arm_spins_motors_at_idle()
{
    const uint64_t startUs = fake::nowUs();
    imuChip.beforeRead([startUs](uint8_t reg) {
        if (reg != 0x1D) return;
        const float t = (fake::nowUs() - startUs) / 1e6f;
        World pose = world;
        pose.pitchDeg = (t >= 3.5f && t < 5.5f) ? 40.0f : 0.0f;
        pose.rollDeg = t >= 5.5f ? 35.0f : 0.0f;
        imuChip.update(pose);
    });
    imuSensor.calibrateOrientation();
    imuChip.beforeRead([](uint8_t) {});
    TEST_ASSERT_TRUE(contains(takeSerial(), "установка сохранена"));

    RcChannels rc;
    run(rc, 3.0);
    TEST_ASSERT_EQUAL_HEX32(0, copterController.getStatus().armBlockers);
    rc.set(Channels::ARM, 2000);
    run(rc, 0.1);
    TEST_ASSERT_TRUE(copterController.isArmed());
    for (int16_t pin : MOTORS)
    {
        TEST_ASSERT_GREATER_THAN(125, pulse(pin));   // холостые
        TEST_ASSERT_LESS_THAN(140, pulse(pin));
    }
    // тумблер режима: SwC вниз — ACRO
    rc.set(Channels::SWC, 2000);
    run(rc, 0.05);
    TEST_ASSERT_EQUAL(static_cast<int>(copter::CopterMode::ACRO), static_cast<int>(copterController.getStatus().mode));
    rc.set(Channels::ARM, 1000);
    run(rc, 0.05);
    TEST_ASSERT_FALSE(copterController.isArmed());
    for (int16_t pin : MOTORS) TEST_ASSERT_EQUAL(125, pulse(pin));
    takeSerial();
}

void test_link_loss_on_ground_disarms()
{
    RcChannels rc;
    run(rc, 0.3);
    rc.set(Channels::ARM, 2000);
    run(rc, 0.1);
    TEST_ASSERT_TRUE(copterController.isArmed());
    runWithoutLink(1.5);   // таймаут приёмника 0.5 с + 0.3 с ожидания
    TEST_ASSERT_FALSE(copterController.isArmed());
    for (int16_t pin : MOTORS) TEST_ASSERT_EQUAL(125, pulse(pin));
    // связь вернулась, тумблер так и стоит — сам не армится
    run(rc, 0.5);
    TEST_ASSERT_FALSE(copterController.isArmed());
    rc.set(Channels::ARM, 1000);
    run(rc, 0.1);
    takeSerial();
}

void test_console_tune_report_and_motor_test()
{
    RcChannels rc;
    Serial.pushRx("t");
    run(rc, 0.01);
    const std::string tune = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(tune, "Сборка: freestyle5"), tune.c_str());
    TEST_ASSERT_TRUE(contains(tune, "Контур: срез"));
    TEST_ASSERT_TRUE(contains(tune, "Предупреждений нет."));

    // проверка моторов — только после подтверждения
    Serial.pushRx("m");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "СНИМИТЕ ПРОПЕЛЛЕРЫ"));
    Serial.pushRx("n");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "отменена"));
    for (int16_t pin : MOTORS) TEST_ASSERT_EQUAL(125, pulse(pin));

    Serial.pushRx("m");
    run(rc, 0.01);
    Serial.pushRx("y");
    run(rc, 0.5);
    const std::string first = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(first, "Мотор 1: задний правый, по часовой"), first.c_str());
    TEST_ASSERT_GREATER_THAN(125, pulse(PB0));
    TEST_ASSERT_EQUAL(125, pulse(PB1));
    run(rc, 2.0);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Мотор 2: передний правый, против часовой"));
    TEST_ASSERT_EQUAL(125, pulse(PB0));
    TEST_ASSERT_GREATER_THAN(125, pulse(PB1));
    // любая клавиша — стоп
    Serial.pushRx("x");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Проверка моторов окончена"));
    TEST_ASSERT_EQUAL(125, pulse(PB1));
    TEST_ASSERT_FALSE(copterConsole.motorTestRunning());

    // заармленному — не крутит
    rc.set(Channels::ARM, 2000);
    run(rc, 0.1);
    TEST_ASSERT_TRUE(copterController.isArmed());
    Serial.pushRx("m");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Только без ARM."));
    rc.set(Channels::ARM, 1000);
    run(rc, 0.1);

    Serial.pushRx("hlr?");
    run(rc, 0.3);
    const std::string misc = takeSerial();
    TEST_ASSERT_TRUE(contains(misc, "m — проверка моторов"));
    TEST_ASSERT_TRUE(contains(misc, "Живая строка: вкл"));
    TEST_ASSERT_TRUE(contains(misc, "DISARMED ANGLE"));
    TEST_ASSERT_TRUE(contains(misc, "Каналы: "));
    Serial.pushRx("lq");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Неизвестная команда"));
}

// CLI как в Betaflight: ARM запрещён, пока CLI открыт; set → save — во флеш
// и в контроллер; после «перезагрузки» (настройки заново из флеша) — то же.
// 065: gyro_hardware_lpf — регистр чипа при запуске IMU, задержка — в запас контура.
void test_gyro_hardware_lpf_sets_chip_register()
{
    const float normalDelay = copterParams.tune().gyroChipDelayS;
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0005f, normalDelay);
    TEST_ASSERT_TRUE(copterParams.setValue(copter::PARAM_GYRO_HARDWARE_LPF, 0, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.00025f, copterParams.tune().gyroChipDelayS);   // 250 мкс из 500 у чипа
    imu::setHardwareLpf(static_cast<uint8_t>(copterParams.value(copter::PARAM_GYRO_HARDWARE_LPF)));
    TEST_ASSERT_TRUE(imuSensor.begin());   // как после перезапуска
    TEST_ASSERT_EQUAL(0x10, imuChip.spi.lastWrite(0x52));
    TEST_ASSERT_TRUE(copterParams.setValue(copter::PARAM_GYRO_HARDWARE_LPF, 0, 3.0f));
    imu::setHardwareLpf(3);
    TEST_ASSERT_TRUE(imuSensor.begin());
    TEST_ASSERT_EQUAL(0x1F, imuChip.spi.lastWrite(0x52));   // малая задержка
    TEST_ASSERT_TRUE(copterParams.setValue(copter::PARAM_GYRO_HARDWARE_LPF, 0, 0.0f));
    imu::setHardwareLpf(0);
    TEST_ASSERT_TRUE(imuSensor.begin());
    TEST_ASSERT_EQUAL(0x11, imuChip.spi.lastWrite(0x52));
    imuSensor.calibrate();
    takeSerial();
}

void test_cli_set_save_and_reboot()
{
    RcChannels rc;
    Serial.pushRx("#");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(copterConsole.cliActive());
    TEST_ASSERT_TRUE(contains(takeSerial(), "CLI коптера"));
    rc.set(Channels::ARM, 2000);
    run(rc, 0.1);
    TEST_ASSERT_FALSE(copterController.isArmed());
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_CLI);
    rc.set(Channels::ARM, 1000);
    run(rc, 0.05);

    // строки пачкой — как вставка diff
    Serial.pushRx("get p_roll\r\nset p_roll = 50\r\nprofile 1\r\nset profile_name = acro\r\nprofile 0\r\nstatus\r\nsave\r\n");
    run(rc, 0.05);
    std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "(из модели коптера)"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "p_roll = 50"));
    TEST_ASSERT_TRUE(contains(log, "Состояние: DISARMED"));
    TEST_ASSERT_TRUE(contains(log, "Сохранено, настройка пересчитана."));
    TEST_ASSERT_FALSE(copterConsole.cliActive());
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, copter::bfToGain(copter::PidTerm::P, 0, 50.0f), copterController.getTune().roll.p);

    // запись во флеш — фоновой задачей; «перезагрузка» — настройки заново из флеша
    fake::runTask(*fake::findTask("storage"), 1);
    class FlashView : public IFlashStorage
    {
    public:
        size_t capacity() const override { return KeyValueStore::CAPACITY; }
        void read(uint8_t* destination, size_t size) override { memcpy(destination, fake::eeprom().flash, size); }
        bool write(const uint8_t*, size_t) override { return false; }
    } view;
    KeyValueStore reread(view);
    copterParams.resetAll();
    TEST_ASSERT_TRUE(copterParams.load(reread));
    TEST_ASSERT_TRUE(reread.contains(copter::CopterParams::STORE_SPACE, copter::CopterParams::STORE_KEY));
    Serial.pushRx("#get p_roll\r\nprofile 1\r\nexit\r\nt");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "p_roll = 50"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "profile 1 # acro"));
    TEST_ASSERT_TRUE(contains(log, "Несохранённые изменения отменены."));
    TEST_ASSERT_TRUE(contains(log, "PID: из модели, профиль 0; расходы — профиль 0"));
    TEST_ASSERT_TRUE(contains(log, "| BF: P 50 I "));
    TEST_ASSERT_TRUE(contains(log, " — для PID из модели"));
    TEST_ASSERT_TRUE(contains(log, "Работающие PID: срез "));   // запас для P 50 посчитан заново
}

namespace
{
    // Команда приложения: STX, строка, '\n'.
    void host(const char* command)
    {
        Serial.pushRx(std::string(1, '\x02') + command + "\n");
    }

    // Строгий разбор JSON: объект, массив, строка, число, true/false/null.
    struct Json
    {
        const char* p;
        bool ws()
        {
            while (*p == ' ' || *p == '\t') ++p;
            return true;
        }
        bool value()
        {
            ws();
            if (*p == '{') return object();
            if (*p == '[') return array();
            if (*p == '"') return string();
            if (!strncmp(p, "true", 4)) return p += 4, true;
            if (!strncmp(p, "false", 5)) return p += 5, true;
            if (!strncmp(p, "null", 4)) return p += 4, true;
            return number();
        }
        bool object()
        {
            ++p;
            ws();
            if (*p == '}') return ++p, true;
            for (;;)
            {
                ws();
                if (!string()) return false;
                ws();
                if (*p++ != ':') return false;
                if (!value()) return false;
                ws();
                if (*p == '}') return ++p, true;
                if (*p++ != ',') return false;
            }
        }
        bool array()
        {
            ++p;
            ws();
            if (*p == ']') return ++p, true;
            for (;;)
            {
                if (!value()) return false;
                ws();
                if (*p == ']') return ++p, true;
                if (*p++ != ',') return false;
            }
        }
        bool string()
        {
            if (*p++ != '"') return false;
            while (*p && *p != '"')
            {
                if (static_cast<unsigned char>(*p) < 0x20) return false;
                if (*p == '\\') ++p;
                ++p;
            }
            return *p++ == '"';
        }
        bool number()
        {
            const char* start = p;
            if (*p == '-') ++p;
            while (isdigit(static_cast<unsigned char>(*p))) ++p;
            if (*p == '.')
            {
                ++p;
                while (isdigit(static_cast<unsigned char>(*p))) ++p;
            }
            return p > start && isdigit(static_cast<unsigned char>(p[-1]));
        }
    };

    bool isJson(const std::string& text)
    {
        Json j{ text.c_str() };
        return j.value() && j.ws() && *j.p == '\0';
    }

    // Строки лога, начинающиеся с prefix (без него и без '\n').
    std::vector<std::string> linesWith(const std::string& log, const char* prefix)
    {
        std::vector<std::string> out;
        size_t at = 0;
        while (at < log.size())
        {
            size_t end = log.find('\n', at);
            if (end == std::string::npos) end = log.size();
            const std::string line = log.substr(at, end - at);
            if (line.compare(0, strlen(prefix), prefix) == 0) out.push_back(line.substr(strlen(prefix)));
            at = end + 1;
        }
        return out;
    }

    void armWith(RcChannels& rc, uint8_t channel)
    {
        rc.set(channel, 2000);
        run(rc, 0.1);
    }
}

// 006: режимы на тумблерах — таблица aux из CLI заменяет SwA/SwC прошивки.
void test_aux_moves_arm_and_modes()
{
    RcChannels rc;
    run(rc, 0.1);
    TEST_ASSERT_TRUE(contains(bootLog, "Режимы на тумблерах (умолчание прошивки): ARM — CH5 1700..2100; ANGLE — CH7 900..1300;"));
    Serial.pushRx("#aux 0 0 1 1700 2100 0 0\r\naux 1 1 2 1300 1700 0 0\r\nsave\r\n");
    run(rc, 2.5);   // после save — заново ориентация
    std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "Сохранено"), log.c_str());

    armWith(rc, Channels::ARM);   // SwA больше не ARM
    TEST_ASSERT_FALSE(copterController.isArmed());
    rc.set(Channels::ARM, 1000);
    run(rc, 0.1);
    rc.set(Channels::SWC, 1500);   // CH7 посередине — ANGLE
    armWith(rc, Channels::SWB);    // ARM — CH6
    TEST_ASSERT_TRUE_MESSAGE(copterController.isArmed(), std::to_string(copterController.getStatus().armBlockers).c_str());
    TEST_ASSERT_EQUAL(static_cast<int>(copter::CopterMode::ANGLE), static_cast<int>(copterController.getStatus().mode));
    rc.set(Channels::SWC, 2000);   // остальное — ACRO
    run(rc, 0.05);
    TEST_ASSERT_EQUAL(static_cast<int>(copter::CopterMode::ACRO), static_cast<int>(copterController.getStatus().mode));
    Serial.pushRx("r");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Режимы: ARM\r\n"));
    rc.set(Channels::SWB, 1000);
    run(rc, 0.1);
    TEST_ASSERT_FALSE(copterController.isArmed());

    // обратно: пустая таблица — снова SwA и SwC
    Serial.pushRx("#aux 0 0 0 900 900 0 0\r\naux 1 0 0 900 900 0 0\r\nsave\r\n");
    run(rc, 2.5);
    rc.set(Channels::SWC, 1000);
    armWith(rc, Channels::ARM);
    TEST_ASSERT_TRUE(copterController.isArmed());
    rc.set(Channels::ARM, 1000);
    run(rc, 0.1);
    takeSerial();
}

// 121/122: подстройка в полёте — AUX4 вверх, AUX5 шагает P крена; после
// DISARM (ручки секунду не трогали) — во флеше.
void test_inflight_adjustment_from_knob()
{
    RcChannels rc;
    run(rc, 0.1);
    Serial.pushRx("#adjrange 0 0 3 1700 2100 18 4 0 0\r\nsave\r\n");
    run(rc, 2.5);
    takeSerial();
    const float p0 = copterParams.value(copter::PARAM_P_ROLL);
    rc.set(8, 2000);   // AUX5 вверх, но строка выключена (AUX4 в середине)
    run(rc, 0.1);
    TEST_ASSERT_EQUAL_FLOAT(p0, copterParams.value(copter::PARAM_P_ROLL));
    rc.set(7, 2000);   // AUX4 вверх — шаг сразу, держат — ещё через 0.5 с
    run(rc, 0.3);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1, copterParams.value(copter::PARAM_P_ROLL));
    TEST_ASSERT_EQUAL_STRING("ROLL P", adjustName);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(p0) + 1, adjustValue);
    run(rc, 0.3);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 2, copterParams.value(copter::PARAM_P_ROLL));
    rc.set(8, 1500);
    run(rc, 1.2);      // на земле, не трогали секунду — записано

    armWith(rc, Channels::ARM);
    TEST_ASSERT_TRUE(copterController.isArmed());
    rc.set(8, 1000);   // в полёте — вниз на шаг
    run(rc, 0.05);
    rc.set(8, 1500);
    run(rc, 1.2);
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1, copterParams.value(copter::PARAM_P_ROLL));
    TEST_ASSERT_TRUE(adjustUnsaved);   // в полёте флеш не трогаем
    rc.set(Channels::ARM, 1000);
    run(rc, 1.2);
    TEST_ASSERT_FALSE(copterController.isArmed());
    TEST_ASSERT_FALSE(adjustUnsaved);
    copterParams.setValue(copter::PARAM_P_ROLL, copterParams.activeSlot(copter::PARAM_P_ROLL), p0 + 30);
    copterConsole.revertSettings();   // из флеша — записанное после DISARM
    TEST_ASSERT_EQUAL_FLOAT(p0 + 1, copterParams.value(copter::PARAM_P_ROLL));

    rc.set(7, 1500);
    run(rc, 0.1);
    char cmd[96];
    snprintf(cmd, sizeof(cmd), "#adjrange 0 0 0 900 900 0 0 0 0\r\nset p_roll = %d\r\nsave\r\n", static_cast<int>(p0));
    Serial.pushRx(cmd);
    run(rc, 2.5);
    takeSerial();
    TEST_ASSERT_FALSE(copterParams.adjRanges().any());
}

// 007: map и протокол приёмника — без пересборки.
void test_map_and_receiver_protocol_from_cli()
{
    RcChannels rc;
    Serial.pushRx("#map TAER1234\r\nsave\r\n");
    run(rc, 2.5);
    takeSerial();
    // газ теперь CH1: он в центре — газ не внизу; CH3 (тангаж) газу не мешает
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_THROTTLE);
    rc.set(0, 1000).set(Channels::THROTTLE, 2000);
    run(rc, 0.1);
    TEST_ASSERT_EQUAL_HEX32(0, copterController.getStatus().armBlockers);
    // failsafe по газу — тоже по CH1
    rc.set(0, 900);
    run(rc, 0.1);
    TEST_ASSERT_TRUE(rcReceiver.isFailsafeReported());
    rc.set(0, 1000).set(Channels::THROTTLE, 1000);
    run(rc, 0.1);
    TEST_ASSERT_FALSE(rcReceiver.isSignalLost());

    // другой протокол: iBUS-кадры больше не разбираются
    Serial.pushRx("#set serialrx_provider = SBUS\r\nsave\r\n");
    run(rc, 1.0);
    TEST_ASSERT_EQUAL_STRING("SBUS", rcReceiver.getProtocolName());
    TEST_ASSERT_TRUE(rcReceiver.isSignalLost());
    Serial.pushRx("s");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "связь НЕТ (SBUS)"));

    Serial.pushRx("#set serialrx_provider = IBUS\r\nmap AETR1234\r\nsave\r\n");
    run(rc, 0.3);
    TEST_ASSERT_EQUAL_STRING("iBUS", rcReceiver.getProtocolName());
    TEST_ASSERT_FALSE(rcReceiver.isSignalLost());
    rc.set(0, 1500);
    run(rc, 2.5);
    TEST_ASSERT_EQUAL_HEX32(0, copterController.getStatus().armBlockers);
    takeSerial();
}

// 008: status и tasks как в Betaflight.
void test_status_and_tasks_like_betaflight()
{
    RcChannels rc;
    run(rc, 1.1);
    Serial.pushRx("#status\r\ntasks\r\nexit\r\n");
    run(rc, 0.05);
    const std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "CPU:"), log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "GYRO rate: 1000"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "Voltage: 25"));
    TEST_ASSERT_TRUE(contains(log, "(6S battery - OK)"));
    TEST_ASSERT_TRUE(contains(log, "Arming disable flags: CLI\r\n"));
    TEST_ASSERT_TRUE(contains(log, "  - CLI: открыт CLI\n"));
    TEST_ASSERT_TRUE(contains(log, "Task list"));
    TEST_ASSERT_TRUE(contains(log, "(        GYRO)    1000"));
    TEST_ASSERT_TRUE(contains(log, "(   PID/MIXER)"));
    TEST_ASSERT_TRUE(contains(log, "01 - (        BARO)"));   // частота — фейк планировщика заходит в задачу заново
    TEST_ASSERT_TRUE(contains(log, "Цикл целиком: 1000 Гц"));

    // без связи — RXLOSS
    runWithoutLink(0.7);
    Serial.pushRx("s");
    runWithoutLink(0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "Arming disable flags: RXLOSS"));
    run(rc, 0.3);
    takeSerial();
}

// 009: описание коптера — настройки: сменить сборку без пересборки.
void test_copter_build_from_cli()
{
    RcChannels rc;
    Serial.pushRx("#set copter_build = race5\r\nset copter_mass_g = 600\r\nsave\r\nt");
    run(rc, 0.05);
    std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "Сборка: race5 — "), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "масса 600 г"));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.6f, copterController.getTune().massKg);

    // шесть моторов на четырёх выходах — только после перезагрузки
    Serial.pushRx("#set copter_build = hex13\r\nsave\r\n");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "У рамы теперь 6 моторов (было 4) — перезагрузите плату"), log.c_str());
    run(rc, 0.05);
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);
    Serial.pushRx("s");
    run(rc, 0.01);
    TEST_ASSERT_TRUE(contains(takeSerial(), "REBOOT_REQD"));

    Serial.pushRx("#set copter_build = freestyle5\r\nsave\r\n");
    run(rc, 2.5);
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);
    TEST_ASSERT_EQUAL_STRING("freestyle5", copterParams.buildSpec().id);
    takeSerial();
}

// 010: машинный протокол настроек для приложения.
void test_app_protocol_params_set_save()
{
    RcChannels rc;
    host("params");
    run(rc, 0.3);
    std::string log = takeSerial();
    const auto header = linesWith(log, "@params ");
    TEST_ASSERT_EQUAL_MESSAGE(1, static_cast<int>(header.size()), log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(isJson(header[0]), header[0].c_str());
    TEST_ASSERT_TRUE(contains(header[0], "\"build\":\"freestyle5\""));
    TEST_ASSERT_TRUE_MESSAGE(contains(header[0], "\"frame\":{\"type\":\"Quad X\",\"motors\":[[-0.71,0.71,\"cw\",false],"), header[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(header[0], "\"motorTestMax\":30,\"dshotCommands\":false,\"uarts\":[[1,1,1],[2,1,1],[3,1,1],[4,1,1],[6,1,1],[7,1,1],[8,1,1]],\"gyroHw\":[[250,500],[500,250],[500,150],[1000,80]],\"margin\":{\"gm\":"), header[0].c_str());   // MULTISHOT; UART Matek H743 (P63); фильтр чипа (065)
    const auto lines = linesWith(log, "@param ");
    TEST_ASSERT_EQUAL(copter::PARAM_COUNT, static_cast<int>(lines.size()));
    for (const std::string& l : lines) TEST_ASSERT_TRUE_MESSAGE(isJson(l), l.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(lines[copter::PARAM_P_ROLL], "{\"name\":\"p_roll\",\"type\":\"int\",\"group\":\"pid\","
                                                                   "\"scope\":\"pid\",\"min\":0,\"max\":250,\"default\":"),
                             lines[copter::PARAM_P_ROLL].c_str());
    TEST_ASSERT_TRUE(contains(lines[copter::PARAM_P_ROLL], "\"value\":50,\"set\":true,\"profiles\":[50,"));
    TEST_ASSERT_TRUE(contains(lines[copter::PARAM_TUNE_SOURCE], "\"options\":[\"MODEL\",\"BETAFLIGHT\"]"));
    TEST_ASSERT_TRUE(contains(lines[copter::PARAM_COPTER_BUILD], "\"from\":\"table\""));
    TEST_ASSERT_TRUE(contains(lines[copter::PARAM_COPTER_MASS_G], "\"from\":\"build\""));
    const auto rcLine = linesWith(log, "@rc ");
    TEST_ASSERT_EQUAL(1, static_cast<int>(rcLine.size()));
    TEST_ASSERT_TRUE_MESSAGE(isJson(rcLine[0]), rcLine[0].c_str());
    TEST_ASSERT_TRUE(contains(rcLine[0], "\"map\":\"AETR1234\""));
    TEST_ASSERT_TRUE(contains(rcLine[0], "\"fallback\":[[0,0,0,1700,2100,0,0],[1,1,2,900,1300,0,0]"));
    const auto adjLine = linesWith(log, "@adj ");
    TEST_ASSERT_EQUAL(1, static_cast<int>(adjLine.size()));
    TEST_ASSERT_EQUAL_STRING("{\"rows\":[]}", adjLine[0].c_str());
    const auto modes = linesWith(log, "@modes ");
    TEST_ASSERT_EQUAL(1, static_cast<int>(modes.size()));
    TEST_ASSERT_TRUE(isJson(modes[0]));
    TEST_ASSERT_TRUE(contains(modes[0], "[40,\"USER1\",true]"));
    // каждая строка влезает в очередь USB CDC целиком (у H743 — 16 × 64 байта),
    // иначе она не уйдёт никогда
    for (const std::string& l : lines) TEST_ASSERT_TRUE_MESSAGE(l.size() < 1000, l.c_str());
    TEST_ASSERT_TRUE(rcLine[0].size() < 1000);
    TEST_ASSERT_TRUE(modes[0].size() < 1000);

    // set: в ОЗУ, ARM запрещён (MSP), пока не save
    host("set p_pitch 47");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@set {\"name\":\"p_pitch\",\"ok\":true,\"value\":47,\"margin\":{\"gm\":"), log.c_str());
    // модель для ступеньки во вкладке «PID»: P тангажа — уже новый (47 в единицах прошивки)
    {
        const auto set = linesWith(log, "@set ");
        TEST_ASSERT_EQUAL(1, static_cast<int>(set.size()));
        TEST_ASSERT_TRUE(contains(set[0], "\"name\":\"p_pitch\""));
        TEST_ASSERT_TRUE_MESSAGE(isJson(set[0]), set[0].c_str());
        TEST_ASSERT_TRUE_MESSAGE(contains(set[0], "\"model\":{\"loop\":"), set[0].c_str());
        TEST_ASSERT_TRUE(contains(set[0], "\"ax\":[["));
        const size_t at = set[0].find("\"ax\":[[");
        TEST_ASSERT_TRUE(at != std::string::npos);
        double k = 0, p = 0;
        TEST_ASSERT_EQUAL(2, sscanf(set[0].c_str() + set[0].find("],[", at) + 3, "%lf,%lf", &k, &p));
        TEST_ASSERT_TRUE(k > 0.0);
        TEST_ASSERT_FLOAT_WITHIN(0.02, copter::bfToGain(copter::PidTerm::P, 1, 47.0f) * 1e6, p);
        TEST_ASSERT_TRUE(set[0].size() < 1000);
    }
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_MSP);
    host("set p_pitch = 300");
    host("set nonsense 1");
    run(rc, 0.1);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@set {\"name\":\"p_pitch\",\"ok\":false,\"error\":\"допустимо 0 - 250\",\"value\":47}"),
                             log.c_str());
    TEST_ASSERT_TRUE(contains(log, "@set {\"name\":\"nonsense\",\"ok\":false,\"error\":\"нет такой настройки\"}"));
    host("aux 0 0 0 1700 2100 0 0");
    host("map TAER");
    host("vtx 0 2 0 0 1 900 1300");   // мощность — тумблером AUX3
    run(rc, 0.1);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@rc {\"map\":\"TAER1234\""), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "\"aux\":[[0,0,0,1700,2100,0,0]]"));
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "\"vtx\":[[0,2,0,0,1,900,1300]]"), log.c_str());
    host("adjrange 0 0 1 1700 2100 18 2 0 0");
    host("adjrange 1 0 1 1700 2100 99 2 0 0");
    run(rc, 0.1);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@adj {\"rows\":[[0,1,1700,2100,18,2,0,0]]}"), log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "\"adjrange\""), log.c_str());   // ошибка на функцию 99
    // 155: лента — ответ "@led" и в худшем случае (32 светодиода со всем) влезает в очередь USB
    {
        char err[96];
        for (int i = 0; i < 31; ++i)
        {
            char row[48];
            snprintf(row, sizeof(row), "%d 15,15:NESWUD:RTYOBVIW:15", i);
            TEST_ASSERT_TRUE(copterParams.ledStrip().parseLedCommand(row, err, sizeof(err)));
        }
        for (int i = 0; i < 16; ++i)
        {
            char row[24];
            snprintf(row, sizeof(row), "%d 359,255,255", i);
            TEST_ASSERT_TRUE(copterParams.ledStrip().parseColorCommand(row, err, sizeof(err)));
        }
    }
    host("led 31 15,15:NESWUD:RTYOBVIW:15");
    run(rc, 0.1);
    log = takeSerial();
    const auto ledLine = linesWith(log, "@led ");
    TEST_ASSERT_EQUAL(1, static_cast<int>(ledLine.size()));
    TEST_ASSERT_TRUE_MESSAGE(isJson(ledLine[0]), ledLine[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(ledLine[0].size() < 1000, ledLine[0].c_str());
    TEST_ASSERT_TRUE(contains(ledLine[0], "\"max\":32"));
    copterParams.ledStrip().reset();
    host("revert");
    run(rc, 0.05);
    TEST_ASSERT_TRUE(contains(takeSerial(), "@revert {\"ok\":true}"));
    TEST_ASSERT_FALSE(copterConsole.appUnsaved());
    TEST_ASSERT_TRUE(copterParams.rc().mapIsDefault());

    host("set p_pitch 47");
    host("save");
    run(rc, 0.1);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@save {\"ok\":true,\"stored\":true,\"margin\":{\"gm\":"), log.c_str());
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, copter::bfToGain(copter::PidTerm::P, 1, 47.0f), copterController.getTune().pitch.p);
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_MSP);

    host("id");
    host("live");
    run(rc, 0.2);
    log = takeSerial();
    const auto id = linesWith(log, "@id ");
    TEST_ASSERT_EQUAL_MESSAGE(1, static_cast<int>(id.size()), log.c_str());
    TEST_ASSERT_TRUE(isJson(id[0]));
    TEST_ASSERT_TRUE(contains(id[0], "\"vehicle\":\"copter\""));
    TEST_ASSERT_TRUE(contains(id[0], "\"config\":\"\",\"plane\":\"\""));   // без Project.h — пусто
    const auto live = linesWith(log, "@live ");
    TEST_ASSERT_TRUE(live.size() >= 2);
    TEST_ASSERT_TRUE_MESSAGE(isJson(live[0]), live[0].c_str());
    TEST_ASSERT_TRUE(contains(live[0], "\"state\":\"DISARMED\",\"mode\":\"ANGLE\""));
    TEST_ASSERT_TRUE(contains(live[0], "\"motors\":[0.000,0.000,0.000,0.000]"));
    TEST_ASSERT_TRUE(contains(live[0], "\"modes\":[1]"));
    // курс: источника нет (компас не подключён, полёта не было) — ни "mag", ни "pos" в кадре
    TEST_ASSERT_TRUE(contains(live[0], "\"hsrc\":\"NONE\""));
    TEST_ASSERT_FALSE(contains(live[0], "\"mag\":"));
    TEST_ASSERT_FALSE(contains(live[0], "\"pos\":"));
    TEST_ASSERT_FALSE(contains(live[0], "\"prot\":"));   // защиты не работают
    // вкладка «Датчики»: гироскоп и акселерометр в осях рамы, температура чипа, барометр
    TEST_ASSERT_TRUE_MESSAGE(contains(live[0], "\"sens\":{\"ok\":true,\"g\":["), live[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(live[0], ",\"it\":"), live[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(live[0], ",\"baro\":["), live[0].c_str());
    TEST_ASSERT_FALSE(contains(live[0], "\"dynidle\":"));   // dynamic idle выключен — поля нет
    // включили: добавка 0, оборотов нет (моторы стоят, DShot молчит)
    host("set dyn_idle_min_rpm 35");
    host("save");
    run(rc, 0.2);
    log = takeSerial();
    TEST_ASSERT_EQUAL_FLOAT(3500.0f, copterController.getTune().dynIdle.minRpm);
    const auto liveDyn = linesWith(log, "@live ");
    TEST_ASSERT_TRUE(liveDyn.size() >= 1);
    TEST_ASSERT_TRUE_MESSAGE(contains(liveDyn.back(), "\"dynidle\":{\"inc\":0.000,\"rpm\":0}"), liveDyn.back().c_str());
    host("set dyn_idle_min_rpm 0");
    host("save");
    run(rc, 0.1);
    takeSerial();

    // проверка моторов: ползунок держится, пока приложение повторяет
    host("motor 1 12");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@motor {\"ok\":true,\"max\":30,\"m\":[0.0,12.0,0.0,0.0]}"), log.c_str());
    TEST_ASSERT_TRUE(copterController.motorTestActive());
    host("motor all 50");
    run(rc, 0.05);
    TEST_ASSERT_TRUE(contains(takeSerial(), "\"m\":[30.0,30.0,30.0,30.0]"));
    run(rc, 1.1);
    TEST_ASSERT_FALSE(copterController.motorTestActive());
    host("motor 0 10");
    host("motor stop");
    host("motor x");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE(contains(log, "\"m\":[0.0,0.0,0.0,0.0]"));
    TEST_ASSERT_TRUE(contains(log, "@error {\"cmd\":\"motor\""));
    TEST_ASSERT_FALSE(copterController.motorTestActive());
    // команды регуляторам — только DShot
    host("dshot 0 1");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@error {\"cmd\":\"dshot\",\"error\":\"регуляторы не DShot\"}"), log.c_str());

    // заармленному менять нельзя
    run(rc, 2.5);
    host("live");
    armWith(rc, Channels::ARM);
    TEST_ASSERT_TRUE(copterController.isArmed());
    host("set p_pitch 40");
    run(rc, 0.05);
    log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "@error {\"cmd\":\"set\",\"error\":\"только без ARM\"}"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "\"arm\":true"));
    host("live 0");
    rc.set(Channels::ARM, 1000);
    run(rc, 0.1);
    takeSerial();
}

// 158–163: конфигуратор Betaflight по той же USB-консоли — кадры MSP среди
// клавиш и строк приложения; запрет ARM от конфигуратора — флаг MSP; diff из
// BF с save посередине — хвост вставки не уходит в консоль клавишами.
void test_msp_over_usb_console()
{
    RcChannels rc;
    run(rc, 0.05);
    takeSerial();
    // MSP_API_VERSION: ответ $M> 3 1 | 0 1 46 | xor
    Serial.pushRx(std::string("$M<\x00\x01\x01", 6));
    run(rc, 0.01);
    std::string out = takeSerial();
    const std::string expect = std::string("$M>\x03\x01\x00\x01\x2e", 8) + static_cast<char>(3 ^ 1 ^ 0 ^ 1 ^ 46);
    TEST_ASSERT_TRUE_MESSAGE(out.find(expect) != std::string::npos, "нет ответа MSP_API_VERSION");
    // FC_VARIANT — BTFL
    Serial.pushRx(std::string("$M<\x00\x02\x02", 6));
    run(rc, 0.01);
    TEST_ASSERT_TRUE(takeSerial().find("BTFL") != std::string::npos);

    // MSP_SET_ARMING_DISABLED 1 — ARM запрещён флагом MSP, пока конфигуратор на связи
    Serial.pushRx(std::string("$M<\x01\x63\x01", 6) + static_cast<char>(1 ^ 0x63 ^ 1));
    run(rc, 0.05);
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_MSP);
    run(rc, 3.5);   // конфигуратор замолчал — флаг снят
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_MSP);
    takeSerial();

    // diff из BF целиком, save внутри batch: сводка, сохранение, хвост — не клавиши
    Serial.pushRx("#\r\nbatch start\r\nresource MOTOR 1 B06\r\nset motor_poles = 12\r\nsave\r\n"
                  "# end the command batch\r\nbatch end\r\nDm\r\n");
    run(rc, 0.2);
    out = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(out, "# вставлено: применено 1 строк; не перенесено 1: resource"), out.c_str());
    TEST_ASSERT_TRUE(contains(out, "Сохранено"));
    TEST_ASSERT_FALSE_MESSAGE(contains(out, "Проверка моторов"), out.c_str());   // 'm' хвоста не нажат
    TEST_ASSERT_EQUAL_FLOAT(12.0f, copterParams.value(copter::PARAM_MOTOR_POLES));
    run(rc, 0.5);   // окно, в котором хвост вставки глушится, прошло
    Serial.pushRx("#set motor_poles = 14\r\nsave\r\n");
    run(rc, 0.6);
    takeSerial();
}

// 154 / 161: цифровые очки на UART «MSP» платы (Matek H743: UART7, RX PE7,
// TX PE8). Чипа аналогового OSD в этой сборке нет — экран идёт только в очки
// по MSP DisplayPort, как только они начали опрашивать полётник.
void test_osd_in_digital_goggles_over_msp()
{
    TEST_ASSERT_TRUE_MESSAGE(contains(bootLog, "Порт MSP для очков и видеопередатчика: 115200"), bootLog.c_str());
    HardwareSerial& wire = port(PE7);
    TEST_ASSERT_EQUAL_UINT32(115200, wire.baudRate());
    const fake::TaskRecord* osd = fake::findTask("osd");
    TEST_ASSERT_NOT_NULL_MESSAGE(osd, "задача OSD не запущена, хотя порт очков есть");

    DisplayPortGoggles goggles;
    RcChannels rc;
    // полётный цикл каждый такт, задача OSD — раз в 50 тактов; всё, что ушло в UART, — в очки
    auto spin = [&](double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 1000); ++i)
        {
            if (i % 50 == 0) fake::runTask(*osd, 1);
            tick(&rc);
            goggles.feed(wire.takeTx());
        }
    };
    auto ask = [&](uint8_t cmd, const std::vector<uint8_t>& data = {}) {
        const std::vector<uint8_t> f = DisplayPortGoggles::request(cmd, data);
        wire.pushRx(f.data(), f.size());
    };
    auto sameAsFirmwareScreen = [&]() {
        for (uint8_t r = 0; r < osdScreen.rowCount(); ++r)
        {
            std::string row;
            for (uint8_t c = 0; c < osdScreen.colCount(); ++c) row += static_cast<char>(osdScreen.at(r, c));
            TEST_ASSERT_EQUAL_STRING_MESSAGE(row.c_str(), goggles.row(r).c_str(), "в очках не тот экран, что собрала прошивка");
        }
    };

    // osd_displayport_device = AUTO: пока на порту тихо, полётник молчит
    wire.clearTx();
    spin(0.3);
    TEST_ASSERT_EQUAL(0, goggles.frames);
    TEST_ASSERT_EQUAL(0, goggles.stray);
    TEST_ASSERT_FALSE(osdOutput.msp);
    TEST_ASSERT_TRUE(osdOutput.port);

    // очки включились: спросили ARM — OSD пошёл, размер пока аналоговый 30 × 16
    ask(101);
    spin(0.3);
    TEST_ASSERT_TRUE_MESSAGE(goggles.clean(), goggles.text().c_str());
    TEST_ASSERT_EQUAL(1, goggles.replyCount[101]);
    TEST_ASSERT_TRUE(goggles.draws >= 2);
    TEST_ASSERT_TRUE(osdOutput.msp);
    TEST_ASSERT_EQUAL_UINT8(30, osdOutput.cols);
    sameAsFirmwareScreen();
    TEST_ASSERT_TRUE_MESSAGE(contains(goggles.text(), "ANGL"), goggles.text().c_str());   // режим полёта на месте

    // очки сообщили свой экран 53 × 20 — дальше рисуем под него (HD), настройки при этом не тронуты
    goggles.resize(53, 20);
    ask(188, { 53, 20 });
    spin(0.3);
    TEST_ASSERT_TRUE_MESSAGE(goggles.clean(), goggles.text().c_str());
    TEST_ASSERT_EQUAL(1, goggles.replyCount[188]);
    TEST_ASSERT_EQUAL_UINT8(53, osdOutput.cols);
    TEST_ASSERT_EQUAL_UINT8(20, osdOutput.rows);
    TEST_ASSERT_TRUE(osdOutput.hd);
    TEST_ASSERT_EQUAL_UINT8(53, osdScreen.colCount());
    sameAsFirmwareScreen();
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_MSP);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, copterParams.value(copter::PARAM_VCD_VIDEO_SYSTEM));
    ask(189);
    spin(0.05);
    TEST_ASSERT_EQUAL_UINT8(53, goggles.replies[189][0]);
    TEST_ASSERT_EQUAL_UINT8(20, goggles.replies[189][1]);

    // элемент у правого края большого экрана доходит до очков
    const float timerWas = copterParams.value(copter::PARAM_OSD_TIM_2_POS);
    copterParams.setValue(copter::PARAM_OSD_TIM_2_POS, 0, static_cast<float>(copter::osdPos(46, 19)));
    spin(0.3);
    sameAsFirmwareScreen();
    TEST_ASSERT_EQUAL_HEX8(copter::osdsym::FLY_TIME, static_cast<uint8_t>(goggles.row(19)[46]));
    TEST_ASSERT_EQUAL_STRING("00:", goggles.row(19).substr(47, 3).c_str());
    copterParams.setValue(copter::PARAM_OSD_TIM_2_POS, 0, timerWas);

    // приложению — в живом кадре: куда рисуем, какой экран, кто на порту
    takeSerial();
    host("live");
    spin(0.2);
    host("live 0");
    spin(0.05);
    const std::string log = takeSerial();
    const auto live = linesWith(log, "@live ");
    TEST_ASSERT_TRUE(live.size() >= 1);
    TEST_ASSERT_TRUE_MESSAGE(isJson(live.back()), live.back().c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(live.back(), "\"osd\":{\"chip\":false,\"msp\":true,\"c\":53,\"r\":20,\"hd\":true,"
                                                   "\"port\":true,\"dev\":true,\"devc\":true,\"vtx\":false,\"req\":"),
                             live.back().c_str());

    // передатчик на MSP (HDZero, Walksnail): спросил свои настройки — получает их и дальше при каждой смене
    ask(88);
    spin(0.1);   // статус для приложения обновляет задача OSD — дать ей пройти ещё раз
    TEST_ASSERT_EQUAL(2, goggles.replyCount[88]);            // ответ и первый кадр без запроса
    TEST_ASSERT_EQUAL_UINT8(5, goggles.replies[88][0]);      // VTXDEV_MSP
    TEST_ASSERT_EQUAL_UINT8(1, goggles.replies[88][7]);      // готов
    TEST_ASSERT_TRUE(osdOutput.mspVtx);
    const float channelWas = copterParams.value(copter::PARAM_VTX_CHANNEL);
    const uint8_t channelNew = channelWas > 5.5f ? 2 : 6;
    copterParams.setValue(copter::PARAM_VTX_CHANNEL, 0, channelNew);   // как VTX Admin с пульта
    spin(0.05);
    TEST_ASSERT_EQUAL(3, goggles.replyCount[88]);
    TEST_ASSERT_EQUAL_UINT8(channelNew, goggles.replies[88][2]);
    spin(0.3);
    TEST_ASSERT_EQUAL(3, goggles.replyCount[88]);            // без изменений — без лишних кадров
    copterParams.setValue(copter::PARAM_VTX_CHANNEL, 0, channelWas);
    spin(0.05);

    // osd_displayport_device = MAX7456: экран отдан очкам (RELEASE, один раз) и тишина
    copterParams.setValue(copter::PARAM_OSD_DISPLAYPORT_DEVICE, 0, 2.0f);
    applySettings();
    spin(0.3);
    TEST_ASSERT_EQUAL(1, goggles.releases);
    TEST_ASSERT_TRUE(goggles.released);
    const int drawsBefore = goggles.draws;
    spin(0.3);
    TEST_ASSERT_EQUAL(drawsBefore, goggles.draws);
    TEST_ASSERT_FALSE(osdOutput.msp);
    // на запросы порт отвечает по-прежнему
    ask(101);
    spin(0.05);
    TEST_ASSERT_EQUAL(2, goggles.replyCount[101]);
    // вернули AUTO — рисует снова
    copterParams.setValue(copter::PARAM_OSD_DISPLAYPORT_DEVICE, 0, 1.0f);
    applySettings();
    spin(0.3);
    TEST_ASSERT_TRUE(goggles.draws > drawsBefore);
    TEST_ASSERT_FALSE(goggles.released);
    TEST_ASSERT_TRUE_MESSAGE(goggles.clean(), goggles.text().c_str());
    sameAsFirmwareScreen();
    takeSerial();
}

// 080: DShot на таймере с DMA. Моторы Matek H743 S1–S4 (TIM1 CH2/CH3, TIM2
// CH1/CH2) и S7/S8 (TIM4 CH1/CH2): три таймера, у каждого свой burst.
// Буфер, что ушёл бы в TIMx_DMAR, расшифровывается обратно в кадры:
// длительности «1»/«0», пауза в конце, CRC, значение газа.
namespace
{
    const int16_t DSHOT_PINS[] = { PB0, PB1, PA0, PA1, PD12, PD13 };

    // Кадр мотора на таймере timer, канал (от первого канала burst) k.
    uint16_t sentFrame(const Stm32Dshot& d, int timer, uint8_t timerIndex, uint8_t k)
    {
        const fake::DshotDmaRecord* r = fake::dshotDma(timer);
        TEST_ASSERT_NOT_NULL(r);
        TEST_ASSERT_EQUAL_UINT32(copter::dshot::FRAME_SLOTS * r->burst, r->sent.size());
        uint16_t f = 0;
        TEST_ASSERT_TRUE_MESSAGE(copter::dshot::decodeBurst(r->sent.data(), r->burst, k, d.bitTicks(timerIndex), f),
                                 "не кадр DShot");
        return f;
    }
}

void test_dshot_frames_on_timer_dma()
{
    fake::dshotDmaReset();
    static Stm32Dshot d;
    TEST_ASSERT_EQUAL_UINT8(6, d.begin(DSHOT_PINS, 6, copter::EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT8(3, d.timerCount());
    // 240 МГц, DShot600: бит 400 тактов, «1» — 300, «0» — 150
    const copter::dshot::BitTicks t = d.bitTicks(0);
    TEST_ASSERT_EQUAL_UINT32(400, t.period);
    TEST_ASSERT_EQUAL_UINT32(300, t.one);
    TEST_ASSERT_EQUAL_UINT32(150, t.zero);
    const fake::DshotDmaRecord* tim1 = fake::dshotDma(1);
    TEST_ASSERT_NOT_NULL(tim1);
    TEST_ASSERT_EQUAL_UINT8(2, tim1->firstChannel);   // CH2..CH3
    TEST_ASSERT_EQUAL_UINT8(2, tim1->burst);
    TEST_ASSERT_EQUAL_UINT8(1, fake::dshotDma(2)->firstChannel);
    TEST_ASSERT_EQUAL_UINT8(1, fake::dshotDma(4)->firstChannel);

    // не заармлен — «стоп» (0) на всех
    const float zero[6] = {};
    d.write(zero, false);
    TEST_ASSERT_EQUAL_UINT32(3, d.framesSent());
    for (uint8_t k = 0; k < 2; ++k)
    {
        TEST_ASSERT_EQUAL_HEX16(copter::dshot::frame(0, false, false), sentFrame(d, 1, 0, k));
        TEST_ASSERT_EQUAL_HEX16(copter::dshot::frame(0, false, false), sentFrame(d, 2, 1, k));
    }

    // газ: значение = 48 + доля x 1999, CRC верная, мотор — на своём канале
    const float cmd[6] = { 0.0f, 1.0f, 0.5f, 0.25f, 0.75f, 0.1f };
    d.write(cmd, true);
    const uint16_t f0 = sentFrame(d, 1, 0, 0);
    TEST_ASSERT_TRUE(copter::dshot::frameValid(f0, false));
    TEST_ASSERT_EQUAL_UINT16(48, f0 >> 5);
    TEST_ASSERT_EQUAL_UINT16(2047, sentFrame(d, 1, 0, 1) >> 5);
    TEST_ASSERT_EQUAL_UINT16(1048, sentFrame(d, 2, 1, 0) >> 5);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.25f, true), sentFrame(d, 2, 1, 1) >> 5);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.75f, true), sentFrame(d, 4, 2, 0) >> 5);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.1f, true), d.value(5));
    TEST_ASSERT_EQUAL_UINT32(2, fake::dshotDma(4)->starts);

    // DShot300 на том же таймере — бит вдвое длиннее; частота цикла — с запасом
    static Stm32Dshot slow;
    fake::dshotDmaReset();
    TEST_ASSERT_EQUAL_UINT8(2, slow.begin(DSHOT_PINS + 2, 2, copter::EscProtocol::DSHOT300));
    TEST_ASSERT_EQUAL_UINT32(800, slow.bitTicks(0).period);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 26.67f, copter::dshot::frameUs(copter::EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT32(18750, copter::dshot::maxLoopHz(copter::EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT32(9375, copter::dshot::maxLoopHz(copter::EscProtocol::DSHOT300));
    TEST_ASSERT_EQUAL_UINT32(4687, copter::dshot::maxLoopHz(copter::EscProtocol::DSHOT150));
    TEST_ASSERT_EQUAL_UINT32(0, copter::dshot::maxLoopHz(copter::EscProtocol::ONESHOT125));

    // не DShot — ничего не настраивается; через Stm32MotorOutput — тот же драйвер
    TEST_ASSERT_EQUAL_UINT8(0, slow.begin(DSHOT_PINS, 2, copter::EscProtocol::ONESHOT125));
    static Stm32MotorOutput out;
    fake::dshotDmaReset();
    TEST_ASSERT_TRUE(out.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT8(4, out.attached());
    TEST_ASSERT_TRUE(out.isAttached(3));
    out.write(cmd, true);
    TEST_ASSERT_EQUAL_UINT16(2047, out.dshotOutput().value(1));
}

// Команды DShot — очередью: 10 кадров с битом телеметрии, только пока
// моторы стоят (и уже 10 мс), потом пауза; turtle mode — смена направления
// всем, моторы стоят, пока команда не ушла. Поток DMA занят (цикл короче
// кадра) — кадр пропускается; у таймера нет потока DMA — его моторы не выходы.
void test_dshot_commands_skips_and_missing_dma()
{
    fake::dshotDmaReset();
    static Stm32Dshot d;
    TEST_ASSERT_EQUAL_UINT8(4, d.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600));
    const float zero[4] = {};
    const float hover[4] = { 0.3f, 0.3f, 0.3f, 0.3f };

    TEST_ASSERT_TRUE(d.sendCommand(0xFF, copter::dshot::SPIN_DIRECTION_2));
    TEST_ASSERT_FALSE(d.sendCommand(0, 0));    // не команда — ничего
    TEST_ASSERT_FALSE(d.sendCommand(0, 60));   // это газ, не команда
    TEST_ASSERT_FALSE(d.sendCommand(4, 1));    // мотора 5 нет
    TEST_ASSERT_TRUE(d.commandPending());
    TEST_ASSERT_TRUE(d.commandsAvailable());
    TEST_ASSERT_EQUAL_UINT8(copter::dshot::CommandQueue::CAPACITY - 1, d.commandsFree());
    d.write(hover, false);   // после включения — сначала 10 мс «стоп»
    fake::advanceUs(5000);
    d.write(zero, false);
    TEST_ASSERT_EQUAL_UINT16(0, d.value(1));
    fake::advanceUs(5000);
    for (int i = 0; i < 10; ++i)
    {
        d.write(zero, false);
        fake::advanceUs(125);
        const uint16_t f = sentFrame(d, 1, 0, 0);
        TEST_ASSERT_EQUAL_UINT16(copter::dshot::SPIN_DIRECTION_2, f >> 5);
        TEST_ASSERT_EQUAL_UINT16(1, (f >> 4) & 1);   // бит телеметрии
        TEST_ASSERT_TRUE(copter::dshot::frameValid(f, false));
    }
    d.write(zero, false);
    TEST_ASSERT_EQUAL_HEX16(copter::dshot::frame(0, false, false), sentFrame(d, 2, 1, 1));
    fake::advanceUs(1000);
    d.write(zero, false);
    TEST_ASSERT_FALSE(d.commandPending());

    // turtle mode: «наоборот» всем, и пока команда не ушла — моторы стоят
    fake::advanceUs(20000);
    d.setReversed(true);
    TEST_ASSERT_TRUE(d.isReversed());
    d.write(hover, true);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::SPIN_DIRECTION_REVERSED, d.value(0));
    for (int i = 0; i < 12; ++i)
    {
        fake::advanceUs(125);
        d.write(hover, true);
    }
    TEST_ASSERT_EQUAL_UINT16(0, d.value(2));     // пауза после команды — ещё «стоп»
    fake::advanceUs(1000);
    d.write(hover, true);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.3f, true), d.value(2));
    const float turtle[4] = { 0.5f, 0.5f, copter::MOTOR_STOP, copter::MOTOR_STOP };
    d.write(turtle, true);
    TEST_ASSERT_EQUAL_UINT16(0, d.value(3));     // мотор другой стороны стоит
    d.setReversed(false);                        // DISARM — обратно
    d.write(zero, false);
    fake::advanceUs(10000);
    d.write(zero, false);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::SPIN_DIRECTION_NORMAL, d.value(1));
    for (int i = 0; i < 12; ++i)
    {
        fake::advanceUs(125);
        d.write(zero, false);
    }
    fake::advanceUs(1000);
    d.write(zero, false);
    TEST_ASSERT_FALSE(d.commandPending());

    // поток занят прошлым кадром — новый пропускается, буфер не трогается
    fake::dshotDmaSlow() = true;
    d.write(hover, true);
    const uint32_t starts = fake::dshotDma(2)->starts;
    const uint32_t skipped = d.framesSkipped();
    d.write(zero, false);
    TEST_ASSERT_EQUAL_UINT32(starts, fake::dshotDma(2)->starts);
    TEST_ASSERT_EQUAL_UINT32(skipped + 2, d.framesSkipped());
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.3f, true), sentFrame(d, 2, 1, 0) >> 5);
    fake::dshotDmaFinish();
    d.write(zero, false);
    TEST_ASSERT_EQUAL_UINT32(starts + 1, fake::dshotDma(2)->starts);

    // у TIM2 нет потока DMA — S3/S4 не выходы
    fake::dshotDmaReset();
    fake::dshotNoDma() = 2;
    TEST_ASSERT_EQUAL_UINT8(2, d.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600));
    TEST_ASSERT_TRUE(d.isAttached(1));
    TEST_ASSERT_FALSE(d.isAttached(2));
    fake::dshotDmaReset();
}

// 081: M1–M8 полётника F405 (AocodaRC: PC6–PC9, PA15, PA8, PB10, PB11) —
// три таймера, у TIM2 каналы 1, 3, 4 (CH2 в burst — всегда 0); все таймеры
// запускаются одним write. AF из заголовка платы выбирает таймер, как у BF
// (PC6–PC9 на AF2 — TIM3); канал занят — следующий вариант пина. Потоки DMA
// разных таймеров не совпадают.
void test_dshot_eight_motors_timers_and_af()
{
    fake::dshotDmaReset();
    const int16_t pins[8] = { PC6, PC7, PC8, PC9, PA15, PA8, PB10, PB11 };
    static Stm32Dshot d;
    TEST_ASSERT_EQUAL_UINT8(8, d.begin(pins, 8, copter::EscProtocol::DSHOT300));
    TEST_ASSERT_EQUAL_UINT8(3, d.timerCount());
    TEST_ASSERT_EQUAL_UINT8(8, d.timerOf(0));
    TEST_ASSERT_EQUAL_UINT8(2, d.timerOf(4));
    TEST_ASSERT_EQUAL_UINT8(1, d.timerOf(5));
    TEST_ASSERT_EQUAL_UINT8(3, d.channelOf(6));
    const fake::DshotDmaRecord* tim2 = fake::dshotDma(2);
    TEST_ASSERT_EQUAL_UINT8(1, tim2->firstChannel);
    TEST_ASSERT_EQUAL_UINT8(4, tim2->burst);
    const float cmd[8] = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f };
    d.write(cmd, true);
    TEST_ASSERT_EQUAL_UINT32(3, d.framesSent());
    for (int t : { 1, 2, 8 }) TEST_ASSERT_EQUAL_UINT32(1, fake::dshotDma(t)->starts);
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.5f, true), sentFrame(d, 2, 1, 0) >> 5);   // M5 — CH1
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.7f, true), sentFrame(d, 2, 1, 2) >> 5);   // M7 — CH3
    TEST_ASSERT_EQUAL_UINT16(copter::dshot::throttleValue(0.8f, true), sentFrame(d, 2, 1, 3) >> 5);   // M8 — CH4
    for (uint8_t slot = 0; slot < copter::dshot::FRAME_SLOTS; ++slot) TEST_ASSERT_EQUAL_UINT32(0, tim2->sent[slot * 4 + 1]);

    // AF2 у PC6–PC9 (как в дампе BF: timer C06 AF2) — TIM3, а не TIM8
    fake::dshotDmaReset();
    const int8_t af[8] = { 2, 2, 2, 2, -1, -1, -1, -1 };
    TEST_ASSERT_EQUAL_UINT8(8, d.begin(pins, 8, copter::EscProtocol::DSHOT300, af, 8));
    TEST_ASSERT_EQUAL_UINT8(3, d.timerOf(0));
    TEST_ASSERT_EQUAL_UINT8(4, d.channelOf(3));
    TEST_ASSERT_NULL(fake::dshotDma(8));
    // такого AF у пина нет — мотор не выход (а не чужой таймер)
    const int8_t wrong[8] = { 9, -1, -1, -1, -1, -1, -1, -1 };
    TEST_ASSERT_EQUAL_UINT8(7, d.begin(pins, 8, copter::EscProtocol::DSHOT300, wrong, 8));
    TEST_ASSERT_FALSE(d.isAttached(0));

    // PA0 и PA5 — оба TIM2 CH1: второй уходит на свой запасной вариант (TIM8 CH1N)
    fake::dshotDmaReset();
    const int16_t clash[2] = { PA0, PA5 };
    TEST_ASSERT_EQUAL_UINT8(2, d.begin(clash, 2, copter::EscProtocol::DSHOT600));
    TEST_ASSERT_EQUAL_UINT8(2, d.timerOf(0));
    TEST_ASSERT_EQUAL_UINT8(8, d.timerOf(1));

    // потоки DMA разных таймеров не совпадают — ни у F405, ни у H743
    const uint8_t timers[6] = { 1, 2, 3, 4, 5, 8 };
    for (int chip = 0; chip < 2; ++chip)
    {
        for (int a = 0; a < 6; ++a)
        {
            dshot_dma::Route ra;
            TEST_ASSERT_TRUE(chip ? dshot_dma::h743(timers[a], ra) : dshot_dma::f405(timers[a], ra));
            for (int b = a + 1; b < 6; ++b)
            {
                dshot_dma::Route rb;
                TEST_ASSERT_TRUE(chip ? dshot_dma::h743(timers[b], rb) : dshot_dma::f405(timers[b], rb));
                TEST_ASSERT_FALSE(ra.dma == rb.dma && ra.stream == rb.stream);
            }
        }
    }
    dshot_dma::Route none;
    TEST_ASSERT_FALSE(dshot_dma::f405(6, none));   // TIM6 — без выходов
    fake::dshotDmaReset();
}

// 087–088: двунаправленный DShot. Линия инвертирована, CRC кадра — тоже;
// ответ регулятора после кадра -> eRPM; ответа нет или он испорчен —
// ошибка; доля ошибок за окно 1000 кадров; dshot_telemetry_info в CLI.
namespace
{
    std::vector<uint8_t> escReplyValue(uint16_t value12, float spb)
    {
        std::vector<uint8_t> out(9, 1);
        const uint32_t line = copter::dshot::telemetryLine(value12);
        for (int b = 20; b >= 0; --b)
        {
            for (int k = 0; k < static_cast<int>(spb); ++k) out.push_back(static_cast<uint8_t>((line >> b) & 1u));
        }
        out.insert(out.end(), 12, 1);
        return out;
    }

    std::vector<uint8_t> escReply(uint32_t periodUs, float spb)
    {
        std::vector<uint8_t> out(9, 1);
        const uint32_t line = copter::dshot::telemetryLine(copter::dshot::periodToTelemetry(periodUs));
        for (int b = 20; b >= 0; --b)
        {
            for (int k = 0; k < static_cast<int>(spb); ++k) out.push_back(static_cast<uint8_t>((line >> b) & 1u));
        }
        out.insert(out.end(), 12, 1);
        return out;
    }
}

void test_dshot_bidirectional_telemetry()
{
    fake::dshotDmaReset();
    static Stm32Dshot d;
    d.setBidirectional(true);
    TEST_ASSERT_EQUAL_UINT8(4, d.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600));
    TEST_ASSERT_TRUE(d.telemetryEnabled());
    TEST_ASSERT_TRUE(fake::dshotDma(1)->inverted);
    const float zero[4] = {};
    d.write(zero, false);   // первый кадр — ответов ещё ждать не от чего
    TEST_ASSERT_TRUE(copter::dshot::frameValid(sentFrame(d, 1, 0, 0), true));   // CRC инверсна
    TEST_ASSERT_FALSE(copter::dshot::frameValid(sentFrame(d, 1, 0, 0), false));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, d.telemetryErrorPercent(0));   // ещё ничего не было

    // S1 (TIM1 CH2) отвечает 500 мкс (120000 eRPM), S3 (TIM2 CH1) — «стоит», S2 и S4 молчат
    fake::DshotReply& s1 = fake::dshotReply(1, 2);
    s1.samples = escReply(500, 3.0f);
    s1.samplesPerBit = 3.0f;
    fake::DshotReply& s3 = fake::dshotReply(2, 1);
    s3.samples = escReply(0, 3.0f);
    s3.samplesPerBit = 3.0f;
    for (int i = 0; i < 999; ++i) d.write(zero, false);
    TEST_ASSERT_TRUE(d.hasTelemetry(0));
    TEST_ASSERT_EQUAL_UINT32(120000, d.erpm(0));
    TEST_ASSERT_TRUE(d.hasTelemetry(2));
    TEST_ASSERT_EQUAL_UINT32(0, d.erpm(2));
    TEST_ASSERT_FALSE(d.hasTelemetry(1));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, d.telemetryErrorPercent(0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, d.telemetryErrorPercent(1));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, d.telemetryErrorPercent(2));

    // половина ответов S1 испорчена: за следующее окно — 50 %
    std::vector<uint8_t> good = s1.samples, bad = s1.samples;
    bad[19] ^= 1u;   // середина 4-го бита (отсчёты 18-20)
    for (int i = 0; i < 1001; ++i)   // первый кадр закрывает прошлое окно
    {
        s1.samples = (i & 1) ? bad : good;
        d.write(zero, false);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 50.0f, d.telemetryErrorPercent(0));
    TEST_ASSERT_EQUAL_UINT32(120000, d.erpm(0));   // последнее верное

    // 091: EDT — S1 вперемешку шлёт температуру, напряжение и ток; обороты не
    // портятся, ошибкой кадры EDT не считаются
    TEST_ASSERT_NULL(d.extended(0));
    const std::vector<uint8_t> edt[3] = { escReplyValue(copter::dshot::edtFrame(copter::dshot::EDT_TEMPERATURE, 52), 3.0f),
                                          escReplyValue(copter::dshot::edtFrame(copter::dshot::EDT_VOLTAGE, 66), 3.0f),
                                          escReplyValue(copter::dshot::edtFrame(copter::dshot::EDT_CURRENT, 14), 3.0f) };
    for (int i = 0; i < 1000; ++i)
    {
        s1.samples = (i % 4 == 3) ? good : edt[i % 4];
        d.write(zero, false);
    }
    TEST_ASSERT_EQUAL_UINT32(120000, d.erpm(0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, d.telemetryErrorPercent(0));
    const copter::EscExtTelemetry* x = d.extended(0);
    TEST_ASSERT_NOT_NULL(x);
    TEST_ASSERT_EQUAL_INT16(52, x->temperatureC);
    TEST_ASSERT_EQUAL_FLOAT(16.5f, x->volts);
    TEST_ASSERT_EQUAL_FLOAT(14.0f, x->amps);
    TEST_ASSERT_NULL(d.extended(2));   // S3 шлёт только обороты

    // без bidir — телеметрии нет
    static Stm32Dshot plain;
    fake::dshotDmaReset();
    plain.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600);
    TEST_ASSERT_FALSE(plain.telemetryEnabled());
    TEST_ASSERT_FALSE(fake::dshotDma(1)->inverted);

    // CLI: dshot_telemetry_info (у этой сборки OneShot125 — «не включено»),
    // motor_poles и dshot_bidir в реестре; смена dshot_bidir — нужна перезагрузка
    Serial.pushRx("#dshot_telemetry_info\r\nget motor_poles\r\nset dshot_bidir = ON\r\nsave\r\n");
    RcChannels rc;
    run(rc, 0.1);
    const std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "Dshot telemetry not enabled"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "motor_poles = 14"));
    TEST_ASSERT_TRUE(contains(log, "dshot_bidir изменён — перезагрузите плату"));
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);
    Serial.pushRx("#set dshot_bidir = OFF\r\nsave\r\n");
    run(rc, 0.1);
    takeSerial();
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);

    // консоль с телеметрией: строка на мотор
    copterConsole.setMotorTelemetry(&d);
    Serial.pushRx("#dshot_telemetry_info\r\nexit\r\n");
    run(rc, 0.05);
    const std::string table = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(table, "Motor    eRPM    RPM     Hz Invalid"), table.c_str());
    TEST_ASSERT_TRUE(contains(table, "    0  120000  17143    286"));
    TEST_ASSERT_TRUE(contains(table, "(ответа не было)"));
    copterConsole.setMotorTelemetry(&motors.dshotOutput());
    fake::dshotDmaReset();
}

// 092: бит телеметрии — одному мотору в одном кадре; ответы по проводу TLM —
// в строку "esc" живых кадров и в ток батареи (current_meter = ESC).
void test_esc_sensor_wire()
{
    fake::dshotDmaReset();
    static Stm32Dshot d;
    TEST_ASSERT_EQUAL_UINT8(4, d.begin(DSHOT_PINS, 4, copter::EscProtocol::DSHOT600));
    const float zero[4] = {};
    d.requestTelemetry(2);
    d.write(zero, false);
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_MESSAGE(i == 2 ? 1 : 0, (d.frame(i) >> 4) & 1u, "бит телеметрии");
    d.write(zero, false);
    TEST_ASSERT_EQUAL(0, (d.frame(2) >> 4) & 1u);   // только один кадр
    fake::dshotDmaReset();

    uint8_t uart = 0;
    for (uint8_t n = 1; n <= 8 && !uart; ++n)
        if (Config::PORT_UART_RX[n] >= 0 && Config::PORT_UART_TX[n] >= 0 && !fake::uartByRx(Config::PORT_UART_RX[n])) uart = n;
    TEST_ASSERT_TRUE_MESSAGE(uart, "нет свободного UART");
    TEST_ASSERT_TRUE(escSensorPort.open(Config::PORT_UART_RX[uart], Config::PORT_UART_TX[uart], false, 115200));
    escSensor.configure(4, 0.5f);
    RcChannels rc;
    run(rc, 5.1);   // регуляторы «грузятся»
    auto frame = [](uint8_t t, uint16_t centiAmps) {
        uint8_t b[10] = { t, 1680 >> 8, 1680 & 0xFF, static_cast<uint8_t>(centiAmps >> 8), static_cast<uint8_t>(centiAmps), 0, 25, 0, 50, 0 };
        b[9] = copter::escsensor::crc8(b, 9);
        return std::string(reinterpret_cast<const char*>(b), 10);
    };
    auto answers = [] {
        uint32_t n = 0;
        for (uint8_t i = 0; i < 4; ++i) n += escSensor.motor(i).frames;
        return n;
    };
    for (uint8_t k = 0; k < 4; ++k)
    {
        // ответ — до следующего такта опроса: его получает спрошенный мотор
        const uint32_t before = answers();
        port(Config::PORT_UART_RX[uart]).pushRx(frame(static_cast<uint8_t>(30 + k), static_cast<uint16_t>(1000 * (k + 1))));
        for (int i = 0; i < 50 && answers() == before; ++i) tick(&rc);
    }
    TEST_ASSERT_TRUE(escSensor.allFresh());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 100.5f, escSensor.totalAmps());
    TEST_ASSERT_EQUAL(33, escSensor.maxTemperatureC());
    takeSerial();
    host("live");
    run(rc, 0.1);
    host("live 0");
    const std::string log = takeSerial();
    const auto live = linesWith(log, "@live ");
    TEST_ASSERT_TRUE_MESSAGE(!live.empty(), log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(isJson(live[0]), live[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(live[0], "\"escsrc\":\"uart\",\"esc\":[["), live[0].c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(live[0], ",16.80,10.00,null,25]"), live[0].c_str());

    // current_meter = ESC: ток батареи — сумма по проводу (у платы был ADC)
    const float meter = copterParams.value(copter::PARAM_CURRENT_METER);
    TEST_ASSERT_TRUE(copterParams.setValue(copter::PARAM_CURRENT_METER, 0, 3));
    applySettings();
    for (uint8_t k = 0; k < 40; ++k)
    {
        port(Config::PORT_UART_RX[uart]).pushRx(frame(30, 2500));
        run(rc, 0.01);
    }
    takeSerial();
    TEST_ASSERT_TRUE(battery.config().currentFromEsc);
    TEST_ASSERT_TRUE_MESSAGE(battery.amps() > 20.0f, std::to_string(battery.amps()).c_str());
    TEST_ASSERT_TRUE(copterParams.setValue(copter::PARAM_CURRENT_METER, 0, meter));
    applySettings();
    takeSerial();
    TEST_ASSERT_FALSE(battery.config().currentFromEsc);
    escSensor.configure(0, 0.0f);
    escSensorPort.close();
}

// 073, 075, 076: протокол, порядок выходов, min_command и холостые — из настроек.
// Протокол и порядок — при включении (поменяли — перезагрузка), «стоп» и
// холостые — сразу.
void test_esc_protocol_order_and_min_command_from_settings()
{
    TEST_ASSERT_EQUAL(static_cast<int>(copter::EscProtocol::ONESHOT125), static_cast<int>(escAtBoot));
    for (uint8_t i = 0; i < 4; ++i) TEST_ASSERT_EQUAL(MOTORS[i], motorPins[i]);
    RcChannels rc;
    Serial.pushRx("#get motor_pwm_protocol\r\nset motor_pwm_protocol = PWM\r\nset motor_output_reordering = 1,0,2,3\r\n"
                  "set min_command = 1050\r\nset dshot_idle_value = 700\r\nsave\r\n");
    run(rc, 0.1);
    std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "motor_pwm_protocol = ONESHOT125"), log.c_str());
    TEST_ASSERT_TRUE(contains(log, "Протокол, частота или порядок выходов моторов изменён — перезагрузите плату"));
    TEST_ASSERT_TRUE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.07f, copterController.getTune().idle);
    TEST_ASSERT_EQUAL(131, pulse(PB0));   // OneShot125 «стоп» при min_command 1050
    // тот же драйвер в PWM: «стоп» — min_command, газ — 1000..2000
    static Stm32MotorOutput pwm;
    const int16_t pin[] = { PA2 };
    pwm.setMinCommand(1050.0f);
    TEST_ASSERT_TRUE(pwm.begin(pin, 1, copter::EscProtocol::PWM, nullptr, 0, 480));
    TEST_ASSERT_EQUAL(1050, pulse(PA2));
    const float half[] = { 0.5f };
    pwm.write(half, true);
    TEST_ASSERT_EQUAL(1500, pulse(PA2));
    const float stopCmd[] = { copter::MOTOR_STOP };
    pwm.write(stopCmd, true);
    TEST_ASSERT_EQUAL(1050, pulse(PA2));

    // Betaflight Configurator: протокол и холостые — MSP_SET_ADVANCED_CONFIG, порядок — MSP2
    msp::Writer w;
    uint8_t adv[] = { 1, 1, 0, 7, 0xE0, 0x01, 0x26, 0x02 };   // DSHOT600, 480 Гц, idle 550
    static msp::Parser in;
    in.cmd = copter::mspcmd::SET_ADVANCED_CONFIG;
    memcpy(in.payload, adv, sizeof(adv));
    in.size = sizeof(adv);
    TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, w, millis()));
    TEST_ASSERT_EQUAL(static_cast<int>(copter::EscProtocol::DSHOT600), static_cast<int>(copterParams.escProtocol()));
    TEST_ASSERT_EQUAL_FLOAT(550.0f, copterParams.value(copter::PARAM_DSHOT_IDLE_VALUE));
    uint8_t order[] = { 4, 3, 2, 1, 0 };
    in.cmd = copter::mspcmd::SET_MOTOR_OUTPUT_REORDERING;
    memcpy(in.payload, order, sizeof(order));
    in.size = sizeof(order);
    TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, w, millis()));
    TEST_ASSERT_EQUAL_UINT8(3, copterParams.motorOutput(0));
    TEST_ASSERT_EQUAL_UINT8(0, copterParams.motorOutput(3));

    // 140: debug_mode — номером BF в хвосте ADVANCED_CONFIG; поля ящика — маской BLACKBOX_CONFIG
    uint8_t advFull[] = { 1, 1, 0, 7, 0xE0, 0x01, 0x26, 0x02, 0, 0, 0, 0, 48, 125, 0, 0, 0, 0, 46 };   // RPM_FILTER
    in.cmd = copter::mspcmd::SET_ADVANCED_CONFIG;
    memcpy(in.payload, advFull, sizeof(advFull));
    in.size = sizeof(advFull);
    TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, w, millis()));
    TEST_ASSERT_EQUAL(static_cast<int>(copter::DebugMode::RPM_FILTER), static_cast<int>(copterParams.value(copter::PARAM_DEBUG_MODE)));
    {
        msp::Writer r;
        in.cmd = copter::mspcmd::ADVANCED_CONFIG;
        in.size = 0;
        TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, r, millis()));
        TEST_ASSERT_TRUE(r.length >= 2);
        TEST_ASSERT_EQUAL_UINT8(46, r.buf[r.length - 2]);
        TEST_ASSERT_EQUAL_UINT8(8, r.buf[r.length - 1]);
    }
    uint8_t bb[] = { 2, 1, 1, 0x20, 0x00, 0, 0x01, 0x08, 0, 0 };   // SDCARD, 1/1, выключить PID и GPS
    in.cmd = copter::mspcmd::SET_BLACKBOX_CONFIG;
    memcpy(in.payload, bb, sizeof(bb));
    in.size = sizeof(bb);
    TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, w, millis()));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, copterParams.value(copter::PARAM_BLACKBOX_DISABLE_PIDS));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, copterParams.value(copter::PARAM_BLACKBOX_DISABLE_GPS));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, copterParams.value(copter::PARAM_BLACKBOX_DISABLE_DEBUG));
    {
        msp::Writer r;
        in.cmd = copter::mspcmd::BLACKBOX_CONFIG;
        in.size = 0;
        TEST_ASSERT_TRUE(copterConsole.mspHandler().process(in, r, millis()));
        uint32_t mask = 0;
        memcpy(&mask, r.buf + r.length - 4, 4);
        TEST_ASSERT_EQUAL_HEX32(copter::BB_FIELD_PID | copter::BB_FIELD_GPS, mask);
    }
    copterParams.reset(copter::PARAM_DEBUG_MODE, 0);
    copterParams.reset(copter::PARAM_BLACKBOX_DISABLE_PIDS, 0);
    copterParams.reset(copter::PARAM_BLACKBOX_DISABLE_GPS, 0);

    copterParams.reset(copter::PARAM_MOTOR_PWM_PROTOCOL, 0);
    copterParams.reset(copter::PARAM_MOTOR_OUTPUT_REORDERING, 0);
    copterParams.reset(copter::PARAM_MIN_COMMAND, 0);
    copterParams.reset(copter::PARAM_DSHOT_IDLE_VALUE, 0);
    copterParams.reset(copter::PARAM_MOTOR_PWM_RATE, 0);
    Serial.pushRx("#save\r\n");
    run(rc, 0.1);
    takeSerial();
    TEST_ASSERT_FALSE(copterController.getStatus().armBlockers & copter::ARM_BLOCK_REBOOT);
    TEST_ASSERT_EQUAL(125, pulse(PB0));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, copterParams.modelTune().idle, copterController.getTune().idle);
}

// 119: телеметрия iBUS и SmartPort на своём UART — один провод (TX), ответ на опрос
// приёмника в следующий такт, приём снова включается, когда ответ ушёл.
void test_rx_telemetry_ibus_and_smartport_port()
{
    RcChannels rc;
    run(rc, 0.1);
    const uint8_t gpsWas = static_cast<uint8_t>(copterParams.value(copter::PARAM_SERIAL_GPS_UART));
    copterParams.setValue(copter::PARAM_SERIAL_GPS_UART, 0, 0);
    copterParams.setValue(copter::PARAM_SERIAL_TLM_UART, 0, 3);
    copterParams.setValue(copter::PARAM_TLM_PROTOCOL, 0, 1);   // IBUS
    setupPorts();
    TEST_ASSERT_TRUE_MESSAGE(contains(takeSerial(), "телеметрия UART3 iBUS"), "лог портов");
    HardwareSerial& wire = port(Config::PORT_UART_TX[3]);   // полудуплекс: один пин — TX
    TEST_ASSERT_TRUE(wire.isHalfDuplex());
    TEST_ASSERT_EQUAL_UINT32(115200, wire.baud());
    TEST_ASSERT_FALSE(wire.isTxInverted());
    run(rc, 0.1);   // снимок данных

    const auto ibusPoll = [&](uint8_t cmd, uint8_t addr) {
        uint8_t f[4] = { 4, static_cast<uint8_t>(cmd | addr), 0, 0 };
        const uint16_t sum = copter::ibus::checksum(f, 2);
        f[2] = static_cast<uint8_t>(sum);
        f[3] = static_cast<uint8_t>(sum >> 8);
        wire.clearTx();
        wire.pushRx(f, 4);
        run(rc, 0.005);
        return wire.takeTx();
    };
    std::string tx = ibusPoll(copter::ibus::CMD_DISCOVER, 1);
    TEST_ASSERT_EQUAL_UINT32(4, tx.size());
    TEST_ASSERT_EQUAL_HEX8(0x81, static_cast<uint8_t>(tx[1]));
    tx = ibusPoll(copter::ibus::CMD_VALUE, 1);   // напряжение, 0,01 В: 6S 25,2 В
    TEST_ASSERT_EQUAL_UINT32(6, tx.size());
    const int cv = static_cast<uint8_t>(tx[2]) | static_cast<uint8_t>(tx[3]) << 8;
    TEST_ASSERT_INT_WITHIN(30, 2520, cv);
    TEST_ASSERT_TRUE(wire.halfDuplexRxCount() > 0);

    // SmartPort: 57600, линия инвертирована (H743 умеет), первый ответ — VFAS
    copterParams.setValue(copter::PARAM_TLM_PROTOCOL, 0, 0);
    setupPorts();
    takeSerial();
    HardwareSerial& sport = port(Config::PORT_UART_TX[3]);
    TEST_ASSERT_EQUAL_UINT32(57600, sport.baud());
    TEST_ASSERT_TRUE(sport.isTxInverted());
    TEST_ASSERT_TRUE(sport.isRxInverted());
    run(rc, 0.1);
    const uint8_t poll[2] = { copter::sport::START, copter::sport::SENSOR_ID };
    sport.pushRx(poll, 2);
    run(rc, 0.005);
    tx = sport.takeTx();
    TEST_ASSERT_TRUE(tx.size() >= 8);
    TEST_ASSERT_EQUAL_HEX8(0x10, static_cast<uint8_t>(tx[0]));
    TEST_ASSERT_EQUAL_HEX8(0x10, static_cast<uint8_t>(tx[1]));   // 0x0210 VFAS
    TEST_ASSERT_EQUAL_HEX8(0x02, static_cast<uint8_t>(tx[2]));
    const uint8_t other[2] = { copter::sport::START, 0x0D };   // чужой датчик — молчим
    sport.pushRx(other, 2);
    run(rc, 0.005);
    TEST_ASSERT_EQUAL_UINT32(0, sport.takeTx().size());

    copterParams.setValue(copter::PARAM_SERIAL_TLM_UART, 0, 0);
    copterParams.setValue(copter::PARAM_SERIAL_GPS_UART, 0, gpsWas);
    setupPorts();
    takeSerial();
    TEST_ASSERT_FALSE(tlmPort.isOpen());
}

// 156: камера RunCam по UART — запрос «кто ты», ответ, кнопка записи с тумблера CAMERA CONTROL 2.
void test_runcam_device_on_uart()
{
    uint8_t uart = 0;
    for (uint8_t n = 1; n <= 8 && !uart; ++n)
        if (Config::PORT_UART_RX[n] >= 0 && Config::PORT_UART_TX[n] >= 0 && !fake::uartByRx(Config::PORT_UART_RX[n])) uart = n;
    TEST_ASSERT_TRUE_MESSAGE(uart, "нет свободного UART");
    if (!rcDevicePort) rcDevicePort = new Stm32EscSensorPort();
    TEST_ASSERT_TRUE(rcDevicePort->open(Config::PORT_UART_RX[uart], Config::PORT_UART_TX[uart], false, 115200));
    camera.uartOpen = true;
    copter::cam::RcDevice::Config dc;
    camera.device.begin(dc, millis());
    RcChannels rc;
    run(rc, 0.05);
    HardwareSerial& cam = port(Config::PORT_UART_RX[uart]);
    const std::string ask = cam.takeTx();
    TEST_ASSERT_EQUAL(3, static_cast<int>(ask.size()));
    TEST_ASSERT_EQUAL_HEX8(0xCC, static_cast<uint8_t>(ask[0]));
    TEST_ASSERT_EQUAL_HEX8(0x00, static_cast<uint8_t>(ask[1]));
    uint8_t reply[5] = { 0xCC, 0x01, 0x0B, 0x00, 0 };   // питание, Wi-Fi, 5 кнопок
    reply[4] = copter::cam::rcdev::crc(reply, 4);
    cam.pushRx(reply, 5);
    run(rc, 0.05);
    TEST_ASSERT_EQUAL(copter::cam::RcDevice::State::READY, camera.device.status());
    Serial.pushRx("#camera\r\ncamera power\r\nexit\r\n");
    run(rc, 0.05);
    const std::string log = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "RunCam: READY (протокол 1, features 0x000B)"), log.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(log, "power отправлено"), log.c_str());
    const std::string sent = cam.takeTx();
    TEST_ASSERT_EQUAL(4, static_cast<int>(sent.size()));
    TEST_ASSERT_EQUAL_HEX8(0x01, static_cast<uint8_t>(sent[1]));
    TEST_ASSERT_EQUAL_HEX8(0x01, static_cast<uint8_t>(sent[2]));
    // то же из Studio: "@camera" и ошибка — тем же кадром @error
    host("camera");
    run(rc, 0.02);
    std::string app = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(app, "@camera {\"cc\":false,\"key\":\"NONE\",\"uart\":true,\"state\":\"READY\",\"ver\":1,\"features\":11,\"menu\":false}"), app.c_str());
    host("camera mode");
    run(rc, 0.02);
    app = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(app, "@error {\"cmd\":\"camera\",\"error\":\"camera: камера не умеет mode"), app.c_str());
    camera.device.stop();
    camera.uartOpen = false;
    rcDevicePort->close();
    takeSerial();
}

int main()
{
    wireUpBoard();
    UNITY_BEGIN();
    RUN_TEST(test_boot_derives_tune_and_holds_escs_at_stop);
    RUN_TEST(test_arm_waits_for_mount_calibration);
    RUN_TEST(test_three_poses_then_arm_spins_motors_at_idle);
    RUN_TEST(test_link_loss_on_ground_disarms);
    RUN_TEST(test_console_tune_report_and_motor_test);
    RUN_TEST(test_gyro_hardware_lpf_sets_chip_register);
    RUN_TEST(test_cli_set_save_and_reboot);
    RUN_TEST(test_aux_moves_arm_and_modes);
    RUN_TEST(test_inflight_adjustment_from_knob);
    RUN_TEST(test_map_and_receiver_protocol_from_cli);
    RUN_TEST(test_status_and_tasks_like_betaflight);
    RUN_TEST(test_copter_build_from_cli);
    RUN_TEST(test_app_protocol_params_set_save);
    RUN_TEST(test_msp_over_usb_console);
    RUN_TEST(test_osd_in_digital_goggles_over_msp);
    RUN_TEST(test_dshot_frames_on_timer_dma);
    RUN_TEST(test_dshot_commands_skips_and_missing_dma);
    RUN_TEST(test_dshot_eight_motors_timers_and_af);
    RUN_TEST(test_dshot_bidirectional_telemetry);
    RUN_TEST(test_esc_sensor_wire);
    RUN_TEST(test_runcam_device_on_uart);
    RUN_TEST(test_esc_protocol_order_and_min_command_from_settings);
    RUN_TEST(test_rx_telemetry_ibus_and_smartport_port);
    return UNITY_END();
}
