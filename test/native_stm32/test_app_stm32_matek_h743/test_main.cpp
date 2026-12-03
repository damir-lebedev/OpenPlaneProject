// ============================================================
// Прошивка целиком на Matek H743-WING V3 (src/stm32/main.cpp, блок пинов
// BOARD_MATEK_H743): датчики на плате — ICM-42688-P (SPI1, CS PC15) и
// DPS310 (I2C2, 0x76); компас QMC6309 — на внешнем разъёме I2C1
// (PB7/PB6), отдельной шине; приёмник на USART6 (PC7), GPS — USART2
// (PD6), MAVLink — UART7 (PE7/PE8), мотор — S1 (PB0), OSD AT7456E — SPI2
// (CS PB12): режим, газ, предупреждения в видео.
//
// Плату поставили в самолёт стрелкой к хвосту. Пока установка IMU не
// откалибрована, ARM со стабилизацией запрещён (в MANUAL — можно); три
// позы — и углы верные, ARM разрешён.
//
// Запуск: pio test -e native-stm32 -f native_stm32/test_app_stm32_matek_h743
// ============================================================

#define BOARD_MATEK_H743
#define SENSOR_KIT SENSOR_KIT_MATEK_H743
#define SENSOR_MAG SENSOR_MAG_QMC6309
#include "../../../src/stm32/main.cpp"

#include <unity.h>

#include "helpers/ChipEmulators.h"
#include "helpers/TestSupport.h"

void setUp() {}
void tearDown() {}

namespace
{
    World world;
    chips::Icm42688 imuChip;
    chips::Spl06 baroChip;    // DPS310 — те же регистры
    chips::Qmc6309 magChip;
    uint32_t lastGpsMs = 0;

    // AT7456E: регистры по SPI, память экрана 30 × 16 — DMAH/DMAL адрес, DMDI символ, DMM бит 2 — стереть.
    struct OsdChipEmulator
    {
        fake::SpiRegisterMapDevice spi;
        uint8_t screen[30 * 16] = {};
        uint16_t address = 0;

        void attach(SPIClass& bus, uint8_t csPin)
        {
            spi.onRegisterWrite = [this](uint8_t reg, uint8_t v) {
                if (reg == 0x04 && (v & 0x04)) memset(screen, 0, sizeof(screen));
                if (reg == 0x05) address = static_cast<uint16_t>((v & 1) << 8 | (address & 0xFF));
                if (reg == 0x06) address = static_cast<uint16_t>((address & 0x100) | v);
                if (reg == 0x07 && address < sizeof(screen)) screen[address] = v;
            };
            bus.attach(csPin, &spi);
        }

        std::string row(uint8_t r) const
        {
            std::string text;
            for (uint8_t c = 0; c < 30; ++c) text += static_cast<char>(screen[r * 30 + c] ? screen[r * 30 + c] : ' ');
            return text;
        }

        std::string all() const
        {
            std::string text;
            for (uint8_t r = 0; r < 16; ++r) text += row(r) + "\n";
            return text;
        }
    };
    OsdChipEmulator osdChipEmu;

    HardwareSerial& port(uint32_t rxPin)
    {
        HardwareSerial* p = fake::uartByRx(rxPin);
        TEST_ASSERT_NOT_NULL_MESSAGE(p, "UART с таким RX не создан");
        return *p;
    }

    void wireUpBoard()
    {
        imuChip.rotationCwDeg = 180;   // плата стрелкой к хвосту
        imuChip.attach(SPI, static_cast<uint8_t>(PC15));
        imuChip.install();
        baroChip.attach(Wire, 0x76);
        baroChip.install();
        TwoWire* external = fake::wireWithSda(PB7);
        TEST_ASSERT_NOT_NULL(external);
        magChip.attach(*external, 0x7C);
        magChip.install();
        osdChipEmu.attach(osdSpi, static_cast<uint8_t>(PB12));
    }

    void syncChips()
    {
        imuChip.update(world);
        magChip.update(world);
        baroChip.update(world);
    }

    void tick(const RcChannels& rc)
    {
        syncChips();
        port(PC7).pushRx(ibusFrame(rc));
        if (millis() - lastGpsMs >= 100)
        {
            lastGpsMs = millis();
            const std::vector<uint8_t> frame = chips::navPvt(world);
            port(PD6).pushRx(std::string(frame.begin(), frame.end()));
        }
        fake::runTask(*fake::findTask("flight"), 1);
    }

    void fly(const RcChannels& rc, double seconds)
    {
        const int ticks = static_cast<int>(seconds * 1000 / Config::LOOP_PERIOD_MS);
        for (int i = 0; i < ticks; ++i) tick(rc);
    }

    RcChannels stabilized()
    {
        RcChannels rc;
        rc.set(Channels::SWC, 1500);
        return rc;
    }
}

void test_boot_finds_sensors_on_board_and_compass_on_external_bus()
{
    syncChips();
    setup();
    const std::string log = takeSerial();

    TEST_ASSERT_TRUE(contains(log, "ICM42688: подключён"));
    TEST_ASSERT_TRUE(contains(log, "DPS310: подключён"));
    TEST_ASSERT_TRUE(contains(log, "QMC6309: подключён"));
    TEST_ASSERT_TRUE(imuSensor.isAvailable() && baroSensor.isAvailable() && magnetometer->isAvailable());

    // SPI1 и обе шины I2C — на пинах Matek; шины экрана нет.
    TEST_ASSERT_EQUAL(PA5, SPI.stm32Pins[0]);
    TEST_ASSERT_EQUAL(PA6, SPI.stm32Pins[1]);
    TEST_ASSERT_EQUAL(PD7, SPI.stm32Pins[2]);
    TEST_ASSERT_EQUAL(PB11, Wire.sdaPin());
    TEST_ASSERT_TRUE(fake::wireWithSda(PB7)->isStarted());
    TEST_ASSERT_NULL(board.secondI2c());

    // Плата на 8 МГц кварца — такты в src/stm32/clock_matek.cpp, здесь
    // их нет; а вот проверка установки IMU — есть.
    TEST_ASSERT_TRUE(contains(imuSensor.getPreflightProblem(), "установка не откалибрована"));
}

void test_osd_chip_found_and_task_started()
{
    TEST_ASSERT_TRUE(osdChip.isPresent());
    TEST_ASSERT_TRUE(osdChip.isPal());   // камеры нет — PAL, как у большинства камер
    TEST_ASSERT_NOT_NULL_MESSAGE(fake::findTask("osd"), "задача OSD не запущена");
    TEST_ASSERT_EQUAL(PB13, osdSpi.stm32Pins[0]);
    TEST_ASSERT_EQUAL(PB15, osdSpi.stm32Pins[2]);
}

// Экран целиком в чип: flush() пишет не больше 60 символов за проход;
// между проходами OSD — такты полёта (rc == nullptr — пульт молчит).
static void drawOsd(const RcChannels* rc)
{
    for (int i = 0; i < 12; ++i)
    {
        for (uint32_t k = 0; k < 50 / Config::LOOP_PERIOD_MS; ++k)
        {
            if (rc) tick(*rc);
            else
            {
                syncChips();
                fake::runTask(*fake::findTask("flight"), 1);
            }
        }
        fake::runTask(*fake::findTask("osd"), 1);
    }
}

void test_osd_shows_mode_warning_and_throttle_in_video()
{
    RcChannels rc;   // MANUAL, без ARM
    rc.set(Channels::SWC, 1000);
    fly(rc, 0.3);
    drawOsd(&rc);
    std::string screen = osdChipEmu.all();
    TEST_ASSERT_TRUE_MESSAGE(contains(osdChipEmu.row(0), "MANU"), screen.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(osdChipEmu.row(9), "DISARMED"), screen.c_str());

    rc.set(Channels::ARM, 2000);
    fly(rc, 0.3);
    rc.set(Channels::THROTTLE, 1500);
    fly(rc, 0.5);
    TEST_ASSERT_TRUE(flightController.isArmed());
    drawOsd(&rc);
    screen = osdChipEmu.all();
    TEST_ASSERT_FALSE_MESSAGE(contains(screen, "DISARMED"), screen.c_str());
    // газ — значок и проценты в строке 2
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(copter::osdsym::THROTTLE, static_cast<uint8_t>(osdChipEmu.row(2)[1]), screen.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(osdChipEmu.row(2), "50"), screen.c_str());

    // связь пропала в воздухе: !FS! и что делает самолёт
    drawOsd(nullptr);
    drawOsd(nullptr);
    screen = osdChipEmu.all();
    TEST_ASSERT_TRUE_MESSAGE(contains(osdChipEmu.row(0), "!FS!"), screen.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(screen, "FS GLIDE") || contains(screen, "FS RTH"), screen.c_str());

    rc = RcChannels();
    rc.set(Channels::SWC, 1000);
    fly(rc, 1.0);
    takeSerial();
}

void test_app_scan_shows_the_external_bus_separately()
{
    Serial.pushRx("\x02" "scan\n");
    tick(RcChannels());
    const std::string scan = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(scan, "@scan {\"sensor\":[{\"a\":118,"), scan.c_str());
    TEST_ASSERT_TRUE_MESSAGE(contains(scan, "\"ext\":[{\"a\":124,"), scan.c_str());
    TEST_ASSERT_TRUE(contains(scan, "\"screen\":null,\"names\":{"));

    // Паспорт для приложения — плата matek-h743, а не общий stm32h743.
    Serial.pushRx("\x02" "id\n");
    tick(RcChannels());
    TEST_ASSERT_TRUE(contains(takeSerial(), "\"board\":\"matek-h743\""));
}

void test_stabilized_arm_waits_for_mount_calibration_manual_does_not()
{
    RcChannels rc = stabilized();
    fly(rc, 0.5);
    rc.set(Channels::ARM, 2000);
    fly(rc, 0.3);
    TEST_ASSERT_FALSE(flightController.isArmed());
    TEST_ASSERT_TRUE(contains(takeSerial(), "ARM отклонён — IMU на плате полётника: установка не откалибрована"));

    // В MANUAL IMU не нужен.
    rc.set(Channels::ARM, 1000).set(Channels::SWC, 1000);
    fly(rc, 0.3);
    rc.set(Channels::ARM, 2000);
    fly(rc, 0.3);
    TEST_ASSERT_TRUE(flightController.isArmed());
    rc.set(Channels::THROTTLE, 1600);
    fly(rc, 0.3);
    TEST_ASSERT_GREATER_THAN(escPower(escUs(1100)), escPower(fake::timerPulseUs(PB0)));   // мотор — S1
    rc.set(Channels::ARM, 1000).set(Channels::THROTTLE, 1000);
    fly(rc, 0.3);
    TEST_ASSERT_FALSE(flightController.isArmed());
    takeSerial();
}

void test_three_poses_fix_the_axes_and_allow_arm()
{
    // Пилот ставит самолёт: ровно, нос вверх, правое крыло вниз — по
    // расписанию времени, чип читает мир при каждом чтении данных.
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
    TEST_ASSERT_TRUE(contains(takeSerial(), "установка сохранена: нос = -X чипа"));
    TEST_ASSERT_NULL(imuSensor.getPreflightProblem());

    // Нос вверх на 15° — прошивка видит тангаж, а не крен.
    world.pitchDeg = 15;
    fly(RcChannels(), 3.0);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 15.0f, imuSensor.getImuData().pitch);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, imuSensor.getImuData().roll);
    world.pitchDeg = 0;
    fly(RcChannels(), 3.0);

    RcChannels rc = stabilized();
    fly(rc, 0.3);
    rc.set(Channels::ARM, 2000);
    fly(rc, 0.3);
    TEST_ASSERT_TRUE(flightController.isArmed());
    TEST_ASSERT_NOT_EQUAL(MODE_MANUAL, autopilot.getMode());
    rc.set(Channels::ARM, 1000);
    fly(rc, 0.2);
    takeSerial();
}

int main()
{
    wireUpBoard();
    UNITY_BEGIN();
    RUN_TEST(test_boot_finds_sensors_on_board_and_compass_on_external_bus);
    RUN_TEST(test_osd_chip_found_and_task_started);
    RUN_TEST(test_osd_shows_mode_warning_and_throttle_in_video);
    RUN_TEST(test_app_scan_shows_the_external_bus_separately);
    RUN_TEST(test_stabilized_arm_waits_for_mount_calibration_manual_does_not);
    RUN_TEST(test_three_poses_fix_the_axes_and_allow_arm);
    return UNITY_END();
}
