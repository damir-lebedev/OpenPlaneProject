// ============================================================
// SITL самолёта: прошивка крыла целиком (src/stm32/main.cpp) на ПК.
//
// Та же склейка, что летает на Matek H743 в Astro-Cargo: автопилот,
// режимы, консоль, живые кадры @live для Studio — только железо
// заменено фейками нативных тестов (test/native/support*), а датчики —
// эмуляторами чипов: ICM-42688 (SPI1), DPS310 (I2C2), компас QMC6309 на
// внешнем I2C, GPS u-blox (UBX NAV-PVT на USART2), делитель батареи.
// Чипы показывают модель test/native/helpers/PlaneSim.h; рули — импульсы
// FlightOutputs, переведённые обратно в отклонения (как SimHarness.h).
//
// Наружу — TCP 127.0.0.1:5762 (--port), протокол тот же, что у SITL
// коптера (src/sitl/main.cpp): поток консоли платы как есть плюс
//   ← "\x02sim rc 1500,1500,1000,1500,1000,...\n" — каналы пульта, мкс
//     (нет 0.3 с — пульт пропал: failsafe как в жизни);
//   ← "\x02sim reset\n" — самолёт на полосу в точку старта;
//   ← "\x02sim wind <север> <восток> <порывы>\n" — ветер, м/с;
//   ← "\x02sim launch\n" — бросок с руки: 11 м/с вперёд на высоте плеча;
//   → "@sim {...}\n" ~30 раз в секунду: "veh":"plane", положение (NED, м),
//     кватернион, скорость, рули, газ, воздушная скорость, режим, шасси
//     ("gear": "tail"/"nose") и авария ("crash": bank/hard/prop/nose,
//     "crashv": крен/тангаж °, или скорость м/с — самолёт стоит, пока не
//     придёт "sim reset"; в консоль — строка «SITL: авария — …»).
// Шасси модели — LANDING_GEAR из Config.h. Хвостовому колесу автовзлёт
// нужна наземная калибровка (горизонт + стоянка): её SITL делает сам
// после загрузки — «руки» модели поднимают хвост и опускают обратно.
// Время — как в жизни: 1 мс модели = 1 мс часов ПК.
//
// Настройки самолёта — в Config.h копии исходников (Studio пишет туда
// plane.json перед сборкой, как перед прошивкой); калибровки — во
// «флеше» файла --eeprom (по умолчанию sitl-plane-eeprom.bin).
//
// Сборка: pio run -e sitl-plane; запуск: .pio/build/sitl-plane/program[.exe].
// ============================================================

// Чипы — те, что эмулирует SITL, а не выбранные в plane.json (у самолёта
// может стоять LSM6DSV и т. п.): полёт и настройки — самолёта, датчики — свои.
#define BOARD_MATEK_H743
#define SENSOR_KIT SENSOR_KIT_MATEK_H743
#define SENSOR_IMU SENSOR_IMU_ICM42688
#define SENSOR_BARO SENSOR_BARO_DPS310
#define SENSOR_MAG SENSOR_MAG_QMC6309
#define SENSOR_GPS SENSOR_GPS_UBLOX_M10
#define SENSOR_AIRSPEED SENSOR_AIRSPEED_NONE
#define SENSOR_CAMERA SENSOR_CAMERA_NONE
#define SENSOR_IMU_2 SENSOR_IMU_NONE
#define SENSOR_IMU_3 SENSOR_IMU_NONE
#define SENSOR_BARO_2 SENSOR_BARO_NONE
#define SENSOR_BARO_3 SENSOR_BARO_NONE
#define SENSOR_MAG_2 SENSOR_MAG_NONE
#define SENSOR_MAG_3 SENSOR_MAG_NONE
#include "../stm32/main.cpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "autopilot/Navigation.h"
#include "helpers/ChipEmulators.h"
#include "helpers/PlaneSim.h"
#include "helpers/TestSupport.h"
#include "../sitl/SitlHost.h"

namespace
{
    constexpr uint32_t STEP_US = 1000;   // шаг модели
    constexpr double DEG = 57.29577951;

    World world;
    chips::Icm42688 imuChip;
    chips::Spl06 baroChip;   // DPS310 — те же регистры
    chips::Qmc6309 magChip;

    PlaneSim plane;
    PlaneControls controls;
    GeoPoint origin{ 55.75, 37.61 };

    // ветер: средний + порывы (случайное блуждание с возвратом к нулю)
    double windN = 0, windE = 0, gustAmp = 0, gustN = 0, gustE = 0;
    std::mt19937 rng{ 7 };
    std::normal_distribution<double> unit{ 0.0, 1.0 };

    // бросок с руки: до этого времени модели самолёт разгоняют руками
    double launchUntil = -1;

    // наземная калибровка шасси: сколько раз SITL её запускал сам
    int groundCalAttempts = 0;
    bool groundCalReported = false;

    // удельная сила: производная скорости над землёй
    double prevVel[3] = {};
    double accelNed[3] = {};
    bool havePrev = false;

    // батарея 3S 2200 мА·ч
    constexpr int CELLS = 3;
    constexpr double CAPACITY_MAH = 2200;
    double usedMah = 0, amps = 0;

    uint64_t simUs = 0;
    uint64_t wallStartUs = 0, fakeStartUs = 0;
    uint64_t lastRcFrameUs = 0, lastRcInputUs = 0, lastSimFrameUs = 0, lastStorageUs = 0, lastGpsUs = 0;
    bool haveRcInput = false;
    RcChannels rc;
    std::string inbox;
    bool inCommand = false;
    std::string outbox;
    std::string bootLog;
    std::string eepromPath = "sitl-plane-eeprom.bin";
    unsigned savedFlushes = 0;

    // ---------- флеш в файл ----------

    void loadEeprom()
    {
        FILE* f = fopen(eepromPath.c_str(), "rb");
        if (!f) return;
        const size_t n = fread(fake::eeprom().flash, 1, sizeof(fake::eeprom().flash), f);
        fclose(f);
        std::printf("SITL: калибровки из %s (%u байт)\n", eepromPath.c_str(), static_cast<unsigned>(n));
    }

    void saveEeprom()
    {
        if (fake::eeprom().flushes == savedFlushes) return;
        savedFlushes = fake::eeprom().flushes;
        FILE* f = fopen(eepromPath.c_str(), "wb");
        if (!f) return;
        fwrite(fake::eeprom().flash, 1, sizeof(fake::eeprom().flash), f);
        fclose(f);
    }

    // ---------- модель ----------

    double simTime() { return (simUs - fakeStartUs) / 1e6; }

    // Отклонения рулей из импульсов — обратная функция ControlMixer::mix() (SimHarness.h).
    PlaneControls readControls()
    {
        const FlightOutputState& o = flightOutputs.getLastState();
        auto deflection = [](uint16_t pwm, bool reversed) {
            const double d = static_cast<double>(pwm) - 1500.0;
            return reversed ? -d : d;
        };
        const double left = deflection(o.aileronLeft, Config::AILERON_LEFT_REVERSED);
        const double right = deflection(o.aileronRight, Config::AILERON_RIGHT_REVERSED);
        PlaneControls c;
        c.aileron = std::clamp((left - right) / 2.0 / 500.0, -1.0, 1.0);
        c.flaps = (left + right) / 2.0 / Config::FLAPS_DEPLOYED_US;
        c.elevator = std::clamp(deflection(o.elevator, Config::ELEVATOR_REVERSED) / 500.0, -1.0, 1.0);
        c.rudder = std::clamp(deflection(o.rudder, Config::RUDDER_REVERSED) / 500.0, -1.0, 1.0);
        c.throttle = flightController.isArmed() ? std::clamp((static_cast<double>(o.throttle) - 1000.0) / 1000.0, 0.0, 1.0) : 0.0;
        return c;
    }

    void groundVelocity(double v[3])
    {
        const PlaneState& s = plane.s;
        const double h = s.speed * cos(s.gamma);
        v[0] = h * cos(s.heading) + plane.windNorth;
        v[1] = h * sin(s.heading) + plane.windEast;
        v[2] = -s.climbRate;
        if (s.onGround) v[0] = h * cos(s.heading), v[1] = h * sin(s.heading);   // колёса на земле
    }

    void stepWind(double dt)
    {
        const double k = std::min(1.0, dt / 2.0);   // порыв живёт ~2 с
        const double sigma = gustAmp * sqrt(2.0 * dt / 2.0);
        gustN += -gustN * k + sigma * unit(rng);
        gustE += -gustE * k + sigma * unit(rng);
        plane.windNorth = windN + gustN;
        plane.windEast = windE + gustE;
    }

    void stepBattery(double throttle, double dt)
    {
        amps = 0.4 + 28.0 * pow(throttle, 1.5);
        usedMah += amps * dt / 3.6;
    }

    double batteryVolts()
    {
        const double soc = std::clamp(1.0 - usedMah / CAPACITY_MAH, 0.0, 1.0);
        const double cell = 3.3 + 0.6 * soc + 0.3 * (soc > 0.9 ? (soc - 0.9) / 0.1 : 0.0) - (soc < 0.1 ? 0.4 * (0.1 - soc) / 0.1 : 0.0);
        return CELLS * cell - amps * 0.015 * CELLS;
    }

    // Наземная калибровка, как на столе: шаг 1 — «руки» поднимают хвост до
    // горизонта и держат, шаг 2 — опускают на хвостовое колесо.
    void calibrationHands(double dt)
    {
        PlaneState& s = plane.s;
        if (plane.gear != SimGear::TAIL_WHEEL || !s.onGround || plane.crashed || s.speed > 0.5) return;
        const GroundCalibration::Stage stage = flightController.getCalibration().getStage();
        double target;
        if (stage == GroundCalibration::Stage::LEVEL) target = 0.0;
        else if (stage == GroundCalibration::Stage::PARK && s.pitch < plane.parkPitch - 1e-6) target = plane.parkPitch;
        else return;
        const double maxStep = 8.0 / DEG * dt;   // 8 °/с — плавно, как руками
        const double next = s.pitch + std::clamp(target - s.pitch, -maxStep, maxStep);
        s.pitchRate = (next - s.pitch) / dt;
        s.pitch = next;
    }

    // Калибровки шасси нет — запустить (до трёх раз: ARM или 'c' её отменяют).
    void autoGroundCalibration()
    {
        if (Config::LANDING_GEAR != Config::LandingGear::TAIL_WHEEL) return;
        float parkPitch, parkRoll;
        if (imuSensor.getParkingAttitude(parkPitch, parkRoll))
        {
            if (groundCalAttempts > 0 && !groundCalReported)
            {
                groundCalReported = true;
                bootLog += "SITL: калибровка шасси (горизонт и стоянка) сделана моделью\r\n";
            }
            return;
        }
        const GroundCalibration& cal = flightController.getCalibration();
        if (groundCalAttempts >= 3 || cal.isActive() || flightController.isArmed() || plane.crashed ||
            !plane.s.onGround || plane.s.speed > 0.5 || simTime() < 1.0)
            return;
        groundCalAttempts++;
        Serial.println("SITL: калибровки шасси нет — модель сделает её сама (~8 с, ARM подождёт)");
        flightController.toggleGroundCalibration();
    }

    bool crashReported = false;

    void stepModel()
    {
        const double dt = STEP_US / 1e6;
        if (plane.crashed != crashReported)
        {
            crashReported = plane.crashed;
            if (plane.crashed)
            {
                Serial.print("SITL: авария — ");
                Serial.print(plane.crashReason);
                Serial.println(". На полосу — R (sim reset)");
            }
        }
        controls = readControls();
        stepWind(dt);
        if (simTime() < launchUntil && plane.s.speed < 11.0)
        {
            // руки разгоняют самолёт ~4,5 g по носу
            plane.s.onGround = false;
            plane.s.height = std::max(plane.s.height, 1.6);
            plane.s.speed += 45.0 * dt;
            plane.s.gamma = 0.05;
        }
        for (int i = 0; i < 2; ++i) plane.step(controls, dt / 2);
        calibrationHands(dt);
        stepBattery(controls.throttle, dt);

        double v[3];
        groundVelocity(v);
        for (int i = 0; i < 3; ++i)
        {
            const double a = havePrev ? (v[i] - prevVel[i]) / dt : 0.0;
            accelNed[i] += (a - accelNed[i]) * 0.3;   // сглаживание ~3 мс: без иголок на касании
            prevVel[i] = v[i];
        }
        havePrev = true;
    }

    // Вектор NED → оси самолёта FRD (крен φ, тангаж θ, курс ψ).
    void nedToBody(const double n[3], double b[3])
    {
        const PlaneState& s = plane.s;
        const double cp = cos(s.heading), sp = sin(s.heading);
        const double ct = cos(s.pitch), st = sin(s.pitch);
        const double cf = cos(s.roll), sf = sin(s.roll);
        const double x1 = cp * n[0] + sp * n[1], y1 = -sp * n[0] + cp * n[1], z1 = n[2];
        const double x2 = ct * x1 - st * z1, z2 = st * x1 + ct * z1;
        b[0] = x2;
        b[1] = cf * y1 + sf * z2;
        b[2] = -sf * y1 + cf * z2;
    }

    void writeSensors()
    {
        const PlaneState& s = plane.s;

        // IMU: удельная сила (g) и угловые скорости в осях самолёта, FLU
        const double f[3] = { accelNed[0], accelNed[1], accelNed[2] - PlaneSim::G };
        double fb[3];
        nedToBody(f, fb);
        // FRD → FLU: x тот же, y и z со знаком минус (в покое z = +1 g); мотор чуть трясёт
        const double vib = 0.03 * controls.throttle;
        const float accelFlu[3] = { static_cast<float>(fb[0] / PlaneSim::G + vib * unit(rng)),
                                    static_cast<float>(-fb[1] / PlaneSim::G + vib * unit(rng)),
                                    static_cast<float>(-fb[2] / PlaneSim::G + vib * unit(rng)) };
        const double p = s.rollRate - s.yawRate * sin(s.pitch);
        const double q = s.pitchRate * cos(s.roll) + s.yawRate * sin(s.roll) * cos(s.pitch);
        const double r = -s.pitchRate * sin(s.roll) + s.yawRate * cos(s.roll) * cos(s.pitch);
        const float gyroFlu[3] = { static_cast<float>(p * DEG), static_cast<float>(-q * DEG), static_cast<float>(-r * DEG) };
        imuChip.writeMotion(accelFlu, gyroFlu, world.temperatureC);

        // компас: поле Земли (север 20 мкТл, вниз 45) в осях самолёта
        const double field[3] = { magChip.horizontalUt, 0.0, magChip.downUt };
        double mb[3];
        nedToBody(field, mb);
        float m[3];
        World::toChip(Config::MAG_ROTATION_CW_DEG, static_cast<float>(mb[0]), static_cast<float>(-mb[1]), static_cast<float>(-mb[2]), m);
        for (int i = 0; i < 3; ++i) chips::putLe16(magChip.regs(), static_cast<uint8_t>(0x01 + 2 * i), m[i] * 40.96f);
        magChip.regs()[0x09] = 0x19;

        world.altitudeM = static_cast<float>(s.height);
        world.airspeedMs = static_cast<float>(s.speed);
        baroChip.update(world);

        const double volts = batteryVolts();
        fake::gpio().analogMv[Config::PIN_VBAT_ADC] = static_cast<uint32_t>(volts * 1000.0 / Config::BLACKBOX_VBAT_DIVIDER);
        if (Config::BATT_AMPS_PER_VOLT > 0)
            fake::gpio().analogMv[Config::PIN_CURRENT_ADC] =
                static_cast<uint32_t>((amps / Config::BATT_AMPS_PER_VOLT + Config::BATT_AMPS_OFFSET_V) * 1000.0);
    }

    void sendGps()
    {
        double v[3];
        groundVelocity(v);
        const GeoPoint here = Geo::moved(origin, static_cast<float>(plane.s.north), static_cast<float>(plane.s.east));
        world.lat = here.lat;
        world.lon = here.lon;
        world.groundSpeedMs = static_cast<float>(hypot(v[0], v[1]));
        world.courseDeg = static_cast<float>(fmod(atan2(v[1], v[0]) * DEG + 360.0, 360.0));
        const std::vector<uint8_t> frame = chips::navPvt(world);
        if (HardwareSerial* gps = fake::uartByRx(Config::PIN_GPS_RX)) gps->pushRx(std::string(frame.begin(), frame.end()));
    }

    // ---------- связь ----------

    void sendText(const std::string& s)
    {
        if (sitlhost::connected()) sitlhost::send(reinterpret_cast<const uint8_t*>(s.data()), s.size());
    }

    void resetPlane()
    {
        plane.placeOnGround();
        plane.s.heading = 0;
        launchUntil = -1;
        havePrev = false;
        for (double& a : accelNed) a = 0;
    }

    void simCommand(const std::string& line)
    {
        if (line.rfind("rc ", 0) == 0)
        {
            const char* p = line.c_str() + 3;
            for (uint8_t ch = 0; ch < Config::RC_CHANNELS && *p; ++ch)
            {
                char* end = nullptr;
                const long v = std::strtol(p, &end, 10);
                if (end == p) break;
                rc.value[ch] = static_cast<uint16_t>(v < 800 ? 800 : (v > 2200 ? 2200 : v));
                p = (*end == ',') ? end + 1 : end;
            }
            haveRcInput = true;
            lastRcInputUs = fake::nowUs();
        }
        else if (line == "reset")
        {
            resetPlane();
            usedMah = 0;
        }
        else if (line == "launch")
        {
            if (plane.s.onGround && !plane.crashed) launchUntil = simTime() + 0.4;
        }
        else if (line.rfind("wind ", 0) == 0)
        {
            double n = 0, e = 0, g = 0;
            if (std::sscanf(line.c_str() + 5, "%lf %lf %lf", &n, &e, &g) >= 2)
            {
                windN = n;
                windE = e;
                gustAmp = std::max(0.0, g);
            }
        }
    }

    void receive()
    {
        if (sitlhost::acceptPending())
        {
            inbox.clear();
            inCommand = false;
            sendText(bootLog);
        }
        uint8_t buf[1024];
        for (int round = 0; round < 8; ++round)
        {
            const int n = sitlhost::receive(buf, sizeof(buf));
            if (n <= 0) break;
            std::string toFirmware;
            for (int i = 0; i < n; ++i)
            {
                const char c = static_cast<char>(buf[i]);
                if (!inCommand)
                {
                    if (c == '\x02')
                    {
                        inCommand = true;
                        inbox.clear();
                    }
                    else toFirmware.push_back(c);
                    continue;
                }
                if (c != '\n')
                {
                    if (inbox.size() < 512) inbox.push_back(c);
                    continue;
                }
                inCommand = false;
                if (inbox.rfind("sim ", 0) == 0) simCommand(inbox.substr(4));
                else toFirmware += "\x02" + inbox + "\n";
            }
            if (!toFirmware.empty()) Serial.pushRx(toFirmware);
        }
    }

    void transmit()
    {
        outbox += Serial.takeTx();
        if (!sitlhost::connected())
        {
            outbox.clear();
            return;
        }
        const size_t end = outbox.rfind('\n');
        if (end != std::string::npos)
        {
            sendText(outbox.substr(0, end + 1));
            outbox.erase(0, end + 1);
        }
        else if (outbox.size() > 4096)
        {
            sendText(outbox);
            outbox.clear();
        }
    }

    void sendSimFrame()
    {
        if (!sitlhost::connected()) return;
        const PlaneState& s = plane.s;
        const double hf = s.roll / 2, ht = s.pitch / 2, hp = s.heading / 2;
        const double qw = cos(hf) * cos(ht) * cos(hp) + sin(hf) * sin(ht) * sin(hp);
        const double qx = sin(hf) * cos(ht) * cos(hp) - cos(hf) * sin(ht) * sin(hp);
        const double qy = cos(hf) * sin(ht) * cos(hp) + sin(hf) * cos(ht) * sin(hp);
        const double qz = cos(hf) * cos(ht) * sin(hp) - sin(hf) * sin(ht) * cos(hp);
        double v[3];
        groundVelocity(v);
        char crash[96] = "";
        if (plane.crashed) std::snprintf(crash, sizeof(crash), ",\"crash\":\"%s\",\"crashv\":%.1f", plane.crashKind, plane.crashValue);
        const char* gear = plane.gear == SimGear::TAIL_WHEEL ? "tail" : "nose";
        char buf[1000];
        std::snprintf(buf, sizeof(buf),
                      "@sim {\"veh\":\"plane\",\"gear\":\"%s\"%s,\"t\":%.3f,\"pos\":[%.3f,%.3f,%.3f],\"q\":[%.5f,%.5f,%.5f,%.5f],\"vel\":[%.2f,%.2f,%.2f],"
                      "\"arm\":%s,\"gnd\":%s,\"volts\":%.2f,\"amps\":%.1f,\"wind\":[%.1f,%.1f],\"rc\":%s,\"m\":[%.3f],\"hz\":[%.0f],"
                      "\"srv\":[%.3f,%.3f,%.3f,%.3f],\"as\":%.1f,\"mode\":\"%s\"}\n",
                      gear, crash, simTime(), s.north, s.east, -s.height, qw, qx, qy, qz, v[0], v[1], v[2],
                      flightController.isArmed() ? "true" : "false", s.onGround ? "true" : "false", batteryVolts(), amps,
                      plane.windNorth, plane.windEast, haveRcInput ? "true" : "false", controls.throttle, controls.throttle * 180.0,
                      controls.aileron, controls.elevator, controls.rudder, controls.flaps, s.speed, autopilot.getModeName());
        sendText(buf);
    }

    // ---------- такт: каждое чтение гироскопа полётной задачей ----------

    void onImuRead()
    {
        const uint64_t now = fake::nowUs();
        while (simUs + STEP_US <= now)
        {
            stepModel();
            simUs += STEP_US;
        }
        writeSensors();

        if (now - lastGpsUs >= 100000)
        {
            lastGpsUs = now;
            sendGps();
        }

        if (haveRcInput && now - lastRcInputUs > 300000) haveRcInput = false;
        if (haveRcInput && now - lastRcFrameUs >= 7000)
        {
            lastRcFrameUs = now;
            if (HardwareSerial* rx = fake::uartByRx(Config::PIN_RC_RX)) rx->pushRx(ibusFrame(rc));
        }

        autoGroundCalibration();
        receive();
        transmit();
        if (now - lastSimFrameUs >= 33000)
        {
            lastSimFrameUs = now;
            sendSimFrame();
        }
        if (now - lastStorageUs >= 100000)
        {
            lastStorageUs = now;
            Stm32FlashStorage::instance().service();
            saveEeprom();
        }

        for (;;)
        {
            const int64_t ahead = static_cast<int64_t>(now - fakeStartUs) - static_cast<int64_t>(sitlhost::monotonicUs() - wallStartUs);
            if (ahead < 1000) break;
            sitlhost::sleepUs(ahead > 3000 ? 2000 : 500);
        }
        const int64_t behind = static_cast<int64_t>(sitlhost::monotonicUs() - wallStartUs) - static_cast<int64_t>(now - fakeStartUs);
        if (behind > 500000) wallStartUs += static_cast<uint64_t>(behind);
    }

    // Калибровка установки IMU (Matek требует её до ARM со стабилизацией):
    // три позы, как на столе. Один раз — дальше она во «флеше» файла.
    void calibrateMount()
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
        imuChip.update(world);
        Stm32FlashStorage::instance().service();
    }

    std::string argValue(int argc, char** argv, const char* name, const char* fallback)
    {
        for (int i = 1; i + 1 < argc; ++i)
            if (std::strcmp(argv[i], name) == 0) return argv[i + 1];
        return fallback;
    }
}

int main(int argc, char** argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const int port = std::atoi(argValue(argc, argv, "--port", "5762").c_str());
    eepromPath = argValue(argc, argv, "--eeprom", "sitl-plane-eeprom.bin");
    if (!sitlhost::listen(static_cast<uint16_t>(port)))
    {
        std::printf("SITL: порт %d занят\n", port);
        return 2;
    }
    loadEeprom();

    imuChip.attach(SPI, static_cast<uint8_t>(Config::PIN_SPI_CS_IMU));
    imuChip.install();
    baroChip.attach(Wire, 0x76);
    baroChip.install();
    if (TwoWire* external = fake::wireWithSda(Config::PIN_I2C_EXT_SDA))
    {
        magChip.attach(*external, 0x7C);
        magChip.install();
    }
    plane.gear = Config::LANDING_GEAR == Config::LandingGear::TAIL_WHEEL ? SimGear::TAIL_WHEEL : SimGear::NOSE_WHEEL;
    plane.crashStops = true;
    resetPlane();
    world.lat = origin.lat;
    world.lon = origin.lon;
    imuChip.update(world);
    magChip.update(world);
    baroChip.update(world);
    fake::gpio().analogMv[Config::PIN_VBAT_ADC] = static_cast<uint32_t>(batteryVolts() * 1000.0 / Config::BLACKBOX_VBAT_DIVIDER);

    setup();
    debugConsole.setBootloaderHook([]() { Serial.println("SITL: загрузчика (DFU) нет — это симулятор"); });
    bootLog = Serial.takeTx();
    const size_t junk = bootLog.find("FreeRTOS не запустился");
    if (junk != std::string::npos) bootLog.erase(junk);
    if (Config::IMU_MOUNT_CALIBRATION_REQUIRED && !imuSensor.isMountCalibrated())
    {
        calibrateMount();
        const size_t bad = bootLog.find("ICM42688: ПРЕДПОЛЁТНАЯ ПРОВЕРКА НЕ ПРОЙДЕНА");
        if (bad != std::string::npos) bootLog.erase(bad, bootLog.find('\n', bad) - bad + 1);
        bootLog += "SITL: установка IMU откалибрована тремя позами модели\r\n";
        Serial.takeTx();
    }
    bootLog = "SITL: прошивка самолёта OpenPlane на ПК, модель полёта PlaneSim\r\n" + bootLog;
    savedFlushes = ~0u;
    saveEeprom();

    imuChip.beforeRead([](uint8_t reg) {
        if (reg == 0x1D) onImuRead();
    });
    simUs = fakeStartUs = fake::nowUs();
    lastGpsUs = 0;
    wallStartUs = sitlhost::monotonicUs();
    std::printf("SITL: самолёт, слушаю 127.0.0.1:%d\n", port);

    const fake::TaskRecord* flight = fake::findTask("flight");
    if (!flight)
    {
        std::printf("SITL: задача flight не создана\n");
        return 1;
    }
    fake::runTask(*flight, 0);
    return 0;
}
