#pragma once
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "autopilot/Autopilot.h"
#include "autopilot/AutopilotTypes.h"
#include "config/Config.h"
#include "hal/Platform.h"
#include "control/BatteryMonitor.h"
#include "control/FlightController.h"
#include "control/FlightOutputState.h"
#include "control/GroundCalibration.h"
#include "rc/RcReceiver.h"
#include "rc/RcChannelState.h"
#include "sensors/SensorInterface.h"
#include "sensors/airspeed/AirspeedSensor.h"
#include "telemetry/CameraStream.h"
#include "telemetry/IFlightRecorder.h"
#include "telemetry/JsonWriter.h"
#include "telemetry/LoopStats.h"
#include "telemetry/MavlinkTelemetry.h"

// ============================================================
// ЖИВАЯ СВЯЗЬ С ПРИЛОЖЕНИЕМ OpenPlane Studio
//
// Команды ПК — как "id" и "bb": STX (0x02), строка, '\n' (DebugConsole):
//   live    — присылать состояние строками "@live {...}" ещё LIVE_HOLD_MS.
//             Приложение повторяет команду раз в секунду, пока слушает:
//             закрыли приложение или выдернули кабель — плата замолкает
//             сама и не тратит на это полётный цикл;
//   live 0  — замолчать сразу;
//   light test — «проверить свет»: огни 1 с полностью, 1 с DIM, пауза, строб
//             (только DISARM, control/LightController.h);
//   pyro test — «проверить запал»: импульс PYRO_PULSE_MS (только DISARM,
//             лампа 12 В вместо запала, control/PyroController.h);
//   pyro reset — снять блокировку после боевого импульса (только DISARM);
//   bb rec <с> — проба чёрного ящика (BlackBoxCore, идёт через консоль);
//   beep test — три коротких писка пищалкой (только DISARM, control/Beeper.h);
//   mis ...  — миссия AUTO: clear / wp ... / save N crc / get (autopilot/Mission.h);
//   cam snap — снимок камеры (если она есть): строки "@cam {...}" с кадром
//             JPEG кусками в base64 (telemetry/CameraStream.h).
//
// "@live {...}" — одна строка JSON: ARM, режим, связь с пультом, каналы,
// выходы, углы, датчики и их калибровки (установка IMU, стоянка, компас),
// причина запрета ARM (FlightController::armBlockNow()), шаг наземной
// калибровки, включённые функции, частота цикла. Печатается, только если в буфере порта есть место под строку
// целиком: полётный цикл никогда не ждёт ПК — места нет, кадр пропущен.
// ============================================================

// USB CDC у STM32duino: очередь передачи — CDC_TRANSMIT_QUEUE_BUFFER_PACKET_NUMBER
// пакетов по 64 байта (по умолчанию 2 = 128 байт). Кадр должен влезать в неё
// целиком, иначе он пропускается всегда — живых данных не будет вовсе.
#if defined(OP_STM32) && defined(USBD_USE_CDC)
#if !defined(CDC_TRANSMIT_QUEUE_BUFFER_PACKET_NUMBER) || CDC_TRANSMIT_QUEUE_BUFFER_PACKET_NUMBER < 12
#error "AppLink: очередь USB CDC меньше кадра — добавьте -D CDC_TRANSMIT_QUEUE_BUFFER_PACKET_NUMBER=16 в platformio.ini"
#endif
#endif

class AppLink
{
public:

    // USB CDC у STM32 — 20 кадров в секунду; UART 115200 у ESP32 — 10.
#if defined(OP_STM32)
    static constexpr uint32_t FRAME_PERIOD_MS = 50;
#else
    static constexpr uint32_t FRAME_PERIOD_MS = 100;
#endif
    static constexpr uint32_t LIVE_HOLD_MS = 3000;
    static constexpr size_t LIVE_LINE_MAX = 768;   // не LINE_MAX: это макрос <limits.h>

    explicit AppLink(FlightController& flightController, Autopilot* ap = nullptr, LoopStats* stats = nullptr)
        : controller(flightController),
          autopilot(ap),
          loopStats(stats),
          missionUpload(ap ? &ap->getMission() : nullptr)
    {
    }

    // Камера (SENSOR_CAMERA): её состояние — в @live, снимки — по "cam snap".
    void setCamera(CameraStream* stream) { camera = stream; }
    void setBattery(const BatteryMonitor* monitor) { battery = monitor; }
    // Чёрный ящик и MAVLink на TELEM — в кадре для Наладки (S57).
    void setRecorder(const IFlightRecorder* r) { recorder = r; }
    void setMavlink(const MavlinkTelemetry* m) { mavlink = m; }
    // "cam diag" — разбор камеры на стенде (main.cpp печатает в консоль).
    void setCameraDiag(void (*diag)()) { cameraDiag = diag; }

    // Команда ПК (без STX и '\n'). true — команда наша.
    bool handleHostCommand(const char* command, uint32_t nowMs)
    {
        if (strcmp(command, "cam diag") == 0)
        {
            if (cameraDiag) cameraDiag();
            return true;
        }
        if (strcmp(command, "cam snap") == 0)
        {
            if (camera && camera->state == CameraStream::State::OK) camera->request();
            else Serial.print("@cam {\"error\":\"камеры нет\"}\n");
            return true;
        }
        if (strcmp(command, "live") == 0 || strcmp(command, "live 1") == 0)
        {
            live = true;
            liveUntilMs = nowMs + LIVE_HOLD_MS;
            return true;
        }
        if (strcmp(command, "live 0") == 0)
        {
            live = false;
            return true;
        }
        if (strcmp(command, "light test") == 0)
        {
            controller.requestLightTest();
            return true;
        }
        if (strcmp(command, "pyro test") == 0)
        {
            controller.requestPyroTest();
            return true;
        }
        if (strcmp(command, "pyro reset") == 0)
        {
            controller.requestPyroReset();
            return true;
        }
        if (missionUpload.handle(command, controller.isArmed(), Serial)) return true;
        if (strcmp(command, "beep test") == 0)
        {
            controller.requestBeepTest();
            return true;
        }
        return false;
    }

    // Вызывать каждый такт.
    void update(uint32_t nowMs)
    {
        sendCamera();
        if (!live) return;
        if (static_cast<int32_t>(nowMs - liveUntilMs) >= 0)
        {
            live = false;
            return;
        }
        if (framesSent + framesSkipped > 0 && nowMs - lastFrameMs < FRAME_PERIOD_MS) return;
        lastFrameMs = nowMs;

        char line[LIVE_LINE_MAX];
        const size_t length = formatLive(line, sizeof(line), nowMs);
        if (length == 0 || Serial.availableForWrite() < static_cast<int>(length))
        {
            framesSkipped++;
            return;
        }
        Serial.write(reinterpret_cast<const uint8_t*>(line), length);
        framesSent++;
    }

    bool isLive() const { return live; }
    uint32_t getFramesSent() const { return framesSent; }
    uint32_t getFramesSkipped() const { return framesSkipped; }

    // Строка "@live {...}\n" в buffer; 0 — не поместилась.
    size_t formatLive(char* buffer, size_t capacity, uint32_t nowMs) const
    {
        JsonWriter w(buffer, capacity);
        const RcReceiver& receiver = controller.getReceiver();
        const RcChannelState& rc = controller.getRcState();
        const FlightOutputState& out = controller.getOutputState();

        w.add("@live {\"t\":%lu,\"arm\":%s,\"mode\":", static_cast<unsigned long>(nowMs),
              controller.isArmed() ? "true" : "false");
        w.str(autopilot ? autopilot->getModeName() : "MANUAL");
        w.add(",\"rx\":\"%s\"", receiver.isFrameTimeout() ? "lost" : receiver.isFailsafeReported() ? "fs" : "ok");
        if (receiver.getLinkQuality() >= 0) w.add(",\"lq\":%d", static_cast<int>(receiver.getLinkQuality()));
        if (autopilot && autopilot->getMission().count() > 0)
        {
            // Миссия: текущая точка (0 — не идёт), всего точек.
            w.add(",\"wp\":[%u,%u]", static_cast<unsigned>(autopilot->getMissionRunner().getItemNumber()),
                  static_cast<unsigned>(autopilot->getMission().count()));
        }

        w.add(",\"ch\":[");
        for (uint8_t i = 0; i < Config::RC_CHANNELS; ++i)
        {
            w.add(i ? ",%u" : "%u", static_cast<unsigned>(rc.get(i)));
        }
        w.add("],\"out\":[%u,%u,%u,%u,%u,%u,%u],\"rev\":%s", out.aileronLeft, out.aileronRight, out.elevator,
              out.rudder, out.throttle, out.aux1, out.aux2, out.motorReverse ? "true" : "false");

        const ImuSensor* imu = autopilot ? autopilot->getImuSensor() : nullptr;
        w.add(",\"imu\":\"%s\"", !imu                          ? "none"
                                 : !imu->isAvailable()         ? "noresp"
                                 : imu->getPreflightProblem()  ? "check"
                                                               : "ok");
        if (imu && imu->isAvailable())
        {
            const ImuData& d = imu->getImuData();
            float parkPitch = 0, parkRoll = 0;
            w.add(",\"att\":[%.1f,%.1f,%.1f],\"mount\":%s,\"park\":%s", d.roll, d.pitch, d.yaw,
                  imu->isMountCalibrated() ? "true" : "false",
                  imu->getParkingAttitude(parkPitch, parkRoll) ? "true" : "false");
        }

        const BarometerSensor* baro = autopilot ? autopilot->getBarometerSensor() : nullptr;
        w.add(",\"baro\":\"%s\"", sensorState(baro));
        if (baro && baro->isAvailable())
        {
            const BarometerData& d = baro->getBarometerData();
            w.add(",\"alt\":%.2f,\"vz\":%.2f", d.altitude, d.verticalSpeed);
        }

        const MagnetometerSensor* mag = autopilot ? autopilot->getMagnetometerSensor() : nullptr;
        w.add(",\"mag\":\"%s\"", sensorState(mag));
        if (mag && mag->isAvailable())
        {
            w.add(",\"hdg\":%.0f,\"magcal\":%s", mag->getMagData().headingDegrees,
                  mag->isCalibrated() ? "true" : "false");
        }

        const GpsSensor* gps = autopilot ? autopilot->getGpsSensor() : nullptr;
        w.add(",\"gps\":\"%s\"", sensorState(gps));
        if (gps && gps->isAvailable())
        {
            const GpsData& d = gps->getGpsData();
            w.add(",\"fix\":%u,\"sats\":%u", static_cast<unsigned>(d.fixType), static_cast<unsigned>(d.numSatellites));
            if (d.fixType >= 2)
            {
                w.add(",\"pos\":[%.7f,%.7f,%.1f]", d.latitude, d.longitude,
                      static_cast<double>(d.horizontalAccuracy));
            }
        }

        const AirspeedSensor* pitot = autopilot ? autopilot->getAirspeedSensor() : nullptr;
        w.add(",\"pitot\":\"%s\"", sensorState(pitot));
        if (pitot && pitot->isAvailable()) w.add(",\"ias\":%.1f", pitot->getAirspeedData().indicatedMs);

        w.add(",\"cam\":\"%s\"", camera ? camera->stateName() : "none");
        if (camera && camera->state == CameraStream::State::OK)
        {
            w.add(",\"camw\":%u,\"camh\":%u,\"camn\":%lu,\"camkb\":%.1f,\"camrec\":%lu", camera->width, camera->height,
                  static_cast<unsigned long>(camera->frames), camera->lastBytes / 1024.0f,
                  static_cast<unsigned long>(camera->recordedFrames));
        }

        w.add(",\"block\":");
        const char* block = controller.armBlockNow();
        if (block) w.str(block);
        else w.add("null");

        const GroundCalibration::Stage stage = controller.getCalibration().getStage();
        w.add(",\"cal\":%s", stage == GroundCalibration::Stage::LEVEL ? "\"LEVEL\""
                             : stage == GroundCalibration::Stage::PARK ? "\"PARK\""
                                                                      : "null");

        w.add(",\"feat\":[");
        if (autopilot)
        {
            const PilotInputs& in = autopilot->getInputs();
            bool first = true;
            for (uint8_t f = 0; f < static_cast<uint8_t>(Feature::COUNT); ++f)
            {
                if (!in.features[f]) continue;
                if (!first) w.add(",");
                first = false;
                w.str(AutopilotNames::feature(static_cast<Feature>(f)));
            }
        }
        const LightController& lights = controller.getLights();
        w.add("],\"light\":%u,\"lightp\":\"%s\"", static_cast<unsigned>(lights.getDuty()),
              LightController::name(lights.getPattern()));
        if (Config::PIN_PYRO >= 0)
        {
            const PyroController& pyro = controller.getPyro();
            w.add(",\"pyro\":\"%s\",\"pyroh\":%lu", PyroController::name(pyro.getState()),
                  static_cast<unsigned long>(pyro.holdLeftMs(millis())));
        }
        if (battery && battery->hasSample())
        {
            w.add(",\"vb\":%.2f,\"vbu\":%.3f", battery->volts(), battery->rawVolts());
            w.add(",\"cv\":%.3f,\"ia\":%.2f,\"mah\":%.0f,\"isens\":%s", battery->sensorVolts(), battery->amps(),
                  battery->mah(), battery->hasCurrentSensor() ? "true" : "false");
            w.add(",\"cells\":%u,\"bst\":\"%s\"", static_cast<unsigned>(battery->cells()),
                  BatteryMonitor::name(battery->alarm()));
        }
        if (controller.getBeeper().isTesting()) w.add(",\"beep\":true");
        if (recorder)
        {
            w.add(",\"bb\":\"%s\"", recorder->liveState());
            if (recorder->liveFlight()) w.add(",\"bbn\":%u", static_cast<unsigned>(recorder->liveFlight()));
        }
        if (mavlink)
        {
            w.add(",\"mav\":[%lu,%lu,%u]", static_cast<unsigned long>(mavlink->getHeartbeatsSent()),
                  static_cast<unsigned long>(mavlink->getParser().goodCount()), mavlink->isGcsConnected() ? 1u : 0u);
        }
        w.add(",\"hz\":%u}\n", loopStats ? static_cast<unsigned>(loopStats->hz) : 0u);
        return w.overflow ? 0 : w.length;
    }

private:

    // Кадр для приложения — строкой за такт, когда в порту есть место.
    void sendCamera()
    {
        if (!camera) return;
        char line[CameraStream::LINE_CAPACITY];
        size_t n = camera->errorLine(line, sizeof(line));
        if (n)
        {
            Serial.write(reinterpret_cast<const uint8_t*>(line), n);
            return;
        }
        n = camera->nextLine(line, sizeof(line));
        if (n == 0 || Serial.availableForWrite() < static_cast<int>(n)) return;
        Serial.write(reinterpret_cast<const uint8_t*>(line), n);
        camera->lineSent();
    }

    template <typename SensorType>
    static const char* sensorState(const SensorType* sensor)
    {
        return !sensor ? "none" : sensor->isAvailable() ? "ok" : "noresp";
    }

    FlightController& controller;
    const BatteryMonitor* battery = nullptr;
    const IFlightRecorder* recorder = nullptr;
    const MavlinkTelemetry* mavlink = nullptr;
    Autopilot* autopilot;
    LoopStats* loopStats;
    MissionUpload missionUpload;
    CameraStream* camera = nullptr;
    void (*cameraDiag)() = nullptr;

    bool live = false;
    uint32_t liveUntilMs = 0;
    uint32_t lastFrameMs = 0;
    uint32_t framesSent = 0;
    uint32_t framesSkipped = 0;
};
