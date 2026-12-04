#pragma once
#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "copter/Battery.h"
#include "copter/CopterController.h"
#include "copter/FlightWear.h"
#include "copter/GpsHome.h"
#include "copter/Params.h"
#include "hal/ResetCause.h"
#include "rc/RcReceiver.h"
#include "sensors/SensorInterface.h"
#include "telemetry/BflEncoder.h"
#include "telemetry/BlackBoxCore.h"
#include "telemetry/FirmwareIdentity.h"
#include "telemetry/LoopStats.h"

// ============================================================
// ЧЁРНЫЙ ЯЩИК МУЛЬТИКОПТЕРА — на SD-карту (STM32H743) или SPI-флеш платы
// (STM32F405, hal/SpiNorFlash.h), тем же форматом и
// той же выгрузкой, что у самолёта (BlackBoxCore.h, BlackBoxFormat.h):
// tools/blackbox.py и вкладка «Ящик» в OpenPlane Studio читают оба.
//
// Что пишется:
//   QGYRO  каждый цикл (blackbox_sample_rate): гироскоп до и после
//          фильтров, уставки, время работы цикла — для настройки PID и
//          спектра шума;
//   QCTRL  тогда же: P, I, D, F по осям, команды моторам 1–4, газ
//          (blackbox_disable_pids — вместо неё QMOT4: моторы и газ);
//   QDEBUG тогда же, если выбран debug_mode: debug[0..7] как в BF;
//   QMOT8  тогда же, если моторов больше четырёх: моторы 5–8;
//   QCHIRP тогда же, пока идёт chirp: возбуждение, команда оси, гироскоп
//          до и после фильтров — для частотной характеристики (168);
//   QSTATE 50 Гц: углы, высота, стики, батарея, обороты, связь, режим,
//          флаги, запреты ARM;
//   GPS    каждое новое решение (кроме blackbox_disable_gps); SYS — 1 Гц:
//          цикл, приёмник, сам ящик;
//   EVENT  ARM/DISARM, режим, failsafe, авария, связь, батарея, профили,
//          запрет ARM, GPS и дом, проверка моторов;
//   в начале полёта — схема, сборка, PID и фильтры, всё, что задано в CLI.
//
// Когда пишет (blackbox_mode, как в Betaflight): NORMAL — пока ARM,
// MOTOR_TEST — пока крутятся моторы (и проверка моторов на столе), ALWAYS —
// с включения. С предзаписью PREROLL_MS и дописью POSTROLL_MS. После
// перезагрузки из-за сбоя — сразу. blackbox_device = NONE — не пишет.
//
// Выгрузка в формате Betaflight (Blackbox Explorer, PIDtoolbox): команда
// ПК «bb bfl N [бод]» — полёт переводится на лету (telemetry/BflEncoder.h)
// и уходит кадрами A5 5B, u16 номер, u16 длина, данные, u32 CRC-32; кадр
// длины 0 — конец, затем BB:DONE n bytes crc. tools/blackbox.py download --bfl.
// ============================================================

class CopterBlackBox : public BlackBoxCore
{
public:
    enum class Mode : uint8_t { NORMAL, MOTOR_TEST, ALWAYS };

    static constexpr uint32_t PREROLL_MS = 2000;
    static constexpr uint32_t POSTROLL_MS = 2000;
    // В покое свободно не меньше: такт (снимки) + события — без вытеснения при push.
    static constexpr uint32_t IDLE_HEADROOM_BYTES = 4 * BlackBoxFormat::MAX_RECORD;
    static constexpr uint32_t STATE_PERIOD_MS = 20;
    static constexpr uint32_t SYS_PERIOD_MS = 1000;
    static constexpr uint32_t NAV_PERIOD_MS = 100;

    CopterBlackBox(copter::CopterController& controller, copter::CopterParams& paramsRef, BlackBoxStorage& flightStorage,
                   LoopStats& stats, RcReceiver& receiver)
        : BlackBoxCore(flightStorage), ctl(controller), params(paramsRef), loopStats(stats), rx(receiver)
    {
    }

    void setBattery(const copter::BatteryMonitor* b) { battery = b; }
    void setGuard(const copter::EscGuard* g) { guard = g; }
    // P17b: запас до дома — смены вердикта и наименьший за полёт событиями
    void setReturnBudget(const copter::ReturnBudget* b) { returnBudget = b; }
    const copter::ReturnFlightLog& returnFlightLog() const { return rthLog; }
    // P15: наибольшая температура регуляторов сейчас, °C (<0 — не сообщают); 100 Гц
    void setEscTemperature(int16_t c)
    {
        if (armedFlag) wear.addEscTemperature(c);
    }
    const copter::FlightWear& flightWear() const { return wear; }
    void setGps(const GpsSensor* g, const copter::GpsHome* h)
    {
        gps = g;
        home = h;
    }
    void setSensors(const ImuSensor* i, const BarometerSensor* b)
    {
        imu = i;
        baro = b;
    }

    // Настройки blackbox_* (при включении и после save).
    void configure(bool on, Mode m, uint8_t sampleDivider)
    {
        enabled = on;
        mode = m;
        divider = sampleDivider ? sampleDivider : 1;
        fields = params.logFields();
        setHeadSeconds(static_cast<uint32_t>(params.value(copter::PARAM_BLACKBOX_HEAD_S)));
    }

    const copter::LogFields& logFields() const { return fields; }

    // Носитель, очередь, задача записи. false — места нет (карты, файла
    // BLACKBOX.BIN или флеша нет): ящик выключен, полёту это не мешает.
    // ringMemory — своя память под очередь (F405: CCM), иначе — из кучи.
    bool begin(bool startTask = true, uint8_t* ringMemory = nullptr, uint32_t ringBytes = Config::BLACKBOX_RING_STM32_BYTES)
    {
        resetReason = readResetCause();
        resetStartPending = isCrashReset(resetReason);
        if (!beginCore(ringBytes, ringMemory ? ringMemory : static_cast<uint8_t*>(malloc(ringBytes)))) return false;
        printStatus(Serial);
        if (resetStartPending)
        {
            Serial.printf("BlackBox: перезагрузка из-за сбоя (%s) — запись включается сразу\n", resetCauseName(resetReason));
        }
        if (startTask) startWriterTask();
        return true;
    }

    // Полётный цикл: после каждого такта. sens — датчики как пришли, rc —
    // пульт, out — что ушло на моторы, workUs — сколько длилась работа такта.
    void update(const copter::CopterSensors& sens, const copter::CopterRc& rc, const copter::CopterOutputs& out,
                uint32_t workUs)
    {
        if (state == State::Off) return;

        nowUs = micros();
        nowMs = millis();
        const bool armed = ctl.isArmed();
        armedFlag = armed;

        if (state != State::Stopping) detectEvents(rc);
        decideStartStop(armed, out.spinning);
        if (armed) wear.addGyro(sens.gyro, ctl.getStatus().rates);

        // место под такт — за счёт старой предзаписи, без «очередь переполнена»
        if (state == State::Idle) ring.trimOlderThan(nowUs, PREROLL_MS * 1000UL, IDLE_HEADROOM_BYTES);
        if (state != State::Stopping && enabled) sample(sens, rc, out, workUs);
        cycle++;
        wakeWriter();
    }

    Mode getMode() const { return mode; }
    bool isEnabled() const { return enabled; }

    // «bb bfl N [бод]» — полёт в формате BF; остальное — как у ящика.
    void handleHostCommand(const char* line) override
    {
        unsigned flight = 0;
        unsigned long baud = 0;
        if (sscanf(line, "bb bfl %u %lu", &flight, &baud) >= 1)
        {
            sendBfl(static_cast<uint16_t>(flight), baud ? baud : consoleBaud());
            return;
        }
        BlackBoxCore::handleHostCommand(line);
    }

private:
    static constexpr uint8_t BFL_MAGIC_1 = 0x5B;

    // Выход кодировщика -> кадры в Serial (буфер — вторая половина header).
    class FrameSink : public bfl::Sink
    {
    public:
        FrameSink(uint8_t* buffer, uint32_t size) : buf(buffer), cap(size) {}
        void put(const uint8_t* d, size_t n) override
        {
            while (n > 0)
            {
                const size_t room = cap - fill;
                const size_t k = n < room ? n : room;
                memcpy(buf + fill, d, k);
                fill += static_cast<uint32_t>(k);
                d += k;
                n -= k;
                if (fill == cap) flush();
            }
        }
        void flush()
        {
            if (fill == 0) return;
            frame(buf, fill);
            fill = 0;
        }
        void end() { frame(nullptr, 0); }
        uint32_t bytes = 0, crcAll = 0;

    private:
        void frame(const uint8_t* data, uint32_t length)
        {
            const uint8_t head[6] = { 0xA5, BFL_MAGIC_1, static_cast<uint8_t>(index), static_cast<uint8_t>(index >> 8),
                                      static_cast<uint8_t>(length), static_cast<uint8_t>(length >> 8) };
            const uint32_t crc = length ? BlackBoxFormat::crc32(data, length) : 0;
            if (length) crcAll = BlackBoxFormat::crc32(data, length, crcAll);
            Serial.write(head, sizeof(head));
            if (length) Serial.write(data, length);
            Serial.write(reinterpret_cast<const uint8_t*>(&crc), sizeof(crc));
            bytes += length;
            ++index;
        }
        uint8_t* buf;
        uint32_t cap;
        uint32_t fill = 0;
        uint16_t index = 0;
    };

    // Как sendFlight, только сектора идут через кодировщик BF.
    void sendBfl(uint16_t number, unsigned long baud)
    {
        if (isRecording() || vehicleArmed())
        {
            Serial.println("BB:ERR занято: идёт запись или заармлено");
            return;
        }
        takeLock(portMAX_DELAY);
        const BlackBoxStorage::Flight* found = storage.findFlight(number);
        if (!found)
        {
            giveLock();
            Serial.printf("BB:ERR нет полёта %u\n", number);
            return;
        }
        const BlackBoxStorage::Flight f = *found;
        Serial.printf("BB:BFL n=%u sectors=%lu baud=%lu\n", f.number, static_cast<unsigned long>(f.sectors), baud);
        Serial.flush();
        const unsigned long oldBaud = consoleBaud();
        if (baud != oldBaud) setSerialBaud(baud);
        bool go = false;
        for (const uint32_t waitStart = millis(); millis() - waitStart < 3000 && !go;)
        {
            while (Serial.available()) go = go || Serial.read() == 'G';
            if (!go) delay(1);
        }
        FrameSink sink(header + BlackBoxFormat::SECTOR_SIZE, HEADER_BUFFER - BlackBoxFormat::SECTOR_SIZE);
        if (go)
        {
            bfl::Writer writer(sink);
            bfl::CopterBflConverter conv(writer);
            // голова полёта первой, потом последние минуты (кольцо P74)
            storage.forEachInReadOrder(f, header, [&](const uint8_t* sector) { conv.sector(sector); });
            conv.finish();
            sink.flush();
            sink.end();
            Serial.flush();
        }
        delay(150);
        if (baud != oldBaud) setSerialBaud(oldBaud);
        delay(50);
        giveLock();
        if (go)
        {
            Serial.printf("BB:DONE n=%u bytes=%lu crc=%08lx\n", f.number, static_cast<unsigned long>(sink.bytes),
                          static_cast<unsigned long>(sink.crcAll));
        }
        else
        {
            Serial.println("BB:ERR ПК не ответил на новой скорости");
        }
    }

    copter::CopterController& ctl;
    copter::CopterParams& params;
    LoopStats& loopStats;
    RcReceiver& rx;
    const copter::BatteryMonitor* battery = nullptr;
    const copter::EscGuard* guard = nullptr;
    copter::FlightWear wear;   // P15: вибрации и нагрев за полёт
    const copter::ReturnBudget* returnBudget = nullptr;
    copter::ReturnFlightLog rthLog;   // P17b
    const GpsSensor* gps = nullptr;
    const copter::GpsHome* home = nullptr;
    const ImuSensor* imu = nullptr;
    const BarometerSensor* baro = nullptr;

    bool enabled = true;
    Mode mode = Mode::NORMAL;
    uint8_t divider = 1;
    copter::LogFields fields;

    ResetCause resetReason = ResetCause::Unknown;
    bool resetStartPending = false;
    uint32_t lastStateMs = 0, lastSysMs = 0, lastNavMs = 0;
    uint8_t lastNavFlags = 0;
    uint32_t lastGpsStamp = 0;
    uint32_t armRequestMs = 0;
    static constexpr uint32_t ARM_REFUSE_MS = 100;

    struct Seen
    {
        bool valid = false;
        bool armed = false;
        uint8_t mode = 0xFF;
        uint8_t state = 0xFF;
        bool crashed = false;
        bool linkLost = false;
        uint8_t battery = 0xFF;
        uint8_t overload = 0;
        uint8_t pidProfile = 0xFF, rateProfile = 0xFF;
        bool armSwitch = false;
        uint8_t gpsFix = 0xFF;
        bool home = false;
        bool motorTest = false;
        uint8_t rescue = 0;      // RescuePhase::IDLE
        bool trainer = false;    // режим ACRO TRAINER
        bool chirp = false;      // идёт качание частоты
        uint8_t gpsSpoof = 0;    // GpsSpoof::NONE
        bool crashRecovery = false, yawSpin = false, gyroSaturated = false;
        uint8_t headingSource = 0xFF;
        uint8_t posFail = 0;     // PosHoldFail::NONE
    } seen;

    bool vehicleArmed() const override { return ctl.isArmed(); }

    void onRecordingStart() override
    {
        const copter::CopterStatus& s = ctl.getStatus();
        event("состояние: ARM=%s MODE=%s RX=%s БАТАРЕЯ=%.2f В", ctl.isArmed() ? "YES" : "NO", copter::copterModeName(s.mode),
              rx.isSignalLost() ? "LOST" : "OK", static_cast<double>(battery ? battery->volts() : s.volts));
    }

    // ---------------- старт и остановка ----------------

    void decideStartStop(bool armed, bool spinning)
    {
        if (!enabled)
        {
            if (state == State::Recording) stop("blackbox_device = NONE");
            return;
        }
        if (state == State::Idle)
        {
            if (manualStartRequested) start("вручную", true, false);
            else if (resetStartPending) start("перезагрузка после сбоя", false, true);
            else if (mode == Mode::ALWAYS) start("blackbox_mode = ALWAYS", false, false);
            else if (mode == Mode::NORMAL && armed) start("ARM", false, false);
            else if (mode == Mode::MOTOR_TEST && spinning) start("моторы крутятся", false, false);
            manualStartRequested = false;
            manualStopRequested = false;
            resetStartPending = false;
            return;
        }
        if (state != State::Recording) return;

        if (manualStopRequested)
        {
            manualStopRequested = false;
            stop("вручную");
            return;
        }
        if (manualTimeUp())
        {
            stop("проба из Studio");
            return;
        }
        if (armed)
        {
            manualRecording = false;
            resetRecording = false;
        }
        if (manualRecording || mode == Mode::ALWAYS) return;

        const bool active = mode == Mode::MOTOR_TEST ? spinning : armed;
        disarmedSinceMs = active ? 0 : (disarmedSinceMs ? disarmedSinceMs : (nowMs ? nowMs : 1));
        const bool holdAfterReset = resetRecording && nowMs - recordingStartMs < Config::BLACKBOX_RESET_HOLD_MS;
        if (disarmedSinceMs && nowMs - disarmedSinceMs >= POSTROLL_MS && !holdAfterReset)
        {
            stop(mode == Mode::MOTOR_TEST ? "моторы остановились" : "DISARM");
        }
    }

    // ---------------- события ----------------

    static void blockerCodes(uint32_t mask, char* out, size_t size)
    {
        out[0] = '\0';
        for (uint32_t bit = 1; bit && bit <= copter::ARM_BLOCK_LAST; bit <<= 1)
        {
            if (!(mask & bit)) continue;
            if (out[0]) strncat(out, " ", size - strlen(out) - 1);
            strncat(out, copter::armBlockCode(bit), size - strlen(out) - 1);
        }
    }

    void wearEvent()
    {
        if (!wear.hasVibration()) return;
        if (wear.hasEscTemperature())
            event("ТО: вибрации %.1f °/с, регуляторы до %d °C", static_cast<double>(wear.vibrationDps()),
                  static_cast<int>(wear.escTemperatureC()));
        else
            event("ТО: вибрации %.1f °/с", static_cast<double>(wear.vibrationDps()));
    }

    void detectEvents(const copter::CopterRc& rc)
    {
        const copter::CopterStatus& s = ctl.getStatus();
        const bool first = !seen.valid;
        seen.valid = true;
        const bool armed = ctl.isArmed();

        if (first || armed != seen.armed)
        {
            if (!first || armed) event(armed ? "ARM" : "DISARM");
            if (armed) wear.reset();
            // P15: вибрации и нагрев регуляторов за полёт — Studio ведёт по ним ТО
            if (!first && !armed) wearEvent();
            // P17b: наименьший запас до дома за полёт — Studio кладёт в журнал пилота
            if (!first && !armed)
            {
                char t[200];
                if (rthLog.summary(t, sizeof(t))) event("%s", t);
            }
            // P14: сопротивление батареи по просадке за полёт — Studio ведёт по нему износ
            if (!first && !armed && battery && battery->resistanceOhms() > 0.0f)
            {
                const float mohm = battery->resistanceOhms() * 1000.0f;
                event("батарея: R=%.1f мОм (%.1f на банку), %.0f мА·ч", static_cast<double>(mohm),
                      static_cast<double>(mohm / (battery->cells() ? battery->cells() : 1)), static_cast<double>(battery->mahDrawn()));
            }
            seen.armed = armed;
        }
        // пилот включил ARM, а коптер за ARM_REFUSE_MS не заармился — почему (один раз)
        if (rc.armSwitch && !seen.armSwitch && !armed) armRequestMs = nowMs ? nowMs : 1;
        if (armed || !rc.armSwitch) armRequestMs = 0;
        if (armRequestMs && nowMs - armRequestMs >= ARM_REFUSE_MS)
        {
            char codes[160];
            blockerCodes(s.armBlockers, codes, sizeof(codes));
            event("ARM отклонён: %s", codes[0] ? codes : "?");
            armRequestMs = 0;
        }
        seen.armSwitch = rc.armSwitch;
        if (static_cast<uint8_t>(s.mode) != seen.mode)
        {
            event("режим %s", copter::copterModeName(s.mode));
            seen.mode = static_cast<uint8_t>(s.mode);
        }
        if (static_cast<uint8_t>(s.state) != seen.state)
        {
            if (s.state == copter::CopterState::FAILSAFE) event("FAILSAFE: нет связи — выравнивание и снижение");
            else if (seen.state == static_cast<uint8_t>(copter::CopterState::FAILSAFE)) event("FAILSAFE: кончился");
            seen.state = static_cast<uint8_t>(s.state);
        }
        // GPS Rescue и ACRO TRAINER — Studio по ним видит, проверен ли возврат
        // и пробовал ли пилот тренер (подсказки P06)
        if (static_cast<uint8_t>(s.rescuePhase) != seen.rescue)
        {
            event("GPS Rescue: %s", copter::rescuePhaseName(s.rescuePhase));
            seen.rescue = static_cast<uint8_t>(s.rescuePhase);
        }
        // подмена GPS (copter/GpsIntegrity.h) — Studio рисует по ней дорожку доверия
        if (static_cast<uint8_t>(s.gpsSpoof) != seen.gpsSpoof)
        {
            if (s.gpsSpoof != copter::GpsSpoof::NONE)
                event("GPS: подмена (%s) — GPS выключен из навигации", copter::gpsSpoofName(s.gpsSpoof));
            else
                event("GPS: подмена снята");
            seen.gpsSpoof = static_cast<uint8_t>(s.gpsSpoof);
        }
        if (rc.acroTrainer != seen.trainer)
        {
            event("ACRO TRAINER: %s", rc.acroTrainer ? "вкл" : "выкл");
            seen.trainer = rc.acroTrainer;
        }
        if (s.chirpActive != seen.chirp)
        {
            static const char* const AXES[] = { "roll", "pitch", "yaw" };
            if (s.chirpActive)
                event("chirp: %s, свип %u, %.1f–%.1f Гц", AXES[s.chirpAxis % 3], s.chirpRun,
                      static_cast<double>(ctl.getChirp().startHz()), static_cast<double>(ctl.getChirp().endHz()));
            else
                event("chirp: конец — %s", copter::chirpEndName(s.chirpEnd));
            seen.chirp = s.chirpActive;
        }
        // защиты (P56): когда сработали — Studio ставит метку на шкале
        if (s.crashRecovery != seen.crashRecovery)
        {
            if (s.crashRecovery) event("crash recovery: удар в воздухе — выравнивание");
            seen.crashRecovery = s.crashRecovery;
        }
        if (s.yawSpin != seen.yawSpin)
        {
            if (s.yawSpin) event("yaw spin recovery: раскрутка по рысканью — останавливаю");
            seen.yawSpin = s.yawSpin;
        }
        if (s.gyroSaturated != seen.gyroSaturated)
        {
            event(s.gyroSaturated ? "гироскоп в упоре: горизонт под вопросом" : "гироскоп: из упора вышел");
            seen.gyroSaturated = s.gyroSaturated;
        }
        if (static_cast<uint8_t>(s.headingSource) != seen.headingSource)
        {
            if (seen.headingSource != 0xFF || s.headingSource != copter::HeadingSource::NONE)
                event("курс: %s", copter::headingSourceName(s.headingSource));
            seen.headingSource = static_cast<uint8_t>(s.headingSource);
        }
        if (static_cast<uint8_t>(s.posHoldFail) != seen.posFail)
        {
            if (s.posHoldFail != copter::PosHoldFail::NONE)
                event("POS HOLD: не держит — %s", copter::posHoldFailName(s.posHoldFail));
            else
                event("POS HOLD: держит");
            seen.posFail = static_cast<uint8_t>(s.posHoldFail);
        }
        if (s.crashed != seen.crashed)
        {
            if (s.crashed) event("авария: переворот или потеря управления — моторы выключены");
            seen.crashed = s.crashed;
        }
        const bool lost = rx.isSignalLost();
        if (first || lost != seen.linkLost)
        {
            if (!first || lost) event(lost ? "связь: потеряна" : "связь: есть");
            seen.linkLost = lost;
        }
        if (battery && static_cast<uint8_t>(battery->state()) != seen.battery)
        {
            if (!first) event("батарея: %s, %.2f В", copter::batteryStateName(battery->state()), static_cast<double>(battery->volts()));
            seen.battery = static_cast<uint8_t>(battery->state());
        }
        if (guard && static_cast<uint8_t>(guard->state()) != seen.overload)
        {
            const copter::Overload o = guard->state();
            if (o != copter::Overload::NONE)
            {
                const copter::EscGuardConfig& c = guard->config();
                if (o == copter::Overload::ESC)
                    event("перегрузка: регулятор, до %.1f А на мотор (длительный %.0f А, пиковый %.0f А)",
                          static_cast<double>(guard->flightStats().maxMotorA), static_cast<double>(c.escContinuousA),
                          static_cast<double>(c.burstA()));
                else
                    event("перегрузка: батарея, %.1f А при пределе %.0f А (%.0fC)", static_cast<double>(battery ? battery->amps() : 0.0f),
                          static_cast<double>(c.batteryMaxA()), static_cast<double>(c.batteryC));
            }
            else
            {
                event("перегрузка: кончилась");
            }
            seen.overload = static_cast<uint8_t>(o);
        }
        if (returnBudget)
        {
            char t[200];
            if (rthLog.update(armed, returnBudget->result(), t, sizeof(t))) event("%s", t);
        }
        if (params.pidProfile() != seen.pidProfile || params.rateProfile() != seen.rateProfile)
        {
            if (!first) event("профиль PID %u, профиль расходов %u", params.pidProfile() + 1u, params.rateProfile() + 1u);
            seen.pidProfile = params.pidProfile();
            seen.rateProfile = params.rateProfile();
        }
        if (gps && gps->isAvailable() && gps->getGpsData().fixType != seen.gpsFix)
        {
            seen.gpsFix = gps->getGpsData().fixType;
            event("GPS: фикс %u, спутников %u", seen.gpsFix, gps->getGpsData().numSatellites);
        }
        if (gps && gps->isAvailable()) gpsTimeEventOnce(gps->getGpsData().utcUnix);
        if (home && home->hasHome() != seen.home)
        {
            event(home->hasHome() ? "дом: поставлен" : "дом: сброшен");
            seen.home = home->hasHome();
        }
        if (ctl.motorTestActive() != seen.motorTest)
        {
            event(ctl.motorTestActive() ? "проверка моторов: старт" : "проверка моторов: конец");
            seen.motorTest = ctl.motorTestActive();
        }
        if (ring.dropped() != reportedDropped && nowMs - dropReportMs >= 1000)
        {
            event("очередь переполнена: потеряно записей %lu (blackbox_sample_rate = 1/2 — вдвое меньше)",
                  static_cast<unsigned long>(ring.dropped() - reportedDropped));
            reportedDropped = ring.dropped();
            dropReportMs = nowMs;
        }
    }

    // ---------------- снимки ----------------

    static int16_t i16(float value)
    {
        if (!(value == value)) return 0;   // NaN
        return static_cast<int16_t>(constrain(lroundf(value), -32768L, 32767L));
    }

    static uint16_t u16(float value)
    {
        if (!(value == value)) return 0;
        return static_cast<uint16_t>(constrain(lroundf(value), 0L, 65535L));
    }

    uint16_t flags(const copter::CopterSensors& sens, const copter::CopterRc& rc) const
    {
        namespace F = BlackBoxFormat::CopterFlag;
        const copter::CopterStatus& s = ctl.getStatus();
        uint16_t f = 0;
        if (ctl.isArmed()) f |= F::ARMED;
        if (s.airborne) f |= F::AIRBORNE;
        if (s.saturated) f |= F::SATURATED;
        if (s.crashed) f |= F::CRASHED;
        if (s.state == copter::CopterState::FAILSAFE) f |= F::FAILSAFE;
        if (rx.isSignalLost()) f |= F::RX_LOST;
        if (ctl.getSettings().airmode || rc.airmode) f |= F::AIRMODE;
        if (sens.imuOk) f |= F::IMU_OK;
        if (sens.baroOk) f |= F::BARO_OK;
        if (gps && gps->isAvailable() && gps->getGpsData().fixType >= 3) f |= F::GPS_FIX;
        if (home && home->hasHome()) f |= F::HOME;
        if (battery && battery->state() == copter::BatteryState::WARNING) f |= F::BAT_WARN;
        if (battery && battery->state() == copter::BatteryState::CRITICAL) f |= F::BAT_CRIT;
        if (ctl.motorTestActive()) f |= F::MOTOR_TEST;
        if (manualRecording) f |= F::MANUAL;
        if (guard && guard->state() != copter::Overload::NONE) f |= F::OVERLOAD;
        return f;
    }

    static uint8_t navFlags(const copter::CopterStatus& s)
    {
        namespace F = BlackBoxFormat::CopterNavFlag;
        uint8_t f = 0;
        if (s.posValid) f |= F::POS_VALID;
        if (s.crashRecovery) f |= F::CRASH_RECOVERY;
        if (s.yawSpin) f |= F::YAW_SPIN;
        if (s.gyroSaturated) f |= F::GYRO_SATURATED;
        if (s.magDisagrees) f |= F::MAG_DISAGREES;
        if (s.gpsSpoof != copter::GpsSpoof::NONE) f |= F::GPS_SPOOF;
        if (s.runawayCheck) f |= F::RUNAWAY_CHECK;
        if (s.turtle) f |= F::TURTLE;
        return f;
    }

    static int32_t cm(float metres)
    {
        if (!(metres == metres)) return 0;
        return static_cast<int32_t>(lroundf(constrain(metres, -2.0e7f, 2.0e7f) * 100.0f));
    }

    void navRecord(const copter::CopterStatus& s, uint8_t f)
    {
        BlackBoxFormat::CopterNavRecord r;
        r.tUs = nowUs;
        r.posNcm = cm(s.posN);
        r.posEcm = cm(s.posE);
        r.velNcms = i16(s.velN * 100.0f);
        r.velEcms = i16(s.velE * 100.0f);
        const bool holding = s.posHoldPhase != copter::PosHoldPhase::OFF;
        r.tgtNcm = holding ? cm(s.posTargetN) : 0;
        r.tgtEcm = holding ? cm(s.posTargetE) : 0;
        float heading = fmodf(s.heading, 360.0f);
        if (heading < 0.0f) heading += 360.0f;
        r.heading = u16(heading * 100.0f);
        r.headingSource = static_cast<uint8_t>(s.headingSource);
        r.holdPhase = static_cast<uint8_t>(s.posHoldPhase);
        r.holdFail = static_cast<uint8_t>(s.posHoldFail);
        r.rescuePhase = static_cast<uint8_t>(s.rescuePhase);
        r.gpsTrust = s.gpsTrust;
        r.flags = f;
        pushRecord(BlackBoxFormat::REC_QNAV, r);
    }

    // debug[0..7] для debug_mode — как в BF (единицы — docs/COPTER.md, «Чёрный ящик»).
    void debugRecord(const copter::CopterSensors& sens, const copter::CopterStatus& s)
    {
        using copter::DebugMode;
        BlackBoxFormat::CopterDebugRecord r{};
        r.tUs = nowUs;
        r.mode = copter::debugModeBf(fields.debug);
        int16_t* d = r.debug;
        const copter::GyroFilter& f = ctl.getGyroFilter();
        switch (fields.debug)
        {
            case DebugMode::BATTERY:
                d[0] = i16((battery ? battery->volts() : s.volts) * 100.0f);   // 0.01 В
                d[1] = battery ? i16(battery->amps() * 100.0f) : 0;           // 0.01 А
                d[2] = battery ? i16(battery->mahDrawn()) : 0;                // мА·ч
                break;
            case DebugMode::GYRO_FILTERED:
                for (uint8_t a = 0; a < 3; ++a) d[a] = i16(s.rates[a]);       // °/с
                break;
            case DebugMode::ACCELEROMETER:
                for (uint8_t a = 0; a < 3; ++a) d[a] = i16(s.accIn[a] * 2048.0f);   // acc_1G = 2048
                break;
            case DebugMode::GYRO_SCALED:
                for (uint8_t a = 0; a < 3; ++a) d[a] = i16(sens.gyro[a]);     // °/с до фильтров
                break;
            case DebugMode::ALTITUDE:
                d[0] = i16(s.altitude * 100.0f);    // см
                d[1] = i16(s.climbRate * 100.0f);   // см/с
                d[2] = i16(s.altTarget * 100.0f);
                break;
            case DebugMode::FFT_FREQ:
                for (uint8_t i = 0; i < 3; ++i) d[i] = i16(f.dynNotchHz(0, i));   // Гц, пики по крену
                d[3] = i16(sens.gyro[0]);
                break;
            case DebugMode::RC_SMOOTHING:
                d[0] = i16(s.rcFrameHz);
                d[1] = i16(s.rcSetpointCutoffHz);
                d[2] = i16(s.rcThrottleCutoffHz);
                break;
            case DebugMode::RPM_FILTER:
                for (uint8_t m = 0; m < 4; ++m) d[m] = i16(f.motorNotchHz(m, 0));   // Гц, основной режектор мотора
                break;
            case DebugMode::D_MIN:
                d[0] = i16(ctl.dBoost(0) * 100.0f);   // % подъёма к d_max
                d[1] = i16(ctl.dBoost(1) * 100.0f);
                d[2] = i16(ctl.axisTerms(0).d * 1000.0f);   // D, как axisD в BF
                d[3] = i16(ctl.axisTerms(1).d * 1000.0f);
                break;
            case DebugMode::DYN_IDLE:
                d[0] = i16(s.dynIdleIncrease * 1000.0f);   // добавка, 0.1 %
                d[3] = i16(s.dynIdleSlowestHz * 10.0f);    // самый медленный мотор, 0.1 об/с
                break;
            case DebugMode::FEEDFORWARD:
                d[0] = i16(s.setpoint[0]);
                d[1] = i16(ctl.axisTerms(0).ff * 1000.0f);
                d[2] = i16(s.setpoint[1]);
                d[3] = i16(ctl.axisTerms(1).ff * 1000.0f);
                break;
            default:
                break;
        }
        pushRecord(BlackBoxFormat::REC_QDEBUG, r);
    }

    void sample(const copter::CopterSensors& sens, const copter::CopterRc& rc, const copter::CopterOutputs& out, uint32_t workUs)
    {
        countRate();
        const copter::CopterStatus& s = ctl.getStatus();
        if (cycle % divider == 0)
        {
            BlackBoxFormat::CopterGyroRecord g;
            g.tUs = nowUs;
            for (uint8_t a = 0; a < 3; ++a)
            {
                g.gyro[a] = i16(sens.gyro[a] * 10.0f);
                g.gyroF[a] = i16(s.rates[a] * 10.0f);
                g.setpoint[a] = i16(s.setpoint[a] * 10.0f);
            }
            g.workUs = static_cast<uint16_t>(workUs > 65535 ? 65535 : workUs);
            pushRecord(BlackBoxFormat::REC_QGYRO, g);

            if (fields.pids)
            {
                BlackBoxFormat::CopterCtrlRecord c;
                c.tUs = nowUs;
                for (uint8_t a = 0; a < 3; ++a)
                {
                    const copter::AxisTerms& t = ctl.axisTerms(a);
                    c.pid[a][0] = i16(t.p * 10000.0f);
                    c.pid[a][1] = i16(t.i * 10000.0f);
                    c.pid[a][2] = i16(t.d * 10000.0f);
                    c.pid[a][3] = i16(t.ff * 10000.0f);
                }
                for (uint8_t m = 0; m < 4; ++m) c.motor[m] = u16(out.motor[m] * 1000.0f);
                c.thrust = u16(s.throttle * 1000.0f);
                pushRecord(BlackBoxFormat::REC_QCTRL, c);
            }
            else
            {
                BlackBoxFormat::CopterMotorRecord c;
                c.tUs = nowUs;
                for (uint8_t m = 0; m < 4; ++m) c.motor[m] = u16(out.motor[m] * 1000.0f);
                c.thrust = u16(s.throttle * 1000.0f);
                pushRecord(BlackBoxFormat::REC_QMOT4, c);
            }
            if (fields.debug != copter::DebugMode::NONE) debugRecord(sens, s);

            if (s.chirpActive)
            {
                BlackBoxFormat::CopterChirpRecord q;
                const uint8_t ca = s.chirpAxis < 3 ? s.chirpAxis : 0;
                q.tUs = nowUs;
                q.excite = i16(s.chirpExcitation * 10000.0f);
                q.command = i16(s.chirpCommand * 10000.0f);
                q.gyro = i16(sens.gyro[ca] * 10.0f);
                q.gyroF = i16(s.rates[ca] * 10.0f);
                q.hz = u16(s.chirpHz * 10.0f);
                q.axis = ca;
                q.run = s.chirpRun;
                pushRecord(BlackBoxFormat::REC_QCHIRP, q);
            }

            if (out.count > 4)
            {
                BlackBoxFormat::CopterMotor8Record m8;
                m8.tUs = nowUs;
                for (uint8_t m = 0; m < 4; ++m) m8.motor[m] = u16(out.motor[4 + m] * 1000.0f);
                pushRecord(BlackBoxFormat::REC_QMOT8, m8);
            }
        }

        if (nowMs - lastStateMs >= STATE_PERIOD_MS)
        {
            lastStateMs = nowMs;
            BlackBoxFormat::CopterStateRecord r;
            r.tUs = nowUs;
            r.roll = i16(s.roll * 100.0f);
            r.pitch = i16(s.pitch * 100.0f);
            float yaw = fmodf(s.yaw, 360.0f);
            if (yaw < 0.0f) yaw += 360.0f;
            r.yaw = u16(yaw * 100.0f);
            r.altDm = i16(s.altitude * 10.0f);
            r.climbCms = i16(s.climbRate * 100.0f);
            r.altTargetDm = i16(s.altTarget * 10.0f);
            r.rc[0] = i16(rc.roll * 1000.0f);
            r.rc[1] = i16(rc.pitch * 1000.0f);
            r.rc[2] = i16(rc.yaw * 1000.0f);
            r.rcThrottle = u16(rc.throttle * 1000.0f);
            r.hover = u16(s.hoverLearned * 1000.0f);
            r.vbatMv = battery ? u16(battery->volts() * 1000.0f) : u16(s.volts * 1000.0f);
            r.ampsCa = battery ? u16(battery->amps() * 100.0f) : 0;
            r.mah = battery ? u16(battery->mahDrawn()) : 0;
            r.rotHz = u16(s.rotationHz);
            r.linkQuality = rx.getLinkQuality();
            r.mode = static_cast<uint8_t>(s.mode);
            r.state = static_cast<uint8_t>(s.state);
            r.profiles = static_cast<uint8_t>((params.pidProfile() << 4) | (params.rateProfile() & 0x0F));
            r.flags = flags(sens, rc);
            r.armBlockers = s.armBlockers;
            pushRecord(BlackBoxFormat::REC_QSTATE, r);
        }

        // навигация: 10 Гц, а защита сработала — сразу (крах и раскрутка короче 100 мс не бывают,
        // но метка на шкале должна стоять точно)
        {
            const uint8_t nf = navFlags(s);
            if (nowMs - lastNavMs >= NAV_PERIOD_MS || nf != lastNavFlags)
            {
                lastNavMs = nowMs;
                lastNavFlags = nf;
                navRecord(s, nf);
            }
        }

        if (fields.gps && gps && gps->isAvailable() && gps->getGpsData().timestamp != lastGpsStamp)
        {
            const GpsData& d = gps->getGpsData();
            lastGpsStamp = d.timestamp;
            BlackBoxFormat::GpsRecord r;
            r.tUs = nowUs;
            r.lat = static_cast<int32_t>(llround(d.latitude * 1e7));
            r.lon = static_cast<int32_t>(llround(d.longitude * 1e7));
            r.altMm = static_cast<int32_t>(lroundf(d.altitude * 1000.0f));
            r.speedCms = i16(d.groundSpeed * 100.0f);
            r.course = u16(d.heading * 100.0f);
            r.sats = d.numSatellites;
            r.fix = d.fixType;
            r.haccCm = u16(d.horizontalAccuracy * 100.0f);
            r.vaccCm = u16(d.verticalAccuracy * 100.0f);
            pushRecord(BlackBoxFormat::REC_GPS, r);
        }

        if (nowMs - lastSysMs >= SYS_PERIOD_MS)
        {
            lastSysMs = nowMs;
            BlackBoxFormat::SysRecord r;
            r.tUs = nowUs;
            r.loopHz = static_cast<uint16_t>(loopStats.hz > 65535 ? 65535 : loopStats.hz);
            r.loopAvgUs = static_cast<uint16_t>(loopStats.avgUs > 65535 ? 65535 : loopStats.avgUs);
            r.loopMaxUs = static_cast<uint16_t>(loopStats.maxUs > 65535 ? 65535 : loopStats.maxUs);
            r.heapFree = Rtos::freeHeapBytes();
            r.ibusGood = rx.getGoodFrameCount();
            r.ibusBad = rx.getBadFrameCount();
            r.imuTempC = imu ? i16(imu->getImuData().temperature * 100.0f) : 0;
            r.ringUsed = ring.used();
            r.dropped = ring.dropped();
            r.flashMaxUs = flashMaxUs;
            flashMaxUs = 0;
            const uint32_t freeKb = storage.freeBytes() / 1024;
            r.freeKb = static_cast<uint16_t>(freeKb > 65535 ? 65535 : freeKb);
            pushRecord(BlackBoxFormat::REC_SYS, r);
        }
    }

    // ---------------- заголовок полёта ----------------

    static const char* sensorName(const Sensor* sensor) { return sensor ? sensor->getSensorType() : "нет"; }

    void headerInfo(uint16_t flight, uint32_t ms) override
    {
        (void)flight;
        const copter::CopterTune& t = ctl.getTune();
        const copter::BuildSpec b = params.buildSpec();
        info("vehicle=copter");
        info("firmware=%s", OP_SOURCE_COMMIT);
        info("board=%s", OP_BOARD_ENV);
        info("build=%s", b.id ? b.id : "?");
        info("frame=%s", copter::frameName(t.frame.type));
        info("motors=%u", t.frame.count);
        info("start=%s", startReason);
        info("reset_reason=%s", resetCauseName(resetReason));
        info("uptime_ms=%lu", static_cast<unsigned long>(ms));
        info("loop_hz=%.0f", static_cast<double>(t.loopHz));
        info("rate.gyro_hz=%.0f", static_cast<double>(t.loopHz / divider));
        info("rate.state_hz=%lu", static_cast<unsigned long>(1000 / STATE_PERIOD_MS));
        info("rate.nav_hz=%lu", static_cast<unsigned long>(1000 / NAV_PERIOD_MS));
        static const char* const MODES[] = { "NORMAL", "MOTOR_TEST", "ALWAYS" };
        info("blackbox_mode=%s", MODES[static_cast<uint8_t>(mode) % 3]);
        info("debug_mode_bf=%u", static_cast<unsigned>(copter::debugModeBf(fields.debug)));
        info("fields=%s%s", fields.pids ? "pids " : "", fields.gps ? "gps" : "");
        info("bits.flags=%s", BlackBoxFormat::CopterFlag::NAMES);
        info("names.mode=ACRO HORIZON ANGLE ALT_HOLD POS_HOLD");
        info("names.state=DISARMED ARMED FAILSAFE");
        info("bits.nav_flags=%s", BlackBoxFormat::CopterNavFlag::NAMES);
        info("names.hsrc=NONE GPS MAG");
        info("names.hold=OFF MOVE BRAKE HOLD");
        info("names.hold_fail=NONE NO_GPS NO_HEADING DRIFT");
        info("names.rescue=IDLE CLIMB FLY_HOME DESCEND LAND ABORT");
        // всё одной записью не влезает (255 байт): флаги BF — биты 0–25, наши — с 26-го
        char codes[240];
        blockerCodes(copter::ARM_BLOCK_BF_MASK, codes, sizeof(codes));
        info("bits.arm_blockers=%s", codes);
        blockerCodes(~copter::ARM_BLOCK_BF_MASK, codes, sizeof(codes));
        info("bits.arm_blockers_from%u=%s", static_cast<unsigned>(copter::ARM_BLOCK_BF_COUNT), codes);
        info("sensor.imu=%s", sensorName(imu));
        info("sensor.baro=%s", sensorName(baro));
        info("sensor.gps=%s", sensorName(gps));

        // настройка, по которой летит (в единицах BF), и откуда она
        info("tune.source=%s", params.value(copter::PARAM_TUNE_SOURCE) > 0.5f ? "BETAFLIGHT" : "MODEL");
        const copter::AxisGains* g[3] = { &t.roll, &t.pitch, &t.yaw };
        static const char* const AXES[] = { "roll", "pitch", "yaw" };
        for (uint8_t a = 0; a < 3; ++a)
        {
            info("pid.%s=%.0f %.0f %.0f %.0f", AXES[a],
                 static_cast<double>(copter::gainToBf(copter::PidTerm::P, a, g[a]->p)),
                 static_cast<double>(copter::gainToBf(copter::PidTerm::I, a, g[a]->i)),
                 static_cast<double>(copter::gainToBf(copter::PidTerm::D, a, g[a]->d)),
                 static_cast<double>(copter::gainToBf(copter::PidTerm::F, a, g[a]->ff)));
            info("rates.%s=%.0f %.0f %.2f", AXES[a], static_cast<double>(t.rates[a].centerDps),
                 static_cast<double>(t.rates[a].maxDps), static_cast<double>(t.rates[a].expo));
        }
        info("filter.gyro_lpf_hz=%.0f", static_cast<double>(t.gyroLpfHz));
        info("filter.dterm_lpf_hz=%.0f", static_cast<double>(t.dtermLpfHz));
        info("filter.yaw_lpf_hz=%.0f", static_cast<double>(t.yawLpfHz));
        // ФНЧ D целиком (для расчёта контура по журналу): тип и срез двух ступеней,
        // динамический срез первой, режектор
        {
            const copter::FilterSpec& f = t.filters;
            info("filter.dterm=%u %.0f %u %.0f %.0f %.0f %.0f %.0f", static_cast<unsigned>(f.valid ? f.dterm1.type : copter::LpfType::PT1),
                 static_cast<double>(f.valid ? f.dterm1.hz : t.dtermLpfHz), static_cast<unsigned>(f.dterm2.type),
                 static_cast<double>(f.valid ? f.dterm2.hz : 0.0f), static_cast<double>(f.dtermDyn.minHz),
                 static_cast<double>(f.dtermDyn.maxHz), static_cast<double>(f.dtermNotch.hz), static_cast<double>(f.dtermNotch.cutoffHz));
        }
        info("pid.dmax=%.0f %.0f %.0f", static_cast<double>(copter::gainToBf(copter::PidTerm::D, 0, t.pid.dMax[0])),
             static_cast<double>(copter::gainToBf(copter::PidTerm::D, 1, t.pid.dMax[1])),
             static_cast<double>(copter::gainToBf(copter::PidTerm::D, 2, t.pid.dMax[2])));
        info("model.k=%.1f %.1f %.1f", static_cast<double>(t.kRoll), static_cast<double>(t.kPitch), static_cast<double>(t.kYaw));
        info("tune.level_gain=%.2f", static_cast<double>(t.levelGain));
        info("model.motor_tau_ms=%.1f", static_cast<double>(t.motorTauS * 1000.0f));
        info("filter.notch_q=%.1f", static_cast<double>(t.notchQ));
        info("model.crossover_hz=%.1f", static_cast<double>(t.crossoverHzRP));
        info("model.hover=%.3f", static_cast<double>(t.hoverThrust));
        info("model.rot_hz_hover=%.0f", static_cast<double>(t.rotHzHover));
        info("profile=%u", params.pidProfile() + 1u);
        info("rateprofile=%u", params.rateProfile() + 1u);

        // всё, что задано руками (как diff в CLI): «set.<имя>=<значение>»
        char value[48];
        for (uint16_t i = 0; i < copter::PARAM_COUNT; ++i)
        {
            const copter::ParamId id = static_cast<copter::ParamId>(i);
            const copter::ParamInfo& p = copter::paramInfo(id);
            const uint8_t slot = p.scope == copter::ParamScope::PID_PROFILE    ? params.pidProfile()
                                 : p.scope == copter::ParamScope::RATE_PROFILE ? params.rateProfile()
                                                                              : 0;
            if (!params.isSet(id, slot)) continue;
            params.format(id, slot, value, sizeof(value));
            info("set.%s=%s", p.name, value);
            if (headerLength + 300 > sizeof(header)) break;
        }
    }
};
