#pragma once
#include <math.h>
#include <stdint.h>

#include "autopilot/Autopilot.h"
#include "config/Config.h"
#include "control/FlightController.h"
#include "copter/Osd.h"

// ============================================================
// OSD самолёта: тот же экран 30 × 16 со шрифтом Betaflight, что у коптера
// (copter/Osd.h — элементы, предупреждения, статистика после полёта), и
// тот же чип AT7456E/MAX7456 (hal/Max7456.h, у Matek H743 — SPI2). Здесь —
// только чем экран наполнить из автопилота самолёта и раскладка под самолёт:
// горизонт со шкалами, газ, скорость по GPS, вариометр, стрелка домой.
//
// Режим — 4 буквы, как у BF: MANU, STAB, ACRO, ALTH, CRUZ, LOIT, RTH, TKOF,
// LNCH, LAND, SOAR, RESQ; при потере связи — !FS!, а в поле предупреждений —
// что делает самолёт: FS RTH (домой) или FS GLIDE (планирует без мотора).
// Поле предупреждений по очереди важности: FS RTH / FS GLIDE, STALL,
// RXLOSS, BATT CRITICAL, FENCE, LOW BATTERY, LINK QUALITY, DISARMED.
//
// Чтения — из задачи OSD (приоритет 1) без замка, как у OLED: значения
// float/bool пишет полётная задача, рваный кадр на экране не страшен.
// ============================================================

class PlaneOsd
{
public:
    PlaneOsd(const FlightController& flight, const Autopilot* pilot) : controller(flight), autopilot(pilot) {}

    // Режим автопилота — 4 буквы для поля flymode.
    static const char* modeText(AutopilotMode m)
    {
        switch (m)
        {
            case MODE_MANUAL:       return "MANU";
            case MODE_STABILIZE:    return "STAB";
            case MODE_AUTO_TAKEOFF: return "TKOF";
            case MODE_ALT_HOLD:     return "ALTH";
            case MODE_ACRO:         return "ACRO";
            case MODE_CRUISE:       return "CRUZ";
            case MODE_LOITER:       return "LOIT";
            case MODE_RTH:          return "RTH";
            case MODE_LAUNCH:       return "LNCH";
            case MODE_AUTO_LAND:    return "LAND";
            case MODE_SOARING:      return "SOAR";
            case MODE_RESCUE:       return "RESQ";
            case MODE_AUTO:         return "AUTO";
            default:                return "?";
        }
    }

    // Раскладка самолёта: умолчания BF + горизонт, газ, скорость, вариометр;
    // без коптерного (радар забора, запас до дома, подстройка крутилкой).
    static copter::OsdLayout layout()
    {
        copter::OsdLayout l;
        const auto show = [&l](copter::OsdElement e, bool on) {
            l.pos[e] = on ? static_cast<uint16_t>(l.pos[e] | copter::OSD_VISIBLE)
                          : static_cast<uint16_t>(l.pos[e] & ~copter::OSD_PROFILE_MASK);
        };
        show(copter::OSD_AH, Config::OSD_HORIZON);
        show(copter::OSD_AH_SBAR, Config::OSD_HORIZON);
        show(copter::OSD_THROTTLE, true);
        show(copter::OSD_GPS_SPEED, true);
        show(copter::OSD_NUMERICAL_VARIO, true);
        show(copter::OSD_FENCE_MAP, false);
        show(copter::OSD_FENCE, false);
        show(copter::OSD_RTH_RESERVE, false);
        show(copter::OSD_ADJUSTMENT_RANGE, false);
        show(copter::OSD_VTX_CHANNEL, false);
        show(copter::OSD_PREFLIGHT, false);   // в нём коптерные проверки; у самолёта — DISARMED и батарея
        l.altAlarmM = Config::OSD_ALT_ALARM_M;
        l.capAlarmMah = Config::OSD_CAP_ALARM_MAH;
        l.ahMaxRoll = 60;   // самолёт кренится глубже коптера
        return l;
    }

    // Что показать сейчас; nowMs — для времени полёта и мигания.
    copter::OsdData data(uint32_t nowMs)
    {
        copter::OsdData d;
        d.armed = controller.isArmed();
        if (d.armed && !wasArmed) armedSinceMs = nowMs;
        if (d.armed) flightMs = flightBeforeMs + (nowMs - armedSinceMs);
        else if (wasArmed) flightBeforeMs = flightMs;
        wasArmed = d.armed;
        d.flightSeconds = flightMs / 1000;
        d.onSeconds = nowMs / 1000;
        d.blink = (nowMs / 250) % 2 == 0;

        const RcReceiver& rx = controller.getReceiver();
        d.linkLost = controller.isReceiverFailsafe();
        d.linkQuality = rx.getLinkQuality();

        const FlightOutputState& out = controller.getOutputState();
        const float span = static_cast<float>(Config::PWM_MAX - Config::PWM_MIN);
        const float thr = (static_cast<float>(out.throttle) - static_cast<float>(Config::PWM_MIN)) / span;
        d.throttle = out.motorReverse ? 0.0f : fminf(1.0f, fmaxf(0.0f, thr));

        fillBattery(d);
        if (autopilot) fillAutopilot(d);
        return d;
    }

    // Собрать экран (и статистику после посадки).
    void compose(copter::OsdScreen& screen, uint32_t nowMs)
    {
        static const copter::OsdLayout planeLayout = layout();
        const copter::OsdData d = data(nowMs);
        stats.update(d, nowMs);
        screen.compose(d, planeLayout, &stats);
    }

    const copter::OsdStats& getStats() const { return stats; }

private:
    void fillBattery(copter::OsdData& d) const
    {
        const BatteryMonitor* batt = controller.getBattery();
        if (!batt || !batt->present())
        {
            d.batteryState = 0;
            return;
        }
        d.volts = batt->volts();
        d.cellVolts = batt->cellVolts();
        d.hasCurrent = batt->hasCurrentSensor();
        d.amps = batt->amps();
        d.mahDrawn = batt->mah();
        d.batteryState = batt->alarm() == BatteryMonitor::Alarm::CRIT   ? 3
                         : batt->alarm() == BatteryMonitor::Alarm::NONE ? 1
                                                                        : 2;
    }

    void fillAutopilot(copter::OsdData& d) const
    {
        d.mode = modeText(autopilot->getMode());
        d.failsafe = autopilot->isFailsafeActive();
        if (autopilot->isFailsafeReturning()) d.craftWarning = "FS RTH";
        else if (autopilot->isFailsafeGliding()) d.craftWarning = "FS GLIDE";

        const NavStatus& nav = autopilot->getNavStatus();
        if (!d.craftWarning && d.armed && nav.stallWarning) d.craftWarning = "STALL";
        if (nav.fenceBreached) d.fence = "FENCE";

        const ImuSensor* imu = autopilot->getImuSensor();
        if (imu && imu->isAvailable())
        {
            d.rollDeg = imu->getImuData().roll;
            d.pitchDeg = imu->getImuData().pitch;
        }
        const BarometerSensor* baro = autopilot->getBarometerSensor();
        if (baro && baro->isAvailable())
        {
            d.altitudeM = autopilot->getAltitude();
            d.climbMs = baro->getBarometerData().verticalSpeed;
        }

        const GpsSensor* gps = autopilot->getGpsSensor();
        d.gpsPresent = gps && gps->isAvailable();
        if (d.gpsPresent)
        {
            const GpsData& g = gps->getGpsData();
            d.satellites = g.numSatellites;
            d.gpsFix = gps->hasFix();
            d.speedKmh = g.groundSpeed * 3.6f;
            d.latitude = g.latitude;
            d.longitude = g.longitude;
            d.gpsSpoof = g.spoofState >= 2;
        }
        // стрелка домой — от курса, которым ведёт навигация (GPS в полёте, компас или гироскоп)
        d.home = nav.homeValid && nav.distanceHomeM >= 0.0f;
        if (d.home)
        {
            d.homeDistanceM = nav.distanceHomeM;
            float rel = fmodf(nav.bearingHomeDeg - nav.courseDeg, 360.0f);
            if (rel > 180.0f) rel -= 360.0f;
            if (rel < -180.0f) rel += 360.0f;
            d.homeRelativeDeg = rel;
        }
    }

    const FlightController& controller;
    const Autopilot* autopilot;
    copter::OsdStats stats;
    bool wasArmed = false;
    uint32_t armedSinceMs = 0;
    uint32_t flightBeforeMs = 0;   // время прошлых взлётов с этого включения
    uint32_t flightMs = 0;
};
