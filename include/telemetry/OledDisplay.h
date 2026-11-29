#pragma once
#include <Arduino.h>
#include <U8g2lib.h>

#include "autopilot/Autopilot.h"
#include "autopilot/AutopilotTypes.h"
#include "autopilot/TakeoffController.h"
#include "control/FlightController.h"
#include "control/FlightOutputState.h"
#include "control/GroundCalibration.h"
#include "hal/IBoard.h"
#include "hal/II2CBus.h"
#include "hal/Rtos.h"
#include "sensors/SensorInterface.h"
#include "sensors/airspeed/AirspeedSensor.h"
#include "telemetry/LoopStats.h"

// ============================================================
// OLED DISPLAY (SSD1306 128x64, I2C 0x3C)
//
// Отладочный экран состояния. Висит на любой шине I2C платы — findBus()
// ищет его сначала на второй шине (PIN_I2C2_*), потом на остальных.
// Лучше отдельная шина: кадр (~25 мс на 400 кГц) идёт кусками по
// десятку байт, каждый — под замком шины (II2CBus::lock()), и на общей
// шине датчик ждёт конец куска (доли мс). Рисуется в своей FreeRTOS-задаче
// раз в REFRESH_MS (ESP32 — ядро 0; STM32 — низкий приоритет, полётная
// задача её вытесняет, см. hal/Rtos.h); данные только читает
// (FlightController/Autopilot/LoopStats), ничего в них не меняет.
//
// U8g2 передаёт байты через собственную функцию поверх II2CBus
// (byteCallback), поэтому экран не знает, что за шиной стоит Wire1
// ESP32. Callback у U8g2 — обычная C-функция без контекста, а
// user_ptr в библиотеке включается только глобальным флагом сборки,
// меняющим её структуры, — поэтому шина хранится в статическом поле
// (экран на борту один).
//
// Контроллер проверен на стенде: SSD1306 (картинка встала ровно,
// без сдвига на 2 столбца, как было бы у SH1106).
//
//   RX ok ARM STAB FL       связь / ARM / режим / закрылки
//   R  +1.2 P  -0.4 ROLL    крен / тангаж, ° / шаг калибровки (CAL1,
//                           CAL2, CALOK, CALER) или этап автовзлёта
//   Alt +0.3 Vz +0.1        высота, м / вертикальная скорость, м/с
//   H123 T1000 Y1500        курс / газ / руль направления, мкс
//   L1500 R1500 E1500       элероны / руль высоты, мкс
//   Loop 500Hz max 1100us   частота и худший такт цикла; с батареей —
//                           B 15.2V 4S 3.80 12A, тревога — инверсией
// ============================================================

class OledDisplay
{
public:

    OledDisplay(FlightController& flightController, Autopilot* ap, const LoopStats& stats)
        : controller(flightController),
          autopilot(ap),
          loopStats(stats)
    {
    }

    // Шина, где ответил экран: вторая, основная, внешняя; nullptr — нигде.
    static II2CBus* findBus(IBoard& board)
    {
        static const uint8_t order[] = { 1, 0, 2 };   // за IMU (3) экрана не бывает
        for (uint8_t index : order)
        {
            II2CBus* bus = board.i2cBus(index);
            if (bus && bus->probe(I2C_ADDRESS)) return bus;
        }
        return nullptr;
    }

    // bus == nullptr (экран не нашёлся ни на одной шине) — экрана просто нет.
    bool begin(II2CBus* displayBus)
    {
        if (!displayBus)
        {
            return false;
        }

        if (!displayBus->probe(I2C_ADDRESS))
        {
            Serial.println("OLED: не отвечает, экран отключён");
            return false;
        }

        busSlot() = displayBus;
        u8g2_Setup_ssd1306_i2c_128x64_noname_f(display.getU8g2(), U8G2_R0,
                                               byteCallback, u8x8_gpio_and_delay_arduino);
        display.setI2CAddress(I2C_ADDRESS << 1);
        display.begin();
        display.setFont(u8g2_font_6x10_tr);

        Rtos::startTask(displayTask, "oled", 4096, this, Rtos::PRIORITY_BACKGROUND);

        Serial.print("OLED: подключён (SSD1306), I2C ");
        Serial.println(displayBus->name());
        return true;
    }


private:

    static constexpr uint8_t I2C_ADDRESS = 0x3C;
    static constexpr uint32_t REFRESH_MS = 200;
    static constexpr uint32_t CALIBRATION_RESULT_MS = 10000;

    FlightController& controller;
    Autopilot* autopilot;
    const LoopStats& loopStats;

    U8G2 display;

    // Шина экрана для byteCallback (C-колбэк U8g2 не знает об объекте).
    // Статическая локальная переменная, а не static inline член: тот
    // требует C++17, а ядро Arduino собирается с gnu++11.
    static II2CBus*& busSlot()
    {
        static II2CBus* bus = nullptr;
        return bus;
    }

    // Передача байтов U8g2 поверх II2CBus. Сигнатура задана U8g2
    // (u8x8_msg_cb), поэтому u8x8 не const.
    // cppcheck-suppress constParameterCallback
    static uint8_t byteCallback(u8x8_t* u8x8, uint8_t msg, uint8_t argInt, void* argPtr)
    {
        II2CBus* bus = busSlot();
        switch (msg)
        {
            case U8X8_MSG_BYTE_SEND:
                bus->write(static_cast<const uint8_t*>(argPtr), argInt);
                break;
            case U8X8_MSG_BYTE_START_TRANSFER:
                bus->lock();   // шина может быть общей с датчиками
                bus->beginTransmission(u8x8_GetI2CAddress(u8x8) >> 1);
                break;
            case U8X8_MSG_BYTE_END_TRANSFER:
                bus->endTransmission();
                bus->unlock();
                break;
            case U8X8_MSG_BYTE_INIT:      // шину уже подняла плата (IBoard::begin())
            case U8X8_MSG_BYTE_SET_DC:
                break;
            default:
                return 0;
        }
        return 1;
    }

    static void displayTask(void* arg)
    {
        OledDisplay* self = static_cast<OledDisplay*>(arg);
        TickType_t lastWake = xTaskGetTickCount();

        for (;;)
        {
            self->draw();
            vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(REFRESH_MS));
        }
    }

    void draw()
    {
        display.clearBuffer();

        drawStatusLine();
        drawLine(21, attitudeText());
        drawLine(32, baroText());

        const FlightOutputState& out = controller.getOutputState();
        char line[32];

        snprintf(line, sizeof(line), "%s T%4u Y%4u", headingText().c_str(), out.throttle, out.rudder);
        drawLine(43, line);

        snprintf(line, sizeof(line), "L%4u R%4u E%4u", out.aileronLeft, out.aileronRight, out.elevator);
        drawLine(54, line);

        const BatteryMonitor* batt = controller.getBattery();
        if (batt && batt->present())
        {
            drawBatteryLine(*batt);
            display.sendBuffer();
            return;
        }

        // uint32_t — до 10 цифр каждое: в худшем случае строка займёт
        // 34 байта с нулём, поэтому буфер на 40 (экран покажет первые 21).
        char stats[40];
        snprintf(stats, sizeof(stats), "Loop %3uHz max%4uus",
                 static_cast<unsigned>(loopStats.hz), static_cast<unsigned>(loopStats.maxUs));
        drawLine(64, stats);

        display.sendBuffer();
    }

    // Связь / ARM / режим / реверс мотора / закрылки. Потеря связи —
    // инверсией строки.
    void drawStatusLine()
    {
        const bool rxLost = controller.isReceiverFailsafe();
        char line[32];

        snprintf(line, sizeof(line), "%s %s %s%s%s",
                 rxLost ? "RX LOST" : "RX ok",
                 controller.isArmed() ? "ARM" : "safe",
                 !autopilot                        ? "MAN"
                 : autopilot->isFailsafeGliding()   ? "GLIDE"
                 : autopilot->isFailsafeReturning() ? "FSRTH"
                                                    : AutopilotNames::modeShort(autopilot->getMode()),
                 controller.getOutputState().motorReverse ? " REV" : "",
                 controller.getFlapsUs() > 0 ? " FL" : "");

        if (rxLost)
        {
            display.drawBox(0, 0, 128, 11);
            display.setDrawColor(0);
        }
        display.drawStr(1, 9, line);
        display.setDrawColor(1);
    }

    // Нижняя строка: напряжение, банки, вольт на банку, ток. WARN/CRIT —
    // словом и инверсией, чтобы видно было издалека.
    void drawBatteryLine(const BatteryMonitor& batt)
    {
        char line[40];
        const BatteryMonitor::Alarm alarm = batt.alarm();
        if (alarm != BatteryMonitor::Alarm::NONE)
        {
            snprintf(line, sizeof(line), "BATT %s %.2fV/c", alarm == BatteryMonitor::Alarm::CRIT ? "CRIT" : "LOW",
                     static_cast<double>(batt.cellVolts()));
            display.drawBox(0, 55, 128, 9);
            display.setDrawColor(0);
            display.drawStr(1, 63, line);
            display.setDrawColor(1);
            return;
        }
        if (batt.cells() == 0)
            snprintf(line, sizeof(line), "B %.1fV", static_cast<double>(batt.volts()));
        else if (batt.hasCurrentSensor())
            snprintf(line, sizeof(line), "B %.1fV %uS %.2f %.0fA", static_cast<double>(batt.volts()),
                     static_cast<unsigned>(batt.cells()), static_cast<double>(batt.cellVolts()),
                     static_cast<double>(batt.amps()));
        else
            snprintf(line, sizeof(line), "B %.1fV %uS %.2fV/c", static_cast<double>(batt.volts()),
                     static_cast<unsigned>(batt.cells()), static_cast<double>(batt.cellVolts()));
        drawLine(64, line);
    }

    void drawLine(uint8_t baselineY, const String& text)
    {
        display.drawStr(0, baselineY, text.c_str());
    }

    String attitudeText() const
    {
        const ImuSensor* imu = autopilot ? autopilot->getImuSensor() : nullptr;
        const char* tag = stageTag();
        char line[40];
        if (!imu || !imu->isAvailable())
        {
            snprintf(line, sizeof(line), *tag ? "IMU --          %s" : "IMU --", tag);
            return line;
        }

        const ImuData& d = imu->getImuData();
        if (*tag) snprintf(line, sizeof(line), "R%+6.1f P%+6.1f %s", d.roll, d.pitch, tag);
        else snprintf(line, sizeof(line), "R%+6.1f P%+6.1f", d.roll, d.pitch);
        return line;
    }

    // Шаг наземной калибровки (итог — ещё CALIBRATION_RESULT_MS) или
    // этап автовзлёта.
    const char* stageTag() const
    {
        const GroundCalibration& cal = controller.getCalibration();
        const bool finished = cal.getStage() == GroundCalibration::Stage::DONE ||
                              cal.getStage() == GroundCalibration::Stage::FAILED;
        if (cal.isActive() || (finished && millis() - cal.getStageSinceMs() < CALIBRATION_RESULT_MS))
        {
            return GroundCalibration::stageShort(cal.getStage());
        }
        if (autopilot && autopilot->getMode() == MODE_AUTO_TAKEOFF && !autopilot->isFailsafeActive())
        {
            return TakeoffController::stageShort(autopilot->getTakeoffStage());
        }
        return "";
    }

    String baroText() const
    {
        const BarometerSensor* baro = autopilot ? autopilot->getBarometerSensor() : nullptr;
        if (!baro || !baro->isAvailable()) return "BARO --";

        char line[40];
        const BarometerData& d = baro->getBarometerData();
        const AirspeedSensor* airspeed = autopilot->getAirspeedSensor();
        if (airspeed && airspeed->isAvailable())
        {
            // С трубкой Пито — воздушная скорость в конце строки (21 символ экрана).
            snprintf(line, sizeof(line), "Alt%+6.1f Vz%+4.1f A%2.0f", d.altitude, d.verticalSpeed,
                     airspeed->getAirspeedData().indicatedMs);
            return line;
        }
        snprintf(line, sizeof(line), "Alt%+6.1f Vz%+5.1f", d.altitude, d.verticalSpeed);
        return line;
    }

    String headingText() const
    {
        const MagnetometerSensor* mag = autopilot ? autopilot->getMagnetometerSensor() : nullptr;
        if (!mag || !mag->isAvailable()) return "H---";

        char text[8];
        snprintf(text, sizeof(text), "H%3.0f", mag->getMagData().headingDegrees);
        return text;
    }
};
