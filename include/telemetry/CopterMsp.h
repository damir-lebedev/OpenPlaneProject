#pragma once
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "copter/Battery.h"
#include "copter/Beeper.h"
#include "copter/CopterCli.h"
#include "copter/CopterController.h"
#include "copter/GpsHome.h"
#include "copter/Params.h"
#include "copter/RcSetup.h"
#include "copter/Vtx.h"
#include "telemetry/Msp.h"

// ============================================================
// MSP коптера — чтобы работал конфигуратор Betaflight. Представляемся как
// BF 4.5 (FC_VARIANT «BTFL», MSP API 1.46, FC_VERSION 4.5.0): по ним
// конфигуратор решает, какие вкладки и поля показывать. В BOARD_INFO,
// BUILD_INFO и имени платы — честно OpenPlane.
//
// Ответы — по раскладкам BF 4.5 (номер команды, поля по порядку, младший
// байт первым), значения — из реестра настроек (copter/Params.h) и
// состояния контроллера. Записи (MSP_SET_*) меняют настройки в памяти,
// MSP_EEPROM_WRITE — сохраняет и применяет (как save в CLI); до него ARM
// запрещён (флаг MSP). Всё, что меняет настройки, — только без ARM.
//
// Чего у нас нет — отвечаем значением BF по умолчанию и при записи
// пропускаем: фильтры (кроме yaw_lowpass_hz — у нас они из модели),
// протокол регуляторов (выбирается сборкой), тип расходов (наша кривая —
// ACTUAL), features (у нас нет такого механизма). MSP_SET_MOTOR (вкладка
// «Моторы» конфигуратора) — до 30 % тяги, пока конфигуратор на связи.
// MSP2_SEND_DSHOT_COMMAND (мастер направления моторов) — в очередь команд
// DShot, как dshotprog (CopterCli::queueDshot).
//
// Подключение конфигуратора (BF App 2025.12, Configurator 10.10 — сверено по
// их исходникам, P64): API_VERSION → FC_VARIANT → FC_VERSION → BUILD_INFO →
// BOARD_INFO → STATUS → UID → MSP2_GET_TEXT (ключ сборки, имя модели, имя
// пилота) → SET_ARMING_DISABLED → SET_RTC; затем FEATURE/BATTERY/BLACKBOX_CONFIG,
// DATAFLASH/SDCARD_SUMMARY и раз в 250 мс ANALOG, BATTERY_STATE, BOXNAMES,
// STATUS_EX. На каждый запрос — ответ, «!» тоже (конфигуратор на «!» идёт
// дальше; на молчание переспрашивает один раз и встаёт). Ящик конфигуратор
// скачать не может (MSP_DATAFLASH_READ, флешка USB) — в сводках флеш и карта
// «не поддерживаются», журналы — через Studio или tools/blackbox.py.
// Проверка на живой плате — tools/msp_probe.py.
//
// Те же команды приходят с пульта — MSP через CRSF (copter/CrsfMsp.h):
// Lua-скрипты Betaflight на EdgeTX (PID, расходы, VTX) и VTX Admin
// ExpressLRS (MSP_SET_VTX_CONFIG + MSP_EEPROM_WRITE).
//
// И с порта очков (telemetry/MspPort.h): цифровые очки и передатчики сами
// опрашивают полётник — ARM и режимы (MSP_STATUS), батарея, GPS, имя,
// канал VTX — и сообщают размер своего экрана (MSP_SET_OSD_CANVAS). Этот
// порт «тихий» (passive): его опрос не считается связью с конфигуратором
// (иначе проверка моторов не остановилась бы, когда конфигуратор закрыли),
// а крутить моторы, слать команды DShot, запрещать ARM и перезагружать с
// него нельзя. MSP_VTX_CONFIG ему отдаёт то, что нужно сейчас (с учётом
// тумблеров и PIT), — по нему настраивается сам передатчик.
//
// DJI V1 / Vista на родной прошивке (без WTFOS) рисуют OSD сами («custom
// OSD», не DisplayPort): где какой элемент — из MSP_OSD_CONFIG (номера
// элементов BF, позиции — наши osd_*_pos), режим — из битов MSP_STATUS. Очки
// читают биты по постоянным местам (0 ARM, 1 ANGLE, 2 HORIZON, 3 HEADFREE,
// 4 FAILSAFE, 5 GPS RESCUE, ни одного — ACRO), а не по списку BOXIDS, —
// поэтому порту очков MSP_STATUS отдаёт их так (djiModeFlags), остальным — по
// списку. ARM (бит 0) у обоих одинаков: очкам DisplayPort это не мешает.
//
// Без Arduino — тесты на ПК (test_copter).
// ============================================================

namespace copter
{
    namespace mspcmd
    {
        enum : uint16_t
        {
            API_VERSION = 1, FC_VARIANT = 2, FC_VERSION = 3, BOARD_INFO = 4, BUILD_INFO = 5,
            NAME = 10, SET_NAME = 11,
            DATAFLASH_SUMMARY = 70, SDCARD_SUMMARY = 79, BLACKBOX_CONFIG = 80, SET_BLACKBOX_CONFIG = 81,
            SENSOR_ALIGNMENT = 126, ACC_TRIM = 240,
            BATTERY_CONFIG = 32, SET_BATTERY_CONFIG = 33, MODE_RANGES = 34, SET_MODE_RANGE = 35,
            ADJUSTMENT_RANGES = 52, SET_ADJUSTMENT_RANGE = 53,
            FEATURE_CONFIG = 36, SET_FEATURE_CONFIG = 37, BOARD_ALIGNMENT_CONFIG = 38,
            SET_BOARD_ALIGNMENT_CONFIG = 43, ACC_CALIBRATION = 205, MIXER_CONFIG = 42, RX_CONFIG = 44, SET_RX_CONFIG = 45,
            ARMING_CONFIG = 61, SET_ARMING_CONFIG = 62, RX_MAP = 64, SET_RX_MAP = 65, REBOOT = 68,
            RAW_GPS = 106, COMP_GPS = 107, DISPLAYPORT = 182, SET_OSD_CANVAS = 188, OSD_CANVAS = 189,
            OSD_CONFIG = 84, SET_OSD_CONFIG = 85,
            VTX_CONFIG = 88, SET_VTX_CONFIG = 89,
            GPS_CONFIG = 132, GPS_RESCUE = 135, GPS_RESCUE_PIDS = 136,
            SET_GPS_CONFIG = 223, SET_GPS_RESCUE = 225, SET_GPS_RESCUE_PIDS = 226,
            FAILSAFE_CONFIG = 75, SET_FAILSAFE_CONFIG = 76, RXFAIL_CONFIG = 77, SET_RXFAIL_CONFIG = 78,
            ADVANCED_CONFIG = 90, SET_ADVANCED_CONFIG = 91, FILTER_CONFIG = 92, SET_FILTER_CONFIG = 93,
            PID_ADVANCED = 94, SET_PID_ADVANCED = 95, SET_ARMING_DISABLED = 99,
            STATUS = 101, RAW_IMU = 102, MOTOR = 104, RC = 105, ATTITUDE = 108, ALTITUDE = 109, ANALOG = 110,
            RC_TUNING = 111, PID = 112, BOXNAMES = 116, BOXIDS = 119, BATTERY_STATE = 130, MOTOR_CONFIG = 131,
            BEEPER_CONFIG = 184, SET_BEEPER_CONFIG = 185, SET_TX_INFO = 186, TX_INFO = 187, SET_RTC = 246,
            STATUS_EX = 150, UID = 160, SET_RAW_RC = 200, SET_PID = 202, SET_RC_TUNING = 204, SELECT_SETTING = 210,
            SET_MOTOR = 214, SET_MOTOR_CONFIG = 222, SET_PASSTHROUGH = 245, EEPROM_WRITE = 250,
            MOTOR_OUTPUT_REORDERING = 0x3001, SET_MOTOR_OUTPUT_REORDERING = 0x3002,   // MSP2: порядок выходов
            SEND_DSHOT_COMMAND = 0x3003,   // MSP2: мастер направления моторов конфигуратора
            GET_TEXT = 0x3006, SET_TEXT = 0x3007,   // MSP2: имя модели и пилота, ключ сборки
            // MSP2 OpenPlane (свой Lua-скрипт EdgeTX, tools/edgetx): настройка по имени, модель пульта.
            OP_PARAM_GET = 0x4F00, OP_PARAM_SET = 0x4F01, OP_TX_MODEL = 0x4F02,
        };
    }

    // Что MSP знает о плате и датчиках — main_copter.cpp.
    struct MspBoard
    {
        const char* boardName = "OpenPlane";   // OPB_BOARD_NAME / env
        const char* target = "OPENPLANE";
        const char* commit = "dev";            // OP_SOURCE_COMMIT
        uint8_t mcuType = 0;                   // как getMcuTypeId() у BF: F405 — 1, H743 — 12
        uint32_t uid[3] = {};
        uint16_t sensors = 0;                  // биты BF: 0 ACC, 1 BARO, 2 MAG, 3 GPS, 5 GYRO
        bool osd = false;                      // AT7456E на плате (board type 2)
        bool gps = false;
        uint8_t rcChannels = 10;
        const char* gyroAlign = nullptr;       // OPB_GYRO_ALIGN из файла платы («CW90_DEG»), nullptr — DEFAULT
    };

    // Поворот чипа строкой BF → номер в MSP_SENSOR_ALIGNMENT (enum sensor_align_e
    // BF): DEFAULT 0, CW0…CW270 — 1…4, с _FLIP — 5…8, остальное — CUSTOM 9.
    inline uint8_t bfAlignCode(const char* name)
    {
        if (!name || !*name || strcmp(name, "DEFAULT") == 0) return 0;
        static const char* const kNames[] = { "CW0_DEG", "CW90_DEG", "CW180_DEG", "CW270_DEG",
                                              "CW0_DEG_FLIP", "CW90_DEG_FLIP", "CW180_DEG_FLIP", "CW270_DEG_FLIP" };
        for (uint8_t i = 0; i < 8; ++i)
        {
            if (strcmp(name, kNames[i]) == 0) return static_cast<uint8_t>(i + 1);
        }
        return 9;
    }

    class CopterMsp
    {
    public:
        static constexpr uint32_t ARMING_HOLD_MS = 3000;   // конфигуратор молчит столько — флаг MSP снят
        // MSP2_GET_TEXT / SET_TEXT: типы текста (как у BF)
        static constexpr uint8_t TEXT_PILOT_NAME = 1, TEXT_CRAFT_NAME = 2, TEXT_BUILD_KEY = 5;

        CopterMsp(CopterController& controller, CopterParams& paramsRef, CopterCli& cliRef)
            : ctl(controller), params(paramsRef), cli(cliRef)
        {
        }

        void setBoard(const MspBoard& b) { board = b; }
        void setRx(const RxInput* input, const uint16_t* rawChannels, uint8_t count)
        {
            rx = input;
            raw = rawChannels;
            rawCount = count;
        }
        void setBattery(const BatteryMonitor* b) { battery = b; }
        void setOutputs(const CopterOutputs& out) { outputs = out; }
        void setImu(float gx, float gy, float gz, float ax, float ay, float az)
        {
            imu[0] = gx;
            imu[1] = gy;
            imu[2] = gz;
            imu[3] = ax;
            imu[4] = ay;
            imu[5] = az;
        }
        void setLoad(uint16_t percent) { loadPercent = percent; }
        void setLinkQuality(int16_t lq) { linkQuality = lq; }
        void setRssi(int16_t percent) { rssiPercent = percent; }
        // Видеопередатчик (MSP_VTX_CONFIG): что он сказал о себе и сколько уровней мощности.
        void setVtx(const VtxState* st, uint8_t levels)
        {
            vtx = st;
            vtxLevels = levels;
        }
        // Передатчик на MSP (HDZero, Walksnail…): он читает MSP_VTX_CONFIG с порта
        // очков; request — что от него нужно сейчас (copter/DisplayPort.h, MspVtxLink).
        void setMspVtx(bool online, const VtxRequest& request)
        {
            mspVtxOnline = online;
            mspVtxRequest = request;
        }
        void setGps(const GpsHome* home) { gpsHome = home; }

        // Экран OSD сейчас (столбцы × строки) — ответ на MSP_OSD_CANVAS.
        void setOsdCanvas(uint8_t cols, uint8_t rows)
        {
            canvasCols = cols;
            canvasRows = rows;
        }
        // Что прислали очки в MSP_SET_OSD_CANVAS; 0 — не присылали.
        uint8_t deviceCanvasCols() const { return deviceCols; }
        uint8_t deviceCanvasRows() const { return deviceRows; }

        // MSP_VTX_CONFIG без запроса — передатчику на MSP, когда настройки поменялись.
        size_t vtxConfigFrame(uint8_t* out, size_t capacity)
        {
            msp::Writer w;
            passive = true;
            vtxConfig(w);
            passive = false;
            return msp::frame(out, capacity, 1, mspcmd::VTX_CONFIG, false, w.buf, w.length);
        }

        // Кадр пришёл — ответ в out (кадр целиком). 0 — отвечать нечем (не влезло).
        // fromDevice — запрос с порта очков (см. шапку): «тихий».
        size_t handle(const msp::Parser& in, uint8_t* out, size_t capacity, uint32_t nowMs, bool fromDevice = false)
        {
            msp::Writer w;
            direct = !fromDevice;   // passthrough — только с порта консоли (USB), не с пульта и очков
            const bool ok = process(in, w, nowMs, fromDevice);
            direct = false;
            return msp::frame(out, capacity, in.version, in.cmd, !ok, w.buf, ok ? w.length : 0);
        }

        // Ответ без обёртки MSP — в w (для CRSF, где своя нарезка). false — ошибка («!»).
        bool process(const msp::Parser& in, msp::Writer& w, uint32_t nowMs, bool fromDevice = false)
        {
            using namespace mspcmd;
            msp::Reader r(in.payload, in.size);
            if (fromDevice)
            {
                // очки спрашивают всё время — это не «конфигуратор на связи»
                const bool refused = in.cmd == SET_MOTOR || in.cmd == SEND_DSHOT_COMMAND || in.cmd == SET_ARMING_DISABLED ||
                                     in.cmd == REBOOT;
                passive = true;
                const bool ok = !refused && command(in.cmd, r, w) && !w.overflow;
                passive = false;
                ++deviceFrames;
                return ok;
            }
            lastFrameMs = nowMs;
            seen = true;
            // Проверка моторов из конфигуратора держится, пока он на связи (он
            // всё время что-то спрашивает): замолчал — моторы встают за 1 с.
            if (motorTestOn) holdMotorTest();
            const bool ok = command(in.cmd, r, w) && !w.overflow;
            ++frames;
            if (!ok) ++errors;
            return ok;
        }

        // Конфигуратор запретил ARM (MSP_SET_ARMING_DISABLED) и ещё на связи,
        // или изменил настройки и не сохранил — ARM нельзя (флаг MSP, как у BF).
        bool blocksArming(uint32_t nowMs) const
        {
            if (unsaved) return true;
            return armingDisabled && seen && nowMs - lastFrameMs < ARMING_HOLD_MS;
        }
        bool hasUnsaved() const { return unsaved; }
        // Имя модели EdgeTX от нашего Lua-скрипта (OP_TX_MODEL); "" — не присылал.
        static constexpr size_t TX_MODEL_LENGTH = 16;
        static constexpr float PARAM_FLOAT_SCALE = 1000.0f;
        const char* txModelName() const { return txModel; }
        void settingsApplied() { unsaved = false; }

        // MSP_ACC_CALIBRATION пришёл — main_copter.cpp запускает калибровку нуля.
        bool takeAccCalibration()
        {
            const bool p = accCalPending;
            accCalPending = false;
            return p;
        }

        // MSP_REBOOT: после отправки ответа — перезагрузка (0 — прошивка, 1 — загрузчик DFU).
        bool takeReboot(uint8_t& mode)
        {
            if (!rebootPending) return false;
            rebootPending = false;
            mode = rebootMode;
            return true;
        }

        // MSP_SET_PASSTHROUGH: после ответа порт USB уходит под 4-way (copter/EscPassthrough.h).
        bool takePassthrough()
        {
            const bool p = passthroughPending;
            passthroughPending = false;
            return p;
        }

        uint32_t frames = 0, errors = 0;
        uint32_t deviceFrames = 0;   // запросов с порта очков

    private:
        bool command(uint16_t cmd, msp::Reader& r, msp::Writer& w)
        {
            using namespace mspcmd;
            const bool armed = ctl.isArmed();
            switch (cmd)
            {
                case API_VERSION:
                    w.u8(0);
                    w.u8(1);
                    w.u8(46);
                    return true;
                case FC_VARIANT: w.text("BTFL"); return true;
                case FC_VERSION:
                    w.u8(4);
                    w.u8(5);
                    w.u8(0);
                    return true;
                case BOARD_INFO: boardInfo(w); return true;
                case BUILD_INFO: buildInfo(w); return true;
                case NAME: w.text(params.text(PARAM_CRAFT_NAME, 0)); return true;
                case GET_TEXT:
                {
                    // тип, затем длина и текст; имени пилота, имён профилей и ключа
                    // сборки у нас нет — пусто (ключ не из 32 знаков — облако BF не спрашивается)
                    const uint8_t type = r.remaining() ? static_cast<uint8_t>(r.u8()) : 0;
                    if (type < TEXT_PILOT_NAME || type > TEXT_BUILD_KEY) return false;
                    w.u8(type);
                    w.lenText(type == TEXT_CRAFT_NAME ? params.text(PARAM_CRAFT_NAME, 0) : "");
                    return true;
                }
                case ACC_TRIM:   // подстройки горизонта углом у нас нет — нуль акселерометра (ACC_CALIBRATION)
                    w.u16(0);
                    w.u16(0);
                    return true;
                case SENSOR_ALIGNMENT:
                {
                    // как в BF 4.5 (API 1.46): гироскоп, акселерометр, компас, найденные гироскопы,
                    // какой в работе, поворот первого и второго
                    const uint8_t a = bfAlignCode(board.gyroAlign);
                    w.u8(a);
                    w.u8(a);
                    w.u8(0);
                    w.u8(1);   // найден первый
                    w.u8(0);   // в работе первый
                    w.u8(a);
                    w.u8(0);
                    return true;
                }
                case DATAFLASH_SUMMARY:   // флаги 0 — «нет»: читать флеш по MSP конфигуратор у нас не может
                    for (int i = 0; i < 13; ++i) w.u8(0);
                    return true;
                case SDCARD_SUMMARY:      // так же: флешки USB (MSC) нет
                    for (int i = 0; i < 11; ++i) w.u8(0);
                    return true;
                case BLACKBOX_CONFIG:
                {
                    const uint8_t rate = static_cast<uint8_t>(params.value(PARAM_BLACKBOX_SAMPLE_RATE));
                    w.u8(1);   // ящик есть
                    w.u8(static_cast<uint8_t>(params.value(PARAM_BLACKBOX_DEVICE)));
                    w.u8(1);
                    w.u8(1u << rate);
                    w.u16(1u << rate);
                    w.u8(rate);
                    w.u32(fieldsDisabledMask());   // выбор полей (140)
                    return true;
                }
                case UID:
                    for (uint32_t u : board.uid) w.u32(u);
                    return true;
                case STATUS:
                case STATUS_EX: status(w, cmd == STATUS_EX); return true;
                case RAW_IMU: rawImu(w); return true;
                case ATTITUDE: attitude(w); return true;
                case ALTITUDE:
                    w.u32(static_cast<uint32_t>(lroundf(ctl.getStatus().altitude * 100.0f)));
                    w.u16(static_cast<uint16_t>(static_cast<int16_t>(lroundf(ctl.getStatus().climbRate * 100.0f))));
                    return true;
                case RAW_GPS: rawGps(w); return true;
                case COMP_GPS: compGps(w); return true;
                case ANALOG: analog(w); return true;
                case BATTERY_STATE: batteryState(w); return true;
                case RC: rc(w); return true;
                case MOTOR: motor(w); return true;
                case BOXNAMES: boxes(w, r.u8(), true); return true;
                case BOXIDS: boxes(w, r.u8(), false); return true;
                case FEATURE_CONFIG: w.u32(features()); return true;
                case MIXER_CONFIG:
                    w.u8(mixerMode());
                    w.u8(params.value(PARAM_PROPS_OUT) > 0.5f ? 1 : 0);
                    return true;
                case PID: pid(w); return true;
                case RC_TUNING: rcTuning(w); return true;
                case PID_ADVANCED: pidAdvanced(w); return true;
                case FILTER_CONFIG: filterConfig(w); return true;
                case ADVANCED_CONFIG: advancedConfig(w); return true;
                case MODE_RANGES: modeRanges(w); return true;
                case ADJUSTMENT_RANGES: adjustmentRanges(w); return true;
                case MOTOR_CONFIG: motorConfig(w); return true;
                case FAILSAFE_CONFIG: failsafeConfig(w); return true;
                case GPS_CONFIG:   // провайдер UBLOX, SBAS AUTO, автонастройка — u-blox M10 настраиваем сами
                    w.u8(1);
                    w.u8(0);
                    w.u8(1);
                    w.u8(0);
                    w.u8(0);   // gps_set_home_point_once — дом на каждом ARM
                    w.u8(1);   // Galileo — у M10 включён
                    return true;
                case GPS_RESCUE: gpsRescue(w); return true;
                case GPS_RESCUE_PIDS: gpsRescuePids(w); return true;
                case BOARD_ALIGNMENT_CONFIG:   // align_board_roll / _pitch / _yaw, int16
                    w.u16(static_cast<uint16_t>(static_cast<int16_t>(params.value(PARAM_ALIGN_BOARD_ROLL))));
                    w.u16(static_cast<uint16_t>(static_cast<int16_t>(params.value(PARAM_ALIGN_BOARD_PITCH))));
                    w.u16(static_cast<uint16_t>(static_cast<int16_t>(params.value(PARAM_ALIGN_BOARD_YAW))));
                    return true;
                case ACC_CALIBRATION:   // нуль акселерометра: рама ровно, ~0.5 с (main_copter.cpp)
                    if (armed) return false;
                    accCalPending = true;
                    return true;
                case ARMING_CONFIG:
                    w.u8(static_cast<uint32_t>(params.value(PARAM_AUTO_DISARM_DELAY)));
                    w.u8(0);
                    w.u8(static_cast<uint32_t>(params.value(PARAM_SMALL_ANGLE)));
                    return true;
                case BATTERY_CONFIG: batteryConfig(w); return true;
                case RX_CONFIG: rxConfig(w); return true;
                case RX_MAP: rxMap(w); return true;
                case RXFAIL_CONFIG: rxfailConfig(w); return true;
                case BEEPER_CONFIG:
                    w.u32(static_cast<uint32_t>(params.value(PARAM_BEEPER_OFF_FLAGS)));
                    w.u8(static_cast<uint8_t>(params.value(PARAM_BEEPER_DSHOT_BEACON_TONE)));
                    w.u32(static_cast<uint32_t>(params.value(PARAM_DSHOT_BEACON_OFF_FLAGS)));
                    return true;
                case VTX_CONFIG: vtxConfig(w); return true;
                case TX_INFO:
                    w.u8(0);   // RSSI не из MSP
                    w.u8(1);   // часы не нужны — Lua не шлёт MSP_SET_RTC
                    return true;
                case SET_RTC:
                case SET_TX_INFO: return true;   // часов и RSSI с пульта у нас нет — молча принять
                case OP_PARAM_GET: return paramReply(readParamName(r), w);
                case OP_TX_MODEL:
                {
                    // имя модели EdgeTX — для строки «пульт — та модель» в «Перед полётом»
                    if (passive) return false;
                    size_t i = 0;
                    while (r.remaining() && i < TX_MODEL_LENGTH)
                    {
                        const char c = static_cast<char>(r.u8());
                        if (!c) break;
                        if (c >= ' ' && c != '"' && c != '\\' && c < 0x7F) txModel[i++] = c;   // в JSON без экранирования
                    }
                    txModel[i] = '\0';
                    w.text(params.text(PARAM_CRAFT_NAME, 0));
                    return true;
                }
                case OSD_CONFIG: osdConfig(w); return true;
                case OSD_CANVAS:
                    w.u8(canvasCols);
                    w.u8(canvasRows);
                    return true;
                case SET_OSD_CANVAS:
                {
                    // очки говорят размер своего экрана — не настройка: в флеш не
                    // пишется, ARM не запрещает (очки шлют это при каждом включении)
                    if (r.remaining() < 2) return false;
                    const uint8_t cols = r.u8(), rows = r.u8();
                    if (cols == 0 || rows == 0) return false;
                    deviceCols = cols;
                    deviceRows = rows;
                    return true;
                }

                case SET_ARMING_DISABLED:
                    armingDisabled = r.u8() != 0;
                    return true;
                case SET_RAW_RC: return true;   // приёмника по MSP нет — как у BF без RX_MSP
                case SET_MOTOR:
                    // вкладка «Моторы»: 1000 — стоп, 2000 — полный (у нас не выше
                    // MOTOR_TEST_MAX); только без ARM и при закрытом CLI
                    if (armed || cli.active()) return false;
                    motorTestOn = false;
                    for (uint8_t i = 0; i < 8; ++i)
                    {
                        const uint16_t v = r.remaining() >= 2 ? r.u16() : 1000;
                        motorTest[i] = v > 1000 ? fminf(1.0f, (v - 1000) / 1000.0f) : 0.0f;
                        motorTestOn = motorTestOn || motorTest[i] > 0.0f;
                    }
                    if (motorTestOn) holdMotorTest();
                    else ctl.stopMotorTest();
                    return true;
                case SEND_DSHOT_COMMAND:
                {
                    // тип (0 — в потоке кадров, 1 — блокирующий: у нас один
                    // путь — очередь), мотор (255 — все), число команд, команды
                    if (cli.active() || r.remaining() < 3) return false;
                    r.u8();
                    const uint8_t motor = r.u8();
                    const uint8_t n = r.u8();
                    uint16_t commands[8];
                    if (n == 0 || n > 8 || r.remaining() < n) return false;
                    for (uint8_t i = 0; i < n; ++i) commands[i] = r.u8();
                    return cli.queueDshot(motor, commands, n) == nullptr;
                }
                case SET_PASSTHROUGH:
                {
                    // ESC passthrough (094): пусто или 0xFF — 4-way, ответ — число
                    // регуляторов; иное (последовательный порт насквозь) — 0, нет.
                    const uint8_t type = r.remaining() ? r.u8() : 0xFF;
                    const bool can = type == 0xFF && direct && !armed && !cli.active() && !passive;
                    w.u8(can ? ctl.getTune().frame.count : 0);
                    passthroughPending = can && ctl.getTune().frame.count > 0;
                    return true;
                }
                case REBOOT:
                    rebootMode = r.remaining() ? r.u8() : 0;
                    if (rebootMode > 1 || armed) return false;
                    w.u8(rebootMode);
                    rebootPending = true;
                    return true;
                default:
                    break;
            }
            // дальше — записи настроек: только без ARM и при закрытом CLI
            if (armed || cli.active()) return false;
            switch (cmd)
            {
                case SET_NAME:
                {
                    char name[17] = {};
                    for (size_t i = 0; i < 16 && r.remaining(); ++i) name[i] = static_cast<char>(r.u8());
                    params.setText(PARAM_CRAFT_NAME, 0, name);
                    break;
                }
                case SET_TEXT:
                {
                    // только имя модели; имени пилота у нас нет — «!»
                    if (r.remaining() < 2 || r.u8() != TEXT_CRAFT_NAME) return false;
                    const uint8_t n = static_cast<uint8_t>(r.u8());
                    char name[17] = {};
                    for (size_t i = 0; i < n && r.remaining(); ++i)
                    {
                        const char c = static_cast<char>(r.u8());
                        if (i < 16) name[i] = c;
                    }
                    params.setText(PARAM_CRAFT_NAME, 0, name);
                    break;
                }
                case SET_BLACKBOX_CONFIG:
                {
                    // устройство, числитель и знаменатель (устарели), P-кадры, частота (1.44)
                    if (r.remaining() < 1) return false;
                    const uint8_t device = static_cast<uint8_t>(r.u8());
                    if (device > 3) return false;
                    set(PARAM_BLACKBOX_DEVICE, device);
                    if (r.remaining() >= 5)
                    {
                        r.u8();
                        r.u8();
                        r.u8();
                        r.u8();
                        set(PARAM_BLACKBOX_SAMPLE_RATE, r.u8());
                    }
                    if (r.remaining() >= 4)
                    {
                        const uint32_t off = r.u32();
                        set(PARAM_BLACKBOX_DISABLE_PIDS, (off & BB_FIELD_PID) ? 1 : 0);
                        set(PARAM_BLACKBOX_DISABLE_DEBUG, (off & BB_FIELD_DEBUG) ? 1 : 0);
                        set(PARAM_BLACKBOX_DISABLE_GPS, (off & BB_FIELD_GPS) ? 1 : 0);
                    }
                    break;
                }
                case SET_PID: setPid(r); break;
                case SET_RC_TUNING:
                    if (r.remaining() < 10) return false;
                    setRcTuning(r);
                    break;
                case SET_PID_ADVANCED: setPidAdvanced(r); break;
                case SET_FILTER_CONFIG: setFilterConfig(r); break;
                case SET_ADVANCED_CONFIG: setAdvancedConfig(r); break;   // делители — сборкой
                case MOTOR_OUTPUT_REORDERING:
                    w.u8(CopterParams::MAX_MOTOR_OUTPUTS);
                    for (uint8_t i = 0; i < CopterParams::MAX_MOTOR_OUTPUTS; ++i) w.u8(params.motorOutput(i));
                    return true;
                case SET_MOTOR_OUTPUT_REORDERING:
                {
                    // число, затем выход каждого мотора — в строку motor_output_reordering
                    const uint8_t n = r.remaining() ? static_cast<uint8_t>(r.u8()) : 0;
                    if (n == 0 || n > CopterParams::MAX_MOTOR_OUTPUTS || r.remaining() < n) return false;
                    char text[CopterParams::NAME_LENGTH + 1] = {};
                    size_t len = 0;
                    for (uint8_t i = 0; i < n; ++i)
                        len += static_cast<size_t>(snprintf(text + len, sizeof(text) - len, i ? ",%u" : "%u", r.u8()));
                    char error[96];
                    if (!params.parse(PARAM_MOTOR_OUTPUT_REORDERING, 0, text, error, sizeof(error))) return false;
                    break;
                }
                case SET_MODE_RANGE:
                    if (!setModeRange(r)) return false;
                    break;
                case SET_ADJUSTMENT_RANGE:
                    if (!setAdjustmentRange(r)) return false;
                    break;
                case SET_MOTOR_CONFIG:
                    r.u16();
                    r.u16();
                    if (r.remaining() >= 2) set(PARAM_MIN_COMMAND, r.u16());
                    if (r.remaining() >= 2)
                    {
                        set(PARAM_MOTOR_POLES, r.u8());
                        set(PARAM_DSHOT_BIDIR, r.u8() ? 1 : 0);
                    }
                    break;
                case SET_FAILSAFE_CONFIG: setFailsafeConfig(r); break;
                case SET_GPS_CONFIG: break;   // GPS настраивается сам — принять и ничего не менять
                case SET_GPS_RESCUE: setGpsRescue(r); break;
                case SET_GPS_RESCUE_PIDS: setGpsRescuePids(r); break;
                case SET_BOARD_ALIGNMENT_CONFIG:
                    if (r.remaining() < 6) return false;
                    set(PARAM_ALIGN_BOARD_ROLL, static_cast<int16_t>(r.u16()));
                    set(PARAM_ALIGN_BOARD_PITCH, static_cast<int16_t>(r.u16()));
                    set(PARAM_ALIGN_BOARD_YAW, static_cast<int16_t>(r.u16()));
                    break;
                case SET_ARMING_CONFIG:
                    set(PARAM_AUTO_DISARM_DELAY, r.u8());
                    r.u8();
                    if (r.remaining()) set(PARAM_SMALL_ANGLE, r.u8());
                    break;
                case SET_BATTERY_CONFIG: setBatteryConfig(r); break;
                case SET_RX_CONFIG: setRxConfig(r); break;
                case SET_RX_MAP:
                    if (!setRxMap(r)) return false;
                    break;
                case SET_RXFAIL_CONFIG:
                {
                    const uint8_t ch = r.u8(), mode = r.u8();
                    const uint16_t us = r.u16();
                    char error[64];
                    const char letter = mode == 0 ? 'a' : mode == 1 ? 'h' : 's';
                    if (!params.rc().setRxfail(ch, letter, us, error, sizeof(error))) return false;
                    break;
                }
                case SET_BEEPER_CONFIG:
                    set(PARAM_BEEPER_OFF_FLAGS, static_cast<float>(r.u32() & BEEPER_ALL_MASK));
                    if (r.remaining() >= 1) set(PARAM_BEEPER_DSHOT_BEACON_TONE, r.u8());
                    if (r.remaining() >= 4) set(PARAM_DSHOT_BEACON_OFF_FLAGS, static_cast<float>(r.u32() & DSHOT_BEACON_ALLOWED));
                    break;
                case SET_VTX_CONFIG:
                    if (!setVtxConfig(r)) return false;
                    break;
                case SET_OSD_CONFIG:
                    if (!setOsdConfig(r)) return false;
                    break;
                case SET_FEATURE_CONFIG: r.u32(); return true;   // features у нас нет — ничего не меняется
                case SELECT_SETTING:
                {
                    const uint8_t v = r.u8();
                    const bool rate = (v & 0x80) != 0;
                    const uint8_t n = static_cast<uint8_t>(v & 0x7F);
                    const bool ok = rate ? params.selectRateProfile(n < CopterParams::PROFILES ? n : 0)
                                         : params.selectPidProfile(n < CopterParams::PROFILES ? n : 0);
                    if (!ok) return false;
                    ctl.applyProfile(params.tune());
                    break;
                }
                case OP_PARAM_SET:
                {
                    const int32_t raw = static_cast<int32_t>(r.u32());
                    const int id = readParamName(r);
                    if (id < 0) return false;
                    const ParamInfo& info = paramInfo(static_cast<ParamId>(id));
                    const float v = static_cast<float>(raw) / (info.type == ParamType::FLOAT ? PARAM_FLOAT_SCALE : 1.0f);
                    if (!params.setValue(static_cast<ParamId>(id), params.activeSlot(static_cast<ParamId>(id)), v)) return false;
                    paramReply(id, w);
                    break;
                }
                case EEPROM_WRITE:
                    cli.saveAndApply();
                    unsaved = false;
                    return true;
                default:
                    return false;   // команды не знаем — «!», как у BF
            }
            unsaved = true;
            return true;
        }

        // ---- ответы ----

        void boardInfo(msp::Writer& w)
        {
            w.text("OPLN");                 // boardIdentifier, 4 буквы
            w.u16(0);                       // hardware revision
            w.u8(board.osd ? 2 : 0);        // FC с MAX7456 — 2
            w.u8(1u | 8u);                  // VCP, загрузчик DFU
            w.lenText(board.target);
            w.lenText(board.boardName);
            w.lenText("OPNP");              // manufacturer
            for (int i = 0; i < 32; ++i) w.u8(0);   // подписи нет
            w.u8(board.mcuType);
            w.u8(2);                        // configurationState: CONFIGURED
            w.u16(static_cast<uint32_t>(ctl.getTune().loopHz));
            uint32_t problems = 0;
            if (ctl.getStatus().armBlockers & ARM_BLOCK_NO_ACC_CAL) problems |= 1u;
            w.u32(problems);
            w.u8(0);
            w.u8(0);
        }

        void buildInfo(msp::Writer& w)
        {
            char date[12] = "Jan  1 2026", time[9] = "00:00:00", rev[8] = "0000000";
#if defined(__DATE__) && defined(__TIME__)
            snprintf(date, sizeof(date), "%.11s", __DATE__);
            snprintf(time, sizeof(time), "%.8s", __TIME__);
#endif
            snprintf(rev, sizeof(rev), "%-7.7s", board.commit);
            w.data(date, 11);
            w.data(time, 8);
            w.data(rev, 7);
        }

        // Режимы на тумблерах: порядок и номера — как в нашей таблице (BOXIDS),
        // флаг i — i-й режим из неё включён.
        uint32_t modeFlags() const
        {
            uint8_t n = 0;
            const BoxInfo* boxesTable = boxTable(n);
            uint32_t flags = 0;
            for (uint8_t i = 0; i < n && i < 32; ++i)
            {
                bool on;
                if (boxesTable[i].id == BOX_ARM) on = ctl.isArmed();
                else if (boxesTable[i].id == BOX_FAILSAFE) on = ctl.getStatus().state == CopterState::FAILSAFE;
                else on = rx && rx->isActive(boxesTable[i].id);
                if (on) flags |= 1u << i;
            }
            return flags;
        }

        // Биты режимов для очков DJI V1 / Vista (постоянные места, как их ждёт
        // прошивка очков; сверено с INAV, io/osd_dji_hd.c). Режим один: потеря
        // связи важнее возврата домой, тот — важнее режима стиков. До ARM
        // контроллер режим не меняет — тогда он с тумблеров (как в RxInput).
        uint32_t djiModeFlags() const
        {
            const CopterStatus& s = ctl.getStatus();
            const bool armed = ctl.isArmed();
            CopterMode mode = s.mode;
            bool headfree = s.headfree;
            if (!armed && rx)
            {
                if (rx->isActive(BOX_POSHOLD) || rx->isActive(BOX_ALTHOLD) || rx->isActive(BOX_ANGLE)) mode = CopterMode::ANGLE;
                else if (rx->isActive(BOX_HORIZON)) mode = CopterMode::HORIZON;
                else mode = CopterMode::ACRO;
                headfree = mode != CopterMode::ACRO && rx->isActive(BOX_HEADFREE);
            }
            uint32_t f = armed ? 1u : 0u;
            if (s.state == CopterState::FAILSAFE) f |= 1u << 4;
            else if (s.rescuePhase != RescuePhase::IDLE) f |= 1u << 5;
            else if (headfree) f |= 1u << 3;
            else if (mode == CopterMode::HORIZON) f |= 1u << 2;
            else if (mode != CopterMode::ACRO) f |= 1u << 1;   // ALT/POS HOLD у очков нет — ANGLE
            return f;
        }

        // ---- MSP_OSD_CONFIG: раскладка OSD для конфигуратора BF и очков DJI V1 ----
        static constexpr uint8_t BF_OSD_ITEMS = 80;       // OSD_ITEM_COUNT_API_1_46: столько шлёт BF 4.5+
        static constexpr uint8_t DJI_OSD_ITEMS = 57;      // очкам DJI — как INAV (их таблица элементов)
        static constexpr uint8_t BF_OSD_STATS = 31;       // OSD_STAT_COUNT BF
        static constexpr uint8_t BF_OSD_WARNINGS = 20;    // OSD_WARNING_COUNT BF

        // Номер элемента BF (osd_items_e) → наш OsdElement; -1 — у нас такого нет.
        static int bfOsdElement(uint8_t bf)
        {
            switch (bf)
            {
                case 0: return OSD_RSSI_VALUE;
                case 1: return OSD_MAIN_BATT_VOLTAGE;
                case 2: return OSD_CROSSHAIRS;
                case 3: return OSD_AH;
                case 4: return OSD_AH_SBAR;
                case 5: return OSD_TIM_1;
                case 6: return OSD_FLYTIME;
                case 7: return OSD_FLYMODE;
                case 8: return OSD_CRAFT_NAME;
                case 9: return OSD_THROTTLE;
                case 10: return OSD_VTX_CHANNEL;
                case 11: return OSD_CURRENT_DRAW;
                case 12: return OSD_MAH_DRAWN;
                case 13: return OSD_GPS_SPEED;
                case 14: return OSD_GPS_SATS;
                case 15: return OSD_ALTITUDE;
                case 19: return OSD_POWER;
                case 21: return OSD_WARNINGS;
                case 22: return OSD_AVG_CELL_VOLTAGE;
                case 23: return OSD_GPS_LON;
                case 24: return OSD_GPS_LAT;
                case 30: return OSD_HOME_DIR;
                case 31: return OSD_HOME_DIST;
                case 33: return OSD_NUMERICAL_VARIO;
                case 35: return OSD_ESC_TMP;
                case 36: return OSD_ESC_RPM;
                case 39: return OSD_ADJUSTMENT_RANGE;
                case 46: return OSD_LINK_QUALITY;
                default: return -1;
            }
        }

        // Номер строки статистики BF (osd_stats_e) → наш OsdStat.
        static int bfOsdStat(uint8_t bf)
        {
            switch (bf)
            {
                case 2: return OSD_STAT_TIM_2;
                case 3: return OSD_STAT_MAX_SPD;
                case 4: return OSD_STAT_MAX_DIST;
                case 5: return OSD_STAT_MIN_BATT;
                case 6: return OSD_STAT_END_BATT;
                case 9: return OSD_STAT_MAX_CURR;
                case 10: return OSD_STAT_USED_MAH;
                case 11: return OSD_STAT_MAX_ALT;
                case 17: return OSD_STAT_MIN_LINK_QUALITY;
                default: return -1;
            }
        }

        // Бит предупреждения BF (osdWarningsFlags_e) → наш OsdWarn.
        static int bfOsdWarn(uint8_t bf)
        {
            switch (bf)
            {
                case 0: return OSD_WARN_ARMING_DISABLE;
                case 1: return OSD_WARN_BATT_NOT_FULL;
                case 2: return OSD_WARN_BATT_WARNING;
                case 3: return OSD_WARN_BATT_CRITICAL;
                case 9: return OSD_WARN_FAIL_SAFE;
                case 10: return OSD_WARN_LAUNCH_CONTROL;
                case 13: return OSD_WARN_RSSI;
                case 14: return OSD_WARN_LINK_QUALITY;
                default: return -1;
            }
        }

        bool paramOn(ParamId id) const { return params.value(id) > 0.5f; }

        uint32_t bfOsdWarnings() const
        {
            uint32_t m = 0;
            for (uint8_t i = 0; i < BF_OSD_WARNINGS; ++i)
            {
                const int k = bfOsdWarn(i);
                if (k >= 0 && paramOn(static_cast<ParamId>(PARAM_OSD_WARN_ARMING_DISABLE + k))) m |= 1u << i;
            }
            return m;
        }

        // Позиция элемента для очков DJI: экран 30 × 16 (SD), биты «показан» во
        // всех трёх профилях (как INAV: 0x3000 | 0x0800).
        static uint16_t djiOsdPos(uint16_t pos)
        {
            if (!(pos & OSD_VISIBLE)) return 0;
            uint8_t x = static_cast<uint8_t>((pos & 0x1F) | ((pos >> 5) & 0x20));
            uint8_t y = static_cast<uint8_t>((pos >> 5) & 0x1F);
            if (x > 29) x = 29;
            if (y > 15) y = 15;
            return static_cast<uint16_t>(x | (y << 5) | 0x3800);
        }

        void osdConfig(msp::Writer& w)
        {
            // флаги: 0 OSD есть, 4 MAX7456, 5 устройство на связи, 6 экран по MSP
            uint8_t device = static_cast<uint8_t>(params.value(PARAM_OSD_DISPLAYPORT_DEVICE));
            if (device == 1) device = board.osd ? 2 : 3;   // AUTO: чип на плате, иначе очки
            uint8_t flags = 1;
            if (device == 2) flags |= (1u << 4) | (board.osd ? (1u << 5) : 0);
            if (device == 3) flags |= (1u << 6) | (deviceCols ? (1u << 5) : 0);
            w.u8(flags);
            w.u8(static_cast<uint8_t>(params.value(PARAM_VCD_VIDEO_SYSTEM)));   // AUTO/PAL/NTSC/HD — как BF
            w.u8(1);                                                            // единицы: метрические
            w.u8(static_cast<uint8_t>(params.value(PARAM_OSD_RSSI_ALARM)));
            w.u16(static_cast<uint16_t>(params.value(PARAM_OSD_CAP_ALARM)));
            w.u8(0);                                                            // бывший таймер полёта
            const uint8_t items = passive ? DJI_OSD_ITEMS : BF_OSD_ITEMS;
            w.u8(items);
            w.u16(static_cast<uint16_t>(params.value(PARAM_OSD_ALT_ALARM)));
            for (uint8_t i = 0; i < items; ++i)
            {
                const int e = bfOsdElement(i);
                const uint16_t pos = e < 0 ? 0 : static_cast<uint16_t>(params.value(static_cast<ParamId>(PARAM_OSD_LINK_QUALITY_POS + e)));
                w.u16(passive ? djiOsdPos(pos) : pos);
            }
            w.u8(BF_OSD_STATS);
            for (uint8_t i = 0; i < BF_OSD_STATS; ++i)
            {
                const int k = bfOsdStat(i);
                w.u8(k >= 0 && paramOn(static_cast<ParamId>(PARAM_OSD_STAT_TIM_2 + k)) ? 1 : 0);
            }
            w.u8(2);           // таймеры BF: 1 — с включения, 2 — налёт с ARM; секунды, сигнал на 10 мин
            w.u16(0x0A00);
            w.u16(0x0A01);
            const uint32_t warn = bfOsdWarnings();
            w.u16(static_cast<uint16_t>(warn & 0xFFFF));
            w.u8(BF_OSD_WARNINGS);
            w.u32(warn);
            w.u8(1);           // профилей OSD — один, выбран первый
            w.u8(1);
            w.u8(0);           // наложения стиков нет
            w.u8(24);          // рамка камеры (умолчания BF)
            w.u8(11);
            w.u16(static_cast<uint16_t>(params.value(PARAM_OSD_LINK_QUALITY_ALARM)));
            if (!passive) w.u16(static_cast<uint16_t>(static_cast<int16_t>(-60)));   // rssi_dbm_alarm (у нас нет)
        }

        // MSP_SET_OSD_CONFIG (вкладка OSD конфигуратора): адрес 0xFF — общие
        // настройки, 0xFE — таймер (у нас свои, принимаем молча), иначе —
        // позиция элемента (экран 1) или строка статистики (экран 0).
        // Элементов и строк, которых у нас нет, — молча принимаем.
        bool setOsdConfig(msp::Reader& r)
        {
            if (r.remaining() < 1) return false;
            const uint8_t addr = r.u8();
            if (addr == 0xFF)
            {
                if (r.remaining() < 9) return false;
                const uint8_t video = r.u8();
                if (video > 3) return false;
                set(PARAM_VCD_VIDEO_SYSTEM, video);
                r.u8();   // единицы — у нас всегда метрические
                set(PARAM_OSD_RSSI_ALARM, r.u8());
                set(PARAM_OSD_CAP_ALARM, r.u16());
                r.u16();
                set(PARAM_OSD_ALT_ALARM, r.u16());
                uint32_t warn = bfOsdWarnings();
                bool warnSent = false;
                if (r.remaining() >= 2) { warn = r.u16(); warnSent = true; }
                if (r.remaining() >= 4) { warn = r.u32(); warnSent = true; }
                if (warnSent)
                {
                    for (uint8_t i = 0; i < BF_OSD_WARNINGS; ++i)
                    {
                        const int k = bfOsdWarn(i);
                        if (k >= 0) set(static_cast<ParamId>(PARAM_OSD_WARN_ARMING_DISABLE + k), (warn >> i) & 1u);
                    }
                }
                if (r.remaining() >= 1) r.u8();   // профиль OSD
                if (r.remaining() >= 1) r.u8();   // наложение стиков
                if (r.remaining() >= 2) { r.u8(); r.u8(); }   // рамка камеры
                if (r.remaining() >= 2) set(PARAM_OSD_LINK_QUALITY_ALARM, r.u16());
                return true;
            }
            if (addr == 0xFE)
            {
                if (r.remaining() < 3) return false;
                return r.u8() < 2;
            }
            if (r.remaining() < 2) return false;
            const uint16_t value = r.u16();
            const uint8_t screen = r.remaining() ? r.u8() : 1;
            if (screen == 0)
            {
                if (addr >= BF_OSD_STATS) return false;
                const int k = bfOsdStat(addr);
                if (k >= 0) set(static_cast<ParamId>(PARAM_OSD_STAT_TIM_2 + k), value ? 1 : 0);
                return true;
            }
            if (addr >= BF_OSD_ITEMS) return false;
            const int e = bfOsdElement(addr);
            if (e >= 0) set(static_cast<ParamId>(PARAM_OSD_LINK_QUALITY_POS + e), value & OSD_POS_MAX);
            return true;
        }

        void status(msp::Writer& w, bool ex)
        {
            const CopterTune& t = ctl.getTune();
            w.u16(static_cast<uint32_t>(lroundf(1.0e6f / (t.loopHz > 0 ? t.loopHz : 1000.0f))));
            w.u16(0);
            w.u16(board.sensors);
            w.u32(passive ? djiModeFlags() : modeFlags());
            w.u8(params.pidProfile());
            w.u16(loadPercent > 100 ? 100 : loadPercent);
            if (ex)
            {
                w.u8(CopterParams::PROFILES);
                w.u8(params.rateProfile());
            }
            else
            {
                w.u16(0);
            }
            w.u8(0);                         // флагов режимов сверх 32 нет
            w.u8(ARM_BLOCK_BF_COUNT);
            w.u32(ctl.getStatus().armBlockers & ARM_BLOCK_BF_MASK);
            w.u8((ctl.getStatus().armBlockers & ARM_BLOCK_REBOOT) ? 1 : 0);
            w.u16(0);                        // температура процессора
        }

        void rawImu(msp::Writer& w)
        {
            for (int a = 0; a < 3; ++a) w.u16(static_cast<uint16_t>(static_cast<int16_t>(lroundf(imu[3 + a] * 2048.0f))));
            for (int a = 0; a < 3; ++a) w.u16(static_cast<uint16_t>(static_cast<int16_t>(lroundf(imu[a]))));
            for (int a = 0; a < 3; ++a) w.u16(0);
        }

        void attitude(msp::Writer& w)
        {
            const CopterStatus& s = ctl.getStatus();
            w.u16(static_cast<uint16_t>(static_cast<int16_t>(lroundf(s.roll * 10.0f))));
            w.u16(static_cast<uint16_t>(static_cast<int16_t>(lroundf(s.pitch * 10.0f))));
            float yaw = fmodf(s.yaw, 360.0f);
            if (yaw < 0) yaw += 360.0f;
            w.u16(static_cast<uint16_t>(lroundf(yaw)));
        }

        // MSP_RAW_GPS (BF): фикс, спутники, широта и долгота (1e-7°), высота (м),
        // скорость (см/с), курс (0.1°), точность (HDOP × 100 — у нас из оценки в метрах).
        void rawGps(msp::Writer& w)
        {
            GpsFix f;
            if (gpsHome) f = gpsHome->fix();
            w.u8(f.valid ? 1 : 0);
            w.u8(f.satellites);
            w.u32(static_cast<uint32_t>(static_cast<int32_t>(llround(f.latitude * 1.0e7))));
            w.u32(static_cast<uint32_t>(static_cast<int32_t>(llround(f.longitude * 1.0e7))));
            w.u16(static_cast<uint16_t>(fmaxf(0.0f, fminf(65535.0f, f.altitudeM))));
            w.u16(static_cast<uint16_t>(fmaxf(0.0f, fminf(65535.0f, f.speedMs * 100.0f))));
            w.u16(static_cast<uint16_t>(lroundf(fmodf(f.courseDeg + 360.0f, 360.0f) * 10.0f)));
            w.u16(static_cast<uint16_t>(fmaxf(0.0f, fminf(9999.0f, f.accuracyM * 20.0f))));
        }

        // MSP_COMP_GPS: до дома (м), направление на дом (°), «данные свежие».
        void compGps(msp::Writer& w)
        {
            const bool home = gpsHome && gpsHome->hasHome();
            w.u16(home ? static_cast<uint16_t>(fmaxf(0.0f, fminf(65535.0f, gpsHome->distanceM()))) : 0);
            w.u16(home ? static_cast<uint16_t>(lroundf(fmodf(gpsHome->bearingHomeDeg() + 360.0f, 360.0f))) : 0);
            w.u8(gpsHome && gpsHome->fix().valid ? 1 : 0);
        }

        void analog(msp::Writer& w)
        {
            const float v = battery ? battery->volts() : 0.0f;
            w.u8(static_cast<uint32_t>(fminf(255.0f, lroundf(v * 10.0f))));
            w.u16(battery ? static_cast<uint32_t>(fminf(65535.0f, battery->mahDrawn())) : 0);
            // RSSI 0…1023: свой (copter/Rssi.h), без него — LQ
            const int16_t r = rssiPercent >= 0 ? rssiPercent : linkQuality;
            w.u16(r >= 0 ? static_cast<uint32_t>(r * 1023 / 100) : 0);
            w.u16(battery ? static_cast<uint16_t>(static_cast<int16_t>(lroundf(battery->amps() * 100.0f))) : 0);
            w.u16(static_cast<uint32_t>(lroundf(v * 100.0f)));
        }

        void batteryState(msp::Writer& w)
        {
            const float v = battery ? battery->volts() : 0.0f;
            w.u8(battery ? battery->cells() : 0);
            w.u16(battery ? static_cast<uint32_t>(battery->config().capacityMah) : 0);
            w.u8(static_cast<uint32_t>(fminf(255.0f, lroundf(v * 10.0f))));
            w.u16(battery ? static_cast<uint32_t>(fminf(65535.0f, battery->mahDrawn())) : 0);
            w.u16(battery ? static_cast<uint32_t>(lroundf(battery->amps() * 100.0f)) : 0);
            // BF: OK 0, WARNING 1, CRITICAL 2, NOT PRESENT 3
            uint8_t st = 3;
            if (battery)
            {
                switch (battery->state())
                {
                    case BatteryState::OK: st = 0; break;
                    case BatteryState::WARNING: st = 1; break;
                    case BatteryState::CRITICAL: st = 2; break;
                    default: st = 3; break;
                }
            }
            w.u8(st);
            w.u16(static_cast<uint32_t>(lroundf(v * 100.0f)));
        }

        // Каналы в порядке функций BF (крен, тангаж, рысканье, газ, AUX…) — после map.
        void rc(msp::Writer& w)
        {
            const uint8_t n = board.rcChannels;
            for (uint8_t f = 0; f < n; ++f)
            {
                uint8_t ch = f;
                if (rx) ch = f < RcConfig::STICKS ? rx->config().channelFor(f) : rx->config().auxChannel(f - RcConfig::STICKS);
                w.u16(raw && ch < rawCount ? raw[ch] : 0);
            }
        }

        void holdMotorTest()
        {
            if (ctl.isArmed())
            {
                motorTestOn = false;
                return;
            }
            for (uint8_t i = 0; i < 8; ++i) ctl.setMotorTest(i, motorTest[i], 1.0f);
        }

        void motor(msp::Writer& w)
        {
            for (uint8_t i = 0; i < 8; ++i)
            {
                if (i >= ctl.getTune().frame.count) w.u16(0);
                else w.u16(static_cast<uint32_t>(lroundf(1000.0f + (outputs.spinning ? outputs.motor[i] : 0.0f) * 1000.0f)));
            }
        }

        void boxes(msp::Writer& w, uint8_t page, bool names)
        {
            uint8_t n = 0;
            const BoxInfo* t = boxTable(n);
            for (uint8_t i = static_cast<uint8_t>(page * 32); i < n && i < (page + 1) * 32; ++i)
            {
                if (names)
                {
                    w.text(t[i].name);
                    w.u8(';');
                }
                else
                {
                    w.u8(t[i].id);
                }
            }
        }

        // Биты features BF: 3 RX_SERIAL, 7 GPS, 10 TELEMETRY, 18 OSD, 22 AIRMODE.
        uint32_t features() const
        {
            uint32_t f = 1u << 3;
            if (board.gps) f |= 1u << 7;
            if (params.value(PARAM_CRSF_TELEMETRY) > 0.5f) f |= 1u << 10;
            if (board.osd) f |= 1u << 18;
            f |= 1u << 22;   // airmode у нас всегда (и с тумблера)
            return f;
        }

        // mixerMode BF: QUADX 3, QUADP 2, HEX6 7, HEX6X 10, Y6 6, OCTOX8 11, OCTOFLATP 12, OCTOFLATX 13.
        uint8_t mixerMode() const
        {
            switch (ctl.getTune().frame.type)
            {
                case FrameType::QUAD_PLUS: return 2;
                case FrameType::HEX_PLUS: return 7;
                case FrameType::HEX_X: return 10;
                case FrameType::Y6: return 6;
                case FrameType::X8: return 11;
                case FrameType::OCTO_PLUS: return 12;
                case FrameType::OCTO_X: return 13;
                default: return 3;
            }
        }

        static uint32_t clampU8(float v) { return static_cast<uint32_t>(v < 0 ? 0 : v > 255 ? 255 : lroundf(v)); }

        void pid(msp::Writer& w)
        {
            static const ParamId P[3] = { PARAM_P_ROLL, PARAM_P_PITCH, PARAM_P_YAW };
            for (uint8_t a = 0; a < 3; ++a)
            {
                for (uint8_t k = 0; k < 3; ++k) w.u8(clampU8(params.value(static_cast<ParamId>(P[a] + k))));
            }
            // LEVEL и MAG — у нас нет: дефолты BF
            w.u8(50);
            w.u8(50);
            w.u8(75);
            w.u8(40);
            w.u8(0);
            w.u8(0);
        }

        void setPid(msp::Reader& r)
        {
            static const ParamId P[3] = { PARAM_P_ROLL, PARAM_P_PITCH, PARAM_P_YAW };
            for (uint8_t a = 0; a < 3; ++a)
            {
                for (uint8_t k = 0; k < 3; ++k) set(static_cast<ParamId>(P[a] + k), r.u8());
            }
        }

        void rcTuning(msp::Writer& w)
        {
            w.u8(clampU8(params.value(PARAM_ROLL_RC_RATE)));
            w.u8(clampU8(params.value(PARAM_ROLL_EXPO)));
            w.u8(clampU8(params.value(PARAM_ROLL_SRATE)));
            w.u8(clampU8(params.value(PARAM_PITCH_SRATE)));
            w.u8(clampU8(params.value(PARAM_YAW_SRATE)));
            w.u8(0);
            w.u8(clampU8(params.value(PARAM_THR_MID)));
            w.u8(clampU8(params.value(PARAM_THR_EXPO)));
            w.u16(0);
            w.u8(clampU8(params.value(PARAM_YAW_EXPO)));
            w.u8(clampU8(params.value(PARAM_YAW_RC_RATE)));
            w.u8(clampU8(params.value(PARAM_PITCH_RC_RATE)));
            w.u8(clampU8(params.value(PARAM_PITCH_EXPO)));
            w.u8(clampU8(params.value(PARAM_THROTTLE_LIMIT_TYPE)));
            w.u8(clampU8(params.value(PARAM_THROTTLE_LIMIT_PERCENT)));
            for (int a = 0; a < 3; ++a) w.u16(static_cast<uint16_t>(params.value(static_cast<ParamId>(PARAM_ROLL_RATE_LIMIT + a))));
            w.u8(clampU8(params.value(PARAM_RATES_TYPE)));
        }

        void setRcTuning(msp::Reader& r)
        {
            set(PARAM_ROLL_RC_RATE, r.u8());
            set(PARAM_ROLL_EXPO, r.u8());
            set(PARAM_ROLL_SRATE, r.u8());
            set(PARAM_PITCH_SRATE, r.u8());
            set(PARAM_YAW_SRATE, r.u8());
            r.u8();
            set(PARAM_THR_MID, r.u8());
            set(PARAM_THR_EXPO, r.u8());
            r.u16();
            if (r.remaining() >= 4)
            {
                set(PARAM_YAW_EXPO, r.u8());
                set(PARAM_YAW_RC_RATE, r.u8());
                set(PARAM_PITCH_RC_RATE, r.u8());
                set(PARAM_PITCH_EXPO, r.u8());
            }
            if (r.remaining() >= 2)
            {
                set(PARAM_THROTTLE_LIMIT_TYPE, r.u8());
                set(PARAM_THROTTLE_LIMIT_PERCENT, r.u8());
            }
            if (r.remaining() >= 6)
            {
                for (int a = 0; a < 3; ++a) set(static_cast<ParamId>(PARAM_ROLL_RATE_LIMIT + a), r.u16());
            }
            if (r.remaining() >= 1) set(PARAM_RATES_TYPE, r.u8());
        }

        void pidAdvanced(msp::Writer& w)
        {
            w.u16(0);
            w.u16(0);
            w.u16(0);
            w.u8(0);
            w.u8(0);
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_TRANSITION)));
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.u16(0);   // rateAccelLimit
            w.u16(0);
            w.u8(60);   // angle_limit (у нас — из стиля полёта)
            w.u8(0);
            w.u16(0);
            w.u16(static_cast<uint32_t>(params.value(PARAM_ANTI_GRAVITY_GAIN)));
            w.u16(0);
            w.u8(clampU8(params.value(PARAM_ITERM_ROTATION)));
            w.u8(0);
            w.u8(clampU8(params.value(PARAM_ITERM_RELAX)));
            w.u8(clampU8(params.value(PARAM_ITERM_RELAX_TYPE)));
            w.u8(clampU8(params.value(PARAM_ABS_CONTROL_GAIN)));
            w.u8(clampU8(params.value(PARAM_THROTTLE_BOOST)));
            w.u8(0);    // acro trainer
            w.u16(static_cast<uint32_t>(params.value(PARAM_F_ROLL)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_F_PITCH)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_F_YAW)));
            w.u8(0);
            w.u8(clampU8(params.value(PARAM_D_MIN_ROLL)));
            w.u8(clampU8(params.value(PARAM_D_MIN_PITCH)));
            w.u8(clampU8(params.value(PARAM_D_MIN_YAW)));
            w.u8(clampU8(params.value(PARAM_D_MAX_GAIN)));
            w.u8(clampU8(params.value(PARAM_D_MAX_ADVANCE)));
            w.u8(clampU8(params.value(PARAM_USE_INTEGRATED_YAW)));
            w.u8(clampU8(params.value(PARAM_INTEGRATED_YAW_RELAX)));
            w.u8(clampU8(params.value(PARAM_ITERM_RELAX_CUTOFF)));
            w.u8(clampU8(params.value(PARAM_MOTOR_OUTPUT_LIMIT)));
            w.u8(0);    // auto_profile_cell_count
            w.u8(clampU8(params.value(PARAM_DYN_IDLE_MIN_RPM)));
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_AVERAGING)));
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_SMOOTH_FACTOR)));
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_BOOST)));
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_MAX_RATE_LIMIT)));
            w.u8(clampU8(params.value(PARAM_FEEDFORWARD_JITTER_FACTOR)));
            w.u8(clampU8(params.value(PARAM_VBAT_SAG_COMPENSATION)));
            w.u8(clampU8(params.value(PARAM_THRUST_LINEAR)));
            // tpa_mode: PD 0, D 1 (наш MODEL — как PD)
            const uint8_t tpaMode = static_cast<uint8_t>(params.value(PARAM_TPA_MODE));
            w.u8(tpaMode > 1 ? 0 : tpaMode);
            w.u8(clampU8(params.value(PARAM_TPA_RATE)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_TPA_BREAKPOINT)));
        }

        void setPidAdvanced(msp::Reader& r)
        {
            r.u16();
            r.u16();
            r.u16();
            r.u8();
            r.u8();
            set(PARAM_FEEDFORWARD_TRANSITION, r.u8());
            r.u8();
            r.u8();
            r.u8();
            r.u8();
            r.u16();
            r.u16();
            if (r.remaining() >= 2)
            {
                r.u8();   // angle_limit
                r.u8();
            }
            if (r.remaining() >= 4)
            {
                r.u16();
                set(PARAM_ANTI_GRAVITY_GAIN, r.u16());
            }
            if (r.remaining() >= 2) r.u16();
            if (r.remaining() >= 14)
            {
                set(PARAM_ITERM_ROTATION, r.u8());
                r.u8();
                set(PARAM_ITERM_RELAX, r.u8());
                set(PARAM_ITERM_RELAX_TYPE, r.u8());
                set(PARAM_ABS_CONTROL_GAIN, r.u8());
                set(PARAM_THROTTLE_BOOST, r.u8());
                r.u8();
                set(PARAM_F_ROLL, r.u16());
                set(PARAM_F_PITCH, r.u16());
                set(PARAM_F_YAW, r.u16());
                r.u8();
            }
            if (r.remaining() >= 7)
            {
                set(PARAM_D_MIN_ROLL, r.u8());
                set(PARAM_D_MIN_PITCH, r.u8());
                set(PARAM_D_MIN_YAW, r.u8());
                set(PARAM_D_MAX_GAIN, r.u8());
                set(PARAM_D_MAX_ADVANCE, r.u8());
                set(PARAM_USE_INTEGRATED_YAW, r.u8());
                set(PARAM_INTEGRATED_YAW_RELAX, r.u8());
            }
            if (r.remaining() >= 1) set(PARAM_ITERM_RELAX_CUTOFF, r.u8());
            if (r.remaining() >= 3)
            {
                set(PARAM_MOTOR_OUTPUT_LIMIT, r.u8());
                r.u8();    // auto_profile_cell_count
                set(PARAM_DYN_IDLE_MIN_RPM, r.u8());
            }
            if (r.remaining() >= 7)
            {
                set(PARAM_FEEDFORWARD_AVERAGING, r.u8());
                set(PARAM_FEEDFORWARD_SMOOTH_FACTOR, r.u8());
                set(PARAM_FEEDFORWARD_BOOST, r.u8());
                set(PARAM_FEEDFORWARD_MAX_RATE_LIMIT, r.u8());
                set(PARAM_FEEDFORWARD_JITTER_FACTOR, r.u8());
                set(PARAM_VBAT_SAG_COMPENSATION, r.u8());
                set(PARAM_THRUST_LINEAR, r.u8());
            }
            if (r.remaining() >= 4)
            {
                const uint8_t mode = r.u8();
                // наш MODEL конфигуратор не покажет: PD от него — не трогать
                if (static_cast<uint8_t>(params.value(PARAM_TPA_MODE)) <= 1 || mode != 0) set(PARAM_TPA_MODE, mode);
                set(PARAM_TPA_RATE, r.u8());
                set(PARAM_TPA_BREAKPOINT, r.u16());
            }
        }

        uint32_t pv(ParamId id) const { return static_cast<uint32_t>(lroundf(params.value(id))); }

        // Поля MSP_FILTER_CONFIG — порядок как в BF 4.5.
        void filterConfig(msp::Writer& w)
        {
            const uint32_t gyro = pv(PARAM_GYRO_LPF1_STATIC_HZ);
            w.u8(gyro > 255 ? 255 : gyro);
            w.u16(pv(PARAM_DTERM_LPF1_STATIC_HZ));
            w.u16(pv(PARAM_YAW_LOWPASS_HZ));
            w.u16(pv(PARAM_GYRO_NOTCH1_HZ));
            w.u16(pv(PARAM_GYRO_NOTCH1_CUTOFF));
            w.u16(pv(PARAM_DTERM_NOTCH_HZ));
            w.u16(pv(PARAM_DTERM_NOTCH_CUTOFF));
            w.u16(pv(PARAM_GYRO_NOTCH2_HZ));
            w.u16(pv(PARAM_GYRO_NOTCH2_CUTOFF));
            w.u8(pv(PARAM_DTERM_LPF1_TYPE));
            w.u8(pv(PARAM_GYRO_HARDWARE_LPF));
            w.u8(0);
            w.u16(gyro);
            w.u16(pv(PARAM_GYRO_LPF2_STATIC_HZ));
            w.u8(pv(PARAM_GYRO_LPF1_TYPE));
            w.u8(pv(PARAM_GYRO_LPF2_TYPE));
            w.u16(pv(PARAM_DTERM_LPF2_STATIC_HZ));
            w.u8(pv(PARAM_DTERM_LPF2_TYPE));
            w.u16(pv(PARAM_GYRO_LPF1_DYN_MIN_HZ));
            w.u16(pv(PARAM_GYRO_LPF1_DYN_MAX_HZ));
            w.u16(pv(PARAM_DTERM_LPF1_DYN_MIN_HZ));
            w.u16(pv(PARAM_DTERM_LPF1_DYN_MAX_HZ));
            w.u8(0);    // dyn_notch_range (устарело)
            w.u8(0);    // dyn_notch_width_percent (устарело)
            w.u16(pv(PARAM_DYN_NOTCH_Q));
            w.u16(pv(PARAM_DYN_NOTCH_MIN_HZ));
            w.u8(pv(PARAM_RPM_FILTER_HARMONICS));
            w.u8(pv(PARAM_RPM_FILTER_MIN_HZ));
            w.u16(pv(PARAM_DYN_NOTCH_MAX_HZ));
            w.u8(pv(PARAM_DTERM_LPF1_DYN_EXPO));
            w.u8(pv(PARAM_DYN_NOTCH_COUNT));
        }

        // Как BF: старые конфигураторы шлют начало кадра — что пришло, то и задаём.
        void setFilterConfig(msp::Reader& r)
        {
            r.u8();   // gyro_lpf1_static_hz u8 (старое поле, полное — ниже)
            if (r.remaining() >= 4)
            {
                set(PARAM_DTERM_LPF1_STATIC_HZ, r.u16());
                set(PARAM_YAW_LOWPASS_HZ, r.u16());
            }
            if (r.remaining() >= 8)
            {
                set(PARAM_GYRO_NOTCH1_HZ, r.u16());
                set(PARAM_GYRO_NOTCH1_CUTOFF, r.u16());
                set(PARAM_DTERM_NOTCH_HZ, r.u16());
                set(PARAM_DTERM_NOTCH_CUTOFF, r.u16());
            }
            if (r.remaining() >= 4)
            {
                set(PARAM_GYRO_NOTCH2_HZ, r.u16());
                set(PARAM_GYRO_NOTCH2_CUTOFF, r.u16());
            }
            if (r.remaining() >= 1) set(PARAM_DTERM_LPF1_TYPE, r.u8());
            if (r.remaining() >= 10)
            {
                set(PARAM_GYRO_HARDWARE_LPF, r.u8());
                r.u8();
                set(PARAM_GYRO_LPF1_STATIC_HZ, r.u16());
                set(PARAM_GYRO_LPF2_STATIC_HZ, r.u16());
                set(PARAM_GYRO_LPF1_TYPE, r.u8());
                set(PARAM_GYRO_LPF2_TYPE, r.u8());
                set(PARAM_DTERM_LPF2_STATIC_HZ, r.u16());
            }
            if (r.remaining() >= 1) set(PARAM_DTERM_LPF2_TYPE, r.u8());
            if (r.remaining() >= 8)
            {
                set(PARAM_GYRO_LPF1_DYN_MIN_HZ, r.u16());
                set(PARAM_GYRO_LPF1_DYN_MAX_HZ, r.u16());
                set(PARAM_DTERM_LPF1_DYN_MIN_HZ, r.u16());
                set(PARAM_DTERM_LPF1_DYN_MAX_HZ, r.u16());
            }
            if (r.remaining() >= 8)
            {
                r.u8();   // dyn_notch_range, dyn_notch_width_percent (устарели)
                r.u8();
                set(PARAM_DYN_NOTCH_Q, r.u16());
                set(PARAM_DYN_NOTCH_MIN_HZ, r.u16());
                set(PARAM_RPM_FILTER_HARMONICS, r.u8());
                set(PARAM_RPM_FILTER_MIN_HZ, r.u8());
            }
            if (r.remaining() >= 2) set(PARAM_DYN_NOTCH_MAX_HZ, r.u16());
            if (r.remaining() >= 1) set(PARAM_DTERM_LPF1_DYN_EXPO, r.u8());
            if (r.remaining() >= 1) set(PARAM_DYN_NOTCH_COUNT, r.u8());
        }

        // motorPwmProtocol BF: PWM 0, ONESHOT125 1, ONESHOT42 2, MULTISHOT 3, DSHOT150 5, 300 6, 600 7
        // (BRUSHED 4 и PROSHOT1000 8 у нас нет — не меняется).
        void setAdvancedConfig(msp::Reader& r)
        {
            if (r.remaining() < 8) return;
            r.u8();   // gyro_sync_denom
            r.u8();   // pid_process_denom
            r.u8();   // use_unsynced_pwm: у нас аналоговые выходы всегда без синхронизации
            const uint8_t proto = static_cast<uint8_t>(r.u8());
            static const int8_t FROM_BF[] = { 0, 1, 2, 3, -1, 4, 5, 6 };
            if (proto < sizeof(FROM_BF) && FROM_BF[proto] >= 0) set(PARAM_MOTOR_PWM_PROTOCOL, FROM_BF[proto]);
            set(PARAM_MOTOR_PWM_RATE, r.u16());
            set(PARAM_DSHOT_IDLE_VALUE, r.u16());
            // gyro_use_32khz, motor_pwm_inversion, gyro_to_use, gyro_high_fsr, порог движения,
            // длительность калибровки u16, смещение рысканья u16, check_overflow — затем debug_mode
            if (r.remaining() < 10) return;
            for (int i = 0; i < 5; ++i) r.u8();
            r.u16();
            r.u16();
            r.u8();
            set(PARAM_DEBUG_MODE, static_cast<uint8_t>(debugModeFromBf(static_cast<uint8_t>(r.u8()))));
        }

        void advancedConfig(msp::Writer& w)
        {
            uint8_t proto = 0;
            switch (params.escProtocol())
            {
                case EscProtocol::ONESHOT125: proto = 1; break;
                case EscProtocol::ONESHOT42: proto = 2; break;
                case EscProtocol::MULTISHOT: proto = 3; break;
                case EscProtocol::DSHOT150: proto = 5; break;
                case EscProtocol::DSHOT300: proto = 6; break;
                case EscProtocol::DSHOT600: proto = 7; break;
                default: proto = 0; break;
            }
            w.u8(1);
            w.u8(1);       // pid_process_denom
            w.u8(0);
            w.u8(proto);
            w.u16(static_cast<uint32_t>(params.value(PARAM_MOTOR_PWM_RATE)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_DSHOT_IDLE_VALUE)));
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.u8(48);
            w.u16(125);
            w.u16(0);
            w.u8(0);
            w.u8(debugModeBf(static_cast<DebugMode>(static_cast<uint8_t>(params.value(PARAM_DEBUG_MODE)))));
            w.u8(8);       // DEBUG16_VALUE_COUNT
        }

        // MSP_BLACKBOX_CONFIG: биты выключенных полей, как FLIGHT_LOG_FIELD_SELECT_* BF
        uint32_t fieldsDisabledMask() const
        {
            const LogFields f = params.logFields();
            uint32_t m = 0;
            if (!f.pids) m |= BB_FIELD_PID;
            if (params.value(PARAM_BLACKBOX_DISABLE_DEBUG) > 0.5f) m |= BB_FIELD_DEBUG;
            if (!f.gps) m |= BB_FIELD_GPS;
            return m;
        }

        void modeRanges(msp::Writer& w)
        {
            const AuxRange* t = params.rc().effectiveAux();
            for (uint8_t i = 0; i < RcConfig::AUX_SLOTS; ++i)
            {
                const AuxRange& a = t[i];
                w.u8(a.used() ? a.mode : 0);
                w.u8(a.used() ? a.channel : 0);
                w.u8(a.used() ? (a.startUs - RcConfig::AUX_MIN_US) / RcConfig::AUX_STEP_US : 0);
                w.u8(a.used() ? (a.endUs - RcConfig::AUX_MIN_US) / RcConfig::AUX_STEP_US : 0);
            }
        }

        // Как в BF: 30 строк по 10 байт — №(0), канал, от, до (шаги 25 мкс), функция, канал подстройки, центр, масштаб.
        void adjustmentRanges(msp::Writer& w)
        {
            const AdjRangeTable& t = params.adjRanges();
            for (uint8_t i = 0; i < AdjRangeTable::SLOTS; ++i)
            {
                const AdjRange& a = t.range(i);
                w.u8(0);
                w.u8(a.used() ? a.rangeChannel : 0);
                w.u8(a.used() ? (a.startUs - AdjRangeTable::MIN_US) / AdjRangeTable::STEP_US : 0);
                w.u8(a.used() ? (a.endUs - AdjRangeTable::MIN_US) / AdjRangeTable::STEP_US : 0);
                w.u8(a.used() ? a.function : 0);
                w.u8(a.used() ? a.adjChannel : 0);
                w.u16(a.used() ? a.center : 0);
                w.u16(a.used() ? a.scale : 0);
            }
        }

        bool setAdjustmentRange(msp::Reader& r)
        {
            if (r.remaining() < 7) return false;
            const uint8_t slot = r.u8();
            r.u8();   // старое поле BF
            const uint8_t ch = r.u8(), start = r.u8(), end = r.u8(), function = r.u8(), adjCh = r.u8();
            uint16_t center = 0, scale = 0;
            if (r.remaining() >= 4)
            {
                center = r.u16();
                scale = r.u16();
            }
            return params.adjRanges().setRaw(slot, ch, start, end, function, adjCh, center, scale, params.rc().auxCount());
        }

        bool setModeRange(msp::Reader& r)
        {
            const uint8_t slot = r.u8(), mode = r.u8(), ch = r.u8(), start = r.u8(), end = r.u8();
            uint8_t logic = 0, linked = 0;
            if (r.remaining() >= 2)
            {
                logic = r.u8();
                linked = r.u8();
            }
            char line[64], error[96];
            snprintf(line, sizeof(line), "%u %u %u %u %u %u %u", slot, mode, ch, RcConfig::AUX_MIN_US + start * RcConfig::AUX_STEP_US,
                     RcConfig::AUX_MIN_US + end * RcConfig::AUX_STEP_US, logic, linked);
            return params.rc().parseAux(line, error, sizeof(error));
        }

        void motorConfig(msp::Writer& w)
        {
            w.u16(1070);
            w.u16(2000);
            w.u16(static_cast<uint32_t>(params.value(PARAM_MIN_COMMAND)));
            w.u8(ctl.getTune().frame.count);
            w.u8(clampU8(params.value(PARAM_MOTOR_POLES)));
            w.u8(params.value(PARAM_DSHOT_BIDIR) > 0.5f ? 1 : 0);
            w.u8(0);
        }

        void failsafeConfig(msp::Writer& w)
        {
            w.u8(clampU8(params.value(PARAM_FAILSAFE_DELAY)));
            w.u8(clampU8(params.value(PARAM_FAILSAFE_LANDING_TIME)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_FAILSAFE_THROTTLE)));
            w.u8(clampU8(params.value(PARAM_FAILSAFE_SWITCH_MODE)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_FAILSAFE_THROTTLE_LOW_DELAY)));
            w.u8(clampU8(params.value(PARAM_FAILSAFE_PROCEDURE)));
        }

        void setFailsafeConfig(msp::Reader& r)
        {
            set(PARAM_FAILSAFE_DELAY, r.u8());
            set(PARAM_FAILSAFE_LANDING_TIME, r.u8());
            set(PARAM_FAILSAFE_THROTTLE, r.u16());
            set(PARAM_FAILSAFE_SWITCH_MODE, r.u8());
            set(PARAM_FAILSAFE_THROTTLE_LOW_DELAY, r.u16());
            set(PARAM_FAILSAFE_PROCEDURE, r.u8());
        }

        // MSP_GPS_RESCUE как в BF 2025.12 (API 1.46). Угол — gps_rescue_max_angle: им летит наш Rescue.
        void gpsRescue(msp::Writer& w)
        {
            w.u16(u16Of(PARAM_GPS_RESCUE_MAX_ANGLE));
            w.u16(u16Of(PARAM_GPS_RESCUE_RETURN_ALT));
            w.u16(u16Of(PARAM_GPS_RESCUE_DESCENT_DIST));
            w.u16(u16Of(PARAM_GPS_RESCUE_GROUND_SPEED));
            w.u16(u16Of(PARAM_AUTOPILOT_THROTTLE_MIN));
            w.u16(u16Of(PARAM_AUTOPILOT_THROTTLE_MAX));
            w.u16(hoverReport());
            w.u8(clampU8(params.value(PARAM_GPS_RESCUE_SANITY_CHECKS)));
            w.u8(clampU8(params.value(PARAM_GPS_RESCUE_MIN_SATS)));
            w.u16(u16Of(PARAM_GPS_RESCUE_ASCEND_RATE));
            w.u16(u16Of(PARAM_GPS_RESCUE_DESCEND_RATE));
            w.u8(clampU8(params.value(PARAM_GPS_RESCUE_ALLOW_ARMING_WITHOUT_FIX)));
            w.u8(clampU8(params.value(PARAM_GPS_RESCUE_ALT_MODE)));
            w.u16(u16Of(PARAM_GPS_RESCUE_MIN_START_DIST));
            w.u16(u16Of(PARAM_GPS_RESCUE_INITIAL_CLIMB));
        }

        void setGpsRescue(msp::Reader& r)
        {
            set(PARAM_GPS_RESCUE_MAX_ANGLE, r.u16());
            set(PARAM_GPS_RESCUE_RETURN_ALT, r.u16());
            set(PARAM_GPS_RESCUE_DESCENT_DIST, r.u16());
            set(PARAM_GPS_RESCUE_GROUND_SPEED, r.u16());
            set(PARAM_AUTOPILOT_THROTTLE_MIN, r.u16());
            set(PARAM_AUTOPILOT_THROTTLE_MAX, r.u16());
            const uint16_t hover = r.u16();
            // газ висения «из описания» (0) конфигуратор вернёт тем числом, что мы ему показали, —
            // тогда оставить 0, иначе записать его число
            if (hover != hoverReport()) set(PARAM_AUTOPILOT_HOVER_THROTTLE, hover);
            set(PARAM_GPS_RESCUE_SANITY_CHECKS, r.u8());
            set(PARAM_GPS_RESCUE_MIN_SATS, r.u8());
            if (r.remaining() >= 6)
            {
                set(PARAM_GPS_RESCUE_ASCEND_RATE, r.u16());
                set(PARAM_GPS_RESCUE_DESCEND_RATE, r.u16());
                set(PARAM_GPS_RESCUE_ALLOW_ARMING_WITHOUT_FIX, r.u8() ? 1 : 0);
                set(PARAM_GPS_RESCUE_ALT_MODE, r.u8());
            }
            if (r.remaining() >= 2) set(PARAM_GPS_RESCUE_MIN_START_DIST, r.u16());
            if (r.remaining() >= 2) set(PARAM_GPS_RESCUE_INITIAL_CLIMB, r.u16());
        }

        // MSP_GPS_RESCUE_PIDS BF 2025: P/I/D высоты и положения автопилота, последнее — бывший yaw_p.
        void gpsRescuePids(msp::Writer& w)
        {
            w.u16(u16Of(PARAM_AUTOPILOT_ALTITUDE_P));
            w.u16(u16Of(PARAM_AUTOPILOT_ALTITUDE_I));
            w.u16(u16Of(PARAM_AUTOPILOT_ALTITUDE_D));
            w.u16(u16Of(PARAM_AUTOPILOT_POSITION_P));
            w.u16(u16Of(PARAM_AUTOPILOT_POSITION_I));
            w.u16(u16Of(PARAM_AUTOPILOT_POSITION_D));
            w.u16(u16Of(PARAM_GPS_RESCUE_YAW_P));
        }

        void setGpsRescuePids(msp::Reader& r)
        {
            set(PARAM_AUTOPILOT_ALTITUDE_P, r.u16());
            set(PARAM_AUTOPILOT_ALTITUDE_I, r.u16());
            set(PARAM_AUTOPILOT_ALTITUDE_D, r.u16());
            set(PARAM_AUTOPILOT_POSITION_P, r.u16());
            set(PARAM_AUTOPILOT_POSITION_I, r.u16());
            set(PARAM_AUTOPILOT_POSITION_D, r.u16());
            if (r.remaining() >= 2) r.u16();   // yaw_p: BF 2025 его больше не пишет
        }

        // autopilot_hover_throttle 0 = «из описания коптера»: конфигуратору — то число, которым летим.
        uint16_t hoverReport() const
        {
            const float v = params.value(PARAM_AUTOPILOT_HOVER_THROTTLE);
            if (v >= 1050.0f) return static_cast<uint16_t>(v + 0.5f);
            return static_cast<uint16_t>(1000.0f + ctl.getTune().hoverThrust * 1000.0f + 0.5f);
        }

        uint16_t u16Of(ParamId id) const
        {
            const float v = params.value(id);
            return static_cast<uint16_t>(v < 0.0f ? 0.0f : v > 65535.0f ? 65535.0f : v + 0.5f);
        }

        void batteryConfig(msp::Writer& w)
        {
            const float mn = params.value(PARAM_VBAT_MIN_CELL_VOLTAGE), mx = params.value(PARAM_VBAT_MAX_CELL_VOLTAGE),
                        wa = params.value(PARAM_VBAT_WARNING_CELL_VOLTAGE);
            w.u8(clampU8((mn + 5) / 10));
            w.u8(clampU8((mx + 5) / 10));
            w.u8(clampU8((wa + 5) / 10));
            w.u16(static_cast<uint32_t>(params.value(PARAM_BAT_CAPACITY)));
            w.u8(clampU8(params.value(PARAM_BATTERY_METER)));
            w.u8(clampU8(params.value(PARAM_CURRENT_METER)));
            w.u16(static_cast<uint32_t>(mn));
            w.u16(static_cast<uint32_t>(mx));
            w.u16(static_cast<uint32_t>(wa));
        }

        void setBatteryConfig(msp::Reader& r)
        {
            const uint8_t mn = r.u8(), mx = r.u8(), wa = r.u8();
            set(PARAM_BAT_CAPACITY, r.u16());
            set(PARAM_BATTERY_METER, r.u8());
            set(PARAM_CURRENT_METER, r.u8());
            if (r.remaining() >= 6)
            {
                set(PARAM_VBAT_MIN_CELL_VOLTAGE, r.u16());
                set(PARAM_VBAT_MAX_CELL_VOLTAGE, r.u16());
                set(PARAM_VBAT_WARNING_CELL_VOLTAGE, r.u16());
            }
            else
            {
                set(PARAM_VBAT_MIN_CELL_VOLTAGE, mn * 10.0f);
                set(PARAM_VBAT_MAX_CELL_VOLTAGE, mx * 10.0f);
                set(PARAM_VBAT_WARNING_CELL_VOLTAGE, wa * 10.0f);
            }
        }

        // serialrx_provider BF по нашему номеру (Config::RxProtocol):
        // IBUS 7, SBUS 2, CRSF 9, GHST 14, FPORT 12, SPEK1024 0, SPEK2048 1, SRXL2 13.
        static constexpr uint8_t BF_PROVIDERS[] = { 7, 2, 9, 14, 12, 0, 1, 13 };
        static uint8_t bfProvider(uint8_t ours) { return ours < sizeof(BF_PROVIDERS) ? BF_PROVIDERS[ours] : 9; }

        void rxConfig(msp::Writer& w)
        {
            w.u8(bfProvider(static_cast<uint8_t>(params.value(PARAM_SERIALRX_PROVIDER))));
            w.u16(static_cast<uint16_t>(params.value(PARAM_MAX_CHECK)));
            w.u16(1500);
            w.u16(static_cast<uint16_t>(params.value(PARAM_MIN_CHECK)));
            w.u8(0);
            w.u16(static_cast<uint32_t>(params.value(PARAM_RX_MIN_USEC)));
            w.u16(static_cast<uint32_t>(params.value(PARAM_RX_MAX_USEC)));
            w.u8(0);
            w.u8(0);
            w.u16(1250);   // airmode_start_throttle_percent 25
            w.u8(0);
            w.u32(0);
            w.u8(0);
            w.u8(0);       // fpv_mix_degrees
            w.u8(0);
            w.u8(0);
            w.u8(0);       // rc_smoothing_setpoint_cutoff: авто
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.u8(0);       // usb type
            w.u8(30);      // rc_smoothing_auto_factor
            w.u8(1);       // rc_smoothing ON
            for (int i = 0; i < 6; ++i) w.u8(0);   // UID ELRS
        }

        void setRxConfig(msp::Reader& r)
        {
            const uint8_t bf = r.u8();
            for (uint8_t ours = 0; ours < sizeof(BF_PROVIDERS); ++ours)
                if (BF_PROVIDERS[ours] == bf) set(PARAM_SERIALRX_PROVIDER, ours);
            set(PARAM_MAX_CHECK, r.u16());
            r.u16();
            set(PARAM_MIN_CHECK, r.u16());
            r.u8();
            if (r.remaining() >= 4)
            {
                set(PARAM_RX_MIN_USEC, r.u16());
                set(PARAM_RX_MAX_USEC, r.u16());
            }
        }

        void rxMap(msp::Writer& w)
        {
            for (uint8_t f = 0; f < RcConfig::MAPPABLE; ++f) w.u8(params.rc().channelFor(f));
        }

        bool setRxMap(msp::Reader& r)
        {
            char letters[RcConfig::MAPPABLE + 1] = {};
            for (uint8_t f = 0; f < RcConfig::MAPPABLE; ++f)
            {
                const uint8_t ch = r.u8();
                if (ch >= RcConfig::MAPPABLE || letters[ch]) return false;
                letters[ch] = RcConfig::LETTERS[f];
            }
            char error[64];
            return params.rc().setMap(letters, error, sizeof(error));
        }

        void rxfailConfig(msp::Writer& w)
        {
            for (uint8_t i = 0; i < board.rcChannels && i < RcConfig::RXFAIL_CHANNELS; ++i)
            {
                const RxfailEntry& e = params.rc().rxfail(i);
                w.u8(static_cast<uint8_t>(e.mode));
                w.u16(e.us);
            }
        }

        // MSP_VTX_CONFIG (BF 4.5): тип, полоса, канал, уровень, PIT, частота,
        // готов, vtx_low_power_disarm, частота PIT, таблица (нет), полос, каналов, уровней.
        void vtxConfig(msp::Writer& w)
        {
            const VtxProtocol proto = static_cast<VtxProtocol>(static_cast<uint8_t>(params.value(PARAM_VTX_PROTOCOL)));
            const bool online = vtx && vtx->online;
            // передатчик на MSP (читает этот ответ с порта очков), SmartAudio/Tramp нет
            const bool viaMsp = mspVtxOnline && !online;
            uint8_t type = 0xFF;   // VTXDEV_UNKNOWN: ищем
            if (viaMsp) type = 5;                            // VTXDEV_MSP
            else if (proto == VtxProtocol::NONE) type = 0;   // VTXDEV_UNSUPPORTED
            else if (online) type = vtx->protocol == VtxProtocol::TRAMP ? 4 : 3;
            uint8_t band = static_cast<uint8_t>(params.value(PARAM_VTX_BAND));
            uint8_t channel = static_cast<uint8_t>(params.value(PARAM_VTX_CHANNEL));
            uint16_t freq = band ? vtxFrequency(band, channel) : static_cast<uint16_t>(params.value(PARAM_VTX_FREQ));
            uint8_t power = static_cast<uint8_t>(params.value(PARAM_VTX_POWER));
            bool pit = online && vtx->pit;
            if (viaMsp && passive)
            {
                // самому передатчику — что нужно сейчас: с тумблерами, PIT и «без ARM — слабее»;
                // конфигуратору и пульту (не passive) — что записано в настройках
                band = mspVtxRequest.band;
                channel = mspVtxRequest.channel;
                freq = mspVtxRequest.frequencyMhz;
                power = mspVtxRequest.powerLevel;
            }
            if (viaMsp) pit = mspVtxRequest.pit;
            w.u8(type);
            w.u8(band);
            w.u8(channel);
            w.u8(power);
            w.u8(pit ? 1 : 0);
            w.u16(freq);
            w.u8(online || viaMsp ? 1 : 0);
            w.u8(static_cast<uint8_t>(params.value(PARAM_VTX_LOW_POWER_DISARM)));
            w.u16(0);
            w.u8(0);
            w.u8(VTX_BANDS);
            w.u8(VTX_CHANNELS);
            w.u8(viaMsp ? static_cast<uint8_t>(paramInfo(PARAM_VTX_POWER).max) : vtxLevels);
        }

        // MSP_SET_VTX_CONFIG: частота или номер (полоса−1)·8 + канал−1; дальше по
        // желанию — уровень, PIT (не храним: он с тумблера), low_power_disarm,
        // частота PIT, полоса/канал/частота числами (перекрывают первое).
        bool setVtxConfig(msp::Reader& r)
        {
            if (r.remaining() < 2) return false;
            const uint16_t first = r.u16();
            if (first < VTX_BANDS * VTX_CHANNELS)
            {
                set(PARAM_VTX_BAND, first / VTX_CHANNELS + 1);
                set(PARAM_VTX_CHANNEL, first % VTX_CHANNELS + 1);
            }
            else if (first <= 6200)
            {
                set(PARAM_VTX_BAND, 0);
                set(PARAM_VTX_FREQ, first);
            }
            else return false;
            if (r.remaining() >= 2)
            {
                const uint8_t level = r.u8();
                if (level) set(PARAM_VTX_POWER, level);
                r.u8();
            }
            if (r.remaining() >= 1) set(PARAM_VTX_LOW_POWER_DISARM, r.u8());
            if (r.remaining() >= 2) r.u16();
            if (r.remaining() >= 4)
            {
                const uint8_t band = r.u8(), channel = r.u8();
                const uint16_t freq = r.u16();
                if (band && vtxFrequency(band, channel))
                {
                    set(PARAM_VTX_BAND, band);
                    set(PARAM_VTX_CHANNEL, channel);
                }
                else if (!band && freq)
                {
                    set(PARAM_VTX_BAND, 0);
                    set(PARAM_VTX_FREQ, freq);
                }
            }
            return true;
        }

        // OP_PARAM_GET/SET: имя настройки до нуля или до конца запроса; -1 — нет такой.
        static int readParamName(msp::Reader& r)
        {
            char name[48] = {};
            size_t i = 0;
            while (r.remaining() && i < sizeof(name) - 1)
            {
                const char c = static_cast<char>(r.u8());
                if (!c) break;
                name[i++] = c;
            }
            return findParam(name);
        }

        // Ответ OP_PARAM_GET/SET: тип u8 (0 INT, 1 FLOAT, 2 ENUM, 3 STRING), знаков
        // после запятой u8 (FLOAT — 3, остальные 0), значение, мин, макс — i32 в
        // этих знаках; дальше ENUM — имена значений через запятую, STRING — текст.
        bool paramReply(int id, msp::Writer& w) const
        {
            if (id < 0) return false;
            const ParamId pid = static_cast<ParamId>(id);
            const ParamInfo& info = paramInfo(pid);
            const bool fractional = info.type == ParamType::FLOAT;
            const float k = fractional ? PARAM_FLOAT_SCALE : 1.0f;
            w.u8(static_cast<uint8_t>(info.type));
            w.u8(fractional ? 3 : 0);
            w.u32(static_cast<uint32_t>(static_cast<int32_t>(lroundf(info.type == ParamType::STRING ? 0.0f : params.value(pid) * k))));
            w.u32(static_cast<uint32_t>(static_cast<int32_t>(lroundf(info.min * k))));
            w.u32(static_cast<uint32_t>(static_cast<int32_t>(lroundf(info.max * k))));
            if (info.type == ParamType::ENUM)
            {
                for (uint8_t i = 0; i < info.optionCount; ++i)
                {
                    if (i) w.u8(',');
                    w.text(info.options[i]);
                }
            }
            else if (info.type == ParamType::STRING)
            {
                w.text(params.text(pid, params.activeSlot(pid)));
            }
            return true;
        }

        // Число из конфигуратора -> настройка (прижать к её границам).
        void set(ParamId id, float v)
        {
            const ParamInfo& info = paramInfo(id);
            if (v < info.min) v = info.min;
            if (v > info.max) v = info.max;
            params.setValue(id, params.activeSlot(id), v);
        }

        CopterController& ctl;
        CopterParams& params;
        CopterCli& cli;
        MspBoard board;
        const RxInput* rx = nullptr;
        const uint16_t* raw = nullptr;
        uint8_t rawCount = 0;
        const BatteryMonitor* battery = nullptr;
        CopterOutputs outputs;
        float imu[6] = {};
        uint16_t loadPercent = 0;
        int16_t linkQuality = -1;
        int16_t rssiPercent = -1;
        const VtxState* vtx = nullptr;
        uint8_t vtxLevels = 0;
        bool mspVtxOnline = false;
        VtxRequest mspVtxRequest;
        const GpsHome* gpsHome = nullptr;
        uint8_t canvasCols = 30, canvasRows = 16;   // экран OSD сейчас
        uint8_t deviceCols = 0, deviceRows = 0;     // MSP_SET_OSD_CANVAS от очков
        bool direct = false;                        // запрос с консоли (USB), см. handle()
        bool passthroughPending = false;
        bool passive = false;                       // сейчас обрабатывается запрос с порта очков
        bool armingDisabled = false, unsaved = false, seen = false, rebootPending = false;
        float motorTest[8] = {};
        bool motorTestOn = false;
        uint8_t rebootMode = 0;
        bool accCalPending = false;
        uint32_t lastFrameMs = 0;
        char txModel[TX_MODEL_LENGTH + 1] = {};
    };
}
