#pragma once
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "copter/AdjRanges.h"
#include "copter/Battery.h"
#include "copter/Compass.h"
#include "copter/MotorTracks.h"
#include "copter/CopterController.h"
#include "copter/EscGuard.h"
#include "copter/CameraControl.h"
#include "copter/LedStrip.h"
#include "copter/Melody.h"
#include "copter/Osd.h"
#include "copter/Presets.h"
#include "copter/RateController.h"
#include "copter/RcSetup.h"
#include "copter/ReturnBudget.h"
#include "copter/Rssi.h"
#include "copter/Vtx.h"
#include "sensors/imu/HardwareLpf.h"
#include "storage/KeyValueStore.h"

// ============================================================
// Реестр настроек коптера — то, что в Betaflight задаётся строкой
// `set имя = значение` в CLI.
//
// У каждой настройки: имя как в BF, тип (целое, дробное, выбор из
// списка, строка), границы, значение по умолчанию, единицы, группа
// (= вкладка приложения) и описание по-русски одной строкой. Значения —
// в единицах BF, где они у нас имеют смысл (P/I/D/F, расходы).
//
// Где хранится:
//   • общие (MASTER) — одно значение;
//   • PID-профиль и профиль расходов — по 4 значения (profile 0..3,
//     rateprofile 0..3, как в BF), работает выбранный профиль.
// Настройка, которую не меняли, берёт умолчание — а оно у многих не
// число из таблицы, а вывод из описания коптера (PID, расходы — по модели
// и стилю полёта) или дефолт BF 4.5 (tune_source = BETAFLIGHT). Поэтому
// смена сборки или источника двигает всё, что пилот не трогал, а то, что
// он задал руками, остаётся. Задать значение, равное умолчанию, — то же,
// что вернуть умолчание (в diff его нет, как в BF).
//
// Описание коптера (copter_build, масса, винт, мотор, батарея) — тоже
// настройки: умолчание — сборка из каталога с поправками «своего
// коптера» из CopterConfig.h, заданное в CLI — поверх. Сменили — модель
// (PID, фильтры) пересчитывается при save (updateModel()).
//
// Во флеш (KeyValueStore, пространство "copter", ключ "params") пишутся
// только заданные руками значения: [версия][профиль][профиль расходов],
// затем записи [хеш имени u16][профиль u8][значение f32] — строки
// [хеш][0x80|профиль][длина][символы]. Хеш, а не номер, — чтобы новые
// настройки и перестановка таблицы не сдвигали сохранённые; настройку,
// которой больше нет, загрузка пропускает, значение за границами —
// прижимает к ним. Таблицы пульта (map, rxrange, aux — RcSetup.h) — ключ
// "rc".
//
// Код переносимый (без Arduino) — тестируется на ПК (test_copter).
// ============================================================

namespace copter
{
    enum class ParamType : uint8_t
    {
        INT,
        FLOAT,
        ENUM,
        STRING,
    };

    enum class ParamScope : uint8_t
    {
        MASTER,
        PID_PROFILE,
        RATE_PROFILE,
    };

    // Группа = вкладка приложения.
    enum class ParamGroup : uint8_t
    {
        PID,
        RATES,
        FILTERS,
        MOTORS,
        SAFETY,
        RECEIVER,
        MODES,
        COPTER,
        POWER,
        VTX,
        GPS,
        BLACKBOX,
        OSD,
        OTHER,
        BEEPER,
        AUTOPILOT,
        PORTS,
        LED,
    };

    inline const char* paramGroupName(ParamGroup g)
    {
        switch (g)
        {
            case ParamGroup::PID: return "pid";
            case ParamGroup::RATES: return "rates";
            case ParamGroup::FILTERS: return "filters";
            case ParamGroup::MOTORS: return "motors";
            case ParamGroup::SAFETY: return "safety";
            case ParamGroup::RECEIVER: return "receiver";
            case ParamGroup::MODES: return "modes";
            case ParamGroup::COPTER: return "copter";
            case ParamGroup::POWER: return "power";
            case ParamGroup::VTX: return "vtx";
            case ParamGroup::GPS: return "gps";
            case ParamGroup::BLACKBOX: return "blackbox";
            case ParamGroup::OSD: return "osd";
            case ParamGroup::OTHER: return "other";
            case ParamGroup::BEEPER: return "beeper";
            case ParamGroup::AUTOPILOT: return "autopilot";
            case ParamGroup::PORTS: return "ports";
            case ParamGroup::LED: return "led";
        }
        return "other";
    }

    enum class TuneSource : uint8_t
    {
        MODEL,        // PID, фильтры, TPA — из описания коптера (наш вывод)
        BETAFLIGHT,   // дефолты Betaflight 4.5
    };

    // simplified_pids_mode: на каких осях работают ползунки PID (как в BF).
    enum class SimplifiedMode : uint8_t
    {
        OFF,
        RP,
        RPY,
    };

    // Откуда умолчание настройки.
    enum class ParamDefault : uint8_t
    {
        TABLE,   // число из таблицы (прошивка может заменить: setTableDefault)
        TUNE,    // вывод из модели коптера или дефолт BF 4.5 (tune_source)
        BUILD,   // из сборки copter_build с поправками CopterConfig.h
        BATTERY, // по химии батареи (battery_chemistry)
    };

    // blackbox_device: номера — как в BF.
    constexpr uint8_t BLACKBOX_NONE = 0, BLACKBOX_SPIFLASH = 1, BLACKBOX_SDCARD = 2;

    // debug_mode: что ящик пишет в debug[0..7] (запись QDEBUG, в BFL — поля
    // debug[]). Порядок свой; номер BF (debugType_e 4.5) — DEBUG_MODE_BF: его
    // отдаёт MSP и видит Blackbox Explorer (подписи полей — по нему).
    enum class DebugMode : uint8_t
    {
        NONE, BATTERY, GYRO_FILTERED, ACCELEROMETER, GYRO_SCALED, ALTITUDE, FFT_FREQ,
        RC_SMOOTHING, RPM_FILTER, D_MIN, DYN_IDLE, FEEDFORWARD, COUNT
    };
    constexpr uint8_t DEBUG_MODE_BF[] = { 0, 2, 3, 4, 6, 14, 17, 39, 46, 47, 57, 59 };
    static_assert(sizeof(DEBUG_MODE_BF) == static_cast<size_t>(DebugMode::COUNT), "DEBUG_MODE_BF и DebugMode разошлись");
    inline uint8_t debugModeBf(DebugMode m)
    {
        return static_cast<uint8_t>(m) < sizeof(DEBUG_MODE_BF) ? DEBUG_MODE_BF[static_cast<uint8_t>(m)] : 0;
    }
    // номер BF -> наш; такого у нас нет — NONE
    inline DebugMode debugModeFromBf(uint8_t bf)
    {
        for (uint8_t i = 0; i < sizeof(DEBUG_MODE_BF); ++i)
        {
            if (DEBUG_MODE_BF[i] == bf) return static_cast<DebugMode>(i);
        }
        return DebugMode::NONE;
    }

    // Что пишет ящик сверх обязательного (blackbox_disable_*, debug_mode).
    struct LogFields
    {
        DebugMode debug = DebugMode::NONE;   // NONE — запись QDEBUG не пишется
        bool pids = true;                    // P I D F в QCTRL; нет — моторы и газ записью QMOT4
        bool gps = true;                     // решения GPS
    };
    // Биты MSP_BLACKBOX_CONFIG fieldsDisabledMask (FLIGHT_LOG_FIELD_SELECT_* BF), что у нас выключается.
    constexpr uint32_t BB_FIELD_PID = 1u << 0, BB_FIELD_DEBUG = 1u << 9, BB_FIELD_GPS = 1u << 11;

    // Сборки каталога по именам — варианты copter_build.
    inline const char* const* buildIds(uint8_t& count)
    {
        count = BUILD_COUNT;
        return BUILD_IDS.ids;
    }

    // Порядок — как в таблице paramTable(): P, I, D, F по осям подряд.
    enum ParamId : uint16_t
    {
        PARAM_TUNE_SOURCE,
        PARAM_PROFILE_NAME,
        PARAM_P_ROLL,
        PARAM_I_ROLL,
        PARAM_D_ROLL,
        PARAM_F_ROLL,
        PARAM_P_PITCH,
        PARAM_I_PITCH,
        PARAM_D_PITCH,
        PARAM_F_PITCH,
        PARAM_P_YAW,
        PARAM_I_YAW,
        PARAM_D_YAW,
        PARAM_F_YAW,
        PARAM_D_MAX_ROLL,
        PARAM_D_MAX_PITCH,
        PARAM_D_MAX_YAW,
        PARAM_D_MAX_GAIN,
        PARAM_D_MAX_ADVANCE,
        PARAM_D_MIN_ROLL,
        PARAM_D_MIN_PITCH,
        PARAM_D_MIN_YAW,
        PARAM_SIMPLIFIED_PIDS_MODE,
        PARAM_SIMPLIFIED_MASTER_MULTIPLIER,
        PARAM_SIMPLIFIED_I_GAIN,
        PARAM_SIMPLIFIED_D_GAIN,
        PARAM_SIMPLIFIED_PI_GAIN,
        PARAM_SIMPLIFIED_DMAX_GAIN,
        PARAM_SIMPLIFIED_FEEDFORWARD_GAIN,
        PARAM_SIMPLIFIED_PITCH_D_GAIN,
        PARAM_SIMPLIFIED_PITCH_PI_GAIN,
        PARAM_SIMPLIFIED_DTERM_FILTER,
        PARAM_SIMPLIFIED_DTERM_FILTER_MULTIPLIER,
        PARAM_SIMPLIFIED_GYRO_FILTER,
        PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER,
        PARAM_ITERM_RELAX,
        PARAM_ITERM_RELAX_TYPE,
        PARAM_ITERM_RELAX_CUTOFF,
        PARAM_ITERM_RELAX_ERROR,
        PARAM_ITERM_ROTATION,
        PARAM_ITERM_WINDUP,
        PARAM_ITERM_LIMIT,
        PARAM_PIDSUM_LIMIT,
        PARAM_PIDSUM_LIMIT_YAW,
        PARAM_ANTI_GRAVITY_GAIN,
        PARAM_ANTI_GRAVITY_CUTOFF_HZ,
        PARAM_ANTI_GRAVITY_P_GAIN,
        PARAM_THROTTLE_BOOST,
        PARAM_THROTTLE_BOOST_CUTOFF,
        PARAM_TPA_MODE,
        PARAM_TPA_RATE,
        PARAM_TPA_BREAKPOINT,
        PARAM_TPA_LOW_RATE,
        PARAM_TPA_LOW_BREAKPOINT,
        PARAM_TPA_LOW_ALWAYS,
        PARAM_FEEDFORWARD_TRANSITION,
        PARAM_FEEDFORWARD_AVERAGING,
        PARAM_FEEDFORWARD_SMOOTH_FACTOR,
        PARAM_FEEDFORWARD_JITTER_FACTOR,
        PARAM_FEEDFORWARD_BOOST,
        PARAM_FEEDFORWARD_MAX_RATE_LIMIT,
        PARAM_YAW_LOWPASS_HZ,
        PARAM_GYRO_HARDWARE_LPF,
        PARAM_GYRO_LPF1_TYPE,
        PARAM_GYRO_LPF1_STATIC_HZ,
        PARAM_GYRO_LPF1_DYN_MIN_HZ,
        PARAM_GYRO_LPF1_DYN_MAX_HZ,
        PARAM_GYRO_LPF1_DYN_EXPO,
        PARAM_GYRO_LPF2_TYPE,
        PARAM_GYRO_LPF2_STATIC_HZ,
        PARAM_GYRO_NOTCH1_HZ,
        PARAM_GYRO_NOTCH1_CUTOFF,
        PARAM_GYRO_NOTCH2_HZ,
        PARAM_GYRO_NOTCH2_CUTOFF,
        PARAM_DTERM_LPF1_TYPE,
        PARAM_DTERM_LPF1_STATIC_HZ,   // ┐ четыре подряд: умолчание в каждом PID-профиле своё
        PARAM_DTERM_LPF1_DYN_MIN_HZ,  // │ (× simplified_dterm_filter_multiplier профиля)
        PARAM_DTERM_LPF1_DYN_MAX_HZ,  // │
        PARAM_DTERM_LPF2_STATIC_HZ,   // ┘
        PARAM_DTERM_LPF1_DYN_EXPO,
        PARAM_DTERM_LPF2_TYPE,
        PARAM_DTERM_NOTCH_HZ,
        PARAM_DTERM_NOTCH_CUTOFF,
        PARAM_DYN_NOTCH_COUNT,
        PARAM_DYN_NOTCH_Q,
        PARAM_DYN_NOTCH_MIN_HZ,
        PARAM_DYN_NOTCH_MAX_HZ,
        PARAM_RPM_FILTER_HARMONICS,
        PARAM_RPM_FILTER_WEIGHTS,
        PARAM_RPM_FILTER_Q,
        PARAM_RPM_FILTER_MIN_HZ,
        PARAM_RPM_FILTER_FADE_RANGE_HZ,
        PARAM_RPM_FILTER_LPF_HZ,
        PARAM_USE_INTEGRATED_YAW,
        PARAM_INTEGRATED_YAW_RELAX,
        PARAM_ABS_CONTROL_GAIN,
        PARAM_ABS_CONTROL_LIMIT,
        PARAM_ABS_CONTROL_ERROR_LIMIT,
        PARAM_ABS_CONTROL_CUTOFF,
        PARAM_THRUST_LINEAR,
        PARAM_MOTOR_OUTPUT_LIMIT,
        PARAM_MIXER_TYPE,
        PARAM_EZ_LANDING_THRESHOLD,
        PARAM_EZ_LANDING_LIMIT,
        PARAM_EZ_LANDING_SPEED,
        PARAM_DYN_IDLE_MIN_RPM,
        PARAM_DYN_IDLE_P_GAIN,
        PARAM_DYN_IDLE_I_GAIN,
        PARAM_DYN_IDLE_D_GAIN,
        PARAM_DYN_IDLE_MAX_INCREASE,
        PARAM_DYN_IDLE_START_INCREASE,
        PARAM_LAUNCH_CONTROL_MODE,
        PARAM_LAUNCH_TRIGGER_ALLOW_RESET,
        PARAM_LAUNCH_TRIGGER_THROTTLE_PERCENT,
        PARAM_LAUNCH_ANGLE_LIMIT,
        PARAM_LAUNCH_CONTROL_GAIN,
        PARAM_RATEPROFILE_NAME,
        PARAM_ROLL_RC_RATE,
        PARAM_PITCH_RC_RATE,
        PARAM_YAW_RC_RATE,
        PARAM_ROLL_EXPO,
        PARAM_PITCH_EXPO,
        PARAM_YAW_EXPO,
        PARAM_ROLL_SRATE,
        PARAM_PITCH_SRATE,
        PARAM_YAW_SRATE,
        PARAM_RATES_TYPE,
        PARAM_QUICKRATES_RC_EXPO,
        PARAM_ROLL_RATE_LIMIT,
        PARAM_PITCH_RATE_LIMIT,
        PARAM_YAW_RATE_LIMIT,
        PARAM_FPV_MIX_DEGREES,
        PARAM_THR_MID,
        PARAM_THR_EXPO,
        PARAM_THROTTLE_LIMIT_TYPE,
        PARAM_THROTTLE_LIMIT_PERCENT,
        PARAM_SERIALRX_PROVIDER,
        PARAM_SERIALRX_INVERTED,
        PARAM_SERIALRX_HALFDUPLEX,
        PARAM_SPEKTRUM_SAT_BIND,
        PARAM_SPEKTRUM_SAT_BIND_AUTORESET,
        PARAM_SRXL2_UNIT_ID,
        PARAM_SRXL2_BAUD_FAST,
        PARAM_RX_MIN_USEC,
        PARAM_RX_MAX_USEC,
        PARAM_RSSI_CHANNEL,
        PARAM_RSSI_SCALE,
        PARAM_RSSI_OFFSET,
        PARAM_RSSI_INVERT,
        PARAM_RSSI_SRC_FRAME_ERRORS,
        PARAM_COPTER_BUILD,
        PARAM_COPTER_MASS_G,
        PARAM_COPTER_WHEELBASE_MM,
        PARAM_PROP_DIAMETER_IN,
        PARAM_PROP_PITCH_IN,
        PARAM_PROP_BLADES,
        PARAM_MOTOR_STATOR_MM,
        PARAM_MOTOR_HEIGHT_MM,
        PARAM_MOTOR_KV,
        PARAM_BATTERY_CELLS,
        PARAM_BATTERY_MAH,
        PARAM_PROPS_OUT,
        PARAM_BATTERY_CHEMISTRY,
        PARAM_ESC_CURRENT_A,
        PARAM_ESC_BURST_CURRENT_A,
        PARAM_ESC_OVERLOAD_TIME,
        PARAM_BATTERY_C_RATING,
        PARAM_CURRENT_LIMIT_A,
        PARAM_VBAT_MIN_CELL_VOLTAGE,
        PARAM_VBAT_WARNING_CELL_VOLTAGE,
        PARAM_VBAT_MAX_CELL_VOLTAGE,
        PARAM_VBAT_SCALE,
        PARAM_CURRENT_METER,
        PARAM_IBATA_SCALE,
        PARAM_IBATA_OFFSET,
        PARAM_VBAT_FULL_CELL_VOLTAGE,
        PARAM_VBAT_HYSTERESIS,
        PARAM_VBAT_DETECT_CELL_VOLTAGE,
        PARAM_FORCE_BATTERY_CELL_COUNT,
        PARAM_VBAT_DIVIDER,
        PARAM_VBAT_MULTIPLIER,
        PARAM_BATTERY_METER,
        PARAM_BAT_CAPACITY,
        PARAM_USE_VBAT_ALERTS,
        PARAM_USE_CBAT_ALERTS,
        PARAM_CBAT_ALERT_PERCENT,
        PARAM_VBAT_CUTOFF_PERCENT,
        PARAM_VBAT_DISPLAY_LPF_PERIOD,
        PARAM_VBAT_SAG_LPF_PERIOD,
        PARAM_IBAT_LPF_PERIOD,
        PARAM_VBAT_DURATION_FOR_WARNING,
        PARAM_VBAT_DURATION_FOR_CRITICAL,
        PARAM_VTX_PROTOCOL,
        PARAM_VTX_BAND,
        PARAM_VTX_CHANNEL,
        PARAM_VTX_FREQ,
        PARAM_VTX_POWER,
        PARAM_VTX_MAX_POWER_MW,
        PARAM_VTX_LOW_POWER_DISARM,
        PARAM_GPS_MINIMUM_SATS,
        PARAM_GPS_SPOOF_DETECT,
        PARAM_DEADRECK_MAX_S,
        PARAM_RTH_BREADCRUMBS,
        PARAM_RTH_PATH_M,
        PARAM_RTH_ENERGY_MARGIN,
        PARAM_CRSF_TELEMETRY,
        PARAM_REPORT_CELL_VOLTAGE,     // 115b: GHST (copter/GhstTelemetry.h)
        PARAM_TLM_PROTOCOL,            // 119: SmartPort/iBUS (copter/RxTelemetry.h)
        PARAM_TLM_INVERTED,
        PARAM_ESC_SENSOR_HALFDUPLEX,      // 092: copter/EscSensor.h
        PARAM_ESC_SENSOR_CURRENT_OFFSET,
        PARAM_MAVLINK_BAUD,            // 162: copter/MavlinkLink.h
        PARAM_BLACKBOX_DEVICE,
        PARAM_BLACKBOX_MODE,
        PARAM_BLACKBOX_SAMPLE_RATE,
        PARAM_DEBUG_MODE,
        PARAM_BLACKBOX_DISABLE_PIDS,
        PARAM_BLACKBOX_DISABLE_GPS,
        PARAM_BLACKBOX_DISABLE_DEBUG,
        PARAM_BLACKBOX_HEAD_S,         // P74: голова полёта + кольцо в полёте
        PARAM_SMALL_ANGLE,
        PARAM_AUTO_DISARM_DELAY,
        PARAM_RUNAWAY_TAKEOFF_PREVENTION,
        PARAM_RUNAWAY_TAKEOFF_DEACTIVATE_DELAY,
        PARAM_RUNAWAY_TAKEOFF_DEACTIVATE_THROTTLE,
        PARAM_FAILSAFE_DELAY,
        PARAM_FAILSAFE_LANDING_TIME,
        PARAM_FAILSAFE_THROTTLE,
        PARAM_FAILSAFE_THROTTLE_LOW_DELAY,
        PARAM_FAILSAFE_RECOVERY_DELAY,
        PARAM_FAILSAFE_STICK_THRESHOLD,
        PARAM_FAILSAFE_PROCEDURE,
        PARAM_FAILSAFE_SWITCH_MODE,
        PARAM_TRAINING_LIMITS,
        PARAM_TRAINING_MAX_ALT,
        PARAM_TRAINING_MAX_DIST,
        PARAM_TRAINING_MAX_ANGLE,
        PARAM_TRAINING_MAX_SPEED,
        PARAM_GEOFENCE,
        PARAM_GEOFENCE_RADIUS,
        PARAM_GEOFENCE_ALT,
        PARAM_GEOFENCE_NO_GPS,
        PARAM_MOTOR_POLES,
        PARAM_DSHOT_BIDIR,
        PARAM_DSHOT_EDT,
        PARAM_MOTOR_PWM_PROTOCOL,
        PARAM_MOTOR_PWM_RATE,
        PARAM_DSHOT_IDLE_VALUE,
        PARAM_MIN_COMMAND,
        PARAM_MOTOR_OUTPUT_REORDERING,
        PARAM_PINIO_BOX,
        PARAM_PINIO_CONFIG,
        PARAM_CRASHFLIP_MOTOR_PERCENT,
        PARAM_CRASHFLIP_EXPO,
        PARAM_CRAFT_NAME,
        PARAM_VBAT_SAG_COMPENSATION,
        PARAM_ANGLE_LIMIT,
        PARAM_ANGLE_P_GAIN,
        PARAM_ANGLE_FEEDFORWARD,
        PARAM_ANGLE_FEEDFORWARD_SMOOTHING_MS,
        PARAM_ANGLE_EARTH_REF,
        PARAM_HORIZON_LEVEL_STRENGTH,
        PARAM_HORIZON_LIMIT_DEGREES,
        PARAM_HORIZON_LIMIT_STICKS,
        PARAM_HORIZON_DELAY_MS,
        PARAM_ACRO_TRAINER_ANGLE_LIMIT,
        PARAM_ACRO_TRAINER_LOOKAHEAD_MS,
        PARAM_ACRO_TRAINER_GAIN,
        PARAM_AUTO_PROFILE_CELL_COUNT,
        PARAM_GPS_RESCUE_MIN_START_DIST,
        PARAM_GPS_RESCUE_ALT_MODE,
        PARAM_GPS_RESCUE_INITIAL_CLIMB,
        PARAM_GPS_RESCUE_ASCEND_RATE,
        PARAM_GPS_RESCUE_RETURN_ALT,
        PARAM_GPS_RESCUE_GROUND_SPEED,
        PARAM_GPS_RESCUE_MAX_ANGLE,
        PARAM_GPS_RESCUE_YAW_P,
        PARAM_GPS_RESCUE_DESCENT_DIST,
        PARAM_GPS_RESCUE_DESCEND_RATE,
        PARAM_GPS_RESCUE_LANDING_ALT,
        PARAM_GPS_RESCUE_MIN_SATS,
        PARAM_GPS_RESCUE_SANITY_CHECKS,
        PARAM_GPS_RESCUE_ALLOW_ARMING_WITHOUT_FIX,
        PARAM_GPS_RESCUE_VELOCITY_P,
        PARAM_GPS_RESCUE_VELOCITY_I,
        PARAM_GPS_RESCUE_VELOCITY_D,
        PARAM_ALT_HOLD_ADJUST_RATE,
        PARAM_ALT_HOLD_DEADBAND,
        PARAM_POS_HOLD_ADJUST_RATE,
        PARAM_POS_HOLD_DEADBAND,
        PARAM_POS_HOLD_WITHOUT_MAG,
        PARAM_AUTOPILOT_HOVER_THROTTLE,
        PARAM_AUTOPILOT_THROTTLE_MIN,
        PARAM_AUTOPILOT_THROTTLE_MAX,
        PARAM_AUTOPILOT_ALTITUDE_P,
        PARAM_AUTOPILOT_ALTITUDE_I,
        PARAM_AUTOPILOT_ALTITUDE_D,
        PARAM_AUTOPILOT_ALTITUDE_F,
        PARAM_AUTOPILOT_POSITION_P,
        PARAM_AUTOPILOT_POSITION_I,
        PARAM_AUTOPILOT_POSITION_D,
        PARAM_AUTOPILOT_POSITION_A,
        PARAM_AUTOPILOT_POSITION_CUTOFF,
        PARAM_AUTOPILOT_MAX_ANGLE,
        PARAM_ALIGN_MAG,
        PARAM_MAG_DECLINATION,
        PARAM_MAG_DECLINATION_AUTO,
        PARAM_MAG_ZERO_X,
        PARAM_MAG_ZERO_Y,
        PARAM_MAG_ZERO_Z,
        PARAM_MAG_SCALE_X,
        PARAM_MAG_SCALE_Y,
        PARAM_MAG_SCALE_Z,
        PARAM_AIRMODE_START_THROTTLE_PERCENT,
        PARAM_RC_SMOOTHING,
        PARAM_RC_SMOOTHING_AUTO_FACTOR,
        PARAM_RC_SMOOTHING_AUTO_FACTOR_THROTTLE,
        PARAM_RC_SMOOTHING_SETPOINT_CUTOFF,
        PARAM_RC_SMOOTHING_THROTTLE_CUTOFF,
        PARAM_DEADBAND,
        PARAM_YAW_DEADBAND,
        PARAM_CRASH_RECOVERY,
        PARAM_CRASH_DTHRESHOLD,
        PARAM_CRASH_GTHRESHOLD,
        PARAM_CRASH_SETPOINT_THRESHOLD,
        PARAM_CRASH_TIME,
        PARAM_CRASH_DELAY,
        PARAM_CRASH_RECOVERY_ANGLE,
        PARAM_CRASH_RECOVERY_RATE,
        PARAM_CRASH_LIMIT_YAW,
        // OSD: по порядку OsdElement, OsdStat, OsdWarn (copter/Osd.h)
        PARAM_OSD_LINK_QUALITY_POS,
        PARAM_OSD_FLYMODE_POS,
        PARAM_OSD_GPS_SATS_POS,
        PARAM_OSD_VTX_CHANNEL_POS,
        PARAM_OSD_CROSSHAIRS_POS,
        PARAM_OSD_WARNINGS_POS,
        PARAM_OSD_CURRENT_POS,
        PARAM_OSD_MAH_DRAWN_POS,
        PARAM_OSD_HOME_DIR_POS,
        PARAM_OSD_HOME_DIST_POS,
        PARAM_OSD_ALTITUDE_POS,
        PARAM_OSD_VBAT_POS,
        PARAM_OSD_AVG_CELL_VOLTAGE_POS,
        PARAM_OSD_TIM_2_POS,
        PARAM_OSD_THROTTLE_POS,
        PARAM_OSD_GPS_SPEED_POS,
        PARAM_OSD_VARIO_NUM_POS,
        PARAM_OSD_CRAFT_NAME_POS,
        PARAM_OSD_POWER_POS,
        PARAM_OSD_GPS_LAT_POS,
        PARAM_OSD_GPS_LON_POS,
        PARAM_OSD_RSSI_VALUE_POS,
        PARAM_OSD_PREFLIGHT_POS,
        PARAM_OSD_FENCE_POS,
        PARAM_OSD_FENCE_MAP_POS,
        PARAM_OSD_AH_POS,
        PARAM_OSD_AH_SBAR_POS,
        PARAM_OSD_TIM_1_POS,
        PARAM_OSD_ESC_TMP_POS,
        PARAM_OSD_ESC_RPM_POS,
        PARAM_OSD_ADJUSTMENT_RANGE_POS,
        PARAM_OSD_RTH_RESERVE_POS,
        PARAM_OSD_STAT_TIM_2,
        PARAM_OSD_STAT_MAX_ALT,
        PARAM_OSD_STAT_MAX_SPD,
        PARAM_OSD_STAT_MAX_DIST,
        PARAM_OSD_STAT_MIN_BATT,
        PARAM_OSD_STAT_ENDBATT,
        PARAM_OSD_STAT_USED_MAH,
        PARAM_OSD_STAT_MAX_CURR,
        PARAM_OSD_STAT_MIN_LINK_QUALITY,
        PARAM_OSD_STAT_OVERLOAD,
        PARAM_OSD_STAT_MIN_RTH_RESERVE,
        PARAM_OSD_WARN_ARMING_DISABLE,
        PARAM_OSD_WARN_BATT_NOT_FULL,
        PARAM_OSD_WARN_BATT_WARNING,
        PARAM_OSD_WARN_BATT_CRITICAL,
        PARAM_OSD_WARN_FAIL_SAFE,
        PARAM_OSD_WARN_LINK_QUALITY,
        PARAM_OSD_WARN_OVERLOAD,
        PARAM_OSD_WARN_VTX_HOT,
        PARAM_OSD_WARN_TRAINING,
        PARAM_OSD_WARN_RSSI,
        PARAM_OSD_WARN_POSHOLD,
        PARAM_OSD_WARN_GPS_SPOOF,
        PARAM_OSD_WARN_GEOFENCE,
        PARAM_OSD_WARN_LAUNCH_CONTROL,
        PARAM_OSD_WARN_RTH,
        PARAM_OSD_ALT_ALARM,
        PARAM_OSD_CAP_ALARM,
        PARAM_OSD_LINK_QUALITY_ALARM,
        PARAM_OSD_RSSI_ALARM,
        PARAM_OSD_AH_MAX_PIT,
        PARAM_OSD_AH_MAX_ROL,
        PARAM_OSD_AH_INVERT,
        PARAM_OSD_ESC_TEMP_ALARM,
        // куда и каким размером рисовать OSD (copter/DisplayPort.h)
        PARAM_OSD_DISPLAYPORT_DEVICE,
        PARAM_VCD_VIDEO_SYSTEM,
        PARAM_OSD_CANVAS_WIDTH,
        PARAM_OSD_CANVAS_HEIGHT,
        PARAM_DISPLAYPORT_MSP_COL_ADJUST,
        PARAM_DISPLAYPORT_MSP_ROW_ADJUST,
        PARAM_OSD_FRAMERATE_HZ,
        PARAM_MIN_CHECK,
        PARAM_MAX_CHECK,
        PARAM_ACC_TRIM_ROLL,
        PARAM_ACC_TRIM_PITCH,
        PARAM_ATTITUDE_FILTER,
        PARAM_ATTITUDE_DRAG,
        PARAM_ACC_LPF_HZ,
        PARAM_YAW_SPIN_RECOVERY,
        PARAM_YAW_SPIN_THRESHOLD,
        PARAM_GYRO_TO_USE,
        PARAM_ALIGN_BOARD_ROLL,
        PARAM_ALIGN_BOARD_PITCH,
        PARAM_ALIGN_BOARD_YAW,
        PARAM_ACC_CALIBRATION,
        PARAM_GYRO_CALIB_DURATION,
        PARAM_GYRO_CALIB_NOISE_LIMIT,
        PARAM_GYRO_OFFSET_YAW,
        PARAM_IMU_DCM_KP,
        PARAM_IMU_DCM_KI,
        PARAM_CHIRP_AMPLITUDE_ROLL,
        PARAM_CHIRP_AMPLITUDE_PITCH,
        PARAM_CHIRP_AMPLITUDE_YAW,
        PARAM_CHIRP_FREQUENCY_START_DECI_HZ,
        PARAM_CHIRP_FREQUENCY_END_DECI_HZ,
        PARAM_CHIRP_TIME_SECONDS,
        PARAM_CHIRP_LEAD_FREQ_HZ,
        PARAM_CHIRP_LAG_FREQ_HZ,
        PARAM_BEEPER_OFF_FLAGS,
        PARAM_DSHOT_BEACON_OFF_FLAGS,
        PARAM_BEEPER_DSHOT_BEACON_TONE,
        PARAM_BEEPER_INVERSION,
        PARAM_BEEPER_OD,
        PARAM_BEEPER_FREQUENCY,
        PARAM_BEEPER_MELODY,           // 176: своё (copter/Melody.h)
        PARAM_BEEPER_MELODY_MOTORS,
        PARAM_BEEPER_MELODY_STARTUP,
        // P63: роли UART (copter/SerialPorts.h, порядок — как PortRole)
        PARAM_SERIAL_RX_UART,
        PARAM_SERIAL_GPS_UART,
        PARAM_SERIAL_MSP_UART,
        PARAM_SERIAL_ESC_UART,
        PARAM_SERIAL_VTX_UART,
        PARAM_SERIAL_TLM_UART,
        PARAM_SERIAL_RCDEVICE_UART,   // 156: сразу за TLM — portParam() считает от RX
        PARAM_SERIAL_MAVLINK_UART,    // 162: copter/MavlinkLink.h
        // 155: LED-лента (copter/LedStrip.h)
        PARAM_LEDSTRIP_PROFILE,
        PARAM_LEDSTRIP_RACE_COLOR,
        PARAM_LEDSTRIP_BEACON_COLOR,
        PARAM_LEDSTRIP_BEACON_PERIOD_MS,
        PARAM_LEDSTRIP_BEACON_PERCENT,
        PARAM_LEDSTRIP_BEACON_ARMED_ONLY,
        PARAM_LEDSTRIP_VISUAL_BEEPER,
        PARAM_LEDSTRIP_VISUAL_BEEPER_COLOR,
        PARAM_LEDSTRIP_GRB_RGB,
        PARAM_LEDSTRIP_BRIGHTNESS,
        PARAM_LEDSTRIP_RAINBOW_DELTA,
        PARAM_LEDSTRIP_RAINBOW_FREQ,
        // 156: управление камерой (copter/CameraControl.h)
        PARAM_CAMERA_CONTROL_MODE,
        PARAM_CAMERA_CONTROL_REF_VOLTAGE,
        PARAM_CAMERA_CONTROL_KEY_DELAY,
        PARAM_CAMERA_CONTROL_INTERNAL_RESISTANCE,
        PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE,
        PARAM_CAMERA_CONTROL_INVERTED,
        PARAM_RCDEVICE_INIT_DEV_ATTEMPTS,
        PARAM_RCDEVICE_INIT_DEV_ATTEMPT_INTERVAL,
        PARAM_COUNT
    };

    struct ParamInfo
    {
        const char* name;            // как в CLI Betaflight
        ParamType type;
        ParamScope scope;
        ParamGroup group;
        float min, max;              // STRING: max — наибольшая длина
        float def;                   // умолчание для ParamDefault::TABLE
        ParamDefault from;
        const char* units;
        const char* const* options;  // ENUM: имена значений 0, 1, …
        uint8_t optionCount;
        const char* text;            // что это, по-русски
    };

    inline const ParamInfo* paramTable()
    {
        static const char* const TUNE_SOURCES[] = { "MODEL", "BETAFLIGHT" };
        // порядок — как Config::RxProtocol (static_assert в main_copter.cpp)
        static const char* const RX_PROVIDERS[] = { "IBUS", "SBUS", "CRSF", "GHST", "FPORT", "SPEK1024", "SPEK2048", "SRXL2" };
        static const char* const OFF_ON[] = { "OFF", "ON" };
        static const char* const LED_PROFILES[] = { "RACE", "BEACON", "STATUS" };   // как led::Profile
        static const char* const LED_ORDERS[] = { "GRB", "RGB", "GRBW" };          // как led::ColorOrder
        static const char* const CAM_MODES[] = { "HARDWARE_PWM", "SOFTWARE_PWM", "DAC" };   // как cam::PwmMode
        static const char* const TLM_PROTOCOLS[] = { "SMARTPORT", "IBUS" };   // как TlmProtocol
        // как mavlink::BAUDS (copter/MavlinkLink.h)
        static const char* const MAVLINK_BAUDS[] = { "9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600" };
        // порядок — как EscProtocol (имена — как motor_pwm_protocol в BF)
        static const char* const ESC_PROTOCOLS[] = { "PWM", "ONESHOT125", "ONESHOT42", "MULTISHOT",
                                                    "DSHOT150", "DSHOT300", "DSHOT600" };
        static const char* const ATTITUDE_FILTERS[] = { "MAHONY", "EKF" };
        // порядок — как GyroToUse (copter/GyroSelect.h)
        static const char* const GYROS_TO_USE[] = { "FIRST", "SECOND", "BOTH" };
        // порядок — как BatteryChemistry
        static const char* const CHEMISTRIES[] = { "LIPO", "LIHV", "LIION" };
        // порядок — как CurrentMeter и VoltageMeter (Battery.h) и в BF
        static const char* const CURRENT_METERS[] = { "NONE", "ADC", "VIRTUAL", "ESC", "MSP" };
        static const char* const VOLTAGE_METERS[] = { "NONE", "ADC", "ESC" };
        // порядок — как VtxProtocol
        static const char* const VTX_PROTOCOLS[] = { "AUTO", "SMARTAUDIO", "TRAMP", "NONE" };
        static const char* const YAW_SPIN_MODES[] = { "OFF", "ON", "AUTO" };   // как YawSpinMode
        static const char* const LOW_POWER_DISARM[] = { "OFF", "ON", "UNTIL_FIRST_ARM" };
        // порядок — как OsdDevice и VideoSystem (copter/DisplayPort.h) и в BF
        static const char* const OSD_DEVICES[] = { "NONE", "AUTO", "MAX7456", "MSP" };
        static const char* const VIDEO_SYSTEMS[] = { "AUTO", "PAL", "NTSC", "HD" };
        // порядок — как ItermRelax и ItermRelaxType (Presets.h)
        static const char* const ITERM_RELAX[] = { "OFF", "RP", "RPY", "RP_INC", "RPY_INC" };
        static const char* const ITERM_RELAX_TYPES[] = { "GYRO", "SETPOINT" };
        static const char* const TPA_MODES[] = { "PD", "D", "MODEL" };   // как TpaMode
        static const char* const RATES_TYPES[] = { "BETAFLIGHT", "RACEFLIGHT", "KISS", "ACTUAL", "QUICK" };   // как RatesType
        static const char* const MIXER_TYPES[] = { "LEGACY", "LINEAR", "DYNAMIC", "EZLANDING" };   // как MixerType
        static const char* const LAUNCH_MODES[] = { "NORMAL", "PITCHONLY", "FULL" };   // как LaunchControlMode
        static const char* const THROTTLE_LIMIT_TYPES[] = { "OFF", "SCALE", "CLIP" };   // как ThrottleLimitType
        static const char* const FF_AVERAGING[] = { "OFF", "2_POINT", "3_POINT", "4_POINT" };
        static const char* const LPF_TYPES[] = { "PT1", "BIQUAD", "PT2", "PT3" };   // как LpfType
        static const char* const HARDWARE_LPF[] = { "NORMAL", "OPTION_1", "OPTION_2", "EXPERIMENTAL" };   // как imu::HardwareLpf
        // порядок — как в BF (SERIAL у нас нет — пишет только на свой носитель)
        static const char* const BLACKBOX_DEVICES[] = { "NONE", "SPIFLASH", "SDCARD", "SERIAL" };
        static const char* const BLACKBOX_MODES[] = { "NORMAL", "MOTOR_TEST", "ALWAYS" };
        static const char* const BLACKBOX_RATES[] = { "1/1", "1/2", "1/4", "1/8", "1/16", "1/32" };
        // порядок — как DebugMode
        static const char* const DEBUG_MODES[] = { "NONE", "BATTERY", "GYRO_FILTERED", "ACCELEROMETER", "GYRO_SCALED",
                                                   "ALTITUDE", "FFT_FREQ", "RC_SMOOTHING", "RPM_FILTER", "D_MIN",
                                                   "DYN_IDLE", "FEEDFORWARD" };
        // порядок — как FailsafeProcedure и FailsafeSwitchMode (CopterController.h) и в BF
        static const char* const FS_PROCEDURES[] = { "AUTO-LAND", "DROP", "GPS-RESCUE" };
        static const char* const FS_SWITCH_MODES[] = { "STAGE1", "KILL", "STAGE2" };
        static const char* const FENCE_NO_GPS[] = { "WARN", "RETURN", "LAND" };   // как GeofenceNoGps
        // порядок — как RescueAltMode и RescueSanity (GpsRescue.h) и в BF
        static const char* const RESCUE_ALT_MODES[] = { "MAX_ALT", "FIXED_ALT", "CURRENT_ALT" };
        static const char* const RESCUE_SANITY[] = { "OFF", "ON", "FS_ONLY" };
        // порядок — как MagAlign (copter/Compass.h) и align_mag в BF
        static const char* const MAG_ALIGN[] = { "DEFAULT", "CW0", "CW90", "CW180", "CW270", "CW0FLIP", "CW90FLIP", "CW180FLIP", "CW270FLIP" };
        static const char* const CRASH_RECOVERY[] = { "OFF", "ON", "BEEP", "DISARM" };   // как CrashRecovery
        static const char* const SIMPLIFIED_MODES[] = { "OFF", "RP", "RPY" };   // как SimplifiedMode
        constexpr ParamType kInt = ParamType::INT, kFloat = ParamType::FLOAT, kEnum = ParamType::ENUM,
                            kText = ParamType::STRING;
        constexpr ParamScope kMaster = ParamScope::MASTER, kPid = ParamScope::PID_PROFILE, kRate = ParamScope::RATE_PROFILE;
        constexpr ParamGroup kGroupPid = ParamGroup::PID, kGroupRates = ParamGroup::RATES, kGroupRx = ParamGroup::RECEIVER,
                             kGroupCopter = ParamGroup::COPTER, kGroupPower = ParamGroup::POWER,
                             kGroupVtx = ParamGroup::VTX, kGroupGps = ParamGroup::GPS, kGroupBlackbox = ParamGroup::BLACKBOX,
                             kGroupFilters = ParamGroup::FILTERS, kGroupMotors = ParamGroup::MOTORS,
                             kGroupSafety = ParamGroup::SAFETY, kGroupOsd = ParamGroup::OSD,
                             kGroupAuto = ParamGroup::AUTOPILOT, kGroupModes = ParamGroup::MODES;
        constexpr ParamDefault kTable = ParamDefault::TABLE, kTune = ParamDefault::TUNE, kBuild = ParamDefault::BUILD,
                               kBattery = ParamDefault::BATTERY;
        // constexpr: таблица (~18 КБ) — во флеш; поле, вычисляемое при запуске, вернуло бы её в ОЗУ (P73).
        static constexpr ParamInfo table[] = {
            { "tune_source", kEnum, kMaster, kGroupPid, 0, 1, 0, kTable, "", TUNE_SOURCES, 2,
              "откуда PID и фильтры: MODEL — из описания коптера, BETAFLIGHT — дефолты BF 4.5" },
            { "profile_name", kText, kPid, kGroupPid, 0, 8, 0, kTable, "", nullptr, 0, "имя PID-профиля" },
            { "p_roll", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "P крена" },
            { "i_roll", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "I крена" },
            { "d_roll", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "D крена" },
            { "f_roll", kInt, kPid, kGroupPid, 0, 1000, 0, kTune, "BF", nullptr, 0, "упреждение (feedforward) крена" },
            { "p_pitch", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "P тангажа" },
            { "i_pitch", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "I тангажа" },
            { "d_pitch", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "D тангажа" },
            { "f_pitch", kInt, kPid, kGroupPid, 0, 1000, 0, kTune, "BF", nullptr, 0, "упреждение (feedforward) тангажа" },
            { "p_yaw", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "P рысканья" },
            { "i_yaw", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "I рысканья" },
            { "d_yaw", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0, "D рысканья" },
            { "f_yaw", kInt, kPid, kGroupPid, 0, 1000, 0, kTune, "BF", nullptr, 0, "упреждение (feedforward) рысканья" },
            { "d_max_roll", kInt, kPid, kGroupPid, 0, 250, 0, kTable, "BF", nullptr, 0,
              "D крена на резком движении (тогда d_roll — в покое); 0 — D постоянный" },
            { "d_max_pitch", kInt, kPid, kGroupPid, 0, 250, 0, kTable, "BF", nullptr, 0,
              "D тангажа на резком движении (тогда d_pitch — в покое); 0 — D постоянный" },
            { "d_max_yaw", kInt, kPid, kGroupPid, 0, 250, 0, kTable, "BF", nullptr, 0,
              "D рысканья на резком движении (тогда d_yaw — в покое); 0 — D постоянный" },
            { "d_max_gain", kInt, kPid, kGroupPid, 0, 100, 37, kTable, "", nullptr, 0,
              "как легко D растёт от рывков гироскопа (пропвош, манёвр)" },
            { "d_max_advance", kInt, kPid, kGroupPid, 0, 200, 20, kTable, "", nullptr, 0,
              "как рано D растёт от движения стика" },
            { "d_min_roll", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0,
              "как в BF 4.5: D крена в покое, d_roll — на резком движении; 0 — нет" },
            { "d_min_pitch", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0,
              "как в BF 4.5: D тангажа в покое, d_pitch — на резком движении; 0 — нет" },
            { "d_min_yaw", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "BF", nullptr, 0,
              "как в BF 4.5: D рысканья в покое, d_yaw — на резком движении; 0 — нет" },
            { "simplified_pids_mode", kEnum, kPid, kGroupPid, 0, 2, 2, kTable, "", SIMPLIFIED_MODES, 3,
              "ползунки PID: RPY — на всех осях, RP — без рысканья, OFF — PID только числами" },
            { "simplified_master_multiplier", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок «общий»: P, I, D и FF вместе — отзывчивость" },
            { "simplified_i_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок I: как держит курс при ветре и смещённом центре тяжести" },
            { "simplified_d_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок D (демпфирование): меньше отскока, но больше шума на моторах" },
            { "simplified_pi_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок P и I вместе: жёсткость отслеживания" },
            { "simplified_dmax_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок «D на резком движении»: насколько D растёт от покоя (d_min) к манёвру" },
            { "simplified_feedforward_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "ползунок FF: отклик на стик без ожидания ошибки — резче или мягче" },
            { "simplified_pitch_d_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "D тангажа относительно крена" },
            { "simplified_pitch_pi_gain", kInt, kPid, kGroupPid, 0, 200, 100, kTable, "%", nullptr, 0,
              "P и I тангажа относительно крена" },
            { "simplified_dterm_filter", kEnum, kPid, kGroupFilters, 0, 1, 1, kTable, "", OFF_ON, 2,
              "ползунок фильтра D: ON — срез ФНЧ D из модели × множитель" },
            { "simplified_dterm_filter_multiplier", kInt, kPid, kGroupFilters, 10, 200, 100, kTable, "%", nullptr, 0,
              "фильтр D: больше — меньше задержка, но больше шума на моторах" },
            { "simplified_gyro_filter", kEnum, kMaster, kGroupFilters, 0, 1, 1, kTable, "", OFF_ON, 2,
              "ползунок фильтра гироскопа: ON — срез ФНЧ из модели × множитель" },
            { "simplified_gyro_filter_multiplier", kInt, kMaster, kGroupFilters, 10, 200, 100, kTable, "%", nullptr, 0,
              "фильтр гироскопа: больше — меньше задержка, но вибрации проходят в PID" },
            { "iterm_relax", kEnum, kPid, kGroupPid, 0, 4, 0, kTune, "", ITERM_RELAX, 5,
              "оси, на которых I ждёт, пока уставка резко меняется (нет отскока после флипа); _INC — только рост" },
            { "iterm_relax_type", kEnum, kPid, kGroupPid, 0, 1, 1, kTable, "", ITERM_RELAX_TYPES, 2,
              "SETPOINT — I копится медленнее; GYRO — I к сглаженной уставке" },
            { "iterm_relax_cutoff", kInt, kPid, kGroupPid, 1, 50, 0, kTune, "Гц", nullptr, 0,
              "сглаживание уставки для relax: меньше — дольше ждёт" },
            { "iterm_relax_error", kEnum, kPid, kGroupPid, 0, 1, 1, kTable, "", OFF_ON, 2,
              "наш: большая ошибка разгона к новой уставке (флип) не копится в I; без движения стика — копится" },
            { "iterm_rotation", kEnum, kPid, kGroupPid, 0, 1, 0, kTable, "", OFF_ON, 2,
              "I поворачивается вместе с рамой (пируэты: крен переходит в тангаж)" },
            { "iterm_windup", kInt, kPid, kGroupPid, 30, 100, 0, kTune, "%", nullptr, 0,
              "моторы разошлись больше — I копится слабее; 100 — выкл" },
            { "iterm_limit", kInt, kPid, kGroupPid, 0, 500, 0, kTune, "BF", nullptr, 0,
              "предел I (1000 — весь ход моторов)" },
            { "pidsum_limit", kInt, kPid, kGroupPid, 100, 1000, 0, kTune, "BF", nullptr, 0,
              "предел суммы PID крена и тангажа (1000 — весь ход моторов)" },
            { "pidsum_limit_yaw", kInt, kPid, kGroupPid, 100, 1000, 0, kTune, "BF", nullptr, 0,
              "предел суммы PID рысканья (1000 — весь ход моторов)" },
            { "anti_gravity_gain", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "", nullptr, 0,
              "рывок газом — I сильнее, нос не клюёт: на полном рывке в 1 + gain/10 раз" },
            { "anti_gravity_cutoff_hz", kInt, kPid, kGroupPid, 2, 50, 0, kTune, "Гц", nullptr, 0,
              "сглаживание скорости газа для anti-gravity: меньше — пик ниже, но дольше" },
            { "anti_gravity_p_gain", kInt, kPid, kGroupPid, 0, 250, 0, kTune, "%", nullptr, 0,
              "рывок газом — P крена и тангажа сильнее: при 100 — на 50 % на полном рывке" },
            { "throttle_boost", kInt, kPid, kGroupPid, 0, 100, 0, kTune, "x0.1", nullptr, 0,
              "рывок газа со стика усиливается в 1 + boost/10 раз: моторы догоняют стик раньше" },
            { "throttle_boost_cutoff", kInt, kPid, kGroupPid, 5, 50, 15, kTable, "Гц", nullptr, 0,
              "что считать рывком газа для throttle_boost: газ минус его ФНЧ на этой частоте" },
            { "tpa_mode", kEnum, kPid, kGroupPid, 0, 2, 0, kTune, "", TPA_MODES, 3,
              "поправка по газу: PD, D — как в BF (tpa_rate, tpa_breakpoint), MODEL — из модели на P и D" },
            { "tpa_rate", kInt, kPid, kGroupPid, 0, 100, 65, kTable, "%", nullptr, 0,
              "PD, D: насколько слабее на полном газе (выше tpa_breakpoint — линейно)" },
            { "tpa_breakpoint", kInt, kPid, kGroupPid, 750, 2250, 1350, kTable, "мкс", nullptr, 0,
              "PD, D: газ, выше которого работает TPA" },
            { "tpa_low_rate", kInt, kPid, kGroupPid, -128, 100, 0, kTune, "%", nullptr, 0,
              "насколько слабее PD (D) на нуле газа; меньше 0 — сильнее" },
            { "tpa_low_breakpoint", kInt, kPid, kGroupPid, 750, 2250, 1050, kTable, "мкс", nullptr, 0,
              "газ, ниже которого работает tpa_low_rate" },
            { "tpa_low_always", kEnum, kPid, kGroupPid, 0, 1, 0, kTable, "", OFF_ON, 2,
              "OFF — tpa_low только до первого подъёма газа выше tpa_low_breakpoint после ARM; ON — всегда" },
            { "feedforward_transition", kInt, kPid, kGroupPid, 0, 100, 0, kTable, "%", nullptr, 0,
              "ближе к центру стика, чем столько, упреждение слабее (плавнее у центра); 0 — выкл" },
            { "feedforward_averaging", kEnum, kPid, kGroupPid, 0, 3, 0, kTable, "", FF_AVERAGING, 4,
              "скорость стика для упреждения — средняя за 2–4 кадра приёмника (ровнее, но позже)" },
            { "feedforward_smooth_factor", kInt, kPid, kGroupPid, 0, 95, 0, kTune, "%", nullptr, 0,
              "сглаживание упреждения от кадра к кадру: больше — ровнее, но позже" },
            { "feedforward_jitter_factor", kInt, kPid, kGroupPid, 0, 20, 0, kTune, "", nullptr, 0,
              "стик за кадр сдвинулся меньше (500 — полстика) — упреждение слабее: нет дрожи от пальца" },
            { "feedforward_boost", kInt, kPid, kGroupPid, 0, 50, 0, kTune, "", nullptr, 0,
              "добавка по ускорению стика: на рывке стиком моторы раньше берут разгон" },
            { "feedforward_max_rate_limit", kInt, kPid, kGroupPid, 0, 150, 0, kTune, "%", nullptr, 0,
              "уставка у такой доли наибольшего расхода — упреждение гаснет: нет перелёта на флипе; 0 — выкл" },
            { "yaw_lowpass_hz", kInt, kPid, kGroupFilters, 0, 500, 0, kTune, "Гц", nullptr, 0,
              "ФНЧ выхода PID рысканья: меньше — тише моторы, но рысканье мягче; 0 — без фильтра" },
            { "gyro_hardware_lpf", kEnum, kMaster, kGroupFilters, 0, 3, 0, kTable, "", HARDWARE_LPF, 4,
              "фильтр в самом чипе гироскопа: NORMAL проверен, остальные шире — меньше задержка, больше шума; после перезапуска" },
            { "gyro_lpf1_type", kEnum, kMaster, kGroupFilters, 0, 3, 0, kTune, "", LPF_TYPES, 4,
              "тип 1-го ФНЧ гироскопа: PT1 мягкий, PT2/PT3 круче срезают шум, BIQUAD — резче всех, но задержка больше" },
            { "gyro_lpf1_static_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "срез 1-го ФНЧ гироскопа: ниже — тише моторы, но больше задержка; 0 — выключен" },
            { "gyro_lpf1_dyn_min_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "динамический ФНЧ гироскопа: срез на холостых (растёт с газом до max); 0 — срез постоянный" },
            { "gyro_lpf1_dyn_max_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "динамический ФНЧ гироскопа: срез на полном газе" },
            { "gyro_lpf1_dyn_expo", kInt, kMaster, kGroupFilters, 0, 10, 5, kTable, "", nullptr, 0,
              "изгиб кривой «срез от газа»: больше — срез растёт раньше" },
            { "gyro_lpf2_type", kEnum, kMaster, kGroupFilters, 0, 3, 0, kTable, "", LPF_TYPES, 4,
              "тип 2-го ФНЧ гироскопа" },
            { "gyro_lpf2_static_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "срез 2-го ФНЧ гироскопа; 0 — выключен" },
            { "gyro_notch1_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор 1 гироскопа: центр (резонанс рамы); 0 — выключен" },
            { "gyro_notch1_cutoff", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор 1: нижний край полосы (ближе к центру — уже)" },
            { "gyro_notch2_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор 2 гироскопа: центр; 0 — выключен" },
            { "gyro_notch2_cutoff", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор 2: нижний край полосы" },
            { "dterm_lpf1_type", kEnum, kPid, kGroupFilters, 0, 3, 0, kTable, "", LPF_TYPES, 4,
              "тип 1-го ФНЧ D" },
            { "dterm_lpf1_static_hz", kInt, kPid, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "срез 1-го ФНЧ D: ниже — моторы холоднее, но D запаздывает; 0 — выключен" },
            { "dterm_lpf1_dyn_min_hz", kInt, kPid, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "динамический ФНЧ D: срез на холостых; 0 — срез постоянный" },
            { "dterm_lpf1_dyn_max_hz", kInt, kPid, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "динамический ФНЧ D: срез на полном газе" },
            { "dterm_lpf2_static_hz", kInt, kPid, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "срез 2-го ФНЧ D; 0 — выключен" },
            { "dterm_lpf1_dyn_expo", kInt, kPid, kGroupFilters, 0, 10, 5, kTable, "", nullptr, 0,
              "изгиб кривой «срез D от газа»" },
            { "dterm_lpf2_type", kEnum, kPid, kGroupFilters, 0, 3, 0, kTable, "", LPF_TYPES, 4,
              "тип 2-го ФНЧ D" },
            { "dterm_notch_hz", kInt, kPid, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор D: центр; 0 — выключен" },
            { "dterm_notch_cutoff", kInt, kPid, kGroupFilters, 0, 1000, 0, kTable, "Гц", nullptr, 0,
              "режектор D: нижний край полосы" },
            { "dyn_notch_count", kInt, kMaster, kGroupFilters, 0, DYN_NOTCH_MAX, 1, kTable, "", nullptr, 0,
              "динамический режектор: сколько режекторов на ось едут за пиками спектра гироскопа; 0 — выключен (1 и Q 500 — как BF советует при RPM-фильтре)" },
            { "dyn_notch_q", kInt, kMaster, kGroupFilters, 1, 1000, 500, kTable, "", nullptr, 0,
              "динамический режектор: добротность ×100 — больше — уже вырез, меньше задержка" },
            { "dyn_notch_min_hz", kInt, kMaster, kGroupFilters, 20, 250, 100, kTable, "Гц", nullptr, 0,
              "динамический режектор: ниже не опускается (у полосы контура съел бы запас по фазе)" },
            { "dyn_notch_max_hz", kInt, kMaster, kGroupFilters, 200, 1000, 600, kTable, "Гц", nullptr, 0,
              "динамический режектор: верх полосы поиска пиков (не выше половины цикла)" },
            { "rpm_filter_harmonics", kInt, kMaster, kGroupFilters, 0, RPM_HARMONICS_MAX, 3, kTable, "", nullptr, 0,
              "RPM-фильтр: гармоник оборотов на каждый мотор (1×, 2×, проход лопастей); 0 — выключен" },
            { "rpm_filter_weights", kText, kMaster, kGroupFilters, 0, 11, 0, kTable, "%", nullptr, 0,
              "RPM-фильтр: глубина режектора каждой гармоники, три числа 0..100 через запятую" },
            { "rpm_filter_q", kInt, kMaster, kGroupFilters, 250, 3000, 0, kTune, "", nullptr, 0,
              "RPM-фильтр: добротность ×100 — больше — уже вырез и меньше задержка, но нужны точные обороты" },
            { "rpm_filter_min_hz", kInt, kMaster, kGroupFilters, 30, 200, 0, kTune, "Гц", nullptr, 0,
              "RPM-фильтр: ниже режектор не работает (у полосы контура съел бы запас по фазе)" },
            { "rpm_filter_fade_range_hz", kInt, kMaster, kGroupFilters, 0, 1000, 0, kTune, "Гц", nullptr, 0,
              "RPM-фильтр: над min режектор включается плавно на этой полосе; 0 — сразу" },
            { "rpm_filter_lpf_hz", kInt, kMaster, kGroupFilters, 100, 500, 150, kTable, "Гц", nullptr, 0,
              "RPM-фильтр: сглаживание оборотов (ФНЧ) — меньше — ровнее, но режектор отстаёт на разгоне" },
            { "use_integrated_yaw", kEnum, kPid, kGroupPid, 0, 1, 0, kTable, "", OFF_ON, 2,
              "рысканье через интеграл суммы PID — для больших винтов; PID рысканья из модели пересчитываются" },
            { "integrated_yaw_relax", kInt, kPid, kGroupPid, 0, 255, 200, kTable, "", nullptr, 0,
              "утечка интеграла рысканья (use_integrated_yaw): больше — меньше «отскок» после пируэта" },
            { "abs_control_gain", kInt, kPid, kGroupPid, 0, 20, 0, kTable, "°/с на °", nullptr, 0,
              "ACRO: угол, потерянный от порыва, возвращается (не «уплывает»); 0 — выкл" },
            { "abs_control_limit", kInt, kPid, kGroupPid, 10, 255, 90, kTable, "°/с", nullptr, 0,
              "предел поправки absolute control" },
            { "abs_control_error_limit", kInt, kPid, kGroupPid, 1, 45, 20, kTable, "°", nullptr, 0,
              "предел накопленной ошибки угла absolute control" },
            { "abs_control_cutoff", kInt, kPid, kGroupPid, 1, 45, 11, kTable, "Гц", nullptr, 0,
              "absolute control: ФНЧ уставки — отставание рамы от быстрого стика не копится" },
            { "thrust_linear", kInt, kPid, kGroupMotors, 0, 150, 0, kTune, "%", nullptr, 0,
              "линеаризация тяги: малый газ отвечает так же резко, как большой (у мелких винтов больше)" },
            { "motor_output_limit", kInt, kPid, kGroupMotors, 1, 100, 100, kTable, "%", nullptr, 0,
              "предел хода моторов выше холостых: батарея 6S на моторах под 4S — 66" },
            { "mixer_type", kEnum, kMaster, kGroupMotors, 0, 3, 0, kTable, "", MIXER_TYPES, 4,
              "смеситель на упоре: LEGACY — урезать команды, LINEAR — газ в середину, DYNAMIC — смесь, EZLANDING — мягкая посадка" },
            { "ez_landing_threshold", kInt, kPid, kGroupMotors, 0, 200, 25, kTable, "%", nullptr, 0,
              "EZLANDING: стик (газ или крен/тангаж/рысканье) дальше — ход моторов полный" },
            { "ez_landing_limit", kInt, kPid, kGroupMotors, 0, 75, 15, kTable, "%", nullptr, 0,
              "EZLANDING: наибольшая разница моторов при стиках в нуле — у земли коптер не подпрыгивает" },
            { "ez_landing_speed", kInt, kPid, kGroupMotors, 0, 250, 50, kTable, "x0.1 м/с", nullptr, 0,
              "EZLANDING: быстрее по GPS — ограничения нет (0 — только по стикам)" },
            { "dyn_idle_min_rpm", kInt, kPid, kGroupMotors, 0, 200, 0, kTable, "x100 об/мин", nullptr, 0,
              "dynamic idle: самый медленный мотор не ниже (нужен двунаправленный DShot); 0 — выключен" },
            { "dyn_idle_p_gain", kInt, kPid, kGroupMotors, 1, 250, 50, kTable, "", nullptr, 0,
              "dynamic idle: P — как резко поднимать холостые при провале оборотов" },
            { "dyn_idle_i_gain", kInt, kPid, kGroupMotors, 1, 250, 50, kTable, "", nullptr, 0,
              "dynamic idle: I — держать обороты на спуске и в кувырке" },
            { "dyn_idle_d_gain", kInt, kPid, kGroupMotors, 0, 250, 50, kTable, "", nullptr, 0,
              "dynamic idle: D — встречать провал оборотов заранее, по его скорости" },
            { "dyn_idle_max_increase", kInt, kPid, kGroupMotors, 10, 255, 150, kTable, "x0.1 %", nullptr, 0,
              "dynamic idle: насколько можно поднять холостые в полёте" },
            { "dyn_idle_start_increase", kInt, kPid, kGroupMotors, 10, 255, 50, kTable, "x0.1 %", nullptr, 0,
              "dynamic idle: предел до airmode (на земле газ ещё не поднимали) — коптер не прыгает" },
            { "launch_control_mode", kEnum, kPid, kGroupPid, 0, 2, 0, kTable, "", LAUNCH_MODES, 3,
              "LAUNCH CONTROL: NORMAL — стики всех осей, I тангажа; PITCHONLY — только нос вниз задними моторами; FULL — I всех осей" },
            { "launch_trigger_allow_reset", kEnum, kPid, kGroupPid, 0, 1, 1, kTable, "", OFF_ON, 2,
              "LAUNCH CONTROL: после старта газ вниз на земле — снова ждать рывка (без DISARM)" },
            { "launch_trigger_throttle_percent", kInt, kPid, kGroupPid, 0, 90, 20, kTable, "%", nullptr, 0,
              "LAUNCH CONTROL: газ выше — старт" },
            { "launch_angle_limit", kInt, kPid, kGroupPid, 0, 80, 0, kTable, "°", nullptr, 0,
              "LAUNCH CONTROL: наклон носом вниз не больше (0 — без предела)" },
            { "launch_control_gain", kInt, kPid, kGroupPid, 0, 200, 40, kTable, "BF", nullptr, 0,
              "LAUNCH CONTROL: I, которым рама держит наклон на земле" },
            { "rateprofile_name", kText, kRate, kGroupRates, 0, 8, 0, kTable, "", nullptr, 0, "имя профиля расходов" },
            { "roll_rc_rate", kInt, kRate, kGroupRates, 1, 255, 0, kTune, "x10 °/с", nullptr, 0, "расход крена у центра стика" },
            { "pitch_rc_rate", kInt, kRate, kGroupRates, 1, 255, 0, kTune, "x10 °/с", nullptr, 0, "расход тангажа у центра стика" },
            { "yaw_rc_rate", kInt, kRate, kGroupRates, 1, 255, 0, kTune, "x10 °/с", nullptr, 0, "расход рысканья у центра стика" },
            { "roll_expo", kInt, kRate, kGroupRates, 0, 100, 0, kTune, "%", nullptr, 0, "экспо крена: мягче у центра" },
            { "pitch_expo", kInt, kRate, kGroupRates, 0, 100, 0, kTune, "%", nullptr, 0, "экспо тангажа: мягче у центра" },
            { "yaw_expo", kInt, kRate, kGroupRates, 0, 100, 0, kTune, "%", nullptr, 0, "экспо рысканья: мягче у центра" },
            { "roll_srate", kInt, kRate, kGroupRates, 0, 255, 0, kTune, "x10 °/с", nullptr, 0, "наибольший расход крена (стик до упора)" },
            { "pitch_srate", kInt, kRate, kGroupRates, 0, 255, 0, kTune, "x10 °/с", nullptr, 0, "наибольший расход тангажа (стик до упора)" },
            { "yaw_srate", kInt, kRate, kGroupRates, 0, 255, 0, kTune, "x10 °/с", nullptr, 0, "наибольший расход рысканья (стик до упора)" },
            { "rates_type", kEnum, kRate, kGroupRates, 0, 4, 3, kTable, "", RATES_TYPES, 5,
              "формула расходов: как читать rc_rate / srate / expo (ACTUAL — центр и максимум в °/с)" },
            { "quickrates_rc_expo", kEnum, kRate, kGroupRates, 0, 1, 0, kTable, "", OFF_ON, 2,
              "QUICK: экспо на сам стик (как у BETAFLIGHT), а не на прибавку к краю" },
            { "roll_rate_limit", kInt, kRate, kGroupRates, 200, 1998, 1998, kTable, "°/с", nullptr, 0, "потолок расхода крена при любой формуле" },
            { "pitch_rate_limit", kInt, kRate, kGroupRates, 200, 1998, 1998, kTable, "°/с", nullptr, 0, "потолок расхода тангажа при любой формуле" },
            { "yaw_rate_limit", kInt, kRate, kGroupRates, 200, 1998, 1998, kTable, "°/с", nullptr, 0, "потолок расхода рысканья при любой формуле" },
            { "fpv_mix_degrees", kInt, kMaster, kGroupRates, 0, 90, 0, kTable, "°", nullptr, 0,
              "наклон камеры для режима FPV ANGLE MIX: крен и рысканье — вокруг осей камеры (0 — режим не действует)" },
            { "thr_mid", kInt, kRate, kGroupRates, 0, 100, 50, kTable, "%", nullptr, 0, "кривая газа: точка излома (обычно газ висения)" },
            { "thr_expo", kInt, kRate, kGroupRates, 0, 100, 0, kTable, "%", nullptr, 0, "кривая газа: плоскость у thr_mid — точнее висение" },
            { "throttle_limit_type", kEnum, kRate, kGroupRates, 0, 2, 0, kTable, "", THROTTLE_LIMIT_TYPES, 3,
              "предел газа: SCALE — весь ход сжат, CLIP — верх срезан" },
            { "throttle_limit_percent", kInt, kRate, kGroupRates, 25, 100, 100, kTable, "%", nullptr, 0,
              "предел газа (обучение, мощная батарея на мелком коптере)" },
            { "serialrx_provider", kEnum, kMaster, kGroupRx, 0, 7, 0, kTable, "", RX_PROVIDERS, 8,
              "протокол приёмника: IBUS — FlySky, SBUS — FrSky и др., CRSF — ExpressLRS, Crossfire, GHST — ImmersionRC Ghost, FPORT — FrSky F.Port, SPEK1024/SPEK2048 — спутник Spektrum DSM2/DSMX, SRXL2 — Spektrum двусторонний (SPM4651T)" },
            { "serialrx_inverted", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ON — обратная полярность линии приёмника: SBUS/FPort с неинвертированной площадки (R-XSR, XM+), CRSF через инвертор" },
            { "serialrx_halfduplex", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ON — приёмник одним проводом на ножке TX порта (FPort с телеметрией, часть CRSF); OFF — на RX" },
            { "spektrum_sat_bind", kInt, kMaster, kGroupRx, 0, 10, 0, kTable, "", nullptr, 0,
              "привязка Spektrum при включении питания: импульсов спутнику (3 — DSM2 22 мс, 5 — DSM2 11 мс, 7 — DSMX 22 мс, 9 — DSMX 11 мс); у SRXL2 любое > 0 — команда приёмнику; 0 — нет" },
            { "spektrum_sat_bind_autoreset", kEnum, kMaster, kGroupRx, 0, 1, 1, kTable, "", OFF_ON, 2,
              "ON — после привязки spektrum_sat_bind сам становится 0 (иначе привязка при каждом включении)" },
            { "srxl2_unit_id", kInt, kMaster, kGroupRx, 0, 15, 1, kTable, "", nullptr, 0,
              "SRXL2: номер полётника на шине (адрес 0x30 + номер), если устройств Spektrum несколько" },
            { "srxl2_baud_fast", kEnum, kMaster, kGroupRx, 0, 1, 1, kTable, "", OFF_ON, 2,
              "SRXL2: ON — разрешить 400000 бод после знакомства (если приёмник умеет), OFF — всегда 115200" },
            { "rx_min_usec", kInt, kMaster, kGroupRx, 750, 2250, 885, kTable, "мкс", nullptr, 0,
              "импульс короче — ошибка канала (стик — потеря связи, AUX — держится прежнее)" },
            { "rx_max_usec", kInt, kMaster, kGroupRx, 750, 2250, 2115, kTable, "мкс", nullptr, 0,
              "импульс длиннее — ошибка канала (стик — потеря связи, AUX — держится прежнее)" },
            { "rssi_channel", kInt, kMaster, kGroupRx, 0, 18, 0, kTable, "", nullptr, 0,
              "канал, в котором приёмник шлёт RSSI (0 — нет: RSSI от протокола или по битым кадрам)" },
            { "rssi_scale", kInt, kMaster, kGroupRx, 1, 255, 100, kTable, "%", nullptr, 0,
              "RSSI из канала: множитель" },
            { "rssi_offset", kInt, kMaster, kGroupRx, -100, 100, 0, kTable, "%", nullptr, 0,
              "RSSI из канала: сдвиг" },
            { "rssi_invert", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "RSSI из канала наоборот (100 − значение)" },
            { "rssi_src_frame_errors", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "RSSI по доле битых кадров — для приёмников без RSSI (SBUS, iBUS)" },
            { "copter_build", kEnum, kMaster, kGroupCopter, 0, static_cast<float>(BUILD_COUNT - 1), 0, kTable, "", BUILD_IDS.ids,
              BUILD_COUNT, "сборка из каталога — основа описания коптера" },
            { "copter_mass_g", kInt, kMaster, kGroupCopter, 0, 30000, 0, kBuild, "г", nullptr, 0,
              "взлётная масса с батареей (0 — оценка по размеру)" },
            { "copter_wheelbase_mm", kInt, kMaster, kGroupCopter, 30, 2000, 0, kBuild, "мм", nullptr, 0,
              "рама: между осями противоположных моторов" },
            { "prop_diameter_in", kFloat, kMaster, kGroupCopter, 0.5f, 40, 0, kBuild, "дюйм", nullptr, 0, "диаметр винта" },
            { "prop_pitch_in", kFloat, kMaster, kGroupCopter, 0.3f, 30, 0, kBuild, "дюйм", nullptr, 0, "шаг винта" },
            { "prop_blades", kInt, kMaster, kGroupCopter, 2, 8, 0, kBuild, "", nullptr, 0, "лопастей у винта" },
            { "motor_stator_mm", kFloat, kMaster, kGroupCopter, 3, 120, 0, kBuild, "мм", nullptr, 0,
              "ширина статора мотора (2207 — 22)" },
            { "motor_height_mm", kFloat, kMaster, kGroupCopter, 0.5f, 60, 0, kBuild, "мм", nullptr, 0,
              "высота статора мотора (2207 — 7)" },
            { "motor_kv", kInt, kMaster, kGroupCopter, 50, 80000, 0, kBuild, "об/мин/В", nullptr, 0, "KV мотора" },
            { "battery_cells", kInt, kMaster, kGroupCopter, 1, 14, 0, kBuild, "S", nullptr, 0, "банок в батарее" },
            { "battery_mah", kInt, kMaster, kGroupCopter, 50, 50000, 0, kBuild, "мА·ч", nullptr, 0, "ёмкость батареи" },
            { "props_out", kEnum, kMaster, kGroupCopter, 0, 1, 0, kBuild, "", OFF_ON, 2,
              "пропеллеры наружу: все моторы крутятся наоборот" },
            { "battery_chemistry", kEnum, kMaster, kGroupCopter, 0, 2, 0, kBuild, "", CHEMISTRIES, 3,
              "химия батареи: пороги банки и напряжение под нагрузкой для модели тяги" },
            { "esc_current_a", kInt, kMaster, kGroupCopter, 0, 500, 0, kTable, "А", nullptr, 0,
              "регулятор: длительный ток на мотор; выше дольше esc_overload_time — ESC OVERLOAD (0 — не следить)" },
            { "esc_burst_current_a", kInt, kMaster, kGroupCopter, 0, 600, 0, kTable, "А", nullptr, 0,
              "регулятор: пиковый ток на мотор, выше — ESC OVERLOAD сразу (0 — 1.25 × длительного)" },
            { "esc_overload_time", kInt, kMaster, kGroupPower, 1, 600, 50, kTable, "0.1 с", nullptr, 0,
              "сколько можно выше длительного тока регулятора или C батареи до предупреждения" },
            { "battery_c_rating", kInt, kMaster, kGroupCopter, 0, 300, 0, kTable, "C", nullptr, 0,
              "батарея: длительная токоотдача; ток выше C × ёмкость — BATT OVERLOAD (0 — не следить)" },
            { "current_limit_a", kInt, kMaster, kGroupPower, 0, 500, 0, kTable, "А", nullptr, 0,
              "ограничение общего тока: выше — потолок моторов плавно ниже, CURRENT LIMIT (0 — нет)" },
            { "vbat_min_cell_voltage", kInt, kMaster, kGroupPower, 100, 500, 0, kBattery, "x0.01 В", nullptr, 0,
              "банка ниже — батарея пуста: тревога CRITICAL" },
            { "vbat_warning_cell_voltage", kInt, kMaster, kGroupPower, 100, 500, 0, kBattery, "x0.01 В", nullptr, 0,
              "банка ниже — пора домой: тревога WARNING; ниже без нагрузки — не армить" },
            { "vbat_max_cell_voltage", kInt, kMaster, kGroupPower, 100, 500, 0, kBattery, "x0.01 В", nullptr, 0,
              "полная банка (для остатка в процентах без датчика тока)" },
            { "vbat_scale", kInt, kMaster, kGroupPower, 0, 255, 110, kTable, "", nullptr, 0,
              "делитель батареи на плате x10 (110 — 1:11)" },
            { "current_meter", kEnum, kMaster, kGroupPower, 0, 4, 0, kTable, "", CURRENT_METERS, 5,
              "датчик тока: ADC — площадка CUR регулятора, ESC — сумма по проводу телеметрии регуляторов (serial_esc_uart); VIRTUAL и MSP пока не действуют" },
            { "ibata_scale", kInt, kMaster, kGroupPower, -16000, 16000, 400, kTable, "x0.1 мВ/А", nullptr, 0,
              "датчик тока: мВ на ампер x10 (у BLS 100A — 100)" },
            { "ibata_offset", kInt, kMaster, kGroupPower, -32000, 32000, 0, kTable, "мВ", nullptr, 0,
              "датчик тока: напряжение при нуле ампер" },
            { "vbat_full_cell_voltage", kInt, kMaster, kGroupPower, 100, 500, 0, kBattery, "x0.01 В", nullptr, 0,
              "банка выше при подключении — батарея полная (иначе предупреждение «не полная»)" },
            { "vbat_hysteresis", kInt, kMaster, kGroupPower, 0, 250, 1, kTable, "x0.01 В", nullptr, 0,
              "тревога — когда напряжение ниже порога на столько (на всю батарею)" },
            { "vbat_detect_cell_voltage", kInt, kMaster, kGroupPower, 0, 2000, 300, kTable, "x0.01 В", nullptr, 0,
              "ниже (и не похоже на 2S и больше) — батареи нет, питание от USB" },
            { "force_battery_cell_count", kInt, kMaster, kGroupPower, 0, 24, 0, kTable, "S", nullptr, 0,
              "банок в батарее; 0 — из описания коптера (battery_cells), не угадывать" },
            { "vbat_divider", kInt, kMaster, kGroupPower, 1, 255, 10, kTable, "", nullptr, 0,
              "делитель напряжения: вольты = мВ пина x vbat_scale / (1000 x vbat_divider x vbat_multiplier)" },
            { "vbat_multiplier", kInt, kMaster, kGroupPower, 1, 255, 1, kTable, "", nullptr, 0,
              "второй делитель напряжения (см. vbat_divider)" },
            { "battery_meter", kEnum, kMaster, kGroupPower, 0, 2, 1, kTable, "", VOLTAGE_METERS, 3,
              "напряжение батареи: ADC — делитель платы, ESC — среднее по проводу телеметрии регуляторов (serial_esc_uart)" },
            { "bat_capacity", kInt, kMaster, kGroupPower, 0, 20000, 0, kTable, "мА·ч", nullptr, 0,
              "ёмкость для остатка и тревоги по расходу; 0 — из описания коптера (battery_mah)" },
            { "use_vbat_alerts", kEnum, kMaster, kGroupPower, 0, 1, 1, kTable, "", OFF_ON, 2,
              "пищать и показывать тревогу батареи" },
            { "use_cbat_alerts", kEnum, kMaster, kGroupPower, 0, 1, 0, kTable, "", OFF_ON, 2,
              "тревога и по израсходованным мА·ч (нужен датчик тока)" },
            { "cbat_alert_percent", kInt, kMaster, kGroupPower, 0, 100, 10, kTable, "%", nullptr, 0,
              "осталось столько ёмкости — WARNING, ноль — CRITICAL" },
            { "vbat_cutoff_percent", kInt, kMaster, kGroupPower, 0, 100, 100, kTable, "%", nullptr, 0,
              "с первого CRITICAL газ за 10 с ограничивается до этой доли; 100 — нет" },
            { "vbat_display_lpf_period", kInt, kMaster, kGroupPower, 1, 255, 30, kTable, "x0.1 с", nullptr, 0,
              "сглаживание показа и тревог напряжения (ФНЧ 10/период Гц)" },
            { "vbat_sag_lpf_period", kInt, kMaster, kGroupPower, 1, 255, 2, kTable, "x0.1 с", nullptr, 0,
              "сглаживание напряжения для компенсации просадки (ФНЧ 10/период Гц)" },
            { "ibat_lpf_period", kInt, kMaster, kGroupPower, 1, 255, 10, kTable, "x0.1 с", nullptr, 0,
              "сглаживание тока (ФНЧ 10/период Гц)" },
            { "vbat_duration_for_warning", kInt, kMaster, kGroupPower, 0, 150, 20, kTable, "x0.1 с", nullptr, 0,
              "столько ниже порога — WARNING (провал под газом — не тревога; у BF 0)" },
            { "vbat_duration_for_critical", kInt, kMaster, kGroupPower, 0, 150, 20, kTable, "x0.1 с", nullptr, 0,
              "столько ниже минимума — CRITICAL (у BF 0)" },
            { "vtx_protocol", kEnum, kMaster, kGroupVtx, 0, 3, 3, kTable, "", VTX_PROTOCOLS, 4,
              "провод управления видеопередатчиком: AUTO — найти SmartAudio или Tramp" },
            { "vtx_band", kInt, kMaster, kGroupVtx, 0, VTX_BANDS, 5, kTable, "", nullptr, 0,
              "полоса: 1 A, 2 B, 3 E, 4 F, 5 R, 6 L, 7 X, 8 V, 9 G, 10 S; 0 — частота числом (vtx_freq)" },
            { "vtx_channel", kInt, kMaster, kGroupVtx, 1, VTX_CHANNELS, 1, kTable, "", nullptr, 0, "канал полосы 1-8" },
            { "vtx_freq", kInt, kMaster, kGroupVtx, 0, 6200, 0, kTable, "МГц", nullptr, 0,
              "частота при vtx_band = 0 (0 — не трогать)" },
            { "vtx_power", kInt, kMaster, kGroupVtx, 1, VtxController::MAX_LEVELS, 1, kTable, "", nullptr, 0,
              "уровень мощности: 1 — самый слабый (таблица — от передатчика, vtx_info)" },
            { "vtx_max_power_mw", kInt, kMaster, kGroupVtx, 0, 10000, 0, kTable, "мВт", nullptr, 0,
              "потолок мощности: выше не уйдёт ни с тумблера, ни кнопкой на передатчике (0 — без потолка)" },
            { "vtx_low_power_disarm", kEnum, kMaster, kGroupVtx, 0, 2, 0, kTable, "", LOW_POWER_DISARM, 3,
              "без ARM — самый слабый уровень: ON — всегда, UNTIL_FIRST_ARM — до первого ARM" },
            { "gps_minimum_sats", kInt, kMaster, kGroupGps, 4, 50, 8, kTable, "", nullptr, 0,
              "дом ставится при ARM, если спутников не меньше" },
            { "gps_spoof_detect", kEnum, kMaster, kGroupGps, 0, 1, 1, kTable, "", OFF_ON, 2,
              "подмена GPS (скачок, увод против акселерометра, ветер, высота против барометра, флаг приёмника) — GPS выключен из навигации до посадки, GPS SPOOF" },
            { "deadreck_max_s", kInt, kMaster, kGroupGps, 0, 600, 120, kTable, "с", nullptr, 0,
              "GPS подменили или заглушили на пути домой — лететь домой вслепую (наклон, ветер, компас, барометр) не дольше, потом посадка; 0 — сесть на месте" },
            { "rth_breadcrumbs", kEnum, kMaster, kGroupGps, 0, 1, 1, kTable, "", OFF_ON, 2,
              "возврат по своему следу: коптер ниже, чем летал на последних rth_path_m метрах (залетел под кроны, во двор), — сначала назад тем же путём, потом вверх и домой; у дома снижение только над точкой взлёта" },
            { "rth_path_m", kInt, kMaster, kGroupGps, 0, 1000, 100, kTable, "м", nullptr, 0,
              "сколько метров пути помнить для высоты возврата: не ниже наибольшей высоты на них + gps_rescue_initial_climb; 0 — выключено" },
            { "rth_energy_margin", kInt, kMaster, kGroupGps, 0, 50, 5, kTable, "%", nullptr, 0,
              "запас до возврата (как в INAV): столько % bat_capacity должно остаться после посадки дома; меньше — RTH NOW на OSD и в пульте" },
            { "crsf_telemetry", kEnum, kMaster, kGroupRx, 0, 1, 1, kTable, "", OFF_ON, 2,
              "телеметрия в пульт по CRSF и GHST: батарея, GPS, ориентация, режим; без неё нет и настройки с пульта (MSP)" },
            { "report_cell_voltage", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ON — в телеметрию GHST идёт напряжение ячейки (среднее), а не всей батареи" },
            { "tlm_protocol", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", TLM_PROTOCOLS, 2,
              "телеметрия на serial_tlm_uart: SMARTPORT — FrSky S.Port (X8R, R-XSR, XM+), IBUS — вход SENS FlySky (FS-iA6B, FS-X6B); в serial — бит 32 или 4096" },
            { "tlm_inverted", kEnum, kMaster, kGroupRx, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ON — обратная полярность линии: неинвертированный S.Port (площадка «uninverted» приёмника); на F405 SmartPort только так — инверсии в UART нет" },
            { "esc_sensor_halfduplex", kEnum, kMaster, ParamGroup::PORTS, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ON — провод телеметрии регуляторов на ножку TX порта serial_esc_uart (полудуплекс), OFF — на RX" },
            { "esc_sensor_current_offset", kInt, kMaster, ParamGroup::PORTS, 0, 16000, 0, kTable, "мА", nullptr, 0,
              "добавка к общему току по телеметрии регуляторов: камера, VTX и плата, которых регуляторы не видят" },
            { "mavlink_baud", kEnum, kMaster, ParamGroup::PORTS, 0, 7, 3, kTable, "бод", MAVLINK_BAUDS, 8,
              "скорость UART MAVLink: SiK-модем — 57600 (как его SERIAL_SPEED), Bluetooth HC-05 — 9600/38400/115200, ESP8266/ESP32-мост — 115200 и выше" },
            { "blackbox_device", kEnum, kMaster, kGroupBlackbox, 0, 3, 2, kTable, "", BLACKBOX_DEVICES, 4,
              "куда писать чёрный ящик: SPIFLASH — флеш платы (F405), SDCARD — файл BLACKBOX.BIN на карте (H743), NONE — не писать" },
            { "blackbox_mode", kEnum, kMaster, kGroupBlackbox, 0, 2, 0, kTable, "", BLACKBOX_MODES, 3,
              "когда писать: NORMAL — пока ARM, MOTOR_TEST — пока крутятся моторы, ALWAYS — всегда" },
            { "blackbox_sample_rate", kEnum, kMaster, kGroupBlackbox, 0, 5, 0, kTable, "", BLACKBOX_RATES, 6,
              "гироскоп, PID и моторы — каждый какой цикл (1/1 — каждый: шум виден до половины частоты цикла)" },
            { "debug_mode", kEnum, kMaster, kGroupBlackbox, 0, 11, 0, kTable, "", DEBUG_MODES, 12,
              "что писать в debug[0..7] ящика каждый цикл, как в BF: GYRO_SCALED — гироскоп до фильтров, RPM_FILTER — частоты режекторов по оборотам, FFT_FREQ — пики динамического режектора, D_MIN — подъём D, NONE — не писать" },
            { "blackbox_disable_pids", kEnum, kMaster, kGroupBlackbox, 0, 1, 0, kTable, "", OFF_ON, 2,
              "не писать P, I, D, F по осям — запись цикла короче (моторы и газ пишутся)" },
            { "blackbox_disable_gps", kEnum, kMaster, kGroupBlackbox, 0, 1, 0, kTable, "", OFF_ON, 2,
              "не писать решения GPS (навигация и возврат пишутся)" },
            { "blackbox_disable_debug", kEnum, kMaster, kGroupBlackbox, 0, 1, 0, kTable, "", OFF_ON, 2,
              "не писать debug[], даже если debug_mode выбран" },
            { "blackbox_head_s", kInt, kMaster, kGroupBlackbox, 0, 600, 120, kTable, "с", nullptr, 0,
              "полёт длиннее носителя: первые столько секунд (взлёт) не стираются, дальше запись по кругу — последние минуты есть всегда; 0 — ждать в очереди, как раньше" },
            { "small_angle", kInt, kMaster, kGroupSafety, 0, 180, 25, kTable, "°", nullptr, 0,
              "стоит наклонённым больше — не армить; 180 — без проверки" },
            { "auto_disarm_delay", kInt, kMaster, kGroupSafety, 0, 60, 5, kTable, "с", nullptr, 0,
              "заармлен, но стоит на земле с газом внизу столько — DISARM; 0 — никогда" },
            { "runaway_takeoff_prevention", kEnum, kMaster, kGroupSafety, 0, 1, 1, kTable, "", OFF_ON, 2,
              "после ARM регулятор упёрся, а коптер вращается (моторы, винты, плата не так) — DISARM" },
            { "runaway_takeoff_deactivate_delay", kInt, kMaster, kGroupSafety, 100, 1000, 500, kTable, "мс", nullptr, 0,
              "столько спокойного полёта на газе — проверка runaway выключается до следующего ARM" },
            { "runaway_takeoff_deactivate_throttle_percent", kInt, kMaster, kGroupSafety, 0, 100, 20, kTable, "%", nullptr, 0,
              "газ, выше которого полёт считается для выключения проверки runaway (или коптер уже висит)" },
            { "failsafe_delay", kInt, kMaster, kGroupSafety, 1, 200, 15, kTable, "x0.1 с", nullptr, 0,
              "связи нет столько — этап 2 (процедура); до того — этап 1: ровно и держит высоту" },
            { "failsafe_landing_time", kInt, kMaster, kGroupSafety, 1, 250, 120, kTable, "с", nullptr, 0,
              "AUTO-LAND не сел за это время — DISARM (BF — 60 с: у него посадка на постоянном газе)" },
            { "failsafe_throttle", kInt, kMaster, kGroupSafety, 1000, 2000, 1000, kTable, "мкс", nullptr, 0,
              "AUTO-LAND: 1000 — снижение 0.7 м/с по высоте; больше — постоянный газ, как в BF" },
            { "failsafe_throttle_low_delay", kInt, kMaster, kGroupSafety, 0, 300, 100, kTable, "x0.1 с", nullptr, 0,
              "газ был внизу дольше перед потерей связи — сразу DISARM (коптер на земле); 0 — нет" },
            { "failsafe_recovery_delay", kInt, kMaster, kGroupSafety, 1, 200, 5, kTable, "x0.1 с", nullptr, 0,
              "связь держится столько — управление пилоту (этап 2), снова можно ARM (после DISARM)" },
            { "failsafe_stick_threshold", kInt, kMaster, kGroupSafety, 0, 50, 30, kTable, "%", nullptr, 0,
              "GPS-RESCUE: связь вернулась — управление пилоту, когда стик отклонён дальше" },
            { "failsafe_procedure", kEnum, kMaster, kGroupSafety, 0, 2, 0, kTable, "", FS_PROCEDURES, 3,
              "этап 2: AUTO-LAND — ровно и снижение, DROP — моторы стоп, GPS-RESCUE — пока как AUTO-LAND" },
            { "failsafe_switch_mode", kEnum, kMaster, kGroupSafety, 0, 2, 0, kTable, "", FS_SWITCH_MODES, 3,
              "режим FAILSAFE с тумблера: STAGE1 — как потеря связи, STAGE2 — сразу процедура, KILL — моторы стоп" },
            { "training_limits", kEnum, kMaster, kGroupSafety, 0, 1, 0, kTable, "", OFF_ON, 2,
              "учебные ограничения новичка: высота, круг от дома, наклон и скорость в ANGLE (своё, в BF нет)" },
            { "training_max_alt", kInt, kMaster, kGroupSafety, 0, 500, 50, kTable, "м", nullptr, 0,
              "учебный потолок над точкой ARM: выше газ не пустит (нужен барометр); 0 — нет" },
            { "training_max_dist", kInt, kMaster, kGroupSafety, 0, 5000, 150, kTable, "м", nullptr, 0,
              "учебный круг от дома: за краем — сам назад (GPS Rescue) до 80 % радиуса; 0 — нет" },
            { "training_max_angle", kInt, kMaster, kGroupSafety, 0, 80, 30, kTable, "°", nullptr, 0,
              "учебный наклон в ANGLE: стик даёт не больше; 0 — как angle_limit" },
            { "training_max_speed", kInt, kMaster, kGroupSafety, 0, 200, 40, kTable, "км/ч", nullptr, 0,
              "учебная скорость по GPS: быстрее — наклон в ANGLE плавно меньше; 0 — нет" },
            { "geofence", kEnum, kMaster, kGroupSafety, 0, 1, 0, kTable, "", OFF_ON, 2,
              "геозабор: круг от дома и потолок, за которые не вылетит в любом режиме, и ACRO; без GPS не армится (своё)" },
            { "geofence_radius", kInt, kMaster, kGroupSafety, 0, 10000, 200, kTable, "м", nullptr, 0,
              "радиус забора от точки ARM: к краю тормозит, у края — автомат назад до 80 % радиуса; 0 — нет" },
            { "geofence_alt", kInt, kMaster, kGroupSafety, 0, 1000, 120, kTable, "м", nullptr, 0,
              "потолок забора над точкой ARM: выше газ не пустит (нужен барометр); 0 — нет" },
            { "geofence_no_gps", kEnum, kMaster, kGroupSafety, 0, 2, 1, kTable, "", FENCE_NO_GPS, 3,
              "GPS пропал или подменён в полёте дольше 3 с: WARN — только FENCE NO GPS, RETURN — домой (вслепую), LAND — сесть" },
            { "motor_poles", kInt, kMaster, kGroupMotors, 4, 255, 14, kTable, "", nullptr, 0,
              "магнитов в роторе мотора (у 2207 — 14): обороты = eRPM x 2 / motor_poles" },
            { "dshot_bidir", kEnum, kMaster, kGroupMotors, 0, 1, 0, kTable, "", OFF_ON, 2,
              "двунаправленный DShot: регулятор отвечает оборотами (Bluejay, BLHeli_32, AM32); меняется после перезагрузки" },
            { "dshot_edt", kEnum, kMaster, kGroupMotors, 0, 1, 0, kTable, "", OFF_ON, 2,
              "расширенная телеметрия DShot (EDT): температура, напряжение и ток каждого регулятора; нужен dshot_bidir" },
            { "motor_pwm_protocol", kEnum, kMaster, kGroupMotors, 0, 6, 1, kTable, "", ESC_PROTOCOLS, 7,
              "протокол регуляторов (умолчание — из файла платы); меняется после перезагрузки" },
            { "motor_pwm_rate", kInt, kMaster, kGroupMotors, 200, 32000, 480, kTable, "Гц", nullptr, 0,
              "частота импульсов при motor_pwm_protocol = PWM (выше 490 Гц импульс 2 мс не помещается — 490)" },
            { "dshot_idle_value", kInt, kMaster, kGroupMotors, 0, 2000, 0, kTune, "0.01 %", nullptr, 0,
              "холостые: команда моторам при газе в ноль после ARM (550 — 5,5 %); умолчание — по размеру винта" },
            { "min_command", kInt, kMaster, kGroupMotors, 750, 2250, 1000, kTable, "мкс", nullptr, 0,
              "импульс «стоп» аналоговых регуляторов (PWM; у OneShot и Multishot — в той же доле); DShot — не нужен" },
            { "motor_output_reordering", kText, kMaster, kGroupMotors, 0, 15, 0, kTable, "", nullptr, 0,
              "порядок выходов: мотор i — на выход с этим номером (с нуля), через запятую; пусто — по порядку; после перезагрузки" },
            { "pinio_box", kText, kMaster, kGroupModes, 0, 15, 0, kTable, "", nullptr, 0,
              "режим, который включает ножку PINIO 1…4 (40–43 — USER1–USER4, 255 — никакой), через запятую; пусто — как в файле платы" },
            { "pinio_config", kText, kMaster, kGroupModes, 0, 15, 0, kTable, "", nullptr, 0,
              "ножки PINIO 1…4: 1 — выход, 129 — выход наоборот, 0 — не трогать, через запятую; пусто — как в файле платы" },
            { "crashflip_motor_percent", kInt, kMaster, kGroupMotors, 0, 100, 0, kTable, "%", nullptr, 0,
              "turtle mode: моторы другой стороны крутятся с такой долей силы (0 — стоят)" },
            { "crashflip_expo", kInt, kMaster, kGroupMotors, 0, 100, 35, kTable, "%", nullptr, 0,
              "turtle mode: экспо стика — у центра мягче, переворот без рывка" },
            { "craft_name", kText, kMaster, ParamGroup::OTHER, 0, 16, 0, kTable, "", nullptr, 0,
              "имя коптера: в OSD, конфигураторе BF (MSP_NAME) и журнале" },
            { "vbat_sag_compensation", kInt, kPid, kGroupPid, 0, 150, 100, kTable, "%", nullptr, 0,
              "компенсация просадки батареи: 100 — моторы отвечают одинаково на полной и севшей (у BF 0)" },
            { "angle_limit", kInt, kPid, kGroupPid, 10, 90, 0, kTune, "°", nullptr, 0,
              "ANGLE: наибольший наклон стиком (не задан — по стилю коптера; BF 60)" },
            { "angle_p_gain", kInt, kPid, kGroupPid, 0, 200, 0, kTune, "", nullptr, 0,
              "ANGLE: сила выравнивания, десятые °/с на градус (не задана — из модели; BF 50)" },
            { "angle_feedforward", kInt, kPid, kGroupPid, 0, 200, 0, kTune, "%", nullptr, 0,
              "ANGLE: упреждение по скорости стика — наклон без запаздывания (BF 50)" },
            { "angle_feedforward_smoothing_ms", kInt, kPid, kGroupPid, 10, 250, 80, kTable, "мс", nullptr, 0,
              "ANGLE: сглаживание упреждения" },
            { "angle_earth_ref", kInt, kPid, kGroupPid, 0, 100, 100, kTable, "%", nullptr, 0,
              "ANGLE: рысканье вокруг вертикали Земли (100) или оси рамы (0)" },
            { "horizon_level_strength", kInt, kPid, kGroupPid, 0, 100, 75, kTable, "%", nullptr, 0,
              "HORIZON: сила выравнивания относительно ANGLE" },
            { "horizon_limit_degrees", kInt, kPid, kGroupPid, 10, 250, 135, kTable, "°", nullptr, 0,
              "HORIZON: на таком наклоне выравнивание гаснет (флипы)" },
            { "horizon_limit_sticks", kInt, kPid, kGroupPid, 10, 200, 75, kTable, "%", nullptr, 0,
              "HORIZON: при таком отклонении стика выравнивание гаснет" },
            { "horizon_delay_ms", kInt, kPid, kGroupPid, 10, 5000, 500, kTable, "мс", nullptr, 0,
              "HORIZON: за сколько выравнивание возвращается после флипа" },
            { "acro_trainer_angle_limit", kInt, kPid, kGroupPid, 10, 80, 20, kTable, "°", nullptr, 0,
              "ACRO TRAINER: наклон не больше" },
            { "acro_trainer_lookahead_ms", kInt, kPid, kGroupPid, 10, 200, 50, kTable, "мс", nullptr, 0,
              "ACRO TRAINER: упреждение по скорости вращения — не перелетать предел" },
            { "acro_trainer_gain", kInt, kPid, kGroupPid, 25, 255, 75, kTable, "", nullptr, 0,
              "ACRO TRAINER: как сильно возвращать к пределу, десятые °/с на градус" },
            { "auto_profile_cell_count", kInt, kPid, kGroupPower, 0, 8, 0, kTable, "", nullptr, 0,
              "батарея с таким числом банок — этот PID-профиль сам (0 — нет)" },
            { "gps_rescue_min_start_dist", kInt, kMaster, kGroupGps, 10, 30, 15, kTable, "м", nullptr, 0,
              "возврат ближе к дому — сразу посадка на месте" },
            { "gps_rescue_alt_mode", kEnum, kMaster, kGroupGps, 0, 2, 0, kTable, "", RESCUE_ALT_MODES, 3,
              "высота возврата: MAX_ALT — наибольшая за полёт + initial_climb, FIXED_ALT — return_alt, CURRENT_ALT — текущая + initial_climb" },
            { "gps_rescue_initial_climb", kInt, kMaster, kGroupGps, 0, 100, 10, kTable, "м", nullptr, 0,
              "сколько набрать сверх высоты полёта перед возвратом" },
            { "gps_rescue_ascend_rate", kInt, kMaster, kGroupGps, 50, 2500, 750, kTable, "см/с", nullptr, 0,
              "скорость набора высоты" },
            { "gps_rescue_return_alt", kInt, kMaster, kGroupGps, 5, 1000, 30, kTable, "м", nullptr, 0,
              "высота возврата в FIXED_ALT" },
            { "gps_rescue_ground_speed", kInt, kMaster, kGroupGps, 0, 3000, 750, kTable, "см/с", nullptr, 0,
              "скорость полёта домой по земле" },
            { "gps_rescue_max_angle", kInt, kMaster, kGroupGps, 10, 60, 45, kTable, "°", nullptr, 0,
              "наибольший наклон при возврате" },
            { "gps_rescue_yaw_p", kInt, kMaster, kGroupGps, 10, 200, 20, kTable, "", nullptr, 0,
              "как быстро нос поворачивает на дом (десятые °/с на градус)" },
            { "gps_rescue_descent_dist", kInt, kMaster, kGroupGps, 5, 500, 20, kTable, "м", nullptr, 0,
              "с такого расстояния — снижение к дому" },
            { "gps_rescue_descend_rate", kInt, kMaster, kGroupGps, 25, 500, 150, kTable, "см/с", nullptr, 0,
              "скорость снижения над домом" },
            { "gps_rescue_landing_alt", kInt, kMaster, kGroupGps, 1, 15, 4, kTable, "м", nullptr, 0,
              "ниже — снижение вдвое медленнее до касания" },
            { "gps_rescue_min_sats", kInt, kMaster, kGroupGps, 5, 50, 8, kTable, "", nullptr, 0,
              "меньше спутников — возврат не начинается (или прерывается)" },
            { "gps_rescue_sanity_checks", kEnum, kMaster, kGroupGps, 0, 2, 2, kTable, "", RESCUE_SANITY, 3,
              "проверки в пути: нет GPS, не приближается, улетает — посадка на месте; FS_ONLY — только при потере связи" },
            { "gps_rescue_allow_arming_without_fix", kEnum, kMaster, kGroupGps, 0, 1, 0, kTable, "", OFF_ON, 2,
              "ARM без фикса GPS, хотя failsafe_procedure = GPS-RESCUE (вернуться он не сможет)" },
            { "gps_rescue_velocity_p", kInt, kMaster, kGroupGps, 0, 200, 8, kTable, "", nullptr, 0,
              "скорость домой: P" },
            { "gps_rescue_velocity_i", kInt, kMaster, kGroupGps, 0, 200, 40, kTable, "", nullptr, 0,
              "скорость домой: I (ветер в лоб)" },
            { "gps_rescue_velocity_d", kInt, kMaster, kGroupGps, 0, 200, 12, kTable, "", nullptr, 0,
              "скорость домой: D" },
            { "alt_hold_adjust_rate", kInt, kMaster, kGroupAuto, 5, 200, 50, kTable, "0.1 м/с", nullptr, 0,
              "удержание высоты: набор при газе до упора (снижение — 60 % от него)" },
            { "alt_hold_deadband", kInt, kMaster, kGroupAuto, 5, 50, 20, kTable, "%", nullptr, 0,
              "удержание высоты: зона хода газа вокруг центра стика, где высота держится" },
            { "pos_hold_adjust_rate", kInt, kMaster, kGroupAuto, 5, 200, 50, kTable, "0.1 м/с", nullptr, 0,
              "удержание позиции: скорость при стике до упора (своё: в BF стик задаёт наклон)" },
            { "pos_hold_deadband", kInt, kMaster, kGroupAuto, 0, 50, 5, kTable, "%", nullptr, 0,
              "удержание позиции: зона стика у центра, где коптер стоит; 0 — стики не действуют" },
            { "pos_hold_without_mag", kEnum, kMaster, kGroupAuto, 0, 1, 0, kTable, "", OFF_ON, 2,
              "удержание позиции без компаса (или когда он врёт): курс — по полёту, после разгона или торможения" },
            { "autopilot_hover_throttle", kInt, kMaster, kGroupAuto, 0, 1700, 0, kTable, "", nullptr, 0,
              "газ висения до обучения в полёте, 1100–1700 как в BF; 0 — из описания коптера" },
            { "autopilot_throttle_min", kInt, kMaster, kGroupAuto, 1050, 1400, 1100, kTable, "", nullptr, 0,
              "удержание высоты: газ не ниже (и не выше четверти газа висения — иначе не сядет)" },
            { "autopilot_throttle_max", kInt, kMaster, kGroupAuto, 1400, 2000, 1700, kTable, "", nullptr, 0,
              "удержание высоты: газ не выше (и не ниже 1.4 газа висения)" },
            { "autopilot_altitude_p", kInt, kMaster, kGroupAuto, 0, 200, 15, kTable, "", nullptr, 0,
              "высота: P — скорость на метр ошибки (15 — расчётное)" },
            { "autopilot_altitude_i", kInt, kMaster, kGroupAuto, 0, 200, 15, kTable, "", nullptr, 0,
              "высота: I — как быстро уточняется газ висения" },
            { "autopilot_altitude_d", kInt, kMaster, kGroupAuto, 0, 200, 15, kTable, "", nullptr, 0,
              "высота: D — тяга на ошибку вертикальной скорости" },
            { "autopilot_altitude_f", kInt, kMaster, kGroupAuto, 0, 200, 15, kTable, "", nullptr, 0,
              "высота: упреждение по движению стика газа" },
            { "autopilot_position_p", kInt, kMaster, kGroupAuto, 0, 200, 30, kTable, "", nullptr, 0,
              "позиция: P — скорость к точке на метр ошибки (30 — расчётное)" },
            { "autopilot_position_i", kInt, kMaster, kGroupAuto, 0, 200, 30, kTable, "", nullptr, 0,
              "позиция: I — как быстро учится постоянный ветер" },
            { "autopilot_position_d", kInt, kMaster, kGroupAuto, 0, 200, 30, kTable, "", nullptr, 0,
              "позиция: D — наклон на ошибку скорости" },
            { "autopilot_position_a", kInt, kMaster, kGroupAuto, 0, 200, 30, kTable, "", nullptr, 0,
              "позиция: A — доля порыва ветра, которая гасится сразу по акселерометру (30 — половина)" },
            { "autopilot_position_cutoff", kInt, kMaster, kGroupAuto, 10, 250, 80, kTable, "0.01 Гц", nullptr, 0,
              "позиция: сглаживание A и D (меньше — плавнее, больше — резче)" },
            { "autopilot_max_angle", kInt, kMaster, kGroupAuto, 10, 70, 50, kTable, "°", nullptr, 0,
              "удержание позиции: наклон не больше; разгон и торможение по стику — половина" },
            { "align_mag", kEnum, kMaster, kGroupGps, 0, 8, 0, kTable, "", MAG_ALIGN, 9,
              "как стоит компас: CWnn — повёрнут по часовой, FLIP — перевёрнут (мастер калибровки определяет сам)" },
            { "mag_declination", kInt, kMaster, kGroupGps, -1800, 1800, 0, kTable, "0.1°", nullptr, 0,
              "магнитное склонение: + — магнитный север восточнее истинного (при mag_declination_auto — только пока нет GPS)" },
            { "mag_declination_auto", kEnum, kMaster, kGroupGps, 0, 1, 1, kTable, "", OFF_ON, 2,
              "склонение само по координатам GPS (модель WMM-2025); OFF — берётся mag_declination" },
            { "mag_zero_x", kInt, kMaster, kGroupGps, -30000, 30000, 0, kTable, "0.1 мкТл", nullptr, 0,
              "калибровка компаса: смещение по оси X датчика (все три нуля — не откалиброван)" },
            { "mag_zero_y", kInt, kMaster, kGroupGps, -30000, 30000, 0, kTable, "0.1 мкТл", nullptr, 0,
              "калибровка компаса: смещение по оси Y" },
            { "mag_zero_z", kInt, kMaster, kGroupGps, -30000, 30000, 0, kTable, "0.1 мкТл", nullptr, 0,
              "калибровка компаса: смещение по оси Z" },
            { "mag_scale_x", kInt, kMaster, kGroupGps, 500, 2000, 1000, kTable, "‰", nullptr, 0,
              "калибровка компаса: растяжение по оси X" },
            { "mag_scale_y", kInt, kMaster, kGroupGps, 500, 2000, 1000, kTable, "‰", nullptr, 0,
              "калибровка компаса: растяжение по оси Y" },
            { "mag_scale_z", kInt, kMaster, kGroupGps, 500, 2000, 1000, kTable, "‰", nullptr, 0,
              "калибровка компаса: растяжение по оси Z" },
            { "airmode_start_throttle_percent", kInt, kMaster, kGroupSafety, 0, 100, 25, kTable, "%", nullptr, 0,
              "airmode включается, когда после ARM газ хоть раз был выше: на земле коптер не прыгает" },
            { "rc_smoothing", kEnum, kMaster, kGroupRx, 0, 1, 1, kTable, "", OFF_ON, 2,
              "сглаживание стиков между кадрами приёмника (OFF — ступеньками, как пришло)" },
            { "rc_smoothing_auto_factor", kInt, kMaster, kGroupRx, 1, 250, 30, kTable, "", nullptr, 0,
              "больше — плавнее и позже: срез = частота кадров × 1.5 / (1 + factor/10), не ниже 15 Гц" },
            { "rc_smoothing_auto_factor_throttle", kInt, kMaster, kGroupRx, 1, 250, 30, kTable, "", nullptr, 0,
              "то же для газа" },
            { "rc_smoothing_setpoint_cutoff", kInt, kMaster, kGroupRx, 0, 255, 0, kTable, "Гц", nullptr, 0,
              "срез стиков числом; 0 — по частоте кадров" },
            { "rc_smoothing_throttle_cutoff", kInt, kMaster, kGroupRx, 0, 255, 0, kTable, "Гц", nullptr, 0,
              "срез газа числом; 0 — по частоте кадров" },
            { "deadband", kInt, kMaster, kGroupRx, 0, 32, 0, kTable, "", nullptr, 0,
              "мёртвая зона крена и тангажа у центра (500 — полстика); дальше растянуто до упора" },
            { "yaw_deadband", kInt, kMaster, kGroupRx, 0, 100, 0, kTable, "", nullptr, 0,
              "мёртвая зона рысканья" },
            { "crash_recovery", kEnum, kPid, kGroupSafety, 0, 3, 0, kTable, "", CRASH_RECOVERY, 4,
              "удар в воздухе в ACRO/HORIZON: ON — выровняться, BEEP — и пищать, DISARM — моторы стоп" },
            { "crash_dthreshold", kInt, kPid, kGroupSafety, 10, 2000, 50, kTable, "", nullptr, 0,
              "удар — скачок скорости вращения больше стольких тысяч °/с²" },
            { "crash_gthreshold", kInt, kPid, kGroupSafety, 100, 2000, 400, kTable, "°/с", nullptr, 0,
              "и гироскоп разошёлся с уставкой больше чем на столько" },
            { "crash_setpoint_threshold", kInt, kPid, kGroupSafety, 50, 2000, 350, kTable, "°/с", nullptr, 0,
              "стик просит вращение быстрее — это не удар, а манёвр" },
            { "crash_time", kInt, kPid, kGroupSafety, 100, 5000, 500, kTable, "мс", nullptr, 0,
              "дольше не выровнялся — управление пилоту" },
            { "crash_delay", kInt, kPid, kGroupSafety, 0, 500, 0, kTable, "мс", nullptr, 0,
              "выравнивать не меньше стольких" },
            { "crash_recovery_angle", kInt, kPid, kGroupSafety, 5, 30, 10, kTable, "°", nullptr, 0,
              "ровно — наклон меньше" },
            { "crash_recovery_rate", kInt, kPid, kGroupSafety, 50, 255, 100, kTable, "°/с", nullptr, 0,
              "и вращение медленнее" },
            { "crash_limit_yaw", kInt, kPid, kGroupSafety, 0, 1000, 200, kTable, "°/с", nullptr, 0,
              "рысканье при выравнивании не быстрее" },
            { "osd_link_quality_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2049, kTable, "", nullptr, 0,
              "OSD: качество связи (LQ), % — x + 32·y, +2048 — показан" },
            { "osd_flymode_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2061, kTable, "", nullptr, 0,
              "OSD: режим полёта (ANGL, ACRO, RESC, !FS!) — x + 32·y, +2048 — показан" },
            { "osd_gps_sats_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2072, kTable, "", nullptr, 0,
              "OSD: спутники GPS — x + 32·y, +2048 — показан" },
            { "osd_vtx_channel_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2103, kTable, "", nullptr, 0,
              "OSD: мощность видеопередатчика (PIT — на земле) — x + 32·y, +2048 — показан" },
            { "osd_crosshairs_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2254, kTable, "", nullptr, 0,
              "OSD: прицел — x + 32·y, +2048 — показан" },
            { "osd_warnings_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2345, kTable, "", nullptr, 0,
              "OSD: главное предупреждение (по центру поля в 12 знаков) — x + 32·y, +2048 — показан" },
            { "osd_current_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2369, kTable, "", nullptr, 0,
              "OSD: ток, А — x + 32·y, +2048 — показан" },
            { "osd_mah_drawn_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2376, kTable, "", nullptr, 0,
              "OSD: израсходовано, мА·ч — x + 32·y, +2048 — показан" },
            { "osd_home_dir_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2401, kTable, "", nullptr, 0,
              "OSD: стрелка домой — x + 32·y, +2048 — показан" },
            { "osd_home_dist_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2402, kTable, "", nullptr, 0,
              "OSD: расстояние домой — x + 32·y, +2048 — показан" },
            { "osd_altitude_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2423, kTable, "", nullptr, 0,
              "OSD: высота от точки ARM — x + 32·y, +2048 — показан" },
            { "osd_vbat_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2433, kTable, "", nullptr, 0,
              "OSD: напряжение батареи — x + 32·y, +2048 — показан" },
            { "osd_avg_cell_voltage_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2440, kTable, "", nullptr, 0,
              "OSD: напряжение на банку — x + 32·y, +2048 — показан" },
            { "osd_tim_2_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2454, kTable, "", nullptr, 0,
              "OSD: время в полёте (таймер 2 BF) — x + 32·y, +2048 — показан" },
            { "osd_throttle_pos", kInt, kMaster, kGroupOsd, 0, 16383, 65, kTable, "", nullptr, 0,
              "OSD: газ, % — x + 32·y, +2048 — показан" },
            { "osd_gps_speed_pos", kInt, kMaster, kGroupOsd, 0, 16383, 87, kTable, "", nullptr, 0,
              "OSD: скорость по GPS, км/ч — x + 32·y, +2048 — показан" },
            { "osd_vario_num_pos", kInt, kMaster, kGroupOsd, 0, 16383, 343, kTable, "", nullptr, 0,
              "OSD: вертикальная скорость, м/с — x + 32·y, +2048 — показан" },
            { "osd_craft_name_pos", kInt, kMaster, kGroupOsd, 0, 16383, 394, kTable, "", nullptr, 0,
              "OSD: имя коптера (craft_name) — x + 32·y, +2048 — показан" },
            { "osd_power_pos", kInt, kMaster, kGroupOsd, 0, 16383, 335, kTable, "", nullptr, 0,
              "OSD: мощность, Вт — x + 32·y, +2048 — показан" },
            { "osd_gps_lat_pos", kInt, kMaster, kGroupOsd, 0, 16383, 97, kTable, "", nullptr, 0,
              "OSD: широта — найти упавший — x + 32·y, +2048 — показан" },
            { "osd_gps_lon_pos", kInt, kMaster, kGroupOsd, 0, 16383, 129, kTable, "", nullptr, 0,
              "OSD: долгота — x + 32·y, +2048 — показан" },
            { "osd_rssi_value_pos", kInt, kMaster, kGroupOsd, 0, 16383, 6, kTable, "", nullptr, 0,
              "OSD: сила сигнала пульта (RSSI), % — x + 32·y, +2048 — показан" },
            { "osd_preflight_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2305, kTable, "", nullptr, 0,
              "OSD: до ARM — батарея, GPS, пульт одной строкой (своё) — x + 32·y, +2048 — показан" },
            { "osd_fence_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2326, kTable, "", nullptr, 0,
              "OSD: до края геозабора, м, и стрелка к нему (своё) — x + 32·y, +2048 — показан" },
            { "osd_fence_map_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2164, kTable, "", nullptr, 0,
              "OSD: радар геозабора 9 x 5 — край, дом, нос вверх (своё; левый верхний угол) — x + 32·y, +2048 — показан" },
            { "osd_ah_pos", kInt, kMaster, kGroupOsd, 0, 16383, 206, kTable, "", nullptr, 0,
              "OSD: искусственный горизонт (середина линии в 9 знаков) — x + 32·y, +2048 — показан" },
            { "osd_ah_sbar_pos", kInt, kMaster, kGroupOsd, 0, 16383, 206, kTable, "", nullptr, 0,
              "OSD: боковые шкалы горизонта (середина) — x + 32·y, +2048 — показан" },
            { "osd_tim_1_pos", kInt, kMaster, kGroupOsd, 0, 16383, 33, kTable, "", nullptr, 0,
              "OSD: время с включения (таймер 1) — x + 32·y, +2048 — показан" },
            { "osd_esc_tmp_pos", kInt, kMaster, kGroupOsd, 0, 16383, 311, kTable, "", nullptr, 0,
              "OSD: температура самого горячего регулятора (EDT) — x + 32·y, +2048 — показан" },
            { "osd_esc_rpm_pos", kInt, kMaster, kGroupOsd, 0, 16383, 161, kTable, "", nullptr, 0,
              "OSD: обороты моторов по DShot, строка на мотор — x + 32·y, +2048 — показан" },
            { "osd_adjustment_range_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2182, kTable, "", nullptr, 0,
              "OSD: подстройка в полёте крутилкой (adjrange) — что и значение, 2 с — x + 32·y, +2048 — показан" },
            { "osd_rth_reserve_pos", kInt, kMaster, kGroupOsd, 0, 16383, 2408, kTable, "", nullptr, 0,
              "OSD: запас до возврата — сколько ещё лететь и успеть домой (ветер, мА·ч, просадка) — x + 32·y, +2048 — показан" },
            { "osd_stat_tim_2", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: время в полёте" },
            { "osd_stat_max_alt", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наибольшая высота" },
            { "osd_stat_max_spd", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наибольшая скорость по GPS" },
            { "osd_stat_max_dist", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: дальше всего от дома" },
            { "osd_stat_min_batt", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наименьшее напряжение батареи" },
            { "osd_stat_endbatt", kEnum, kMaster, kGroupOsd, 0, 1, 0, kTable, "", OFF_ON, 2,
              "статистика после полёта: напряжение после посадки" },
            { "osd_stat_used_mah", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: израсходовано мА·ч" },
            { "osd_stat_max_curr", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наибольший ток" },
            { "osd_stat_min_link_quality", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наименьшее качество связи" },
            { "osd_stat_overload", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: перегрузки регулятора и батареи по току (если были)" },
            { "osd_stat_min_rth_reserve", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "статистика после полёта: наименьший запас до дома (как ⌂ на экране; нужны GPS и датчик тока)" },
            { "osd_warn_arming_disable", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: без ARM — почему не армится, словом (NO RADIO, THR DOWN…)" },
            { "osd_warn_batt_not_full", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: подключили не полную батарею (BATT < FULL)" },
            { "osd_warn_batt_warning", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: LOW BATTERY" },
            { "osd_warn_batt_critical", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: BATT CRITICAL" },
            { "osd_warn_fail_safe", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: FAILSAFE и RXLOSS" },
            { "osd_warn_link_quality", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: связь хуже osd_link_quality_alarm (LINK QUALITY)" },
            { "osd_warn_overload", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: перегрузка по току — ESC OVERLOAD, BATT OVERLOAD, CURRENT LIMIT" },
            { "osd_warn_vtx_hot", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: VTX без ARM греется на полной мощности — VTX HOT" },
            { "osd_warn_training", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: учебные ограничения — ALT LIMIT, FENCE, FENCE RETURN, SPEED LIMIT" },
            { "osd_warn_rssi", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: сигнал пульта слабее osd_rssi_alarm (RSSI LOW)" },
            { "osd_warn_poshold", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: POS HOLD не держит место — POSHOLD NO GPS, POSHOLD NO MAG, POSHOLD FAIL" },
            { "osd_warn_gps_spoof", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: GPS подменяют — GPS SPOOF (выключен из навигации)" },
            { "osd_warn_geofence", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: геозабор — FENCE, FENCE RETURN, FENCE NO GPS, FENCE LAND, FENCE ALT" },
            { "osd_warn_launch_control", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: LAUNCH — launch control ждёт рывка газом" },
            { "osd_warn_rth", kEnum, kMaster, kGroupOsd, 0, 1, 1, kTable, "", OFF_ON, 2,
              "предупреждение OSD: RTH NOW — запас до дома кончился, NO RETURN — против ветра не долететь" },
            { "osd_alt_alarm", kInt, kMaster, kGroupOsd, 0, 10000, 100, kTable, "м", nullptr, 0,
              "выше — высота на OSD мигает; 0 — нет" },
            { "osd_cap_alarm", kInt, kMaster, kGroupOsd, 0, 20000, 2200, kTable, "мА·ч", nullptr, 0,
              "израсходовано больше — мА·ч на OSD мигают; 0 — нет" },
            { "osd_link_quality_alarm", kInt, kMaster, kGroupOsd, 0, 100, 80, kTable, "%", nullptr, 0,
              "связь хуже — LQ на OSD мигает и предупреждение LINK QUALITY; 0 — нет" },
            { "osd_rssi_alarm", kInt, kMaster, kGroupOsd, 0, 100, 20, kTable, "%", nullptr, 0,
              "сигнал слабее — RSSI на OSD мигает и предупреждение RSSI LOW; 0 — нет" },
            { "osd_ah_max_pit", kInt, kMaster, kGroupOsd, 0, 90, 20, kTable, "°", nullptr, 0,
              "горизонт на OSD: при таком тангаже линия уходит на 4 строки (дальше — стоит)" },
            { "osd_ah_max_rol", kInt, kMaster, kGroupOsd, 0, 90, 40, kTable, "°", nullptr, 0,
              "горизонт на OSD: крен больше — линия наклонена как при нём" },
            { "osd_ah_invert", kEnum, kMaster, kGroupOsd, 0, 1, 0, kTable, "", OFF_ON, 2,
              "горизонт на OSD — в обратную сторону (как в самолётном авиагоризонте)" },
            { "osd_esc_temp_alarm", kInt, kMaster, kGroupOsd, 0, 150, 0, kTable, "°C", nullptr, 0,
              "регулятор горячее — его температура на OSD мигает; 0 — нет" },
            { "osd_displayport_device", kEnum, kMaster, kGroupOsd, 0, 3, 1, kTable, "", OSD_DEVICES, 4,
              "куда рисовать OSD: AUTO — чип на плате и очки на порту MSP, когда они объявились; MAX7456 — только чип; "
              "MSP — только цифровые очки (DJI, Walksnail, HDZero); NONE — никуда" },
            { "vcd_video_system", kEnum, kMaster, kGroupOsd, 0, 3, 0, kTable, "", VIDEO_SYSTEMS, 4,
              "экран OSD: AUTO — по камере (30 × 16 PAL или 13 NTSC), HD — большой экран очков "
              "(osd_canvas_width × osd_canvas_height); очки, сообщившие свой размер, включают HD сами" },
            { "osd_canvas_width", kInt, kMaster, kGroupOsd, 30, 60, 53, kTable, "симв.", nullptr, 0,
              "столбцов на экране очков при vcd_video_system = HD: DJI O3/O4 и Walksnail — 53, HDZero — 50, DJI с WTFOS — 60" },
            { "osd_canvas_height", kInt, kMaster, kGroupOsd, 13, 22, 20, kTable, "строк", nullptr, 0,
              "строк на экране очков при vcd_video_system = HD: DJI O3/O4 и Walksnail — 20, HDZero — 18, DJI с WTFOS — 22" },
            { "displayport_msp_col_adjust", kInt, kMaster, kGroupOsd, -6, 0, 0, kTable, "симв.", nullptr, 0,
              "сдвиг OSD в очках влево, если правый край не помещается" },
            { "displayport_msp_row_adjust", kInt, kMaster, kGroupOsd, -3, 0, 0, kTable, "строк", nullptr, 0,
              "сдвиг OSD в очках вверх, если нижние строки не помещаются" },
            { "osd_framerate_hz", kInt, kMaster, kGroupOsd, 1, 60, 12, kTable, "Гц", nullptr, 0,
              "сколько раз в секунду экран уходит в очки по MSP (не чаще 20; чип на плате обновляется сам)" },
            { "min_check", kInt, kMaster, kGroupRx, 750, 2250, 1050, kTable, "мкс", nullptr, 0,
              "команды стиками: стик ниже — «низ»" },
            { "max_check", kInt, kMaster, kGroupRx, 750, 2250, 1900, kTable, "мкс", nullptr, 0,
              "команды стиками: стик выше — «верх»" },
            { "acc_trim_roll", kInt, kMaster, ParamGroup::OTHER, -300, 300, 0, kTable, "0.1°", nullptr, 0,
              "подстройка горизонта по крену (+ — правее); стиками: газ верх + крен" },
            { "acc_trim_pitch", kInt, kMaster, ParamGroup::OTHER, -300, 300, 0, kTable, "0.1°", nullptr, 0,
              "подстройка горизонта по тангажу (+ — нос ниже); стиками: газ верх + тангаж" },
            { "attitude_filter", kEnum, kMaster, ParamGroup::OTHER, 0, 1, 1, kTable, "", ATTITUDE_FILTERS, 2,
              "фильтр ориентации: EKF — Калмана, сам находит смещение гироскопа; MAHONY — прежний, запасной" },
            { "attitude_drag", kInt, kMaster, ParamGroup::OTHER, 0, 1500, 0, kTable, "0.001 1/с", nullptr, 0,
              "сопротивление винтов для фильтра ориентации; 0 — не измерено (берётся 300); фильтр меряет его в полёте по GPS и после посадки записывает сюда" },
            { "acc_lpf_hz", kInt, kMaster, ParamGroup::OTHER, 0, 500, 20, kTable, "Гц", nullptr, 0,
              "ФНЧ акселерометра (PT2) для горизонта и высоты: ниже — меньше тряски от моторов, но горизонт догоняет позже; 0 — без фильтра (у BF 10)" },
            { "yaw_spin_recovery", kEnum, kMaster, kGroupSafety, 0, 2, 2, kTable, "", YAW_SPIN_MODES, 3,
              "раскрутка по рысканью до упора гироскопа: остановить вращение (крен/тангаж без PID, I в нуле, рысканье — только P); AUTO — порог по своим рейтам" },
            { "yaw_spin_threshold", kInt, kMaster, kGroupSafety, 500, 1950, 1950, kTable, "°/с", nullptr, 0,
              "порог раскрутки для yaw_spin_recovery = ON; выход — на 100 °/с ниже, 20 мс подряд" },
            { "gyro_to_use", kEnum, kMaster, ParamGroup::OTHER, 0, 2, 0, kTable, "", GYROS_TO_USE, 3,
              "какой гироскоп, если их на плате два: FIRST, SECOND или BOTH (среднее); выбранный отказал — берётся живой" },
            { "align_board_roll", kInt, kMaster, ParamGroup::OTHER, -180, 360, 0, kTable, "°", nullptr, 0,
              "плата на раме повёрнута по крену (+ — правый край вниз); поверх установки платы ('o')" },
            { "align_board_pitch", kInt, kMaster, ParamGroup::OTHER, -180, 360, 0, kTable, "°", nullptr, 0,
              "плата повёрнута по тангажу (+ — передний край вверх)" },
            { "align_board_yaw", kInt, kMaster, ParamGroup::OTHER, -180, 360, 0, kTable, "°", nullptr, 0,
              "плата повёрнута по рысканью (+ — по часовой, если смотреть сверху): стрелка платы вбок — 90, назад — 180" },
            { "acc_calibration", kText, kMaster, ParamGroup::OTHER, 0, 16, 0, kTable, "1/2048 g", nullptr, 0,
              "нуль акселерометра «x,y,z,флаг» в осях платы; пишет калибровка (стики газ верх + рысканье влево + тангаж на себя на ровном, кнопка в Studio)" },
            { "gyro_calib_duration", kInt, kMaster, ParamGroup::OTHER, 50, 3000, 125, kTable, "10 мс", nullptr, 0,
              "сколько копить нуль гироскопа при включении и по стикам (125 — 1.25 с)" },
            { "gyro_calib_noise_limit", kInt, kMaster, ParamGroup::OTHER, 0, 200, 48, kTable, "LSB", nullptr, 0,
              "разброс гироскопа, выше которого коптер считается сдвинутым и калибровка повторяется (в отсчётах чипа ±2000 °/с: 48 ≈ 2.9 °/с); 0 — не проверять" },
            { "gyro_offset_yaw", kInt, kMaster, ParamGroup::OTHER, -1000, 1000, 0, kTable, "0.01 °/с", nullptr, 0,
              "добавка к нулю гироскопа по рысканью (+ — нос вправо): если коптер сам медленно крутится" },
            { "imu_dcm_kp", kInt, kMaster, ParamGroup::OTHER, 0, 32000, 5000, kTable, "×0.0001", nullptr, 0,
              "запасной фильтр Махони: сила поправки горизонта по акселерометру в полёте (5000 — 0.5 1/с; на земле ×10); у BF 2500" },
            { "imu_dcm_ki", kInt, kMaster, ParamGroup::OTHER, 0, 32000, 0, kTable, "×0.0001", nullptr, 0,
              "запасной фильтр Махони: интеграл поправки — сам выбирает смещение гироскопа; 0 — выключен (как BF)" },
            { "chirp_amplitude_roll", kInt, kMaster, kGroupPid, 0, 300, 60, kTable, "0.1 %", nullptr, 0,
              "chirp: размах качания по крену, доля хода моторов (у BF — °/с уставки); 0 — ось пропускается" },
            { "chirp_amplitude_pitch", kInt, kMaster, kGroupPid, 0, 300, 60, kTable, "0.1 %", nullptr, 0,
              "chirp: размах качания по тангажу" },
            { "chirp_amplitude_yaw", kInt, kMaster, kGroupPid, 0, 300, 100, kTable, "0.1 %", nullptr, 0,
              "chirp: размах качания по рысканью" },
            { "chirp_frequency_start_deci_hz", kInt, kMaster, kGroupPid, 2, 500, 10, kTable, "0.1 Гц", nullptr, 0,
              "chirp: с какой частоты начинается качание" },
            { "chirp_frequency_end_deci_hz", kInt, kMaster, kGroupPid, 100, 10000, 2000, kTable, "0.1 Гц", nullptr, 0,
              "chirp: до какой частоты (не выше 0.4 частоты цикла)" },
            { "chirp_time_seconds", kInt, kMaster, kGroupPid, 2, 60, 20, kTable, "с", nullptr, 0,
              "chirp: сколько длится качание по одной оси" },
            { "chirp_lead_freq_hz", kInt, kMaster, kGroupPid, 0, 1000, 20, kTable, "Гц", nullptr, 0,
              "chirp: с этой частоты размах растёт (ответ коптера падает с частотой); 0 — размах постоянный" },
            { "chirp_lag_freq_hz", kInt, kMaster, kGroupPid, 0, 1000, 60, kTable, "Гц", nullptr, 0,
              "chirp: до этой частоты размах растёт (всего — в lag/lead раз, не больше 30 % хода)" },
            { "beeper_off_flags", kInt, kMaster, ParamGroup::BEEPER, 0, 16777215, 0, kTable, "", nullptr, 0,
              "выключенные писки (биты условий BF; в CLI — beeper -ИМЯ)" },
            { "dshot_beacon_off_flags", kInt, kMaster, ParamGroup::BEEPER, 0, 16777215, 514, kTable, "", nullptr, 0,
              "маяк моторами выключен для (биты RX_LOST, RX_SET; в CLI — beacon ИМЯ)" },
            { "beeper_dshot_beacon_tone", kInt, kMaster, ParamGroup::BEEPER, 1, 5, 1, kTable, "", nullptr, 0,
              "тон маяка моторами (команда DShot BEACON1..5)" },
            { "beeper_inversion", kEnum, kMaster, ParamGroup::BEEPER, 0, 1, 1, kTable, "", OFF_ON, 2,
              "пищалка пищит высоким уровнем на выводе (ON — через транзистор, как на большинстве плат)" },
            { "beeper_od", kEnum, kMaster, ParamGroup::BEEPER, 0, 1, 0, kTable, "", OFF_ON, 2,
              "вывод пищалки — открытый сток" },
            { "beeper_frequency", kInt, kMaster, ParamGroup::BEEPER, 0, 16000, 0, kTable, "Гц", nullptr, 0,
              "0 — активная пищалка (сама звучит), иначе — частота для пассивной" },
            { "beeper_melody", kText, kMaster, ParamGroup::BEEPER, 0, MELODY_TEXT_MAX, 0, kTable, "", nullptr, 0,
              "мелодия RTTTL (имя:d=4,o=5,b=120:8c,8e,g) — режим MELODY без ARM; пусто — своя" },
            { "beeper_melody_motors", kEnum, kMaster, ParamGroup::BEEPER, 0, MOTOR_TRACK_COUNT + 2, 0, kTable, "",
              MOTOR_TRACK_PARAM_NAMES, MOTOR_TRACK_COUNT + 3,
              "ON — мелодия и тонами DShot (грубо); имя трека — тумблер MELODY играет его моторами по оборотам, "
              "ТОЛЬКО БЕЗ ВИНТОВ (176c)" },
            { "beeper_melody_startup", kEnum, kMaster, ParamGroup::BEEPER, 0, 1, 0, kTable, "", OFF_ON, 2,
              "при включении — мелодия пищалкой вместо писка SYSTEM_INIT" },
            { "serial_rx_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART приёмника (1 — UART1…), 0 — нет; после save и перезагрузки; в diff — строками serial, как в BF" },
            { "serial_gps_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART модуля GPS, 0 — нет" },
            { "serial_msp_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART MSP: цифровые очки (DJI, Walksnail, HDZero) и OSD по DisplayPort, 0 — нет" },
            { "serial_esc_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART телеметрии регуляторов (провод TLM, KISS/BLHeli_32/AM32, нужен DShot) на ножку RX, 0 — нет: температура, напряжение, ток, расход и обороты по моторам" },
            { "serial_vtx_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART провода SmartAudio/Tramp видеопередатчика (ножка TX), 0 — нет" },
            { "serial_tlm_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART телеметрии в пульт по SmartPort или iBUS (tlm_protocol): один провод на ножку TX, 0 — нет" },
            { "serial_rcdevice_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART камеры RunCam (протокол RunCam Device, 115200; RX и TX): кнопки и меню камеры с пульта, 0 — нет" },
            { "serial_mavlink_uart", kInt, kMaster, ParamGroup::PORTS, 0, 8, 0, kTable, "UART", nullptr, 0,
              "UART MAVLink (RX и TX): наземная станция QGroundControl / Mission Planner через радиомодем SiK, Bluetooth или Wi-Fi-мост; скорость — mavlink_baud, 0 — нет" },
            { "ledstrip_profile", kEnum, kMaster, ParamGroup::LED, 0, 2, 2, kTable, "", LED_PROFILES, 3,
              "лента: RACE — один цвет, BEACON — маяк, STATUS — каждый светодиод по строке led" },
            { "ledstrip_race_color", kInt, kMaster, ParamGroup::LED, 0, 15, 3, kTable, "", nullptr, 0,
              "лента RACE: цвет из палитры (3 — оранжевый)" },
            { "ledstrip_beacon_color", kInt, kMaster, ParamGroup::LED, 0, 15, 1, kTable, "", nullptr, 0,
              "лента BEACON: цвет из палитры (1 — белый)" },
            { "ledstrip_beacon_period_ms", kInt, kMaster, ParamGroup::LED, 50, 10000, 500, kTable, "мс", nullptr, 0,
              "лента BEACON: период вспышек" },
            { "ledstrip_beacon_percent", kInt, kMaster, ParamGroup::LED, 0, 100, 50, kTable, "%", nullptr, 0,
              "лента BEACON: доля периода, когда горит" },
            { "ledstrip_beacon_armed_only", kEnum, kMaster, ParamGroup::LED, 0, 1, 0, kTable, "", OFF_ON, 2,
              "лента BEACON: мигать только с ARM" },
            { "ledstrip_visual_beeper", kEnum, kMaster, ParamGroup::LED, 0, 1, 0, kTable, "", OFF_ON, 2,
              "лента вспыхивает вместе с пищалкой" },
            { "ledstrip_visual_beeper_color", kInt, kMaster, ParamGroup::LED, 0, 15, 1, kTable, "", nullptr, 0,
              "цвет вспышки с пищалкой (палитра)" },
            { "ledstrip_grb_rgb", kEnum, kMaster, ParamGroup::LED, 0, 2, 0, kTable, "", LED_ORDERS, 3,
              "порядок цветов в ленте: GRB (WS2812B), RGB, GRBW (SK6812 RGBW, до 24 светодиодов)" },
            { "ledstrip_brightness", kInt, kMaster, ParamGroup::LED, 5, 100, 100, kTable, "%", nullptr, 0,
              "яркость ленты" },
            { "ledstrip_rainbow_delta", kInt, kMaster, ParamGroup::LED, 0, 359, 0, kTable, "°", nullptr, 0,
              "радуга (Y): сдвиг оттенка от светодиода к светодиоду" },
            { "ledstrip_rainbow_freq", kInt, kMaster, ParamGroup::LED, 1, 2000, 120, kTable, "°/с", nullptr, 0,
              "радуга (Y): как быстро бежит оттенок" },
            { "camera_control_mode", kEnum, kMaster, ParamGroup::VTX, 0, 2, 0, kTable, "", CAM_MODES, 3,
              "провод CC к камере: как «нажимать» кнопки (у нас все три — аппаратный ШИМ ~7.8 кГц)" },
            { "camera_control_ref_voltage", kInt, kMaster, ParamGroup::VTX, 200, 400, 330, kTable, "×10 мВ", nullptr, 0,
              "провод CC: напряжение на входе камеры в покое (330 — 3.30 В)" },
            { "camera_control_key_delay", kInt, kMaster, ParamGroup::VTX, 100, 500, 180, kTable, "мс", nullptr, 0,
              "провод CC: сколько держать кнопку при нажатии" },
            { "camera_control_internal_resistance", kInt, kMaster, ParamGroup::VTX, 10, 1000, 470, kTable, "×100 Ом", nullptr, 0,
              "провод CC: подтяжка внутри камеры (470 — 47 кОм)" },
            { "camera_control_button_resistance", kText, kMaster, ParamGroup::VTX, 0, 24, 0, kTable, "×100 Ом", nullptr, 0,
              "провод CC: резисторы кнопок ENTER,LEFT,UP,RIGHT,DOWN (450,270,150,68,0 — 45 к, 27 к, 15 к, 6.8 к, 0)" },
            { "camera_control_inverted", kEnum, kMaster, ParamGroup::VTX, 0, 1, 0, kTable, "", OFF_ON, 2,
              "провод CC: на плате транзистор-инвертор (ШИМ наоборот)" },
            { "rcdevice_init_dev_attempts", kInt, kMaster, ParamGroup::VTX, 0, 10, 6, kTable, "", nullptr, 0,
              "камера RunCam: сколько раз спросить «кто ты» при включении (0 — не искать)" },
            { "rcdevice_init_dev_attempt_interval", kInt, kMaster, ParamGroup::VTX, 0, 5000, 1000, kTable, "мс", nullptr, 0,
              "камера RunCam: пауза между попытками (камера включается дольше полётника)" },
        };
        static_assert(sizeof(table) / sizeof(table[0]) == PARAM_COUNT, "таблица настроек и ParamId разошлись");
        return table;
    }

    inline const ParamInfo& paramInfo(ParamId id) { return paramTable()[id < PARAM_COUNT ? id : 0]; }

    // Старые имена BF (4.5 и раньше) — те же настройки.
    struct ParamAlias
    {
        const char* name;
        int id;
    };

    // Настройка по имени (без учёта регистра); -1 — нет такой.
    inline int findParam(const char* name)
    {
        if (!name) return -1;
        static const ParamAlias aliases[] = {
            { "d_min_gain", PARAM_D_MAX_GAIN },
            { "d_min_advance", PARAM_D_MAX_ADVANCE },
            { "yaw_motors_reversed", PARAM_PROPS_OUT },   // BF: пропеллеры наружу
        };
        for (const ParamAlias& alias : aliases)
        {
            const char* a = alias.name;
            const char* b = name;
            while (*a && tolower(static_cast<unsigned char>(*b)) == *a)
            {
                ++a;
                ++b;
            }
            if (*a == '\0' && *b == '\0') return alias.id;
        }
        for (int i = 0; i < PARAM_COUNT; ++i)
        {
            const char* a = paramTable()[i].name;
            const char* b = name;
            while (*a && tolower(static_cast<unsigned char>(*b)) == *a)
            {
                ++a;
                ++b;
            }
            if (*a == '\0' && *b == '\0') return i;
        }
        return -1;
    }

    // FNV-1a, свёрнутый до 16 бит: ключ настройки во флеше.
    inline uint16_t paramNameHash(const char* name)
    {
        uint32_t h = 2166136261u;
        for (const char* p = name; *p; ++p)
        {
            h ^= static_cast<uint8_t>(*p);
            h *= 16777619u;
        }
        return static_cast<uint16_t>(h ^ (h >> 16));
    }

    inline ParamId pidParam(uint8_t axis, PidTerm term)
    {
        return static_cast<ParamId>(PARAM_P_ROLL + axis * 4 + static_cast<uint8_t>(term));
    }


    class CopterParams
    {
    public:
        static constexpr uint8_t PROFILES = 4;
        static constexpr uint8_t NAME_LENGTH = 16;   // craft_name; имена профилей — до 8 (profile_name)
        static constexpr size_t TEXT_MAX = MELODY_TEXT_MAX;   // самая длинная строка (beeper_melody)
        // Запись во флеш (serialize): число — хэш имени 2 + слот 1 + значение 4,
        // строка — хэш 2 + слот 1 + длина 1 + текст. Больше ёмкости хранилища
        // записать нельзя.
        static constexpr uint8_t STORE_VERSION = 1;
        static constexpr const char* STORE_SPACE = "copter";
        static constexpr const char* STORE_KEY = "params";
        static constexpr const char* RC_KEY = "rc";
        static constexpr const char* ADJ_KEY = "adj";       // подстройки в полёте (adjrange, AdjRanges.h)
        static constexpr const char* LED_KEY = "led";       // лента: led, color, mode_color (LedStrip.h)
        static constexpr const char* FENCE_KEY = "fence";   // поле и запретные зоны геозабора (GeoZones.h)

        using BuildOverrides = void (*)(BuildSpec&);

        CopterParams()
        {
            for (uint16_t i = 0; i < PARAM_COUNT; ++i) tableDefaults[i] = paramTable()[i].def;
            uint8_t n = 0;
            fileBuild = buildCatalog(n)[0];
            clearValues();
            refreshDefaults();
        }

        // Описание коптера из прошивки (сборка с поправками CopterConfig.h) ->
        // модельная настройка (перебор контура — долго) и умолчания.
        // Заданное руками не трогается. overrides — те же поправки для
        // другой сборки, выбранной в CLI (copter_build).
        void begin(const BuildSpec& b, float loop, EscProtocol escProtocol, BuildOverrides overrides = nullptr)
        {
            fileBuild = b;
            fileOverrides = overrides;
            loopHz = loop;
            tableDefaults[PARAM_MOTOR_PWM_PROTOCOL] = static_cast<float>(escProtocol);
            uint8_t n = 0;
            const BuildSpec* c = buildCatalog(n);
            fileIndex = 0;
            for (uint8_t i = 0; i < n; ++i)
            {
                if (b.id && strcmp(c[i].id, b.id) == 0) fileIndex = i;
            }
            tableDefaults[PARAM_COPTER_BUILD] = fileIndex;
            begun = true;
            haveModel = false;
            refreshDefaults();
            updateModel();
        }

        // Умолчание из таблицы, которое знает только прошивка (протокол приёмника).
        void setTableDefault(ParamId id, float v)
        {
            if (id >= PARAM_COUNT || paramInfo(id).from != ParamDefault::TABLE) return;
            tableDefaults[id] = v;
            refreshDefaults();
        }

        const CopterTune& modelTune() const { return model; }

        // Описание коптера: сборка copter_build (с поправками прошивки) и
        // заданное в CLI поверх.
        // Фильтр в чипе гироскопа (065): таблица драйвера IMU (полоса, задержка
        // по пунктам gyro_hardware_lpf), nullptr — чип неизвестен. Склейка
        // задаёт её после begin() датчика.
        void setGyroChipFilter(const imu::HardwareLpfSpec* table) { chipLpf = table; }
        const imu::HardwareLpfSpec* gyroChipFilter() const { return chipLpf; }

        // Задержка фильтра чипа для модели контура: у NORMAL — те же 0.5 мс, что
        // модель считала всегда, другие пункты — в той же доле, что у чипа.
        float gyroChipDelayS() const
        {
            if (!chipLpf || chipLpf[0].delayUs == 0) return imu::DEFAULT_CHIP_DELAY_S;
            const uint8_t i = static_cast<uint8_t>(value(PARAM_GYRO_HARDWARE_LPF));
            if (i >= imu::HARDWARE_LPF_COUNT) return imu::DEFAULT_CHIP_DELAY_S;
            return imu::DEFAULT_CHIP_DELAY_S * static_cast<float>(chipLpf[i].delayUs) / static_cast<float>(chipLpf[0].delayUs);
        }

        BuildSpec buildSpec() const
        {
            const BuildSpec base = baseBuild(static_cast<uint8_t>(value(PARAM_COPTER_BUILD)));
            BuildSpec b = base;
            b.massG = value(PARAM_COPTER_MASS_G);
            b.wheelbaseMm = value(PARAM_COPTER_WHEELBASE_MM);
            b.prop.diameterIn = value(PARAM_PROP_DIAMETER_IN);
            b.prop.pitchIn = value(PARAM_PROP_PITCH_IN);
            b.prop.blades = static_cast<uint8_t>(value(PARAM_PROP_BLADES));
            b.motor.statorWidthMm = value(PARAM_MOTOR_STATOR_MM);
            b.motor.statorHeightMm = value(PARAM_MOTOR_HEIGHT_MM);
            b.motor.kv = value(PARAM_MOTOR_KV);
            b.battery.cells = static_cast<uint8_t>(value(PARAM_BATTERY_CELLS));
            b.battery.capacityMah = static_cast<uint16_t>(value(PARAM_BATTERY_MAH));
            b.propsOut = value(PARAM_PROPS_OUT) > 0.5f;
            b.battery.chemistry = chemistry();
            b.battery.voltsPerCellLoaded = cellVoltages(b.battery.chemistry).loaded;
            // другой винт или мотор — масса заново по размеру
            if (b.prop.diameterIn != base.prop.diameterIn || b.prop.blades != base.prop.blades) b.prop.massG = 0;
            if (b.motor.statorWidthMm != base.motor.statorWidthMm || b.motor.statorHeightMm != base.motor.statorHeightMm)
                b.motor.massG = 0;
            return b;
        }

        // Описание поменялось — модель заново (долго; только без ARM).
        // true — пересчитана.
        bool updateModel()
        {
            if (!begun) return false;
            const BuildSpec b = buildSpec();
            const EscProtocol esc = escProtocol();
            if (haveModel && sameBuild(b, modelSpec) && esc == modelEsc) return false;
            model = deriveTune(b, loopHz, esc);
            modelSpec = b;
            modelEsc = esc;
            haveModel = true;
            refreshDefaults();
            return true;
        }

        BatteryChemistry chemistry() const
        {
            return static_cast<BatteryChemistry>(static_cast<uint8_t>(value(PARAM_BATTERY_CHEMISTRY)));
        }

        // Батарея: масштабы, пороги, банки и ёмкость — монитору (Battery.h).
        // Защита по току (copter/EscGuard.h); моторов — из рамы.
        EscGuardConfig escGuardConfig(uint8_t motors) const
        {
            EscGuardConfig c;
            c.escContinuousA = value(PARAM_ESC_CURRENT_A);
            c.escBurstA = value(PARAM_ESC_BURST_CURRENT_A);
            c.overloadS = value(PARAM_ESC_OVERLOAD_TIME) * 0.1f;
            c.batteryC = value(PARAM_BATTERY_C_RATING);
            const float capacity = value(PARAM_BAT_CAPACITY);
            c.batteryMah = capacity > 0.0f ? capacity : value(PARAM_BATTERY_MAH);
            c.motors = motors;
            c.currentLimitA = value(PARAM_CURRENT_LIMIT_A);
            return c;
        }

        // Компас: установка, склонение, калибровка (copter/Compass.h).
        CompassSettings compassSettings() const
        {
            CompassSettings c;
            c.align = static_cast<MagAlign>(static_cast<uint8_t>(value(PARAM_ALIGN_MAG)));
            c.declinationDeg = value(PARAM_MAG_DECLINATION) * 0.1f;
            c.autoDeclination = value(PARAM_MAG_DECLINATION_AUTO) != 0.0f;
            for (uint8_t i = 0; i < 3; ++i)
            {
                c.zero[i] = value(static_cast<ParamId>(PARAM_MAG_ZERO_X + i)) * 0.1f;
                c.scale[i] = value(static_cast<ParamId>(PARAM_MAG_SCALE_X + i)) * 0.001f;
            }
            return c;
        }

        RssiConfig rssiConfig() const
        {
            RssiConfig c;
            c.channel = static_cast<uint8_t>(value(PARAM_RSSI_CHANNEL));
            c.scale = static_cast<uint8_t>(value(PARAM_RSSI_SCALE));
            c.offset = static_cast<int8_t>(value(PARAM_RSSI_OFFSET));
            c.invert = value(PARAM_RSSI_INVERT) > 0.5f;
            c.frameErrors = value(PARAM_RSSI_SRC_FRAME_ERRORS) > 0.5f;
            return c;
        }

        // Запас до возврата (copter/ReturnBudget.h): путь — как полетит GPS Rescue, батарея — её настройки.
        // Банок — сколько насчитал BatteryMonitor (battery_cells = 0 — сам).
        ReturnBudgetSettings returnBudgetSettings(uint8_t cells) const
        {
            ReturnBudgetSettings r;
            r.groundSpeed = value(PARAM_GPS_RESCUE_GROUND_SPEED) * 0.01f;
            r.maxAngleDeg = value(PARAM_GPS_RESCUE_MAX_ANGLE);
            r.returnAltM = value(PARAM_GPS_RESCUE_RETURN_ALT);
            r.ascendRate = value(PARAM_GPS_RESCUE_ASCEND_RATE) * 0.01f;
            r.descendRate = value(PARAM_GPS_RESCUE_DESCEND_RATE) * 0.01f;
            r.minStartDistM = value(PARAM_GPS_RESCUE_MIN_START_DIST);
            const float capacity = value(PARAM_BAT_CAPACITY);
            r.capacityMah = capacity > 0.0f ? capacity : value(PARAM_BATTERY_MAH);
            r.marginPct = value(PARAM_RTH_ENERGY_MARGIN);
            r.cells = cells;
            r.minCellVolts = value(PARAM_VBAT_MIN_CELL_VOLTAGE) * 0.01f;
            return r;
        }

        BatteryConfig batteryConfig() const
        {
            BatteryConfig c;
            c.vbatScale = value(PARAM_VBAT_SCALE);
            c.vbatDivider = value(PARAM_VBAT_DIVIDER);
            c.vbatMultiplier = value(PARAM_VBAT_MULTIPLIER);
            c.voltageSensor = static_cast<VoltageMeter>(static_cast<uint8_t>(value(PARAM_BATTERY_METER))) == VoltageMeter::ADC_PIN;
            c.ibataScale = value(PARAM_IBATA_SCALE);
            c.ibataOffsetMv = value(PARAM_IBATA_OFFSET);
            c.currentSensor = static_cast<CurrentMeter>(static_cast<uint8_t>(value(PARAM_CURRENT_METER))) == CurrentMeter::ADC_PIN;
            c.voltageFromEsc = static_cast<VoltageMeter>(static_cast<uint8_t>(value(PARAM_BATTERY_METER))) == VoltageMeter::ESC_SENSOR;
            c.currentFromEsc = static_cast<CurrentMeter>(static_cast<uint8_t>(value(PARAM_CURRENT_METER))) == CurrentMeter::ESC_SENSOR;
            const float forced = value(PARAM_FORCE_BATTERY_CELL_COUNT);
            c.cells = static_cast<uint8_t>(forced > 0.0f ? forced : value(PARAM_BATTERY_CELLS));
            const float capacity = value(PARAM_BAT_CAPACITY);
            c.capacityMah = capacity > 0.0f ? capacity : value(PARAM_BATTERY_MAH);
            c.minCellVolts = value(PARAM_VBAT_MIN_CELL_VOLTAGE) * 0.01f;
            c.warningCellVolts = value(PARAM_VBAT_WARNING_CELL_VOLTAGE) * 0.01f;
            c.maxCellVolts = value(PARAM_VBAT_MAX_CELL_VOLTAGE) * 0.01f;
            c.fullCellVolts = value(PARAM_VBAT_FULL_CELL_VOLTAGE) * 0.01f;
            c.detectCellVolts = value(PARAM_VBAT_DETECT_CELL_VOLTAGE) * 0.01f;
            c.hysteresisVolts = value(PARAM_VBAT_HYSTERESIS) * 0.01f;
            c.warningDelayS = value(PARAM_VBAT_DURATION_FOR_WARNING) * 0.1f;
            c.criticalDelayS = value(PARAM_VBAT_DURATION_FOR_CRITICAL) * 0.1f;
            c.useVbatAlerts = value(PARAM_USE_VBAT_ALERTS) > 0.5f;
            c.useCbatAlerts = value(PARAM_USE_CBAT_ALERTS) > 0.5f;
            c.cbatAlertPercent = value(PARAM_CBAT_ALERT_PERCENT);
            c.lvcPercent = value(PARAM_VBAT_CUTOFF_PERCENT);
            c.displayLpfPeriod = value(PARAM_VBAT_DISPLAY_LPF_PERIOD);
            c.sagLpfPeriod = value(PARAM_VBAT_SAG_LPF_PERIOD);
            c.ibatLpfPeriod = value(PARAM_IBAT_LPF_PERIOD);
            return c;
        }

        // Настройки контроллера, которые задаёт реестр: батарея ниже порога
        // «пора домой» без нагрузки — не армить; ARM, runaway, failsafe.
        void applyTo(CopterSettings& s) const
        {
            s.minCellVolts = value(PARAM_VBAT_WARNING_CELL_VOLTAGE) * 0.01f;
            s.smallAngleDeg = value(PARAM_SMALL_ANGLE);
            s.levelTrimRollDeg = value(PARAM_ACC_TRIM_ROLL) * 0.1f;
            s.levelTrimPitchDeg = value(PARAM_ACC_TRIM_PITCH) * 0.1f;
            s.attitudeEkf = value(PARAM_ATTITUDE_FILTER) > 0.5f;
            s.dragCoef = value(PARAM_ATTITUDE_DRAG) * 0.001f;
            s.accLpfHz = value(PARAM_ACC_LPF_HZ);
            s.imuAlign.alignRollDeg = static_cast<int16_t>(value(PARAM_ALIGN_BOARD_ROLL));
            s.imuAlign.alignPitchDeg = static_cast<int16_t>(value(PARAM_ALIGN_BOARD_PITCH));
            s.imuAlign.alignYawDeg = static_cast<int16_t>(value(PARAM_ALIGN_BOARD_YAW));
            {
                int16_t zero[3];
                bool done = false;
                parseAccCalibration(text(PARAM_ACC_CALIBRATION, 0), zero, done);
                for (int i = 0; i < 3; ++i) s.imuAlign.accZeroG[i] = zero[i] / 2048.0f;
            }
            s.imuAlign.gyroOffsetYawDps = value(PARAM_GYRO_OFFSET_YAW) * 0.01f;
            s.dcmKp = value(PARAM_IMU_DCM_KP) * 0.0001f;
            s.dcmKi = value(PARAM_IMU_DCM_KI) * 0.0001f;
            s.yawSpin = static_cast<YawSpinMode>(static_cast<int>(value(PARAM_YAW_SPIN_RECOVERY)));
            s.yawSpinThresholdDps = value(PARAM_YAW_SPIN_THRESHOLD);
            s.chirp.amplitude[0] = value(PARAM_CHIRP_AMPLITUDE_ROLL) * 0.001f;
            s.chirp.amplitude[1] = value(PARAM_CHIRP_AMPLITUDE_PITCH) * 0.001f;
            s.chirp.amplitude[2] = value(PARAM_CHIRP_AMPLITUDE_YAW) * 0.001f;
            s.chirp.startHz = value(PARAM_CHIRP_FREQUENCY_START_DECI_HZ) * 0.1f;
            s.chirp.endHz = value(PARAM_CHIRP_FREQUENCY_END_DECI_HZ) * 0.1f;
            s.chirp.seconds = value(PARAM_CHIRP_TIME_SECONDS);
            s.chirp.leadHz = value(PARAM_CHIRP_LEAD_FREQ_HZ);
            s.chirp.lagHz = value(PARAM_CHIRP_LAG_FREQ_HZ);
            s.autoDisarmS = value(PARAM_AUTO_DISARM_DELAY);
            s.runawayPrevention = value(PARAM_RUNAWAY_TAKEOFF_PREVENTION) > 0.5f;
            s.runawayDeactivateS = value(PARAM_RUNAWAY_TAKEOFF_DEACTIVATE_DELAY) * 0.001f;
            s.runawayDeactivateThrottle = value(PARAM_RUNAWAY_TAKEOFF_DEACTIVATE_THROTTLE) * 0.01f;
            s.failsafeDelayS = value(PARAM_FAILSAFE_DELAY) * 0.1f;
            s.failsafeLandingS = value(PARAM_FAILSAFE_LANDING_TIME);
            s.failsafeThrottle = (value(PARAM_FAILSAFE_THROTTLE) - 1000.0f) * 0.001f;
            s.failsafeThrottleLowS = value(PARAM_FAILSAFE_THROTTLE_LOW_DELAY) * 0.1f;
            s.failsafeRecoveryS = value(PARAM_FAILSAFE_RECOVERY_DELAY) * 0.1f;
            s.failsafeStickThreshold = value(PARAM_FAILSAFE_STICK_THRESHOLD) * 0.01f;
            s.failsafeProcedure = static_cast<FailsafeProcedure>(static_cast<uint8_t>(value(PARAM_FAILSAFE_PROCEDURE)));
            s.failsafeSwitchMode = static_cast<FailsafeSwitchMode>(static_cast<uint8_t>(value(PARAM_FAILSAFE_SWITCH_MODE)));
            s.training.enabled = value(PARAM_TRAINING_LIMITS) > 0.5f;
            s.training.maxAltM = value(PARAM_TRAINING_MAX_ALT);
            s.training.maxDistM = value(PARAM_TRAINING_MAX_DIST);
            s.training.maxAngleDeg = value(PARAM_TRAINING_MAX_ANGLE);
            s.training.maxSpeedMs = value(PARAM_TRAINING_MAX_SPEED) / 3.6f;
            s.geofence.enabled = value(PARAM_GEOFENCE) > 0.5f;
            s.geofence.radiusM = value(PARAM_GEOFENCE_RADIUS);
            s.geofence.ceilingM = value(PARAM_GEOFENCE_ALT);
            s.geofence.noGps = static_cast<GeofenceNoGps>(static_cast<uint8_t>(value(PARAM_GEOFENCE_NO_GPS)));
            s.geofence.zones = &geoZones;
            s.airmodeStartThrottle = value(PARAM_AIRMODE_START_THROTTLE_PERCENT) * 0.01f;
            s.mixerType = static_cast<MixerType>(static_cast<uint8_t>(value(PARAM_MIXER_TYPE)));
            s.turtle.otherMotors = value(PARAM_CRASHFLIP_MOTOR_PERCENT) * 0.01f;
            s.turtle.expo = value(PARAM_CRASHFLIP_EXPO) * 0.01f;
            RcSmoothingSettings& rs = s.rcSmoothing;
            rs.enabled = value(PARAM_RC_SMOOTHING) > 0.5f;
            rs.autoFactor = static_cast<uint8_t>(value(PARAM_RC_SMOOTHING_AUTO_FACTOR));
            rs.autoFactorThrottle = static_cast<uint8_t>(value(PARAM_RC_SMOOTHING_AUTO_FACTOR_THROTTLE));
            rs.setpointCutoffHz = static_cast<uint16_t>(value(PARAM_RC_SMOOTHING_SETPOINT_CUTOFF));
            rs.throttleCutoffHz = static_cast<uint16_t>(value(PARAM_RC_SMOOTHING_THROTTLE_CUTOFF));
            rs.deadband = static_cast<uint8_t>(value(PARAM_DEADBAND));
            rs.yawDeadband = static_cast<uint8_t>(value(PARAM_YAW_DEADBAND));
            GpsRescueSettings& r = s.rescue;
            r.minStartDistM = value(PARAM_GPS_RESCUE_MIN_START_DIST);
            r.altMode = static_cast<RescueAltMode>(static_cast<uint8_t>(value(PARAM_GPS_RESCUE_ALT_MODE)));
            r.initialClimbM = value(PARAM_GPS_RESCUE_INITIAL_CLIMB);
            r.ascendRate = value(PARAM_GPS_RESCUE_ASCEND_RATE) * 0.01f;
            r.returnAltM = value(PARAM_GPS_RESCUE_RETURN_ALT);
            r.groundSpeed = value(PARAM_GPS_RESCUE_GROUND_SPEED) * 0.01f;
            r.maxAngleDeg = value(PARAM_GPS_RESCUE_MAX_ANGLE);
            r.yawP = value(PARAM_GPS_RESCUE_YAW_P);
            r.descentDistM = value(PARAM_GPS_RESCUE_DESCENT_DIST);
            r.descendRate = value(PARAM_GPS_RESCUE_DESCEND_RATE) * 0.01f;
            r.landingAltM = value(PARAM_GPS_RESCUE_LANDING_ALT);
            r.minSats = static_cast<uint8_t>(value(PARAM_GPS_RESCUE_MIN_SATS));
            r.sanity = static_cast<RescueSanity>(static_cast<uint8_t>(value(PARAM_GPS_RESCUE_SANITY_CHECKS)));
            r.allowArmingWithoutFix = value(PARAM_GPS_RESCUE_ALLOW_ARMING_WITHOUT_FIX) > 0.5f;
            r.velocityP = value(PARAM_GPS_RESCUE_VELOCITY_P);
            r.velocityI = value(PARAM_GPS_RESCUE_VELOCITY_I);
            r.velocityD = value(PARAM_GPS_RESCUE_VELOCITY_D);
            // удержание высоты и позиции (BF 2025: alt_hold_*, pos_hold_*, autopilot_*)
            AltitudeController::Settings& a = s.alt;
            const AltitudeController::Settings base;   // расчётные усиления — это 15 единиц BF
            a.maxClimb = value(PARAM_ALT_HOLD_ADJUST_RATE) * 0.1f;
            a.maxDescent = 0.6f * a.maxClimb;
            a.deadband = value(PARAM_ALT_HOLD_DEADBAND) * 0.005f;   // % хода — поровну в обе стороны от центра
            a.posGain = base.posGain * value(PARAM_AUTOPILOT_ALTITUDE_P) / 15.0f;
            a.hoverIGain = base.hoverIGain * value(PARAM_AUTOPILOT_ALTITUDE_I) / 15.0f;
            a.velGain = base.velGain * value(PARAM_AUTOPILOT_ALTITUDE_D) / 15.0f;
            a.ffGain = base.ffGain * value(PARAM_AUTOPILOT_ALTITUDE_F) / 15.0f;
            a.throttleMin = (value(PARAM_AUTOPILOT_THROTTLE_MIN) - 1000.0f) * 0.001f;
            a.throttleMax = (value(PARAM_AUTOPILOT_THROTTLE_MAX) - 1000.0f) * 0.001f;
            const float hoverUs = value(PARAM_AUTOPILOT_HOVER_THROTTLE);
            s.hoverThrottle = hoverUs >= 1050.0f ? (hoverUs - 1000.0f) * 0.001f : 0.0f;
            PosHoldSettings& ph = s.posHold;
            ph.adjustRate = value(PARAM_POS_HOLD_ADJUST_RATE) * 0.1f;
            ph.deadband = value(PARAM_POS_HOLD_DEADBAND) * 0.01f;
            ph.withoutMag = value(PARAM_POS_HOLD_WITHOUT_MAG) > 0.5f;
            ph.maxAngleDeg = value(PARAM_AUTOPILOT_MAX_ANGLE);
            ph.p = value(PARAM_AUTOPILOT_POSITION_P);
            ph.i = value(PARAM_AUTOPILOT_POSITION_I);
            ph.d = value(PARAM_AUTOPILOT_POSITION_D);
            ph.a = value(PARAM_AUTOPILOT_POSITION_A);
            ph.cutoffHz = value(PARAM_AUTOPILOT_POSITION_CUTOFF) * 0.01f;
            s.posHoldMinSats = static_cast<uint8_t>(value(PARAM_GPS_MINIMUM_SATS));
            s.gpsSpoofDetect = value(PARAM_GPS_SPOOF_DETECT) > 0.5f;
            s.deadReck.maxS = value(PARAM_DEADRECK_MAX_S);
            s.rescue.breadcrumbs = value(PARAM_RTH_BREADCRUMBS) > 0.5f;
            s.rescue.pathM = value(PARAM_RTH_PATH_M);
        }

        // Пульт: карта каналов, rxrange, таблица aux.
        RcConfig& rc() { return rcConfig; }
        const RcConfig& rc() const { return rcConfig; }
        GeoZoneTable& zones() { return geoZones; }
        const GeoZoneTable& zones() const { return geoZones; }
        AdjRangeTable& adjRanges() { return adjTable; }
        const AdjRangeTable& adjRanges() const { return adjTable; }
        led::LedStripConfig& ledStrip() { return ledTable; }
        const led::LedStripConfig& ledStrip() const { return ledTable; }

        // Поля ящика: debug_mode и blackbox_disable_*.
        LogFields logFields() const
        {
            LogFields f;
            const uint8_t m = static_cast<uint8_t>(value(PARAM_DEBUG_MODE));
            f.debug = value(PARAM_BLACKBOX_DISABLE_DEBUG) > 0.5f || m >= static_cast<uint8_t>(DebugMode::COUNT)
                          ? DebugMode::NONE
                          : static_cast<DebugMode>(m);
            f.pids = value(PARAM_BLACKBOX_DISABLE_PIDS) < 0.5f;
            f.gps = value(PARAM_BLACKBOX_DISABLE_GPS) < 0.5f;
            return f;
        }

        // ---- профили ----
        uint8_t pidProfile() const { return pidIndex; }
        uint8_t rateProfile() const { return rateIndex; }
        bool selectPidProfile(uint8_t n)
        {
            if (n >= PROFILES) return false;
            pidIndex = n;
            return true;
        }
        bool selectRateProfile(uint8_t n)
        {
            if (n >= PROFILES) return false;
            rateIndex = n;
            return true;
        }

        // Профиль, в котором сейчас работает настройка (общие — 0).
        uint8_t activeSlot(ParamId id) const
        {
            switch (paramInfo(id).scope)
            {
                case ParamScope::PID_PROFILE: return pidIndex;
                case ParamScope::RATE_PROFILE: return rateIndex;
                case ParamScope::MASTER:
                default: return 0;
            }
        }

        // ---- значения ----
        // Умолчание в профиле: у P/I/D/F и d_min оно своё в каждом
        // PID-профиле (ползунки simplified_* — множители поверх модели/BF).
        float defaultIn(ParamId id, uint8_t slot) const
        {
            const int k = scaledIndex(id);
            return k >= 0 && slot < PROFILES ? scaledDefaults[k][slot] : defaults[id];
        }
        float defaultValue(ParamId id) const { return defaultIn(id, activeSlot(id)); }

        // Множитель ползунков simplified_* для члена PID на оси (1 — не трогают).
        float simplifiedFactor(uint8_t slot, uint8_t axis, PidTerm term) const
        {
            const auto pct = [&](ParamId id) { return valueIn(id, slot) / 100.0f; };
            const SimplifiedMode mode = static_cast<SimplifiedMode>(static_cast<uint8_t>(valueIn(PARAM_SIMPLIFIED_PIDS_MODE, slot)));
            if (mode == SimplifiedMode::OFF || (mode == SimplifiedMode::RP && axis == 2)) return 1.0f;
            const bool pitch = axis == 1;
            const float master = pct(PARAM_SIMPLIFIED_MASTER_MULTIPLIER);
            switch (term)
            {
                case PidTerm::P: return master * pct(PARAM_SIMPLIFIED_PI_GAIN) * (pitch ? pct(PARAM_SIMPLIFIED_PITCH_PI_GAIN) : 1.0f);
                case PidTerm::I:
                    return master * pct(PARAM_SIMPLIFIED_PI_GAIN) * pct(PARAM_SIMPLIFIED_I_GAIN) *
                           (pitch ? pct(PARAM_SIMPLIFIED_PITCH_PI_GAIN) : 1.0f);
                case PidTerm::D: return master * pct(PARAM_SIMPLIFIED_D_GAIN) * (pitch ? pct(PARAM_SIMPLIFIED_PITCH_D_GAIN) : 1.0f);
                case PidTerm::F:
                default: return master * pct(PARAM_SIMPLIFIED_FEEDFORWARD_GAIN);
            }
        }
        bool isSet(ParamId id, uint8_t slot) const
        {
            if (paramInfo(id).type == ParamType::STRING)
            {
                const char* s = stringSlot(id, slot);
                return s && s[0] != '\0';
            }
            return slot < PROFILES && (setMask[id] >> slot) & 1u;
        }
        float valueIn(ParamId id, uint8_t slot) const { return isSet(id, slot) ? values[id][slot] : defaultIn(id, slot); }

        // auto_profile_cell_count: PID-профиль для батареи из стольких банок; -1 — такого нет.
        int profileForCells(uint8_t cells) const
        {
            for (uint8_t s = 0; s < PROFILES; ++s)
            {
                if (cells > 0 && lroundf(valueIn(PARAM_AUTO_PROFILE_CELL_COUNT, s)) == cells) return s;
            }
            return -1;
        }
        float value(ParamId id) const { return valueIn(id, activeSlot(id)); }

        const char* text(ParamId id, uint8_t slot) const
        {
            const char* s = stringSlot(id, slot);
            return s && s[0] ? s : textDefault(id);
        }

        // Умолчание строки (пустая строка в хранилище — это оно).
        static const char* textDefault(ParamId id)
        {
            return id == PARAM_RPM_FILTER_WEIGHTS ? "100,100,100"
                   : id == PARAM_ACC_CALIBRATION  ? "0,0,0,0"
                   : id == PARAM_BEEPER_MELODY    ? MELODY_DEFAULT
                   : id == PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE ? cam::BUTTON_RES_DEFAULT
                                                  : "";
        }

        // Сколько букв помещается в строку настройки.
        static size_t textCapacity(ParamId id)
        {
            return id == PARAM_BEEPER_MELODY                       ? MELODY_TEXT_MAX
                   : id == PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE ? sizeof(camButtonText) - 1
                                                                  : NAME_LENGTH;
        }

        // camera_control_button_resistance -> PwmConfig (написано не так — умолчание).
        cam::PwmConfig cameraControl() const
        {
            cam::PwmConfig c;
            c.mode = static_cast<cam::PwmMode>(static_cast<uint8_t>(value(PARAM_CAMERA_CONTROL_MODE)));
            c.refVoltage = static_cast<uint16_t>(value(PARAM_CAMERA_CONTROL_REF_VOLTAGE));
            c.keyDelayMs = static_cast<uint16_t>(value(PARAM_CAMERA_CONTROL_KEY_DELAY));
            c.internalResistance = static_cast<uint16_t>(value(PARAM_CAMERA_CONTROL_INTERNAL_RESISTANCE));
            cam::parseResistances(text(PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE, 0), c.buttonResistance);
            c.inverted = value(PARAM_CAMERA_CONTROL_INVERTED) > 0.5f;
            return c;
        }

        // rpm_filter_weights: "a,b,c" (0..100) -> доли; false — не так написано.
        static bool rpmWeights(const char* s, float out[RPM_HARMONICS_MAX])
        {
            float w[RPM_HARMONICS_MAX];
            const char* p = s;
            for (uint8_t h = 0; h < RPM_HARMONICS_MAX; ++h)
            {
                char* end = nullptr;
                const long v = strtol(p, &end, 10);
                if (end == p || v < 0 || v > 100) return false;
                w[h] = v / 100.0f;
                while (*end == ' ') ++end;
                if (h + 1 < RPM_HARMONICS_MAX && *end != ',') return false;
                if (h + 1 == RPM_HARMONICS_MAX && *end != '\0') return false;
                p = end + 1;
            }
            for (uint8_t h = 0; h < RPM_HARMONICS_MAX; ++h) out[h] = w[h];
            return true;
        }

        // Сопротивление винтов, которое фильтр ориентации выучил в полёте
        // (copter/Attitude.h), 1/с — в настройку attitude_drag: следующий полёт
        // начнётся с него. false — менять нечего: отличие от записанного меньше
        // 5 % (флеш по пустякам не трогаем) или значение не годится.
        bool learnDrag(float perS)
        {
            const float learned = roundf(perS * 1000.0f);
            if (!(learned > 0.0f) || fabsf(learned - value(PARAM_ATTITUDE_DRAG)) < 0.05f * learned) return false;
            return setValue(PARAM_ATTITUDE_DRAG, 0, learned);
        }

        // Задать число (в границах, ENUM — номер значения). Равное
        // умолчанию — то же, что вернуть умолчание.
        bool setValue(ParamId id, uint8_t slot, float v)
        {
            const ParamInfo& info = paramInfo(id);
            if (slot >= PROFILES || info.type == ParamType::STRING || !(v >= info.min && v <= info.max)) return false;
            if (info.type != ParamType::FLOAT) v = roundf(v);
            if (v == defaultIn(id, slot))
            {
                setMask[id] &= static_cast<uint8_t>(~(1u << slot));
            }
            else
            {
                values[id][slot] = v;
                setMask[id] |= static_cast<uint8_t>(1u << slot);
            }
            if (movesDefaults(id)) refreshDefaults();
            return true;
        }

        bool setText(ParamId id, uint8_t slot, const char* s)
        {
            char* dst = stringSlot(id, slot);
            if (!dst || !s || strlen(s) > textCapacity(id) || strlen(s) > paramInfo(id).max) return false;
            strcpy(dst, s);
            return true;
        }

        void reset(ParamId id, uint8_t slot)
        {
            char* s = stringSlot(id, slot);
            if (s) s[0] = '\0';
            if (slot < PROFILES) setMask[id] &= static_cast<uint8_t>(~(1u << slot));
            if (movesDefaults(id)) refreshDefaults();
        }

        // Всё по умолчанию, профили 0, таблицы пульта пусты (как `defaults`
        // в BF). Модель — при следующем updateModel().
        void resetAll()
        {
            clearValues();
            rcConfig.reset();
            geoZones.reset();
            adjTable.clear();
            ledTable.reset();
            refreshDefaults();
        }

        // Всё по умолчанию, кроме группы keep (defaults nosave из diff BF не
        // трогает описание коптера — у BF его нет).
        void resetAllExcept(ParamGroup keep)
        {
            static float keptValues[PARAM_COUNT][PROFILES];
            static uint8_t keptMask[PARAM_COUNT];
            memcpy(keptValues, values, sizeof(values));
            memcpy(keptMask, setMask, sizeof(setMask));
            resetAll();
            for (uint16_t i = 0; i < PARAM_COUNT; ++i)
            {
                if (paramInfo(static_cast<ParamId>(i)).group != keep) continue;
                memcpy(values[i], keptValues[i], sizeof(values[i]));
                setMask[i] = keptMask[i];
            }
            refreshDefaults();
        }

        // motor_pwm_protocol (073): умолчание — протокол из файла платы.
        EscProtocol escProtocol() const
        {
            const uint8_t p = static_cast<uint8_t>(value(PARAM_MOTOR_PWM_PROTOCOL));
            return p <= static_cast<uint8_t>(EscProtocol::DSHOT600) ? static_cast<EscProtocol>(p) : EscProtocol::ONESHOT125;
        }

        // pinio_box / pinio_config (167): ножки PINIO 1…4 платы, как в BF.
        // Пусто — как в файле платы (boardBox / boardInverted); не названные — тоже.
        static constexpr uint8_t PINIO_COUNT = 4;
        static constexpr uint8_t PINIO_OUT = 0x01, PINIO_INVERTED = 0x80;   // биты pinio_config BF
        uint8_t pinioBox(uint8_t i, uint8_t boardBox) const
        {
            uint8_t v[PINIO_COUNT];
            return pinioValue(PARAM_PINIO_BOX, i, v) ? v[i] : boardBox;
        }
        uint8_t pinioConfig(uint8_t i, bool boardInverted) const
        {
            uint8_t v[PINIO_COUNT];
            return pinioValue(PARAM_PINIO_CONFIG, i, v) ? v[i] : static_cast<uint8_t>(boardInverted ? PINIO_OUT | PINIO_INVERTED : PINIO_OUT);
        }
        // "a,b,c,d" (0..255, до четырёх) -> значения, count — сколько названо
        // (остальные — как в файле платы). false — не так написано.
        static bool pinioList(const char* s, uint8_t out[PINIO_COUNT], uint8_t* count = nullptr)
        {
            const char* p = s ? s : "";
            uint8_t n = 0;
            while (*p == ' ') ++p;
            while (*p)
            {
                char* end = nullptr;
                const long v = strtol(p, &end, 10);
                if (end == p || v < 0 || v > 255 || n >= PINIO_COUNT) return false;
                out[n++] = static_cast<uint8_t>(v);
                while (*end == ' ') ++end;
                if (*end == ',') ++end;
                else if (*end != '\0') return false;
                p = end;
                while (*p == ' ') ++p;
            }
            if (count) *count = n;
            for (uint8_t i = n; i < PINIO_COUNT; ++i) out[i] = 0;
            return n > 0;
        }
        bool pinioValue(ParamId id, uint8_t i, uint8_t v[PINIO_COUNT]) const
        {
            uint8_t n = 0;
            return i < PINIO_COUNT && pinioList(text(id, 0), v, &n) && i < n;
        }

        // motor_output_reordering (076): на какой выход идёт мотор i.
        // Строка не разобралась — по порядку (parse() такую не пропустит).
        uint8_t motorOutput(uint8_t motor) const
        {
            uint8_t order[MAX_MOTOR_OUTPUTS];
            motorOrder(text(PARAM_MOTOR_OUTPUT_REORDERING, 0), order);
            return motor < MAX_MOTOR_OUTPUTS ? order[motor] : motor;
        }

        // "a,b,c…" (0..7, без повторов, до 8 чисел) -> выход каждого мотора;
        // остальные — свободные выходы по возрастанию. Пусто — по порядку. false — не так написано.
        static constexpr uint8_t MAX_MOTOR_OUTPUTS = 8;
        static bool motorOrder(const char* s, uint8_t out[MAX_MOTOR_OUTPUTS])
        {
            uint8_t o[MAX_MOTOR_OUTPUTS];
            for (uint8_t i = 0; i < MAX_MOTOR_OUTPUTS; ++i) o[i] = i;
            const char* p = s ? s : "";
            while (*p == ' ') ++p;
            uint8_t n = 0;
            uint8_t used = 0;
            bool ok = true;
            while (*p && ok)
            {
                char* end = nullptr;
                const long v = strtol(p, &end, 10);
                if (end == p || v < 0 || v >= MAX_MOTOR_OUTPUTS || n >= MAX_MOTOR_OUTPUTS || (used & (1u << v)))
                {
                    ok = false;
                    break;
                }
                used = static_cast<uint8_t>(used | (1u << v));
                o[n++] = static_cast<uint8_t>(v);
                while (*end == ' ') ++end;
                if (*end == ',') ++end;
                else if (*end != '\0') ok = false;
                p = end;
                while (*p == ' ') ++p;
            }
            // не названные моторы — на свободные выходы по возрастанию (перестановка без повторов)
            uint8_t next = 0;
            for (uint8_t i = n; i < MAX_MOTOR_OUTPUTS && ok; ++i)
            {
                while (used & (1u << next)) ++next;
                o[i] = next;
                used = static_cast<uint8_t>(used | (1u << next));
            }
            for (uint8_t i = 0; i < MAX_MOTOR_OUTPUTS; ++i) out[i] = ok ? o[i] : i;
            return ok;
        }

        TuneSource source() const { return static_cast<TuneSource>(static_cast<uint8_t>(value(PARAM_TUNE_SOURCE))); }

        // ---- текст, как в CLI ----

        // Разобрать и задать. false — в error почему (по-русски).
        bool parse(ParamId id, uint8_t slot, const char* textIn, char* error, size_t errorSize)
        {
            const ParamInfo& info = paramInfo(id);
            char buf[TEXT_MAX + 2];   // на букву длиннее — чтобы «слишком длинно» не обрезалось молча
            trimCopy(textIn, buf, sizeof(buf));
            switch (info.type)
            {
                case ParamType::STRING:
                {
                    const char* s = strcmp(buf, "-") == 0 ? "" : buf;
                    if (id == PARAM_ACC_CALIBRATION && *s)
                    {
                        int16_t zero[3];
                        bool done = false;
                        if (!parseAccCalibration(s, zero, done))
                        {
                            snprintf(error, errorSize, "четыре целых x,y,z,флаг: x..z от -999 до 999, флаг 0 или 1, например 12,-5,30,1");
                            return false;
                        }
                        formatAccCalibration(zero, done, buf, sizeof(buf));
                        s = strcmp(buf, "0,0,0,0") == 0 ? "" : buf;
                    }
                    if (id == PARAM_MOTOR_OUTPUT_REORDERING && *s)
                    {
                        uint8_t order[MAX_MOTOR_OUTPUTS];
                        if (!motorOrder(s, order))
                        {
                            snprintf(error, errorSize, "номера выходов 0..7 через запятую без повторов, например 1,0,2,3");
                            return false;
                        }
                        // как пишет BF; по порядку — то же, что пусто
                        size_t len = 0;
                        bool identity = true;
                        for (uint8_t i = 0; i < MAX_MOTOR_OUTPUTS; ++i)
                        {
                            identity = identity && order[i] == i;
                            len += static_cast<size_t>(snprintf(buf + len, sizeof(buf) - len, i ? ",%u" : "%u", order[i]));
                        }
                        s = identity ? "" : buf;
                    }
                    if ((id == PARAM_PINIO_BOX || id == PARAM_PINIO_CONFIG) && *s)
                    {
                        uint8_t v[PINIO_COUNT], n = 0;
                        if (!pinioList(s, v, &n))
                        {
                            snprintf(error, errorSize, "до четырёх чисел 0..255 через запятую, например %s",
                                     id == PARAM_PINIO_BOX ? "40,41,255,255" : "1,129,1,1");
                            return false;
                        }
                        size_t len = 0;
                        for (uint8_t i = 0; i < n; ++i)
                            len += static_cast<size_t>(snprintf(buf + len, sizeof(buf) - len, i ? ",%u" : "%u", v[i]));
                        s = buf;
                    }
                    if (id == PARAM_BEEPER_MELODY && *s)
                    {
                        MelodyError e;
                        if (strlen(s) <= MELODY_TEXT_MAX && !checkRtttl(s, &e))
                        {
                            snprintf(error, errorSize, "мелодия RTTTL, символ %u: %s", static_cast<unsigned>(e.at + 1), e.text);
                            return false;
                        }
                        if (strcmp(s, MELODY_DEFAULT) == 0) s = "";
                    }
                    if (id == PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE && *s)
                    {
                        uint16_t r[cam::KEY_COUNT];
                        if (!cam::parseResistances(s, r))
                        {
                            snprintf(error, errorSize, "пять чисел 0..9999 (×100 Ом) через запятую, например 450,270,150,68,0");
                            return false;
                        }
                        snprintf(buf, sizeof(buf), "%u,%u,%u,%u,%u", r[0], r[1], r[2], r[3], r[4]);
                        s = strcmp(buf, textDefault(id)) == 0 ? "" : buf;
                    }
                    if (id == PARAM_RPM_FILTER_WEIGHTS && *s)
                    {
                        float w[RPM_HARMONICS_MAX];
                        if (!rpmWeights(s, w))
                        {
                            snprintf(error, errorSize, "три числа 0..100 через запятую, например 100,100,100");
                            return false;
                        }
                        // как пишет BF; равное умолчанию — то же, что умолчание
                        snprintf(buf, sizeof(buf), "%d,%d,%d", static_cast<int>(lroundf(w[0] * 100.0f)),
                                 static_cast<int>(lroundf(w[1] * 100.0f)), static_cast<int>(lroundf(w[2] * 100.0f)));
                        s = strcmp(buf, textDefault(id)) == 0 ? "" : buf;
                    }
                    if (setText(id, slot, s)) return true;
                    snprintf(error, errorSize, "не длиннее %d символов", static_cast<int>(info.max));
                    return false;
                }
                case ParamType::ENUM:
                {
                    for (uint8_t i = 0; i < info.optionCount; ++i)
                    {
                        if (sameText(buf, info.options[i])) return setValue(id, slot, i);
                    }
                    int n = snprintf(error, errorSize, "допустимо:");
                    for (uint8_t i = 0; i < info.optionCount && n > 0 && static_cast<size_t>(n) < errorSize; ++i)
                    {
                        n += snprintf(error + n, errorSize - n, "%s %s", i ? "," : "", info.options[i]);
                    }
                    return false;
                }
                case ParamType::INT:
                case ParamType::FLOAT:
                default:
                {
                    char* end = nullptr;
                    const float v = info.type == ParamType::INT ? static_cast<float>(strtol(buf, &end, 10)) : strtof(buf, &end);
                    if (end != buf && *end == '\0' && setValue(id, slot, v)) return true;
                    char lo[16], hi[16];
                    formatNumber(info, info.min, lo, sizeof(lo));
                    formatNumber(info, info.max, hi, sizeof(hi));
                    snprintf(error, errorSize, "допустимо %s - %s", lo, hi);
                    return false;
                }
            }
        }

        void format(ParamId id, uint8_t slot, char* out, size_t size) const
        {
            const ParamInfo& info = paramInfo(id);
            if (info.type == ParamType::STRING)
            {
                snprintf(out, size, "%s", text(id, slot));
                return;
            }
            formatNumber(info, valueIn(id, slot), out, size);
        }

        void formatDefault(ParamId id, char* out, size_t size) const
        {
            const ParamInfo& info = paramInfo(id);
            if (info.type == ParamType::STRING)
            {
                snprintf(out, size, "%s", textDefault(id));
                return;
            }
            formatNumber(info, defaultValue(id), out, size);
        }

        static void formatNumber(const ParamInfo& info, float v, char* out, size_t size)
        {
            if (info.type == ParamType::ENUM)
            {
                const uint8_t i = static_cast<uint8_t>(v);
                snprintf(out, size, "%s", i < info.optionCount ? info.options[i] : "?");
            }
            else if (info.type == ParamType::FLOAT)
            {
                // 5.1, а не 5.100
                snprintf(out, size, "%.3f", static_cast<double>(v));
                char* dot = strchr(out, '.');
                if (dot)
                {
                    char* end = out + strlen(out);
                    while (end > dot + 1 && end[-1] == '0') *--end = '\0';
                    if (end == dot + 1) *dot = '\0';
                }
            }
            else
            {
                snprintf(out, size, "%ld", lroundf(v));
            }
        }

        // ---- настройка контроллеру ----

        // Модельная настройка + источник + выбранные профили.
        CopterTune tune() const
        {
            CopterTune t = model;
            const bool bf = source() == TuneSource::BETAFLIGHT;
            const bool integrated = valueIn(PARAM_USE_INTEGRATED_YAW, pidIndex) > 0.5f;
            t.pid.integratedYaw = integrated;
            t.pid.integratedYawRelax = valueIn(PARAM_INTEGRATED_YAW_RELAX, pidIndex);
            if (bf) applyBetaflightBase(t);
            filtersTo(t);
            t.gyroChipDelayS = gyroChipDelayS();
            AxisGains* gains[3] = { &t.roll, &t.pitch, &t.yaw };
            for (uint8_t axis = 0; axis < 3; ++axis)
            {
                for (uint8_t k = 0; k < 4; ++k)
                {
                    const PidTerm term = static_cast<PidTerm>(k);
                    const ParamId id = pidParam(axis, term);
                    // своё число BF — и в модельном режиме: задан руками, значит так и надо
                    if (bf || isSet(id, pidIndex))
                    {
                        gainTerm(*gains[axis], term) = bfToGain(term, axis, valueIn(id, pidIndex));
                        t.gainsFromModel = false;
                    }
                    else
                    {
                        // модель без округления до чисел BF, ползунки — поверх
                        const float f = simplifiedFactor(pidIndex, axis, term);
                        gainTerm(*gains[axis], term) *= f;
                        if (f != 1.0f) t.gainsFromModel = false;
                    }
                }
                if (axis == betaflight::AXIS_YAW && integrated) integratedYawTerms(t.yaw, model.yaw, bf);
                // D на резком движении: d_max (BF 2025.12; D из таблицы — в покое)
                // или d_min (BF 4.5; D из таблицы — на движении, d_min — в покое)
                const float dMax = valueIn(static_cast<ParamId>(PARAM_D_MAX_ROLL + axis), pidIndex);
                const float dMin = valueIn(static_cast<ParamId>(PARAM_D_MIN_ROLL + axis), pidIndex);
                const float dBase = gainToBf(PidTerm::D, axis, gains[axis]->d);
                t.pid.dMax[axis] = 0.0f;
                if (dMax > 0.0f)
                {
                    t.pid.dMax[axis] = bfToGain(PidTerm::D, axis, dMax);
                }
                else if (dMin > 0.0f && dMin < dBase)
                {
                    t.pid.dMax[axis] = gains[axis]->d;
                    gains[axis]->d = bfToGain(PidTerm::D, axis, dMin);
                }
                const float center = 10.0f * valueIn(static_cast<ParamId>(PARAM_ROLL_RC_RATE + axis), rateIndex);
                const float top = 10.0f * valueIn(static_cast<ParamId>(PARAM_ROLL_SRATE + axis), rateIndex);
                t.rates[axis].centerDps = center;
                t.rates[axis].maxDps = fmaxf(center, top);
                t.rates[axis].expo = valueIn(static_cast<ParamId>(PARAM_ROLL_EXPO + axis), rateIndex) / 100.0f;
                t.rates[axis].type = static_cast<RatesType>(static_cast<uint8_t>(valueIn(PARAM_RATES_TYPE, rateIndex)));
                t.rates[axis].rcRate = valueIn(static_cast<ParamId>(PARAM_ROLL_RC_RATE + axis), rateIndex);
                t.rates[axis].superRate = valueIn(static_cast<ParamId>(PARAM_ROLL_SRATE + axis), rateIndex);
                t.rates[axis].limitDps = valueIn(static_cast<ParamId>(PARAM_ROLL_RATE_LIMIT + axis), rateIndex);
                t.rates[axis].quickRcExpo = valueIn(PARAM_QUICKRATES_RC_EXPO, rateIndex) > 0.5f;
            }
            t.throttle.mid = valueIn(PARAM_THR_MID, rateIndex) / 100.0f;
            t.throttle.expo = valueIn(PARAM_THR_EXPO, rateIndex) / 100.0f;
            t.throttle.limitType = static_cast<ThrottleLimitType>(static_cast<uint8_t>(valueIn(PARAM_THROTTLE_LIMIT_TYPE, rateIndex)));
            t.throttle.limit = valueIn(PARAM_THROTTLE_LIMIT_PERCENT, rateIndex) / 100.0f;
            t.pid.dMaxGain = valueIn(PARAM_D_MAX_GAIN, pidIndex);
            t.pid.dMaxAdvance = valueIn(PARAM_D_MAX_ADVANCE, pidIndex);
            t.pid.relax = static_cast<ItermRelax>(static_cast<uint8_t>(valueIn(PARAM_ITERM_RELAX, pidIndex)));
            t.pid.relaxType = static_cast<ItermRelaxType>(static_cast<uint8_t>(valueIn(PARAM_ITERM_RELAX_TYPE, pidIndex)));
            t.pid.relaxCutoffHz = valueIn(PARAM_ITERM_RELAX_CUTOFF, pidIndex);
            t.pid.relaxError = valueIn(PARAM_ITERM_RELAX_ERROR, pidIndex) > 0.5f;
            t.pid.itermRotation = valueIn(PARAM_ITERM_ROTATION, pidIndex) > 0.5f;
            t.pid.itermWindup = valueIn(PARAM_ITERM_WINDUP, pidIndex) / 100.0f;
            t.iLimit = valueIn(PARAM_ITERM_LIMIT, pidIndex) / betaflight::MIXER_SCALING;
            t.pid.pidSumLimit = valueIn(PARAM_PIDSUM_LIMIT, pidIndex) / betaflight::MIXER_SCALING;
            t.pid.pidSumLimitYaw = valueIn(PARAM_PIDSUM_LIMIT_YAW, pidIndex) / betaflight::MIXER_SCALING;
            t.pid.antiGravityI = valueIn(PARAM_ANTI_GRAVITY_GAIN, pidIndex) / 10.0f;
            t.pid.antiGravityHz = valueIn(PARAM_ANTI_GRAVITY_CUTOFF_HZ, pidIndex);
            t.pid.antiGravityP = valueIn(PARAM_ANTI_GRAVITY_P_GAIN, pidIndex) / 100.0f;
            t.pid.throttleBoost = valueIn(PARAM_THROTTLE_BOOST, pidIndex) / 10.0f;
            t.pid.throttleBoostHz = valueIn(PARAM_THROTTLE_BOOST_CUTOFF, pidIndex);
            t.pid.tpaMode = static_cast<TpaMode>(static_cast<uint8_t>(valueIn(PARAM_TPA_MODE, pidIndex)));
            t.pid.tpaRate = valueIn(PARAM_TPA_RATE, pidIndex) / 100.0f;
            t.pid.tpaBreakpoint = betaflight::throttleFromUs(valueIn(PARAM_TPA_BREAKPOINT, pidIndex));
            t.pid.tpaLowRate = valueIn(PARAM_TPA_LOW_RATE, pidIndex) / 100.0f;
            t.pid.tpaLowBreakpoint = betaflight::throttleFromUs(valueIn(PARAM_TPA_LOW_BREAKPOINT, pidIndex));
            t.pid.tpaLowAlways = valueIn(PARAM_TPA_LOW_ALWAYS, pidIndex) > 0.5f;
            t.pid.ffTransition = valueIn(PARAM_FEEDFORWARD_TRANSITION, pidIndex) / 100.0f;
            t.pid.ffAveraging = static_cast<uint8_t>(valueIn(PARAM_FEEDFORWARD_AVERAGING, pidIndex)) + 1;
            t.pid.ffSmoothFactor = valueIn(PARAM_FEEDFORWARD_SMOOTH_FACTOR, pidIndex) / 100.0f;
            t.pid.ffJitterFactor = valueIn(PARAM_FEEDFORWARD_JITTER_FACTOR, pidIndex);
            t.pid.ffBoost = valueIn(PARAM_FEEDFORWARD_BOOST, pidIndex);
            t.pid.ffMaxRateLimit = valueIn(PARAM_FEEDFORWARD_MAX_RATE_LIMIT, pidIndex) / 100.0f;
            t.pid.absGain = valueIn(PARAM_ABS_CONTROL_GAIN, pidIndex);
            t.pid.absLimit = valueIn(PARAM_ABS_CONTROL_LIMIT, pidIndex);
            t.pid.absErrorLimit = valueIn(PARAM_ABS_CONTROL_ERROR_LIMIT, pidIndex);
            t.pid.absCutoffHz = valueIn(PARAM_ABS_CONTROL_CUTOFF, pidIndex);
            // ФНЧ рысканья и линеаризация: не заданы — точное значение модели (BF — его)
            if (isSet(PARAM_YAW_LOWPASS_HZ, pidIndex)) t.yawLpfHz = valueIn(PARAM_YAW_LOWPASS_HZ, pidIndex);
            if (isSet(PARAM_THRUST_LINEAR, pidIndex)) t.thrustLinear = valueIn(PARAM_THRUST_LINEAR, pidIndex) / 100.0f;
            t.motorOutputLimit = valueIn(PARAM_MOTOR_OUTPUT_LIMIT, pidIndex) / 100.0f;
            t.idle = value(PARAM_DSHOT_IDLE_VALUE) / 10000.0f;
            t.fpvMixDeg = value(PARAM_FPV_MIX_DEGREES);
            t.ezLanding.threshold = valueIn(PARAM_EZ_LANDING_THRESHOLD, pidIndex) / 100.0f;
            t.ezLanding.limit = valueIn(PARAM_EZ_LANDING_LIMIT, pidIndex) / 100.0f;
            t.ezLanding.speedMs = valueIn(PARAM_EZ_LANDING_SPEED, pidIndex) / 10.0f;
            t.launch.mode = static_cast<LaunchControlMode>(static_cast<uint8_t>(valueIn(PARAM_LAUNCH_CONTROL_MODE, pidIndex)));
            t.launch.allowReset = valueIn(PARAM_LAUNCH_TRIGGER_ALLOW_RESET, pidIndex) > 0.5f;
            t.launch.triggerThrottle = valueIn(PARAM_LAUNCH_TRIGGER_THROTTLE_PERCENT, pidIndex) / 100.0f;
            t.launch.angleLimitDeg = valueIn(PARAM_LAUNCH_ANGLE_LIMIT, pidIndex);
            t.launch.gainBf = valueIn(PARAM_LAUNCH_CONTROL_GAIN, pidIndex);
            t.dynIdle.minRpm = valueIn(PARAM_DYN_IDLE_MIN_RPM, pidIndex) * 100.0f;
            t.dynIdle.pGain = valueIn(PARAM_DYN_IDLE_P_GAIN, pidIndex);
            t.dynIdle.iGain = valueIn(PARAM_DYN_IDLE_I_GAIN, pidIndex);
            t.dynIdle.dGain = valueIn(PARAM_DYN_IDLE_D_GAIN, pidIndex);
            t.dynIdle.maxIncrease = valueIn(PARAM_DYN_IDLE_MAX_INCREASE, pidIndex) / 1000.0f;
            t.dynIdle.startIncrease = valueIn(PARAM_DYN_IDLE_START_INCREASE, pidIndex) / 1000.0f;
            t.vbatSagCompensation = valueIn(PARAM_VBAT_SAG_COMPENSATION, pidIndex) / 100.0f;
            // ANGLE/HORIZON/ACRO TRAINER (BF 4.5); наклон и сила выравнивания не
            // заданы — точные значения модели (или BF), без округления
            if (isSet(PARAM_ANGLE_LIMIT, pidIndex)) t.maxAngleDeg = valueIn(PARAM_ANGLE_LIMIT, pidIndex);
            if (isSet(PARAM_ANGLE_P_GAIN, pidIndex)) t.levelGain = valueIn(PARAM_ANGLE_P_GAIN, pidIndex) / 10.0f;
            t.pid.angleFf = valueIn(PARAM_ANGLE_FEEDFORWARD, pidIndex) / 100.0f;
            t.pid.angleFfSmoothingS = valueIn(PARAM_ANGLE_FEEDFORWARD_SMOOTHING_MS, pidIndex) / 1000.0f;
            t.pid.angleEarthRef = valueIn(PARAM_ANGLE_EARTH_REF, pidIndex) / 100.0f;
            t.pid.horizonStrength = valueIn(PARAM_HORIZON_LEVEL_STRENGTH, pidIndex) / 100.0f;
            t.pid.horizonLimitDeg = valueIn(PARAM_HORIZON_LIMIT_DEGREES, pidIndex);
            t.pid.horizonLimitSticks = valueIn(PARAM_HORIZON_LIMIT_STICKS, pidIndex) / 100.0f;
            t.pid.horizonDelayS = valueIn(PARAM_HORIZON_DELAY_MS, pidIndex) / 1000.0f;
            t.pid.acroTrainerLimitDeg = valueIn(PARAM_ACRO_TRAINER_ANGLE_LIMIT, pidIndex);
            t.pid.acroTrainerLookaheadS = valueIn(PARAM_ACRO_TRAINER_LOOKAHEAD_MS, pidIndex) / 1000.0f;
            t.pid.acroTrainerGain = valueIn(PARAM_ACRO_TRAINER_GAIN, pidIndex) / 10.0f;
            t.pid.crashRecovery = static_cast<CrashRecovery>(static_cast<uint8_t>(valueIn(PARAM_CRASH_RECOVERY, pidIndex)));
            t.pid.crashDThreshold = valueIn(PARAM_CRASH_DTHRESHOLD, pidIndex) * 1000.0f;
            t.pid.crashGThreshold = valueIn(PARAM_CRASH_GTHRESHOLD, pidIndex);
            t.pid.crashSetpointThreshold = valueIn(PARAM_CRASH_SETPOINT_THRESHOLD, pidIndex);
            t.pid.crashTimeS = valueIn(PARAM_CRASH_TIME, pidIndex) / 1000.0f;
            t.pid.crashDelayS = valueIn(PARAM_CRASH_DELAY, pidIndex) / 1000.0f;
            t.pid.crashRecoveryAngleDeg = valueIn(PARAM_CRASH_RECOVERY_ANGLE, pidIndex);
            t.pid.crashRecoveryRate = valueIn(PARAM_CRASH_RECOVERY_RATE, pidIndex);
            t.pid.crashLimitYaw = valueIn(PARAM_CRASH_LIMIT_YAW, pidIndex);
            return t;
        }

        // use_integrated_yaw: числа BF (заданные или tune_source = BETAFLIGHT) —
        // как в BF: I рысканья без множителя 2.5; незаданные из модели —
        // пересчитаны так, чтобы контур остался тем же (integratedYawGains).
        void integratedYawTerms(AxisGains& yaw, const AxisGains& modelYaw, bool bf) const
        {
            const AxisGains conv = integratedYawGains(modelYaw, valueIn(PARAM_INTEGRATED_YAW_RELAX, pidIndex));
            for (uint8_t k = 0; k < 4; ++k)
            {
                const PidTerm term = static_cast<PidTerm>(k);
                if (bf || isSet(pidParam(betaflight::AXIS_YAW, term), pidIndex))
                {
                    if (term == PidTerm::I) yaw.i /= betaflight::YAW_I_FACTOR;
                }
                else
                {
                    gainTerm(yaw, term) = gainTerm(conv, term);
                }
            }
        }

        // ---- флеш ----

        // Записать заданное руками (commit — за вызывающим). Сначала проход
        // «посчитать» (длина и CRC), потом — прямо в образ хранилища
        // (KeyValueStore::reserve), без своего буфера: diff BF на сотни строк
        // — несколько КБ. Ничего не поменялось — флеш не трогаем.
        bool save(KeyValueStore& kv) const
        {
            BlobCounter count;
            const bool any = serialize(count);
            bool ok = true;
            if (!any) kv.remove(STORE_SPACE, STORE_KEY);
            else
            {
                size_t oldLength = 0;
                const uint8_t* old = kv.get(STORE_SPACE, STORE_KEY, &oldLength);
                const bool same = old && oldLength == count.n &&
                                  KeyValueStore::crc32Update(0xFFFFFFFFu, old, oldLength) == count.crc;
                if (!same)
                {
                    uint8_t* at = kv.reserve(STORE_SPACE, STORE_KEY, count.n);
                    if (at)
                    {
                        BlobWriter w{ at };
                        serialize(w);
                    }
                    else ok = false;
                }
            }

            uint8_t rcBlob[RcConfig::STORE_MAX];
            const size_t rcLength = rcConfig.serialize(rcBlob, sizeof(rcBlob));
            if (rcConfig.isDefault()) kv.remove(STORE_SPACE, RC_KEY);
            else ok = kv.put(STORE_SPACE, RC_KEY, rcBlob, rcLength) && ok;
            if (adjTable.isDefault()) kv.remove(STORE_SPACE, ADJ_KEY);
            else
            {
                uint8_t adjBlob[AdjRangeTable::STORE_MAX];
                const size_t adjLength = adjTable.serialize(adjBlob, sizeof(adjBlob));
                ok = adjLength && kv.put(STORE_SPACE, ADJ_KEY, adjBlob, adjLength) && ok;
            }
            if (ledTable.isDefault()) kv.remove(STORE_SPACE, LED_KEY);
            else
            {
                // как основной блок: длина и CRC, не поменялось — флеш не трогаем
                BlobCounter ledCount;
                ledTable.writeTo(ledCount);
                size_t oldLength = 0;
                const uint8_t* old = kv.get(STORE_SPACE, LED_KEY, &oldLength);
                if (!(old && oldLength == ledCount.n &&
                      KeyValueStore::crc32Update(0xFFFFFFFFu, old, oldLength) == ledCount.crc))
                {
                    uint8_t* at = kv.reserve(STORE_SPACE, LED_KEY, ledCount.n);
                    if (at)
                    {
                        BlobWriter w{ at };
                        ledTable.writeTo(w);
                    }
                    else ok = false;
                }
            }
            if (geoZones.isDefault()) kv.remove(STORE_SPACE, FENCE_KEY);
            else
            {
                uint8_t fenceBlob[GeoZoneTable::STORE_MAX];
                const size_t fenceLength = geoZones.serialize(fenceBlob, sizeof(fenceBlob));
                ok = fenceLength && kv.put(STORE_SPACE, FENCE_KEY, fenceBlob, fenceLength) && ok;
            }
            return ok;
        }

        struct BlobCounter
        {
            size_t n = 0;
            uint32_t crc = 0xFFFFFFFFu;
            void put(const void* p, size_t len)
            {
                crc = KeyValueStore::crc32Update(crc, static_cast<const uint8_t*>(p), len);
                n += len;
            }
        };
        struct BlobWriter
        {
            uint8_t* at;
            void put(const void* p, size_t len)
            {
                memcpy(at, p, len);
                at += len;
            }
        };

        // Формат записи настроек; true — есть что писать.
        template <typename Out>
        bool serialize(Out& out) const
        {
            const uint8_t head[3] = { STORE_VERSION, pidIndex, rateIndex };
            out.put(head, 3);
            bool any = pidIndex != 0 || rateIndex != 0;
            for (uint16_t i = 0; i < PARAM_COUNT; ++i)
            {
                const ParamId id = static_cast<ParamId>(i);
                const ParamInfo& info = paramInfo(id);
                const uint16_t h = paramNameHash(info.name);
                const uint8_t slots = info.scope == ParamScope::MASTER ? 1 : PROFILES;
                for (uint8_t slot = 0; slot < slots; ++slot)
                {
                    if (!isSet(id, slot)) continue;
                    any = true;
                    uint8_t e[4] = { static_cast<uint8_t>(h), static_cast<uint8_t>(h >> 8), slot, 0 };
                    if (info.type == ParamType::STRING)
                    {
                        const char* s = text(id, slot);
                        const size_t len = strlen(s);
                        e[2] = static_cast<uint8_t>(0x80u | slot);
                        e[3] = static_cast<uint8_t>(len);
                        out.put(e, 4);
                        out.put(s, len);
                    }
                    else
                    {
                        out.put(e, 3);
                        out.put(&values[id][slot], 4);
                    }
                }
            }
            return any;
        }

        // Прочитать из флеша (и пересчитать модель, если описание коптера
        // там другое). false — там ничего нет или не та версия: всё по умолчанию.
        bool load(KeyValueStore& kv)
        {
            size_t rcLength = 0;
            const uint8_t* rcData = kv.get(STORE_SPACE, RC_KEY, &rcLength);
            const bool rcOk = rcConfig.deserialize(rcData, rcLength);
            size_t fenceLength = 0;
            const uint8_t* fenceData = kv.get(STORE_SPACE, FENCE_KEY, &fenceLength);
            geoZones.deserialize(fenceData, fenceLength);   // нет — пусто
            size_t adjLength = 0;
            const uint8_t* adjData = kv.get(STORE_SPACE, ADJ_KEY, &adjLength);
            adjTable.deserialize(adjData, adjLength);       // нет — пусто
            size_t ledLength = 0;
            const uint8_t* ledData = kv.get(STORE_SPACE, LED_KEY, &ledLength);
            ledTable.deserialize(ledData, ledLength);       // нет — по умолчанию

            clearValues();
            size_t length = 0;
            const uint8_t* data = kv.get(STORE_SPACE, STORE_KEY, &length);
            const bool ok = data && length >= 3 && data[0] == STORE_VERSION;
            if (ok)
            {
                pidIndex = data[1] < PROFILES ? data[1] : 0;
                rateIndex = data[2] < PROFILES ? data[2] : 0;
                size_t at = 3;
                while (at + 3 <= length)
                {
                    const uint16_t h = static_cast<uint16_t>(data[at] | (data[at + 1] << 8));
                    const uint8_t tag = data[at + 2];
                    const bool isText = (tag & 0x80u) != 0;
                    const uint8_t slot = tag & 0x7Fu;
                    at += 3;
                    const int found = findHash(h);
                    if (isText)
                    {
                        if (at >= length) break;
                        const uint8_t len = data[at++];
                        if (at + len > length) break;
                        char s[TEXT_MAX + 1] = {};
                        if (found >= 0 && len <= TEXT_MAX)
                        {
                            memcpy(s, data + at, len);
                            setText(static_cast<ParamId>(found), slot, s);
                        }
                        at += len;
                    }
                    else
                    {
                        if (at + 4 > length) break;
                        float v;
                        memcpy(&v, data + at, 4);
                        at += 4;
                        if (found < 0 || slot >= PROFILES) continue;   // настройки больше нет
                        const ParamInfo& info = paramInfo(static_cast<ParamId>(found));
                        if (info.type == ParamType::STRING || isnan(v)) continue;
                        if (info.type == ParamType::ENUM && (v < 0 || v >= info.optionCount)) continue;
                        values[found][slot] = fminf(info.max, fmaxf(info.min, v));
                        setMask[found] |= static_cast<uint8_t>(1u << slot);
                    }
                }
            }
            refreshDefaults();
            updateModel();
            return ok || rcOk;
        }

    private:
        void clearValues()
        {
            memset(values, 0, sizeof(values));
            memset(setMask, 0, sizeof(setMask));
            memset(names, 0, sizeof(names));
            memset(craftName, 0, sizeof(craftName));
            memset(rpmWeightsText, 0, sizeof(rpmWeightsText));
            memset(accCalibrationText, 0, sizeof(accCalibrationText));
            memset(motorOrderText, 0, sizeof(motorOrderText));
            memset(pinioBoxText, 0, sizeof(pinioBoxText));
            memset(pinioConfigText, 0, sizeof(pinioConfigText));
            memset(melodyText, 0, sizeof(melodyText));
            memset(camButtonText, 0, sizeof(camButtonText));
            pidIndex = 0;
            rateIndex = 0;
        }

        // Умолчания: из таблицы, PID и расходы — из модели или BF 4.5,
        // описание — из сборки copter_build.
        void refreshDefaults()
        {
            for (uint16_t i = 0; i < PARAM_COUNT; ++i) defaults[i] = tableDefaults[i];
            const BuildSpec base = baseBuild(static_cast<uint8_t>(value(PARAM_COPTER_BUILD)));
            defaults[PARAM_COPTER_MASS_G] = roundf(base.massG);
            defaults[PARAM_COPTER_WHEELBASE_MM] = roundf(base.wheelbaseMm);
            defaults[PARAM_PROP_DIAMETER_IN] = base.prop.diameterIn;
            defaults[PARAM_PROP_PITCH_IN] = base.prop.pitchIn;
            defaults[PARAM_PROP_BLADES] = base.prop.blades;
            defaults[PARAM_MOTOR_STATOR_MM] = base.motor.statorWidthMm;
            defaults[PARAM_MOTOR_HEIGHT_MM] = base.motor.statorHeightMm;
            defaults[PARAM_MOTOR_KV] = roundf(base.motor.kv);
            defaults[PARAM_BATTERY_CELLS] = base.battery.cells;
            defaults[PARAM_BATTERY_MAH] = base.battery.capacityMah;
            defaults[PARAM_PROPS_OUT] = base.propsOut ? 1.0f : 0.0f;
            defaults[PARAM_BATTERY_CHEMISTRY] = static_cast<float>(base.battery.chemistry);
            const CellVoltages cells = cellVoltages(chemistry());
            defaults[PARAM_VBAT_MIN_CELL_VOLTAGE] = roundf(cells.min * 100.0f);
            defaults[PARAM_VBAT_WARNING_CELL_VOLTAGE] = roundf(cells.warning * 100.0f);
            defaults[PARAM_VBAT_MAX_CELL_VOLTAGE] = roundf(cells.max * 100.0f);
            defaults[PARAM_VBAT_FULL_CELL_VOLTAGE] = roundf(cells.full * 100.0f);

            const bool bf = source() == TuneSource::BETAFLIGHT;
            const AxisGains* gains[3] = { &model.roll, &model.pitch, &model.yaw };
            for (uint8_t axis = 0; axis < 3; ++axis)
            {
                float baseGain[4];
                for (uint8_t k = 0; k < 4; ++k)
                {
                    const PidTerm term = static_cast<PidTerm>(k);
                    const ParamId id = pidParam(axis, term);
                    baseGain[k] = bf ? betaflight::DEFAULT_PID[axis][k] : gainToBf(term, axis, gainTerm(*gains[axis], term));
                    defaults[id] = clampTo(id, roundf(baseGain[k]));
                }
                const float dMin = bf ? betaflight::DEFAULT_D_MIN[axis] : 0.0f;
                defaults[PARAM_D_MIN_ROLL + axis] = dMin;
                // ползунки: P, I, F — множитель; D в покое (d_min) — множитель D,
                // а прибавка D на движении — ещё и simplified_dmax_gain
                for (uint8_t slot = 0; slot < PROFILES; ++slot)
                {
                    for (uint8_t k = 0; k < 4; ++k)
                    {
                        const PidTerm term = static_cast<PidTerm>(k);
                        const ParamId id = pidParam(axis, term);
                        const float f = simplifiedFactor(slot, axis, term);
                        float v = baseGain[k] * f;
                        if (term == PidTerm::D && dMin > 0.0f && dMin < baseGain[k])
                            v = (dMin + (baseGain[k] - dMin) * valueIn(PARAM_SIMPLIFIED_DMAX_GAIN, slot) / 100.0f) * f;
                        scaledDefaults[scaledIndex(id)][slot] = clampTo(id, roundf(v));
                    }
                    const ParamId dMinId = static_cast<ParamId>(PARAM_D_MIN_ROLL + axis);
                    scaledDefaults[scaledIndex(dMinId)][slot] = clampTo(dMinId, roundf(dMin * simplifiedFactor(slot, axis, PidTerm::D)));
                }
                const RateCurve& r = model.rates[axis];
                defaults[PARAM_ROLL_RC_RATE + axis] = bf ? betaflight::DEFAULT_RC_RATE : fmaxf(1.0f, roundf(r.centerDps / 10.0f));
                defaults[PARAM_ROLL_SRATE + axis] = bf ? betaflight::DEFAULT_SRATE : fminf(255.0f, roundf(r.maxDps / 10.0f));
                defaults[PARAM_ROLL_EXPO + axis] = bf ? betaflight::DEFAULT_EXPO : roundf(r.expo * 100.0f);
            }
            CopterTune pidBase = model;
            if (bf) applyBetaflightBase(pidBase);
            defaults[PARAM_ITERM_RELAX] = static_cast<float>(pidBase.pid.relax);
            defaults[PARAM_ITERM_RELAX_CUTOFF] = roundf(pidBase.pid.relaxCutoffHz);
            defaults[PARAM_ITERM_WINDUP] = roundf(pidBase.pid.itermWindup * 100.0f);
            defaults[PARAM_ITERM_LIMIT] = roundf(pidBase.iLimit * betaflight::MIXER_SCALING);
            defaults[PARAM_PIDSUM_LIMIT] = roundf(pidBase.pid.pidSumLimit * betaflight::MIXER_SCALING);
            defaults[PARAM_PIDSUM_LIMIT_YAW] = roundf(pidBase.pid.pidSumLimitYaw * betaflight::MIXER_SCALING);
            defaults[PARAM_ANTI_GRAVITY_GAIN] = roundf(pidBase.pid.antiGravityI * 10.0f);
            defaults[PARAM_ANTI_GRAVITY_CUTOFF_HZ] = roundf(pidBase.pid.antiGravityHz);
            defaults[PARAM_ANTI_GRAVITY_P_GAIN] = roundf(pidBase.pid.antiGravityP * 100.0f);
            defaults[PARAM_THROTTLE_BOOST] = roundf(pidBase.pid.throttleBoost * 10.0f);
            defaults[PARAM_TPA_MODE] = static_cast<float>(pidBase.pid.tpaMode);
            defaults[PARAM_TPA_LOW_RATE] = roundf(pidBase.pid.tpaLowRate * 100.0f);
            defaults[PARAM_FEEDFORWARD_SMOOTH_FACTOR] = roundf(pidBase.pid.ffSmoothFactor * 100.0f);
            defaults[PARAM_FEEDFORWARD_JITTER_FACTOR] = roundf(pidBase.pid.ffJitterFactor);
            defaults[PARAM_FEEDFORWARD_BOOST] = roundf(pidBase.pid.ffBoost);
            defaults[PARAM_FEEDFORWARD_MAX_RATE_LIMIT] = roundf(pidBase.pid.ffMaxRateLimit * 100.0f);
            defaults[PARAM_YAW_LOWPASS_HZ] = roundf(pidBase.yawLpfHz);
            defaults[PARAM_THRUST_LINEAR] = roundf(pidBase.thrustLinear * 100.0f);
            defaults[PARAM_DSHOT_IDLE_VALUE] = roundf(pidBase.idle * 10000.0f);
            defaults[PARAM_ANGLE_LIMIT] = fminf(90.0f, fmaxf(10.0f, roundf(pidBase.maxAngleDeg)));
            defaults[PARAM_ANGLE_P_GAIN] = fminf(200.0f, roundf(pidBase.levelGain * 10.0f));
            defaults[PARAM_ANGLE_FEEDFORWARD] = roundf(pidBase.pid.angleFf * 100.0f);
            filterDefaults(bf);
        }

        // Умолчания фильтров: цепочка модели (или BF) × ползунок фильтров
        // (как simplified_*_filter в BF: множитель — к срезам ФНЧ), не выше 0.45 цикла.
        void filterDefaults(bool bf)
        {
            const FilterSpec base = bf ? betaflightFilters() : model.filters;
            const float cap = 0.45f * model.loopHz;
            auto scaled = [cap](float hz, float mul) { return hz > 0.0f ? fminf(cap, roundf(hz * mul)) : 0.0f; };
            const float g = value(PARAM_SIMPLIFIED_GYRO_FILTER) > 0.5f ? value(PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER) / 100.0f : 1.0f;
            defaults[PARAM_GYRO_LPF1_TYPE] = static_cast<float>(base.gyro1.type);
            defaults[PARAM_GYRO_LPF1_STATIC_HZ] = scaled(base.gyro1.hz, g);
            defaults[PARAM_GYRO_LPF1_DYN_MIN_HZ] = scaled(base.gyroDyn.minHz, g);
            defaults[PARAM_GYRO_LPF1_DYN_MAX_HZ] = scaled(base.gyroDyn.maxHz, g);
            defaults[PARAM_GYRO_LPF2_STATIC_HZ] = scaled(base.gyro2.hz, g);
            // RPM-фильтр: у BF — 500 и 100 Гц, у модели — свои (режектор не ниже 5 полос контура)
            defaults[PARAM_RPM_FILTER_Q] = clampTo(PARAM_RPM_FILTER_Q, bf ? 500.0f : roundf(model.notchQ * 100.0f));
            defaults[PARAM_RPM_FILTER_MIN_HZ] = clampTo(PARAM_RPM_FILTER_MIN_HZ, bf ? 100.0f : roundf(model.minNotchHz));
            defaults[PARAM_RPM_FILTER_FADE_RANGE_HZ] = bf ? 50.0f : 0.0f;
            const float dBase[4] = { base.dterm1.hz, base.dtermDyn.minHz, base.dtermDyn.maxHz, base.dterm2.hz };
            for (uint8_t i = 0; i < 4; ++i)
            {
                const ParamId id = static_cast<ParamId>(PARAM_DTERM_LPF1_STATIC_HZ + i);
                defaults[id] = dBase[i];
                for (uint8_t slot = 0; slot < PROFILES; ++slot)
                {
                    const float d = valueIn(PARAM_SIMPLIFIED_DTERM_FILTER, slot) > 0.5f
                                        ? valueIn(PARAM_SIMPLIFIED_DTERM_FILTER_MULTIPLIER, slot) / 100.0f
                                        : 1.0f;
                    scaledDefaults[scaledIndex(id)][slot] = scaled(dBase[i], d);
                }
            }
        }

        // Цепочка фильтров из настроек (в своём PID-профиле), срезы не выше 0.45 цикла.
        void filtersTo(CopterTune& t) const
        {
            const float cap = 0.45f * t.loopHz;
            auto hz = [this, cap](ParamId id, uint8_t slot) {
                const float v = valueIn(id, slot);
                return v > 0.0f ? fminf(cap, v) : 0.0f;
            };
            auto type = [this](ParamId id, uint8_t slot) { return static_cast<LpfType>(static_cast<uint8_t>(valueIn(id, slot))); };
            FilterSpec& f = t.filters;
            f = FilterSpec{};
            f.valid = true;
            f.gyro1 = { type(PARAM_GYRO_LPF1_TYPE, 0), hz(PARAM_GYRO_LPF1_STATIC_HZ, 0) };
            f.gyroDyn = { hz(PARAM_GYRO_LPF1_DYN_MIN_HZ, 0), hz(PARAM_GYRO_LPF1_DYN_MAX_HZ, 0),
                          static_cast<uint8_t>(valueIn(PARAM_GYRO_LPF1_DYN_EXPO, 0)) };
            f.gyro2 = { type(PARAM_GYRO_LPF2_TYPE, 0), hz(PARAM_GYRO_LPF2_STATIC_HZ, 0) };
            f.gyroNotch[0] = { valueIn(PARAM_GYRO_NOTCH1_HZ, 0), valueIn(PARAM_GYRO_NOTCH1_CUTOFF, 0) };
            f.gyroNotch[1] = { valueIn(PARAM_GYRO_NOTCH2_HZ, 0), valueIn(PARAM_GYRO_NOTCH2_CUTOFF, 0) };
            const uint8_t s = pidIndex;
            f.dterm1 = { type(PARAM_DTERM_LPF1_TYPE, s), hz(PARAM_DTERM_LPF1_STATIC_HZ, s) };
            f.dtermDyn = { hz(PARAM_DTERM_LPF1_DYN_MIN_HZ, s), hz(PARAM_DTERM_LPF1_DYN_MAX_HZ, s),
                           static_cast<uint8_t>(valueIn(PARAM_DTERM_LPF1_DYN_EXPO, s)) };
            f.dterm2 = { type(PARAM_DTERM_LPF2_TYPE, s), hz(PARAM_DTERM_LPF2_STATIC_HZ, s) };
            f.dtermNotch = { valueIn(PARAM_DTERM_NOTCH_HZ, s), valueIn(PARAM_DTERM_NOTCH_CUTOFF, s) };
            f.dynNotch.count = static_cast<uint8_t>(valueIn(PARAM_DYN_NOTCH_COUNT, 0));
            f.dynNotch.q = valueIn(PARAM_DYN_NOTCH_Q, 0) / 100.0f;
            f.dynNotch.minHz = valueIn(PARAM_DYN_NOTCH_MIN_HZ, 0);
            f.dynNotch.maxHz = fminf(0.48f * t.loopHz, valueIn(PARAM_DYN_NOTCH_MAX_HZ, 0));
            f.rpm.harmonics = static_cast<uint8_t>(valueIn(PARAM_RPM_FILTER_HARMONICS, 0));
            rpmWeights(text(PARAM_RPM_FILTER_WEIGHTS, 0), f.rpm.weights);
            f.rpm.q = valueIn(PARAM_RPM_FILTER_Q, 0) / 100.0f;
            f.rpm.minHz = valueIn(PARAM_RPM_FILTER_MIN_HZ, 0);
            f.rpm.fadeHz = valueIn(PARAM_RPM_FILTER_FADE_RANGE_HZ, 0);
            f.rpm.lpfHz = valueIn(PARAM_RPM_FILTER_LPF_HZ, 0);
            // для журнала, MSP и старых проверок — срез первой ступени (динамический — нижний)
            t.gyroLpfHz = f.gyroDyn.on() ? f.gyroDyn.minHz : f.gyro1.hz;
            t.dtermLpfHz = f.dtermDyn.on() ? f.dtermDyn.minHz : f.dterm1.hz;
        }

        // Сборка каталога с поправками прошивки (для сборки прошивки — она сама).
        BuildSpec baseBuild(uint8_t index) const
        {
            if (index == fileIndex) return fileBuild;
            uint8_t n = 0;
            const BuildSpec* c = buildCatalog(n);
            BuildSpec b = c[index < n ? index : 0];
            if (fileOverrides) fileOverrides(b);
            return b;
        }

        // P/I/D/F трёх осей и d_min — умолчания по профилям (ползунки).
        static constexpr uint8_t SCALED_COUNT = 19;
        static int scaledIndex(ParamId id)
        {
            if (id >= PARAM_P_ROLL && id <= PARAM_F_YAW) return id - PARAM_P_ROLL;
            if (id >= PARAM_D_MIN_ROLL && id <= PARAM_D_MIN_YAW) return 12 + (id - PARAM_D_MIN_ROLL);
            if (id >= PARAM_DTERM_LPF1_STATIC_HZ && id <= PARAM_DTERM_LPF2_STATIC_HZ) return 15 + (id - PARAM_DTERM_LPF1_STATIC_HZ);
            return -1;
        }

        static float clampTo(ParamId id, float v)
        {
            const ParamInfo& info = paramInfo(id);
            return fminf(info.max, fmaxf(info.min, v));
        }

        // От этих настроек зависят умолчания других.
        static bool movesDefaults(ParamId id)
        {
            return id == PARAM_TUNE_SOURCE || id == PARAM_COPTER_BUILD || id == PARAM_BATTERY_CHEMISTRY ||
                   (id >= PARAM_SIMPLIFIED_PIDS_MODE && id <= PARAM_SIMPLIFIED_GYRO_FILTER_MULTIPLIER);
        }

        static bool sameBuild(const BuildSpec& a, const BuildSpec& b)
        {
            return a.id == b.id && a.frame == b.frame && a.wheelbaseMm == b.wheelbaseMm &&
                   a.prop.diameterIn == b.prop.diameterIn && a.prop.pitchIn == b.prop.pitchIn &&
                   a.prop.blades == b.prop.blades && a.prop.massG == b.prop.massG &&
                   a.motor.statorWidthMm == b.motor.statorWidthMm && a.motor.statorHeightMm == b.motor.statorHeightMm &&
                   a.motor.kv == b.motor.kv && a.motor.massG == b.motor.massG && a.battery.cells == b.battery.cells &&
                   a.battery.capacityMah == b.battery.capacityMah &&
                   a.battery.voltsPerCellLoaded == b.battery.voltsPerCellLoaded && a.massG == b.massG &&
                   a.style == b.style && a.propsOut == b.propsOut;
        }

        int findHash(uint16_t h) const
        {
            for (int i = 0; i < PARAM_COUNT; ++i)
            {
                if (paramNameHash(paramTable()[i].name) == h) return i;
            }
            return -1;
        }

        char* stringSlot(ParamId id, uint8_t slot)
        {
            if (slot >= PROFILES) return nullptr;
            if (id == PARAM_PROFILE_NAME) return names[0][slot];
            if (id == PARAM_RATEPROFILE_NAME) return names[1][slot];
            if (id == PARAM_CRAFT_NAME) return slot == 0 ? craftName : nullptr;
            if (id == PARAM_RPM_FILTER_WEIGHTS) return slot == 0 ? rpmWeightsText : nullptr;
            if (id == PARAM_ACC_CALIBRATION) return slot == 0 ? accCalibrationText : nullptr;
            if (id == PARAM_MOTOR_OUTPUT_REORDERING) return slot == 0 ? motorOrderText : nullptr;
            if (id == PARAM_PINIO_BOX) return slot == 0 ? pinioBoxText : nullptr;
            if (id == PARAM_PINIO_CONFIG) return slot == 0 ? pinioConfigText : nullptr;
            if (id == PARAM_BEEPER_MELODY) return slot == 0 ? melodyText : nullptr;
            if (id == PARAM_CAMERA_CONTROL_BUTTON_RESISTANCE) return slot == 0 ? camButtonText : nullptr;
            return nullptr;
        }
        const char* stringSlot(ParamId id, uint8_t slot) const { return const_cast<CopterParams*>(this)->stringSlot(id, slot); }

        static bool sameText(const char* a, const char* b)
        {
            while (*a && *b && tolower(static_cast<unsigned char>(*a)) == tolower(static_cast<unsigned char>(*b)))
            {
                ++a;
                ++b;
            }
            return *a == '\0' && *b == '\0';
        }

        static void trimCopy(const char* in, char* out, size_t size)
        {
            if (!in) in = "";
            while (*in == ' ' || *in == '\t') ++in;
            size_t n = 0;
            while (in[n] && n + 1 < size)
            {
                out[n] = in[n];
                ++n;
            }
            while (n > 0 && (out[n - 1] == ' ' || out[n - 1] == '\t' || out[n - 1] == '\r' || out[n - 1] == '\n')) --n;
            out[n] = '\0';
        }

        CopterTune model;
        const imu::HardwareLpfSpec* chipLpf = nullptr;
        BuildSpec modelSpec = {};
        bool haveModel = false;
        bool begun = false;
        BuildSpec fileBuild = {};
        uint8_t fileIndex = 0;
        BuildOverrides fileOverrides = nullptr;
        float loopHz = 1000.0f;
        EscProtocol modelEsc = EscProtocol::ONESHOT125;   // протокол, по которому считана модель
        RcConfig rcConfig;
        GeoZoneTable geoZones;
        AdjRangeTable adjTable;
        led::LedStripConfig ledTable;
        float tableDefaults[PARAM_COUNT] = {};
        float defaults[PARAM_COUNT] = {};
        float scaledDefaults[SCALED_COUNT][PROFILES] = {};
        float values[PARAM_COUNT][PROFILES];
        uint8_t setMask[PARAM_COUNT];
        char names[2][PROFILES][NAME_LENGTH + 1];
        char craftName[NAME_LENGTH + 1] = {};
        char rpmWeightsText[NAME_LENGTH + 1] = {};   // rpm_filter_weights; пусто — 100,100,100
        char accCalibrationText[NAME_LENGTH + 1] = {};   // acc_calibration; пусто — 0,0,0,0
        char motorOrderText[NAME_LENGTH + 1] = {};   // motor_output_reordering; пусто — по порядку
        char pinioBoxText[NAME_LENGTH + 1] = {};     // pinio_box; пусто — как в файле платы
        char pinioConfigText[NAME_LENGTH + 1] = {};  // pinio_config; пусто — как в файле платы
        char melodyText[MELODY_TEXT_MAX + 1] = {};   // beeper_melody; пусто — MELODY_DEFAULT
        char camButtonText[25] = {};                 // camera_control_button_resistance; пусто — 450,270,150,68,0
        uint8_t pidIndex = 0;
        uint8_t rateIndex = 0;
    };

    static_assert(PARAM_OSD_RTH_RESERVE_POS - PARAM_OSD_LINK_QUALITY_POS + 1 == OSD_ELEMENT_COUNT, "osd_*_pos и OsdElement разошлись");
    static_assert(PARAM_OSD_STAT_MIN_RTH_RESERVE - PARAM_OSD_STAT_TIM_2 + 1 == OSD_STAT_COUNT, "osd_stat_* и OsdStat разошлись");
    static_assert(PARAM_OSD_WARN_RTH - PARAM_OSD_WARN_ARMING_DISABLE + 1 == OSD_WARN_COUNT, "osd_warn_* и OsdWarn разошлись");

    // Раскладка OSD из настроек osd_* (copter/Osd.h).
    inline OsdLayout osdLayoutFrom(const CopterParams& p)
    {
        OsdLayout l;
        for (uint8_t e = 0; e < OSD_ELEMENT_COUNT; ++e)
        {
            l.pos[e] = static_cast<uint16_t>(p.value(static_cast<ParamId>(PARAM_OSD_LINK_QUALITY_POS + e)));
        }
        l.stats = 0;
        for (uint8_t s = 0; s < OSD_STAT_COUNT; ++s)
        {
            if (p.value(static_cast<ParamId>(PARAM_OSD_STAT_TIM_2 + s)) > 0.5f) l.stats = static_cast<uint16_t>(l.stats | (1u << s));
        }
        l.warnings = 0;
        for (uint8_t w = 0; w < OSD_WARN_COUNT; ++w)
        {
            if (p.value(static_cast<ParamId>(PARAM_OSD_WARN_ARMING_DISABLE + w)) > 0.5f) l.warnings = static_cast<uint16_t>(l.warnings | (1u << w));
        }
        l.altAlarmM = static_cast<uint16_t>(p.value(PARAM_OSD_ALT_ALARM));
        l.capAlarmMah = static_cast<uint16_t>(p.value(PARAM_OSD_CAP_ALARM));
        l.linkQualityAlarm = static_cast<uint8_t>(p.value(PARAM_OSD_LINK_QUALITY_ALARM));
        l.rssiAlarm = static_cast<uint8_t>(p.value(PARAM_OSD_RSSI_ALARM));
        l.ahMaxPitch = static_cast<uint8_t>(p.value(PARAM_OSD_AH_MAX_PIT));
        l.ahMaxRoll = static_cast<uint8_t>(p.value(PARAM_OSD_AH_MAX_ROL));
        l.ahInvert = p.value(PARAM_OSD_AH_INVERT) > 0.5f;
        l.escTempAlarm = static_cast<uint8_t>(p.value(PARAM_OSD_ESC_TEMP_ALARM));
        return l;
    }
}
