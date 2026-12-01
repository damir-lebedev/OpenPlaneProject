#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "copter/CopterController.h"
#include "telemetry/Msp.h"

// ============================================================
// 156 · Управление камерой: два способа, как в Betaflight.
//
// 1) Провод CC («camera control») от площадки платы к входу OSD камеры.
//    В камере пять кнопок джойстика — резисторы разной величины на землю,
//    подтянутые внутренним резистором к опорному напряжению. Полётник
//    «нажимает» кнопку ШИМ-ом через RC-фильтр: напряжение кнопки =
//    Vref·Rкнопки/(Rкнопки + Rвнутр), скважность = U/3.3 В; в покое — Vref.
//    Настройки — camera_control_* (имена и умолчания BF). Жесты стиков
//    (без ARM, газ в центре): рыск вправо — ENTER, крен влево/вправо —
//    LEFT/RIGHT, тангаж от себя/на себя — UP/DOWN; газ внизу + тангаж от
//    себя — UP на 2 с (так у многих камер открывается меню). Отличие от
//    BF: держишь стик — нажатия идут раздельно (кнопка, пауза 150 мс), а
//    не сливаются в одно долгое.
//
// 2) RunCam Device по UART (115200, протокол 1.0, кадры 0xCC … CRC8 DVB-S2):
//    при включении — запрос «кто ты» (rcdevice_init_dev_attempts раз через
//    rcdevice_init_dev_attempt_interval), в ответе — что камера умеет.
//    Режимы CAMERA CONTROL 1/2/3 — кнопка Wi-Fi, кнопка питания (запись),
//    смена режима; срабатывают по включению тумблера, один раз (тумблер,
//    включённый при загрузке, — сначала выключить). 1 и 3 — только без ARM.
//    Меню камеры стиками (без ARM): газ в центре + рыск вправо — открыть,
//    в меню рыск вправо — SET, крен/тангаж — стрелки, рыск влево — закрыть;
//    кнопка отпускается, когда стики вернулись в центр. Пока меню камеры
//    открыто, команды стиками и меню OSD молчат.
//
// Без Arduino — тесты на ПК (test_copter).
// ============================================================

namespace copter
{
namespace cam
{
    // Порядок кнопок — как в BF (camera_control_button_resistance).
    enum class Key : uint8_t
    {
        ENTER,
        LEFT,
        UP,
        RIGHT,
        DOWN,
        NONE,
    };
    constexpr uint8_t KEY_COUNT = 5;

    inline const char* keyName(Key k)
    {
        static const char* const names[] = { "ENTER", "LEFT", "UP", "RIGHT", "DOWN", "NONE" };
        return names[static_cast<uint8_t>(k) <= KEY_COUNT ? static_cast<uint8_t>(k) : KEY_COUNT];
    }

    inline Key keyFromName(const char* s)
    {
        for (uint8_t i = 0; i < KEY_COUNT; ++i)
        {
            const char* n = keyName(static_cast<Key>(i));
            size_t j = 0;
            while (n[j] && s[j] && (s[j] | 0x20) == (n[j] | 0x20)) ++j;
            if (!n[j] && !s[j]) return static_cast<Key>(i);
        }
        return Key::NONE;
    }

    // camera_control_mode: у нас все три — аппаратный ШИМ (DAC у F405 нет
    // на площадках CC, программный не нужен — таймер свободен).
    enum class PwmMode : uint8_t
    {
        HARDWARE_PWM,
        SOFTWARE_PWM,
        DAC_OUTPUT,   // «DAC» в BF; имя DAC занято макросом CMSIS
    };

    constexpr float MCU_VOLTS = 3.3f;
    constexpr uint32_t PWM_HZ = 1000000u / 128u;   // ~7.8 кГц: RC-фильтры на платах — под такую частоту
    constexpr uint16_t BUTTON_RES_MAX = 9999;       // 100 Ом; пять чисел до 9999 — 24 буквы
    constexpr const char* BUTTON_RES_DEFAULT = "450,270,150,68,0";

    struct PwmConfig
    {
        PwmMode mode = PwmMode::HARDWARE_PWM;
        uint16_t refVoltage = 330;            // ×10 мВ
        uint16_t keyDelayMs = 180;            // сколько держать кнопку
        uint16_t internalResistance = 470;    // ×100 Ом
        uint16_t buttonResistance[KEY_COUNT] = { 450, 270, 150, 68, 0 };   // ×100 Ом
        bool inverted = false;                // на плате транзистор: линия инвертирована
    };

    // "a,b,c,d,e" (0..9999, ×100 Ом) -> out; false — не так написано.
    inline bool parseResistances(const char* s, uint16_t out[KEY_COUNT])
    {
        uint16_t v[KEY_COUNT];
        const char* p = s ? s : "";
        for (uint8_t i = 0; i < KEY_COUNT; ++i)
        {
            while (*p == ' ') ++p;
            char* end = nullptr;
            const long x = strtol(p, &end, 10);
            if (end == p || x < 0 || x > BUTTON_RES_MAX) return false;
            v[i] = static_cast<uint16_t>(x);
            p = end;
            while (*p == ' ') ++p;
            if (i + 1 < KEY_COUNT)
            {
                if (*p != ',') return false;
                ++p;
            }
        }
        if (*p) return false;
        memcpy(out, v, sizeof(v));
        return true;
    }

    // Напряжение на входе камеры, В: кнопка нажата / покой.
    inline float keyVolts(const PwmConfig& c, Key k)
    {
        const float vref = c.refVoltage * 0.01f;
        if (static_cast<uint8_t>(k) >= KEY_COUNT) return vref;
        const float rb = c.buttonResistance[static_cast<uint8_t>(k)];
        const float total = rb + c.internalResistance;
        return total > 0.0f ? vref * rb / total : 0.0f;
    }

    // Скважность ШИМ 0..1 для напряжения (с учётом инверсии).
    inline float dutyForVolts(const PwmConfig& c, float volts)
    {
        float d = volts / MCU_VOLTS;
        d = d < 0.0f ? 0.0f : d > 1.0f ? 1.0f : d;
        return c.inverted ? 1.0f - d : d;
    }

    // Положение стиков, как rcSticks в BF: −1 низ, 0 центр, +1 верх (тангаж
    // «верх» — от себя). «Низ/верх» — дальше min_check/max_check.
    struct Sticks
    {
        int8_t thr = 0, yaw = 0, pit = 0, rol = 0;
        bool centered() const { return yaw == 0 && pit == 0 && rol == 0; }
    };

    inline Sticks sticksOf(const CopterRc& rc, uint16_t minCheck, uint16_t maxCheck)
    {
        const auto zone = [&](float us) -> int8_t { return us < minCheck ? -1 : us > maxCheck ? 1 : 0; };
        Sticks s;
        s.thr = zone(1000.0f + rc.throttle * 1000.0f);
        s.yaw = zone(1500.0f + rc.yaw * 500.0f);
        s.pit = zone(1500.0f - rc.pitch * 500.0f);   // у нас + — на себя
        s.rol = zone(1500.0f + rc.roll * 500.0f);
        return s;
    }

    // ---------------- 1) кнопки проводом CC ----------------

    class PwmKeys
    {
    public:
        static constexpr uint32_t GESTURE_MS = 50;    // STICK_DELAY_MS BF
        static constexpr uint32_t GAP_MS = 150;       // пауза между нажатиями, пока стик держат
        static constexpr uint32_t MENU_HOLD_MS = 2000;

        void configure(const PwmConfig& c) { cfg = c; }
        const PwmConfig& config() const { return cfg; }

        // Нажать кнопку на camera_control_key_delay + holdMs.
        bool press(Key k, uint32_t holdMs, uint32_t now)
        {
            if (static_cast<uint8_t>(k) >= KEY_COUNT) return false;
            key = k;
            until = now + cfg.keyDelayMs + holdMs;
            return true;
        }

        // Каждый цикл. sticks == nullptr — жестов нет (ARM, нет связи,
        // STICK COMMANDS DISABLE, меню OSD).
        void update(uint32_t now, const Sticks* sticks)
        {
            if (key != Key::NONE && static_cast<int32_t>(now - until) >= 0) key = Key::NONE;
            uint32_t hold = 0;
            const Key g = sticks ? gesture(*sticks, hold) : Key::NONE;
            const uint8_t id = g == Key::NONE ? 0 : static_cast<uint8_t>(static_cast<uint8_t>(g) + 1 + (hold ? 8 : 0));
            if (id != gestureId)
            {
                gestureId = id;
                since = now;
                fired = false;
            }
            if (!id || now - since < GESTURE_MS || key != Key::NONE) return;
            if (fired && (hold || static_cast<int32_t>(now - nextAt) < 0)) return;
            press(g, hold, now);
            fired = true;
            nextAt = until + GAP_MS;
        }

        Key pressed() const { return key; }
        float volts() const { return keyVolts(cfg, key); }
        float duty() const { return dutyForVolts(cfg, volts()); }

        // Жест стиков -> кнопка (hold — сколько держать сверх key_delay).
        static Key gesture(const Sticks& s, uint32_t& hold)
        {
            hold = 0;
            if (s.thr == -1 && s.yaw == 0 && s.pit == 1 && s.rol == 0)
            {
                hold = MENU_HOLD_MS;
                return Key::UP;
            }
            if (s.thr != 0) return Key::NONE;
            if (s.yaw == 1 && s.pit == 0 && s.rol == 0) return Key::ENTER;
            if (s.yaw != 0) return Key::NONE;
            if (s.pit == 0 && s.rol == -1) return Key::LEFT;
            if (s.pit == 1 && s.rol == 0) return Key::UP;
            if (s.pit == 0 && s.rol == 1) return Key::RIGHT;
            if (s.pit == -1 && s.rol == 0) return Key::DOWN;
            return Key::NONE;
        }

    private:
        PwmConfig cfg;
        Key key = Key::NONE;
        uint32_t until = 0;
        uint8_t gestureId = 0;
        uint32_t since = 0;
        uint32_t nextAt = 0;
        bool fired = false;
    };

    // ---------------- 2) RunCam Device по UART ----------------

    namespace rcdev
    {
        constexpr uint8_t HEADER = 0xCC;
        constexpr uint32_t BAUD = 115200;
        constexpr uint16_t KEY_TIMEOUT_MS = 400;
        constexpr uint8_t KEY_RETRIES = 2;

        enum Command : uint8_t
        {
            GET_DEVICE_INFO = 0x00,
            CAMERA_CONTROL = 0x01,
            KEY_PRESS = 0x02,
            KEY_RELEASE = 0x03,
            KEY_CONNECTION = 0x04,
        };

        enum CameraOp : uint8_t
        {
            WIFI_BUTTON = 0x00,
            POWER_BUTTON = 0x01,
            CHANGE_MODE = 0x02,
            START_RECORDING = 0x03,
            STOP_RECORDING = 0x04,
        };

        enum KeyOp : uint8_t
        {
            KEY_NONE = 0x00,
            KEY_SET = 0x01,
            KEY_LEFT = 0x02,
            KEY_RIGHT = 0x03,
            KEY_UP = 0x04,
            KEY_DOWN = 0x05,
        };

        enum ConnectionOp : uint8_t
        {
            OPEN = 0x01,
            CLOSE = 0x02,
        };

        namespace Feature
        {
            constexpr uint16_t POWER_BUTTON = 1u << 0;
            constexpr uint16_t WIFI_BUTTON = 1u << 1;
            constexpr uint16_t CHANGE_MODE = 1u << 2;
            constexpr uint16_t FIVE_KEY = 1u << 3;
            constexpr uint16_t START_RECORDING = 1u << 6;
            constexpr uint16_t STOP_RECORDING = 1u << 7;
        }

        inline uint8_t crc(const uint8_t* p, size_t n)
        {
            uint8_t c = 0;
            for (size_t i = 0; i < n; ++i) c = msp::crc8DvbS2(c, p[i]);
            return c;
        }

        // Длина ответа камеры на команду (0 — камера не отвечает).
        inline uint8_t responseLength(uint8_t cmd)
        {
            switch (cmd)
            {
                case GET_DEVICE_INFO: return 5;
                case KEY_PRESS:
                case KEY_RELEASE: return 2;
                case KEY_CONNECTION: return 3;
                default: return 0;
            }
        }

        // Кадр запроса: 0xCC, команда, данные, CRC. Возвращает длину.
        inline size_t request(uint8_t cmd, const uint8_t* data, uint8_t len, uint8_t* out)
        {
            out[0] = HEADER;
            out[1] = cmd;
            if (len) memcpy(out + 2, data, len);
            out[2 + len] = crc(out, 2u + len);
            return 3u + len;
        }

        inline KeyOp keyOp(Key k)
        {
            switch (k)
            {
                case Key::ENTER: return KEY_SET;
                case Key::LEFT: return KEY_LEFT;
                case Key::RIGHT: return KEY_RIGHT;
                case Key::UP: return KEY_UP;
                case Key::DOWN: return KEY_DOWN;
                default: return KEY_NONE;
            }
        }
    }

    class RcDevice
    {
    public:
        enum class State : uint8_t
        {
            OFF,         // порт не назначен
            PROBING,     // спрашиваем «кто ты»
            READY,
            NOT_FOUND,   // попытки кончились
        };

        struct Config
        {
            uint8_t attempts = 6;          // rcdevice_init_dev_attempts
            uint16_t intervalMs = 1000;    // rcdevice_init_dev_attempt_interval
        };

        struct Inputs
        {
            bool linkOk = false;
            bool armed = false;
            bool blocked = false;   // STICK COMMANDS DISABLE, CLI, меню OSD
            Sticks sticks;
            bool box[3] = {};       // CAMERA CONTROL 1..3
        };

        static constexpr size_t OUT_MAX = 8;

        void begin(const Config& c, uint32_t now)
        {
            cfg = c;
            state = State::PROBING;
            version = 0;
            featureBits = 0;
            menu = false;
            keyDown = false;
            needCenter = false;
            pending = Pending();
            queuedOp = -1;
            for (bool& b : latched) b = true;   // включённый при загрузке тумблер — не нажатие
            attemptsLeft = cfg.attempts;
            probeAt = now;
            if (attemptsLeft == 0) state = State::NOT_FOUND;
        }

        void stop()
        {
            state = State::OFF;
            pending = Pending();
            menu = false;
        }

        // Байт от камеры.
        void feed(uint8_t b, uint32_t now)
        {
            (void)now;
            if (!pending.active || pending.expect == 0) return;
            if (rxLen == 0 && b != rcdev::HEADER) return;   // шум до заголовка
            rx[rxLen++] = b;
            if (rxLen < pending.expect) return;
            const bool ok = rcdev::crc(rx, rxLen - 1u) == rx[rxLen - 1u];
            rxLen = 0;
            if (!ok) return;   // ждём повтора по таймауту
            onResponse();
        }

        // Каждый цикл: что отправить камере (байты в out, длина — результат).
        size_t update(uint32_t now, const Inputs& in, uint8_t* out)
        {
            if (state == State::OFF || state == State::NOT_FOUND) return 0;
            if (pending.active)
            {
                if (static_cast<int32_t>(now - pending.sentAt) < static_cast<int32_t>(pending.timeoutMs)) return 0;
                if (pending.retriesLeft == 0)
                {
                    onTimeout();
                    pending.active = false;
                }
                else
                {
                    --pending.retriesLeft;
                    return resend(now, out);
                }
            }
            if (state == State::PROBING)
            {
                if (attemptsLeft == 0)
                {
                    state = State::NOT_FOUND;
                    return 0;
                }
                if (static_cast<int32_t>(now - probeAt) < 0) return 0;
                --attemptsLeft;
                probeAt = now + cfg.intervalMs;
                return send(rcdev::GET_DEVICE_INFO, nullptr, 0, cfg.intervalMs, 0, now, out);
            }
            if (queuedOp >= 0)
            {
                const uint8_t op = static_cast<uint8_t>(queuedOp);
                queuedOp = -1;
                return send(rcdev::CAMERA_CONTROL, &op, 1, 0, 0, now, out);
            }
            const size_t n = boxes(in, now, out);
            if (n) return n;
            return fiveKey(in, now, out);
        }

        // Кнопка камеры вручную (CLI, Studio): false — камера не готова или не умеет.
        bool camera(rcdev::CameraOp op)
        {
            if (state != State::READY || !supports(op)) return false;
            queuedOp = op;
            return true;
        }

        bool supports(rcdev::CameraOp op) const
        {
            using namespace rcdev;
            switch (op)
            {
                case WIFI_BUTTON: return featureBits & Feature::WIFI_BUTTON;
                case POWER_BUTTON: return featureBits & Feature::POWER_BUTTON;
                case CHANGE_MODE: return featureBits & Feature::CHANGE_MODE;
                case START_RECORDING: return featureBits & Feature::START_RECORDING;
                case STOP_RECORDING: return featureBits & Feature::STOP_RECORDING;
            }
            return false;
        }

        State status() const { return state; }
        uint8_t protocolVersion() const { return version; }
        uint16_t features() const { return featureBits; }
        bool inMenu() const { return menu; }

    private:
        struct Pending
        {
            bool active = false;
            uint8_t cmd = 0;
            uint8_t frame[OUT_MAX] = {};
            uint8_t length = 0;
            uint8_t expect = 0;
            uint8_t arg = 0;
            uint8_t retriesLeft = 0;
            uint16_t timeoutMs = 0;
            uint32_t sentAt = 0;
        };

        size_t send(uint8_t cmd, const uint8_t* data, uint8_t len, uint16_t timeoutMs, uint8_t retries, uint32_t now,
                    uint8_t* out)
        {
            const size_t n = rcdev::request(cmd, data, len, out);
            const uint8_t expect = rcdev::responseLength(cmd);
            rxLen = 0;
            if (expect)
            {
                pending.active = true;
                pending.cmd = cmd;
                memcpy(pending.frame, out, n);
                pending.length = static_cast<uint8_t>(n);
                pending.expect = expect;
                pending.arg = len ? data[0] : 0;
                pending.retriesLeft = retries;
                pending.timeoutMs = timeoutMs;
                pending.sentAt = now;
            }
            return n;
        }

        size_t resend(uint32_t now, uint8_t* out)
        {
            memcpy(out, pending.frame, pending.length);
            pending.sentAt = now;
            rxLen = 0;
            return pending.length;
        }

        void onResponse()
        {
            pending.active = false;
            switch (pending.cmd)
            {
                case rcdev::GET_DEVICE_INFO:
                    version = rx[1];
                    featureBits = static_cast<uint16_t>(rx[2] | rx[3] << 8);
                    state = State::READY;
                    break;
                case rcdev::KEY_CONNECTION:
                    if ((rx[1] & 0x0F) == 1) menu = pending.arg == rcdev::OPEN;
                    break;
                default: break;
            }
        }

        void onTimeout()
        {
            // «кто ты» без ответа — следующая попытка по probeAt; меню — считаем закрытым
            if (pending.cmd == rcdev::KEY_CONNECTION && pending.arg == rcdev::CLOSE) menu = false;
        }

        size_t boxes(const Inputs& in, uint32_t now, uint8_t* out)
        {
            static const rcdev::CameraOp ops[3] = { rcdev::WIFI_BUTTON, rcdev::POWER_BUTTON, rcdev::CHANGE_MODE };
            for (uint8_t i = 0; i < 3; ++i)
            {
                const bool on = in.linkOk && in.box[i];
                if (!on)
                {
                    latched[i] = false;
                    continue;
                }
                if (latched[i]) continue;
                if (!supports(ops[i]))
                {
                    latched[i] = true;
                    continue;
                }
                if (in.armed && i != 1) continue;   // Wi-Fi и смена режима — только без ARM; запись — всегда
                latched[i] = true;
                const uint8_t op = ops[i];
                return send(rcdev::CAMERA_CONTROL, &op, 1, 0, 0, now, out);
            }
            return 0;
        }

        size_t fiveKey(const Inputs& in, uint32_t now, uint8_t* out)
        {
            if (!(featureBits & rcdev::Feature::FIVE_KEY) || in.armed || in.blocked || !in.linkOk) return 0;
            const Sticks& s = in.sticks;
            if (keyDown || needCenter)
            {
                if (!s.centered()) return 0;
                needCenter = false;
                if (!keyDown) return 0;
                keyDown = false;
                return send(rcdev::KEY_RELEASE, nullptr, 0, rcdev::KEY_TIMEOUT_MS, rcdev::KEY_RETRIES, now, out);
            }
            const bool yawRight = s.thr == 0 && s.yaw == 1 && s.pit == 0 && s.rol == 0;
            if (!menu)
            {
                if (!yawRight) return 0;
                needCenter = true;
                const uint8_t op = rcdev::OPEN;
                return send(rcdev::KEY_CONNECTION, &op, 1, rcdev::KEY_TIMEOUT_MS, rcdev::KEY_RETRIES, now, out);
            }
            if (s.thr == 0 && s.yaw == -1 && s.pit == 0 && s.rol == 0)
            {
                needCenter = true;
                const uint8_t op = rcdev::CLOSE;
                return send(rcdev::KEY_CONNECTION, &op, 1, rcdev::KEY_TIMEOUT_MS, rcdev::KEY_RETRIES, now, out);
            }
            Key k = Key::NONE;
            if (s.rol == -1) k = Key::LEFT;
            else if (s.pit == 1) k = Key::UP;
            else if (s.rol == 1) k = Key::RIGHT;
            else if (s.pit == -1) k = Key::DOWN;
            else if (yawRight) k = Key::ENTER;
            if (k == Key::NONE) return 0;
            keyDown = true;
            const uint8_t op = rcdev::keyOp(k);
            return send(rcdev::KEY_PRESS, &op, 1, rcdev::KEY_TIMEOUT_MS, rcdev::KEY_RETRIES, now, out);
        }

        Config cfg;
        State state = State::OFF;
        uint8_t version = 0;
        uint16_t featureBits = 0;
        bool menu = false;
        bool keyDown = false;
        bool needCenter = false;
        bool latched[3] = { true, true, true };
        int16_t queuedOp = -1;
        uint8_t attemptsLeft = 0;
        uint32_t probeAt = 0;
        Pending pending;
        uint8_t rx[8] = {};
        uint8_t rxLen = 0;
    };

    inline const char* stateName(RcDevice::State s)
    {
        switch (s)
        {
            case RcDevice::State::OFF: return "OFF";
            case RcDevice::State::PROBING: return "PROBING";
            case RcDevice::State::READY: return "READY";
            case RcDevice::State::NOT_FOUND: return "NOT_FOUND";
        }
        return "?";
    }

    // ---------------- оба способа вместе (склейка, CLI, Studio) ----------------

    class Camera
    {
    public:
        PwmKeys keys;
        RcDevice device;
        bool pwmReady = false;    // ножка CC с таймером
        bool uartOpen = false;    // UART камеры открыт

        struct Inputs
        {
            bool linkOk = false;
            bool armed = false;
            bool blocked = false;   // STICK COMMANDS DISABLE, CLI, меню OSD
            Sticks sticks;
            bool box[3] = {};
        };

        // Каждый цикл (раз в мс хватает). Байты для UART камеры — в out (до RcDevice::OUT_MAX).
        size_t tick(uint32_t now, const Inputs& in, uint8_t* out)
        {
            lastNow = now;
            if (pwmReady)
            {
                const bool gestures = in.linkOk && !in.armed && !in.blocked && !device.inMenu();
                keys.update(now, gestures ? &in.sticks : nullptr);
            }
            if (!uartOpen) return 0;
            RcDevice::Inputs d;
            d.linkOk = in.linkOk;
            d.armed = in.armed;
            d.blocked = in.blocked;
            d.sticks = in.sticks;
            for (uint8_t i = 0; i < 3; ++i) d.box[i] = in.box[i];
            return device.update(now, d, out);
        }

        bool inMenu() const { return uartOpen && device.inMenu(); }

        // CLI `camera`: пусто — что есть; key ИМЯ [мс] — нажать кнопку проводом CC;
        // wifi | power | mode | rec | stop — кнопка камеры RunCam. Ответ — в out.
        bool command(const char* args, bool armed, char* out, size_t size)
        {
            const uint32_t now = lastNow;
            const char* a = args ? args : "";
            while (*a == ' ') ++a;
            if (!*a)
            {
                describe(out, size);
                return true;
            }
            if (armed)
            {
                snprintf(out, size, "camera: только без ARM");
                return false;
            }
            if (isWord(a, "key"))
            {
                a += 3;
                while (*a == ' ') ++a;
                char name[8] = {};
                size_t n = 0;
                while (a[n] && a[n] != ' ' && n < sizeof(name) - 1)
                {
                    name[n] = a[n];
                    ++n;
                }
                const Key k = keyFromName(name);
                const long hold = strtol(a + n, nullptr, 10);
                if (k == Key::NONE || hold < 0 || hold > 5000)
                {
                    snprintf(out, size, "camera key ENTER|LEFT|UP|RIGHT|DOWN [0..5000 мс сверх camera_control_key_delay]");
                    return false;
                }
                if (!pwmReady)
                {
                    snprintf(out, size, "camera: провода CC нет (площадки CAMERA_CONTROL на плате нет или таймер занят)");
                    return false;
                }
                keys.press(k, static_cast<uint32_t>(hold), now);
                snprintf(out, size, "camera: %s %.2f В", keyName(k), static_cast<double>(keys.volts()));
                return true;
            }
            static const struct
            {
                const char* word;
                rcdev::CameraOp op;
            } ops[] = { { "wifi", rcdev::WIFI_BUTTON }, { "power", rcdev::POWER_BUTTON }, { "mode", rcdev::CHANGE_MODE },
                        { "rec", rcdev::START_RECORDING }, { "stop", rcdev::STOP_RECORDING } };
            for (const auto& o : ops)
            {
                if (!isWord(a, o.word)) continue;
                if (!uartOpen || device.status() != RcDevice::State::READY)
                {
                    snprintf(out, size, "camera: RunCam не на связи (serial_rcdevice_uart, ответ на запрос — camera)");
                    return false;
                }
                if (!device.camera(o.op))
                {
                    snprintf(out, size, "camera: камера не умеет %s (features 0x%04X)", o.word, device.features());
                    return false;
                }
                snprintf(out, size, "camera: %s отправлено", o.word);
                return true;
            }
            snprintf(out, size, "camera [key ИМЯ [мс] | wifi | power | mode | rec | stop]");
            return false;
        }

        // Одна строка: что есть и в каком состоянии.
        void describe(char* out, size_t size) const
        {
            const PwmConfig& c = keys.config();
            int n = snprintf(out, size, "CC: %s", pwmReady ? "есть" : "нет");
            if (pwmReady && n > 0 && static_cast<size_t>(n) < size)
                n += snprintf(out + n, size - n, " (покой %.2f В, кнопка %s)", static_cast<double>(c.refVoltage * 0.01f),
                              keyName(keys.pressed()));
            if (n > 0 && static_cast<size_t>(n) < size)
                n += snprintf(out + n, size - n, "; RunCam: %s", uartOpen ? stateName(device.status()) : "OFF");
            if (uartOpen && device.status() == RcDevice::State::READY && n > 0 && static_cast<size_t>(n) < size)
                snprintf(out + n, size - n, " (протокол %u, features 0x%04X%s)", device.protocolVersion(), device.features(),
                         device.inMenu() ? ", меню открыто" : "");
        }

    private:
        uint32_t lastNow = 0;

        static bool isWord(const char* s, const char* w)   // word() — макрос Arduino
        {
            size_t i = 0;
            while (w[i] && (s[i] | 0x20) == w[i]) ++i;
            return !w[i] && (s[i] == '\0' || s[i] == ' ');
        }
    };
}
}
