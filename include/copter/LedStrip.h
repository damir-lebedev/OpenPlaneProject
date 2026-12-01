#pragma once

// 155 · LED-лента WS2812 (как `led`, `color`, `mode_color` и ledstrip_* в BF).
//
// Строки CLI — как в BF 4.x (их пишет diff BF, их можно перенести):
//   led № x,y:направления:функция+надстройки:цвет      (led 0 7,0:N:FB:2)
//   color № h,s,v                                       (color 2 0,0,255)
//   mode_color режим функция цвет                       (mode_color 6 0 6)
// Сетка x,y — 0..15 (картинка рамы в Studio), направления — N E S W U D
// (нос, право, хвост, лево, верх, низ). Функция (одна буква):
//   C — свой цвет из палитры; F — цвет режима полёта по направлению (таблица
//   mode_color 0..5); A — ARM (зелёный — нет, синий — да); L — батарея (от
//   красного к зелёному по остатку); S — сила сигнала (так же); G — GPS (нет
//   спутников / нет фикса / фикс); R — кольцо тяги (бежит, пока ARM, быстрее
//   с газом).
// Надстройки (любые буквы): T — газ сдвигает оттенок; Y — радуга; O — бегущий
// огонь (Larson); B — мигание; V — цвет по частоте видеопередатчика;
// I — поворотники (сторона, куда отклонён стик); W — тревоги (failsafe,
// батарея, ARM запрещён).
// Палитра: 16 цветов HSV, насыщенность как в BF — 0 = чистый цвет, 255 = белый.
// mode_color: режимы 0..5 (ACRO, HEADFREE, HORIZON, ANGLE, MAG, ALTHOLD) ×
// направления 0..5; режим 6 — особые цвета (0 нет ARM, 1 ARM, 2 анимация,
// 3 фон, 4 фон мигания, 5 GPS без спутников, 6 GPS без фикса, 7 GPS фикс);
// режим 7 — канал AUX (хранится для переноса из BF, у нас не действует).
//
// Код BF не копировался: поведение — по документации, код свой.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace copter
{
namespace led
{
    constexpr uint8_t MAX_LEDS = 32;          // как LED_MAX_STRIP_LENGTH в BF
    constexpr uint8_t PALETTE = 16;
    constexpr uint8_t GRID = 16;              // x, y — 0..15
    constexpr uint8_t DIRECTIONS = 6;
    constexpr uint8_t FLIGHT_MODES = 6;       // mode_color 0..5
    constexpr uint8_t SPECIAL_MODE = 6;
    constexpr uint8_t AUX_MODE = 7;
    constexpr uint8_t SPECIAL_COLORS = 8;
    constexpr uint16_t HUE_MAX = 359;

    static constexpr char DIRECTION_CODES[] = "NESWUD";
    static constexpr char FUNCTION_CODES[] = "CFALSGR";
    static constexpr char OVERLAY_CODES[] = "TYOBVIW";

    enum Direction : uint8_t
    {
        DIR_N = 1 << 0,
        DIR_E = 1 << 1,
        DIR_S = 1 << 2,
        DIR_W = 1 << 3,
        DIR_U = 1 << 4,
        DIR_D = 1 << 5,
    };

    enum class Function : uint8_t
    {
        COLOR,
        FLIGHT_MODE,
        ARM_STATE,
        BATTERY,
        RSSI,
        GPS,
        THRUST_RING,
        COUNT,
    };

    enum Overlay : uint8_t
    {
        OV_THROTTLE = 1 << 0,
        OV_RAINBOW = 1 << 1,
        OV_LARSON = 1 << 2,
        OV_BLINK = 1 << 3,
        OV_VTX = 1 << 4,
        OV_INDICATOR = 1 << 5,
        OV_WARNING = 1 << 6,
    };

    enum Special : uint8_t
    {
        SC_DISARMED,
        SC_ARMED,
        SC_ANIMATION,
        SC_BACKGROUND,
        SC_BLINK_BACKGROUND,
        SC_GPS_NO_SATS,
        SC_GPS_NO_LOCK,
        SC_GPS_LOCKED,
    };

    // Строки mode_color 0..5 — как ledModeIndex_e в BF.
    enum class LedMode : uint8_t
    {
        ORIENTATION,   // ACRO (ни одного режима)
        HEADFREE,
        HORIZON,
        ANGLE,
        MAG,
        BARO,          // ALTHOLD (и POS HOLD у нас)
    };

    // Номера палитры по умолчанию (как в BF).
    enum Palette : uint8_t
    {
        BLACK = 0,
        WHITE,
        RED,
        ORANGE,
        YELLOW,
        LIME_GREEN,
        GREEN,
        MINT_GREEN,
        CYAN,
        LIGHT_BLUE,
        BLUE,
        DARK_VIOLET,
        MAGENTA,
        DEEP_PINK,
    };

    struct Hsv
    {
        uint16_t h = 0;   // 0..359
        uint8_t s = 0;    // 0 — чистый цвет, 255 — белый (как в BF)
        uint8_t v = 0;    // яркость
        bool operator==(const Hsv& o) const { return h == o.h && s == o.s && v == o.v; }
    };

    struct Rgb
    {
        uint8_t r = 0, g = 0, b = 0;
        bool operator==(const Rgb& o) const { return r == o.r && g == o.g && b == o.b; }
    };

    inline Hsv defaultColor(uint8_t i)
    {
        static const Hsv table[PALETTE] = {
            { 0, 0, 0 },   { 0, 255, 255 }, { 0, 0, 255 },   { 30, 0, 255 },  { 60, 0, 255 },  { 90, 0, 255 },
            { 120, 0, 255 }, { 150, 0, 255 }, { 180, 0, 255 }, { 210, 0, 255 }, { 240, 0, 255 }, { 270, 0, 255 },
            { 300, 0, 255 }, { 330, 0, 255 }, { 0, 0, 0 },     { 0, 0, 0 },
        };
        return table[i < PALETTE ? i : 0];
    }

    // mode_color по умолчанию: [режим][направление N E S W U D] — номер палитры.
    inline uint8_t defaultModeColor(uint8_t mode, uint8_t dir)
    {
        static const uint8_t table[FLIGHT_MODES][DIRECTIONS] = {
            { WHITE, DARK_VIOLET, RED, DEEP_PINK, BLUE, ORANGE },        // ACRO
            { LIME_GREEN, DARK_VIOLET, ORANGE, DEEP_PINK, BLUE, ORANGE }, // HEADFREE
            { BLUE, DARK_VIOLET, YELLOW, DEEP_PINK, BLUE, ORANGE },       // HORIZON
            { CYAN, DARK_VIOLET, YELLOW, DEEP_PINK, BLUE, ORANGE },       // ANGLE
            { MINT_GREEN, DARK_VIOLET, ORANGE, DEEP_PINK, BLUE, ORANGE }, // MAG
            { LIGHT_BLUE, DARK_VIOLET, RED, DEEP_PINK, BLUE, ORANGE },    // ALTHOLD
        };
        return mode < FLIGHT_MODES && dir < DIRECTIONS ? table[mode][dir] : 0;
    }

    inline uint8_t defaultSpecialColor(uint8_t i)
    {
        static const uint8_t table[SPECIAL_COLORS] = { GREEN, BLUE, WHITE, BLACK, BLACK, RED, ORANGE, GREEN };
        return i < SPECIAL_COLORS ? table[i] : 0;
    }

    // HSV (насыщенность как в BF) -> RGB.
    inline Rgb toRgb(const Hsv& c)
    {
        const uint16_t h = c.h % 360;
        const uint32_t sat = 255u - c.s;   // 255 — чистый цвет
        const uint32_t v = c.v;
        const uint32_t sector = h / 60u;
        const uint32_t frac = (h % 60u) * 255u / 60u;
        const uint32_t p = v * (255u - sat) / 255u;
        const uint32_t q = v * (255u - sat * frac / 255u) / 255u;
        const uint32_t t = v * (255u - sat * (255u - frac) / 255u) / 255u;
        Rgb o;
        auto set = [&](uint32_t r, uint32_t g, uint32_t b) {
            o.r = static_cast<uint8_t>(r);
            o.g = static_cast<uint8_t>(g);
            o.b = static_cast<uint8_t>(b);
        };
        switch (sector)
        {
            case 0: set(v, t, p); break;
            case 1: set(q, v, p); break;
            case 2: set(p, v, t); break;
            case 3: set(p, q, v); break;
            case 4: set(t, p, v); break;
            default: set(v, p, q); break;
        }
        return o;
    }

    struct LedConfig
    {
        uint8_t x = 0, y = 0;
        uint8_t directions = 0;    // биты Direction
        Function function = Function::COLOR;
        uint8_t overlays = 0;      // биты Overlay
        uint8_t color = 0;         // палитра 0..15
        bool used() const
        {
            return x || y || directions || function != Function::COLOR || overlays || color;
        }
        bool operator==(const LedConfig& o) const
        {
            return x == o.x && y == o.y && directions == o.directions && function == o.function && overlays == o.overlays &&
                   color == o.color;
        }
    };

    // Строка «x,y:NE:FB:2» -> LedConfig. false — ошибка (error — по-русски).
    inline bool parseLed(const char* s, LedConfig& out, char* error, size_t errorSize)
    {
        LedConfig c;
        const char* p = s;
        char* end = nullptr;
        const long x = strtol(p, &end, 10);
        if (end == p || *end != ',')
        {
            snprintf(error, errorSize, "led № x,y:направления:функция:цвет (led 0 7,0:N:FB:2)");
            return false;
        }
        p = end + 1;
        const long y = strtol(p, &end, 10);
        if (end == p || *end != ':' || x < 0 || x >= GRID || y < 0 || y >= GRID)
        {
            snprintf(error, errorSize, "x и y — 0..%u", GRID - 1);
            return false;
        }
        c.x = static_cast<uint8_t>(x);
        c.y = static_cast<uint8_t>(y);
        p = end + 1;
        for (; *p && *p != ':'; ++p)
        {
            const char* d = strchr(DIRECTION_CODES, *p >= 'a' && *p <= 'z' ? *p - 32 : *p);
            if (!d)
            {
                snprintf(error, errorSize, "направления — буквы %s", DIRECTION_CODES);
                return false;
            }
            c.directions |= static_cast<uint8_t>(1u << (d - DIRECTION_CODES));
        }
        if (*p != ':')
        {
            snprintf(error, errorSize, "led № x,y:направления:функция:цвет");
            return false;
        }
        ++p;
        bool haveFunction = false;
        for (; *p && *p != ':'; ++p)
        {
            const char ch = *p >= 'a' && *p <= 'z' ? static_cast<char>(*p - 32) : *p;
            const char* f = strchr(FUNCTION_CODES, ch);
            const char* o = strchr(OVERLAY_CODES, ch);
            if (f)
            {
                if (haveFunction)
                {
                    snprintf(error, errorSize, "функция одна: одна из букв %s", FUNCTION_CODES);
                    return false;
                }
                haveFunction = true;
                c.function = static_cast<Function>(f - FUNCTION_CODES);
            }
            else if (o)
            {
                c.overlays |= static_cast<uint8_t>(1u << (o - OVERLAY_CODES));
            }
            else
            {
                snprintf(error, errorSize, "функция — %s, надстройки — %s", FUNCTION_CODES, OVERLAY_CODES);
                return false;
            }
        }
        if (*p != ':')
        {
            snprintf(error, errorSize, "led № x,y:направления:функция:цвет");
            return false;
        }
        ++p;
        const long color = strtol(p, &end, 10);
        while (*end == ' ' || *end == '\r' || *end == '\n') ++end;
        if (end == p || *end || color < 0 || color >= PALETTE)
        {
            snprintf(error, errorSize, "цвет — 0..%u (палитра)", PALETTE - 1);
            return false;
        }
        c.color = static_cast<uint8_t>(color);
        out = c;
        return true;
    }

    // Одним числом (строка "@led" для Studio — короче строк BF, влезает в
    // очередь USB): x | y<<4 | направления<<8 | функция<<14 | надстройки<<17 | цвет<<24.
    inline uint32_t packLed(const LedConfig& c)
    {
        return static_cast<uint32_t>(c.x) | (static_cast<uint32_t>(c.y) << 4) | (static_cast<uint32_t>(c.directions) << 8) |
               (static_cast<uint32_t>(c.function) << 14) | (static_cast<uint32_t>(c.overlays) << 17) |
               (static_cast<uint32_t>(c.color) << 24);
    }

    inline void formatLed(const LedConfig& c, char* out, size_t size)
    {
        char dirs[DIRECTIONS + 1] = {};
        uint8_t n = 0;
        for (uint8_t i = 0; i < DIRECTIONS; ++i)
        {
            if (c.directions & (1u << i)) dirs[n++] = DIRECTION_CODES[i];
        }
        char fn[9] = {};
        uint8_t k = 0;
        fn[k++] = FUNCTION_CODES[static_cast<uint8_t>(c.function) % static_cast<uint8_t>(Function::COUNT)];
        for (uint8_t i = 0; i < 7; ++i)
        {
            if (c.overlays & (1u << i)) fn[k++] = OVERLAY_CODES[i];
        }
        snprintf(out, size, "%u,%u:%s:%s:%u", c.x, c.y, dirs, fn, c.color);
    }

    // Всё, что пишут `led`, `color`, `mode_color`; хранится во флеше (ключ "led").
    class LedStripConfig
    {
    public:
        static constexpr uint8_t STORE_VERSION = 1;
        // [версия][n][n × (№, x|y<<4, направления, функция, надстройки, цвет)]
        // [m][m × (№, h lo, h hi, s, v)][k][k × (режим, функция, значение)]
        static constexpr size_t LED_BYTES = 6, COLOR_BYTES = 5, MODE_BYTES = 3;
        static constexpr size_t MODE_SLOTS = FLIGHT_MODES * DIRECTIONS + SPECIAL_COLORS + 1;
        static constexpr size_t STORE_MAX = 4 + MAX_LEDS * LED_BYTES + PALETTE * COLOR_BYTES + MODE_SLOTS * MODE_BYTES;

        LedStripConfig() { reset(); }

        void reset()
        {
            for (auto& l : leds) l = LedConfig();
            for (uint8_t i = 0; i < PALETTE; ++i) colors[i] = defaultColor(i);
            for (uint8_t m = 0; m < FLIGHT_MODES; ++m)
                for (uint8_t d = 0; d < DIRECTIONS; ++d) modes[m][d] = defaultModeColor(m, d);
            for (uint8_t i = 0; i < SPECIAL_COLORS; ++i) specials[i] = defaultSpecialColor(i);
            auxChannel = 0;
        }

        const LedConfig& led(uint8_t i) const { return leds[i < MAX_LEDS ? i : 0]; }
        const Hsv& color(uint8_t i) const { return colors[i < PALETTE ? i : 0]; }
        uint8_t modeColor(uint8_t mode, uint8_t dir) const
        {
            return mode < FLIGHT_MODES && dir < DIRECTIONS ? modes[mode][dir] : 0;
        }
        uint8_t specialColor(uint8_t i) const { return i < SPECIAL_COLORS ? specials[i] : 0; }
        uint8_t aux() const { return auxChannel; }

        // Сколько светодиодов в ленте: последний настроенный + 1 (пустые между — тёмные).
        uint8_t count() const
        {
            for (int i = MAX_LEDS - 1; i >= 0; --i)
            {
                if (leds[i].used()) return static_cast<uint8_t>(i + 1);
            }
            return 0;
        }

        bool ledIsDefault(uint8_t i) const { return !led(i).used(); }
        bool colorIsDefault(uint8_t i) const { return color(i) == defaultColor(i); }
        // Значение строки mode_color и умолчание (режим 7 — канал AUX).
        bool modeValue(uint8_t mode, uint8_t fn, uint8_t& value, uint8_t& def) const
        {
            if (mode < FLIGHT_MODES && fn < DIRECTIONS)
            {
                value = modes[mode][fn];
                def = defaultModeColor(mode, fn);
                return true;
            }
            if (mode == SPECIAL_MODE && fn < SPECIAL_COLORS)
            {
                value = specials[fn];
                def = defaultSpecialColor(fn);
                return true;
            }
            if (mode == AUX_MODE && fn == 0)
            {
                value = auxChannel;
                def = 0;
                return true;
            }
            return false;
        }

        bool isDefault() const
        {
            for (uint8_t i = 0; i < MAX_LEDS; ++i)
                if (!ledIsDefault(i)) return false;
            for (uint8_t i = 0; i < PALETTE; ++i)
                if (!colorIsDefault(i)) return false;
            for (uint8_t m = 0; m <= AUX_MODE; ++m)
            {
                for (uint8_t f = 0; f < 8; ++f)
                {
                    uint8_t v = 0, d = 0;
                    if (modeValue(m, f, v, d) && v != d) return false;
                }
            }
            return true;
        }

        // «№ x,y:направления:функция:цвет»
        bool parseLedCommand(const char* args, char* error, size_t errorSize)
        {
            char* end = nullptr;
            const long i = strtol(args, &end, 10);
            if (end == args || i < 0 || i >= MAX_LEDS)
            {
                snprintf(error, errorSize, "№ светодиода 0-%u", MAX_LEDS - 1);
                return false;
            }
            while (*end == ' ') ++end;
            LedConfig c;
            if (!parseLed(end, c, error, errorSize)) return false;
            leds[i] = c;
            return true;
        }

        // «№ h,s,v»
        bool parseColorCommand(const char* args, char* error, size_t errorSize)
        {
            long v[4] = {};
            const char* p = args;
            char* end = nullptr;
            for (int k = 0; k < 4; ++k)
            {
                while (*p == ' ') ++p;
                v[k] = strtol(p, &end, 10);
                if (end == p)
                {
                    snprintf(error, errorSize, "color № h,s,v (h 0-359, s и v 0-255)");
                    return false;
                }
                p = end;
                if (k == 0) continue;
                if (k < 3 && *p != ',')
                {
                    snprintf(error, errorSize, "color № h,s,v (h 0-359, s и v 0-255)");
                    return false;
                }
                if (k < 3) ++p;
            }
            while (*p == ' ' || *p == '\r' || *p == '\n') ++p;
            if (*p || v[0] < 0 || v[0] >= PALETTE || v[1] < 0 || v[1] > HUE_MAX || v[2] < 0 || v[2] > 255 || v[3] < 0 ||
                v[3] > 255)
            {
                snprintf(error, errorSize, "color 0-%u h,s,v: h 0-359, s и v 0-255", PALETTE - 1);
                return false;
            }
            colors[v[0]] = Hsv{ static_cast<uint16_t>(v[1]), static_cast<uint8_t>(v[2]), static_cast<uint8_t>(v[3]) };
            return true;
        }

        // «режим функция значение»
        bool parseModeCommand(const char* args, char* error, size_t errorSize)
        {
            long v[3] = {};
            const char* p = args;
            char* end = nullptr;
            for (int k = 0; k < 3; ++k)
            {
                v[k] = strtol(p, &end, 10);
                if (end == p)
                {
                    snprintf(error, errorSize, "mode_color режим функция цвет");
                    return false;
                }
                p = end;
            }
            while (*p == ' ' || *p == '\r' || *p == '\n') ++p;
            uint8_t cur = 0, def = 0;
            if (*p || v[0] < 0 || v[1] < 0 || !modeValue(static_cast<uint8_t>(v[0]), static_cast<uint8_t>(v[1]), cur, def))
            {
                snprintf(error, errorSize, "режимы 0-5 × направления 0-5, 6 × особые 0-7, 7 0 — канал AUX");
                return false;
            }
            if (v[2] < 0 || v[2] >= PALETTE)
            {
                snprintf(error, errorSize, "цвет 0-%u", PALETTE - 1);
                return false;
            }
            const uint8_t value = static_cast<uint8_t>(v[2]);
            if (v[0] < FLIGHT_MODES) modes[v[0]][v[1]] = value;
            else if (v[0] == SPECIAL_MODE) specials[v[1]] = value;
            else auxChannel = value;
            return true;
        }

        void formatLedRow(uint8_t i, char* out, size_t size) const
        {
            char body[32];
            formatLed(led(i), body, sizeof(body));
            snprintf(out, size, "led %u %s", i, body);
        }
        void formatColorRow(uint8_t i, char* out, size_t size) const
        {
            const Hsv& c = color(i);
            snprintf(out, size, "color %u %u,%u,%u", i, c.h, c.s, c.v);
        }

        void setLed(uint8_t i, const LedConfig& c)
        {
            if (i < MAX_LEDS) leds[i] = c;
        }
        void setColor(uint8_t i, const Hsv& c)
        {
            if (i < PALETTE) colors[i] = c;
        }

        // Запись во флеш потоком (out.put(указатель, длина)): без буфера на стеке —
        // Params::save сначала считает длину и CRC, потом пишет прямо в хранилище.
        template <typename Out>
        void writeTo(Out& out) const
        {
            const uint8_t version = STORE_VERSION;
            out.put(&version, 1);
            uint8_t count = 0;
            for (const auto& c : leds) count = static_cast<uint8_t>(count + (c.used() ? 1 : 0));
            out.put(&count, 1);
            for (uint8_t i = 0; i < MAX_LEDS; ++i)
            {
                const LedConfig& c = leds[i];
                if (!c.used()) continue;
                const uint8_t row[LED_BYTES] = { i, static_cast<uint8_t>(c.x | (c.y << 4)), c.directions,
                                                 static_cast<uint8_t>(c.function), c.overlays, c.color };
                out.put(row, LED_BYTES);
            }
            count = 0;
            for (uint8_t i = 0; i < PALETTE; ++i) count = static_cast<uint8_t>(count + (colorIsDefault(i) ? 0 : 1));
            out.put(&count, 1);
            for (uint8_t i = 0; i < PALETTE; ++i)
            {
                if (colorIsDefault(i)) continue;
                const uint8_t row[COLOR_BYTES] = { i, static_cast<uint8_t>(colors[i].h), static_cast<uint8_t>(colors[i].h >> 8),
                                                   colors[i].s, colors[i].v };
                out.put(row, COLOR_BYTES);
            }
            count = 0;
            for (uint8_t pass = 0; pass < 2; ++pass)
            {
                if (pass == 1) out.put(&count, 1);
                for (uint8_t m = 0; m <= AUX_MODE; ++m)
                {
                    for (uint8_t f = 0; f < 8; ++f)
                    {
                        uint8_t v = 0, d = 0;
                        if (!modeValue(m, f, v, d) || v == d) continue;
                        if (pass == 0)
                        {
                            ++count;
                            continue;
                        }
                        const uint8_t row[MODE_BYTES] = { m, f, v };
                        out.put(row, MODE_BYTES);
                    }
                }
            }
        }

        size_t serialize(uint8_t* out, size_t capacity) const
        {
            struct Buf
            {
                uint8_t* p;
                size_t cap, n;
                void put(const void* d, size_t len)
                {
                    if (n + len <= cap) memcpy(p + n, d, len);
                    n += len;
                }
            } w{ out, capacity, 0 };
            writeTo(w);
            return w.n <= capacity ? w.n : 0;
        }

        // Не та версия или порченые данные — что не прочлось, по умолчанию.
        bool deserialize(const uint8_t* data, size_t length)
        {
            reset();
            if (!data || length < 2 || data[0] != STORE_VERSION) return false;
            size_t at = 1;
            uint8_t count = data[at++];
            for (uint8_t k = 0; k < count; ++k, at += LED_BYTES)
            {
                if (at + LED_BYTES > length) return false;
                const uint8_t* d = data + at;
                if (d[0] >= MAX_LEDS || d[3] >= static_cast<uint8_t>(Function::COUNT) || d[5] >= PALETTE) continue;
                LedConfig& c = leds[d[0]];
                c.x = d[1] & 0x0F;
                c.y = d[1] >> 4;
                c.directions = d[2] & 0x3F;
                c.function = static_cast<Function>(d[3]);
                c.overlays = d[4] & 0x7F;
                c.color = d[5];
            }
            if (at >= length) return false;
            count = data[at++];
            for (uint8_t k = 0; k < count; ++k, at += COLOR_BYTES)
            {
                if (at + COLOR_BYTES > length) return false;
                const uint8_t* d = data + at;
                const uint16_t h = static_cast<uint16_t>(d[1] | (d[2] << 8));
                if (d[0] >= PALETTE || h > HUE_MAX) continue;
                colors[d[0]] = Hsv{ h, d[3], d[4] };
            }
            if (at >= length) return false;
            count = data[at++];
            for (uint8_t k = 0; k < count; ++k, at += MODE_BYTES)
            {
                if (at + MODE_BYTES > length) return false;
                const uint8_t* d = data + at;
                uint8_t v = 0, def = 0;
                if (!modeValue(d[0], d[1], v, def) || d[2] >= PALETTE) continue;
                if (d[0] < FLIGHT_MODES) modes[d[0]][d[1]] = d[2];
                else if (d[0] == SPECIAL_MODE) specials[d[1]] = d[2];
                else auxChannel = d[2];
            }
            return true;
        }

    private:
        LedConfig leds[MAX_LEDS];
        Hsv colors[PALETTE];
        uint8_t modes[FLIGHT_MODES][DIRECTIONS] = {};
        uint8_t specials[SPECIAL_COLORS] = {};
        uint8_t auxChannel = 0;
    };

    // ---- что показывать ----

    enum class Profile : uint8_t
    {
        RACE,     // все — один цвет (ledstrip_race_color)
        BEACON,   // все мигают маяком
        STATUS,   // по строкам led
    };

    enum class ColorOrder : uint8_t
    {
        GRB,
        RGB,
        GRBW,
    };

    // ledstrip_* (Params.h).
    struct Settings
    {
        Profile profile = Profile::STATUS;
        uint8_t raceColor = ORANGE;
        uint8_t beaconColor = WHITE;
        uint16_t beaconPeriodMs = 500;
        uint8_t beaconPercent = 50;
        bool beaconArmedOnly = false;
        bool visualBeeper = false;
        uint8_t visualBeeperColor = WHITE;
        ColorOrder order = ColorOrder::GRB;
        uint8_t brightness = 100;      // 5..100 %
        uint16_t rainbowDelta = 0;     // сдвиг оттенка соседних светодиодов, °
        uint16_t rainbowFreq = 120;    // скорость радуги, °/с
    };

    // Состояние коптера для ленты (заполняет склейка).
    struct Inputs
    {
        bool armed = false;
        bool armBlocked = false;       // ARM запрещён (есть причины)
        bool failsafe = false;
        int8_t batteryPercent = -1;    // −1 — неизвестно
        bool batteryWarning = false;
        bool batteryCritical = false;
        int8_t rssiPercent = -1;
        bool gpsPresent = false;
        uint8_t gpsSats = 0;
        bool gpsFix = false;
        float throttle = 0.0f;         // 0..1
        LedMode mode = LedMode::ORIENTATION;
        float roll = 0, pitch = 0, yaw = 0;   // стики −1..1 как CopterRc: + вправо, + на себя (поворотники)
        bool beeper = false;           // пищалка звучит (ledstrip_visual_beeper)
        bool ledLow = false;           // режим LEDLOW — всё погасить
        uint16_t vtxMhz = 0;
        bool vtxPit = false;
    };

    // Цвета всех светодиодов на момент nowMs. Возвращает число светодиодов.
    class Renderer
    {
    public:
        uint8_t render(const LedStripConfig& cfg, const Settings& s, const Inputs& in, uint32_t nowMs, Rgb* out)
        {
            const uint8_t n = cfg.count();
            for (uint8_t i = 0; i < n; ++i) out[i] = Rgb();
            if (n == 0 || in.ledLow) return n;
            if (s.visualBeeper && in.beeper)
            {
                fill(out, n, cfg.color(s.visualBeeperColor), s);
                return n;
            }
            if (s.profile == Profile::RACE)
            {
                fill(out, n, cfg.color(s.raceColor), s);
                return n;
            }
            if (s.profile == Profile::BEACON)
            {
                const uint32_t period = s.beaconPeriodMs ? s.beaconPeriodMs : 1;
                const bool on = (!s.beaconArmedOnly || in.armed) && (nowMs % period) * 100u < period * s.beaconPercent;
                if (on) fill(out, n, cfg.color(s.beaconColor), s);
                return n;
            }
            // кольцо тяги: фаза бежит, пока ARM, быстрее с газом (2..20 шагов/с)
            if (in.armed)
            {
                const float stepsPerS = 2.0f + 18.0f * clamp01(in.throttle);
                ringPhase += stepsPerS * static_cast<float>(nowMs - lastMs) / 1000.0f;
                if (ringPhase > 1e6f) ringPhase = 0;
            }
            lastMs = nowMs;
            uint8_t ringCount = 0;
            for (uint8_t i = 0; i < n; ++i)
            {
                if (cfg.led(i).function == Function::THRUST_RING) ++ringCount;
            }
            uint8_t ringIndex = 0;
            const bool blinkOn = (nowMs / 250u) % 2u == 0;   // 2 Гц
            for (uint8_t i = 0; i < n; ++i)
            {
                const LedConfig& c = cfg.led(i);
                if (!c.used())
                {
                    out[i] = Rgb();
                    continue;
                }
                Hsv col = base(cfg, c, in, nowMs);
                if (c.function == Function::THRUST_RING)
                {
                    if (in.armed && ringCount)
                    {
                        const uint32_t pos = (static_cast<uint32_t>(ringPhase) + ringIndex) % ringCount;
                        if (pos % 2u) col = cfg.color(cfg.specialColor(SC_BACKGROUND));
                    }
                    ++ringIndex;
                }
                if (c.overlays & OV_THROTTLE)
                {
                    const int shift = static_cast<int>(-60.0f + 120.0f * clamp01(in.throttle));
                    col.h = static_cast<uint16_t>((col.h + 360 + shift) % 360);
                }
                if (c.overlays & OV_RAINBOW)
                {
                    const uint32_t turn = static_cast<uint32_t>(static_cast<uint64_t>(nowMs) * s.rainbowFreq / 1000u);
                    col.h = static_cast<uint16_t>((col.h + turn + static_cast<uint32_t>(s.rainbowDelta) * i) % 360u);
                    if (col.v == 0) col.v = 255;
                    col.s = 0;
                }
                if ((c.overlays & OV_VTX) && in.vtxMhz)
                {
                    // 5645..5945 МГц -> оттенок 0..300 (красный .. пурпурный)
                    const int f = in.vtxMhz < 5645 ? 5645 : in.vtxMhz > 5945 ? 5945 : in.vtxMhz;
                    col = Hsv{ static_cast<uint16_t>(f - 5645), 0, 255 };
                    if (in.vtxPit && !blinkOn) col = cfg.color(cfg.specialColor(SC_BLINK_BACKGROUND));
                }
                if (c.overlays & OV_LARSON)
                {
                    // огонь ходит туда-обратно по ленте за 1 с, рядом — половина, дальше — 1/8
                    const uint32_t span = n > 1 ? (n - 1u) * 2u : 1u;
                    const uint32_t step = (nowMs * span / 1000u) % span;
                    const int pos = static_cast<int>(step < n ? step : span - step);
                    const int dist = pos > i ? pos - i : i - pos;
                    col.v = static_cast<uint8_t>(dist == 0 ? col.v : dist == 1 ? col.v / 2 : col.v / 8);
                }
                if ((c.overlays & OV_BLINK) && !blinkOn) col = cfg.color(cfg.specialColor(SC_BLINK_BACKGROUND));
                if ((c.overlays & OV_INDICATOR) && indicator(c.directions, in) && blinkOn) col = cfg.color(ORANGE);
                if (c.overlays & OV_WARNING)
                {
                    Hsv warn;
                    if (warning(cfg, in, warn) && blinkOn) col = warn;
                }
                out[i] = toRgb(scaled(col, s));
            }
            return n;
        }

        // GPS: без спутников / без фикса / фикс; мигает числом спутников раз в 2 с (как писк).
        static uint8_t gpsSpecial(const Inputs& in)
        {
            if (!in.gpsPresent || in.gpsSats == 0) return SC_GPS_NO_SATS;
            return in.gpsFix ? SC_GPS_LOCKED : SC_GPS_NO_LOCK;
        }

    private:
        static float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

        static Hsv scaled(Hsv c, const Settings& s)
        {
            const uint8_t b = s.brightness < 5 ? 5 : s.brightness > 100 ? 100 : s.brightness;
            c.v = static_cast<uint8_t>(c.v * b / 100u);
            return c;
        }

        static void fill(Rgb* out, uint8_t n, const Hsv& c, const Settings& s)
        {
            const Rgb rgb = toRgb(scaled(c, s));
            for (uint8_t i = 0; i < n; ++i) out[i] = rgb;
        }

        static Hsv gradient(int8_t percent)
        {
            // красный (0 %) .. зелёный (100 %), неизвестно — красный
            const int p = percent < 0 ? 0 : percent > 100 ? 100 : percent;
            return Hsv{ static_cast<uint16_t>(p * 120 / 100), 0, 255 };
        }

        static Hsv base(const LedStripConfig& cfg, const LedConfig& c, const Inputs& in, uint32_t)
        {
            switch (c.function)
            {
                case Function::FLIGHT_MODE:
                {
                    uint8_t dir = 0;   // первое направление светодиода (нет — нос)
                    for (uint8_t d = 0; d < DIRECTIONS; ++d)
                    {
                        if (c.directions & (1u << d))
                        {
                            dir = d;
                            break;
                        }
                    }
                    return cfg.color(cfg.modeColor(static_cast<uint8_t>(in.mode), dir));
                }
                case Function::ARM_STATE: return cfg.color(cfg.specialColor(in.armed ? SC_ARMED : SC_DISARMED));
                case Function::BATTERY: return gradient(in.batteryPercent);
                case Function::RSSI: return gradient(in.rssiPercent);
                case Function::GPS: return cfg.color(cfg.specialColor(gpsSpecial(in)));
                case Function::THRUST_RING:
                case Function::COLOR:
                default: return cfg.color(c.color);
            }
        }

        // Поворотник: стик отклонён больше чем на половину в сторону направления светодиода.
        static bool indicator(uint8_t dirs, const Inputs& in)
        {
            constexpr float T = 0.5f;
            return ((dirs & DIR_E) && in.roll > T) || ((dirs & DIR_W) && in.roll < -T) || ((dirs & DIR_N) && in.pitch < -T) ||
                   ((dirs & DIR_S) && in.pitch > T) || ((dirs & DIR_U) && in.yaw > T) || ((dirs & DIR_D) && in.yaw < -T);
        }

        // Тревога: failsafe (голубой) > батарея (красный) > ARM запрещён (жёлтый).
        static bool warning(const LedStripConfig& cfg, const Inputs& in, Hsv& out)
        {
            if (in.failsafe) out = cfg.color(LIGHT_BLUE);
            else if (in.batteryWarning || in.batteryCritical) out = cfg.color(RED);
            else if (!in.armed && in.armBlocked) out = cfg.color(YELLOW);
            else return false;
            return true;
        }

        float ringPhase = 0;
        uint32_t lastMs = 0;
    };

    // ---- WS2812 на таймере ----

    // Ширины импульса бита в тиках таймера: период 1.25 мкс (800 кГц),
    // «0» — треть, «1» — две трети (допуски WS2812B/SK6812 перекрываются).
    struct Ticks
    {
        uint16_t period = 0, zero = 0, one = 0;
    };

    inline Ticks ticksFor(uint32_t timerHz)
    {
        Ticks t;
        t.period = static_cast<uint16_t>(timerHz / 800000u);
        t.zero = static_cast<uint16_t>(t.period * 32u / 100u);
        t.one = static_cast<uint16_t>(t.period * 64u / 100u);
        return t;
    }

    constexpr uint8_t TAIL_SLOTS = 2;   // нули после кадра: линия в покое (низкий)
    inline constexpr uint8_t bitsPerLed(ColorOrder o) { return o == ColorOrder::GRBW ? 32 : 24; }
    // Сколько светодиодов влезает в буфер words слотов.
    inline uint8_t ledsFit(size_t words, ColorOrder o)
    {
        const size_t n = words > TAIL_SLOTS ? (words - TAIL_SLOTS) / bitsPerLed(o) : 0;
        return static_cast<uint8_t>(n > MAX_LEDS ? MAX_LEDS : n);
    }

    // Буфер DMA: по слоту на бит (старший бит вперёд, порядок байт — order),
    // в конце — TAIL_SLOTS нулей. Возвращает число слотов.
    inline size_t encode(const Rgb* leds, uint8_t n, ColorOrder order, const Ticks& t, uint32_t* buf, size_t words)
    {
        n = n > ledsFit(words, order) ? ledsFit(words, order) : n;
        size_t k = 0;
        for (uint8_t i = 0; i < n; ++i)
        {
            const Rgb& c = leds[i];
            uint8_t bytes[4] = { c.g, c.r, c.b, 0 };
            if (order == ColorOrder::RGB)
            {
                bytes[0] = c.r;
                bytes[1] = c.g;
            }
            const uint8_t count = order == ColorOrder::GRBW ? 4 : 3;
            for (uint8_t b = 0; b < count; ++b)
            {
                for (int bit = 7; bit >= 0; --bit) buf[k++] = (bytes[b] >> bit) & 1u ? t.one : t.zero;
            }
        }
        for (uint8_t z = 0; z < TAIL_SLOTS; ++z) buf[k++] = 0;
        return k;
    }
}
}
