#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ============================================================
// ESC passthrough (094): настройка и перепрошивка регуляторов через полётник —
// BLHeli Suite, BLHeli Configurator, ESC Configurator (esc-configurator.com)
// и Studio работают с регуляторами BLHeli_S / Bluejay / BLHeli_32 / AM32 по
// USB полётника, не разбирая коптер.
//
// Как это устроено (поведение — по описанию протоколов, код — свой):
//   1. Конфигуратор шлёт MSP_SET_PASSTHROUGH (245) — CopterMsp отвечает числом
//      моторов, консоль отдаёт порт USB склейке (main_copter.cpp), та гасит
//      моторы и забирает их ножки как обычные GPIO.
//   2. Дальше по USB идёт протокол 4-way interface (FourWay ниже): кадры
//      0x2F cmd addrH addrL len params… crcH crcL (CRC16 XMODEM, старший
//      байт первым), ответ 0x2E cmd addrH addrL len params… ack crcH crcL.
//   3. Каждую команду полётник переводит в протокол загрузчика BLHeli
//      (BlBootloader): по сигнальному проводу выбранного мотора, один провод
//      в обе стороны, 19200 бод 8N1, покой — высокий уровень. Команды
//      загрузчика — с CRC16 (полином 0xA001, младший байт первым), ответ —
//      байт-подтверждение (0x30 — успех).
//   4. Команда «выход» (0x34) — ответ и перезагрузка платы: моторы снова свои.
//
// Режимы регулятора (байт interface mode): 1 — SiLabs BLB (BLHeli_S, Bluejay),
// 2 — Atmel BLB (BLHeli на ATmega), 3 — Atmel SK (программатор, у нас нет),
// 4 — ARM BLB (BLHeli_32, AM32). Режим определяется по подписи чипа при
// подключении (cmd 0x37) или задаётся конфигуратором (0x3F).
//
// Линия (IOneWire) — в склейке (hal/stm32/Stm32EscOneWire.h), здесь только
// логика: без Arduino, тесты на ПК с поддельным загрузчиком (test_copter).
// ============================================================

namespace copter
{
namespace esc4way
{
    // ---- CRC ----
    inline uint16_t crcXmodem(uint16_t crc, uint8_t b)   // кадры 4-way (USB)
    {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (uint8_t i = 0; i < 8; ++i) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
        return crc;
    }

    inline uint16_t crcBoot(uint16_t crc, uint8_t b)   // загрузчик BLHeli (провод мотора)
    {
        crc ^= b;
        for (uint8_t i = 0; i < 8; ++i) crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001) : static_cast<uint16_t>(crc >> 1);
        return crc;
    }

    // ---- Линия до регуляторов ----
    class IOneWire
    {
    public:
        virtual ~IOneWire() = default;
        virtual uint8_t count() const = 0;                       // сколько моторов (линий)
        virtual bool select(uint8_t esc) = 0;                    // линия мотора esc — в покой (вход, подтяжка вверх)
        virtual void send(const uint8_t* data, uint16_t n) = 0;  // отправить и сразу отпустить линию на приём
        virtual int16_t receive(uint32_t timeoutMs) = 0;         // байт или -1 (не пришёл за timeoutMs)
    };

    // ---- Загрузчик BLHeli на регуляторе ----
    enum Mode : uint8_t { MODE_NONE = 0, MODE_SIL_BLB = 1, MODE_ATM_BLB = 2, MODE_ATM_SK = 3, MODE_ARM_BLB = 4 };

    namespace bl
    {
        enum : uint8_t
        {
            RUN = 0x00, PROG_FLASH = 0x01, ERASE_FLASH = 0x02, READ_FLASH_SIL = 0x03, VERIFY_FLASH_ARM = 0x04,
            READ_EEPROM = 0x04, PROG_EEPROM = 0x05, READ_FLASH_ATM = 0x07,
            KEEP_ALIVE = 0xFD, SET_BUFFER = 0xFE, SET_ADDRESS = 0xFF,
        };
        enum : uint8_t { SUCCESS = 0x30, ERROR_VERIFY = 0xC0, ERROR_COMMAND = 0xC1, ERROR_CRC = 0xC2, NONE = 0xFF };

        // Ожидание ответа: обычный, запись/стирание страницы флеша.
        static constexpr uint32_t TIMEOUT_MS = 50;
        static constexpr uint32_t WRITE_TIMEOUT_MS = 500;
        static constexpr uint32_t ERASE_TIMEOUT_MS = 1000;
    }

    // Подпись чипа → режим. SiLabs (EFM8 и C8051 у BLHeli_S/Bluejay) —
    // 0xE8xx…0xF8xx, Atmel ATmega — 0x93xx…0x95xx, остальное — ARM
    // (BLHeli_32, AM32: STM32/AT32/GD32 и др.).
    inline Mode modeForSignature(uint16_t sig)
    {
        const uint8_t hi = static_cast<uint8_t>(sig >> 8);
        if (sig == 0) return MODE_NONE;
        if (hi >= 0xE8 && hi <= 0xF8) return MODE_SIL_BLB;
        if (hi >= 0x93 && hi <= 0x95) return MODE_ATM_BLB;
        return MODE_ARM_BLB;
    }

    // Что загрузчик сообщил при подключении.
    struct DeviceInfo
    {
        uint16_t signature = 0;
        uint8_t input = 0;       // 4-й символ приветствия «471x» (вход сигнала у BLHeli)
        uint8_t bootVersion = 0;
        uint8_t bootPages = 0;
        bool connected() const { return signature != 0; }
    };

    class BlBootloader
    {
    public:
        explicit BlBootloader(IOneWire& wire) : line(wire) {}

        // Приветствие: нули, 0x0D, «BLHeli» и CRC одного «BLHeli» (F4 7D); ответ —
        // «471x», подпись (старший, младший), версия загрузчика, страниц, подтверждение.
        static constexpr uint8_t HELLO_ZEROS = 12;
        static void hello(uint8_t* buf)   // HELLO_ZEROS + 9 байт
        {
            static const char word[] = "BLHeli";
            memset(buf, 0, HELLO_ZEROS);
            buf[HELLO_ZEROS] = 0x0D;
            uint16_t crc = 0;
            for (uint8_t i = 0; i < 6; ++i)
            {
                buf[HELLO_ZEROS + 1 + i] = static_cast<uint8_t>(word[i]);
                crc = crcBoot(crc, static_cast<uint8_t>(word[i]));
            }
            buf[HELLO_ZEROS + 7] = static_cast<uint8_t>(crc & 0xFF);
            buf[HELLO_ZEROS + 8] = static_cast<uint8_t>(crc >> 8);
        }

        bool connect(DeviceInfo& info)
        {
            uint8_t h[HELLO_ZEROS + 9];
            hello(h);
            info = DeviceInfo();
            line.send(h, sizeof(h));
            uint8_t r[8];
            for (uint8_t i = 0; i < sizeof(r); ++i)
            {
                const int16_t b = line.receive(bl::TIMEOUT_MS);
                if (b < 0) return false;
                r[i] = static_cast<uint8_t>(b);
            }
            if (r[0] != '4' || r[1] != '7' || r[2] != '1') return false;
            if (ack(bl::TIMEOUT_MS) != bl::SUCCESS) return false;
            info.input = r[3];
            info.signature = static_cast<uint16_t>((r[4] << 8) | r[5]);
            info.bootVersion = r[6];
            info.bootPages = r[7];
            return info.connected();
        }

        // Связь жива: загрузчик на неизвестную ему команду отвечает ERROR_COMMAND.
        bool keepAlive()
        {
            const uint8_t c[] = { bl::KEEP_ALIVE, 0 };
            return sendWithCrc(c, sizeof(c)) && ack(bl::TIMEOUT_MS) == bl::ERROR_COMMAND;
        }

        // Запустить прошивку регулятора (ответа нет).
        void run()
        {
            const uint8_t c[] = { bl::RUN, 0 };
            sendWithCrc(c, sizeof(c));
        }

        // Прочитать n байт (1…256) с адреса: флеш (SiLabs/ARM или Atmel) или EEPROM Atmel.
        bool read(uint8_t command, uint16_t address, uint8_t* out, uint16_t n)
        {
            if (n == 0 || n > 256 || !setAddress(address)) return false;
            const uint8_t c[] = { command, static_cast<uint8_t>(n & 0xFF) };
            if (!sendWithCrc(c, sizeof(c))) return false;
            uint16_t crc = 0;
            for (uint16_t i = 0; i < n; ++i)
            {
                const int16_t b = line.receive(bl::TIMEOUT_MS);
                if (b < 0) return false;
                out[i] = static_cast<uint8_t>(b);
                crc = crcBoot(crc, out[i]);
            }
            const int16_t lo = line.receive(bl::TIMEOUT_MS);
            const int16_t hi = line.receive(bl::TIMEOUT_MS);
            if (lo < 0 || hi < 0) return false;
            const bool acked = ack(bl::TIMEOUT_MS) == bl::SUCCESS;   // всегда забрать: не сдвинуть следующий ответ
            return acked && static_cast<uint16_t>(lo | (hi << 8)) == crc;
        }

        // Записать n байт (1…256): адрес, буфер, команда записи (PROG_FLASH или PROG_EEPROM).
        bool write(uint8_t command, uint16_t address, const uint8_t* data, uint16_t n)
        {
            if (!setAddress(address) || !setBuffer(data, n)) return false;
            const uint8_t c[] = { command, 0x01 };
            return sendWithCrc(c, sizeof(c)) && ack(bl::WRITE_TIMEOUT_MS) == bl::SUCCESS;
        }

        // Стереть страницу флеша с адреса.
        bool erasePage(uint16_t address)
        {
            if (!setAddress(address)) return false;
            const uint8_t c[] = { bl::ERASE_FLASH, 0x01 };
            return sendWithCrc(c, sizeof(c)) && ack(bl::ERASE_TIMEOUT_MS) == bl::SUCCESS;
        }

        // Сверить флеш (только ARM): SUCCESS, ERROR_VERIFY или иное (нет связи — NONE).
        uint8_t verify(uint16_t address, const uint8_t* data, uint16_t n)
        {
            if (!setAddress(address) || !setBuffer(data, n)) return bl::NONE;
            const uint8_t c[] = { bl::VERIFY_FLASH_ARM, 0x01 };
            if (!sendWithCrc(c, sizeof(c))) return bl::NONE;
            return ack(bl::WRITE_TIMEOUT_MS);
        }

    private:
        IOneWire& line;

        bool sendWithCrc(const uint8_t* data, uint16_t n)
        {
            uint8_t buf[260];
            if (n > sizeof(buf) - 2) return false;
            uint16_t crc = 0;
            for (uint16_t i = 0; i < n; ++i)
            {
                buf[i] = data[i];
                crc = crcBoot(crc, data[i]);
            }
            buf[n] = static_cast<uint8_t>(crc & 0xFF);
            buf[n + 1] = static_cast<uint8_t>(crc >> 8);
            line.send(buf, static_cast<uint16_t>(n + 2));
            return true;
        }

        uint8_t ack(uint32_t timeoutMs)
        {
            const int16_t b = line.receive(timeoutMs);
            return b < 0 ? bl::NONE : static_cast<uint8_t>(b);
        }

        bool setAddress(uint16_t address)
        {
            const uint8_t c[] = { bl::SET_ADDRESS, 0, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address & 0xFF) };
            return sendWithCrc(c, sizeof(c)) && ack(bl::TIMEOUT_MS) == bl::SUCCESS;
        }

        // Длина (256 — 0x01 0x00), подтверждения на неё нет; затем сами данные с CRC.
        bool setBuffer(const uint8_t* data, uint16_t n)
        {
            if (n == 0 || n > 256) return false;
            const uint8_t c[] = { bl::SET_BUFFER, 0, static_cast<uint8_t>(n >> 8), static_cast<uint8_t>(n & 0xFF) };
            if (!sendWithCrc(c, sizeof(c))) return false;
            if (line.receive(1) >= 0) return false;   // загрузчик ждёт данные молча
            return sendWithCrc(data, n) && ack(bl::TIMEOUT_MS) == bl::SUCCESS;
        }
    };

    // ---- Протокол 4-way interface (USB ↔ полётник) ----
    namespace cmd
    {
        enum : uint8_t
        {
            TEST_ALIVE = 0x30, PROTOCOL_GET_VERSION = 0x31, GET_NAME = 0x32, GET_VERSION = 0x33, EXIT = 0x34,
            DEVICE_RESET = 0x35, DEVICE_INIT_FLASH = 0x37, DEVICE_ERASE_ALL = 0x38, DEVICE_PAGE_ERASE = 0x39,
            DEVICE_READ = 0x3A, DEVICE_WRITE = 0x3B, DEVICE_C2CK_LOW = 0x3C, DEVICE_READ_EEPROM = 0x3D,
            DEVICE_WRITE_EEPROM = 0x3E, SET_MODE = 0x3F, DEVICE_VERIFY = 0x40,
        };
    }
    namespace ack
    {
        enum : uint8_t
        {
            OK = 0x00, I_UNKNOWN_ERROR = 0x01, I_INVALID_CMD = 0x02, I_INVALID_CRC = 0x03, I_VERIFY_ERROR = 0x04,
            D_INVALID_COMMAND = 0x05, D_COMMAND_FAILED = 0x06, D_UNKNOWN_ERROR = 0x07, I_INVALID_CHANNEL = 0x08,
            I_INVALID_PARAM = 0x09, D_GENERAL_ERROR = 0x0F,
        };
    }

    static constexpr uint8_t PC_ESCAPE = 0x2F;   // кадр от компьютера
    static constexpr uint8_t FC_ESCAPE = 0x2E;   // ответ полётника
    static constexpr uint8_t PROTOCOL_VERSION = 108;
    static constexpr uint8_t INTERFACE_VERSION_HI = 200;   // «20.0.07»: 20007 / 100
    static constexpr uint8_t INTERFACE_VERSION_LO = 7;     // 20007 % 100
    static constexpr const char* INTERFACE_NAME = "m4wFCIntf";

    class FourWay
    {
    public:
        static constexpr size_t MAX_REPLY = 5 + 256 + 3;

        explicit FourWay(IOneWire& wire) : line(wire), boot(wire) {}

        // Байт с USB. true — кадр собран и обработан: ответ — reply()/replyLength().
        bool feed(uint8_t b)
        {
            if (pos == 0 && b != PC_ESCAPE) return false;   // мусор между кадрами
            frame[pos++] = b;
            if (pos < 5) return false;
            const uint16_t len = frame[4] ? frame[4] : 256;
            if (pos < static_cast<size_t>(5 + len + 2)) return false;
            process(len);
            pos = 0;
            return true;
        }

        const uint8_t* reply() const { return out; }
        size_t replyLength() const { return outLen; }
        bool exitRequested() const { return exitNow; }   // ответ на EXIT отправлен — перезагрузка
        Mode mode() const { return current; }
        const DeviceInfo& device() const { return info; }
        uint32_t frames = 0, crcErrors = 0;

    private:
        IOneWire& line;
        BlBootloader boot;
        uint8_t frame[5 + 256 + 2] = {};
        size_t pos = 0;
        uint8_t out[MAX_REPLY] = {};
        size_t outLen = 0;
        uint8_t params[256] = {};
        uint16_t paramLen = 1;
        Mode current = MODE_NONE;
        DeviceInfo info;
        bool exitNow = false;

        void process(uint16_t len)
        {
            ++frames;
            uint16_t crc = 0;
            for (size_t i = 0; i < static_cast<size_t>(5 + len); ++i) crc = crcXmodem(crc, frame[i]);
            const uint16_t got = static_cast<uint16_t>((frame[5 + len] << 8) | frame[5 + len + 1]);
            const uint8_t command = frame[1];
            const uint16_t address = static_cast<uint16_t>((frame[2] << 8) | frame[3]);
            const uint8_t* in = frame + 5;
            params[0] = 0;   // ответ по умолчанию — один нулевой байт
            paramLen = 1;
            uint8_t result = ack::OK;
            if (crc != got)
            {
                ++crcErrors;
                result = ack::I_INVALID_CRC;
            }
            else
                result = execute(command, address, in, len);
            build(command, address, result);
        }

        uint8_t execute(uint8_t command, uint16_t address, const uint8_t* in, uint16_t len)
        {
            switch (command)
            {
                case cmd::TEST_ALIVE:
                    if (info.connected() && !boot.keepAlive()) return ack::D_GENERAL_ERROR;
                    return ack::OK;
                case cmd::PROTOCOL_GET_VERSION:
                    params[0] = PROTOCOL_VERSION;
                    return ack::OK;
                case cmd::GET_NAME:
                    paramLen = static_cast<uint16_t>(strlen(INTERFACE_NAME));
                    memcpy(params, INTERFACE_NAME, paramLen);
                    return ack::OK;
                case cmd::GET_VERSION:
                    params[0] = INTERFACE_VERSION_HI;
                    params[1] = INTERFACE_VERSION_LO;
                    paramLen = 2;
                    return ack::OK;
                case cmd::EXIT:
                    exitNow = true;
                    return ack::OK;
                case cmd::SET_MODE:
                    if (in[0] < MODE_SIL_BLB || in[0] > MODE_ARM_BLB) return ack::I_INVALID_PARAM;
                    current = static_cast<Mode>(in[0]);
                    return ack::OK;
                case cmd::DEVICE_RESET:
                    if (!selectEsc(in[0])) return ack::I_INVALID_CHANNEL;
                    boot.run();
                    info = DeviceInfo();
                    return ack::OK;
                case cmd::DEVICE_INIT_FLASH:
                {
                    if (!selectEsc(in[0])) return ack::I_INVALID_CHANNEL;
                    // ответ: подпись (младший, старший), вход, режим
                    if (!boot.connect(info)) return ack::D_GENERAL_ERROR;
                    current = modeForSignature(info.signature);
                    params[0] = static_cast<uint8_t>(info.signature & 0xFF);
                    params[1] = static_cast<uint8_t>(info.signature >> 8);
                    params[2] = info.input;
                    params[3] = current;
                    paramLen = 4;
                    return ack::OK;
                }
                case cmd::DEVICE_READ:
                {
                    const uint16_t n = in[0] ? in[0] : 256;
                    const uint8_t c = current == MODE_ATM_BLB ? bl::READ_FLASH_ATM : bl::READ_FLASH_SIL;
                    if (!blMode()) return ack::I_INVALID_CMD;
                    if (!boot.read(c, address, params, n)) return ack::D_GENERAL_ERROR;
                    paramLen = n;
                    return ack::OK;
                }
                case cmd::DEVICE_WRITE:
                    if (!blMode()) return ack::I_INVALID_CMD;
                    return boot.write(bl::PROG_FLASH, address, in, len) ? ack::OK : ack::D_GENERAL_ERROR;
                case cmd::DEVICE_PAGE_ERASE:
                {
                    // страница: SiLabs — 512 байт, ARM — 1024
                    if (current != MODE_SIL_BLB && current != MODE_ARM_BLB) return ack::I_INVALID_CMD;
                    const uint16_t a = static_cast<uint16_t>(in[0] << (current == MODE_ARM_BLB ? 10 : 9));
                    params[0] = in[0];
                    return boot.erasePage(a) ? ack::OK : ack::D_GENERAL_ERROR;
                }
                case cmd::DEVICE_READ_EEPROM:
                {
                    if (current != MODE_ATM_BLB) return ack::I_INVALID_CMD;
                    const uint16_t n = in[0] ? in[0] : 256;
                    if (!boot.read(bl::READ_EEPROM, address, params, n)) return ack::D_GENERAL_ERROR;
                    paramLen = n;
                    return ack::OK;
                }
                case cmd::DEVICE_WRITE_EEPROM:
                    if (current != MODE_ATM_BLB) return ack::I_INVALID_CMD;
                    return boot.write(bl::PROG_EEPROM, address, in, len) ? ack::OK : ack::D_GENERAL_ERROR;
                case cmd::DEVICE_VERIFY:
                {
                    if (current != MODE_ARM_BLB) return ack::I_INVALID_CMD;
                    const uint8_t r = boot.verify(address, in, len);
                    if (r == bl::SUCCESS) return ack::OK;
                    return r == bl::ERROR_VERIFY ? ack::I_VERIFY_ERROR : ack::D_GENERAL_ERROR;
                }
                default:   // ERASE_ALL, C2CK_LOW (программатор Atmel SK / SiLabs C2 — у нас нет), неизвестные
                    return ack::I_INVALID_CMD;
            }
        }

        bool blMode() const { return current == MODE_SIL_BLB || current == MODE_ATM_BLB || current == MODE_ARM_BLB; }

        bool selectEsc(uint8_t esc)
        {
            if (esc >= line.count()) return false;
            return line.select(esc);
        }

        void build(uint8_t command, uint16_t address, uint8_t result)
        {
            size_t n = 0;
            out[n++] = FC_ESCAPE;
            out[n++] = command;
            out[n++] = static_cast<uint8_t>(address >> 8);
            out[n++] = static_cast<uint8_t>(address & 0xFF);
            out[n++] = static_cast<uint8_t>(paramLen & 0xFF);   // 256 → 0
            memcpy(out + n, params, paramLen);
            n += paramLen;
            out[n++] = result;
            uint16_t crc = 0;
            for (size_t i = 0; i < n; ++i) crc = crcXmodem(crc, out[i]);
            out[n++] = static_cast<uint8_t>(crc >> 8);
            out[n++] = static_cast<uint8_t>(crc & 0xFF);
            outLen = n;
        }
    };
}
}
