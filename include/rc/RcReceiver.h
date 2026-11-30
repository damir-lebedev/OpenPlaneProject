#pragma once
#include <Arduino.h>

#include "config/Channels.h"
#include "config/Config.h"
#include "hal/IUartPort.h"
#include "rc/CrsfParser.h"
#include "rc/FportParser.h"
#include "rc/Srxl2Parser.h"
#include "rc/GhstParser.h"
#include "rc/IBusParser.h"
#include "rc/RcChannelState.h"
#include "rc/RcInput.h"
#include "rc/RxLine.h"
#include "rc/SbusParser.h"
#include "rc/SpektrumParser.h"

// ============================================================
// ПРИЁМНИК ПУЛЬТА
//
// Кадры из UART -> RC_CHANNELS каналов (мкс) + признак «связи нет».
// Ничего не знает про failsafe-поведение самолёта, Servo или ARM.
// Протокол — Config::RX_PROTOCOL (коптер меняет его без пересборки:
// setProtocol(), настройка serialrx_provider):
//   iBUS — FlySky;  SBUS — FrSky, Futaba, RadioMaster, Jumper...;
//   CRSF — ExpressLRS, TBS Crossfire;  GHST — ImmersionRC Ghost;
//   FPORT — FrSky F.Port;  SPEK1024 / SPEK2048 — спутник Spektrum;
//   SRXL2 — Spektrum двусторонний (рукопожатие и ответы — здесь же).
// Разбор кадров — IBusParser / SbusParser / CrsfParser / GhstParser /
// FportParser / SpektrumParser; здесь общее:
// таймаут кадров, failsafe, реверс каналов, счётчики. Сам UART
// спрятан за IUartPort: пины — в реализации, сюда приходят скорость
// и формат кадра (у SBUS — 8E2 с инверсией).
//
// Потеря связи — любой из признаков (isSignalLost()):
//   • кадров нет дольше RX_TIMEOUT_US — обрыв провода, приёмник умер
//     или по потере связи молчит (так ExpressLRS по умолчанию);
//   • приёмник сам сообщает о failsafe: флаг в кадре SBUS и FPort,
//     качество связи 0 % в статистике CRSF и GHST;
//   • газ ниже RX_FAILSAFE_THROTTLE_US (канал газа — CH3, у коптера —
//     по карте каналов, setThrottleChannel()) — так failsafe сообщает FS-iA6B
//     (он кадры слать не перестаёт, см. комментарий у
//     RX_FAILSAFE_THROTTLE_US в Config.h) и любой приёмник, у которого
//     failsafe настроен «газ ниже минимума».
// ============================================================

static_assert(!Config::CHANNEL_REVERSED[Channels::THROTTLE],
              "CHANNEL_REVERSED: газ (CH3) реверсировать нельзя — потеря связи определяется по газу < RX_FAILSAFE_THROTTLE_US");

inline const char* rxProtocolName(Config::RxProtocol protocol)
{
    switch (protocol)
    {
        case Config::RxProtocol::SBUS: return "SBUS";
        case Config::RxProtocol::CRSF: return "CRSF";
        case Config::RxProtocol::GHST: return "GHST";
        case Config::RxProtocol::FPORT: return "FPort";
        case Config::RxProtocol::SPEK1024: return "SPEK1024";
        case Config::RxProtocol::SPEK2048: return "SPEK2048";
        case Config::RxProtocol::SRXL2: return "SRXL2";
        default:                       return "iBUS";
    }
}

class RcReceiver
{
public:

    explicit RcReceiver(IUartPort& port, Config::RxProtocol rxProtocol = Config::RX_PROTOCOL)
        : serial(port), protocol(rxProtocol)
    {
    }

    void begin()
    {
        // 117: полярность — родная для протокола, serialrx_inverted — наоборот (rc/RxLine.h)
        const UartFormat format = rc::rxFormat(protocol, lineInverted);
        // SRXL2 — всегда один провод (на TX порта)
        const bool halfOk = serial.setHalfDuplex(lineHalfDuplex || protocol == Config::RxProtocol::SRXL2);
        switch (protocol)
        {
            case Config::RxProtocol::SBUS:
                portReady = serial.begin(Config::SBUS_BAUDRATE, format);
                break;
            case Config::RxProtocol::CRSF:
                portReady = serial.begin(Config::CRSF_BAUDRATE, format);
                break;
            case Config::RxProtocol::GHST:
                portReady = serial.begin(Config::GHST_BAUDRATE, format);
                break;
            case Config::RxProtocol::FPORT:
                portReady = serial.begin(Config::FPORT_BAUDRATE, format);
                break;
            case Config::RxProtocol::SPEK1024:
            case Config::RxProtocol::SPEK2048:
                spektrum.setResolution(protocol == Config::RxProtocol::SPEK2048);
                portReady = serial.begin(Config::SPEKTRUM_BAUDRATE, format);
                break;
            case Config::RxProtocol::SRXL2:
                srxl2.begin(micros());
                portReady = serial.begin(Srxl2Parser::BAUD_SLOW, format);
                break;
            default:
                portReady = serial.begin(Config::IBUS_BAUDRATE, format);
                break;
        }
        portReady = portReady && halfOk;
        fportPollPending = false;
        ghstWindowPending = false;
        srxl2TelemetryPending = false;

        lastFrameTime = micros();
    }

    // Другой протокол без перезагрузки: порт открывается заново, до
    // первого кадра нового формата связь — «потеряна».
    // 117: serialrx_inverted / serialrx_halfduplex. До begin() или setProtocol().
    void setLine(bool inverted, bool halfDuplex)
    {
        if (inverted == lineInverted && halfDuplex == lineHalfDuplex) return;
        lineInverted = inverted;
        lineHalfDuplex = halfDuplex;
        lineChanged = true;
    }

    bool isLineInverted() const { return lineInverted; }
    bool isLineHalfDuplex() const { return lineHalfDuplex; }

    void setProtocol(Config::RxProtocol rxProtocol)
    {
        const bool changed = lineChanged;
        lineChanged = false;
        if (rxProtocol == protocol && portReady && !changed) return;
        protocol = rxProtocol;
        receivedAnyFrame = false;
        failsafeReported = false;
        begin();
    }

    // Spektrum шлёт каналы в порядке TAER (газ — первый). Самолёту нужен
    // AETR (газ — CH3, карты каналов нет) — по умолчанию переставляем;
    // коптер берёт сырой порядок, как BF (`map TAER1234`).
    void setSpektrumAetr(bool reorder) { spektrumAetr = reorder; }

    // Канал газа (порог failsafe по газу) — у коптера по карте `map`.
    void setThrottleChannel(uint8_t channel)
    {
        throttleChannel = channel < Config::RC_CHANNELS ? channel : Channels::THROTTLE;
    }

    // Вызывать каждый цикл: вычитывает всё, что накопилось в UART-буфере.
    void update()
    {
        while (serial.available())
        {
            const uint8_t value = static_cast<uint8_t>(serial.read());
            switch (protocol)
            {
                case Config::RxProtocol::SBUS:
                    if (sbus.feed(value)) accept(sbus.values(), sbus.failsafe());
                    break;
                case Config::RxProtocol::CRSF:
                    if (crsf.feed(value)) accept(crsf.values(), false);
                    break;
                case Config::RxProtocol::GHST:
                    if (ghst.feed(value)) accept(ghst.values(), false);
                    if (ghst.takeFrameEnd())
                    {
                        ghstWindowPending = true;
                        ghstWindowUs = micros();
                    }
                    break;
                case Config::RxProtocol::FPORT:
                    if (fport.feed(value)) accept(fport.values(), fport.failsafe());
                    if (fport.takeTelemetryRequest())
                    {
                        fportPollPending = true;
                        fportPollUs = micros();
                    }
                    break;
                case Config::RxProtocol::SPEK1024:
                case Config::RxProtocol::SPEK2048:
                    if (spektrum.feed(value, micros())) acceptSpektrum(spektrum.values(), false);
                    break;
                case Config::RxProtocol::SRXL2:
                    if (srxl2.feed(value, micros())) acceptSpektrum(srxl2.values(), srxl2.failsafe());
                    break;
                default:
                    if (ibus.feed(value)) accept(ibus.values(), false);
                    break;
            }
        }
        if (protocol == Config::RxProtocol::SRXL2) serviceSrxl2();
    }

    // SRXL2: номер полётника (srxl2_unit_id), 400000 бод (srxl2_baud_fast), UID.
    void configureSrxl2(uint8_t unitId, bool baudFast, uint32_t uid) { srxl2.configure(unitId, baudFast, uid); }

    // spektrum_sat_bind при SRXL2: приёмник — в привязку командой по проводу.
    void requestSrxl2Bind() { srxl2.requestBind(); }

    // SRXL2: приёмник спросил телеметрию у нас — один раз, ответ сразу
    // (sendSrxl2Telemetry с 16 байтами датчика X-Bus).
    bool srxl2TelemetryDue()
    {
        const bool due = srxl2TelemetryPending;
        srxl2TelemetryPending = false;
        return due;
    }

    void sendSrxl2Telemetry(const uint8_t* sensor)
    {
        uint8_t out[Srxl2Parser::TELEMETRY_LENGTH];
        serial.write(out, srxl2.telemetry(sensor, out));
    }

    const Srxl2Parser& srxl2State() const { return srxl2; }

    // Кадр MSP с пульта (CRSF 0x7A/0x7C) — CrsfParser::takeMsp; 0 — нет.
    // 117 · Телеметрия FPort: приёмник спросил — ответ не раньше 0.5 мс (он
    // ещё переключает линию на приём) и не позже 3 мс (окно закрыто). true —
    // один раз, пора писать ответ в порт приёмника.
    static constexpr uint32_t FPORT_REPLY_MIN_US = 500;
    static constexpr uint32_t FPORT_REPLY_MAX_US = 3000;

    bool fportReplyDue(uint32_t nowUs)
    {
        if (!fportPollPending) return false;
        const uint32_t waited = nowUs - fportPollUs;
        if (waited < FPORT_REPLY_MIN_US) return false;
        fportPollPending = false;
        if (waited > FPORT_REPLY_MAX_US) return false;
        return true;
    }

    // 115b · Телеметрия GHST: окно — 1–2 мс после целого кадра нам (Ghost
    // сам переключает провод на приём). true — один раз на кадр, и только
    // в режимах радио с обратным каналом (GhstParser::telemetryAllowed).
    static constexpr uint32_t GHST_REPLY_MIN_US = 1000;
    static constexpr uint32_t GHST_REPLY_MAX_US = 2000;

    bool ghstReplyDue(uint32_t nowUs)
    {
        if (!ghstWindowPending) return false;
        const uint32_t waited = nowUs - ghstWindowUs;
        if (waited < GHST_REPLY_MIN_US) return false;
        ghstWindowPending = false;
        return waited <= GHST_REPLY_MAX_US && ghst.telemetryAllowed();
    }

    // MSP с пульта: CRSF 0x7A/0x7C или GHST 0x21/0x22 — кадр целиком;
    // FPort 0x30/0x31 — только кусок (6 байт).
    uint8_t takeMsp(uint8_t* out)
    {
        if (protocol == Config::RxProtocol::GHST) return ghst.takeMsp(out);
        if (protocol == Config::RxProtocol::FPORT) return fport.takeMsp(out);
        return protocol == Config::RxProtocol::CRSF ? crsf.takeMsp(out) : 0;
    }

    const RcChannelState& getState() const
    {
        return state;
    }

    bool isSignalLost() const
    {
        return isFrameTimeout() || isFailsafeReported();
    }

    // Кадров нет дольше Config::RX_TIMEOUT_US — или не было ещё ни
    // одного: до первого кадра в каналах лежат значения по умолчанию
    // (все 1500), и принимать их за команды пульта нельзя (раньше CH7
    // = 1500 успевал включить STABILIZE до первого кадра).
    bool isFrameTimeout() const
    {
        return !receivedAnyFrame || (micros() - lastFrameTime) > Config::RX_TIMEOUT_US;
    }

    // Приёмник сообщает, что связи с пультом нет: флаг кадра, LQ = 0 или
    // failsafe-газ ниже нормы.
    bool isFailsafeReported() const
    {
        return failsafeReported || (protocol == Config::RxProtocol::CRSF && crsf.failsafe()) ||
               (protocol == Config::RxProtocol::GHST && ghst.failsafe());
    }

    uint32_t getLastFrameTime() const
    {
        return lastFrameTime;
    }

    uint32_t getGoodFrameCount() const { return goodFrames; }

    uint32_t getBadFrameCount() const
    {
        switch (protocol)
        {
            case Config::RxProtocol::SBUS: return sbus.badFrames();
            case Config::RxProtocol::CRSF: return crsf.badFrames();
            case Config::RxProtocol::GHST: return ghst.badFrames();
            case Config::RxProtocol::FPORT: return fport.badFrames();
            case Config::RxProtocol::SPEK1024:
            case Config::RxProtocol::SPEK2048: return spektrum.badFrames();
            case Config::RxProtocol::SRXL2: return srxl2.badFrames();
            default:                       return ibus.badFrames();
        }
    }

    Config::RxProtocol getProtocol() const { return protocol; }
    const char* getProtocolName() const { return rxProtocolName(protocol); }

    // Качество связи по радио, % — его сообщают CRSF и GHST (у FPort —
    // RSSI 0…100 %); −1 — неизвестно.
    int16_t getLinkQuality() const
    {
        if (protocol == Config::RxProtocol::CRSF) return crsf.linkQuality();
        if (protocol == Config::RxProtocol::GHST) return ghst.linkQuality();
        if (protocol == Config::RxProtocol::FPORT) return fport.linkQuality();
        if (protocol == Config::RxProtocol::SRXL2) return srxl2.linkQuality();
        return -1;
    }

    // Уровень сигнала, dBm — CRSF и GHST; 0 — неизвестно.
    int16_t getRssiDbm() const
    {
        if (protocol == Config::RxProtocol::CRSF) return crsf.rssiDbm();
        if (protocol == Config::RxProtocol::GHST) return ghst.rssiDbm();
        return 0;
    }

    // UART открылся в формате протокола. false — порт так не умеет
    // (SBUS без инверсии): кадров не будет, связь — «потеряна».
    bool isPortReady() const { return portReady; }


private:

    IUartPort& serial;
    Config::RxProtocol protocol;

    IBusParser ibus;
    SbusParser sbus;
    CrsfParser crsf;
    GhstParser ghst;
    FportParser fport;
    Srxl2Parser srxl2;
    bool srxl2TelemetryPending = false;
    SpektrumParser spektrum;

    RcChannelState state;

    uint32_t lastFrameTime = 0;
    bool receivedAnyFrame = false;
    bool failsafeReported = false;
    bool portReady = false;
    uint32_t goodFrames = 0;
    uint8_t throttleChannel = Channels::THROTTLE;
    bool spektrumAetr = true;
    bool lineInverted = false;
    bool lineHalfDuplex = false;
    bool lineChanged = false;
    bool fportPollPending = false;
    uint32_t fportPollUs = 0;
    bool ghstWindowPending = false;
    uint32_t ghstWindowUs = 0;

    static_assert(SpektrumParser::CHANNELS >= Config::RC_CHANNELS && Srxl2Parser::CHANNELS >= Config::RC_CHANNELS,
                  "каналов разбора меньше RC_CHANNELS");

    void acceptSpektrum(const uint16_t* raw, bool receiverFailsafe)
    {
        if (!spektrumAetr) return accept(raw, receiverFailsafe);
        uint16_t aetr[Config::RC_CHANNELS];
        for (uint8_t i = 0; i < Config::RC_CHANNELS; ++i) aetr[i] = raw[i];
        aetr[0] = raw[1];   // крен
        aetr[1] = raw[2];   // тангаж
        aetr[2] = raw[0];   // газ
        accept(aetr, receiverFailsafe);
    }

    // SRXL2: новая скорость после знакомства, наши ответы приёмнику.
    void serviceSrxl2()
    {
        uint32_t baud;
        if (srxl2.takeBaudChange(baud)) serial.begin(baud, rc::rxFormat(protocol, lineInverted));
        uint8_t out[Srxl2Parser::BIND_LENGTH];
        switch (srxl2.takeReply(micros()))
        {
            case Srxl2Parser::Reply::HANDSHAKE: serial.write(out, srxl2.handshake(out)); break;
            case Srxl2Parser::Reply::BIND: serial.write(out, srxl2.bind(out)); break;
            case Srxl2Parser::Reply::TELEMETRY: srxl2TelemetryPending = true; break;
            default: break;
        }
    }

    void accept(const uint16_t* values, bool receiverFailsafe)
    {
        for (uint8_t channel = 0; channel < Config::RC_CHANNELS; ++channel)
        {
            const uint16_t value = values[channel];

            // Потеря связи по газу — по сырому значению, до реверса каналов.
            if (channel == throttleChannel)
            {
                failsafeReported = receiverFailsafe || value < Config::RX_FAILSAFE_THROTTLE_US;
            }

            state.set(channel, Config::CHANNEL_REVERSED[channel] ? RcInput::reversed(value) : value);
        }

        goodFrames++;
        receivedAnyFrame = true;
        lastFrameTime = micros();
    }
};
