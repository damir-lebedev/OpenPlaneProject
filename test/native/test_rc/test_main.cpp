// ============================================================
// RC: снимок каналов, преобразования RcInput и приёмник: iBUS (кадры,
// CRC, 12-битные значения, потеря связи, пересинхронизация), SBUS
// (8E2 с инверсией, флаг failsafe, SBUS2) и CRSF (CRC8, качество связи).
//
// Запуск: pio test -e native -f native/test_rc
// ============================================================

#include <vector>
#include <Arduino.h>
#include <unity.h>

#include "rc/Packed11.h"
#include "rc/RcReceiver.h"
#include "rc/SpektrumBind.h"
#include "rc/RcChannelState.h"
#include "rc/RcInput.h"
#include "helpers/TestSupport.h"

void setUp() { resetWorld(); }
void tearDown() {}

// ------------------------------------------------------------
// RcChannelState
// ------------------------------------------------------------

void test_channel_state_defaults_are_safe()
{
    RcChannelState state;
    for (uint8_t ch = 0; ch < Config::RC_CHANNELS; ++ch)
    {
        const uint16_t expected = ch == Channels::THROTTLE ? Config::PWM_MIN : Config::PWM_CENTER;
        TEST_ASSERT_EQUAL_UINT16(expected, state.get(ch));
    }
}

void test_channel_state_ignores_out_of_range_indices()
{
    RcChannelState state;
    state.set(Channels::AILERON, 1900);
    state.set(Config::RC_CHANNELS, 1234);   // игнорируется
    TEST_ASSERT_EQUAL_UINT16(1900, state.get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.get(Config::RC_CHANNELS));
    TEST_ASSERT_EQUAL_UINT16(1900, state.data()[Channels::AILERON]);

    state.reset();
    TEST_ASSERT_EQUAL_UINT16(Config::PWM_CENTER, state.get(Channels::AILERON));
}

// ------------------------------------------------------------
// RcInput
// ------------------------------------------------------------

void test_clamp_limits_to_standard_pulse_range()
{
    TEST_ASSERT_EQUAL_UINT16(1000, RcInput::clamp(900));
    TEST_ASSERT_EQUAL_UINT16(1500, RcInput::clamp(1500));
    TEST_ASSERT_EQUAL_UINT16(2000, RcInput::clamp(2100));
}

void test_centered_maps_linearly_and_reverses()
{
    TEST_ASSERT_EQUAL_INT16(-500, RcInput::centered(1000, 500));
    TEST_ASSERT_EQUAL_INT16(0, RcInput::centered(1500, 500));
    TEST_ASSERT_EQUAL_INT16(250, RcInput::centered(1750, 500));
    TEST_ASSERT_EQUAL_INT16(500, RcInput::centered(2000, 500));
    TEST_ASSERT_EQUAL_INT16(-250, RcInput::centered(1750, 500, true));
    TEST_ASSERT_EQUAL_INT16(110, RcInput::centered(1750, 220));

    // Вход за пределами ограничивается до преобразования.
    TEST_ASSERT_EQUAL_INT16(500, RcInput::centered(2400, 500));
    TEST_ASSERT_EQUAL_INT16(-500, RcInput::centered(0, 500));
}

// ------------------------------------------------------------
// RcReceiver: iBUS
// ------------------------------------------------------------

void test_receiver_opens_uart_at_ibus_speed()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(115200, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::STANDARD_8N1);
    TEST_ASSERT_TRUE(receiver.isPortReady());
    TEST_ASSERT_EQUAL_STRING("iBUS", receiver.getProtocolName());
    TEST_ASSERT_EQUAL_INT16(-1, receiver.getLinkQuality());   // iBUS качество связи не сообщает
}

void test_signal_is_lost_until_first_frame()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();
    receiver.update();

    // Каналы по умолчанию (1500) не должны приниматься за команды пульта.
    TEST_ASSERT_TRUE(receiver.isFrameTimeout());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
    TEST_ASSERT_FALSE(receiver.isFailsafeReported());
}

void test_valid_frame_updates_channels_and_counters()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1900).set(Channels::THROTTLE, 1200).set(Channels::VRB, 1100);
    fake::advanceMs(5);
    uart.push(ibusFrame(rc));
    receiver.update();

    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::VRB));
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT32(micros(), receiver.getLastFrameTime());
}

void test_frame_split_across_reads_is_assembled()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::ELEVATOR, 1300).set(Channels::THROTTLE, 1100);
    const std::string frame = ibusFrame(rc);

    uart.push(frame.substr(0, 7));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());

    uart.push(frame.substr(7));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(Channels::ELEVATOR));
}

void test_bad_crc_frame_is_counted_and_ignored()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels good;
    good.set(Channels::AILERON, 1600).set(Channels::THROTTLE, 1100);
    uart.push(ibusFrame(good));
    RcChannels noisy;
    noisy.set(Channels::AILERON, 1999).set(Channels::THROTTLE, 1100);
    uart.push(ibusFrame(noisy, 0, true));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(Channels::AILERON));
}

// В старших 4 битах FS-iA6B шлёт служебные данные: без маски failsafe
// по газу (0x2384 -> 900 мкс) читался как 9092 и не срабатывал.
void test_only_low_12_bits_are_channel_value()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 900);
    uart.push(ibusFrame(rc, 0x2));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT16(900, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());
}

void test_failsafe_clears_on_next_normal_frame()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels lost;
    lost.set(Channels::THROTTLE, 940);
    uart.push(ibusFrame(lost));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isSignalLost());

    RcChannels back;
    back.set(Channels::THROTTLE, 1000);
    uart.push(ibusFrame(back));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

void test_frame_timeout_after_500ms_without_frames()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    uart.push(ibusFrame(RcChannels()));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    fake::advanceUs(Config::RX_TIMEOUT_US);
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());   // ровно 500 мс — ещё нет
    fake::advanceUs(1);
    TEST_ASSERT_TRUE(receiver.isFrameTimeout());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
}

void test_timeout_survives_micros_overflow()
{
    fake::setTimeUs(0xFFFFFFFFULL - 100000);   // за 0.1 с до переполнения micros()
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();
    uart.push(ibusFrame(RcChannels()));
    receiver.update();

    fake::advanceMs(300);   // micros() перешёл через 0
    TEST_ASSERT_FALSE(receiver.isSignalLost());
    fake::advanceMs(300);
    TEST_ASSERT_TRUE(receiver.isSignalLost());
}

void test_garbage_before_header_is_skipped()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::RUDDER, 1700).set(Channels::THROTTLE, 1100);
    uart.push(std::string("\x00\x13\x40\x20\x11", 5) + ibusFrame(rc));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1700, receiver.getState().get(Channels::RUDDER));
}

// Одиночный 0x20 прямо перед настоящим кадром: второй 0x20 не 0x40,
// но сам начинает кадр — кадр не должен теряться.
void test_resync_when_stray_header_byte_precedes_frame()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1234).set(Channels::THROTTLE, 1100);
    uart.push(std::string("\x20", 1) + ibusFrame(rc));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1234, receiver.getState().get(Channels::AILERON));
}

void test_consecutive_frames_are_all_parsed()
{
    FakeUart uart;
    RcReceiver receiver(uart);
    receiver.begin();

    for (uint16_t i = 0; i < 5; ++i)
    {
        RcChannels rc;
        rc.set(Channels::AILERON, static_cast<uint16_t>(1000 + i * 100)).set(Channels::THROTTLE, 1100);
        uart.push(ibusFrame(rc));
    }
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(5, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1400, receiver.getState().get(Channels::AILERON));
}

// ------------------------------------------------------------
// 16 каналов по 11 бит (SBUS, CRSF)
// ------------------------------------------------------------

void test_packed11_maps_endpoints_and_center()
{
    TEST_ASSERT_EQUAL_UINT16(988, Packed11::toMicros(172));
    TEST_ASSERT_EQUAL_UINT16(1500, Packed11::toMicros(992));
    TEST_ASSERT_EQUAL_UINT16(2012, Packed11::toMicros(1811));
}

void test_packed11_unpacks_every_channel_in_order()
{
    // Каналам — разные значения через все границы байтов.
    uint16_t raw[16];
    for (uint8_t ch = 0; ch < 16; ++ch) raw[ch] = static_cast<uint16_t>(172 + ch * 101);
    uint8_t data[22] = {};
    uint32_t bits = 0;
    uint8_t count = 0, next = 0;
    for (uint16_t value : raw)
    {
        bits |= static_cast<uint32_t>(value) << count;
        count += 11;
        while (count >= 8)
        {
            data[next++] = static_cast<uint8_t>(bits & 0xFF);
            bits >>= 8;
            count -= 8;
        }
    }
    TEST_ASSERT_EQUAL_UINT8(22, next);

    uint16_t us[16];
    Packed11::unpack(data, us);
    for (uint8_t ch = 0; ch < 16; ++ch) TEST_ASSERT_EQUAL_UINT16(Packed11::toMicros(raw[ch]), us[ch]);
}

// ------------------------------------------------------------
// RcReceiver: SBUS
// ------------------------------------------------------------

void test_sbus_opens_uart_8e2_inverted_at_100000()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(100000, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::SBUS_8E2_INVERTED);
    TEST_ASSERT_TRUE(receiver.isPortReady());
    TEST_ASSERT_EQUAL_STRING("SBUS", receiver.getProtocolName());
}

// Порт без инверсии: кадров не будет — приёмник это знает, связь «потеряна».
void test_sbus_on_port_without_inversion_is_not_ready()
{
    FakeUart uart;
    uart.supportsSbus = false;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();
    TEST_ASSERT_FALSE(receiver.isPortReady());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
}

void test_sbus_frame_updates_channels()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1900).set(Channels::THROTTLE, 1200).set(Channels::VRB, 1100).set(Channels::SWC, 2000);
    uart.push(sbusFrame(rc));
    receiver.update();

    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::VRB));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(Channels::SWC));
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getBadFrameCount());
}

void test_sbus_failsafe_flag_means_link_lost_but_lost_frame_does_not()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 1100);
    uart.push(sbusFrame(rc, SbusParser::FLAG_FRAME_LOST));   // один кадр по радио потерян — не беда
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    uart.push(sbusFrame(rc, SbusParser::FLAG_FAILSAFE | SbusParser::FLAG_FRAME_LOST));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());

    uart.push(sbusFrame(rc));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

// Failsafe приёмника «газ ниже нормы» работает и для SBUS.
void test_sbus_low_throttle_failsafe_counts_too()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 900);
    uart.push(sbusFrame(rc));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT16(900, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
}

void test_sbus2_end_bytes_are_accepted_and_bad_end_is_not()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::ELEVATOR, 1300).set(Channels::THROTTLE, 1100);
    uart.push(sbusFrame(rc, 0, 0x14));
    uart.push(sbusFrame(rc, 0, 0x34));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(2, receiver.getGoodFrameCount());

    uart.push(sbusFrame(rc, 0, 0x55));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(2, receiver.getGoodFrameCount());
    TEST_ASSERT_TRUE(receiver.getBadFrameCount() >= 1);
}

// Подключились посреди потока: ложное начало (0x0F в данных) не мешает
// поймать следующие кадры.
void test_sbus_resyncs_after_joining_mid_stream()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::RUDDER, 1700).set(Channels::THROTTLE, 1100);
    const std::string frame = sbusFrame(rc);
    uart.push(std::string("\x0F\x11\x22\x33\x44\x55\x66\x77", 8) + frame + frame);
    receiver.update();

    TEST_ASSERT_TRUE(receiver.getGoodFrameCount() >= 1);
    TEST_ASSERT_EQUAL_UINT16(1700, receiver.getState().get(Channels::RUDDER));
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

void test_sbus_frame_split_across_reads_is_assembled()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1250).set(Channels::THROTTLE, 1100);
    const std::string frame = sbusFrame(rc);
    uart.push(frame.substr(0, 10));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
    uart.push(frame.substr(10));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1250, receiver.getState().get(Channels::AILERON));
}

// ------------------------------------------------------------
// RcReceiver: CRSF
// ------------------------------------------------------------

void test_crsf_opens_uart_8n1_at_420000()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(420000, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::STANDARD_8N1);
    TEST_ASSERT_EQUAL_STRING("CRSF", receiver.getProtocolName());
    TEST_ASSERT_EQUAL_INT16(-1, receiver.getLinkQuality());   // статистики ещё не было
    TEST_ASSERT_EQUAL_INT16(0, receiver.getRssiDbm());
}

// CRC8 DVB-S2 (полином 0xD5): проверочное значение для "123456789".
void test_crsf_crc8_matches_reference()
{
    const uint8_t text[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    TEST_ASSERT_EQUAL_HEX8(0xBC, CrsfParser::crc8(text, sizeof(text)));
}

void test_crsf_channels_frame_updates_channels()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1100).set(Channels::THROTTLE, 1300).set(Channels::ARM, 2000);
    uart.push(crsfChannels(rc));
    receiver.update();

    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(Channels::ARM));
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
}

void test_crsf_bad_crc_is_counted_and_ignored()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();

    RcChannels good;
    good.set(Channels::AILERON, 1600).set(Channels::THROTTLE, 1100);
    RcChannels noisy;
    noisy.set(Channels::AILERON, 1900).set(Channels::THROTTLE, 1100);
    uart.push(crsfChannels(good) + crsfChannels(noisy, true));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(Channels::AILERON));
}

// ExpressLRS в режиме «последние значения»: каналы идут, но LQ = 0.
void test_crsf_zero_link_quality_means_link_lost()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 1100);
    uart.push(crsfLinkStats(96) + crsfChannels(rc));
    receiver.update();
    TEST_ASSERT_EQUAL_INT16(96, receiver.getLinkQuality());
    TEST_ASSERT_EQUAL_INT16(-60, receiver.getRssiDbm());   // антенна 1 (активная — 0)
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    uart.push(crsfLinkStats(0) + crsfChannels(rc));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());

    uart.push(crsfLinkStats(80));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

// ExpressLRS по умолчанию: при потере связи каналы просто перестают идти.
void test_crsf_silence_is_frame_timeout()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();
    uart.push(crsfChannels(RcChannels()));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    fake::advanceUs(Config::RX_TIMEOUT_US + 1);
    uart.push(crsfLinkStats(0));   // статистика без каналов связь не «держит»
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFrameTimeout());
    TEST_ASSERT_TRUE(receiver.isSignalLost());
}

void test_crsf_other_frames_and_garbage_are_skipped()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::CRSF);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::ELEVATOR, 1750).set(Channels::THROTTLE, 1100);
    const std::string deviceInfo = crsfFrame(0x29, std::string("OpenPlane\0", 10));
    uart.push(std::string("\x00\x13\xEE\x01", 4) + deviceInfo + std::string("\xC8\x00", 2) + crsfChannels(rc));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1750, receiver.getState().get(Channels::ELEVATOR));
}

// ------------------------------------------------------------
// RcReceiver: GHST (ImmersionRC Ghost)
// ------------------------------------------------------------

namespace
{
// Кадр GHST полётнику: 0x82, длина, тип, данные, CRC8 (как у CRSF).
std::string ghstFrame(uint8_t type, const std::string& payload, bool corruptCrc = false)
{
    std::string body(1, static_cast<char>(type));
    body += payload;
    uint8_t crc = CrsfParser::crc8(reinterpret_cast<const uint8_t*>(body.data()), static_cast<uint8_t>(body.size()));
    if (corruptCrc) crc ^= 0x5A;
    std::string frame;
    frame.push_back(static_cast<char>(GhstParser::ADDRESS_FLIGHT_CONTROLLER));
    frame.push_back(static_cast<char>(body.size() + 1));
    frame += body;
    frame.push_back(static_cast<char>(crc));
    return frame;
}

// 4 основных канала по 12 бит (мкс → (мкс − 988) × 4), младшие биты первыми.
std::string ghstWide(const RcChannels& rc)
{
    uint16_t raw[4];
    for (uint8_t i = 0; i < 4; ++i) raw[i] = static_cast<uint16_t>((rc.value[i] - 988) * 4);
    const uint8_t bytes[6] = {
        static_cast<uint8_t>(raw[0] & 0xFF), static_cast<uint8_t>((raw[0] >> 8) | ((raw[1] & 0x0F) << 4)),
        static_cast<uint8_t>(raw[1] >> 4),
        static_cast<uint8_t>(raw[2] & 0xFF), static_cast<uint8_t>((raw[2] >> 8) | ((raw[3] & 0x0F) << 4)),
        static_cast<uint8_t>(raw[3] >> 4),
    };
    return std::string(reinterpret_cast<const char*>(bytes), 6);
}

// Каналы 1–4 + четыре по 8 бит, начиная с канала first (4 — CH5…CH8, 8 — CH9…CH12).
std::string ghstChannels(const RcChannels& rc, uint8_t first = 4, bool corruptCrc = false, bool newTypes = false)
{
    std::string payload = ghstWide(rc);
    for (uint8_t i = 0; i < 4; ++i)
    {
        const uint8_t channel = static_cast<uint8_t>(first + i);
        const uint16_t us = channel < Config::RC_CHANNELS ? rc.value[channel] : 1500;
        payload.push_back(static_cast<char>((us - 988) / 4));
    }
    const uint8_t base = newTypes ? GhstParser::TYPE_CHANNELS12_5TO8 : GhstParser::TYPE_CHANNELS_5TO8;
    return ghstFrame(static_cast<uint8_t>(base + (first - 4) / 4), payload, corruptCrc);
}

// Каналы 1–4 + статистика: LQ, RSSI (−dBm), протокол, мощность.
std::string ghstRssi(const RcChannels& rc, uint8_t linkQuality, uint8_t minusDbm = 70, uint8_t rfMode = 2, bool newTypes = false)
{
    std::string payload = ghstWide(rc);
    payload.push_back(static_cast<char>(linkQuality));
    payload.push_back(static_cast<char>(minusDbm));
    payload.push_back(static_cast<char>(rfMode));
    payload.push_back(static_cast<char>(20));
    return ghstFrame(newTypes ? GhstParser::TYPE_CHANNELS12_RSSI : GhstParser::TYPE_CHANNELS_RSSI, payload);
}
}  // namespace

void test_ghst_opens_uart_8n1_at_420000()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(420000, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::STANDARD_8N1);
    TEST_ASSERT_EQUAL_STRING("GHST", receiver.getProtocolName());
    TEST_ASSERT_EQUAL_INT16(-1, receiver.getLinkQuality());
}

void test_ghst_scales_match_bf_table()
{
    TEST_ASSERT_EQUAL_UINT16(988, GhstParser::fromWide(0));
    TEST_ASSERT_EQUAL_UINT16(1500, GhstParser::fromWide(2048));
    TEST_ASSERT_EQUAL_UINT16(2011, GhstParser::fromWide(4095));
    TEST_ASSERT_EQUAL_UINT16(988, GhstParser::fromNarrow(0));
    TEST_ASSERT_EQUAL_UINT16(1500, GhstParser::fromNarrow(128));
    TEST_ASSERT_EQUAL_UINT16(2008, GhstParser::fromNarrow(255));
}

// Пока не было каналов 5–8, кадры не принимаются: ARM лежал бы в 1500.
void test_ghst_waits_for_aux_frame_then_updates_all_channels()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1100).set(Channels::ELEVATOR, 1900).set(Channels::THROTTLE, 1300)
      .set(Channels::RUDDER, 1600).set(Channels::ARM, 2000).set(9, 1200);
    uart.push(ghstRssi(rc, 100));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
    TEST_ASSERT_TRUE(receiver.isSignalLost());

    uart.push(ghstChannels(rc, 4) + ghstChannels(rc, 8));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(2, receiver.getGoodFrameCount());
    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::ELEVATOR));
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(Channels::RUDDER));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(Channels::ARM));
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(9));

    // кадр статистики двигает стики, AUX остаются
    rc.set(Channels::AILERON, 1400);
    uart.push(ghstRssi(rc, 90));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT16(1400, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(Channels::ARM));
}

void test_ghst_zero_link_quality_means_link_lost()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 1100);
    uart.push(ghstChannels(rc) + ghstRssi(rc, 96, 65));
    receiver.update();
    TEST_ASSERT_EQUAL_INT16(96, receiver.getLinkQuality());
    TEST_ASSERT_EQUAL_INT16(-65, receiver.getRssiDbm());
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    uart.push(ghstRssi(rc, 0));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());

    uart.push(ghstRssi(rc, 80));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

void test_ghst_bad_crc_other_frames_and_garbage_are_skipped()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();

    RcChannels good;
    good.set(Channels::ELEVATOR, 1752).set(Channels::THROTTLE, 1100);
    RcChannels noisy;
    noisy.set(Channels::ELEVATOR, 1900).set(Channels::THROTTLE, 1100);
    const std::string msp = ghstFrame(0x21, std::string("\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09", 10));
    uart.push(std::string("\x00\x13\x82\x00", 4) + msp + ghstChannels(noisy, 4, true) + ghstChannels(good));
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1752, receiver.getState().get(Channels::ELEVATOR));
}

void test_ghst_frame_split_across_reads_is_assembled()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1252).set(Channels::THROTTLE, 1100);
    const std::string frame = ghstChannels(rc);
    uart.push(frame.substr(0, 5));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
    uart.push(frame.substr(5));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1252, receiver.getState().get(Channels::AILERON));
}

// 115b: кадры 0x30…0x33 новых прошивок Ghost — та же раскладка, что у 0x10…0x13.
void test_ghst_new_frame_types_0x30_decode_like_old()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1200).set(Channels::THROTTLE, 1100).set(Channels::ARM, 1900).set(9, 1700);
    uart.push(ghstChannels(rc, 4, false, true) + ghstChannels(rc, 8, false, true) + ghstRssi(rc, 77, 60, 5, true));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(3, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::ARM));
    TEST_ASSERT_EQUAL_UINT16(1700, receiver.getState().get(9));
    TEST_ASSERT_EQUAL_INT16(77, receiver.getLinkQuality());
    TEST_ASSERT_EQUAL_INT16(-60, receiver.getRssiDbm());
}

// 115b: окно телеметрии — 1–2 мс после кадра, раз на кадр, только в режимах
// радио с обратным каналом (Normal 5, Race 6, Long Range 8, Race250 10).
void test_ghst_reply_window_opens_after_frame_only_in_telemetry_modes()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();
    RcChannels rc;
    rc.set(Channels::THROTTLE, 1100);

    uart.push(ghstChannels(rc) + ghstRssi(rc, 100, 60, 2));   // Race 500 — без телеметрии
    receiver.update();
    fake::advanceUs(1200);
    TEST_ASSERT_FALSE(receiver.ghstReplyDue(micros()));

    uart.push(ghstRssi(rc, 100, 60, 5));   // Normal
    receiver.update();
    fake::advanceUs(500);
    TEST_ASSERT_FALSE(receiver.ghstReplyDue(micros()));   // рано: Ghost ещё не слушает
    fake::advanceUs(600);
    TEST_ASSERT_TRUE(receiver.ghstReplyDue(micros()));
    TEST_ASSERT_FALSE(receiver.ghstReplyDue(micros()));   // одно окно — один ответ

    uart.push(ghstChannels(rc));
    receiver.update();
    fake::advanceUs(2500);
    TEST_ASSERT_FALSE(receiver.ghstReplyDue(micros()));   // окно закрылось
}

// 115b: MSP с пульта (0x21 / 0x22) — в очередь takeMsp, каналы не трогает.
void test_ghst_msp_frames_are_queued()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::GHST);
    receiver.begin();
    const std::string req = ghstFrame(0x21, std::string("\x30\x00\x65\x00\x00\x00\x00\x00\x00\x00", 10));
    const std::string wr = ghstFrame(0x22, std::string("\x31\x01\xCA\x2A\x00\x00\x00\x00\x00\x00", 10));
    uart.push(req + wr);
    receiver.update();
    uint8_t out[GhstParser::MAX_FRAME];
    TEST_ASSERT_EQUAL_UINT8(14, receiver.takeMsp(out));
    TEST_ASSERT_EQUAL_HEX8(0x21, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x65, out[5]);
    TEST_ASSERT_EQUAL_UINT8(14, receiver.takeMsp(out));
    TEST_ASSERT_EQUAL_HEX8(0x22, out[2]);
    TEST_ASSERT_EQUAL_UINT8(0, receiver.takeMsp(out));
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
}

// ------------------------------------------------------------
// RcReceiver: FPort (FrSky F.Port)
// ------------------------------------------------------------

namespace
{
// Кадр FPort: 0x7E, длина, тип, данные, CRC (с заменой 0x7E/0x7D), 0x7E.
std::string fportFrame(uint8_t type, const std::string& payload, bool corruptCrc = false)
{
    std::string body(1, static_cast<char>(payload.size() + 1));
    body.push_back(static_cast<char>(type));
    body += payload;
    uint8_t crc = FportParser::crc(reinterpret_cast<const uint8_t*>(body.data()), static_cast<uint8_t>(body.size()));
    if (corruptCrc) crc ^= 0x5A;
    body.push_back(static_cast<char>(crc));

    std::string frame(1, static_cast<char>(FportParser::DELIMITER));
    for (char c : body)
    {
        const uint8_t b = static_cast<uint8_t>(c);
        if (b == FportParser::DELIMITER || b == FportParser::ESCAPE)
        {
            frame.push_back(static_cast<char>(FportParser::ESCAPE));
            frame.push_back(static_cast<char>(b ^ FportParser::ESCAPE_XOR));
        }
        else frame.push_back(c);
    }
    frame.push_back(static_cast<char>(FportParser::DELIMITER));
    return frame;
}

std::string fportChannels(const RcChannels& rc, uint8_t flags = 0, uint8_t rssi = 90, bool corruptCrc = false)
{
    std::string payload = packed11(rc);
    payload.push_back(static_cast<char>(flags));
    payload.push_back(static_cast<char>(rssi));
    return fportFrame(FportParser::TYPE_CONTROL, payload, corruptCrc);
}
}  // namespace

void test_fport_opens_inverted_uart_8n1_at_115200()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(115200, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::INVERTED_8N1);
    TEST_ASSERT_TRUE(receiver.isPortReady());
    TEST_ASSERT_EQUAL_STRING("FPort", receiver.getProtocolName());
    TEST_ASSERT_EQUAL_INT16(-1, receiver.getLinkQuality());

    FakeUart plain;
    plain.supportsSbus = false;   // UART без инверсии
    RcReceiver noInvert(plain, Config::RxProtocol::FPORT);
    noInvert.begin();
    TEST_ASSERT_FALSE(noInvert.isPortReady());
}

void test_fport_crc_matches_frsky_example()
{
    // сумма с переносом: 0xFF + 0x02 = 0x101 → 0x02; CRC = 0xFF − 0x02
    const uint8_t data[2] = { 0xFF, 0x02 };
    TEST_ASSERT_EQUAL_HEX8(0xFD, FportParser::crc(data, 2));
    const uint8_t none[1] = { 0x00 };
    TEST_ASSERT_EQUAL_HEX8(0xFF, FportParser::crc(none, 1));
}

void test_fport_decodes_channels_rssi_and_stuffed_bytes()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1100).set(Channels::ELEVATOR, 1900).set(Channels::THROTTLE, 1300)
      .set(Channels::RUDDER, 1600).set(Channels::ARM, 2000).set(9, 1200);
    // RSSI 0x7D (125 → 100 %) и флаги дают в кадре байты для замены
    const std::string frame = fportChannels(rc, 0, 0x7D);
    TEST_ASSERT_TRUE(frame.find('\x7D') != std::string::npos);
    uart.push(frame);
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::ELEVATOR));
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(Channels::RUDDER));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(Channels::ARM));
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(9));
    TEST_ASSERT_EQUAL_INT16(100, receiver.getLinkQuality());
}

void test_fport_failsafe_flag_means_link_lost()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::THROTTLE, 1100);
    uart.push(fportChannels(rc));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());

    uart.push(fportChannels(rc, FportParser::FLAG_FAILSAFE, 0));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
    TEST_ASSERT_FALSE(receiver.isFrameTimeout());

    // «кадр потерян» — не failsafe
    uart.push(fportChannels(rc, FportParser::FLAG_FRAME_LOST, 60));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
}

void test_fport_bad_crc_telemetry_request_and_shared_delimiters()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();

    RcChannels good;
    good.set(Channels::ELEVATOR, 1752).set(Channels::THROTTLE, 1100);
    RcChannels noisy;
    noisy.set(Channels::ELEVATOR, 1900).set(Channels::THROTTLE, 1100);
    // запрос телеметрии (тип 0x01, длина 8) — пропускается
    const std::string poll = fportFrame(0x01, std::string("\x10\x00\x00\x00\x00\x00\x00", 7));
    std::string second = fportChannels(good);
    second.erase(0, 1);   // кадры делят разделитель: …0x7E 0x19 …
    uart.push(std::string("\x55\x7E\x7E", 3) + poll + fportChannels(noisy, 0, 90, true) + fportChannels(good) + second);
    receiver.update();

    TEST_ASSERT_EQUAL_UINT32(2, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1752, receiver.getState().get(Channels::ELEVATOR));
}

// 115b · MSP по FPort: кадр 0x01 с первичным 0x30/0x31 — кусок MSP (6 байт)
// в очередь и окно ответа; 0x7E внутри куска — парой; лишние куски не ломают очередь.
void test_fport_msp_chunks_are_queued_and_open_reply_window()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();

    uart.push(fportFrame(0x01, std::string("\x30\x31\x00\x01\x7E\x00\x00", 7)) +
              fportFrame(0x01, std::string("\x31\x22\x00\x00\x00\x00\x00", 7)) +
              fportFrame(0x01, std::string("\x10\x00\x00\x00\x00\x00\x00", 7)));
    receiver.update();

    uint8_t out[8] = {};
    TEST_ASSERT_EQUAL_UINT8(FportParser::MSP_CHUNK, receiver.takeMsp(out));
    TEST_ASSERT_EQUAL_HEX8(0x31, out[0]);   // начало, версия 1, номер 1
    TEST_ASSERT_EQUAL_HEX8(0x01, out[2]);   // команда MSP_API_VERSION
    TEST_ASSERT_EQUAL_HEX8(0x7E, out[3]);   // из пары 0x7D 0x5E
    TEST_ASSERT_EQUAL_UINT8(FportParser::MSP_CHUNK, receiver.takeMsp(out));
    TEST_ASSERT_EQUAL_HEX8(0x22, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0, receiver.takeMsp(out));   // 0x10 — не MSP

    FportParser parser;
    const std::string chunk = fportFrame(0x01, std::string("\x30\x30\x00\x01\x00\x00\x00", 7));
    for (int i = 0; i < 6; ++i)
        for (char c : chunk) parser.feed(static_cast<uint8_t>(c));
    TEST_ASSERT_TRUE(parser.takeTelemetryRequest());   // на MSP приёмник тоже ждёт ответ
    uint8_t n = 0;
    while (parser.takeMsp(out)) ++n;
    TEST_ASSERT_EQUAL_UINT8(FportParser::MSP_QUEUE - 1, n);   // очередь полна — лишнее отброшено
}

// ---------- 115b · SRXL2 ----------

namespace
{
    // Пакет SRXL2: 0xA6 тип длина данные… CRC16 (старшим первым).
    std::vector<uint8_t> srxl2Packet(uint8_t type, const std::vector<uint8_t>& body, bool corrupt = false)
    {
        std::vector<uint8_t> p = { Srxl2Parser::SYNC, type, static_cast<uint8_t>(body.size() + 5) };
        p.insert(p.end(), body.begin(), body.end());
        const uint16_t crc = Srxl2Parser::crc16(p.data(), static_cast<uint8_t>(p.size()));
        p.push_back(static_cast<uint8_t>(crc >> 8));
        p.push_back(static_cast<uint8_t>((crc & 0xFF) ^ (corrupt ? 1 : 0)));
        return p;
    }

    std::vector<uint8_t> srxl2Handshake(uint8_t from, uint8_t to, uint8_t baud)
    {
        return srxl2Packet(Srxl2Parser::TYPE_HANDSHAKE, { from, to, 10, baud, 0, 1, 2, 3, 4 });
    }

    // Каналы: команда, кому ответить, RSSI, потери, маска, значения (младшим первым).
    std::vector<uint8_t> srxl2Channels(uint8_t cmd, uint8_t replyTo, int8_t rssi, const std::vector<uint16_t>& values)
    {
        uint32_t mask = 0;
        std::vector<uint8_t> body = { cmd, replyTo, static_cast<uint8_t>(rssi), 0, 0 };
        for (size_t i = 0; i < values.size(); ++i) mask |= 1UL << i;
        for (int i = 0; i < 4; ++i) body.push_back(static_cast<uint8_t>(mask >> (8 * i)));
        for (uint16_t v : values)
        {
            body.push_back(static_cast<uint8_t>(v));
            body.push_back(static_cast<uint8_t>(v >> 8));
        }
        return srxl2Packet(Srxl2Parser::TYPE_CONTROL, body);
    }

    void pushBytes(FakeUart& uart, const std::vector<uint8_t>& bytes)
    {
        for (uint8_t b : bytes) uart.rx.push_back(b);
    }

    bool crcOk(const std::vector<uint8_t>& p, size_t at, uint8_t length)
    {
        const uint16_t crc = Srxl2Parser::crc16(p.data() + at, static_cast<uint8_t>(length - 2));
        return p[at + length - 2] == (crc >> 8) && p[at + length - 1] == (crc & 0xFF);
    }
}

// Каналы: 16 бит, середина 32768 — 1500 мкс; только отмеченные маской;
// провод один (полудуплекс сам), 115200; RSSI: + — %, − — дБм; битая CRC — счётчик.
void test_srxl2_channels_rssi_and_bad_crc()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SRXL2);
    receiver.setSpektrumAetr(false);
    receiver.begin();
    TEST_ASSERT_TRUE(uart.halfDuplex);
    TEST_ASSERT_EQUAL_UINT32(115200, uart.baud);
    TEST_ASSERT_EQUAL_STRING("SRXL2", rxProtocolName(Config::RxProtocol::SRXL2));

    pushBytes(uart, srxl2Channels(0, 0, 80, { 0, 32768, 65535, 49152 }));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1000, receiver.getState().get(0));
    TEST_ASSERT_EQUAL_UINT16(1500, receiver.getState().get(1));
    TEST_ASSERT_EQUAL_UINT16(1999, receiver.getState().get(2));
    TEST_ASSERT_EQUAL_UINT16(1750, receiver.getState().get(3));
    TEST_ASSERT_EQUAL_INT16(80, receiver.getLinkQuality());

    std::vector<uint8_t> bad = srxl2Packet(Srxl2Parser::TYPE_CONTROL, { 0, 0, 0xBA, 0, 0, 1, 0, 0, 0, 0, 0x80 }, true);
    pushBytes(uart, bad);
    pushBytes(uart, srxl2Channels(0, 0, -70, { 0, 16384 }));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1250, receiver.getState().get(1));
    TEST_ASSERT_EQUAL_UINT16(1999, receiver.getState().get(2));   // нет в маске — прежнее
    TEST_ASSERT_EQUAL_INT16(50, receiver.getLinkQuality());          // −70 дБм

    // обрыв посреди пакета: после паузы — с нуля
    std::vector<uint8_t> half = srxl2Channels(0, 0, 90, { 0, 40000 });
    pushBytes(uart, std::vector<uint8_t>(half.begin(), half.begin() + 6));
    receiver.update();
    fake::advanceUs(5000);
    pushBytes(uart, half);
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(3, receiver.getGoodFrameCount());

    // каналы failsafe (команда 1) — приёмник сам сообщил потерю
    pushBytes(uart, srxl2Channels(1, 0, 0, { 1500, 32768 }));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFailsafeReported());
}

// Рукопожатие: нам — ответ своим (0x31 → тому, кто спросил); «всем» с 400000 —
// порт на 400000 (если srxl2_baud_fast); запрос телеметрии у нас — один раз;
// привязка уходит вместо телеметрии; тишина 50 мс — представляемся сами.
void test_srxl2_handshake_telemetry_bind_and_quiet_start()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SRXL2);
    receiver.configureSrxl2(1, true, 0x11223344);
    receiver.begin();

    pushBytes(uart, srxl2Handshake(0x21, 0x31, 1));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(Srxl2Parser::HANDSHAKE_LENGTH, uart.tx.size());
    TEST_ASSERT_EQUAL_HEX8(0xA6, uart.tx[0]);
    TEST_ASSERT_EQUAL_HEX8(0x21, uart.tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x31, uart.tx[3]);
    TEST_ASSERT_EQUAL_HEX8(0x21, uart.tx[4]);
    TEST_ASSERT_EQUAL_UINT8(1, uart.tx[6]);       // умеем 400000
    TEST_ASSERT_EQUAL_HEX8(0x44, uart.tx[8]);     // UID младшим первым
    TEST_ASSERT_TRUE(crcOk(uart.tx, 0, Srxl2Parser::HANDSHAKE_LENGTH));
    uart.tx.clear();

    pushBytes(uart, srxl2Handshake(0x30, 0x40, 0));   // чужое — молчим
    pushBytes(uart, srxl2Handshake(0x21, 0xFF, 1));
    receiver.update();
    TEST_ASSERT_TRUE(uart.tx.empty());
    TEST_ASSERT_EQUAL_UINT32(400000, uart.baud);
    TEST_ASSERT_TRUE(receiver.srxl2State().introduced());

    pushBytes(uart, srxl2Channels(0, 0x31, 90, { 32768 }));
    receiver.update();
    TEST_ASSERT_TRUE(receiver.srxl2TelemetryDue());
    TEST_ASSERT_FALSE(receiver.srxl2TelemetryDue());
    uint8_t sensor[16] = { 0x7E };
    receiver.sendSrxl2Telemetry(sensor);
    TEST_ASSERT_EQUAL_UINT32(Srxl2Parser::TELEMETRY_LENGTH, uart.tx.size());
    TEST_ASSERT_EQUAL_HEX8(0x80, uart.tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x21, uart.tx[3]);     // хозяину шины
    TEST_ASSERT_EQUAL_HEX8(0x7E, uart.tx[4]);
    TEST_ASSERT_TRUE(crcOk(uart.tx, 0, Srxl2Parser::TELEMETRY_LENGTH));
    uart.tx.clear();

    pushBytes(uart, srxl2Channels(0, 0x32, 90, { 32768 }));   // спросили не нас
    receiver.update();
    TEST_ASSERT_FALSE(receiver.srxl2TelemetryDue());

    receiver.requestSrxl2Bind();
    pushBytes(uart, srxl2Channels(0, 0x31, 90, { 32768 }));
    receiver.update();
    TEST_ASSERT_FALSE(receiver.srxl2TelemetryDue());
    TEST_ASSERT_EQUAL_UINT32(Srxl2Parser::BIND_LENGTH, uart.tx.size());
    TEST_ASSERT_EQUAL_HEX8(0x41, uart.tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0xEB, uart.tx[3]);
    TEST_ASSERT_EQUAL_HEX8(0x21, uart.tx[4]);
    TEST_ASSERT_TRUE(crcOk(uart.tx, 0, Srxl2Parser::BIND_LENGTH));

    // 400000 запрещено — остаёмся на 115200
    FakeUart slow;
    RcReceiver r2(slow, Config::RxProtocol::SRXL2);
    r2.configureSrxl2(1, false, 1);
    r2.begin();
    pushBytes(slow, srxl2Handshake(0x21, 0xFF, 1));
    r2.update();
    TEST_ASSERT_EQUAL_UINT32(115200, slow.baud);

    // приёмник включился раньше: 50 мс тишины — рукопожатие на адрес 0, повтор через 200 мс
    FakeUart quiet;
    RcReceiver r3(quiet, Config::RxProtocol::SRXL2);
    r3.begin();
    r3.update();
    TEST_ASSERT_TRUE(quiet.tx.empty());
    fake::advanceUs(60000);
    r3.update();
    TEST_ASSERT_EQUAL_UINT32(Srxl2Parser::HANDSHAKE_LENGTH, quiet.tx.size());
    TEST_ASSERT_EQUAL_HEX8(0x00, quiet.tx[4]);
    r3.update();
    TEST_ASSERT_EQUAL_UINT32(Srxl2Parser::HANDSHAKE_LENGTH, quiet.tx.size());
    fake::advanceUs(210000);
    r3.update();
    TEST_ASSERT_EQUAL_UINT32(2u * Srxl2Parser::HANDSHAKE_LENGTH, quiet.tx.size());
    pushBytes(quiet, srxl2Channels(0, 0, 90, { 32768 }));   // приёмник есть — больше не навязываемся
    r3.update();
    fake::advanceUs(500000);
    r3.update();
    TEST_ASSERT_EQUAL_UINT32(2u * Srxl2Parser::HANDSHAKE_LENGTH, quiet.tx.size());
}

// spektrum_sat_bind: импульсы — только спутнику и только 2..10; серия — N спадов по 120 мкс.
void test_spektrum_sat_bind_pulses()
{
    using P = Config::RxProtocol;
    TEST_ASSERT_EQUAL_UINT8(9, rc::satBindPulses(P::SPEK2048, 9));
    TEST_ASSERT_EQUAL_UINT8(3, rc::satBindPulses(P::SPEK1024, 3));
    TEST_ASSERT_EQUAL_UINT8(0, rc::satBindPulses(P::SRXL2, 9));    // у SRXL2 — команда
    TEST_ASSERT_EQUAL_UINT8(0, rc::satBindPulses(P::SPEK2048, 1));
    TEST_ASSERT_EQUAL_UINT8(0, rc::satBindPulses(P::SPEK2048, 11));
    TEST_ASSERT_EQUAL_UINT8(0, rc::satBindPulses(P::SBUS, 9));

    std::vector<bool> levels;
    uint32_t waited = 0;
    rc::sendBindPulses(9, [&](bool high) { levels.push_back(high); }, [&](uint32_t us) { waited += us; });
    int falls = 0;
    for (size_t i = 1; i < levels.size(); ++i)
        if (levels[i - 1] && !levels[i]) ++falls;
    TEST_ASSERT_EQUAL_INT(9, falls);
    TEST_ASSERT_TRUE(levels.front() && levels.back());
    TEST_ASSERT_EQUAL_UINT32(19u * rc::BIND_PULSE_US, waited);
}

// 117 · Линия приёмника: родная полярность протокола, serialrx_inverted —
// наоборот; чем инвертировать — UART сам, ножка инвертора F405 или никак.
void test_rx_line_format_follows_protocol_and_inverted_setting()
{
    using P = Config::RxProtocol;
    TEST_ASSERT_TRUE(rc::rxFormat(P::SBUS, false) == UartFormat::SBUS_8E2_INVERTED);
    TEST_ASSERT_TRUE(rc::rxFormat(P::SBUS, true) == UartFormat::SBUS_8E2);
    TEST_ASSERT_TRUE(rc::rxFormat(P::FPORT, false) == UartFormat::INVERTED_8N1);
    TEST_ASSERT_TRUE(rc::rxFormat(P::FPORT, true) == UartFormat::STANDARD_8N1);
    TEST_ASSERT_TRUE(rc::rxFormat(P::CRSF, false) == UartFormat::STANDARD_8N1);
    TEST_ASSERT_TRUE(rc::rxFormat(P::CRSF, true) == UartFormat::INVERTED_8N1);
    TEST_ASSERT_TRUE(rc::rxFormat(P::IBUS, false) == UartFormat::STANDARD_8N1);

    // H743: сам UART
    rc::RxLinePlan h7 = rc::planRxLine(true, true, true, false);
    TEST_ASSERT_TRUE(h7.internalInvert);
    TEST_ASSERT_FALSE(h7.inverterPinOn);
    TEST_ASSERT_FALSE(h7.invertIgnored);
    // F405 с ножкой инвертора: только на вход RX, полудуплекс — нечем
    rc::RxLinePlan f4 = rc::planRxLine(true, false, false, true);
    TEST_ASSERT_TRUE(f4.inverterPinOn);
    TEST_ASSERT_FALSE(f4.internalInvert);
    rc::RxLinePlan f4half = rc::planRxLine(true, true, false, true);
    TEST_ASSERT_FALSE(f4half.inverterPinOn);
    TEST_ASSERT_TRUE(f4half.invertIgnored);
    // F405 без ножки — как есть (площадка SBUS с постоянным инвертором), с подсказкой
    TEST_ASSERT_TRUE(rc::planRxLine(true, false, false, false).invertIgnored);
    // прямая линия — ничего не включается
    rc::RxLinePlan plain = rc::planRxLine(false, false, false, true);
    TEST_ASSERT_FALSE(plain.inverterPinOn || plain.internalInvert || plain.invertIgnored);
}

void test_receiver_applies_inverted_and_half_duplex_line()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SBUS);
    receiver.begin();
    TEST_ASSERT_TRUE(uart.format == UartFormat::SBUS_8E2_INVERTED);
    TEST_ASSERT_FALSE(uart.halfDuplex);

    // неинвертированный SBUS: тот же протокол — порт открывается заново
    const unsigned before = uart.beginCalls;
    receiver.setLine(true, false);
    receiver.setProtocol(Config::RxProtocol::SBUS);
    TEST_ASSERT_EQUAL_UINT(before + 1, uart.beginCalls);
    TEST_ASSERT_TRUE(uart.format == UartFormat::SBUS_8E2);
    TEST_ASSERT_EQUAL_UINT32(100000, uart.baud);
    receiver.setProtocol(Config::RxProtocol::SBUS);   // ничего не менялось — не трогаем
    TEST_ASSERT_EQUAL_UINT(before + 1, uart.beginCalls);

    // FPort одним проводом
    receiver.setLine(false, true);
    receiver.setProtocol(Config::RxProtocol::FPORT);
    TEST_ASSERT_TRUE(uart.halfDuplex);
    TEST_ASSERT_TRUE(uart.format == UartFormat::INVERTED_8N1);
    TEST_ASSERT_TRUE(receiver.isPortReady());
    TEST_ASSERT_TRUE(receiver.isLineHalfDuplex());

    // порт без полудуплекса — честно «не готов»
    FakeUart noHalf;
    noHalf.supportsHalfDuplex = false;
    RcReceiver r2(noHalf, Config::RxProtocol::CRSF);
    r2.setLine(false, true);
    r2.begin();
    TEST_ASSERT_FALSE(r2.isPortReady());
}

// 117 · Запрос телеметрии FPort (кадр 0x01): ответ — не раньше 0.5 мс и не позже 3 мс.
void test_fport_telemetry_request_opens_reply_window()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();
    const std::string poll = fportFrame(FportParser::TYPE_TELEMETRY_REQUEST, std::string("\x10\x00\x00\x00\x00\x00\x00", 7));
    uart.push(poll);
    receiver.update();
    TEST_ASSERT_FALSE(receiver.fportReplyDue(micros()));   // рано: приёмник ещё не слушает
    fake::advanceUs(600);
    TEST_ASSERT_TRUE(receiver.fportReplyDue(micros()));
    TEST_ASSERT_FALSE(receiver.fportReplyDue(micros()));   // один раз

    // опоздали — окно закрыто, не отвечаем
    uart.push(poll);
    receiver.update();
    fake::advanceUs(3500);
    TEST_ASSERT_FALSE(receiver.fportReplyDue(micros()));

    // кусок MSP (0x30, 115b) — тоже окно ответа; битый запрос и чужой первичный — нет
    uart.push(fportFrame(FportParser::TYPE_TELEMETRY_REQUEST, std::string("\x30\x00\x00\x00\x00\x00\x00", 7)));
    receiver.update();
    fake::advanceUs(1000);
    TEST_ASSERT_TRUE(receiver.fportReplyDue(micros()));
    uart.push(fportFrame(FportParser::TYPE_TELEMETRY_REQUEST, std::string("\x00\x00\x00\x00\x00\x00\x00", 7), true));
    uart.push(fportFrame(FportParser::TYPE_TELEMETRY_REQUEST, std::string("\x20\x00\x00\x00\x00\x00\x00", 7)));
    receiver.update();
    fake::advanceUs(1000);
    TEST_ASSERT_FALSE(receiver.fportReplyDue(micros()));

    // пустой опрос (0x00) — тоже ждёт ответ
    uart.push(fportFrame(FportParser::TYPE_TELEMETRY_REQUEST, std::string(7, '\0')));
    receiver.update();
    fake::advanceUs(1000);
    TEST_ASSERT_TRUE(receiver.fportReplyDue(micros()));
}

void test_fport_frame_split_across_reads_is_assembled()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::FPORT);
    receiver.begin();

    RcChannels rc;
    rc.set(Channels::AILERON, 1252).set(Channels::THROTTLE, 1100);
    const std::string frame = fportChannels(rc);
    uart.push(frame.substr(0, 9));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
    uart.push(frame.substr(9));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1252, receiver.getState().get(Channels::AILERON));
}

// ------------------------------------------------------------
// RcReceiver: Spektrum DSM2 / DSMX (спутник)
// ------------------------------------------------------------

namespace
{
// Кадр спутника: 2 байта заголовка и 7 слов (канал, значение), старший байт первым.
// channels — номера каналов Spektrum (0 — газ, 1 — крен, 2 — тангаж, 3 — рыскание, …).
std::string spekFrame(const std::vector<std::pair<uint8_t, uint16_t>>& channels, bool wide = true)
{
    std::string frame("\x00", 1);
    frame.push_back(static_cast<char>(wide ? 0xB2 : 0x01));
    for (uint8_t i = 0; i < 7; ++i)
    {
        uint16_t word = 0xFFFF;
        if (i < channels.size())
        {
            const uint16_t us = channels[i].second;
            const uint16_t raw = static_cast<uint16_t>(wide ? (us - 988) * 2 : us - 988);
            word = static_cast<uint16_t>((channels[i].first << (wide ? 11 : 10)) | raw);
        }
        frame.push_back(static_cast<char>(word >> 8));
        frame.push_back(static_cast<char>(word & 0xFF));
    }
    return frame;
}
}  // namespace

void test_spektrum_opens_uart_8n1_at_115200()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK2048);
    receiver.begin();
    TEST_ASSERT_EQUAL_UINT32(115200, uart.baud);
    TEST_ASSERT_TRUE(uart.format == UartFormat::STANDARD_8N1);
    TEST_ASSERT_EQUAL_STRING("SPEK2048", receiver.getProtocolName());

    SpektrumParser wide(true);
    TEST_ASSERT_EQUAL_UINT16(988, wide.toMicros(0));
    TEST_ASSERT_EQUAL_UINT16(1500, wide.toMicros(1024));
    TEST_ASSERT_EQUAL_UINT16(2011, wide.toMicros(2047));
    SpektrumParser narrow(false);
    TEST_ASSERT_EQUAL_UINT16(1500, narrow.toMicros(512));
    TEST_ASSERT_EQUAL_UINT16(2011, narrow.toMicros(1023));
}

// 2048: каналов больше семи — два кадра; принимаются только со второго.
void test_spektrum_2048_waits_for_second_frame_then_updates_all_channels()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK2048);
    receiver.setSpektrumAetr(false);
    receiver.begin();

    uart.push(spekFrame({ { 0, 1100 }, { 1, 1300 }, { 2, 1900 }, { 3, 1600 }, { 4, 2000 }, { 5, 1200 }, { 6, 1400 } }));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(0, receiver.getGoodFrameCount());
    TEST_ASSERT_TRUE(receiver.isSignalLost());

    fake::advanceMs(11);
    uart.push(spekFrame({ { 0, 1100 }, { 1, 1300 }, { 7, 1700 }, { 8, 1800 }, { 9, 1250 } }));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_FALSE(receiver.isSignalLost());
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(0));
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(1));
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(2));
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(3));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(4));
    TEST_ASSERT_EQUAL_UINT16(1200, receiver.getState().get(5));
    TEST_ASSERT_EQUAL_UINT16(1400, receiver.getState().get(6));
    TEST_ASSERT_EQUAL_UINT16(1700, receiver.getState().get(7));
    TEST_ASSERT_EQUAL_UINT16(1800, receiver.getState().get(8));
    TEST_ASSERT_EQUAL_UINT16(1250, receiver.getState().get(9));
}

void test_spektrum_1024_uses_ten_bit_values()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK1024);
    receiver.setSpektrumAetr(false);
    receiver.begin();

    const std::string frame = spekFrame({ { 0, 1100 }, { 1, 1500 }, { 2, 2000 }, { 5, 1700 } }, false);
    uart.push(frame);
    fake::advanceMs(22);
    receiver.update();
    uart.push(frame);
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(0));
    TEST_ASSERT_EQUAL_UINT16(1500, receiver.getState().get(1));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(2));
    TEST_ASSERT_EQUAL_UINT16(1700, receiver.getState().get(5));
}

// Обрывок кадра (пауза дольше 5 мс посреди кадра) отбрасывается, следующий кадр — целый.
void test_spektrum_gap_resynchronises_frames()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK2048);
    receiver.setSpektrumAetr(false);
    receiver.begin();

    const std::string frame = spekFrame({ { 0, 1100 }, { 1, 1250 } });
    uart.push(frame + frame);
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());

    uart.push(frame.substr(0, 5));
    receiver.update();
    fake::advanceMs(11);
    uart.push(spekFrame({ { 0, 1100 }, { 1, 1777 } }));
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(2, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getBadFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1777, receiver.getState().get(1));
}

// Самолёт: TAER спутника → AETR (газ — CH3, как у всех приёмников).
void test_spektrum_reorders_taer_to_aetr_for_plane()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK2048);
    receiver.begin();

    const std::string frame = spekFrame({ { 0, 1100 }, { 1, 1300 }, { 2, 1900 }, { 3, 1600 }, { 4, 2000 } });
    uart.push(frame + frame);
    receiver.update();
    TEST_ASSERT_EQUAL_UINT32(1, receiver.getGoodFrameCount());
    TEST_ASSERT_EQUAL_UINT16(1300, receiver.getState().get(Channels::AILERON));
    TEST_ASSERT_EQUAL_UINT16(1900, receiver.getState().get(Channels::ELEVATOR));
    TEST_ASSERT_EQUAL_UINT16(1100, receiver.getState().get(Channels::THROTTLE));
    TEST_ASSERT_EQUAL_UINT16(1600, receiver.getState().get(Channels::RUDDER));
    TEST_ASSERT_EQUAL_UINT16(2000, receiver.getState().get(4));
}

void test_spektrum_silence_is_link_lost()
{
    FakeUart uart;
    RcReceiver receiver(uart, Config::RxProtocol::SPEK2048);
    receiver.begin();

    const std::string frame = spekFrame({ { 0, 1100 } });
    uart.push(frame + frame);
    receiver.update();
    TEST_ASSERT_FALSE(receiver.isSignalLost());
    fake::advanceMs(600);
    receiver.update();
    TEST_ASSERT_TRUE(receiver.isFrameTimeout());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_channel_state_defaults_are_safe);
    RUN_TEST(test_channel_state_ignores_out_of_range_indices);
    RUN_TEST(test_clamp_limits_to_standard_pulse_range);
    RUN_TEST(test_centered_maps_linearly_and_reverses);
    RUN_TEST(test_receiver_opens_uart_at_ibus_speed);
    RUN_TEST(test_signal_is_lost_until_first_frame);
    RUN_TEST(test_valid_frame_updates_channels_and_counters);
    RUN_TEST(test_frame_split_across_reads_is_assembled);
    RUN_TEST(test_bad_crc_frame_is_counted_and_ignored);
    RUN_TEST(test_only_low_12_bits_are_channel_value);
    RUN_TEST(test_failsafe_clears_on_next_normal_frame);
    RUN_TEST(test_frame_timeout_after_500ms_without_frames);
    RUN_TEST(test_timeout_survives_micros_overflow);
    RUN_TEST(test_garbage_before_header_is_skipped);
    RUN_TEST(test_resync_when_stray_header_byte_precedes_frame);
    RUN_TEST(test_consecutive_frames_are_all_parsed);
    RUN_TEST(test_packed11_maps_endpoints_and_center);
    RUN_TEST(test_packed11_unpacks_every_channel_in_order);
    RUN_TEST(test_sbus_opens_uart_8e2_inverted_at_100000);
    RUN_TEST(test_sbus_on_port_without_inversion_is_not_ready);
    RUN_TEST(test_sbus_frame_updates_channels);
    RUN_TEST(test_sbus_failsafe_flag_means_link_lost_but_lost_frame_does_not);
    RUN_TEST(test_sbus_low_throttle_failsafe_counts_too);
    RUN_TEST(test_sbus2_end_bytes_are_accepted_and_bad_end_is_not);
    RUN_TEST(test_sbus_resyncs_after_joining_mid_stream);
    RUN_TEST(test_sbus_frame_split_across_reads_is_assembled);
    RUN_TEST(test_crsf_opens_uart_8n1_at_420000);
    RUN_TEST(test_crsf_crc8_matches_reference);
    RUN_TEST(test_crsf_channels_frame_updates_channels);
    RUN_TEST(test_crsf_bad_crc_is_counted_and_ignored);
    RUN_TEST(test_crsf_zero_link_quality_means_link_lost);
    RUN_TEST(test_crsf_silence_is_frame_timeout);
    RUN_TEST(test_crsf_other_frames_and_garbage_are_skipped);
    RUN_TEST(test_ghst_opens_uart_8n1_at_420000);
    RUN_TEST(test_ghst_scales_match_bf_table);
    RUN_TEST(test_ghst_waits_for_aux_frame_then_updates_all_channels);
    RUN_TEST(test_ghst_zero_link_quality_means_link_lost);
    RUN_TEST(test_ghst_new_frame_types_0x30_decode_like_old);
    RUN_TEST(test_ghst_reply_window_opens_after_frame_only_in_telemetry_modes);
    RUN_TEST(test_ghst_msp_frames_are_queued);
    RUN_TEST(test_ghst_bad_crc_other_frames_and_garbage_are_skipped);
    RUN_TEST(test_ghst_frame_split_across_reads_is_assembled);
    RUN_TEST(test_fport_opens_inverted_uart_8n1_at_115200);
    RUN_TEST(test_fport_crc_matches_frsky_example);
    RUN_TEST(test_fport_decodes_channels_rssi_and_stuffed_bytes);
    RUN_TEST(test_fport_failsafe_flag_means_link_lost);
    RUN_TEST(test_fport_bad_crc_telemetry_request_and_shared_delimiters);
    RUN_TEST(test_fport_msp_chunks_are_queued_and_open_reply_window);
    RUN_TEST(test_srxl2_channels_rssi_and_bad_crc);
    RUN_TEST(test_srxl2_handshake_telemetry_bind_and_quiet_start);
    RUN_TEST(test_spektrum_sat_bind_pulses);
    RUN_TEST(test_fport_frame_split_across_reads_is_assembled);
    RUN_TEST(test_rx_line_format_follows_protocol_and_inverted_setting);
    RUN_TEST(test_receiver_applies_inverted_and_half_duplex_line);
    RUN_TEST(test_fport_telemetry_request_opens_reply_window);
    RUN_TEST(test_spektrum_opens_uart_8n1_at_115200);
    RUN_TEST(test_spektrum_2048_waits_for_second_frame_then_updates_all_channels);
    RUN_TEST(test_spektrum_1024_uses_ten_bit_values);
    RUN_TEST(test_spektrum_gap_resynchronises_frames);
    RUN_TEST(test_spektrum_reorders_taer_to_aetr_for_plane);
    RUN_TEST(test_spektrum_silence_is_link_lost);
    return UNITY_END();
}
