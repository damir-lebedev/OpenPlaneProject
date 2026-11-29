// ============================================================
// Прошивка STM32H743 без SD-карты в слоте: самолёт должен загрузиться
// и летать как обычно, чёрный ящик — выключен и объясняет почему.
// Голая плата без датчиков — как на стенде.
//
// Запуск: pio test -e native-stm32 -f native_stm32/test_app_stm32_no_sd
// ============================================================

#include "../../../src/stm32/main.cpp"

#include <unity.h>

#include "helpers/TestSupport.h"

void setUp() {}
void tearDown() {}

namespace
{
    HardwareSerial& port(uint32_t rxPin)
    {
        HardwareSerial* p = fake::uartByRx(rxPin);
        TEST_ASSERT_NOT_NULL_MESSAGE(p, "UART с таким RX не создан");
        return *p;
    }

    void tick(const RcChannels& rc)
    {
        port(PE7).pushRx(ibusFrame(rc));
        fake::runTask(*fake::findTask("flight"), 1);   // задачи bbox нет: ящик выключен
    }
}

void test_boot_without_a_card_explains_and_leaves_the_box_off()
{
    setup();
    const std::string log = takeSerial();
    TEST_ASSERT_TRUE(contains(log, "SD-карта: нет ответа"));
    TEST_ASSERT_TRUE(contains(log, "Приёмник iBUS, 10 каналов"));
    TEST_ASSERT_TRUE(contains(log, "BlackBox: нет места для записи"));
    TEST_ASSERT_EQUAL(BlackBox::State::Off, blackBox.getState());
    TEST_ASSERT_NOT_NULL(fake::findTask("flight"));
    TEST_ASSERT_NULL(fake::findTask("bbox"));   // писать некуда — задача не создаётся
}

void test_the_plane_still_flies_and_the_console_menu_does_not_break()
{
    // Голая плата без датчиков ARM не даст (нечему проверять), но стики
    // в сервы идут: ручной режим не зависит ни от датчиков, ни от карты.
    RcChannels rc;
    rc.set(Channels::SWC, 1000);
    rc.set(Channels::AILERON, 2000);
    for (int i = 0; i < 100; ++i) tick(rc);
    TEST_ASSERT_EQUAL(Config::AILERON_LEFT_REVERSED ? 1000 : 2000, fake::timerPulseUs(Config::PIN_AILERON_LEFT));
    TEST_ASSERT_EQUAL(BlackBox::State::Off, blackBox.getState());

    rc.set(Channels::AILERON, 1500);
    for (int i = 0; i < 50; ++i) tick(rc);
    takeSerial();
    Serial.pushRx("k");
    tick(rc);
    TEST_ASSERT_TRUE(contains(takeSerial(), "BlackBox: выключен"));

    Serial.pushRx(std::string("\x02") + "bb list\n");
    tick(rc);
    TEST_ASSERT_TRUE(contains(takeSerial(), "BB:STATE state=off"));
}

// Самопроверка выходов: pulseIn() ядра на PD14 (руль направления, бит 14)
// меряет паузу — прошивка пересчитывает её в импульс. Сигнал мотором ('e'):
// импульсы на ESC пропадают, потом возвращается нейтраль.
void test_pulse_self_test_and_motor_signal_on_stm32()
{
    RcChannels rc;
    Serial.pushRx("k");   // меню чёрного ящика от прошлого теста — закрыть
    for (int i = 0; i < 5; ++i) tick(rc);
    takeSerial();
    TEST_ASSERT_EQUAL(1500, board.servo(ServoChannel::RUDDER).measurePulseUs());

    Serial.pushRx("p");
    tick(rc);
    const std::string selfTest = takeSerial();
    TEST_ASSERT_TRUE_MESSAGE(contains(selfTest, "руль нап"), selfTest.c_str());
    TEST_ASSERT_FALSE_MESSAGE(contains(selfTest, "НЕ СОВПАДАЕТ"), selfTest.c_str());

    Serial.pushRx("e");
    tick(rc);
    tick(rc);
    TEST_ASSERT_TRUE(contains(takeSerial(), "мелодию готовности"));
    TEST_ASSERT_EQUAL(0, fake::timerPulseUs(Config::PIN_ESC));
    TEST_ASSERT_EQUAL(-1, board.servo(ServoChannel::ESC).measurePulseUs());

    const uint32_t start = millis();
    while (millis() - start < Config::SIGNAL_ESC_PAUSE_MS + 50) tick(rc);
    TEST_ASSERT_EQUAL(escUs(Config::PWM_MIN), fake::timerPulseUs(Config::PIN_ESC));
}

// SBUS на STM32: 8E2 и инверсия RX самим USART (RXINV) — до begin().
void test_stm32_uart_opens_sbus_with_rx_inversion()
{
    Stm32UartPort sbus(200, 201);
    TEST_ASSERT_TRUE(sbus.begin(Config::SBUS_BAUDRATE, UartFormat::SBUS_8E2_INVERTED));
    Uart& serial = *fake::uartByRx(200);
    TEST_ASSERT_EQUAL_UINT32(100000, serial.baud());
    TEST_ASSERT_EQUAL_HEX32(SERIAL_8E2, serial.config());
    TEST_ASSERT_TRUE(serial.isRxInverted());

    Stm32UartPort crsf(202, 203);
    TEST_ASSERT_TRUE(crsf.begin(Config::CRSF_BAUDRATE, UartFormat::STANDARD_8N1));
    Uart& plain = *fake::uartByRx(202);
    TEST_ASSERT_EQUAL_UINT32(420000, plain.baud());
    TEST_ASSERT_EQUAL_HEX32(SERIAL_8N1, plain.config());
    TEST_ASSERT_FALSE(plain.isRxInverted());
}

// P63: порт на других ножках (роль UART из настроек) — до begin();
// обе ножки −1 — порта нет: begin не удаётся, чтение пусто, запись в никуда.
void test_stm32_uart_rebinds_to_other_pins_and_can_be_off()
{
    Stm32UartPort port(210, 211);
    TEST_ASSERT_NOT_NULL(fake::uartByRx(210));
    port.rebind(212, 213);
    TEST_ASSERT_NULL(fake::uartByRx(210));
    TEST_ASSERT_TRUE(port.begin(Config::CRSF_BAUDRATE, UartFormat::STANDARD_8N1));
    TEST_ASSERT_EQUAL_UINT32(420000, fake::uartByRx(212)->baud());

    port.rebind(-1, -1);
    TEST_ASSERT_NULL(fake::uartByRx(212));
    TEST_ASSERT_FALSE(port.isAttached());
    TEST_ASSERT_FALSE(port.begin(Config::CRSF_BAUDRATE, UartFormat::STANDARD_8N1));
    TEST_ASSERT_EQUAL(0, port.available());
    TEST_ASSERT_EQUAL(-1, port.read());
    TEST_ASSERT_EQUAL(0, static_cast<int>(port.write(0x55)));
}

// 117 · Полудуплекс (FPort одним проводом): Uart на ножке TX, инверсия самим
// USART (H743), ножка внешнего инвертора — выключена. После write() приём
// молчит, пока ответ не ушёл (ядро иначе ждало бы flush в read()).
void test_stm32_uart_half_duplex_line_mutes_rx_while_sending()
{
    Stm32UartPort port(220, 221);
    port.setInverterPin(5);
    fake::gpio().level[5] = HIGH;
    TEST_ASSERT_TRUE(port.setHalfDuplex(true));
    TEST_ASSERT_TRUE(port.begin(Config::FPORT_BAUDRATE, UartFormat::INVERTED_8N1));
    TEST_ASSERT_NULL(fake::uartByRx(220));
    Uart& one = *fake::uartByRx(221);
    TEST_ASSERT_TRUE(one.isHalfDuplex());
    TEST_ASSERT_TRUE(one.isRxInverted());
    TEST_ASSERT_TRUE(one.isTxInverted());
    TEST_ASSERT_EQUAL(LOW, fake::gpio().level[5]);
    TEST_ASSERT_TRUE(port.linePlan().internalInvert);

    one.pushRx(std::string("\x7E\x19", 2));
    TEST_ASSERT_EQUAL(2, port.available());
    const uint8_t reply[10] = { 0x08, 0x81, 0x10, 0x10, 0x02, 0x90, 0x06, 0, 0, 0 };
    port.write(reply, sizeof(reply));
    TEST_ASSERT_EQUAL(0, port.available());   // 10 байт при 115200 — ~0.9 мс
    TEST_ASSERT_EQUAL(-1, port.read());
    const unsigned rxOn = one.halfDuplexRxCount();
    fake::advanceUs(1500);
    TEST_ASSERT_EQUAL(2, port.available());
    TEST_ASSERT_EQUAL(rxOn + 1, one.halfDuplexRxCount());

    // обратно на два провода и прямую линию: объект Uart новый, без инверсии
    TEST_ASSERT_TRUE(port.setHalfDuplex(false));
    TEST_ASSERT_TRUE(port.begin(Config::CRSF_BAUDRATE, UartFormat::STANDARD_8N1));
    Uart& two = *fake::uartByRx(220);
    TEST_ASSERT_FALSE(two.isHalfDuplex());
    TEST_ASSERT_FALSE(two.isRxInverted());

    Stm32UartPort noTx(222, -1);
    TEST_ASSERT_FALSE(noTx.setHalfDuplex(true));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_without_a_card_explains_and_leaves_the_box_off);
    RUN_TEST(test_the_plane_still_flies_and_the_console_menu_does_not_break);
    RUN_TEST(test_pulse_self_test_and_motor_signal_on_stm32);
    RUN_TEST(test_stm32_uart_opens_sbus_with_rx_inversion);
    RUN_TEST(test_stm32_uart_rebinds_to_other_pins_and_can_be_off);
    RUN_TEST(test_stm32_uart_half_duplex_line_mutes_rx_while_sending);
    return UNITY_END();
}
