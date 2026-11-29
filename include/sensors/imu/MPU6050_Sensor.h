#pragma once
#include <Arduino.h>

#include "hal/RegisterDevice.h"
#include "sensors/imu/ImuSensorBase.h"

// ============================================================
// MPU6050 / MPU6500 (платы GY-521 и их клоны) — гироскоп + акселерометр
//
// Обычно I2C, адрес 0x68 (AD0=GND) или 0x69 (AD0=VCC). Драйвер
// работает через IRegisterDevice, поэтому MPU6500 можно посадить и
// на SPI (SpiRegisterDevice), если плата это позволяет.
//
// На платах "GY-521" часто стоит не MPU6050, а MPU6500 или клон
// (WHO_AM_I = 0x70 вместо 0x68 — так и на текущем стенде). Регистры
// данных и диапазонов у них совпадают; отличаются отдельный фильтр
// акселерометра (ACCEL_CONFIG2, есть только у 6500) и формула
// температуры — драйвер определяет чип по WHO_AM_I.
//
// По SPI (spiDevice) — гироскопы полётников под Betaflight с той же картой
// регистров: MPU6000 (WHO_AM_I 0x68), ICM-20689 (0x98), MPU6500. Там
// интерфейс I2C выключается (USER_CTRL.I2C_IF_DIS), настройка пишется на
// 1 МГц (MPU6000 быстрее регистры настройки не принимает), данные читаются
// на 20 МГц (MPU6000) / 8 МГц (остальные). Нет ответа по SPI — 0x00/0xFF.
//
// Калибровка, поворот осей, знаки и фильтр ориентации — в
// ImuSensorBase, здесь только регистры.
// ============================================================

class MPU6050_Sensor : public ImuSensorBase
{
public:

    static constexpr uint32_t SPI_CONFIG_HZ = 1000000;     // настройка MPU6000 — не быстрее 1 МГц
    static constexpr uint32_t SPI_READ_HZ_MPU6000 = 20000000;
    static constexpr uint32_t SPI_READ_HZ = 8000000;       // ICM-20689, MPU6500: 8 МГц

    // SPI, режим 0 (чип умеет 0 и 3): начинаем на частоте настройки.
    static SpiRegisterDevice spiDevice(ISpiBus& bus, uint8_t chipSelectPin)
    {
        return SpiRegisterDevice(bus, chipSelectPin, SPI_CONFIG_HZ, 0);
    }

    explicit MPU6050_Sensor(IRegisterDevice& registerDevice)
        : ImuSensorBase("MPU6050", "imu_mpu6050"),
          device(registerDevice)
    {
    }

    bool begin() override
    {
        device.begin();
        onSpi = !device.isI2c();
        if (onSpi)
        {
            device.setClockHz(SPI_CONFIG_HZ);   // повторный begin() — снова медленно
            // Пока чип не знает, что он на SPI, I2C-часть может перехватить
            // линии: сначала выключаем её (датащит MPU6000 §7.5).
            device.writeRegister(REG_USER_CTRL, USER_CTRL_I2C_IF_DIS);
        }

        const int whoAmI = device.readRegister(REG_WHO_AM_I);
        if (whoAmI < 0 || (onSpi && (whoAmI == 0x00 || whoAmI == 0xFF)))
        {
            Serial.println("MPU6050: датчик не отвечает, IMU недоступен");
            setAvailable(false);
            return false;
        }

        isMpu6500Family = (whoAmI != WHO_AM_I_MPU6050);
        isIcm20689 = (whoAmI == WHO_AM_I_ICM20689);
        setName(chipName(whoAmI, onSpi));

        Serial.print("MPU6050: WHO_AM_I=0x");
        Serial.print(whoAmI, HEX);
        Serial.print(" -> ");
        Serial.println(chipName(whoAmI, onSpi));

        if (!configure())
        {
            Serial.println("MPU6050: ошибка записи регистров, IMU недоступен");
            setAvailable(false);
            return false;
        }

        if (onSpi)
        {
            device.setClockHz(whoAmI == WHO_AM_I_MPU6050 ? SPI_READ_HZ_MPU6000 : SPI_READ_HZ);
        }

        setAvailable(true);
        return true;
    }


    // gyro_hardware_lpf (sensors/imu/HardwareLpf.h): NORMAL, OPTION_1, OPTION_2,
    // EXPERIMENTAL — DLPF_CFG гироскопа:
    // 1 = 188 Гц, 0 = 256 Гц (у чипа шире нет, OPTION_2 = OPTION_1), 7 = 3600 Гц.
    const imu::HardwareLpfSpec* hardwareLpfTable() const override
    {
        static constexpr imu::HardwareLpfSpec table[imu::HARDWARE_LPF_COUNT] = { { 188, 1900 }, { 256, 980 }, { 256, 980 }, { 3600, 170 } };
        return table;   // не член класса: в C++11 (ESP32) тому нужно определение вне класса
    }
    static constexpr uint8_t GYRO_DLPF[imu::HARDWARE_LPF_COUNT] = { 0x01, 0x00, 0x00, 0x07 };

protected:

    bool readSample(RawImuSample& s) override
    {
        uint8_t b[14];  // accel XYZ, temp, gyro XYZ — big-endian
        if (!device.readRegisters(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;

        s.accelX      = be16(b + 0);
        s.accelY      = be16(b + 2);
        s.accelZ      = be16(b + 4);
        s.temperature = be16(b + 6);
        s.gyroX       = be16(b + 8);
        s.gyroY       = be16(b + 10);
        s.gyroZ       = be16(b + 12);
        return true;
    }

    // ±16g и ±2000°/с (см. configure()) — датащит MPU6050 §4.17/4.19.
    float accelLsbPerG() const override { return 2048.0f; }
    float gyroLsbPerDps() const override { return 16.4f; }

    float temperatureC(int16_t raw) const override
    {
        if (isIcm20689) return raw / 326.8f + 25.0f;   // датащит ICM-20689
        return isMpu6500Family
            ? raw / 333.87f + 21.0f     // датащит MPU6500
            : raw / 340.0f + 36.53f;    // датащит MPU6050 / MPU6000
    }


private:

    static constexpr uint8_t REG_SMPLRT_DIV    = 0x19;
    static constexpr uint8_t REG_CONFIG        = 0x1A;
    static constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
    static constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;
    static constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;  // только MPU6500-семейство
    static constexpr uint8_t REG_ACCEL_XOUT_H  = 0x3B;
    static constexpr uint8_t REG_SIGNAL_PATH_RESET = 0x68;
    static constexpr uint8_t REG_USER_CTRL     = 0x6A;
    static constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;
    static constexpr uint8_t USER_CTRL_I2C_IF_DIS = 0x10;
    static constexpr uint8_t REG_WHO_AM_I      = 0x75;

    static constexpr int WHO_AM_I_MPU6050 = 0x68;   // и MPU6000
    static constexpr int WHO_AM_I_ICM20689 = 0x98;

    IRegisterDevice& device;
    bool isMpu6500Family = false;
    bool isIcm20689 = false;
    bool onSpi = false;

    bool configure()
    {
        device.writeRegister(REG_PWR_MGMT_1, 0x80);  // DEVICE_RESET
        delay(100);

        bool ok = true;
        if (onSpi)
        {
            // Сброс возвращает I2C-интерфейс — снова выключаем; по SPI
            // датащит велит ещё сбросить тракты гироскопа/акселерометра/температуры.
            ok &= device.writeRegister(REG_USER_CTRL, USER_CTRL_I2C_IF_DIS);
            ok &= device.writeRegister(REG_SIGNAL_PATH_RESET, 0x07);
            delay(100);
        }
        ok &= device.writeRegister(REG_PWR_MGMT_1, 0x01);    // выход из sleep, такт от PLL гироскопа
        delay(10);

        // Широкие диапазоны: в резком манёвре и на вибрации узкие
        // (±250°/с, ±2g) насыщаются и дают мусор в углы.
        ok &= device.writeRegister(REG_GYRO_CONFIG, 0x18);   // ±2000°/с (FS_SEL=3)
        ok &= device.writeRegister(REG_ACCEL_CONFIG, 0x18);  // ±16g (AFS_SEL=3)

        // Цифровой ФНЧ гироскопа DLPF_CFG=3: ~42 Гц (MPU6050) / 41 Гц
        // (MPU6500), задержка ~5 мс. Срезает вибрацию мотора и винта
        // (10x5 на ~8000 об/мин — ~130 Гц), не добавляя заметного
        // запаздывания для стабилизации самолёта.
        // У коптера (Config::IMU_WIDE_BANDWIDTH) — DLPF_CFG=1: ~188 Гц, 1.9 мс,
        // или шире по gyro_hardware_lpf (GYRO_DLPF); акселерометру — 1 всегда.
        const uint8_t dlpf = Config::IMU_WIDE_BANDWIDTH ? 0x01 : 0x03;
        ok &= device.writeRegister(REG_CONFIG, Config::IMU_WIDE_BANDWIDTH
                                                   ? GYRO_DLPF[imu::hardwareLpfIndex(true)] : dlpf);
        ok &= device.writeRegister(REG_SMPLRT_DIV, 0x00);    // 1 кГц — быстрее цикла

        // У MPU6500 фильтр акселерометра отдельный и по умолчанию
        // почти выключен (218 Гц) — ставим те же ~41 Гц.
        if (isMpu6500Family)
        {
            ok &= device.writeRegister(REG_ACCEL_CONFIG2, dlpf);
        }

        return ok;
    }

    static const char* chipName(int whoAmI, bool spi)
    {
        switch (whoAmI)
        {
            case 0x68: return spi ? "MPU6000" : "MPU6050";   // у MPU6050 SPI нет
            case 0x98: return "ICM20689";
            case 0x70: return "MPU6500";
            case 0x71: return "MPU9250";
            case 0x73: return "MPU9255";
            default:   return "MPU6500-совместимый клон";
        }
    }

    static int16_t be16(const uint8_t* p)
    {
        return static_cast<int16_t>((p[0] << 8) | p[1]);
    }
};
