#pragma once
#include <Arduino.h>

// EEPROM-эмуляция STM32duino: eeprom_buffer_*(). Сам объект EEPROM из
// заголовка не нужен (он static — предупреждение "не используется").
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#include <EEPROM.h>
#pragma GCC diagnostic pop

#include "config/Config.h"
#include "storage/KeyValueStore.h"

// ============================================================
// Носитель настроек на STM32H743 — последний сектор флеша (банк 2)
// через EEPROM-эмуляцию STM32duino: образ 8 КБ в ОЗУ
// (eeprom_buffer_fill/flush) — весь он и есть образ KeyValueStore.
//
// Стирание сектора 128 КБ у H743 длится секунды. Поэтому запись
// разделена на две части:
//   write()   — быстро: копирует образ в свой буфер и ставит флаг;
//               вызывается из KvPreferences::end() в полётной задаче;
//   service() — медленно: стирает сектор и пишет; вызывается ТОЛЬКО
//               из фоновой задачи низкого приоритета (src/stm32/main.cpp).
// Прошивка исполняется из банка 1, а сектор настроек — в банке 2, и
// флеш H7 умеет читать один банк, пока пишется другой: полётная
// задача вытесняет фоновую и продолжает работать во время стирания —
// даже сохранение триммера в воздухе не остановит цикл.
//
// STM32F405 — сектор 11 (128 КБ с 0x080E0000), банк у F405 один: пока
// сектор стирается (1–2 с), процессор стоит целиком. Поэтому на F405
// service() вызывается только без ARM (src/stm32/main_copter.cpp).
//
// На F405 буфер отложенной записи (staged) — в CCM (Config::F405_CCM_SETTINGS_*):
// в основных 128 КБ вместе с образом KeyValueStore и буфером эмуляции он
// съедал кучу SD-ящику (P57r). DMA его не касается — только memcpy.
//
// Пропадёт питание посреди записи — CRC образа не сойдётся, и при
// следующем включении настройки будут по умолчанию (калибровки
// придётся повторить), но не мусором.
// ============================================================

static_assert(KeyValueStore::CAPACITY <= static_cast<size_t>(E2END) + 1, "хранилище больше страницы EEPROM-эмуляции");

class Stm32FlashStorage : public IFlashStorage
{
public:

    size_t capacity() const override
    {
        return KeyValueStore::CAPACITY < static_cast<size_t>(E2END) + 1 ? KeyValueStore::CAPACITY
                                                                         : static_cast<size_t>(E2END) + 1;
    }

    void read(uint8_t* destination, size_t size) override
    {
        eeprom_buffer_fill();
        for (size_t i = 0; i < size && i < capacity(); ++i)
        {
            destination[i] = eeprom_buffered_read_byte(static_cast<uint32_t>(i));
        }
    }

    bool write(const uint8_t* source, size_t size) override
    {
        if (size > capacity()) return false;

        noInterrupts();
        memcpy(staged, source, size);
        stagedSize = size;
        pending = true;
        interrupts();
        return true;
    }

    // Перенести отложенную запись во флеш. Возвращает true, если писал.
    bool service()
    {
        if (!pending) return false;

        // Буфер EEPROM-эмуляции трогает только эта функция; снимок
        // берётся под запретом прерываний (десятки мкс), чтобы write()
        // из полётной задачи не подменил образ на середине.
        noInterrupts();
        for (size_t i = 0; i < stagedSize; ++i)
        {
            eeprom_buffered_write_byte(static_cast<uint32_t>(i), staged[i]);
        }
        pending = false;
        interrupts();

        eeprom_buffer_flush();
        ++flushes;
        return true;
    }

    bool hasPending() const { return pending; }
    uint32_t flushCount() const { return flushes; }

    static Stm32FlashStorage& instance()
    {
        static Stm32FlashStorage storage;
        return storage;
    }

    static KeyValueStore& store()
    {
        static KeyValueStore kv(instance());
        return kv;
    }


private:

#if defined(STM32F4xx) && defined(__arm__)
    static_assert(KeyValueStore::CAPACITY <= Config::F405_CCM_SETTINGS_BYTES, "буфер настроек в CCM меньше хранилища");
    uint8_t* const staged = reinterpret_cast<uint8_t*>(Config::F405_CCM_SETTINGS_BASE);
#else
    uint8_t staged[KeyValueStore::CAPACITY] = {};
#endif
    size_t stagedSize = 0;
    volatile bool pending = false;
    uint32_t flushes = 0;
};
