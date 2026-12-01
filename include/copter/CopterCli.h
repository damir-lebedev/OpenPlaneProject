#pragma once
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "copter/Beeper.h"
#include "copter/CopterController.h"
#include "copter/MotorTracks.h"
#include "copter/Params.h"
#include "copter/SerialPorts.h"
#include "storage/KeyValueStore.h"

// ============================================================
// CLI коптера — строковый режим консоли, как в Betaflight: вход по '#',
// дальше строки:
//
//   set                    — все настройки (выбранных профилей)
//   set имя = значение     — задать (в ОЗУ; работать начнёт после save)
//   get часть_имени        — значение, границы, умолчание, что это
//   diff [all]             — только изменённое; all — все профили
//   dump [all]             — всё
//   profile [0-3]          — PID-профиль; rateprofile [0-3] — профиль расходов
//                            (переключаются сразу, на ходу)
//   aux [№ режим канал от до логика связь] — режимы на тумблерах
//   map [AETR1234]         — порядок каналов; rxrange [0-3 мин макс] — концы стиков
//                            (copter/RcSetup.h)
//   rxfail [канал a|h|s [значение]] — канал без связи: авто, держать, задать
//   vtx [№ канал полоса канал_VTX мощность от до] — видеопередатчик с тумблера;
//   vtx_info               — что ответил видеопередатчик, его таблица мощностей
//   rc_smoothing_info      — частота кадров приёмника и срезы сглаживания стиков
//   dshotprog № команда…   — команды регулятору DShot (255 — всем): 1 — пискнуть,
//                            7/8 — направление обычное/обратное, 12 — сохранить
//   beeper [-]УСЛОВИЕ      — что пищит (как в BF: beeper -GYRO_CALIBRATED, ALL —
//                            все); beacon [-]RX_LOST|RX_SET — маяк моторами
//   save                   — во флеш, настройка пересчитана, выход из CLI
//   defaults [nosave]      — всё по умолчанию (и сохранить)
//   status, tasks, version, help, exit (несохранённое отменяется)
//
// Вставленный diff из BF (между `batch start` и `batch end`): понятное
// применяется, команды железа BF (resource, timer, dma, serial, feature,
// board_name…: у нас это заголовок платы) пропускаются комментарием, а не
// ошибкой; `defaults nosave` из diff не трогает описание коптера (у BF его
// нет); в конце — сводка: сколько строк применено и что не перенесено.
//
// Вывод diff и dump — в формате BF (`map`, `aux`, `rxrange`, `set имя =
// значение`, `profile N`), и обратно: diff из Betaflight можно вставить
// целиком — строки комментариев, `batch start/end` пропускаются,
// известные настройки задаются, остальное — строкой ###ОШИБКА### и
// дальше. Пока CLI открыт, ARM запрещён (main_copter.cpp), войти в CLI
// заармленным нельзя.
//
// Без Arduino: вывод — через CliPort (консоль платы, тест на ПК).
// ============================================================

namespace copter
{
    class CliPort
    {
    public:
        virtual ~CliPort() = default;
        virtual void write(const char* text) = 0;
        virtual void printStatus() {}       // команда status
        virtual void printTasks() {}        // команда tasks
        virtual void settingsApplied() {}   // после save / отмены: приёмник, выходы — заново
        virtual void printVtxInfo() {}      // команда vtx_info
        virtual void printDshotTelemetry() {}   // команда dshot_telemetry_info
        virtual void printFlashInfo() {}        // команда flash_info
        virtual void flashErase() {}            // команда flash_erase
        // «послушать» писк условия (приложение); false — пищалки нет
        virtual bool beeperPreview(BeeperCondition c)
        {
            (void)c;
            return false;
        }
        // мелодия beeper_melody: start — сыграть раз, иначе стоп; false — нечем
        virtual bool melodyPreview(bool start)
        {
            (void)start;
            return false;
        }
    };

    class CopterCli
    {
    public:
        static constexpr size_t LINE_MAX = 160;

        enum class SaveResult : uint8_t
        {
            SAVED,
            NO_STORE,     // флеша нет — работает до перезагрузки
            FLASH_FULL,
        };

        CopterCli(CopterParams& paramsRef, CopterController& controller, CliPort& portRef)
            : params(paramsRef), ctl(controller), port(portRef)
        {
        }

        void setStore(KeyValueStore* store) { kv = store; }
        const KeyValueStore* store() const { return kv; }
        // Регуляторы DShot (main_copter.cpp); нет — dshotprog недоступна.
        void setEscCommands(IEscCommands* e) { esc = e; }
        void setCamera(cam::Camera* c) { camera = c; }   // 156: команда camera
        cam::Camera* cameraControl() const { return camera; }
        bool dshotCommandsAvailable() const { return esc && esc->commandsAvailable(); }
        // P63: какие UART разведены на плате (main_copter.cpp); пусто — порты не настраиваются.
        void setBoardUarts(const BoardUarts& b) { boardPorts = b; }
        const BoardUarts& boardUarts() const { return boardPorts; }
        // Писк условия пищалки «послушать» — только без ARM.
        bool previewBeeper(BeeperCondition c) { return !ctl.isArmed() && port.beeperPreview(c); }
        // Мелодия beeper_melody «послушать» (start) или стоп — только без ARM.
        bool previewMelody(bool start) { return (!start || !ctl.isArmed()) && port.melodyPreview(start); }

        // Команды DShot мотору (255 — всем) в очередь — и CLI, и приложение,
        // и MSP2_SEND_DSHOT_COMMAND. Только без ARM и без проверки моторов,
        // все или ни одной. nullptr — ушло, иначе — почему нет.
        const char* queueDshot(uint8_t motor, const uint16_t* commands, uint8_t count)
        {
            if (!esc || !esc->commandsAvailable()) return "регуляторы не DShot";
            if (ctl.isArmed()) return "только без ARM";
            if (ctl.motorTestActive()) return "идёт проверка моторов";
            if (motor != 255 && motor >= ctl.getTune().frame.count) return "нет такого мотора";
            if (count == 0) return "нет команды";
            for (uint8_t i = 0; i < count; ++i)
            {
                if (commands[i] == 0 || commands[i] >= dshot::MIN_THROTTLE) return "команда — 1…47";
            }
            if (esc->commandsFree() < count) return "очередь команд полна";
            for (uint8_t i = 0; i < count; ++i) esc->queueCommand(motor, commands[i]);
            return nullptr;
        }
        // Тоны BEACON1..5 моторам дорожками (музыка моторами): пары мотор-тон.
        const char* queueTones(const uint8_t* motors, const uint16_t* tones, uint8_t count)
        {
            if (!esc || !esc->commandsAvailable()) return "регуляторы не DShot";
            if (ctl.isArmed()) return "только без ARM";
            if (ctl.motorTestActive()) return "идёт проверка моторов";
            if (count == 0) return "нет тона";
            for (uint8_t i = 0; i < count; ++i)
            {
                if (motors[i] != 255 && motors[i] >= ctl.getTune().frame.count) return "нет такого мотора";
                if (tones[i] < 1 || tones[i] > 5) return "тон — 1…5";
            }
            for (uint8_t i = 0; i < count; ++i) esc->queueTone(motors[i], tones[i]);
            return nullptr;
        }
        // ---- музыка моторами: треки (176c) ----
        // Свой трек — кусками по TRACK_CHUNK байт в хранилище ("music", t0, t1…),
        // длина — ключ "n"; копии в ОЗУ нет, проигрыватель читает куски сам.
        static constexpr const char* TRACK_SPACE = "music";
        static constexpr uint16_t TRACK_CHUNK = 48;

        // name — встроенный (MOTOR_TRACKS) или "custom"; index (motor_music_track) — 1..COUNT+1.
        const char* playTrack(const char* name, bool loop)
        {
            if (ctl.isArmed()) return "только без ARM";
            if (open) return "открыт CLI";
            const uint8_t poles = static_cast<uint8_t>(params.value(PARAM_MOTOR_POLES));
            if (strcmp(name, "custom") == 0)
            {
                const uint16_t size = customTrackSize();
                if (!size) return "своего трека нет (motor_music.py --upload)";
                return ctl.playTrack(fetchCustom, this, TRACK_CHUNK, size, poles, loop) ? nullptr : "свой трек битый";
            }
            for (uint8_t i = 0; i < MOTOR_TRACK_COUNT; ++i)
            {
                if (strcmp(name, MOTOR_TRACKS[i].name) != 0) continue;
                const MotorTrackInfo& t = MOTOR_TRACKS[i];
                return ctl.playTrack(fetchBuiltin, const_cast<MotorTrackInfo*>(&t), t.size, t.size, poles, loop)
                           ? nullptr
                           : "трек не играется";
            }
            return "нет такого трека";
        }
        const char* playTrackIndex(uint8_t index, bool loop)
        {
            if (index == 0 || index > MOTOR_TRACK_COUNT + 1) return "трек не выбран";
            return playTrack(index > MOTOR_TRACK_COUNT ? "custom" : MOTOR_TRACKS[index - 1].name, loop);
        }

        uint16_t customTrackSize()
        {
            if (!kv) return 0;
            size_t len = 0;
            const uint8_t* p = kv->get(TRACK_SPACE, "n", &len);
            return p && len == 2 ? static_cast<uint16_t>(p[0] | (p[1] << 8)) : 0;
        }

        // Кусок своего трека (во флеш — только trackSave). Играет — стоп.
        const char* trackChunk(uint16_t index, const uint8_t* data, uint8_t length)
        {
            if (!kv) return "некуда сохранить";
            if (ctl.isArmed()) return "только без ARM";
            if (index * TRACK_CHUNK >= MotorTrack::MAX_SIZE || length == 0 || length > TRACK_CHUNK) return "кусок вне трека";
            ctl.stopMusic();
            char key[8];
            snprintf(key, sizeof(key), "t%u", index);
            return kv->put(TRACK_SPACE, key, data, length) ? nullptr : "флеш настроек переполнен";
        }
        // Проверить загруженное и записать во флеш (лишние старые куски — убрать).
        const char* trackSave(uint16_t size)
        {
            if (!kv) return "некуда сохранить";
            if (ctl.isArmed()) return "только без ARM";
            if (size > MotorTrack::MAX_SIZE) return "трек больше 1024 байт";
            for (uint16_t i = static_cast<uint16_t>((size + TRACK_CHUNK - 1) / TRACK_CHUNK);
                 i * TRACK_CHUNK < MotorTrack::MAX_SIZE; ++i)
            {
                char key[8];
                snprintf(key, sizeof(key), "t%u", i);
                kv->remove(TRACK_SPACE, key);
            }
            if (size == 0)
            {
                kv->remove(TRACK_SPACE, "n");
                return kv->commit() ? nullptr : "флеш не записался";
            }
            MotorTrack probe;
            // проверка формата: start() читает весь трек
            if (!probe.start(fetchCustom, this, TRACK_CHUNK, size, 200.0f, 1000.0f, false)) return "трек битый (куски не те?)";
            const uint8_t n[2] = { static_cast<uint8_t>(size & 0xFF), static_cast<uint8_t>(size >> 8) };
            if (!kv->put(TRACK_SPACE, "n", n, 2)) return "флеш настроек переполнен";
            return kv->commit() ? nullptr : "флеш не записался";
        }

        void setVersion(const char* text) { version = text; }

        bool active() const { return open; }
        bool hasUnsaved() const { return dirty; }

        // '#' в консоли. false — заармлен.
        bool enter()
        {
            if (ctl.isArmed())
            {
                print("CLI — только без ARM.\r\n");
                return false;
            }
            open = true;
            dirty = false;
            lineLength = 0;
            overflow = false;
            hostLine = false;
            print("\r\nCLI коптера, как в Betaflight: help — команды, exit — выход. ARM запрещён, пока CLI открыт.\r\n# ");
            return true;
        }

        // Символ из порта: эхо, строка — по Enter.
        void feed(char c)
        {
            if (!open) return;
            // Строка приложения (STX, "live", '\n' — Studio спрашивает живые кадры раз в секунду):
            // не команда пилота — без эха и без «нет команды live»; набранное пилотом не трогаем.
            if (c == 0x02)
            {
                hostLine = true;
                return;
            }
            if (hostLine)
            {
                if (c == '\r' || c == '\n') hostLine = false;
                return;
            }
            if (c == '\r' || c == '\n')
            {
                if (c == '\n' && lastWasCr)
                {
                    lastWasCr = false;
                    return;   // \r\n — одна строка
                }
                lastWasCr = c == '\r';
                print("\r\n");
                line[lineLength] = '\0';
                if (overflow) printError("строка длиннее %u символов", static_cast<unsigned>(LINE_MAX - 1));
                else execute(line);
                lineLength = 0;
                overflow = false;
                if (open) print("# ");
                return;
            }
            lastWasCr = false;
            if (c == '\b' || c == 0x7F)
            {
                if (lineLength > 0)
                {
                    --lineLength;
                    print("\b \b");
                }
                return;
            }
            if (static_cast<unsigned char>(c) < 0x20 && c != '\t') return;
            if (lineLength + 1 >= LINE_MAX)
            {
                overflow = true;
                return;
            }
            line[lineLength++] = c;
            const char echo[2] = { c, '\0' };
            print(echo);
        }

        // Одна команда (без перевода строки).
        void execute(const char* text)
        {
            char buf[LINE_MAX];
            snprintf(buf, sizeof(buf), "%s", text ? text : "");
            char* cmd = skipSpaces(buf);
            trimRight(cmd);
            if (*cmd == '\0' || *cmd == '#') return;   // пусто, комментарий из diff

            char* args = cmd;
            while (*args && !isspace(static_cast<unsigned char>(*args))) ++args;
            if (*args) *args++ = '\0';
            args = skipSpaces(args);

            const uint16_t errorsBefore = errorCount;
            if (batchOpen && isBfHardware(cmd))
            {
                print("# пропущено: %s — у нас это заголовок платы (tools/bf_board.py)\r\n", cmd);
                noteSkipped(cmd);
                return;
            }
            if (is(cmd, "batch"))
            {
                batch(args);
                return;
            }
            dispatch(cmd, args);
            if (batchOpen && errorCount == errorsBefore) ++batchApplied;
        }

        // Строки, что пришли не в batch, — как раньше; счётчик ошибок — для сводки.
        void dispatch(char* cmd, char* args)
        {
            if (is(cmd, "set")) cmdSet(args);
            else if (is(cmd, "get")) cmdGet(args);
            else if (is(cmd, "diff")) cmdDump(args, true);
            else if (is(cmd, "dump")) cmdDump(args, false);
            else if (is(cmd, "profile")) cmdProfile(args, false);
            else if (is(cmd, "rateprofile")) cmdProfile(args, true);
            else if (is(cmd, "aux")) cmdAux(args);
            else if (is(cmd, "serial")) cmdSerial(args);
            else if (is(cmd, "geozone")) cmdGeozone(args);
            else if (is(cmd, "map")) cmdMap(args);
            else if (is(cmd, "rxrange")) cmdRxrange(args);
            else if (is(cmd, "rxfail")) cmdRxfail(args);
            else if (is(cmd, "vtx")) cmdVtx(args);
            else if (is(cmd, "adjrange")) cmdAdjrange(args);
            else if (is(cmd, "led")) cmdLed(args, 0);
            else if (is(cmd, "color")) cmdLed(args, 1);
            else if (is(cmd, "mode_color")) cmdLed(args, 2);
            else if (is(cmd, "beeper")) cmdBeeper(args, false);
            else if (is(cmd, "beacon")) cmdBeeper(args, true);
            else if (is(cmd, "melody")) cmdMelody(args);
            else if (is(cmd, "motor")) cmdMotor(args);
            else if (is(cmd, "dshotprog")) cmdDshotprog(args);
            else if (is(cmd, "camera")) cmdCamera(args);
            else if (is(cmd, "rc_smoothing_info")) cmdRcSmoothingInfo();
            else if (is(cmd, "vtx_info")) port.printVtxInfo();
            else if (is(cmd, "dshot_telemetry_info")) port.printDshotTelemetry();
            else if (is(cmd, "flash_info")) port.printFlashInfo();
            else if (is(cmd, "flash_erase")) port.flashErase();
            else if (is(cmd, "save")) cmdSave();
            else if (is(cmd, "defaults")) cmdDefaults(args);
            else if (is(cmd, "exit")) cmdExit();
            else if (is(cmd, "status")) port.printStatus();
            else if (is(cmd, "tasks")) port.printTasks();
            else if (is(cmd, "version")) print("# %s\r\n", version);
            else if (is(cmd, "help")) cmdHelp();
            else
            {
                printError("нет команды %s (help — список)", cmd);
                noteSkipped(cmd);
            }
        }

        // Вышли из CLI по save посреди вставки (diff BF) — остаток вставки
        // консоли не клавиши (true — один раз).
        bool takePastedTail()
        {
            const bool t = pastedTail;
            pastedTail = false;
            return t;
        }

        // Во флеш и в работу (как save, только без выхода из CLI) — и для
        // приложения (CopterLink). Заармленному настройка не меняется.
        SaveResult saveAndApply()
        {
            bool stored = false;
            if (kv) stored = params.save(*kv) && kv->commit();
            apply();
            if (!kv) return SaveResult::NO_STORE;
            return stored ? SaveResult::SAVED : SaveResult::FLASH_FULL;
        }

        // Записать настройки во флеш, не трогая контроллер: то, что прошивка
        // выучила в полёте сама (attitude_drag), уже работает — пересчитывать
        // нечего. С несохранёнными правками пилота не пишет: они — его.
        bool storeQuietly()
        {
            if (!kv || dirty) return false;
            return params.save(*kv) && kv->commit();
        }

        // Несохранённое — отменить: снова из флеша.
        void revert()
        {
            if (kv) params.load(*kv);
            ctl.applyProfile(params.tune());
            port.settingsApplied();
        }

    private:
        void cmdHelp()
        {
            print("set [имя = значение]  — без аргументов: все настройки\r\n");
            print("get часть_имени       — значение, границы, умолчание\r\n");
            print("diff [all] · dump [all] — изменённое · всё (all — все профили)\r\n");
            print("profile [0-3] · rateprofile [0-3] — профиль PID · расходов\r\n");
            print("serial [№ функции скорости…] — что на каком UART, как в BF: № 0 = UART1; 64 приёмник, 2 GPS, 1 MSP, 1024 ESC, 2048 SmartAudio, 8192 Tramp\r\n");
            print("aux [№ режим канал от до логика связь] — режимы на тумблерах (режимы: aux help)\r\n");
            print("geozone [зона FIELD|NOFLY|clear · зона точка широта долгота] — поле и запретные зоны геозабора\r\n");
            print("map [AETR1234] · rxrange [0-3 мин макс] — порядок каналов · концы стиков\r\n");
            print("adjrange [№ 0 канал от до функция канал_подстройки центр масштаб] — подстройки в полёте крутилками (функции: adjrange help)\r\n");
            print("led [№ x,y:NESWUD:функция+надстройки:цвет] · color [№ h,s,v] · mode_color [режим функция цвет] — LED-лента, как в BF (функции C F A L S G R, надстройки T Y O B V I W)\r\n");
            print("rxfail [канал a|h|s [значение]] — канал без связи: a — авто, h — держать, s — задать (AUX)\r\n");
            print("motor [№|255 значение] — мотор без пропеллеров: 1000 стоп … 2000 (у нас до 30 %%), 5 с; 255 — все\r\n");
            print("dshotprog №|255 команда… — регулятору DShot: 1 пискнуть, 7/8 направление обычное/обратное, 12 сохранить\r\n");
            print("dshot_telemetry_info — обороты моторов и ошибки ответа (dshot_bidir)\r\n");
            print("flash_info · flash_erase — флеш чёрного ящика: что за микросхема и полёты · стереть всё\r\n");
            print("vtx [№ канал полоса канал_VTX мощность от до] · vtx_info — видеопередатчик с тумблера · что он ответил\r\n");
            print("beeper [list | [-]УСЛОВИЕ | [-]ALL] — что пищит (- — выключить) · beacon [-]RX_LOST|RX_SET — маяк моторами\r\n");
            print("melody [stop] — сыграть beeper_melody раз (без ARM) или замолчать\r\n");
            print("camera [key ENTER|LEFT|UP|RIGHT|DOWN [мс] | wifi | power | mode | rec | stop] — камера: провод CC · RunCam по UART\r\n");
            print("rc_smoothing_info — частота кадров приёмника и сглаживание стиков\r\n");
            print("save — сохранить и пересчитать настройку · defaults [nosave] — всё по умолчанию\r\n");
            print("status · tasks · version · exit (несохранённое отменяется)\r\n");
        }

        // ---- 156: камера (copter/CameraControl.h) ----
        void cmdCamera(const char* args)
        {
            if (!camera)
            {
                print("camera: управления камерой в этой сборке нет\r\n");
                return;
            }
            char text[160];
            camera->command(args, ctl.isArmed(), text, sizeof(text));
            print("%s\r\n", text);
        }

        // ---- проверка моторов (BF: motor <index> <value>) ----

        void cmdMotor(const char* args)
        {
            const uint8_t count = ctl.getTune().frame.count;
            if (*args == '\0')
            {
                for (uint8_t i = 0; i < count; ++i)
                {
                    print("motor %u: %ld\r\n", i, lroundf(1000.0f + ctl.motorTestValue(i) * 1000.0f));
                }
                return;
            }
            char* end = nullptr;
            const long index = strtol(args, &end, 10);
            const long value = strtol(end, &end, 10);
            if (end == args || (index != 255 && (index < 0 || index >= count)) || value < 1000 || value > 2000)
            {
                printError("motor №(0-%u или 255 — все) 1000-2000", count ? count - 1 : 0);
                return;
            }
            const float thrust = (value - 1000) / 1000.0f;
            const uint8_t which = index == 255 ? CopterController::MOTOR_TEST_ALL : static_cast<uint8_t>(index);
            if (!ctl.setMotorTest(which, thrust, 5.0f))
            {
                printError("моторы — только без ARM");
                return;
            }
            print("motor %ld: %ld (5 с; не выше %ld)\r\n", index, value,
                  lroundf(1000.0f + CopterController::MOTOR_TEST_MAX * 1000.0f));
        }

        // ---- команды регуляторам (BF: dshotprog <index> <command>+) ----

        void cmdDshotprog(const char* args)
        {
            char* end = nullptr;
            const long index = strtol(args, &end, 10);
            uint16_t commands[8];
            uint8_t n = 0;
            const char* p = end;
            while (end != args && n < 8)
            {
                char* next = nullptr;
                const long c = strtol(p, &next, 10);
                if (next == p) break;
                commands[n++] = static_cast<uint16_t>(c < 0 || c > 0xFFFF ? 0 : c);
                p = next;
            }
            if (end == args || index < 0 || index > 255 || n == 0)
            {
                const uint8_t count = ctl.getTune().frame.count;
                printError("dshotprog №(0-%u или 255 — все) команда [команда…]", count ? count - 1 : 0);
                return;
            }
            const char* error = queueDshot(static_cast<uint8_t>(index), commands, n);
            if (error)
            {
                printError("%s", error);
                return;
            }
            for (uint8_t i = 0; i < n; ++i) print("Command Sent: %u\r\n", commands[i]);
        }

        // ---- режимы на тумблерах ----

        void cmdAux(const char* args)
        {
            RcConfig& rc = params.rc();
            if (*args == '\0')
            {
                printAuxTable();
                return;
            }
            if (is(args, "help"))
            {
                uint8_t n = 0;
                const BoxInfo* boxes = boxTable(n);
                print("# режим: номер — имя (как в Betaflight)\r\n");
                for (uint8_t i = 0; i < n; ++i)
                {
                    print("# %u — %s%s\r\n", boxes[i].id, boxes[i].name, boxes[i].works ? "" : " (у нас пока не действует)");
                }
                print("# канал: 0 — AUX1 (CH5 при map AETR1234), от/до — мкс, шаг 25; логика 0 — ИЛИ, 1 — И\r\n");
                return;
            }
            char error[96];
            if (!rc.parseAux(args, error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            dirty = true;
            const long slot = strtol(args, nullptr, 10);
            const AuxRange& a = rc.aux(static_cast<uint8_t>(slot));
            char row[48];
            RcConfig::formatAux(static_cast<uint8_t>(slot), a, row, sizeof(row));
            print("%s\r\n", row);
            const BoxInfo* box = findBox(a.mode);
            if (a.used() && (!box || !box->works))
            {
                print("# режим %u%s%s у нас пока не действует — строка хранится\r\n", a.mode, box ? " " : "", box ? box->name : "");
            }
            if (rc.anyAux() && !rc.hasMode(BOX_ARM)) print("# в таблице нет ARM — коптер не армится\r\n");
        }

        void printAuxTable()
        {
            const RcConfig& rc = params.rc();
            char row[48];
            if (!rc.anyAux())
            {
                print("# таблица aux пуста — работают тумблеры прошивки (config/CopterConfig.h):\r\n");
                const AuxRange* fb = rc.fallbackAux();
                for (uint8_t i = 0; i < RcConfig::AUX_SLOTS; ++i)
                {
                    if (!fb[i].used()) continue;
                    RcConfig::formatAux(i, fb[i], row, sizeof(row));
                    const BoxInfo* box = findBox(fb[i].mode);
                    print("# %s   — %s\r\n", row, box ? box->name : "?");
                }
                print("# ни один полётный режим не включён — ACRO. Своя строка aux заменяет всю таблицу.\r\n");
                return;
            }
            for (uint8_t i = 0; i < RcConfig::AUX_SLOTS; ++i)
            {
                const AuxRange& a = rc.aux(i);
                if (!a.used()) continue;
                RcConfig::formatAux(i, a, row, sizeof(row));
                const BoxInfo* box = findBox(a.mode);
                print("%s   # %s\r\n", row, box ? box->name : "?");
            }
            if (!rc.hasMode(BOX_ARM)) print("# в таблице нет ARM — коптер не армится\r\n");
        }

        void cmdMap(const char* args)
        {
            RcConfig& rc = params.rc();
            char error[96];
            if (*args && !rc.setMap(args, error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            if (*args) dirty = true;
            char m[RcConfig::MAPPABLE + 1];
            rc.formatMap(m, sizeof(m));
            print("map %s\r\n", m);
        }

        // Что намерило сглаживание стиков (как rc_smoothing_info в BF).
        void cmdRcSmoothingInfo()
        {
            const CopterStatus& st = ctl.getStatus();
            const RcSmoothingSettings& rs = ctl.getSettings().rcSmoothing;
            print("# RC Smoothing: %s\r\n", rs.enabled ? "ON" : "OFF");
            print("# Кадры приёмника: %d Гц\r\n", static_cast<int>(lroundf(st.rcFrameHz)));
            print("# Стики: %d Гц (%s), газ: %d Гц (%s), фильтр PT3\r\n", static_cast<int>(lroundf(st.rcSetpointCutoffHz)),
                  rs.setpointCutoffHz ? "задан" : "авто", static_cast<int>(lroundf(st.rcThrottleCutoffHz)),
                  rs.throttleCutoffHz ? "задан" : "авто");
        }

        void cmdRxrange(char* args)
        {
            RcConfig& rc = params.rc();
            if (*args)
            {
                char* end = nullptr;
                const long i = strtol(args, &end, 10);
                const bool haveIndex = end != args;
                char* p = end;
                const long lo = strtol(p, &end, 10);
                const bool haveLo = end != p;
                p = end;
                const long hi = strtol(p, &end, 10);
                char error[96];
                if (!haveIndex || !haveLo || end == p || *skipSpaces(end) != '\0')
                {
                    printError("rxrange 0-3 мин макс");
                    return;
                }
                if (!rc.setRange(i, lo, hi, error, sizeof(error)))
                {
                    printError("%s", error);
                    return;
                }
                dirty = true;
                print("rxrange %ld %u %u\r\n", i, rc.rangeLow(static_cast<uint8_t>(i)), rc.rangeHigh(static_cast<uint8_t>(i)));
                return;
            }
            for (uint8_t i = 0; i < RcConfig::STICKS; ++i) print("rxrange %u %u %u\r\n", i, rc.rangeLow(i), rc.rangeHigh(i));
        }

        void cmdRxfail(const char* args)
        {
            RcConfig& rc = params.rc();
            char row[32];
            if (*args == '\0')
            {
                for (uint8_t i = 0; i < RcConfig::RXFAIL_CHANNELS; ++i)
                {
                    rc.formatRxfail(i, row, sizeof(row));
                    print("%s\r\n", row);
                }
                return;
            }
            char* end = nullptr;
            const long i = strtol(args, &end, 10);
            if (end != args && *skipSpaces(end) == '\0' && i >= 0 && i < RcConfig::RXFAIL_CHANNELS)
            {
                rc.formatRxfail(static_cast<uint8_t>(i), row, sizeof(row));   // «rxfail 4» — показать
                print("%s\r\n", row);
                return;
            }
            char error[96];
            if (!rc.parseRxfail(args, error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            dirty = true;
            rc.formatRxfail(static_cast<uint8_t>(i), row, sizeof(row));
            print("%s\r\n", row);
        }

        void cmdVtx(const char* args)
        {
            RcConfig& rc = params.rc();
            char row[48];
            if (*args == '\0')
            {
                bool any = false;
                for (uint8_t i = 0; i < RcConfig::VTX_SLOTS; ++i)
                {
                    if (!rc.vtx(i).used()) continue;
                    RcConfig::formatVtx(i, rc.vtx(i), row, sizeof(row));
                    print("%s\r\n", row);
                    any = true;
                }
                if (!any) print("# строк vtx нет: полоса, канал и мощность — из vtx_band, vtx_channel, vtx_power\r\n");
                return;
            }
            char error[96];
            if (!rc.parseVtx(args, VTX_BANDS, VtxController::MAX_LEVELS, error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            dirty = true;
            const long slot = strtol(args, nullptr, 10);
            RcConfig::formatVtx(static_cast<uint8_t>(slot), rc.vtx(static_cast<uint8_t>(slot)), row, sizeof(row));
            print("%s\r\n", row);
        }

        // ---- подстройки в полёте (BF: adjrange) ----

        void cmdAdjrange(const char* args)
        {
            AdjRangeTable& t = params.adjRanges();
            char row[64];
            if (is(args, "help"))
            {
                for (uint8_t f = 1; f < ADJ_FUNCTION_COUNT; ++f)
                {
                    const AdjFunctionInfo& info = adjFunctionInfo(f);
                    print("%u %s%s\r\n", f, info.name, info.kind == AdjKind::UNSUPPORTED ? " (нет)" : info.kind == AdjKind::SELECT ? " (тумблер на 3 положения)" : "");
                }
                return;
            }
            if (*args == '\0')
            {
                bool any = false;
                for (uint8_t i = 0; i < AdjRangeTable::SLOTS; ++i)
                {
                    if (!t.range(i).used()) continue;
                    AdjRangeTable::format(i, t.range(i), row, sizeof(row));
                    print("%s  # %s\r\n", row, adjFunctionInfo(t.range(i).function).name);
                    any = true;
                }
                if (!any) print("# подстроек нет: adjrange 0 0 канал 1700 2100 функция канал_крутилки 0 0 (adjrange help — функции)\r\n");
                return;
            }
            char error[96];
            if (!t.parse(args, params.rc().auxCount(), error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            dirty = true;
            const long slot = strtol(args, nullptr, 10);
            AdjRangeTable::format(static_cast<uint8_t>(slot), t.range(static_cast<uint8_t>(slot)), row, sizeof(row));
            print("%s\r\n", row);
        }

        // ---- LED-лента (BF: led / color / mode_color) ----

        // what: 0 — led, 1 — color, 2 — mode_color. Без аргументов — вся таблица.
        void cmdLed(const char* args, uint8_t what)
        {
            led::LedStripConfig& t = params.ledStrip();
            char row[48];
            if (*args == '\0')
            {
                if (what == 0)
                    for (uint8_t i = 0; i < led::MAX_LEDS; ++i) printLedRow(t, i, row, sizeof(row));
                else if (what == 1)
                    for (uint8_t i = 0; i < led::PALETTE; ++i) printColorRow(t, i, row, sizeof(row));
                else
                    dumpModeColors(t, false);
                return;
            }
            char error[96] = {};
            const bool ok = what == 0   ? t.parseLedCommand(args, error, sizeof(error))
                            : what == 1 ? t.parseColorCommand(args, error, sizeof(error))
                                        : t.parseModeCommand(args, error, sizeof(error));
            if (!ok)
            {
                printError("%s", error);
                return;
            }
            dirty = true;
            const long first = strtol(args, nullptr, 10);
            if (what == 0) printLedRow(t, static_cast<uint8_t>(first), row, sizeof(row));
            else if (what == 1) printColorRow(t, static_cast<uint8_t>(first), row, sizeof(row));
            else print("mode_color %s\r\n", args);
        }

        void printLedRow(const led::LedStripConfig& t, uint8_t i, char* row, size_t size)
        {
            t.formatLedRow(i, row, size);
            print("%s\r\n", row);
        }
        void printColorRow(const led::LedStripConfig& t, uint8_t i, char* row, size_t size)
        {
            t.formatColorRow(i, row, size);
            print("%s\r\n", row);
        }

        // Строки mode_color (onlyChanged — только отличные от умолчания).
        void dumpModeColors(const led::LedStripConfig& t, bool onlyChanged)
        {
            for (uint8_t m = 0; m <= led::AUX_MODE; ++m)
            {
                for (uint8_t f = 0; f < 8; ++f)
                {
                    uint8_t v = 0, d = 0;
                    if (!t.modeValue(m, f, v, d) || (onlyChanged && v == d)) continue;
                    print("mode_color %u %u %u\r\n", m, f, v);
                }
            }
        }

        // diff/dump: # led, # color, # mode_color — как в BF.
        void dumpLeds(bool onlyChanged)
        {
            const led::LedStripConfig& t = params.ledStrip();
            char row[48];
            bool header = false;
            for (uint8_t i = 0; i < led::MAX_LEDS; ++i)
            {
                if (onlyChanged && t.ledIsDefault(i)) continue;
                if (!header) print("\r\n# led\r\n");
                header = true;
                printLedRow(t, i, row, sizeof(row));
            }
            header = false;
            for (uint8_t i = 0; i < led::PALETTE; ++i)
            {
                if (onlyChanged && t.colorIsDefault(i)) continue;
                if (!header) print("\r\n# color\r\n");
                header = true;
                printColorRow(t, i, row, sizeof(row));
            }
            bool changed = !onlyChanged;
            for (uint8_t m = 0; m <= led::AUX_MODE && !changed; ++m)
            {
                for (uint8_t f = 0; f < 8; ++f)
                {
                    uint8_t v = 0, d = 0;
                    if (t.modeValue(m, f, v, d) && v != d) changed = true;
                }
            }
            if (!changed) return;
            print("\r\n# mode_color\r\n");
            dumpModeColors(t, onlyChanged);
        }

        // ---- пищалка и маяк (BF: beeper / beacon) ----

        void cmdBeeper(const char* args, bool beacon)
        {
            const ParamId id = beacon ? PARAM_DSHOT_BEACON_OFF_FLAGS : PARAM_BEEPER_OFF_FLAGS;
            const uint32_t allowed = beacon ? DSHOT_BEACON_ALLOWED : BEEPER_ALL_MASK;
            uint32_t off = static_cast<uint32_t>(params.value(id));
            const char* what = beacon ? "beacon" : "beeper";
            if (*args == '\0' || is(args, "list"))
            {
                const bool list = *args != '\0';
                for (uint8_t i = 1; i <= BEEPER_CONDITION_COUNT; ++i)
                {
                    const BeeperCondition c = static_cast<BeeperCondition>(i);
                    if (!(beeperBit(c) & allowed)) continue;
                    if (list) print("%s\r\n", beeperConditionName(c));
                    else print("%s %s%s\r\n", what, (off & beeperBit(c)) ? "-" : "", beeperConditionName(c));
                }
                return;
            }
            const bool disable = *args == '-';
            const BeeperCondition c = beeperConditionByName(disable ? args + 1 : args);
            const uint32_t bits = c == BeeperCondition::COUNT ? allowed : beeperBit(c) & allowed;
            if (!bits)
            {
                printError("%s: нет условия %s (%s list — список)", what, disable ? args + 1 : args, what);
                return;
            }
            off = disable ? off | bits : off & ~bits;
            params.setValue(id, 0, static_cast<float>(off));
            dirty = true;
            print("%s %s%s\r\n", what, disable ? "-" : "", c == BeeperCondition::COUNT ? "ALL" : beeperConditionName(c));
        }

        // diff/dump: map, aux, rxrange, vtx, rxfail, adjrange, beeper, beacon — как в BF, перед # master.
        void dumpTables(bool onlyChanged)
        {
            dumpSerial(onlyChanged);
            const RcConfig& rc = params.rc();
            if (!onlyChanged || !rc.mapIsDefault())
            {
                char m[RcConfig::MAPPABLE + 1];
                rc.formatMap(m, sizeof(m));
                print("\r\n# map\r\nmap %s\r\n", m);
            }
            bool header = false;
            char row[48];
            for (uint8_t i = 0; i < RcConfig::AUX_SLOTS; ++i)
            {
                if (onlyChanged && !rc.aux(i).used()) continue;
                if (!header) print("\r\n# aux\r\n");
                header = true;
                RcConfig::formatAux(i, rc.aux(i), row, sizeof(row));
                print("%s\r\n", row);
            }
            header = false;
            for (uint8_t i = 0; i < RcConfig::STICKS; ++i)
            {
                if (onlyChanged && rc.rangeIsDefault(i)) continue;
                if (!header) print("\r\n# rxrange\r\n");
                header = true;
                print("rxrange %u %u %u\r\n", i, rc.rangeLow(i), rc.rangeHigh(i));
            }
            header = false;
            for (uint8_t i = 0; i < RcConfig::VTX_SLOTS; ++i)
            {
                if (onlyChanged && !rc.vtx(i).used()) continue;
                if (!header) print("\r\n# vtx\r\n");
                header = true;
                RcConfig::formatVtx(i, rc.vtx(i), row, sizeof(row));
                print("%s\r\n", row);
            }
            header = false;
            for (uint8_t i = 0; i < RcConfig::RXFAIL_CHANNELS; ++i)
            {
                if (onlyChanged && rc.rxfailIsDefault(i)) continue;
                if (!header) print("\r\n# rxfail\r\n");
                header = true;
                rc.formatRxfail(i, row, sizeof(row));
                print("%s\r\n", row);
            }
            header = false;
            const AdjRangeTable& adj = params.adjRanges();
            for (uint8_t i = 0; i < AdjRangeTable::SLOTS; ++i)
            {
                if (onlyChanged && !adj.range(i).used()) continue;
                if (!header) print("\r\n# adjrange\r\n");
                header = true;
                char adjRow[64];
                AdjRangeTable::format(i, adj.range(i), adjRow, sizeof(adjRow));
                print("%s\r\n", adjRow);
            }
            dumpLeds(onlyChanged);
            dumpBeeper(PARAM_BEEPER_OFF_FLAGS, "beeper", BEEPER_ALL_MASK, onlyChanged);
            dumpBeeper(PARAM_DSHOT_BEACON_OFF_FLAGS, "beacon", DSHOT_BEACON_ALLOWED, onlyChanged);
            dumpGeozones(onlyChanged);
        }

        // Поле и запретные зоны (своё): в dump без зон — «geozone clear», чтобы перенос затирал старое.
        void dumpGeozones(bool onlyChanged)
        {
            const GeoZoneTable& z = params.zones();
            if (onlyChanged && z.isDefault()) return;
            print("\r\n# geozone\r\ngeozone clear\r\n");
            for (uint8_t i = 0; i < GeoZoneTable::MAX_ZONES; ++i) z.formatZone(i, [this](const char* line) { print("%s\r\n", line); });
        }

        void cmdGeozone(const char* args)
        {
            GeoZoneTable& z = params.zones();
            if (*args == '\0')
            {
                if (z.isDefault()) print("# зон нет: geozone 0 FIELD, затем geozone 0 0 широта долгота … (≥ 3 точек)\r\n");
                for (uint8_t i = 0; i < GeoZoneTable::MAX_ZONES; ++i)
                {
                    z.formatZone(i, [this](const char* line) { print("%s\r\n", line); });
                    if (z.used(i)) print("# зона %u: %s\r\n", i, z.problem(i) ? z.problem(i) : "годится");
                }
                return;
            }
            char error[96];
            if (!z.parse(args, error, sizeof(error)))
            {
                printError("%s", error);
                return;
            }
            dirty = true;
        }

        // Как в BF: diff — только то, что не как по умолчанию.
        void dumpBeeper(ParamId id, const char* what, uint32_t allowed, bool onlyChanged)
        {
            const uint32_t off = static_cast<uint32_t>(params.value(id));
            const uint32_t def = static_cast<uint32_t>(params.defaultValue(id));
            bool header = false;
            for (uint8_t i = 1; i <= BEEPER_CONDITION_COUNT; ++i)
            {
                const uint32_t bit = beeperBit(static_cast<BeeperCondition>(i));
                if (!(bit & allowed) || (onlyChanged && (off & bit) == (def & bit))) continue;
                if (!header) print("\r\n# %s\r\n", what);
                header = true;
                print("%s %s%s\r\n", what, (off & bit) ? "-" : "", beeperConditionName(static_cast<BeeperCondition>(i)));
            }
        }

        void cmdSet(char* args)
        {
            if (*args == '\0')
            {
                for (uint16_t i = 0; i < PARAM_COUNT; ++i) printValue(static_cast<ParamId>(i));
                return;
            }
            char* eq = strchr(args, '=');
            if (!eq)
            {
                printError("set имя = значение");
                return;
            }
            *eq = '\0';
            trimRight(args);
            const char* valueText = skipSpaces(eq + 1);
            const int found = findParam(args);
            if (found < 0)
            {
                printError("нет настройки %s", args);
                noteSkipped(args);
                return;
            }
            const ParamId id = static_cast<ParamId>(found);
            char error[96];
            const PortMap portsBefore = portMap(params);
            if (!params.parse(id, params.activeSlot(id), valueText, error, sizeof(error)))
            {
                printError("%s: %s", paramInfo(id).name, error);
                noteSkipped(paramInfo(id).name);
                return;
            }
            if (paramInfo(id).group == ParamGroup::PORTS && boardPorts.any() &&
                !checkPortMap(portMap(params), boardPorts, error, sizeof(error)))
            {
                setPortMap(params, portsBefore);
                printError("%s: %s", paramInfo(id).name, error);
                noteSkipped(paramInfo(id).name);
                return;
            }
            dirty = true;
            printValue(id);
            const ParamGroup g = paramInfo(id).group;
            if (g == ParamGroup::PID || g == ParamGroup::FILTERS)
            {
                const LoopCheck c = checkLoop(params.tune());
                if (c.gainMarginDb < MIN_GAIN_MARGIN_DB)
                    print("# внимание: запас по усилению %.1f дБ (меньше %.0f) — коптер может раскачиваться\r\n",
                          static_cast<double>(c.gainMarginDb), static_cast<double>(MIN_GAIN_MARGIN_DB));
            }
        }

        void cmdGet(const char* args)
        {
            bool any = false;
            for (uint16_t i = 0; i < PARAM_COUNT; ++i)
            {
                const ParamId id = static_cast<ParamId>(i);
                const ParamInfo& info = paramInfo(id);
                if (*args && !strstr(info.name, args)) continue;
                any = true;
                printValue(id);
                char def[16];
                params.formatDefault(id, def, sizeof(def));
                if (info.type == ParamType::ENUM)
                {
                    print("Допустимо:");
                    for (uint8_t k = 0; k < info.optionCount; ++k) print("%s %s", k ? "," : "", info.options[k]);
                    char origin[48];
                    print("\r\nПо умолчанию: %s%s\r\n", def, defaultOrigin(info, origin, sizeof(origin)));
                }
                else if (info.type == ParamType::STRING)
                {
                    print("Строка до %d символов\r\n", static_cast<int>(info.max));
                }
                else
                {
                    char lo[16], hi[16];
                    CopterParams::formatNumber(info, info.min, lo, sizeof(lo));
                    CopterParams::formatNumber(info, info.max, hi, sizeof(hi));
                    print("Допустимо: %s - %s%s%s\r\n", lo, hi, *info.units ? ", " : "", info.units);
                    char origin[48];
                    print("По умолчанию: %s%s\r\n", def, defaultOrigin(info, origin, sizeof(origin)));
                }
                print("# %s%s\r\n", info.text, scopeNote(info.scope));
            }
            if (!any) printError("нет настройки, содержащей «%s»", args);
        }

        // diff/dump: общие, затем профили; all — все, иначе выбранные.
        void cmdDump(const char* args, bool onlyChanged)
        {
            const bool all = is(args, "all");
            print("# %s%s\r\n\r\n# version\r\n# %s\r\n", onlyChanged ? "diff" : "dump", all ? " all" : "", version);
            dumpTables(onlyChanged);
            print("\r\n# master\r\n");
            emptyNote(dumpScope(ParamScope::MASTER, 0, onlyChanged), onlyChanged);
            const uint8_t pidActive = params.pidProfile(), rateActive = params.rateProfile();
            for (uint8_t n = 0; n < CopterParams::PROFILES; ++n)
            {
                if (!all && n != pidActive) continue;
                print("\r\nprofile %u\r\n\r\n# profile %u\r\n", n, n);
                emptyNote(dumpScope(ParamScope::PID_PROFILE, n, onlyChanged), onlyChanged);
            }
            for (uint8_t n = 0; n < CopterParams::PROFILES; ++n)
            {
                if (!all && n != rateActive) continue;
                print("\r\nrateprofile %u\r\n\r\n# rateprofile %u\r\n", n, n);
                emptyNote(dumpScope(ParamScope::RATE_PROFILE, n, onlyChanged), onlyChanged);
            }
            if (all)
            {
                print("\r\n# выбранные профили\r\nprofile %u\r\nrateprofile %u\r\n", pidActive, rateActive);
            }
            print("\r\n");
        }

        // P65: пустой раздел diff — не «параметров нет», а «всё по умолчанию».
        void emptyNote(uint16_t shown, bool onlyChanged)
        {
            if (onlyChanged && shown == 0) print("# без изменений (всё по умолчанию; dump — все значения)\r\n");
        }

        uint16_t dumpScope(ParamScope scope, uint8_t slot, bool onlyChanged)
        {
            uint16_t shown = 0;
            for (uint16_t i = 0; i < PARAM_COUNT; ++i)
            {
                const ParamId id = static_cast<ParamId>(i);
                if (paramInfo(id).scope != scope) continue;
                if (id == PARAM_BEEPER_OFF_FLAGS || id == PARAM_DSHOT_BEACON_OFF_FLAGS) continue;   // строками beeper / beacon
                if (paramInfo(id).group == ParamGroup::PORTS && boardPorts.any()) continue;          // строками serial
                if (onlyChanged && !changed(id, slot)) continue;
                char value[CopterParams::TEXT_MAX + 1];
                params.format(id, slot, value, sizeof(value));
                print("set %s = %s\r\n", paramInfo(id).name, value);
                ++shown;
            }
            return shown;
        }

        bool changed(ParamId id, uint8_t slot) const
        {
            if (!params.isSet(id, slot)) return false;
            return paramInfo(id).type == ParamType::STRING || params.valueIn(id, slot) != params.defaultValue(id);
        }

        // P63: `serial` — как в BF; без аргументов — все UART платы и USB.
        // Варианты ролей для битов `serial`: Tramp (vtx_protocol) и iBUS (tlm_protocol).
        uint8_t portVariant() const
        {
            uint8_t v = 0;
            if (lroundf(params.value(PARAM_VTX_PROTOCOL)) == 2) v |= PortVariant::TRAMP;   // VtxProtocol::TRAMP
            if (lroundf(params.value(PARAM_TLM_PROTOCOL)) == 1) v |= PortVariant::IBUS;    // TlmProtocol::IBUS
            return v;
        }

        void dumpSerial(bool onlyChanged)
        {
            if (!boardPorts.any()) return;
            const PortMap now = portMap(params), def = portMap(params, true);
            const uint8_t tramp = portVariant();
            bool header = false;
            char row[48];
            for (uint8_t n = 1; n <= MAX_UARTS; ++n)
            {
                if (!boardPorts.exists(n)) continue;
                if (onlyChanged && now.functions(n, tramp) == def.functions(n, tramp)) continue;
                if (!header) print("\r\n# serial\r\n");
                header = true;
                formatSerialLine(now, n, tramp, row, sizeof(row));
                print("%s\r\n", row);
            }
            if (!onlyChanged)
            {
                formatSerialLine(now, SERIAL_VCP_ID, tramp, row, sizeof(row));
                print("%s\r\n", row);
            }
        }

        void cmdSerial(const char* args)
        {
            if (!boardPorts.any())
            {
                printError("на этой сборке порты заданы платой и не меняются");
                noteSkipped("serial");
                return;
            }
            if (*args == '\0')
            {
                dumpSerial(false);
                return;
            }
            PortMap m = portMap(params);
            SerialLineResult r;
            char error[96];
            if (!parseSerialLine(args, boardPorts, m, r, error, sizeof(error)))
            {
                printError("%s", error);
                noteSkipped("serial");
                return;
            }
            if (r.ignored)
            {
                char where[8];
                if (r.uart == SERIAL_VCP_ID) snprintf(where, sizeof(where), "USB");
                else snprintf(where, sizeof(where), "UART%u", r.uart);
                print("# serial %s: функций 0x%lx у нас нет (FrSky, MAVLink, софт-телеметрия…) — пропущено\r\n", where,
                      static_cast<unsigned long>(r.ignored));
            }
            if (r.uart == SERIAL_VCP_ID) return;
            if (r.ibus >= 0 && lroundf(params.value(PARAM_TLM_PROTOCOL)) != r.ibus)
            {
                params.setValue(PARAM_TLM_PROTOCOL, 0, r.ibus);   // бит 4096 — iBUS, 32 — SmartPort
                dirty = true;
            }
            if (!(m == portMap(params)))
            {
                setPortMap(params, m);
                dirty = true;
                if (!batchOpen) print("# UART%u: после save и перезагрузки\r\n", r.uart);
            }
        }

        void cmdProfile(const char* args, bool rates)
        {
            const char* what = rates ? "rateprofile" : "profile";
            if (*args)
            {
                char* end = nullptr;
                const long n = strtol(args, &end, 10);
                const bool ok = end != args && *skipSpaces(end) == '\0' && n >= 0 &&
                                (rates ? params.selectRateProfile(static_cast<uint8_t>(n))
                                       : params.selectPidProfile(static_cast<uint8_t>(n)));
                if (!ok)
                {
                    printError("%s 0-%u", what, CopterParams::PROFILES - 1);
                    return;
                }
                dirty = true;
                ctl.applyProfile(params.tune());   // сразу, на ходу
            }
            const uint8_t n = rates ? params.rateProfile() : params.pidProfile();
            const char* name = params.text(rates ? PARAM_RATEPROFILE_NAME : PARAM_PROFILE_NAME, n);
            print("%s %u%s%s\r\n", what, n, *name ? " # " : "", name);
        }

        void cmdSave()
        {
            if (batchOpen)   // diff BF: save внутри batch — сводка до выхода, хвост вставки — не клавиши
            {
                batch("end");
                pastedTail = true;
            }
            const SaveResult r = saveAndApply();
            if (r == SaveResult::NO_STORE) printError("некуда сохранить — настройка работает до перезагрузки");
            else if (r == SaveResult::FLASH_FULL) printError("флеш настроек переполнен — не сохранено");
            else print("Сохранено, настройка пересчитана.\r\n");
            leave();
        }

        void cmdDefaults(const char* args)
        {
            // diff из BF начинается с defaults nosave: описание коптера (у BF его нет) — не трогаем
            if (batchOpen) params.resetAllExcept(ParamGroup::COPTER);
            else params.resetAll();
            dirty = true;
            if (is(args, "nosave"))
            {
                print("Всё по умолчанию (не сохранено: save — сохранить).\r\n");
                return;
            }
            print("Всё по умолчанию.\r\n");
            cmdSave();
        }

        void cmdExit()
        {
            if (dirty)
            {
                revert();
                print("Несохранённые изменения отменены.\r\n");
            }
            leave();
        }

        void leave()
        {
            open = false;
            dirty = false;
            print("Выход из CLI.\r\n");
        }

        // Новая настройка контроллеру — как после перезагрузки (только без
        // ARM): сменилось описание коптера — модель заново.
        void apply()
        {
            if (ctl.isArmed()) return;
            params.updateModel();
            CopterSettings s = ctl.getSettings();
            params.applyTo(s);
            ctl.configure(params.tune(), s);
            dirty = false;
            port.settingsApplied();
        }

        // melody — «послушать» beeper_melody; melody stop — замолчать.
        void cmdMelody(const char* args)
        {
            const bool start = !(args && is(args, "stop"));
            if (!previewMelody(start))
            {
                printError("%s", ctl.isArmed() ? "только без ARM" : "пищалки нет");
                return;
            }
            print(start ? "melody: %s\r\n" : "melody: stop\r\n", params.text(PARAM_BEEPER_MELODY, 0));
        }

        void printValue(ParamId id)
        {
            char value[CopterParams::TEXT_MAX + 1];
            params.format(id, params.activeSlot(id), value, sizeof(value));
            print("%s = %s\r\n", paramInfo(id).name, value);
        }

        const char* defaultOrigin(const ParamInfo& info, char* buf, size_t size) const
        {
            switch (info.from)
            {
                case ParamDefault::TUNE:
                    return params.source() == TuneSource::BETAFLIGHT ? " (Betaflight 4.5)" : " (из модели коптера)";
                case ParamDefault::BUILD:
                    snprintf(buf, size, " (из сборки %s)", params.buildSpec().id);
                    return buf;
                case ParamDefault::BATTERY:
                    snprintf(buf, size, " (для %s)", chemistryName(params.chemistry()));
                    return buf;
                case ParamDefault::TABLE:
                default: return "";
            }
        }

        static const char* scopeNote(ParamScope s)
        {
            switch (s)
            {
                case ParamScope::PID_PROFILE: return " [PID-профиль]";
                case ParamScope::RATE_PROFILE: return " [профиль расходов]";
                case ParamScope::MASTER:
                default: return "";
            }
        }

        void print(const char* fmt, ...)
        {
            char buf[192];
            va_list ap;
            va_start(ap, fmt);
            vsnprintf(buf, sizeof(buf), fmt, ap);
            va_end(ap);
            port.write(buf);
        }

        // batch start — начало вставки (diff BF); batch end — сводка.
        void batch(const char* args)
        {
            if (is(args, "start"))
            {
                batchOpen = true;
                batchApplied = 0;
                skippedCount = 0;
                skipped[0] = '\0';
                return;
            }
            if (!is(args, "end") || !batchOpen) return;
            batchOpen = false;
            print("# вставлено: применено %u строк", batchApplied);
            if (skippedCount == 0)
            {
                print(", всё понято\r\n");
                return;
            }
            print("; не перенесено %u: %s\r\n", skippedCount, skipped);
        }

        // Что не перенесено: без повторов, сколько влезет.
        void noteSkipped(const char* what)
        {
            if (!batchOpen || !what || !*what) return;
            char word[40];
            snprintf(word, sizeof(word), "%s", what);
            const size_t wl = strlen(word);
            for (const char* p = skipped; (p = strstr(p, word)) != nullptr; p += wl)
            {
                const bool startOk = p == skipped || p[-1] == ' ';
                const bool endOk = p[wl] == '\0' || p[wl] == ',';
                if (startOk && endOk) return;   // уже есть
            }
            ++skippedCount;
            const size_t len = strlen(skipped);
            if (len + wl + 3 < sizeof(skipped)) snprintf(skipped + len, sizeof(skipped) - len, "%s%s", len ? ", " : "", word);
            else if (len + 5 < sizeof(skipped) && strcmp(skipped + len - 3, "...") != 0) strcat(skipped, ", ...");
        }

        // Команды BF про железо: у нас это заголовок платы, а не настройки.
        static bool isBfHardware(const char* cmd)
        {
            static const char* const LIST[] = { "board_name", "manufacturer_id", "mcu_id", "signature", "resource", "timer",
                                                "dma", "feature", "mixer", "mmix", "smix",
                                                "vtxtable", "servo", "dshot_prog" };
            for (const char* name : LIST)
            {
                if (is(cmd, name)) return true;
            }
            return false;
        }

        void printError(const char* fmt, ...)
        {
            ++errorCount;
            char buf[160];
            va_list ap;
            va_start(ap, fmt);
            vsnprintf(buf, sizeof(buf), fmt, ap);
            va_end(ap);
            print("###ОШИБКА: %s###\r\n", buf);
        }

        static bool is(const char* a, const char* b)
        {
            while (*a && *b && tolower(static_cast<unsigned char>(*a)) == *b)
            {
                ++a;
                ++b;
            }
            return *a == '\0' && *b == '\0';
        }

        static char* skipSpaces(char* s)
        {
            while (*s == ' ' || *s == '\t') ++s;
            return s;
        }

        static void trimRight(char* s)
        {
            size_t n = strlen(s);
            while (n > 0 && isspace(static_cast<unsigned char>(s[n - 1]))) s[--n] = '\0';
        }

        CopterParams& params;
        CopterController& ctl;
        CliPort& port;
        KeyValueStore* kv = nullptr;

        static const uint8_t* fetchBuiltin(void* ctx, uint16_t chunk, uint16_t* length)
        {
            const MotorTrackInfo* t = static_cast<const MotorTrackInfo*>(ctx);
            if (chunk != 0) return nullptr;
            *length = t->size;
            return t->data;
        }
        static const uint8_t* fetchCustom(void* ctx, uint16_t chunk, uint16_t* length)
        {
            CopterCli* self = static_cast<CopterCli*>(ctx);
            if (!self->kv) return nullptr;
            char key[8];
            snprintf(key, sizeof(key), "t%u", chunk);
            size_t len = 0;
            const uint8_t* p = self->kv->get(TRACK_SPACE, key, &len);
            *length = static_cast<uint16_t>(len);
            return p;
        }
        IEscCommands* esc = nullptr;
        cam::Camera* camera = nullptr;
        BoardUarts boardPorts;
        const char* version = "OpenPlane copter";
        bool open = false;
        bool dirty = false;
        bool batchOpen = false;
        bool pastedTail = false;
        uint16_t errorCount = 0, batchApplied = 0, skippedCount = 0;
        char skipped[320] = {};
        bool overflow = false;
        bool lastWasCr = false;
        bool hostLine = false;   // внутри строки приложения после STX
        char line[LINE_MAX] = {};
        size_t lineLength = 0;
    };
}
