#!/usr/bin/env python3
"""Проверка SITL самолёта (env sitl-plane, src/sitl_plane/main.cpp) скриптом.

Подключается по TCP как Studio и гоняет сценарии без человека:

  --flight     репетиция начала первого полёта (P71): ARM в STABILIZE, разбег,
               взлёт, разворот, «пульт выключен» → failsafe;
  --takeoff    автовзлёт (SwC на AUTO_TAKEOFF): проверка → хвост вверх → разбег →
               отрыв → набор до TAKEOFF_SAFE_ALTITUDE_M, курс ±10°;
  --ground-yaw полный руль направления на разбеге ~5 м/с — разворот ≥ 30 °/с;
  --tail       ручка на себя на земле — хвост не уходит в полосу;
  --crash      бочка у земли после броска — авария, «sim reset» — снова на полосе.

Без ключей — все сценарии. Перед каждым SITL сам делает наземную калибровку
шасси (хвостовое колесо), сценарий её ждёт.

    pio run -e sitl-plane
    python tools/sitl_plane_check.py .pio/build/sitl-plane/program.exe [--takeoff ...]

Настройки — те, с которыми собран exe (Config.h копии). Код выхода 0 — всё
прошло; иначе — что именно не так. Калибровки — во временном файле.
"""

import json
import math
import os
import socket
import subprocess
import sys
import tempfile
import time

PORT = 5799
SWC_MANUAL, SWC_STABILIZE, SWC_TAKEOFF = 1000, 1500, 2000
PARK_PITCH_DEG = 10.0   # PlaneSim::parkPitch


class Sim:
    def __init__(self, exe):
        self.eeprom = os.path.join(tempfile.mkdtemp(prefix="sitl-plane-"), "eeprom.bin")
        self.proc = subprocess.Popen([os.path.abspath(exe), "--port", str(PORT), "--eeprom", self.eeprom],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.time() + 15
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", PORT), timeout=1)
                break
            except OSError:
                if time.time() > deadline or self.proc.poll() is not None:
                    raise SystemExit("симулятор не открыл порт %d" % PORT)
                time.sleep(0.2)
        self.sock.settimeout(0.02)
        self.buf = b""
        self.frame = {}
        self.log = []
        # SwC посередине, газ вниз, ARM выключен
        self.ch = [1500, 1500, 1000, 1500, 1000, 1000, SWC_STABILIZE, 1000, 1500, 1500]
        self.radio = True
        self.live = {}
        self.next_live = 0.0

    def run(self, seconds, each=None):
        end = time.time() + seconds
        while time.time() < end:
            if self.radio:
                self.sock.sendall(("\x02sim rc " + ",".join(map(str, self.ch)) + "\n").encode())
            if time.time() >= self.next_live:   # живые кадры прошивки: её углы
                self.next_live = time.time() + 1.0
                self.sock.sendall(b"\x02live\n")
            try:
                self.buf += self.sock.recv(65536)
            except socket.timeout:
                pass
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip()
                if text.startswith("@sim "):
                    self.frame = json.loads(text[5:])
                    if each and each(self.frame):
                        return True
                elif text.startswith("@live "):
                    try:
                        self.live = json.loads(text[6:])
                    except ValueError:
                        pass
                elif text and not text.startswith("@"):
                    self.log.append(text)
            time.sleep(0.02)
        return False

    def command(self, text):
        self.sock.sendall(("\x02" + text + "\n").encode())

    def logged(self, part):
        return any(part in line for line in self.log)

    def wait_ground_calibration(self):
        """Хвостовое колесо: SITL калибрует шасси сам — дождаться (ARM до этого запрещён)."""
        self.run(2)
        if self.frame.get("gear") != "tail":
            return True
        deadline = time.time() + 25
        while time.time() < deadline:
            if self.logged("Калибровка самолёта сохранена"):
                self.run(6.5)   # сигнал «сохранено» — 2 × SIGNAL_PERIOD_MS: пока звучит, ARM нельзя
                return True
            if self.logged("Калибровка самолёта: ОШИБКА"):
                return False
            self.run(0.5)
        return False

    def height(self):
        return -self.frame["pos"][2]

    def attitude(self):
        """Крен, тангаж, курс модели, градусы."""
        w, x, y, z = self.frame["q"]
        roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        return roll, pitch, yaw

    def true_roll(self):
        return self.attitude()[0]

    def firmware_roll(self):
        att = self.live.get("att")
        return att[0] if att else float("nan")

    def close(self):
        self.proc.kill()
        self.proc.wait()


def angle_diff(a, b):
    return (a - b + 540.0) % 360.0 - 180.0


class Checker:
    def __init__(self):
        self.problems = []
        self.sim = None

    def check(self, ok, what):
        f = self.sim.frame if self.sim else {}
        state = "t=%.1f %s h=%.1f м скорость %.1f м/с" % (f.get("t", 0), f.get("mode"), -f.get("pos", [0, 0, 0])[2], f.get("as", 0))
        print(("ok   " if ok else "FAIL ") + what + " — " + state)
        if not ok:
            self.problems.append(what)
        return ok

    def arm(self, swc):
        sim = self.sim
        if sim.ch[6] != swc:
            sim.ch[6] = swc
            sim.run(3)   # смена режима — кивок рулями; пока звучит, ARM нельзя
        sim.ch[4] = 2000
        sim.run(1.5)
        if not self.check(sim.frame.get("arm"), "ARM (%s)" % sim.frame.get("mode")):
            print("\n".join(l for l in sim.log if "ARM" in l or "Калибровка" in l)[-800:])
            return False
        return True


def scenario_flight(c):
    sim = c.sim
    c.check(sim.frame.get("veh") == "plane" and sim.frame.get("gnd"), "самолёт стоит на полосе, кадры @sim идут")
    if not c.arm(SWC_STABILIZE):
        return
    sim.ch[2] = 2000
    sim.run(5)
    sim.ch[1] = 1650   # руль высоты на себя
    sim.run(3)
    sim.ch[1] = 1500
    sim.run(6)
    c.check(not sim.frame["gnd"] and sim.height() > 5, "взлетел и набирает высоту")
    sim.ch[0] = 1750   # крен вправо
    sim.run(2)
    worst = 0.0
    for _ in range(6):   # прошивка должна видеть настоящий крен и в установившемся развороте
        sim.run(0.25)
        worst = max(worst, abs(sim.firmware_roll() - sim.true_roll()))
    c.check(worst < 10, "прошивка видит крен в развороте (расхождение %.0f°, истинный %.0f°)" % (worst, sim.true_roll()))
    sim.ch[0] = 1500
    sim.run(3)
    c.check(not sim.frame["gnd"] and sim.height() > 3, "разворот без потери высоты до земли")
    sim.radio = False  # пульт выключен
    sim.run(5)
    c.check(str(sim.frame.get("mode", "")).startswith("FAILSAFE"), "пульт выключен — failsafe")
    c.check(sim.frame.get("arm") and not sim.frame.get("rc"), "в failsafe борт не разоружается сам")


def scenario_takeoff(c, safe_altitude):
    sim = c.sim
    if not c.arm(SWC_TAKEOFF):
        return
    start_yaw = sim.attitude()[2]
    start_h = sim.height()
    sim.ch[2] = 2000
    worst_yaw = [0.0]
    lowest_pitch = [90.0]

    def watch(f):
        roll, pitch, yaw = sim.attitude()
        if f.get("gnd"):
            lowest_pitch[0] = min(lowest_pitch[0], pitch)
        if f.get("as", 0) > 3:
            worst_yaw[0] = max(worst_yaw[0], abs(angle_diff(yaw, start_yaw)))
        return sim.logged("набор окончен") or "crash" in f

    sim.run(60, watch)
    steps = ["проверка пройдена", "хвост поднят", "скорость — отрыв", "набор высоты", "набор окончен"]
    seen = [s for s in steps if sim.logged(s)]
    c.check(seen == steps, "автовзлёт по шагам: " + " → ".join(seen))
    c.check("crash" not in sim.frame, "без аварии" + (": " + sim.frame.get("crash", "") if "crash" in sim.frame else ""))
    c.check(sim.height() - start_h >= safe_altitude - 1, "высота %.0f м ≥ TAKEOFF_SAFE_ALTITUDE_M (%.0f)" % (sim.height() - start_h, safe_altitude))
    c.check(worst_yaw[0] <= 10, "курс на разбеге и наборе ±10° (ушёл на %.1f°)" % worst_yaw[0])
    c.check(lowest_pitch[0] > -4, "винт не коснулся полосы (тангаж на земле ≥ %.1f°)" % lowest_pitch[0])
    if seen != steps:
        print("\n".join(l for l in sim.log if "Автовзлёт" in l or "ARM" in l)[-1200:])


def scenario_ground_yaw(c):
    sim = c.sim
    if not c.arm(SWC_MANUAL):
        return
    sim.ch[2] = 1400
    if not c.check(sim.run(10, lambda f: f.get("as", 0) >= 5), "разбег до 5 м/с"):
        return
    sim.ch[2] = 1150
    sim.ch[3] = 2000   # руль направления вправо до упора
    sim.run(0.4)
    yaw0, t0 = sim.attitude()[2], sim.frame["t"]
    sim.run(0.6)
    rate = angle_diff(sim.attitude()[2], yaw0) / max(sim.frame["t"] - t0, 1e-3)
    c.check(sim.frame.get("gnd"), "всё ещё на колёсах")
    c.check(rate >= 30, "разворот на земле %.0f °/с (полный руль вправо, ≥ 30)" % rate)


def scenario_tail(c):
    sim = c.sim
    if not c.arm(SWC_MANUAL):
        return
    sim.ch[2] = 1500
    if not c.check(sim.run(10, lambda f: f.get("as", 0) >= 6), "разбег до 6 м/с"):
        return
    sim.ch[2] = 1000
    sim.ch[1] = 1000   # ручка на себя до упора (CH2 = 2000 — от себя)
    highest = [-90.0]

    def watch(f):
        if f.get("gnd"):
            highest[0] = max(highest[0], sim.attitude()[1])
        return False

    sim.run(2.5, watch)
    c.check(highest[0] <= PARK_PITCH_DEG + 0.5, "ручка на себя на земле: нос не выше стоянки (%.1f° ≤ %.0f°)" % (highest[0], PARK_PITCH_DEG))


def scenario_crash(c):
    sim = c.sim
    if not c.arm(SWC_MANUAL):
        return
    sim.ch[2] = 1600
    sim.command("sim launch")
    sim.run(0.6)
    sim.ch[0] = 2000   # элероны до упора у самой земли
    crashed = sim.run(5, lambda f: "crash" in f)
    c.check(crashed, "бочка у земли — авария: %s %s" % (sim.frame.get("crash", "нет"), sim.frame.get("crashv", "")))
    if not crashed:
        return
    pos = sim.frame["pos"]
    sim.run(1)
    c.check(sim.frame["pos"] == pos and sim.frame.get("gnd"), "разбитый самолёт стоит, где упал")
    c.check(sim.logged("SITL: авария"), "в консоли — строка об аварии")
    sim.ch[0] = 1500
    sim.ch[2] = 1000
    sim.ch[4] = 1000
    sim.run(0.5)
    sim.command("sim reset")
    sim.run(1)
    c.check("crash" not in sim.frame and sim.frame.get("gnd") and math.hypot(*sim.frame["pos"][:2]) < 0.5,
            "«sim reset» — снова на полосе (%s)" % sim.frame.get("pos"))


SCENARIOS = [("--flight", scenario_flight), ("--takeoff", None), ("--ground-yaw", scenario_ground_yaw),
             ("--tail", scenario_tail), ("--crash", scenario_crash)]


def safe_altitude_from_config(exe):
    """TAKEOFF_SAFE_ALTITUDE_M из Config.h исходников, с которыми собран exe."""
    here = os.path.dirname(os.path.abspath(exe))
    for _ in range(5):
        path = os.path.join(here, "include", "config", "Config.h")
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                for line in f:
                    if "TAKEOFF_SAFE_ALTITUDE_M =" in line:
                        return float(line.split("=")[1].split(";")[0].strip().rstrip("f"))
        here = os.path.dirname(here)
    return 30.0


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flags = [a for a in sys.argv[1:] if a.startswith("--")]
    if len(args) < 1 or any(f not in dict(SCENARIOS) for f in flags):
        raise SystemExit(__doc__)
    exe = args[0]
    safe_altitude = safe_altitude_from_config(exe)
    c = Checker()
    for flag, fn in SCENARIOS:
        if flags and flag not in flags:
            continue
        print("== " + flag[2:])
        c.sim = Sim(exe)
        try:
            if c.check(c.sim.wait_ground_calibration(), "калибровка шасси сделана моделью"):
                if fn is None:
                    scenario_takeoff(c, safe_altitude)
                else:
                    fn(c)
        finally:
            c.sim.close()
    print("ИТОГ: " + ("всё прошло" if not c.problems else "не прошло: " + "; ".join(c.problems)))
    return 1 if c.problems else 0


if __name__ == "__main__":
    sys.exit(main())
