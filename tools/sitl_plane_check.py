#!/usr/bin/env python3
"""Проверка SITL самолёта (env sitl-plane, src/sitl_plane/main.cpp) скриптом.

Репетиция начала первого полёта (P71) без человека: запустить симулятор,
подключиться по TCP как Studio, ARM в среднем положении SwC (по умолчанию
STABILIZE), разбег на полном газу, взлёт, набор, разворот, затем
«выключить пульт» — прошивка должна уйти в failsafe (RTH или планирование —
как настроено) и не упасть первые секунды.

    pio run -e sitl-plane
    python tools/sitl_plane_check.py .pio/build/sitl-plane/program.exe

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
        self.ch = [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1000, 1500, 1500]
        self.radio = True
        self.live = {}
        self.next_live = 0.0

    def run(self, seconds):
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
                elif text.startswith("@live "):
                    try:
                        self.live = json.loads(text[6:])
                    except ValueError:
                        pass
                elif text and not text.startswith("@"):
                    self.log.append(text)
            time.sleep(0.02)

    def height(self):
        return -self.frame["pos"][2]

    def true_roll(self):
        w, x, y, z = self.frame["q"]
        return math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))

    def firmware_roll(self):
        att = self.live.get("att")
        return att[0] if att else float("nan")

    def close(self):
        self.proc.kill()
        self.proc.wait()


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    sim = Sim(sys.argv[1])
    problems = []

    def check(ok, what):
        f = sim.frame
        state = "t=%.1f %s h=%.1f м скорость %.1f м/с" % (f.get("t", 0), f.get("mode"), -f.get("pos", [0, 0, 0])[2], f.get("as", 0))
        print(("ok   " if ok else "FAIL ") + what + " — " + state)
        if not ok:
            problems.append(what)
        return ok

    try:
        sim.run(3)
        check(sim.frame.get("veh") == "plane" and sim.frame.get("gnd"), "самолёт стоит на полосе, кадры @sim идут")
        sim.ch[4] = 2000
        sim.run(1.5)
        if not check(sim.frame.get("arm"), "ARM"):
            print("\n".join(l for l in sim.log if "ARM" in l)[-800:])
            return 1
        sim.ch[2] = 2000
        sim.run(5)
        sim.ch[1] = 1650   # руль высоты на себя
        sim.run(3)
        sim.ch[1] = 1500
        sim.run(6)
        check(not sim.frame["gnd"] and sim.height() > 5, "взлетел и набирает высоту")
        sim.ch[0] = 1750   # крен вправо
        sim.run(2)
        worst = 0.0
        for _ in range(6):   # прошивка должна видеть настоящий крен и в установившемся развороте
            sim.run(0.25)
            worst = max(worst, abs(sim.firmware_roll() - sim.true_roll()))
        check(worst < 10, "прошивка видит крен в развороте (расхождение %.0f°, истинный %.0f°)" % (worst, sim.true_roll()))
        sim.ch[0] = 1500
        sim.run(3)
        check(not sim.frame["gnd"] and sim.height() > 3, "разворот без потери высоты до земли")
        sim.radio = False  # пульт выключен
        sim.run(5)
        check(str(sim.frame.get("mode", "")).startswith("FAILSAFE"), "пульт выключен — failsafe")
        check(sim.frame.get("arm") and not sim.frame.get("rc"), "в failsafe борт не разоружается сам")
    finally:
        sim.close()
    print("ИТОГ: " + ("всё прошло" if not problems else "не прошло: " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
