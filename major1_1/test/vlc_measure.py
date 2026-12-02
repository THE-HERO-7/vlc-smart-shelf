#!/usr/bin/env python3
"""
vlc_live_viz.py - live visualiser for the VLC tag (Nano 33 BLE) -> gateway (ESP32-S3) link.

Works with the firmware AS-IS. It only listens to the text both boards already print:

  Nano  (main.cpp, 115200 baud)
      "TX item 0x1 LIFTED" / "TX item 0x1 RETURNED"   -> one burst = REPEATS frames
      "TEST START", "TEST DONE bursts=20 repeats=4"
  ESP32 (main.c, ESP-IDF log, 115200 baud)
      "I (1234) VLC_RX: item 0x0001 LIFTED | frames ok=8 bad=1"
      "W (1234) VLC_RX: bad frame: <reason>"

What you see:
  * Timeline   - TX bursts (Nano row) and RX events / bad frames (ESP32 row), with
                 a line joining each TX burst to the RX event that matched it.
  * Waveform   - the Manchester chip stream of the last packet, rebuilt exactly
                 like vlc_frame.h builds it (preamble / sync / ID / status / CRC / stop).
  * Counters   - frames sent, frames decoded OK, bad frames, missed events.
  * Latency    - Nano "TX" print -> ESP32 "item" log, per matched event.
  * Log        - the last raw lines from both boards.

Install:   pip install pyserial matplotlib
Run:
  python vlc_live_viz.py --esp COM5 --nano COM6          # both boards (Windows)
  python vlc_live_viz.py --esp /dev/ttyACM0 --nano /dev/ttyACM1 --start
  python vlc_live_viz.py --esp COM5                       # ESP32 only (e.g. SELFTEST_TX=1)
  python vlc_live_viz.py --demo                           # no hardware, simulated traffic
  python vlc_live_viz.py --list                           # show serial ports

Keys in the window:  g = send 'g' to the Nano (TEST_MODE 1 run)   c = clear   q = quit
Close the Arduino / PlatformIO serial monitors first - only one program can own a port.
"""
import argparse
import csv
import queue
import random
import re
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec

# ---------------------------------------------------------------- frame (mirror of vlc_frame.h)
VLC_CHIP_US = 500
VLC_SYNC_BYTE = 0x2D
REPEATS_DEFAULT = 4           # main.cpp REPEATS
MATCH_WINDOW_S = 1.5          # same as the ESP32 de-dup window


def vlc_crc8(data):
    crc = 0
    for d in data:
        crc ^= d
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def vlc_build_bits(item_id, status):
    body = [(item_id >> 8) & 0xFF, item_id & 0xFF, status & 0xFF]
    frame_bytes = [0xAA, 0xAA, VLC_SYNC_BYTE] + body + [vlc_crc8(body)]
    bits = [(b >> s) & 1 for b in frame_bytes for s in range(7, -1, -1)]
    bits.append(0)  # stop bit
    return bits, frame_bytes


def bits_to_chips(bits):
    chips = []
    for b in bits:
        chips += [1, 0] if b else [0, 1]
    return chips


# ---------------------------------------------------------------- line parsing
ANSI = re.compile(r"\x1b\[[0-9;]*m")
RE_NANO_TX = re.compile(r"TX item 0x([0-9A-Fa-f]+)\s+(LIFTED|RETURNED)")
RE_NANO_START = re.compile(r"TEST START")
RE_NANO_DONE = re.compile(r"TEST DONE bursts=(\d+) repeats=(\d+)")
RE_ESP_ITEM = re.compile(r"item 0x([0-9A-Fa-f]+)\s+(LIFTED|RETURNED)\s*\|\s*frames ok=(\d+) bad=(\d+)")
RE_ESP_BAD = re.compile(r"bad frame:\s*(.+)$")
RE_ESP_BADF = re.compile(r"(?:^|\s)F,\d+,BAD,([A-Z_]+)")   # v2 gateway firmware
RE_ESP_READY = re.compile(r"VLC gateway ready|SELFTEST")


@dataclass
class TxBurst:
    t: float
    item: int
    status: int
    matched: Optional[float] = None   # latency in s


@dataclass
class RxEvent:
    t: float
    item: int
    status: int
    ok: int
    bad: int
    matched: bool = False


@dataclass
class State:
    t0: float = field(default_factory=time.time)
    repeats: int = REPEATS_DEFAULT
    tx: list = field(default_factory=list)
    rx: list = field(default_factory=list)
    bad: list = field(default_factory=list)          # (t, reason)
    esp_ok: int = 0                                  # last frames ok= seen
    esp_bad_cnt: int = 0                             # last bad= seen
    esp_ok_base: int = 0                             # counters at last clear
    esp_bad_base: int = 0
    last_packet: Optional[tuple] = None              # (item, status, source)
    log: deque = field(default_factory=lambda: deque(maxlen=14))
    test_info: str = ""
    lock: threading.Lock = field(default_factory=threading.Lock)

    def rel(self, t):
        return t - self.t0


def handle_line(st: State, src: str, t: float, raw: str, writer=None):
    line = ANSI.sub("", raw).strip()
    if not line:
        return
    if writer:
        writer.writerow([f"{t:.6f}", src, line])
    with st.lock:
        st.log.append(f"{st.rel(t):7.2f}s {src:4s} {line[:90]}")
        if src == "NANO":
            m = RE_NANO_TX.search(line)
            if m:
                item, status = int(m.group(1), 16), 1 if m.group(2) == "LIFTED" else 0
                st.tx.append(TxBurst(t, item, status))
                st.last_packet = (item, status, "TX")
                return
            m = RE_NANO_DONE.search(line)
            if m:
                st.repeats = int(m.group(2))
                st.test_info = f"Nano: TEST DONE, {m.group(1)} bursts x {m.group(2)} repeats"
                return
            if RE_NANO_START.search(line):
                st.test_info = "Nano: TEST running..."
        else:
            m = RE_ESP_ITEM.search(line)
            if m:
                item = int(m.group(1), 16)
                status = 1 if m.group(2) == "LIFTED" else 0
                ok, bad = int(m.group(3)), int(m.group(4))
                if ok < st.esp_ok:            # ESP32 rebooted: counters restarted
                    st.esp_ok_base = st.esp_bad_base = 0
                st.esp_ok, st.esp_bad_cnt = ok, bad
                ev = RxEvent(t, item, status, ok, bad)
                # match the newest unmatched TX burst with the same item/status inside the window
                for b in reversed(st.tx):
                    if t - b.t > MATCH_WINDOW_S:
                        break
                    if b.matched is None and b.item == item and b.status == status and b.t <= t:
                        b.matched = t - b.t
                        ev.matched = True
                        break
                st.rx.append(ev)
                st.last_packet = (item, status, "RX")
                return
            m = RE_ESP_BAD.search(line) or RE_ESP_BADF.search(line)
            if m:
                st.bad.append((t, m.group(1)))
                return


def clear_state(st: State):
    with st.lock:
        st.tx.clear(); st.rx.clear(); st.bad.clear(); st.log.clear()
        st.esp_ok_base, st.esp_bad_base = st.esp_ok, st.esp_bad_cnt
        st.t0 = time.time()
        st.test_info = ""


# ---------------------------------------------------------------- serial readers
def serial_reader(port, baud, src, q, stop, holder):
    import serial  # imported here so --demo works without pyserial
    while not stop.is_set():
        try:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = port, baud, 0.1
            ser.dtr = (src == "NANO")      # Nano (native USB) needs DTR; the ESP32 UART must not get it
            ser.rts = False
            ser.open()
            with ser:
                holder[src] = ser
                q.put((src, time.time(), f"[viz] connected to {port}"))
                buf = b""
                while not stop.is_set():
                    chunk = ser.read(256)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        ln, buf = buf.split(b"\n", 1)
                        q.put((src, time.time(), ln.decode("utf-8", "replace")))
        except Exception as e:  # unplugged / busy port: retry
            holder.pop(src, None)
            q.put((src, time.time(), f"[viz] {port}: {e} (retrying)"))
            stop.wait(2.0)


def auto_ports():
    """Guess the ports from USB IDs: Arduino (0x2341) = Nano, CP210x/CH340/FTDI/Espressif = ESP32."""
    from serial.tools import list_ports
    esp = nano = None
    for p in list_ports.comports():
        if p.vid == 0x2341:
            nano = nano or p.device
        elif p.vid in (0x10C4, 0x1A86, 0x0403, 0x303A):
            esp = esp or p.device
    print(f"auto-detected: ESP32={esp}  Nano={nano}")
    return esp, nano


def demo_source(q, stop, holder, loss=0.1, bad_rate=0.08):
    """Simulates both boards running TEST_MODE 1 (Nano) and the real gateway (ESP32)."""
    ok = bad = 0
    status = 1
    holder["NANO"] = "demo"
    q.put(("ESP", time.time(), "I (310) VLC_RX: VLC gateway ready on GPIO5"))
    q.put(("NANO", time.time(), "TEST START"))
    burst = 0
    while not stop.is_set():
        name = "LIFTED" if status else "RETURNED"
        q.put(("NANO", time.time(), f"TX item 0x1 {name}"))
        logged = False
        for r in range(REPEATS_DEFAULT):
            stop.wait(0.057)                         # one frame on air
            ms = int((time.time() % 1000) * 1000)
            x = random.random()
            if x < bad_rate:
                bad += 1
                why = random.choice(["timing", "sync or CRC failed", "invalid Manchester pair"])
                q.put(("ESP", time.time(), f"W ({ms}) VLC_RX: bad frame: {why}"))
            elif x < bad_rate + loss:
                pass                                 # frame missed entirely
            else:
                ok += 1
                if not logged:
                    q.put(("ESP", time.time(),
                           f"I ({ms}) VLC_RX: item 0x0001 {name} | frames ok={ok} bad={bad}"))
                    logged = True
            if r < REPEATS_DEFAULT - 1:
                stop.wait(random.uniform(0.03, 0.12))
        status ^= 1
        burst += 1
        if burst % 20 == 0:
            q.put(("NANO", time.time(), f"TEST DONE bursts=20 repeats={REPEATS_DEFAULT}"))
            stop.wait(1.0)
            q.put(("NANO", time.time(), "TEST START"))
        stop.wait(0.6)


# ---------------------------------------------------------------- plotting
C_TX, C_RX, C_BAD, C_LINK = "#2b7bba", "#2e9e5b", "#d64545", "#999999"
SEG_COLORS = ["#dfe9f5", "#dfe9f5", "#fde8c8", "#e3f3e3", "#e3f3e3", "#f3e3f3", "#f5dfdf"]
SEG_NAMES = ["PREAMBLE", "PREAMBLE","SYNC", "ID_H", "ID_L", "STATUS", "CRC8"]


def build_figure():
    fig = plt.figure(figsize=(14, 8.5))
    fig.canvas.manager.set_window_title("VLC link - live")
    gs = GridSpec(3, 3, figure=fig, height_ratios=[1.1, 1.0, 1.2], hspace=0.55, wspace=0.3)
    ax_tl = fig.add_subplot(gs[0, :])
    ax_wf = fig.add_subplot(gs[1, :])
    ax_cnt = fig.add_subplot(gs[2, 0])
    ax_lat = fig.add_subplot(gs[2, 1])
    ax_log = fig.add_subplot(gs[2, 2])
    return fig, ax_tl, ax_wf, ax_cnt, ax_lat, ax_log


def draw_timeline(ax, st, now, window):
    ax.clear()
    t_now = st.rel(now)
    lo = max(0.0, t_now - window)
    ax.set_xlim(lo, max(window, t_now) + 0.5)
    ax.set_ylim(-0.6, 1.6)
    ax.set_yticks([1, 0], ["Nano TX", "ESP32 RX"])
    ax.set_xlabel("time since start (s)")
    ax.set_title("Packets on air: TX bursts -> decoded events  (^ LIFTED, v RETURNED, x bad frame)",
                 fontsize=10, loc="left")
    ax.grid(axis="x", alpha=0.3)

    for b in st.tx:
        x = st.rel(b.t)
        if x < lo - 2:
            continue
        mk = "^" if b.status else "v"
        face = C_TX if b.matched is not None else "white"
        ax.plot(x, 1, mk, ms=10, mec=C_TX, mfc=face, mew=1.6)
        # a burst lasts ~REPEATS frames: draw its span
        ax.plot([x, x + st.repeats * 0.057 + (st.repeats - 1) * 0.075], [1, 1], color=C_TX, lw=3, alpha=0.35)
        if b.matched is not None:
            ax.plot([x, x + b.matched], [1, 0], color=C_LINK, lw=0.8, ls="--")
            ax.text(x + b.matched / 2, 0.5, f"{b.matched * 1000:.0f}ms", fontsize=7,
                    color="#555", ha="left")
        elif now - b.t > MATCH_WINDOW_S:
            ax.text(x, 1.25, "MISSED", fontsize=7, color=C_BAD, ha="center", weight="bold")
    for e in st.rx:
        x = st.rel(e.t)
        if x < lo - 2:
            continue
        ax.plot(x, 0, "^" if e.status else "v", ms=10, color=C_RX)
        ax.text(x, -0.4, f"0x{e.item:04X}", fontsize=7, ha="center", color=C_RX)
    for t, _ in st.bad:
        x = st.rel(t)
        if x >= lo - 2:
            ax.plot(x, 0, "x", ms=9, mew=2, color=C_BAD)


def draw_waveform(ax, st):
    ax.clear()
    ax.set_yticks([])
    if st.last_packet is None:
        ax.set_title("Last packet waveform (waiting for a packet...)", fontsize=10, loc="left")
        ax.set_xticks([])
        return
    item, status, src = st.last_packet
    bits, fbytes = vlc_build_bits(item, status)
    chips = bits_to_chips(bits)
    t_ms = [i * VLC_CHIP_US / 1000 for i in range(len(chips) + 1)]
    for i, name in enumerate(SEG_NAMES):           # shade the byte fields
        x0, x1 = i * 8 * 2 * VLC_CHIP_US / 1000, (i + 1) * 8 * 2 * VLC_CHIP_US / 1000
        ax.axvspan(x0, x1, color=SEG_COLORS[i], zorder=0)
        ax.text((x0 + x1) / 2, 1.42, f"{name}\n0x{fbytes[i]:02X}", ha="center", va="center", fontsize=8)
    ax.axvspan(56, 57, color="#eeeeee", zorder=0)
    ax.text(56.5, 1.42, "stop", ha="center", va="center", fontsize=8)
    ax.step(t_ms, chips + [chips[-1]], where="post", color="black", lw=1.2)
    for i, b in enumerate(bits):
        ax.text(i + 0.5, -0.32, str(b), ha="center", fontsize=6, color="#555")
    ax.set_ylim(-0.5, 1.75)
    ax.set_xlim(0, 57)
    ax.set_xlabel("time in frame (ms)  -  1 bit = 2 chips = 1 ms, LED ON = 1")
    ax.set_title(f"Last packet ({'sent by Nano' if src == 'TX' else 'decoded by ESP32'}): "
                 f"item 0x{item:04X} {'LIFTED' if status else 'RETURNED'}   "
                 f"[Manchester: 1 -> 10, 0 -> 01, CRC8=0x{fbytes[6]:02X}]", fontsize=10, loc="left")


def draw_counters(ax, st):
    ax.clear()
    tx_frames = len(st.tx) * st.repeats
    ok = st.esp_ok - st.esp_ok_base
    bad = st.esp_bad_cnt - st.esp_bad_base
    bad = max(bad, len(st.bad))                    # bad lines may arrive before the next 'item' log
    missed_ev = sum(1 for b in st.tx if b.matched is None and time.time() - b.t > MATCH_WINDOW_S)
    labels = ["frames\nsent", "frames\nOK", "frames\nbad", "events\nmissed"]
    vals = [tx_frames, ok, bad, missed_ev]
    bars = ax.bar(labels, vals, color=[C_TX, C_RX, C_BAD, "#e0a030"])
    for b, v in zip(bars, vals):
        ax.text(b.get_x() + b.get_width() / 2, b.get_height(), str(v), ha="center", va="bottom", fontsize=9)
    ax.set_ylim(0, max(4, max(vals) * 1.2))
    title = "Counters"
    if tx_frames:
        title += f"   frame success {100 * ok / tx_frames:.1f}%"
    n_ev = sum(1 for b in st.tx if time.time() - b.t > MATCH_WINDOW_S)
    if n_ev:
        title += f"\nevent delivery {100 * (n_ev - missed_ev) / n_ev:.1f}%"
    elif not st.tx and st.rx:
        title += "\n(ESP32 only: no Nano TX lines)"
    ax.set_title(title, fontsize=9, loc="left")
    ax.tick_params(axis="x", labelsize=8)


def draw_latency(ax, st):
    ax.clear()
    lat = [b.matched * 1000 for b in st.tx if b.matched is not None]
    ax.set_title("TX print -> RX log latency (ms)", fontsize=9, loc="left")
    if lat:
        ax.plot(range(1, len(lat) + 1), lat, "o-", color=C_TX, ms=3, lw=1)
        avg = sum(lat) / len(lat)
        ax.axhline(avg, color="#888", ls=":", lw=1)
        ax.text(0.98, 0.95, f"avg {avg:.0f}  min {min(lat):.0f}  max {max(lat):.0f}",
                transform=ax.transAxes, ha="right", va="top", fontsize=8)
        ax.set_ylim(0, max(lat) * 1.3)
    else:
        ax.text(0.5, 0.5, "needs both boards connected", transform=ax.transAxes,
                ha="center", va="center", color="#888", fontsize=9)
    ax.set_xlabel("event #", fontsize=8)
    ax.tick_params(labelsize=8)


def draw_log(ax, st, conn):
    ax.clear()
    ax.axis("off")
    hdr = "  ".join(f"{k}:{'on' if v else 'off'}" for k, v in conn.items())
    ax.set_title(f"Serial log   [{hdr}]", fontsize=9, loc="left")
    lines = list(st.log)
    if st.test_info:
        lines = lines[-13:] + [">> " + st.test_info]
    for i, ln in enumerate(lines):
        col = C_BAD if "bad frame" in ln or "[viz]" in ln and "retry" in ln else \
              (C_TX if " NANO " in ln else C_RX if "item" in ln else "#333")
        ax.text(0, 1 - i * 0.07, ln, fontsize=6.5, family="monospace", color=col,
                transform=ax.transAxes, va="top", clip_on=True)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Live visualiser for the VLC tag/gateway link")
    ap.add_argument("--esp", help="ESP32-S3 serial port (gateway)")
    ap.add_argument("--nano", help="Nano 33 BLE serial port (tag)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--start", action="store_true", help="send 'g' to the Nano on connect (TEST_MODE 1)")
    ap.add_argument("--window", type=float, default=20.0, help="seconds shown on the timeline")
    ap.add_argument("--csv", help="also log every line to this CSV file")
    ap.add_argument("--demo", action="store_true", help="simulated traffic, no hardware")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    a = ap.parse_args()

    if a.list:
        from serial.tools import list_ports
        for p in list_ports.comports():
            ids = f"[{p.vid:04X}:{p.pid:04X}]" if p.vid else ""
            print(f"{p.device:15s} {p.description} {ids}")
        return
    if not (a.demo or a.esp or a.nano):
        a.esp, a.nano = auto_ports()
        if not (a.esp or a.nano):
            ap.error("no board found. Plug them in or give --esp and/or --nano (or --demo). Use --list to see ports.")

    st = State()
    q = queue.Queue()
    stop = threading.Event()
    holder = {}
    writer = None
    csv_f = None
    if a.csv:
        csv_f = open(a.csv, "w", newline="")
        writer = csv.writer(csv_f)
        writer.writerow(["host_time", "source", "line"])

    if a.demo:
        threading.Thread(target=demo_source, args=(q, stop, holder), daemon=True).start()
    if a.esp:
        threading.Thread(target=serial_reader, args=(a.esp, a.baud, "ESP", q, stop, holder), daemon=True).start()
    if a.nano:
        threading.Thread(target=serial_reader, args=(a.nano, a.baud, "NANO", q, stop, holder), daemon=True).start()

    def send_g():
        ser = holder.get("NANO")
        if ser is None or ser == "demo":
            with st.lock:
                st.log.append("[viz] Nano not connected - cannot send 'g'")
            return
        ser.write(b"g")
        with st.lock:
            st.log.append("[viz] sent 'g' to Nano")

    started = {"done": not a.start}

    fig, ax_tl, ax_wf, ax_cnt, ax_lat, ax_log = build_figure()

    def on_key(ev):
        if ev.key == "g":
            send_g()
        elif ev.key == "c":
            clear_state(st)
        elif ev.key == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        while True:
            try:
                src, t, line = q.get_nowait()
            except queue.Empty:
                break
            handle_line(st, src, t, line, writer)
        if not started["done"] and holder.get("NANO") not in (None, "demo"):
            time.sleep(2.0)            # Nano resets/boots when the port opens
            send_g()
            started["done"] = True
        now = time.time()
        conn = {}
        if a.esp or a.demo:
            conn["ESP"] = bool(holder.get("ESP")) or a.demo
        if a.nano or a.demo:
            conn["NANO"] = bool(holder.get("NANO"))
        with st.lock:
            draw_timeline(ax_tl, st, now, a.window)
            draw_waveform(ax_wf, st)
            draw_counters(ax_cnt, st)
            draw_latency(ax_lat, st)
            draw_log(ax_log, st, conn)
        fig.suptitle("VLC link monitor   keys: g = start Nano test   c = clear   q = quit",
                     fontsize=11, x=0.01, ha="left")
        return []

    anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    finally:
        stop.set()
        if csv_f:
            csv_f.close()


if __name__ == "__main__":
    main()