#!/usr/bin/env python3
"""
telemetry_pc.py — B5 "Хэмжилтийн телеметрийн холбоос"-ын PC талын программ

Командууд:
  terminal  PORT            : Алхам 1-3-ын текст гаралтыг харах / echo тест
  run       PORT            : Binary телеметр хүлээн авах -> CSV, live график,
                              packet loss, throughput, RTT хэмжилт
  inject    PORT            : MCU-гийн parser-ийг шалгах: зориуд буруу CRC,
                              тасарсан пакет, буруу LEN илгээгээд NACK харна
  selftest                  : PC-ийн parser-ийг самбаргүйгээр шалгах (хамгаалалтын демо)
  parse     --hex "AA 55 ..": Багшийн өгсөн дурын hex мөрийг parser-аар шалгах
  report                    : CSV-ээс график (температур, ADC, RTT, baud харьцуулалт)

Жишээ:
  python telemetry_pc.py run COM5 --baud 115200 --duration 60 --label b115200 --plot
  python telemetry_pc.py run COM5 --baud 9600   --duration 60 --label b9600 --period 0
  python telemetry_pc.py inject COM5 --baud 115200
  python telemetry_pc.py report --summary results_summary.csv --telemetry telemetry_b115200.csv

Фреймийн бүтэц (firmware/protocol.h-тэй ЯГ адил):
  AA 55 | LEN | TYPE | SEQ(2) | TS_ms(4) | PAYLOAD(N) | CRC16(2)
  LEN = 7 + N,  CRC16/CCITT-FALSE нь LEN..PAYLOAD дээр, little-endian
"""
import argparse
import csv
import json
import os
import struct
import sys
import threading
import time
from collections import deque

SOF1, SOF2 = 0xAA, 0x55
HDR_FIELDS = 7
MAX_PAYLOAD = 32
MAX_LEN = HDR_FIELDS + MAX_PAYLOAD

T_TELEMETRY, T_STATUS, T_PONG, T_BOOT, T_NACK, T_ACK = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06
T_PING, T_SET_PERIOD, T_RESET_CNT = 0x81, 0x82, 0x83
TYPE_NAMES = {0x01: "TELEMETRY", 0x02: "STATUS", 0x03: "PONG", 0x04: "BOOT", 0x05: "NACK",
              0x06: "ACK", 0x81: "PING", 0x82: "SET_PERIOD", 0x83: "RESET_CNT"}
NACK_NAMES = {1: "UNKNOWN_TYPE", 2: "BAD_PAYLOAD", 3: "CRC_ERROR", 4: "LEN_ERROR", 5: "TIMEOUT(cut packet)"}
TF_TEMP_VALID, TF_DS_CRC_ERR, TF_DS_ABSENT = 0x01, 0x02, 0x04

PR_OK, PR_CRC_ERR, PR_LEN_ERR = "OK", "CRC_ERR", "LEN_ERR"


# ---------------------------------------------------------------- CRC
def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(ftype: int, seq: int, ts: int, payload: bytes = b"") -> bytes:
    body = bytes([HDR_FIELDS + len(payload), ftype]) + struct.pack("<HI", seq & 0xFFFF, ts & 0xFFFFFFFF) + payload
    return bytes([SOF1, SOF2]) + body + struct.pack("<H", crc16_ccitt(body))


# ---------------------------------------------------------------- parser
class Frame:
    __slots__ = ("type", "seq", "ts", "payload", "raw")

    def __init__(self, raw: bytes):
        self.raw = raw
        self.type = raw[3]
        self.seq, self.ts = struct.unpack_from("<HI", raw, 4)
        self.payload = raw[10:3 + raw[2]]


class Parser:
    """firmware/protocol.c-ийн parser-тэй ижил логик.
    Алдаа гарвал эхний 0xAA-г л хаяад үлдсэн байтуудыг дахин шалгана
    (automatic resync) -> эвдэрсэн пакетын ард байгаа зөв пакет алдагдахгүй."""

    def __init__(self):
        self.buf = bytearray()
        self.q = deque()
        self.garbage = 0

    def busy(self):
        return len(self.buf) > 0

    def _resync(self):
        rest = list(self.buf[1:])
        self.buf.clear()
        self.q.extendleft(reversed(rest))

    def timeout(self):
        """Тасарсан пакет: хагас фрейм удаан гацсан."""
        if not self.buf:
            return []
        self._resync()
        return [("TIMEOUT", None)] + self._run()

    def feed(self, data: bytes):
        self.q.extend(data)
        return self._run()

    def _run(self):
        ev = []
        while self.q:
            b = self.q.popleft()
            n = len(self.buf)
            if n == 0:
                if b == SOF1:
                    self.buf.append(b)
                else:
                    self.garbage += 1
                continue
            if n == 1:
                if b == SOF2:
                    self.buf.append(b)
                else:
                    self.garbage += 1
                    self.buf.clear()
                    self.q.appendleft(b)
                continue
            self.buf.append(b)
            if len(self.buf) == 3:
                if b < HDR_FIELDS or b > MAX_LEN:
                    raw = bytes(self.buf)
                    self._resync()
                    ev.append((PR_LEN_ERR, raw))
                continue
            need = self.buf[2] + 5
            if len(self.buf) >= need:
                L = self.buf[2]
                crc_rx = self.buf[3 + L] | (self.buf[4 + L] << 8)
                if crc_rx != crc16_ccitt(self.buf[2:3 + L]):
                    raw = bytes(self.buf)
                    self._resync()
                    ev.append((PR_CRC_ERR, raw))
                    continue
                f = Frame(bytes(self.buf))
                self.buf.clear()
                ev.append((PR_OK, f))
        return ev


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def decode(f: Frame) -> dict:
    p = f.payload
    d = {"type": TYPE_NAMES.get(f.type, hex(f.type)), "seq": f.seq, "ts_ms": f.ts}
    try:
        if f.type == T_TELEMETRY:
            adc, t, flags = struct.unpack("<HhB", p)
            d.update(adc_raw=adc, adc_mV=round(adc * 3300 / 4095, 1),
                     temp_C=(t / 100.0) if flags & TF_TEMP_VALID else None, flags=flags)
        elif f.type == T_STATUS:
            tx, ok, crc, ln, tmo, ovr = struct.unpack("<IHHHHH", p)
            d.update(mcu_tx=tx, mcu_rx_ok=ok, mcu_rx_crc=crc, mcu_rx_len=ln, mcu_rx_tmo=tmo, mcu_uart_ovr=ovr)
        elif f.type == T_PONG:
            d.update(token=struct.unpack("<I", p)[0])
        elif f.type == T_BOOT:
            h, p1, p2, baud, fam = struct.unpack("<IIIIB", p)
            d.update(hclk_kHz=h, pclk1_kHz=p1, pclk2_kHz=p2, baud=baud, ds_family=f"0x{fam:02X}")
        elif f.type == T_NACK:
            d.update(reason=NACK_NAMES.get(p[0], p[0]), info=p[1])
        elif f.type == T_ACK:
            d.update(cmd=TYPE_NAMES.get(p[0], p[0]))
    except struct.error:
        d["payload_error"] = hexs(p)
    return d


def open_port(port, baud):
    import serial  # pip install pyserial
    return serial.Serial(port, baud, timeout=0.02)


# ---------------------------------------------------------------- terminal
def cmd_terminal(a):
    ser = open_port(a.port, a.baud)
    print(f"[{a.port} @ {a.baud}] Ctrl+C гарах. Бичсэн мөр тань MCU руу явна.")
    stop = False

    def reader():
        while not stop:
            d = ser.read(256)
            if d:
                sys.stdout.write(d.decode("ascii", "replace"))
                sys.stdout.flush()
    th = threading.Thread(target=reader, daemon=True)
    th.start()
    try:
        for line in sys.stdin:
            ser.write(line.replace("\n", "\r").encode())
    except KeyboardInterrupt:
        pass
    stop = True


# ---------------------------------------------------------------- run
class LinkStats:
    def __init__(self, baud):
        self.baud = baud
        self.t0 = time.perf_counter()
        self.rx_bytes = 0
        self.good_bytes = 0
        self.rx_ok = 0
        self.crc_err = 0
        self.len_err = 0
        self.timeouts = 0
        self.lost = 0
        self.first_seq = None
        self.last_seq = None
        self.rtts = []
        self.ping_sent = 0
        self.ping_lost = 0
        self.last_status = None
        self.boot = None
        self.nacks = 0

    def on_seq(self, seq):
        if self.last_seq is None:
            self.first_seq = seq
        else:
            gap = (seq - self.last_seq - 1) & 0xFFFF
            if gap < 30000:          # маш том зөрүү = MCU дахин асчихсан
                self.lost += gap
        self.last_seq = seq

    def summary(self):
        el = time.perf_counter() - self.t0
        tx = self.rx_ok + self.lost
        r = sorted(self.rtts)
        s = {
            "duration_s": round(el, 2), "baud": self.baud,
            "tx_packets(est)": tx, "rx_packets_ok": self.rx_ok, "crc_errors": self.crc_err,
            "len_errors": self.len_err, "timeouts": self.timeouts, "lost_packets": self.lost,
            "packet_loss_%": round(100.0 * self.lost / tx, 3) if tx else 0.0,
            "throughput_B/s": round(self.rx_bytes / el, 1) if el else 0,
            "goodput_B/s": round(self.good_bytes / el, 1) if el else 0,
            "link_max_B/s": self.baud / 10,
            "utilization_%": round(100.0 * self.rx_bytes / el / (self.baud / 10), 1) if el else 0,
            "ping_sent": self.ping_sent, "ping_lost": self.ping_lost,
            "rtt_avg_ms": round(sum(r) / len(r), 2) if r else None,
            "rtt_min_ms": round(r[0], 2) if r else None,
            "rtt_max_ms": round(r[-1], 2) if r else None,
            "rtt_p95_ms": round(r[int(0.95 * (len(r) - 1))], 2) if r else None,
        }
        if self.last_status:
            s["mcu_tx_count"] = self.last_status["mcu_tx"]
            s["mcu_rx_crc_err"] = self.last_status["mcu_rx_crc"]
            s["mcu_uart_overrun"] = self.last_status["mcu_uart_ovr"]
        return s


def cmd_run(a):
    ser = open_port(a.port, a.baud)
    ser.reset_input_buffer()
    P = Parser()
    st = LinkStats(a.baud)
    pc_seq = 0
    pending = {}                 # token -> t_send
    token = 1
    label = a.label or f"b{a.baud}"
    tel_f = open(f"telemetry_{label}.csv", "w", newline="")
    tel = csv.writer(tel_f)
    tel.writerow(["pc_time_s", "mcu_ts_ms", "seq", "adc_raw", "adc_mV", "temp_C", "flags"])
    rtt_f = open(f"rtt_{label}.csv", "w", newline="")
    rtt_w = csv.writer(rtt_f)
    rtt_w.writerow(["token", "rtt_ms"])
    err_f = open(f"errors_{label}.log", "w")

    plot_q = deque(maxlen=2000)
    lock = threading.Lock()

    def send(ftype, payload=b""):
        nonlocal pc_seq
        ser.write(build_frame(ftype, pc_seq, int((time.perf_counter() - st.t0) * 1000), payload))
        pc_seq += 1

    if a.reset:
        send(T_RESET_CNT)
    if a.period is not None:
        send(T_SET_PERIOD, struct.pack("<H", a.period))

    import random
    rnd = random.Random(7)
    stop = threading.Event()

    def handle(events):
        for kind, obj in events:
            if kind == PR_OK:
                st.rx_ok += 1
                st.good_bytes += len(obj.raw)
                st.on_seq(obj.seq)
                d = decode(obj)
                t = obj.type
                if t == T_TELEMETRY:
                    pct = time.perf_counter() - st.t0
                    tel.writerow([f"{pct:.4f}", d["ts_ms"], d["seq"], d["adc_raw"], d["adc_mV"],
                                  d["temp_C"] if d["temp_C"] is not None else "", d["flags"]])
                    with lock:
                        plot_q.append((d["ts_ms"] / 1000.0, d["adc_mV"], d["temp_C"]))
                elif t == T_PONG:
                    t_send = pending.pop(d["token"], None)
                    if t_send is not None:
                        rtt = (time.perf_counter() - t_send) * 1000
                        st.rtts.append(rtt)
                        rtt_w.writerow([d["token"], f"{rtt:.3f}"])
                elif t == T_STATUS:
                    st.last_status = d
                elif t == T_BOOT:
                    st.boot = d
                    st.last_seq = None
                    print(f"\n[BOOT] {d}")
                elif t == T_NACK:
                    st.nacks += 1
                    print(f"\n[MCU NACK] {d}")
                elif t == T_ACK:
                    print(f"\n[MCU ACK] {d['cmd']}")
            else:
                if kind == PR_CRC_ERR:
                    st.crc_err += 1
                elif kind == PR_LEN_ERR:
                    st.len_err += 1
                elif kind == "TIMEOUT":
                    st.timeouts += 1
                err_f.write(f"{time.perf_counter() - st.t0:.4f} {kind} {hexs(obj) if obj else ''}\n")
                if a.verbose:
                    print(f"\n[PC parser] {kind} {hexs(obj) if obj else ''}")

    def rx_loop():
        last_rx = time.perf_counter()
        while not stop.is_set():
            d = ser.read(4096)
            now = time.perf_counter()
            if d:
                st.rx_bytes += len(d)
                last_rx = now
                if a.fault_rate > 0:          # демо: хүлээн авсан байтыг зориуд эвдэх
                    d = bytearray(d)
                    for i in range(len(d)):
                        if rnd.random() < a.fault_rate:
                            d[i] ^= 1 << rnd.randrange(8)
                    d = bytes(d)
                handle(P.feed(d))
            elif P.busy() and (now - last_rx) > a.rx_timeout:
                handle(P.timeout())

    th = threading.Thread(target=rx_loop, daemon=True)
    th.start()

    t_end = st.t0 + a.duration if a.duration else None
    next_ping = time.perf_counter() + 0.5
    next_print = time.perf_counter() + 1

    def tick():
        nonlocal next_ping, next_print, token
        now = time.perf_counter()
        if a.ping_interval > 0 and now >= next_ping:
            next_ping = now + a.ping_interval
            for tk, ts in list(pending.items()):        # 1 сек хариугүй = алдагдсан ping
                if now - ts > 1.0:
                    pending.pop(tk)
                    st.ping_lost += 1
            pending[token] = time.perf_counter()
            send(T_PING, struct.pack("<I", token))
            st.ping_sent += 1
            token += 1
        if now >= next_print:
            next_print = now + 1
            s = st.summary()
            rtt = f"{s['rtt_avg_ms']:.1f}" if s["rtt_avg_ms"] is not None else "-"
            sys.stdout.write(
                f"\r t={s['duration_s']:6.1f}s rx_ok={s['rx_packets_ok']:6d} lost={s['lost_packets']:4d} "
                f"crc={s['crc_errors']:3d} len={s['len_errors']:2d} tmo={s['timeouts']:2d} "
                f"loss={s['packet_loss_%']:6.2f}% thr={s['throughput_B/s']:8.1f}B/s "
                f"util={s['utilization_%']:5.1f}% rtt={rtt}ms   ")
            sys.stdout.flush()
        return t_end is None or now < t_end

    try:
        if a.plot:
            import matplotlib.pyplot as plt
            from matplotlib.animation import FuncAnimation
            fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
            l1, = ax1.plot([], [], lw=1.2)
            l2, = ax2.plot([], [], lw=1.2, color="tab:red")
            ax1.set_ylabel("ADC, mV")
            ax2.set_ylabel("DS1820, °C")
            ax2.set_xlabel("MCU timestamp, s")
            fig.suptitle(f"B5 live telemetry — {a.port} @ {a.baud}")

            def upd(_):
                if not tick():
                    plt.close(fig)
                with lock:
                    pts = list(plot_q)
                if pts:
                    x = [p[0] for p in pts]
                    l1.set_data(x, [p[1] for p in pts])
                    tp = [(p[0], p[2]) for p in pts if p[2] is not None]
                    if tp:
                        l2.set_data([p[0] for p in tp], [p[1] for p in tp])
                    for ax in (ax1, ax2):
                        ax.relim()
                        ax.autoscale_view()
                return l1, l2
            _anim = FuncAnimation(fig, upd, interval=100, cache_frame_data=False)
            plt.show()
        else:
            while tick():
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    time.sleep(0.3)
    stop.set()
    th.join(timeout=1)
    ser.close()
    for f in (tel_f, rtt_f, err_f):
        f.close()

    s = st.summary()
    s["label"] = label
    s["period_ms"] = a.period
    s["pc_garbage_bytes"] = P.garbage
    print("\n\n===== ХЭМЖИЛТИЙН ДҮН =====")
    for k, v in s.items():
        print(f"  {k:22s}: {v}")
    with open(f"summary_{label}.json", "w") as f:
        json.dump(s, f, indent=2, ensure_ascii=False)
    new = not os.path.exists(a.summary)
    with open(a.summary, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(s.keys()))
        if new:
            w.writeheader()
        w.writerow(s)
    print(f"\nФайлууд: telemetry_{label}.csv, rtt_{label}.csv, errors_{label}.log, "
          f"summary_{label}.json, {a.summary} (мөр нэмэгдлээ)")


# ---------------------------------------------------------------- inject (MCU parser test)
def cmd_inject(a):
    ser = open_port(a.port, a.baud)
    P = Parser()
    good = build_frame(T_PING, 1, 0, struct.pack("<I", 0xC0FFEE))
    bad_crc = bytearray(build_frame(T_PING, 2, 0, struct.pack("<I", 0xBAD0C0C)))
    bad_crc[-1] ^= 0x5A
    cut = build_frame(T_PING, 3, 0, struct.pack("<I", 0x0C07))[:9]
    bad_len = bytes([SOF1, SOF2, 250, 0x81, 0, 0])
    unknown = build_frame(0x99, 4, 0, b"")
    flip = bytearray(build_frame(T_PING, 5, 0, struct.pack("<I", 0x0F11B)))
    flip[11] ^= 0x04                                     # payload-д 1 бит эвдэрсэн
    tests = [
        ("1. Зөв PING (хяналт)", bytes(good), "PONG token=0xC0FFEE"),
        ("2. Буруу CRC", bytes(bad_crc), "NACK CRC_ERROR"),
        ("3. Payload-д 1 бит эвдэрсэн", bytes(flip), "NACK CRC_ERROR"),
        ("4. Тасарсан пакет (9 байт)", cut, "NACK TIMEOUT(cut packet)"),
        ("5. Буруу LEN=250", bad_len, "NACK LEN_ERROR (+ магадгүй TIMEOUT)"),
        ("6. Үл мэдэгдэх TYPE=0x99", unknown, "NACK UNKNOWN_TYPE"),
        ("7. Тасарсан + шууд зөв пакет", cut + bytes(good), "CRC/TIMEOUT NACK, дараа нь PONG (resync)"),
    ]
    ser.reset_input_buffer()
    for name, data, expect in tests:
        print(f"\n{name}\n   TX: {hexs(data)}\n   хүлээгдэх: {expect}")
        ser.write(data)
        t_end = time.perf_counter() + 0.4
        while time.perf_counter() < t_end:
            for kind, obj in P.feed(ser.read(512)):
                if kind == PR_OK and obj.type in (T_PONG, T_NACK, T_ACK):
                    d = decode(obj)
                    extra = f"token=0x{d['token']:X}" if obj.type == T_PONG else d.get("reason", d.get("cmd"))
                    print(f"   RX: {d['type']} {extra}")
        time.sleep(0.1)
    ser.close()


# ---------------------------------------------------------------- selftest / parse
def show_events(ev):
    for kind, obj in ev:
        if kind == PR_OK:
            print(f"   ✔ OK   {decode(obj)}")
        else:
            print(f"   ✘ {kind:8s} {hexs(obj) if obj else ''}  -> resync")


def cmd_selftest(a):
    print("CRC16-CCITT('123456789') =", hex(crc16_ccitt(b"123456789")), "(хүлээгдэх 0x29b1)")
    tel = lambda s, adc, t: build_frame(T_TELEMETRY, s, 1000 + s, struct.pack("<HhB", adc, t, TF_TEMP_VALID))
    g1 = tel(1, 1234, 2350)
    bad = bytearray(tel(2, 1500, 2351))
    bad[11] ^= 0x01
    cut = tel(3, 1600, 2352)[:8]
    g4 = tel(4, 1700, 2353)
    lenbad = bytes([0xAA, 0x55, 0xF0])
    g5 = tel(5, 1800, 2354)
    cases = [
        ("Зөв пакет", g1),
        ("Буруу CRC (payload-ийн 1 бит)", bytes(bad)),
        ("Хог байт + тасарсан пакет + зөв пакет", b"\x13\x37\xAA" + cut + g4),
        ("Буруу LEN + зөв пакет", lenbad + g5),
    ]
    P = Parser()
    for name, data in cases:
        print(f"\n▶ {name}\n   bytes: {hexs(data)}")
        show_events(P.feed(data))
    print("\n▶ Төгсгөлд тасарсан пакет (дараа нь байт ирэхгүй)")
    show_events(P.feed(tel(6, 1, 1)[:9]))
    print(f"   busy={P.busy()} -> timeout:")
    show_events(P.timeout())
    print(f"\nХог байт: {P.garbage}")


def cmd_parse(a):
    data = bytes(int(x, 16) for x in a.hex.replace(",", " ").split())
    P = Parser()
    show_events(P.feed(data))
    if P.busy():
        print(f"   ... дуусаагүй фрейм ({len(P.buf)} байт) -> тасарсан пакет:")
        show_events(P.timeout())


def cmd_build(a):
    """Багшид/тестэд зориулж зөв фрейм үүсгэх (дараа нь гараар эвдэж болно)."""
    pl = bytes(int(x, 16) for x in a.payload.split()) if a.payload else b""
    print(hexs(build_frame(int(a.type, 16), a.seq, a.ts, pl)))


# ---------------------------------------------------------------- report
def cmd_report(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = []
    for tf in a.telemetry or []:
        rows = list(csv.DictReader(open(tf)))
        if not rows:
            continue
        t = [int(r["mcu_ts_ms"]) / 1000 for r in rows]
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
        ax1.plot(t, [float(r["adc_mV"]) for r in rows], lw=1)
        ax1.set_ylabel("ADC (PA4), mV")
        tt = [(x, float(r["temp_C"])) for x, r in zip(t, rows) if r["temp_C"]]
        if tt:
            ax2.plot([p[0] for p in tt], [p[1] for p in tt], lw=1, color="tab:red")
        ax2.set_ylabel("DS1820, °C")
        ax2.set_xlabel("MCU timestamp, s")
        fig.suptitle(os.path.basename(tf))
        fig.tight_layout()
        fn = os.path.splitext(tf)[0] + ".png"
        fig.savefig(fn, dpi=130)
        out.append(fn)
        rf = tf.replace("telemetry_", "rtt_")
        if os.path.exists(rf):
            r = [float(x["rtt_ms"]) for x in csv.DictReader(open(rf))]
            if r:
                fig, ax = plt.subplots(figsize=(7, 4))
                ax.hist(r, bins=30)
                ax.set_xlabel("Round-trip latency, ms")
                ax.set_ylabel("тоо")
                ax.set_title(f"RTT: avg {sum(r)/len(r):.2f} ms, n={len(r)}")
                fig.tight_layout()
                fn = os.path.splitext(rf)[0] + ".png"
                fig.savefig(fn, dpi=130)
                out.append(fn)
    if a.summary and os.path.exists(a.summary):
        rows = list(csv.DictReader(open(a.summary)))
        if rows:
            labels = [r["label"] for r in rows]
            fig, axs = plt.subplots(1, 3, figsize=(12, 4))
            axs[0].bar(labels, [float(r["throughput_B/s"]) for r in rows], label="хэмжсэн")
            axs[0].bar(labels, [float(r["link_max_B/s"]) for r in rows], fill=False, edgecolor="k",
                       label="онолын max (baud/10)")
            axs[0].set_title("Throughput, B/s")
            axs[0].legend(fontsize=8)
            axs[1].bar(labels, [float(r["packet_loss_%"]) for r in rows], color="tab:orange")
            axs[1].set_title("Packet loss, %")
            axs[2].bar(labels, [float(r["rtt_avg_ms"] or 0) for r in rows], color="tab:green")
            axs[2].set_title("RTT avg, ms")
            fig.tight_layout()
            fn = os.path.splitext(a.summary)[0] + ".png"
            fig.savefig(fn, dpi=130)
            out.append(fn)
    print("Үүсгэсэн:", *out, sep="\n  ")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)

    p = sp.add_parser("terminal")
    p.add_argument("port")
    p.add_argument("--baud", type=int, default=115200)
    p.set_defaults(fn=cmd_terminal)

    p = sp.add_parser("run")
    p.add_argument("port")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--duration", type=float, default=60, help="сек (0 = Ctrl+C хүртэл)")
    p.add_argument("--label", default=None)
    p.add_argument("--period", type=int, default=None, help="MCU телеметрийн үе, ms (0 = max хурд)")
    p.add_argument("--ping-interval", type=float, default=0.5, help="RTT ping хоорондын хугацаа, сек")
    p.add_argument("--rx-timeout", type=float, default=0.05, help="тасарсан пакет гэж үзэх хугацаа, сек")
    p.add_argument("--fault-rate", type=float, default=0.0, help="демо: хүлээн авсан байтыг эвдэх магадлал")
    p.add_argument("--summary", default="results_summary.csv")
    p.add_argument("--plot", action="store_true")
    p.add_argument("--reset", action="store_true", help="MCU-гийн тоолуурыг эхэнд нь тэглэх")
    p.add_argument("-v", "--verbose", action="store_true")
    p.set_defaults(fn=cmd_run)

    p = sp.add_parser("inject")
    p.add_argument("port")
    p.add_argument("--baud", type=int, default=115200)
    p.set_defaults(fn=cmd_inject)

    p = sp.add_parser("selftest")
    p.set_defaults(fn=cmd_selftest)

    p = sp.add_parser("parse")
    p.add_argument("--hex", required=True)
    p.set_defaults(fn=cmd_parse)

    p = sp.add_parser("build")
    p.add_argument("--type", default="01")
    p.add_argument("--seq", type=int, default=0)
    p.add_argument("--ts", type=int, default=0)
    p.add_argument("--payload", default="")
    p.set_defaults(fn=cmd_build)

    p = sp.add_parser("report")
    p.add_argument("--telemetry", nargs="*")
    p.add_argument("--summary", default="results_summary.csv")
    p.set_defaults(fn=cmd_report)

    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
