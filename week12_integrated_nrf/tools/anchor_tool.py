import argparse
import csv
import glob
import math
import os
import queue
import random
import select
import statistics
import struct
import sys
import threading
import time

try:  # Linux / macOS
    import termios
    import tty
except ImportError:  # Windows
    termios = None
    tty = None

try:
    import tkinter as tk
except ImportError:
    tk = None

DEFAULT_CMDS = ["AT", "AT+GMR", "AT+UMRS?", "AT+UDFCFG?"]
DEFAULT_NAMESPACE = "4E494E412D4234544147"
CHAR_DELAY = 0.002 
CMD_DELAY = 0.02
RTSCTS = False


class Port:
    def __init__(self, path, baud):
        self.path = path
        self.baud = baud
        self.buf = b""
        self.last_raw = b""
        self.last_echo_ok = False
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._configure(baud)

    def _configure(self, baud):
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        if hasattr(termios, "CRTSCTS"):
            if RTSCTS:
                attrs[2] |= termios.CRTSCTS
            else:
                attrs[2] &= ~termios.CRTSCTS
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        const = getattr(termios, "B%d" % baud, None)
        if const is not None:
            attrs[4] = attrs[5] = const
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        if const is None:
            if sys.platform == "darwin":
                import fcntl
                fcntl.ioctl(self.fd, 0x80045402, struct.pack("I", baud))
            else:
                raise ValueError("baud rate %d not supported on this system" % baud)

    def read_available(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def write(self, data):
        while data:
            try:
                n = os.write(self.fd, data)
                data = data[n:]
            except BlockingIOError:
                select.select([], [self.fd], [], 0.5)
        try:
            termios.tcdrain(self.fd)
        except Exception:
            pass

    def read_line(self, deadline):
        while True:
            if b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                return line
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                return None
            self.buf += self.read_available(min(remaining, 0.2))

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass

class PySerialPort(Port):
    def __init__(self, path, baud):
        try:
            import serial
        except ImportError:
            sys.exit("This needs pyserial:  pip install pyserial")
        self.path = path
        self.baud = baud
        self.buf = b""
        self.last_raw = b""
        self.last_echo_ok = False
        self.ser = serial.Serial(port=path, baudrate=baud, timeout=0, write_timeout=2,
                                 rtscts=RTSCTS, xonxoff=False, dsrdtr=False)

    def read_available(self, timeout):
        self.ser.timeout = timeout
        first = self.ser.read(1)
        if not first:
            return b""
        self.ser.timeout = 0
        return first + self.ser.read(self.ser.in_waiting)

    def write(self, data):
        self.ser.write(data)
        self.ser.flush()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

def open_port(path, baud):
    if termios is None or os.environ.get("ANCHOR_BACKEND") == "pyserial":
        return PySerialPort(path, baud)
    return Port(path, baud)

def is_garbled(raw):
    return any(b > 126 or (b < 32 and b not in (9, 10, 13)) for b in raw)

def short_sleep(seconds):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        pass

def drain_input(port, quiet=0.03, maximum=0.25):
    start = last = time.perf_counter()
    while time.perf_counter() - start < maximum:
        if port.read_available(0.01):
            last = time.perf_counter()
        elif time.perf_counter() - last >= quiet:
            break
    port.buf = b""

def write_cmd(port, cmd):
    data = cmd.encode("ascii") + b"\r"
    if CHAR_DELAY > 0:
        for b in data:
            port.write(bytes([b]))
            short_sleep(CHAR_DELAY)
    else:
        port.write(data)

def send_at(port, cmd, timeout=2.0):
    drain_input(port)
    t0 = time.perf_counter()
    write_cmd(port, cmd)
    deadline = t0 + timeout
    lines, urcs, rawlines = [], [], []
    garbled, status = False, "TIMEOUT"
    want = cmd.upper()
    echoed = 0
    while True:
        raw = port.read_line(deadline)
        if raw is None:
            break
        rawlines.append(raw)
        if is_garbled(raw):
            garbled = True
        text = raw.decode("ascii", "replace").strip()
        k = text.find("+UUDF")
        if k >= 0:
            urcs.append(text[k:])
            text = text[:k].strip()
        if not text:
            continue
        if echoed < len(want) and text.upper() == want[echoed:echoed + len(text)]:
            echoed += len(text)
            continue
        if text == "OK":
            status = "OK"
            break
        if text.upper().startswith("ERROR"):
            status = "ERROR"
            break
        lines.append(text)
    port.last_raw = b"\n".join(rawlines)
    port.last_echo_ok = echoed == len(want)
    return status, lines, time.perf_counter() - t0, garbled, urcs

def rx_hex(port):
    return " ".join("%02x" % b for b in port.last_raw)

def send_checked(port, cmd, timeout=2.0, retries=3):
    lines = []
    for attempt in range(1, retries + 2):
        status, lines, _, _, _ = send_at(port, cmd, timeout)
        if status == "OK" and port.last_echo_ok:
            return True, lines, attempt
    return False, lines, retries + 1

def pct(values, p):
    s = sorted(values)
    return s[min(len(s) - 1, int(len(s) * p / 100.0))]

def parse_uudf(text):
    """+UUDF:<id>,<rssi>,<az>,<el>,<unused>,<channel>,<anchor>,<user>,<ts_ms>,<counter>[,...]"""
    try:
        payload = text.split(":", 1)[1]
        f = next(csv.reader([payload]))
        return {"instance": f[0], "rssi": int(f[1]), "az": int(f[2]), "el": int(f[3]),
                "channel": int(f[5]), "anchor": f[6], "user": f[7],
                "ts_ms": int(f[8]), "counter": int(f[9])}
    except (IndexError, ValueError, StopIteration):
        return None

def parse_uudfp(text):
    """+UUDFP:<id>,<hex payload>"""
    try:
        payload = text.split(":", 1)[1]
        inst, hexdata = payload.split(",", 1)
        return {"instance": inst.strip().strip('"'), "payload": hexdata.strip().strip('"')}
    except (IndexError, ValueError):
        return None

def cmd_ports(a):
    if termios is None:
        try:
            from serial.tools import list_ports
        except ImportError:
            print("Install pyserial first:  pip install pyserial")
            return 1
        found = ["%s  %s" % (p.device, p.description or "") for p in list_ports.comports()]
        print("\n".join(found) if found else "No serial ports found.")
        return 0 if found else 1
    pats = ["/dev/ttyUSB*", "/dev/ttyACM*", "/dev/tty.usbserial*", "/dev/cu.usbserial*",
            "/dev/tty.usbmodem*", "/dev/cu.usbmodem*"]
    found = [p for pat in pats for p in sorted(glob.glob(pat))]
    if not found:
        print("No USB serial ports found. Is the FTDI / ANT-B10 board plugged in?")
        print("On Linux also check: groups   (you may need to be in the 'dialout' group)")
        return 1
    print("\n".join(found))
    return 0

def cmd_monitor(a):
    port = open_port(a.port, a.baud)
    log_path = a.log or time.strftime("monitor_%Y%m%d_%H%M%S.csv")
    per_tag = {}
    n_p = 0
    bad = 0
    t_start = time.time()
    print("Listening on %s at %d baud (Ctrl+C to stop)..." % (a.port, a.baud))
    try:
        with open(log_path, "w", newline="", encoding="utf-8", errors="replace") as f:
            w = csv.writer(f)
            w.writerow(["kind", "host_time", "instance", "rssi", "az", "el", "channel",
                        "anchor", "user", "ts_ms", "counter", "payload_hex"])
            while True:
                if a.seconds and time.time() - t_start >= a.seconds:
                    break
                raw = port.read_line(time.perf_counter() + 0.5)
                if raw is None:
                    continue
                text = raw.decode("ascii", "replace").strip()
                if not text:
                    continue
                if a.raw:
                    print(text)
                if text.startswith("+UUDFP"):
                    d = parse_uudfp(text)
                    if d:
                        n_p += 1
                        w.writerow(["P", "%.3f" % time.time(), d["instance"], "", "", "", "",
                                    "", "", "", "", d["payload"]])
                        if not a.raw:
                            print("UUDFP  %s  %d bytes" % (d["instance"], len(d["payload"]) // 2))
                elif text.startswith("+UUDF"):
                    d = parse_uudf(text)
                    if d is None:
                        bad += 1
                        continue
                    per_tag.setdefault(d["instance"], []).append(d)
                    w.writerow(["A", "%.3f" % time.time(), d["instance"], d["rssi"], d["az"],
                                d["el"], d["channel"], d["anchor"], d["user"], d["ts_ms"],
                                d["counter"], ""])
                    if not a.raw:
                        print("UUDF   %s  az=%4d el=%4d rssi=%4d ch=%d cnt=%d" % (
                            d["instance"], d["az"], d["el"], d["rssi"], d["channel"], d["counter"]))
                f.flush()
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
    elapsed = max(time.time() - t_start, 1e-6)
    print("\n===== summary (%.1f s) =====" % elapsed)
    for inst, rows in sorted(per_tag.items()):
        az = [r["az"] for r in rows]
        rs = [r["rssi"] for r in rows]
        sd = statistics.pstdev(az) if len(az) > 1 else 0.0
        print("tag %s: %d events (%.1f/s)  az mean=%.1f std=%.2f  rssi mean=%.1f" % (
            inst, len(rows), len(rows) / elapsed, statistics.mean(az), sd, statistics.mean(rs)))
    print("+UUDFP events: %d   unparsable +UUDF lines: %d" % (n_p, bad))
    print("log: %s" % log_path)
    return 0

class AoARadarApp:
    def __init__(self, root, port_path, baud, log_path=None):
        self.root = root
        self.port_path = port_path
        self.baud = baud
        self.log_path = log_path
        self.root.title("u-blox ANT-B10 Live Angle of Arrival")
        self.root.geometry("760x640")
        self.root.minsize(700, 580)
        self.root.configure(bg="#121316")
        self.current_az = 0.0
        self.current_el = 45.0
        self.current_rssi = -60
        self.current_inst = "Searching..."
        self.smoothed_az = 0.0
        self.smoothed_el = 45.0
        self.counter = 0
        self.last_packet_time = time.time()
        self.packet_times = []
        self.data_queue = queue.Queue()
        self.running = threading.Event()
        self.running.set()
        self._build_ui()
        self.thread = threading.Thread(target=self._reader_worker, daemon=True)
        self.thread.start()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(20, self._tick)

    def _build_ui(self):
        header = tk.Frame(self.root, bg="#1a1c22", pady=8, padx=16)
        header.pack(fill=tk.X, side=tk.TOP)
        self.lbl_az = tk.Label(header, text="AZIMUTH:  0.0°", font=("Helvetica", 18, "bold"),
                               fg="#00e5ff", bg="#1a1c22")
        self.lbl_az.pack(side=tk.LEFT, padx=12)
        self.lbl_el = tk.Label(header, text="ELEVATION:  0.0°", font=("Helvetica", 14),
                               fg="#a0a5b5", bg="#1a1c22")
        self.lbl_el.pack(side=tk.LEFT, padx=12)
        self.lbl_rssi = tk.Label(header, text="RSSI:  -- dBm", font=("Helvetica", 14, "bold"),
                                 fg="#00e676", bg="#1a1c22")
        self.lbl_rssi.pack(side=tk.LEFT, padx=12)
        self.lbl_rate = tk.Label(header, text="0.0 Hz", font=("Helvetica", 12),
                                 fg="#787f95", bg="#1a1c22")
        self.lbl_rate.pack(side=tk.RIGHT, padx=10)
        self.canvas = tk.Canvas(self.root, bg="#121316", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        footer = tk.Frame(self.root, bg="#0d0e11", pady=4, padx=12)
        footer.pack(fill=tk.X, side=tk.BOTTOM)
        self.lbl_status = tk.Label(footer, text=f"Port: {self.port_path} @ {self.baud} baud | Tag: Waiting...",
                                   font=("Courier", 10), fg="#636b7e", bg="#0d0e11")
        self.lbl_status.pack(side=tk.LEFT)

    def _reader_worker(self):
        log_f = None
        w = None
        if self.log_path:
            log_f = open(self.log_path, "w", newline="", encoding="utf-8", errors="replace")
            w = csv.writer(log_f)
            w.writerow(["kind", "host_time", "instance", "rssi", "az", "el", "channel", "anchor", "ts_ms", "counter"])
        try:
            port = open_port(self.port_path, self.baud)
            while self.running.is_set():
                raw = port.read_line(time.perf_counter() + 0.1)
                if raw is None:
                    continue
                text = raw.decode("ascii", "replace").strip()
                if not text:
                    continue
                if text.startswith("+UUDF:"):
                    d = parse_uudf(text)
                    if d:
                        self.data_queue.put(("A", d))
                        if w:
                            w.writerow(["A", "%.3f" % time.time(), d["instance"], d["rssi"], d["az"],
                                        d["el"], d["channel"], d["anchor"], d["ts_ms"], d["counter"]])
                            log_f.flush()
                elif text.startswith("+UUDFP:"):
                    d = parse_uudfp(text)
                    if d:
                        self.data_queue.put(("P", d))
        finally:
            if log_f:
                log_f.close()
            try:
                port.close()
            except Exception:
                pass

    def _tick(self):
        updated = False
        now = time.time()
        while not self.data_queue.empty():
            kind, d = self.data_queue.get_nowait()
            if kind == "A":
                self.current_az = float(d["az"])
                self.current_el = float(d["el"])
                self.current_rssi = int(d["rssi"])
                self.current_inst = d["instance"]
                self.counter += 1
                self.last_packet_time = now
                self.packet_times.append(now)
                # Exponential smoothing filter (alpha = 0.35)
                self.smoothed_az += 0.35 * (self.current_az - self.smoothed_az)
                self.smoothed_el += 0.35 * (self.current_el - self.smoothed_el)
                updated = True
        self.packet_times = [t for t in self.packet_times if now - t <= 2.0]
        hz = len(self.packet_times) / 2.0 if self.packet_times else 0.0
        dir_label = "CENTER"
        if self.smoothed_az > 2.0:
            dir_label = "RIGHT"
        elif self.smoothed_az < -2.0:
            dir_label = "LEFT"
        self.lbl_az.config(text=f"AZIMUTH: {self.smoothed_az:+5.1f}° [{dir_label}]")
        self.lbl_el.config(text=f"ELEVATION: {self.smoothed_el:4.1f}°")
        self.lbl_rssi.config(text=f"RSSI: {self.current_rssi:3d} dBm")
        self.lbl_rate.config(text=f"{hz:4.1f} Hz")
        self.lbl_status.config(text=f"Port: {self.port_path} @ {self.baud} | Tag: {self.current_inst} | Pkts: {self.counter}")
        self._draw_radar()
        if self.running.is_set():
            self.root.after(20, self._tick)

    def _draw_radar(self):
        self.canvas.delete("all")
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        if w < 100 or h < 100:
            return
        cx = w / 2.0
        cy = h - 60.0
        radius = min(cx - 50.0, cy - 40.0)
        rssi_levels = [("-30dBm", 0.30), ("-50dBm", 0.55), ("-70dBm", 0.80), ("-90dBm", 1.00)]
        for label, fraction in rssi_levels:
            r = radius * fraction
            self.canvas.create_arc(cx - r, cy - r, cx + r, cy + r,
                                   start=0, extent=180, style=tk.ARC,
                                   outline="#262a34", width=1, dash=(3, 3))
            self.canvas.create_text(cx + 8, cy - r + 8, text=label, fill="#404656", font=("Helvetica", 8))
        for angle in range(-90, 91, 30):
            rad = math.radians(angle)
            x_end = cx + radius * math.sin(rad)
            y_end = cy - radius * math.cos(rad)
            color = "#3a4152" if angle == 0 else "#212530"
            width = 2 if angle == 0 else 1
            self.canvas.create_line(cx, cy, x_end, y_end, fill=color, width=width)
            x_lbl = cx + (radius + 20) * math.sin(rad)
            y_lbl = cy - (radius + 20) * math.cos(rad)
            lbl_txt = f"{angle:+}°" if angle != 0 else "0° (Boresight)"
            self.canvas.create_text(x_lbl, y_lbl, text=lbl_txt, fill="#7b849b", font=("Helvetica", 9, "bold"))
        bw, bh = 80, 16
        self.canvas.create_rectangle(cx - bw / 2, cy, cx + bw / 2, cy + bh, fill="#1c202a", outline="#00e5ff", width=2)
        self.canvas.create_text(cx, cy + bh / 2, text="ANT-B10 ARRAY", fill="#00e5ff", font=("Helvetica", 8, "bold"))
        raw_rad = math.radians(self.current_az)
        rx = cx + radius * math.sin(raw_rad)
        ry = cy - radius * math.cos(raw_rad)
        self.canvas.create_line(cx, cy, rx, ry, fill="#ff1744", width=1, dash=(2, 2))
        sm_rad = math.radians(self.smoothed_az)
        nx = cx + radius * math.sin(sm_rad)
        ny = cy - radius * math.cos(sm_rad)
        self.canvas.create_line(cx, cy, nx, ny, fill="#00e5ff", width=3)
        clamped_rssi = max(-95, min(-35, self.current_rssi))
        dist_factor = 0.25 + 0.70 * ((-35 - clamped_rssi) / 60.0)
        bx = cx + (radius * dist_factor) * math.sin(sm_rad)
        by = cy - (radius * dist_factor) * math.cos(sm_rad)
        self.canvas.create_oval(bx - 12, by - 12, bx + 12, by + 12, fill="", outline="#00e5ff", width=1)
        self.canvas.create_oval(bx - 6, by - 6, bx + 6, by + 6, fill="#ffea00", outline="#ffffff", width=1)
        ex = w - 40
        ey_top = 80
        ey_bot = cy
        eh = ey_bot - ey_top
        self.canvas.create_line(ex, ey_top, ex, ey_bot, fill="#262a34", width=4)
        self.canvas.create_text(ex, ey_top - 12, text="EL", fill="#7b849b", font=("Helvetica", 8, "bold"))
        self.canvas.create_text(ex + 18, ey_top, text="90°", fill="#404656", font=("Helvetica", 7))
        self.canvas.create_text(ex + 18, ey_bot, text="0°", fill="#404656", font=("Helvetica", 7))
        el_frac = max(0.0, min(1.0, self.smoothed_el / 90.0))
        el_y = ey_bot - (eh * el_frac)
        self.canvas.create_rectangle(ex - 8, el_y - 3, ex + 8, el_y + 3, fill="#00e676", outline="")

    def _on_close(self):
        self.running.clear()
        self.root.destroy()

def cmd_gui(a):
    if tk is None:
        print("tkinter is required for the GUI. On Linux / Raspberry Pi, run:\n  sudo apt install python3-tk")
        return 1
    root = tk.Tk()
    app = AoARadarApp(root, a.port, a.baud, a.log)
    root.mainloop()
    return 0

def cmd_at_test(a):
    port = open_port(a.port, a.baud)
    cmds = a.cmds or DEFAULT_CMDS
    log_path = a.log or time.strftime("at_test_%Y%m%d_%H%M%S.csv")
    lat = {c: [] for c in cmds}
    per = {c: {"OK": 0, "ERROR": 0, "TIMEOUT": 0} for c in cmds}
    n = {"total": 0, "ok": 0, "error": 0, "timeout": 0, "garbled": 0, "corrupted": 0}
    examples = []
    print("port=%s baud=%d count=%d char-delay=%.1f ms cmd-delay=%.0f ms cmds=%s" % (
        a.port, a.baud, a.count, CHAR_DELAY * 1000, CMD_DELAY * 1000, cmds))
    aborted = False
    try:
        with open(log_path, "w", newline="", encoding="utf-8", errors="replace") as f:
            w = csv.writer(f)
            w.writerow(["iter", "time", "cmd", "status", "latency_ms", "garbled",
                        "echo_ok", "response", "rx_hex", "urcs"])
            for i in range(a.count):
                for c in cmds:
                    status, lines, dt, garbled, urcs = send_at(port, c, a.timeout)
                    echo_ok = port.last_echo_ok
                    n["total"] += 1
                    n[status.lower()] += 1
                    per[c][status] += 1
                    if garbled:
                        n["garbled"] += 1
                    if status != "OK" and not echo_ok:
                        n["corrupted"] += 1
                    if status == "OK":
                        lat[c].append(dt * 1000.0)
                    elif len(examples) < 8:
                        echoed = [ln for ln in lines][:1]
                        examples.append("%s -> %s  echo=%s" % (c, status, echoed or "(none)"))
                    w.writerow([i + 1, "%.3f" % time.time(), c, status, "%.2f" % (dt * 1000.0),
                                int(garbled), int(echo_ok), " | ".join(lines), rx_hex(port),
                                " | ".join(urcs)])
                    f.flush()
                    if CMD_DELAY > 0:
                        time.sleep(CMD_DELAY)
                if (i + 1) % 50 == 0:
                    print("  %d/%d  ok=%d error=%d timeout=%d garbled=%d" % (
                        i + 1, a.count, n["ok"], n["error"], n["timeout"], n["garbled"]),
                        flush=True)
                if n["total"] >= 5 and n["ok"] == 0:
                    print("\nNo valid response in the first %d commands. Check:" % n["total"])
                    print("  - TX/RX are crossed (FTDI TXO -> ANT pin 18, FTDI RXI -> ANT pin 16)")
                    print("  - GND connected, 3V3 on ANT pin 2, ANT pin 14 (CTS) tied to GND")
                    print("  - baud rate is 115200 (factory default), --port is correct")
                    aborted = True
                    break
    finally:
        port.close()
    print("\n===== summary =====")
    print("sent=%(total)d ok=%(ok)d error=%(error)d timeout=%(timeout)d garbled=%(garbled)d" % n)
    failed = n["error"] + n["timeout"]
    if failed:
        print("failed commands: %d, of which the anchor did NOT echo our command intact: %d" % (
            failed, n["corrupted"]))
    for c in cmds:
        p = per[c]
        v = lat[c]
        extra = ""
        if v:
            extra = "  latency min=%.1f mean=%.1f p95=%.1f max=%.1f ms" % (
                min(v), statistics.mean(v), pct(v, 95), max(v))
        print("  %-12s ok=%-4d error=%-4d timeout=%-4d%s" % (c, p["OK"], p["ERROR"], p["TIMEOUT"], extra))
    if examples:
        print("\nfirst failures:")
        for e in examples:
            print("  " + e)
    print("log: %s" % log_path)
    all_ok = n["ok"] == n["total"] and n["garbled"] == 0 and not aborted
    print("RESULT: %s" % ("PASS" if all_ok else "FAIL"))
    return 0 if all_ok else 1

def is_hex(s, n):
    return len(s) == n and all(ch in "0123456789abcdefABCDEF" for ch in s)

def run_cmd(port, cmd, retries=0):
    ok, lines, attempts = send_checked(port, cmd, 3.0, retries)
    print("> %s" % cmd)
    for ln in lines:
        print("    %s" % ln)
    if ok:
        print("    -> OK" + (" (after %d attempts)" % attempts if attempts > 1 else ""))
    else:
        print("    -> FAILED" + ("" if port.last_echo_ok else " (anchor did not receive the command intact)"))
    return ok

def cmd_configure(a):
    if a.namespace and not is_hex(a.namespace, 20):
        print("namespace must be 20 hex characters (10 bytes)")
        return 2
    for i in a.instance or []:
        if not is_hex(i, 12):
            print("instance id must be 12 hex characters (6 bytes): %s" % i)
            return 2
    groups = []
    if a.namespace:
        groups.append(["AT+UDFFILT=1,1", 'AT+UDFFILT=1,2,"%s"' % a.namespace])
    if a.instance:
        groups.append(["AT+UDFFILT=2,1"] + ['AT+UDFFILT=2,2,"%s"' % i for i in a.instance])
    groups.append(["AT+UDFCFG=9,0"])
    if a.enable:
        groups.append(["AT+UDFENABLE=1"])
    verify = ["AT+UDFFILT=1", "AT+UDFFILT=2", "AT+UDFCFG?"]
    if a.dry_run:
        print("Would send:")
        for c in [c for g in groups for c in g] + verify + (["AT&W", "AT+CPWROFF"] if a.save else []):
            print("  " + c)
        return 0
    port = open_port(a.port, a.baud)
    ok = True
    try:
        for g in groups:
            for attempt in range(1, 4):
                if all(run_cmd(port, c, retries=0) for c in g):
                    break
                print("   a character was lost on the way to the anchor; redoing this step (%d/3)" % attempt)
            else:
                ok = False
                print("Stopped. Nothing was saved. It is safe to run the same command again.")
                break
            time.sleep(0.05)
        if ok:
            print("\n-- read back --")
            for c in verify:
                run_cmd(port, c, retries=3)
                time.sleep(0.05)
            if a.save:
                print("\n-- saving (all settings above were received intact) --")
                for c in ["AT&W", "AT+CPWROFF"]:
                    run_cmd(port, c, retries=3)
            else:
                print("\nNothing is stored yet. Add --save to run AT&W + AT+CPWROFF.")
    finally:
        port.close()
    return 0 if ok else 1

def cmd_send(a):
    port = open_port(a.port, a.baud)
    ok_all = True
    try:
        for c in a.commands:
            ok_all = run_cmd(port, c, retries=0) and ok_all
            time.sleep(0.05)
    finally:
        port.close()
    return 0 if ok_all else 1

def open_and_sync(path, baud, wait=8.0):
    deadline = time.time() + wait
    while time.time() < deadline:
        try:
            p = open_port(path, baud)
        except (OSError, ValueError):
            time.sleep(0.5)
            continue
        if send_at(p, "AT", 1.0)[0] == "OK":
            return p
        p.close()
        time.sleep(0.5)
    return None

def set_baud_stored(port, baud, flow):
    ok, _, _ = send_checked(port, "AT+UMRS=%d,%d" % (baud, flow), 3.0, retries=3)
    if not ok:
        print("  AT+UMRS was not received intact; nothing saved.")
        return False
    for c in ["AT&W", "AT+CPWROFF"]:
        ok, _, _ = send_checked(port, c, 3.0, retries=3)
        if not ok:
            print("  command failed: %s" % c)
            return False
    return True

def cmd_baud_test(a):
    port = open_and_sync(a.port, a.baud, 3.0)
    if port is None:
        print("No response at %d baud. Fix the connection first (run at-test)." % a.baud)
        return 1
    current = a.baud
    results = []
    print("NOTE: each step stores the new baud rate in the anchor (the manual requires")
    print("      AT&W + AT+CPWROFF). The tool restores %d baud, flow control on, at the end." % a.baud)
    try:
        for b in a.bauds:
            print("\n== %d baud ==" % b)
            if not set_baud_stored(port, b, 0):
                results.append((b, "set failed"))
                break
            port.close()
            time.sleep(2.0)
            port = open_and_sync(a.port, b)
            if port is None:
                print("  anchor did not answer at %d baud" % b)
                results.append((b, "no answer"))
                break
            current = b
            fails, lat = 0, []
            for _ in range(a.count):
                st, _, dt, garbled, _ = send_at(port, "AT", 1.0)
                if st != "OK" or garbled:
                    fails += 1
                else:
                    lat.append(dt * 1000.0)
                time.sleep(CMD_DELAY)
            print("  %d/%d ok, mean latency %.1f ms" % (
                a.count - fails, a.count, statistics.mean(lat) if lat else 0.0))
            results.append((b, "ok" if fails == 0 else "%d failures" % fails))
    finally:
        if port is None:
            for b in [a.baud] + a.bauds:
                port = open_and_sync(a.port, b, 3.0)
                if port is not None:
                    current = b
                    break
        if port is not None and current != a.baud:
            print("\nRestoring %d baud..." % a.baud)
            set_baud_stored(port, a.baud, 1)
        if port is not None:
            port.close()
    print("\n===== summary =====")
    for b, st in results:
        print("%8d baud: %s" % (b, st))
    return 0 if results and all(st == "ok" for _, st in results) else 1

def cmd_fake_anchor(a):
    if os.name == "nt":
        print("fake-anchor needs Linux or macOS.")
        return 1
    master, slave = os.openpty()
    tty.setraw(slave)
    print("Fake anchor ready. Use this port:  %s" % os.ttyname(slave))
    print("Emitting +UUDF at %.0f Hz; drop-rate=%.2f (every byte), burst-drop=%.2f "
          "(bytes arriving <1 ms apart). Ctrl+C to stop." % (a.rate, a.drop_rate, a.burst_drop))
    cfg = ["+UDFCFG:1,0", '+UDFCFG:2,""', "+UDFCFG:3,1", '+UDFCFG:4,"80A197B210EC"',
           "+UDFCFG:5,1", "+UDFCFG:6,2", "+UDFCFG:7,0", "+UDFCFG:8,1", "+UDFCFG:9,1000",
           "+UDFCFG:10,20", "+UDFCFG:11,0", "+UDFCFG:12,0", "+UDFCFG:13,1", "+UDFCFG:14,1",
           "+UDFCFG:15,0"]
    line = b""
    t0 = time.time()
    next_emit = t0
    last_byte = 0.0
    counter = 0
    try:
        while True:
            r, _, _ = select.select([master], [], [], 0.005)
            if r:
                for ch in os.read(master, 4096):
                    now = time.perf_counter()
                    gap = now - last_byte
                    last_byte = now
                    if random.random() < a.drop_rate:
                        continue
                    if gap < 0.001 and random.random() < a.burst_drop:
                        continue
                    if ch != 13:
                        line += bytes([ch])
                        os.write(master, bytes([ch]))
                        continue
                    cmd = line.decode("ascii", "replace").strip().upper()
                    line = b""
                    out = "\r\n"
                    if cmd == "AT" or cmd.startswith(("AT+UMRS=", "AT&W", "AT+CPWROFF", "AT+UDFFILT",
                                                       "AT+UDFENABLE", "AT+UDFCFG=")):
                        out += "OK\r\n"
                    elif cmd == "AT+GMR":
                        out += '"3.2.0-002"\r\nOK\r\n'
                    elif cmd == "AT+UMRS?":
                        out += "+UMRS:115200,1\r\nOK\r\n"
                    elif cmd == "AT+UDFCFG?":
                        out += "".join(c + "\r\n" for c in cfg) + "OK\r\n"
                    else:
                        out += "ERROR\r\n"
                    os.write(master, out.encode("ascii"))
            now = time.time()
            if now >= next_emit:
                next_emit += 1.0 / a.rate
                counter += 1
                az = int(-25 + 50 * math.sin((now - t0) * 0.8) + (random.random() - 0.5) * 4)
                el = int(35 + 15 * math.cos((now - t0) * 0.5))
                msg = '+UUDF:000000000001,%d,%d,%d,0,39,"CCF9578E0D89","",%d,%d\r\n' % (
                    -45 + random.randint(-4, 4), az, el, int((now - t0) * 1000), counter)
                if counter % 10 == 0:
                    msg += "+UUDFP:000000000001,0102030405\r\n"
                os.write(master, msg.encode("ascii"))
    except KeyboardInterrupt:
        pass
    return 0

def main():
    ap = argparse.ArgumentParser(description="ANT-B10 serial helper & AoA Visualizer")
    sub = ap.add_subparsers(dest="cmd")
    def add_port(p):
        p.add_argument("--port", required=True, help="e.g. COM3 or /dev/ttyUSB0")
        p.add_argument("--baud", type=int, default=115200)
        p.add_argument("--char-delay", type=float, default=2.0,
                       help="ms between the characters of a command (default 2, 0 = send at once)")
        p.add_argument("--rtscts", action="store_true",
                       help="use host hardware flow control (only if anchor pin 12 RTS is wired to FTDI CTS)")
    sub.add_parser("ports", help="list serial ports").set_defaults(fn=cmd_ports)
    p = sub.add_parser("at-test", help="AT command loop test")
    add_port(p)
    p.add_argument("--count", type=int, default=1000)
    p.add_argument("--timeout", type=float, default=2.0)
    p.add_argument("--delay", type=float, default=20.0, help="ms between commands (default 20)")
    p.add_argument("--cmds", nargs="*", help="override the command list")
    p.add_argument("--log")
    p.set_defaults(fn=cmd_at_test)
    p = sub.add_parser("configure", help="set filter / +UUDFP rate")
    add_port(p)
    p.add_argument("--namespace", help="20 hex chars; anchor default is " + DEFAULT_NAMESPACE)
    p.add_argument("--instance", nargs="*", help="12 hex chars each, e.g. 000000000001")
    p.add_argument("--enable", action="store_true", help="also send AT+UDFENABLE=1")
    p.add_argument("--save", action="store_true", help="AT&W then AT+CPWROFF (reboots anchor)")
    p.add_argument("--dry-run", action="store_true")
    p.set_defaults(fn=cmd_configure)
    p = sub.add_parser("send", help="send AT commands and print the replies (no retries)")
    add_port(p)
    p.add_argument("commands", nargs="+", help='e.g. "AT+UDFTAGS?" "AT+UDFCFG=9"')
    p.set_defaults(fn=cmd_send)
    p = sub.add_parser("monitor", help="print and log +UUDF / +UUDFP")
    add_port(p)
    p.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl+C")
    p.add_argument("--raw", action="store_true")
    p.add_argument("--log")
    p.set_defaults(fn=cmd_monitor)
    p = sub.add_parser("gui", help="launch live polar radar GUI for real-time tag tracking")
    add_port(p)
    p.add_argument("--log", help="optional CSV log file path")
    p.set_defaults(fn=cmd_gui)
    p = sub.add_parser("baud-test", help="test higher baud rates (stores them, then restores)")
    add_port(p)
    p.add_argument("--bauds", type=int, nargs="*", default=[230400, 460800, 921600])
    p.add_argument("--count", type=int, default=100)
    p.set_defaults(fn=cmd_baud_test)
    p = sub.add_parser("fake-anchor", help="fake ANT-B10 for self-test")
    p.add_argument("--rate", type=float, default=10.0, help="+UUDF per second")
    p.add_argument("--drop-rate", type=float, default=0.0, help="probability a byte is lost")
    p.add_argument("--burst-drop", type=float, default=0.0,
                   help="probability a byte is lost when it follows the previous byte within 1 ms")
    p.set_defaults(fn=cmd_fake_anchor)
    a = ap.parse_args()
    if not getattr(a, "fn", None):
        ap.print_help()
        return 2
    global CHAR_DELAY, CMD_DELAY, RTSCTS
    CHAR_DELAY = getattr(a, "char_delay", 2.0) / 1000.0
    CMD_DELAY = getattr(a, "delay", 20.0) / 1000.0
    RTSCTS = getattr(a, "rtscts", False)
    return a.fn(a)

if __name__ == "__main__":
    sys.exit(main())


#Implementation approach inspired by ChatGPT