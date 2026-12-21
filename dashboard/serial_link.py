"""Serial link to the STM32 arm firmware (USART2 / ST-LINK virtual COM port).

* Auto-detects the ST-LINK port, auto-reconnects after USB drop-outs.
* "Latest pose wins" streaming with simple flow control (waits for OK/ERR).
* Works in simulation mode when no board is connected (commands are just logged).
"""

from __future__ import annotations

import threading
import time

import serial
import serial.tools.list_ports

from config import BAUDRATE, STREAM_PERIOD_S


class ArmLink:
    def __init__(self, log):
        self._log = log
        self._ser: serial.Serial | None = None
        self._wlock = threading.Lock()
        self.port: str | None = None
        self.want_connected = False
        self.pending = 0
        self.last_send = 0.0
        self.tx = 0
        self.rx_ok = 0
        self.rx_err = 0
        self.reported: list[int] | None = None   # angles from the last "?" reply
        self.last_reply = ""
        self._pose_latest: list[int] | None = None
        self._pose_sent: list[int] | None = None
        self._last_stream = 0.0
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._watchdog, daemon=True).start()

    # ------------------------------------------------------------------ ports
    @staticmethod
    def list_ports():
        out = []
        for p in serial.tools.list_ports.comports():
            desc = f"{p.description or ''} {p.manufacturer or ''}"
            is_stm = (p.vid == 0x0483) or ("STLink" in desc) or ("STM32" in desc) or ("STMicro" in desc)
            out.append({"device": p.device, "description": p.description or p.device, "stm32": bool(is_stm)})
        out.sort(key=lambda d: (not d["stm32"], d["device"]))
        return out

    @property
    def connected(self) -> bool:
        return self._ser is not None

    # ------------------------------------------------------------- connection
    def connect(self, port: str | None = None) -> bool:
        self.want_connected = True
        if port:
            self.port = port
        target = self.port
        if not target:
            ports = self.list_ports()
            stm = [p for p in ports if p["stm32"]]
            target = (stm or ports or [{}])[0].get("device")
        if not target:
            self._log("No serial port found - running in simulation mode", "warn")
            return False
        self.disconnect(keep_wanted=True)
        try:
            ser = serial.Serial(target, BAUDRATE, timeout=0.05, write_timeout=0.3)
            time.sleep(0.05)
            ser.reset_input_buffer()
        except (serial.SerialException, OSError) as exc:
            self._log(f"Could not open {target}: {exc}", "err")
            return False
        self._ser = ser
        self.port = target
        self.pending = 0
        self._pose_sent = None
        self._log(f"Connected to {target} @ {BAUDRATE}", "ok")
        self.send("?")
        return True

    def disconnect(self, keep_wanted: bool = False):
        if not keep_wanted:
            self.want_connected = False
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            if not keep_wanted:
                self._log("Disconnected", "info")

    def _lost(self, exc):
        if self._ser is not None:
            self._log(f"Link lost ({exc}). Auto-reconnecting... (USB brown-out? see CONNECTIONS.md)", "err")
        ser, self._ser = self._ser, None
        try:
            if ser:
                ser.close()
        except Exception:
            pass

    # ------------------------------------------------------------------ send
    def send(self, cmd: str, quiet: bool = False) -> bool:
        cmd = cmd.strip()
        if not quiet:
            self._log(f"> {cmd}" + ("" if self.connected else "  (sim)"), "tx")
        if self._ser is None:
            return False
        try:
            with self._wlock:
                self._ser.write((cmd + "\n").encode("ascii"))
            self.tx += 1
            self.pending += 1
            self.last_send = time.time()
            return True
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)
            return False

    def queue_pose(self, angles):
        """Remember the newest pose; pump() sends it when the link is ready."""
        self._pose_latest = [int(round(a)) for a in angles]

    def pump(self):
        if self._ser is None or self._pose_latest is None:
            return
        now = time.time()
        if self._pose_latest == self._pose_sent or (now - self._last_stream) < STREAM_PERIOD_S:
            return
        if self.pending > 1 and (now - self.last_send) < 0.3:
            return  # board still busy acknowledging, drop to latest-wins
        if self.pending > 1:
            self.pending = 0  # lost acks, resync
        b, s, e, c = self._pose_latest
        if self.send(f"A{b},{s},{e},{c}", quiet=True):
            self._pose_sent = list(self._pose_latest)
            self._last_stream = now

    # --------------------------------------------------------------- threads
    def _reader(self):
        buf = b""
        while True:
            ser = self._ser
            if ser is None:
                time.sleep(0.05)
                buf = b""
                continue
            try:
                chunk = ser.read(256)
            except (serial.SerialException, OSError, TypeError, AttributeError) as exc:
                self._lost(exc)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle_line(line.decode("ascii", "replace").strip())

    def _handle_line(self, line: str):
        if not line:
            return
        self.last_reply = line
        if line == "OK":
            self.rx_ok += 1
            self.pending = max(0, self.pending - 1)
        elif line == "ERR":
            self.rx_err += 1
            self.pending = max(0, self.pending - 1)
            self._log("< ERR", "err")
        elif line.startswith("P"):
            try:
                self.reported = [int(v) for v in line[1:].split(",")]
            except ValueError:
                pass
        else:
            self._log(f"< {line}", "rx")

    def _watchdog(self):
        while True:
            time.sleep(1.5)
            if self.want_connected and self._ser is None:
                ports = [p["device"] for p in self.list_ports()]
                if self.port in ports or (self.port is None and ports):
                    self.connect(self.port)

    def status(self):
        return {
            "connected": self.connected,
            "port": self.port,
            "want_connected": self.want_connected,
            "tx": self.tx,
            "ok": self.rx_ok,
            "err": self.rx_err,
            "pending": self.pending,
            "reported": self.reported,
            "last_reply": self.last_reply,
        }
