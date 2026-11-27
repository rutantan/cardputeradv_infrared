# IR remote for M5Stack Cardputer (ADV) - UIFlow2 MicroPython
# Based on github.com/ndrnmnk/mh_infrared for MicroHydra.
# Used github.com/meloncookie/RemotePy UpyIrRx.py and UpyIrTx.py
#
# Keys: ;=up  .=down  Enter=select  (` or Esc)=back  Backspace=delete (text entry)

import os
import esp32
import M5
from M5 import *
from hardware import sdcard, MatrixKeyboard
import machine
from machine import Pin, disable_irq, enable_irq
from time import sleep_ms
from micropython import const
import time

# IR RX class for ESP32 & RaspberryPi pico from github.com/meloncookie/RemotePy
class UpyIrRx():
    # Default record stop condition
    WAIT_MS_DEFAULT  = const(5000)   # [ms]
    BLANK_MS_DEFAULT = const(200)    # [ms]
    MAX_DEFAULT      = const(1023)
    # Binary bytes per sample
    UNIT_BYTES = const(3)

    # Record mode
    MODE_STAND_BY  = const(0)    # stop recording
    MODE_DONE_OK   = const(1)
    MODE_DONE_NG   = const(2)
    MODE_READY     = const(3)    # run recording
    MODE_RECORDING = const(4)

    # Error code
    ERROR_NONE        = const(0)
    ERROR_NO_DATA     = const(1)
    ERROR_OVERFLOW    = const(2)
    ERROR_START_POINT = const(3)
    ERROR_END_POINT   = const(4)
    ERROR_TIMEOUT     = const(5)

    def __init__(self, pin, max_size=0, idle_level=1):
        self._pin = pin
        if max_size <= 0:
            self._max_size = UpyIrRx.MAX_DEFAULT
        else:
            if max_size % 2 == 0:
                self._max_size = max_size + 1
            else:
                self._max_size = max_size
        if idle_level:
            self._idle_level = 1
        else:
            self._idle_level = 0
        self._buffer = bytearray(self._max_size * UpyIrRx.UNIT_BYTES)
        self._record_size = 0
        self._mode = UpyIrRx.MODE_STAND_BY
        self._error = UpyIrRx.ERROR_NONE
        self._now = 0
        self._last = 0
        self._stop_size = 0
        dmy = self._pin.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._callback)

    def get_mode(self):
        return(self._mode)

    def get_error_code(self):
        return(self._error)

    def get_record_buffer(self):
        if self._mode == UpyIrRx.MODE_DONE_OK:
            return(self._buffer)
        else:
            return(b'')

    def get_record_size(self):
        if self._mode == UpyIrRx.MODE_DONE_OK:
            return(self._record_size)
        else:
            return(0)

    def get_encode_bytes(self):
        return(UpyIrRx.UNIT_BYTES)

    def get_record_list(self):
        if self._mode == UpyIrRx.MODE_DONE_OK:
            return([int.from_bytes(self._buffer[i*UpyIrRx.UNIT_BYTES: (i+1)*UpyIrRx.UNIT_BYTES], 'little') for i in range(self._record_size)])
        else:
            return([])

    def get_calibrate_list(self):
        top32 = [9999]*32
        for i in range(self._record_size if self._record_size < 32 else 32):
            top32[i] = int.from_bytes(self._buffer[i*UpyIrRx.UNIT_BYTES: (i+1)*UpyIrRx.UNIT_BYTES], 'little')
        min_interval = min(top32)
        for i in range(31):
            if top32[i] < min_interval*1.4 and top32[i+1] < min_interval*1.4:
                basic_time = (top32[i]+top32[i+1]) // 2
                break
        else:
            return([])
        return([round(int.from_bytes(self._buffer[i*UpyIrRx.UNIT_BYTES: (i+1)*UpyIrRx.UNIT_BYTES], 'little')/basic_time)*basic_time for i in range(self._record_size)])

    def record(self, wait_ms=0, blank_ms=0, stop_size=0):
        if wait_ms <= 0:
            _wait_ms = UpyIrRx.WAIT_MS_DEFAULT
        else:
            _wait_ms = wait_ms
        if blank_ms <= 0:
            _blank_us = UpyIrRx.BLANK_MS_DEFAULT*1000
        else:
            _blank_us = blank_ms*1000
        if stop_size <= 0:
            self._stop_size = self._max_size
        else:
            if stop_size % 2 == 0:
                self._stop_size = stop_size + 1
            else:
                self._stop_size = stop_size
            if self._stop_size > self._max_size:
                self._stop_size = self._max_size
        self._record_size = 0
        self._error = UpyIrRx.ERROR_NONE
        if self._pin.value() != self._idle_level:
            self._mode = UpyIrRx.MODE_DONE_NG
            self._error = UpyIrRx.ERROR_START_POINT
            self._record_size = 0
            return(self._error)
        # begin recording
        self._mode = UpyIrRx.MODE_READY
        _start_us = time.ticks_us()
        time.sleep_ms(_wait_ms)
        # judgement
        if self._mode == UpyIrRx.MODE_DONE_NG:
            return(self._error)
        elif self._mode == UpyIrRx.MODE_DONE_OK:
            return(self._error)
        # begin critical
        irq_state = disable_irq()
        if self._mode == UpyIrRx.MODE_READY:
            self._mode = UpyIrRx.MODE_DONE_NG
            self._error = UpyIrRx.ERROR_NO_DATA
            self._record_size = 0
        elif time.ticks_diff(self._last, _start_us) + _blank_us > _wait_ms*1000:
            # < self._mode == UpyIrRx.MODE_RECORDING >
            self._mode = UpyIrRx.MODE_DONE_NG
            self._error = UpyIrRx.ERROR_TIMEOUT
            self._record_size = 0
        else:
            for i in range(self._record_size):
                if int.from_bytes(self._buffer[i*UpyIrRx.UNIT_BYTES: (i+1)*UpyIrRx.UNIT_BYTES], 'little') >= _blank_us:
                    self._record_size = i
                    break
            if self._record_size % 2 == 0:
                self._mode = UpyIrRx.MODE_DONE_NG
                self._error = UpyIrRx.ERROR_END_POINT
                self._record_size = 0
            else:
                self._mode = UpyIrRx.MODE_DONE_OK
                self._error = UpyIrRx.ERROR_NONE
        enable_irq(irq_state)
        # end critial
        return(self._error)

    def _callback(self, p):
        if self._mode == UpyIrRx.MODE_READY:
            self._last = time.ticks_us()
            self._mode = UpyIrRx.MODE_RECORDING
        elif self._mode == UpyIrRx.MODE_RECORDING:
            self._now = time.ticks_us()
            if self._record_size >= self._max_size:
                self._mode = UpyIrRx.MODE_DONE_NG
                self._error = UpyIrRx.ERROR_OVERFLOW
                self._record_size = 0
                return
            self._buffer[self._record_size*UpyIrRx.UNIT_BYTES: (self._record_size+1)*UpyIrRx.UNIT_BYTES] = time.ticks_diff(self._now, self._last).to_bytes(UpyIrRx.UNIT_BYTES, 'little')
            self._last = self._now
            self._record_size += 1
            if self._record_size >= self._stop_size:
                self._mode = UpyIrRx.MODE_DONE_OK
                self._error = UpyIrRx.ERROR_NONE

# IR TX class for ESP32 & RaspberryPi pico from github.com/meloncookie/RemotePy
class UpyIrTx():

    def __init__(self, ch, pin, freq=38000, duty=99, idle_level=0):
        self._raise = False
        if freq <= 0 or duty <= 0 or duty >= 100 or ch < 0 or ch > 7:
            raise(IndexError())
        if idle_level:
            self._rmt = esp32.RMT(ch, pin=pin, clock_div=80, tx_carrier=(freq, (100-duty), 0), idle_level=True)
            self._posi = 0
        else:
            self._rmt = esp32.RMT(ch, pin=pin, clock_div=80, tx_carrier=(freq, duty, 1), idle_level=False)
            self._posi = 1

    def send_raw(self, signal_tuple):
        # Blocking until transmission
        # Value[us] must be less than 32,768(15bit)
        if signal_tuple:
            self._rmt.write_pulses(signal_tuple, self._posi)
            self._rmt.wait_done(timeout=2000)
        return(True)
    
    def send(self, signal_tuple):
        # Blocking until transmission
        # Value[us] is free
        if not signal_tuple:
            return(True)
        overindex = []
        offsets = []
        cumsum = 0
        len_signal = len(signal_tuple)
        if len_signal % 2 == 0:
            return(False)
        for i in range(len_signal):
            if signal_tuple[i] >= 32768:
                if i % 2 == 0:
                    return(False)
                else:
                    overindex.append(i)
                    offsets.append(cumsum)
                    cumsum = 0
            else:
                cumsum += signal_tuple[i]
        if len(overindex) == 0:
            self._rmt.write_pulses(signal_tuple, self._posi)
            self._rmt.wait_done(timeout=2000)
        else:
            last_index = 0
            for i in range(len(overindex)):
                self._rmt.write_pulses(signal_tuple[last_index: overindex[i]], self._posi)
                time.sleep_us(signal_tuple[overindex[i]]+offsets[i])
                last_index = overindex[i] + 1
            self._rmt.write_pulses(signal_tuple[last_index: len_signal], self._posi)
            self._rmt.wait_done(timeout=2000)
        return(True)

    def send_cls(self, ir_rx):
        # Blocking until transmission
        if ir_rx.get_record_size() != 0:
            return(self.send(ir_rx.get_calibrate_list()))
        else:
            return(False)


# ---------- config ----------
IR_TX_PIN = 44
SCAN_DIR = "/sd/ir/scanned"
colorBlack, colorWhite, colorCyan = 0x000000, 0xFFFFFF, 0x00AAFF
LINE_H = 20
displayWidth, displayHeight = 240, 135

KEY_ENTER = (13, 10)
KEY_BACK = (8, 127)
KEY_ESC = (27, 96)
KEY_UP = (ord(';'),)
KEY_DOWN = (ord('.'),)

M5.begin()
kb = MatrixKeyboard()


# ---------- keyboard ----------
def _release():
    while True:
        kb.tick()
        if not kb.is_pressed():
            return
        sleep_ms(10)


def read_key(block=True):
    """Return key code (int) or None. Blocks until a key unless block=False."""
    while True:
        kb.tick()
        if kb.is_pressed():
            k = kb.get_key()
            _release()
            return k
        if not block:
            return None
        sleep_ms(15)


# ---------- display helpers ----------
def clear(title=None):
    M5.Display.fillScreen(colorBlack)
    if title:
        M5.Display.setFont(Widgets.FONTS.Montserrat18)
        height = (M5.Display.fontHeight(Widgets.FONTS.Montserrat18)) / 2
        width = (M5.Display.textWidth(title[:19], Widgets.FONTS.Montserrat18)) / 2
        centerpointX = (displayWidth/2) - width
        centerpointY = 8 - height
        M5.Display.setCursor(round(centerpointX), round(centerpointY))
        M5.Display.print(title[:19], colorCyan)
    M5.Display.setFont(Widgets.FONTS.Montserrat24)
    M5.Display.setCursor(0, 0)


def popup(msg, wait=True):
    clear()
    # naive word wrap, 19 chars per line
    y, line = 4, ""
    for word in msg.split():
        if len(line) + len(word) + 1 > 19:
            M5.Display.setCursor(0, y)
            M5.Display.print(line, colorWhite)
            y += LINE_H
            line = word
        else:
            line = (line + " " + word).strip()
    M5.Display.setCursor(0, y)
    M5.Display.print(line, colorWhite)
    if wait:
        read_key()


def menu(options, title=""):
    """Scrolling list menu. Returns selected item, or None on Esc."""
    if not options:
        popup("Nothing here")
        return None
    visible = (displayHeight // LINE_H) - (1 if title else 0)
    sel, top = 0, 0
    while True:
        clear(title)
        y0 = LINE_H if title else 0
        for i in range(visible):
            idx = top + i
            if idx >= len(options):
                break
            M5.Display.setCursor(0, y0 + i * LINE_H)
             
            if idx == sel:
                color =  colorCyan
            else:
                color =  colorWhite
            M5.Display.print(str(options[idx])[:19],color)
        k = read_key()
        if k in KEY_UP:
            sel = (sel - 1) % len(options)
        elif k in KEY_DOWN:
            sel = (sel + 1) % len(options)
        elif k in KEY_ENTER:
            return options[sel]
        elif k in KEY_ESC:
            return None
        if sel < top:
            top = sel
        elif sel >= top + visible:
            top = sel - visible + 1
        if sel == 0:
            top = 0
        elif sel == len(options) - 1:
            top = max(0, len(options) - visible)


def text_entry(title="Text"):
    """Returns the string, or None on Esc."""
    buf = ""
    while True:
        clear(title)
        M5.Display.setCursor(0, LINE_H + 4)
        M5.Display.print((buf + "_")[-19:], colorWhite)
        k = read_key()
        if k in KEY_ENTER:
            return buf
        elif k in KEY_ESC:
            return None
        elif k in KEY_BACK:
            buf = buf[:-1]
        elif k is not None and 32 <= k < 127:
            buf += chr(k)


# ---------- filesystem ----------
def is_dir(path):
    try:
        return os.stat(path)[0] & 0x4000 != 0
    except OSError:
        return False


def makedirs(path):
    cur = ""
    for part in path.strip("/").split("/"):
        cur += "/" + part
        if not is_dir(cur):
            try:
                os.mkdir(cur)
            except OSError:
                pass


def mount_sd():
    if is_dir("/sd") and os.listdir("/sd"):
        return True  # already mounted by the firmware
    try:
        sd = sdcard.SDCard(slot=3, width=1, sck=40, miso=39, mosi=14, cs=12, freq=20000000)
        try:
            os.mount(sd, "/sd")
        except AttributeError:
            import vfs
            vfs.mount(sd, "/sd")
        return True
    except Exception as e:
        print("could not mount sd:", e)
        return False


def join(base, name):
    return (base.rstrip("/") + "/" + name) if base != "/" else "/" + name


def parent(path):
    if path in ("", "/"):
        return "/"
    p = "/".join(path.rstrip("/").split("/")[:-1])
    return p or "/"


# ---------- .ir files (raw signals only) ----------
def _hex_bytes(s):
    return [int(x, 16) for x in s.split()]


def nec_frame(address, command, ext=False):
    """Build a raw NEC pulse list (us) from Flipper address/command bytes."""
    a0, c0 = address[0], command[0]
    if ext:   # NECext: 16-bit address, command + its inverse
        b = [a0, address[1], c0, command[1]]
    else:     # NEC: address + inverse, command + inverse
        b = [a0, a0 ^ 0xFF, c0, c0 ^ 0xFF]
    pulses = [9000, 4500]
    for byte in b:
        for i in range(8):                      # LSB first
            pulses.append(560)
            pulses.append(1690 if (byte >> i) & 1 else 560)
    pulses.append(560)                          # final mark
    return pulses


def _finish_signal(sig, out):
    name = sig.get("name")
    if not name:
        return
    t = sig.get("type")
    try:
        if t == "raw" and "data" in sig:
            out[name] = [int(x) for x in sig["data"].split()]
        elif t == "parsed" and sig.get("protocol") in ("NEC", "NECext"):
            out[name] = nec_frame(_hex_bytes(sig["address"]), _hex_bytes(sig["command"]),
                                  sig["protocol"] == "NECext")
    except (KeyError, ValueError, IndexError):
        pass  # skip malformed entry


def load_ir_signals(filename):
    """Reads raw and parsed (NEC/NECext) signals; returns {name: pulse_list}."""
    out, sig = {}, {}
    with open(filename, "r") as f:
        for line in f:
            line = line.strip()
            if line.startswith("#") or ":" not in line:
                continue
            k, v = line.split(":", 1)
            k, v = k.strip(), v.strip()
            if k == "name":
                _finish_signal(sig, out)
                sig = {}
            sig[k] = v
    _finish_signal(sig, out)
    return out


def save_scanned_signal(filename, signal_name, data):
    makedirs(SCAN_DIR)
    path = "{}/{}.ir".format(SCAN_DIR, filename)
    new_file = True
    try:
        new_file = os.stat(path)[6] == 0
    except OSError:
        pass
    with open(path, "a") as f:
        if new_file:
            f.write("Filetype: IR signals file\nVersion: 1\n# Generated by Cardputer IR app")
        f.write("\n#\nname: {}\ntype: raw\nfrequency: 38200\nduty_cycle: 0.330000\ndata: {}".format(
            signal_name, " ".join(map(str, data))))


# ---------- screens ----------
def browse_and_send(tx, start_dir):
    path = start_dir
    while True:
        try:
            entries = sorted(os.listdir(path))
        except OSError:
            popup("Can't read " + path)
            return
        choice = menu([".."] + entries, title=path[-19:] or "/")
        if choice is None:
            if path == start_dir or path == "/":
                return
            path = parent(path)
        elif choice == "..":
            if path == "/":
                return
            path = parent(path)
        else:
            full = join(path, choice)
            if is_dir(full):
                path = full
            elif choice.endswith(".ir"):
                send_from_file(tx, full)
            else:
                popup("Only .ir can be opened here")


def send_signal(tx, data):
    # send_raw() can't take values >= 32768 us (RMT 15-bit limit); send() splits
    # long gaps but rejects even-length lists. Fall back to clamped send_raw().
    if not tx.send(data):
        tx.send_raw([min(v, 32767) for v in data])


def send_from_file(tx, filename):
    try:
        signals = load_ir_signals(filename)
    except Exception as e:
        popup("Load failed: " + str(e))
        return
    if not signals:
        popup("No supported signals")
        return
    names = sorted(signals)
    while True:
        name = menu(names, title="Send signal")
        if name is None:
            return
        send_signal(tx, signals[name])


def scan_remote():
    popup("Connect IR receiver module to Grove. Press Enter when ready")
    pin = menu(["1", "2"], title="Select pin")
    if pin is None:
        return
    rx = UpyIrRx(Pin(int(pin), Pin.IN))
    fname = text_entry("Filename to write")
    if not fname:
        return
    while True:
        clear("Scanning")
        M5.Display.setCursor(0, LINE_H + 4)
        M5.Display.print("Point remote, press", colorWhite)
        M5.Display.setCursor(0, 2 * LINE_H + 4)
        M5.Display.print("a button. Esc=exit", colorWhite)
        rx.record(wait_ms=2000)
        if rx.get_mode() == UpyIrRx.MODE_DONE_OK:
            sig_name = text_entry("Signal name")
            if not sig_name:      # empty or Esc -> back to menu
                return
            save_scanned_signal(fname, sig_name, rx.get_record_list())
        k = read_key(block=False)
        if k in KEY_ESC:
            return


# ---------- main ----------
def main():
    M5.begin()
    sd_ok = mount_sd()
    tx = UpyIrTx(0, Pin(IR_TX_PIN))
    start = "/sd" if sd_ok and is_dir("/sd") else "/"
    try:
        while True:
            choice = menu(["Load file", "Scan remote", "Exit"], title="InfraRed Remote")
            if choice == "Load file":
                browse_and_send(tx, start)
            elif choice == "Scan remote":
                scan_remote()
            elif choice == "Exit":
                machine.reset()
    except Exception as e:
        popup("Error: " + str(e))
        raise


main()