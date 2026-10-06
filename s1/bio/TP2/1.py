#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BioBLU - Interface d'acquisition (GEL-4072)
===========================================
Version 4.2

DÃ©pendances : bleak, pyserial, numpy, matplotlib, ttkbootstrap
    pip install bleak pyserial numpy matplotlib ttkbootstrap
"""

from __future__ import annotations

import asyncio
import collections
import csv
import math
import os
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import numpy as np
import serial
import serial.tools.list_ports
from ttkbootstrap import Style

if sys.version_info < (3, 9):
    raise SystemExit("Python 3.9 ou plus rÃ©cent est requis pour ce programme.")

_T0 = time.perf_counter()
TIMING = os.environ.get("BIOBLU_TIMING") == "1" or "--timing" in sys.argv


def _mark(label: str) -> None:
    if TIMING:
        print(f"[{(time.perf_counter() - _T0) * 1000:7.0f} ms] {label}", flush=True)


_mark("imports terminÃ©s")


FigureCanvasTkAgg = None
Figure = None
BleakClient = None
BleakScanner = None


def _matplotlib() -> None:
    global FigureCanvasTkAgg, Figure
    if Figure is None:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg as _canvas
        from matplotlib.figure import Figure as _figure
        FigureCanvasTkAgg, Figure = _canvas, _figure


def _bleak() -> None:
    global BleakClient, BleakScanner
    if BleakClient is None:
        from bleak import BleakClient as _client, BleakScanner as _scanner
        BleakClient, BleakScanner = _client, _scanner


def enable_dpi_awareness() -> None:
    if not sys.platform.startswith("win"):
        return
    try:
        import ctypes

        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
        except Exception:
            ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass


enable_dpi_awareness()


# ---------------------------------------------------------------------------
# Constantes protocole
# ---------------------------------------------------------------------------
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

START_BYTE_SETTINGS = 0xAA
START_BYTE_RAW = 0xBB
START_BYTE_STREAM = 0xCC
END_BYTE_SETTINGS = 0xFF
STREAM_MSG_ID = 0x08       
STREAM_MSG_LEN = 4
STREAM_SCAN_ID = 0x09     
SCAN_CHANNELS = tuple(tuple(c for c in range(6) if m >> c & 1) for m in range(64))

USB_VID = "1915"
USB_PID = "521A"
USB_BAUDRATE = 12_000_000
SERIAL_TIMEOUT_S = 0.05

ADC_FULL_SCALE = 16383.0
ADC_VREF_V = 3.3
ADC_SCALE = ADC_VREF_V / 16383.0
ACC_RANGE_G = 8.0
GYR_RANGE_DPS = 1000.0
MAG_SCALE_UT = 1.0
QUAT_SCALE = 1000.0

N_ADC = 6
N_TOTAL_CHANNELS = 19
MAX_CHANNEL = N_TOTAL_CHANNELS - 1
ADC_NAMES = [f"ADC{i}" for i in range(N_ADC)]
IMU_BUFFER_LEN = 500
DEFAULT_IMU_RATE = 100
DEFAULT_SAMPLE_RATE = 2000
PWM_MIN_HZ = 489
FW_COEF_PER_CHANNEL = 5000
FW_BUFFER_MAX = 35000

ADC_QUEUE_MAX_BATCHES = 4000
WRITE_QUEUE_MAX_BATCHES = 20000
MAX_SAMPLES_PER_FRAME = 2_000_000

UI_PUMP_BUSY_MS = 60           
UI_PUMP_IDLE_MS = 250          
UI_PUMP_MS = UI_PUMP_BUSY_MS
LINK_WATCHDOG_MS = 1000
LINK_STALL_S = 3.0
LINK_LOST_S = 10.0
RECONNECT_ATTEMPTS = 5
RECONNECT_DELAYS = (2, 3, 5, 8, 13)
STOP_DRAIN_MS = 1500
CSV_FLUSH_STEP_MS = 100
CSV_FLUSH_MAX_STEPS = 30

DEFAULT_FPS = 30
FPS_CHOICES = ("auto", "15 fps", "30 fps", "60 fps")
MIN_FRAME_MS, MAX_FRAME_MS = 16, 250
IMU_REFRESH_S = 1 / 30         
RESIZE_DEBOUNCE_MS = 120
SCROLLREGION_DEBOUNCE_MS = 80
LAYOUT_WIDTH_THRESHOLD_PX = 8
STACK_BREAKPOINT_PX = 1000

CSV_HEADER = [
    "ADC0", "ADC1", "ADC2", "ADC3", "ADC4", "ADC5",
    "ACCX", "ACCY", "ACCZ",
    "GYRX", "GYRY", "GYRZ",
    "MAGX", "MAGY", "MAGZ",
    "Q0", "Q1", "Q2", "Q3",
]

FLUSH_SENTINEL = object()


class DevicePacketType:
    COLLECTIONG_CONFIGURATION_REQUEST = 0
    ACQUISITION_REQUEST = 1
    DEVICE_CONFIGURATION_REQUEST = 2
    ADC_CONFIGURATION_REQUEST = 3
    VSET_VOLTAGE_CONFIGURATION = 4
    VREF_VOLTAGE_CONFIGURATION = 5
    IMU_CONFIGURATION = 6
    IMU_AXIS_CONFIGURATION = 7
    REAL_TIME_REQUEST = 8
    ADC_SAMPLE_RATE = 9
    SHIP_MODE = 10
    DIGITAL_GPIO_CONTROL = 11
    DIGITAL_FILTER_CONTROL = 12
    PWM_CONFIGURATION = 13


class DeviceCollectionCommand:
    ADC0_ON, ADC0_OFF = 0, 1
    ADC1_ON, ADC1_OFF = 2, 3
    ADC2_ON, ADC2_OFF = 4, 5
    ADC3_ON, ADC3_OFF = 6, 7
    ADC4_ON, ADC4_OFF = 8, 9
    ADC5_ON, ADC5_OFF = 10, 11
    ADC_OFF = 12


class DevicePinCommand:
    PIN0_ON, PIN0_OFF = 0, 1
    PIN1_ON, PIN1_OFF = 2, 3
    PIN2_ON, PIN2_OFF = 4, 5


class DeviceConfiguration:
    RESET = 0
    START = 1
    STOP = 2
    PAUSE = 3
    RESTART = 4
    WAITING = 5


ADC_COMMANDS = [
    (DeviceCollectionCommand.ADC0_ON, DeviceCollectionCommand.ADC0_OFF),
    (DeviceCollectionCommand.ADC1_ON, DeviceCollectionCommand.ADC1_OFF),
    (DeviceCollectionCommand.ADC2_ON, DeviceCollectionCommand.ADC2_OFF),
    (DeviceCollectionCommand.ADC3_ON, DeviceCollectionCommand.ADC3_OFF),
    (DeviceCollectionCommand.ADC4_ON, DeviceCollectionCommand.ADC4_OFF),
    (DeviceCollectionCommand.ADC5_ON, DeviceCollectionCommand.ADC5_OFF),
]
GPIO_COMMANDS = [
    (DevicePinCommand.PIN0_ON, DevicePinCommand.PIN0_OFF),
    (DevicePinCommand.PIN1_ON, DevicePinCommand.PIN1_OFF),
    (DevicePinCommand.PIN2_ON, DevicePinCommand.PIN2_OFF),
]


CHANNEL_COLORS = ["#0072B2", "#E69F00", "#009E73",
                  "#CC79A7", "#D55E00", "#56B4E9"]
AXIS_COLORS = ["#0072B2", "#D55E00", "#009E73"]

PALETTES = {
    "dark": {
        "theme": ("bootstrap-dark", "darkly"),
        "accent": "#101822", "accent_text": "#e8edf5",
        "surface": "#222831", "text": "#e6e9ef",
        "muted": "#9aa4b2", "grid": "#3a424e", "plot_bg": "#222831",
        "ok": "#2fa96b", "ok_text": "#08130c",
        "warn": "#e0a33c", "warn_text": "#1a1204",
        "bad": "#e56a63", "bad_text": "#1c0806",
        "idle": "#6b7482", "idle_text": "#0d1116",
        "primary": "#4c8ed9", "info": "#3aa9c4",
        "listbox_bg": "#1b2027", "listbox_sel": "#2f3a48",
    },
}
current_theme = "dark"
PAL = PALETTES[current_theme]

USE_ICONS = True
ICONS = {
    "start": "\u25B6", "stop": "\u25A0", "pause": "\u2759\u2759",
    "restart": "\u27F3", "reset": "", "waiting": "",
    "apply": "\u2713", "disconnect": "\u2715", "power": "\u23FB",
    "search": "", "connect": "", "usb": "", "bluetooth": "", "unknown": "",
    "folder": "",
}
BULLET = "\u25CF"     


def ic(key: str, text: str = "") -> str:
    if not USE_ICONS:
        return text
    glyph = ICONS.get(key, "")
    return f"{glyph}  {text}".strip() if text else glyph


def make_app_icon(size: int = 64) -> tk.PhotoImage:
    image = tk.PhotoImage(width=size, height=size)
    bg, wave = CHANNEL_COLORS[0], "#ffffff"
    radius = size // 5
    centre = size / 2
    amplitude = size * 0.22
    empty = "#1c3d5a"
    rows = []
    for y in range(size):
        row = []
        for x in range(size):
            # Coins arrondis : hors du disque de coin -> pixel de fond.
            cx = radius if x < radius else (size - 1 - radius if x > size - 1 - radius else x)
            cy = radius if y < radius else (size - 1 - radius if y > size - 1 - radius else y)
            if (x - cx) ** 2 + (y - cy) ** 2 > radius * radius:
                row.append(empty)
                continue
            phase = (x / size) * 4 * math.pi

            curve = centre - amplitude * math.sin(phase) * (0.4 + 0.6 * (x / size))
            row.append(wave if abs(y - curve) <= max(1.5, size * 0.045) else bg)
        rows.append(" ".join(row))
    image.put("{" + "} {".join(rows) + "}")
    return image


# ---------------------------------------------------------------------------
# Ã‰tat global
# ---------------------------------------------------------------------------
loop = asyncio.new_event_loop()

received_segments = bytearray()
expecting_more_segments = False

data_queue = queue.Queue(maxsize=4000)
adc_data_queue = queue.Queue(maxsize=ADC_QUEUE_MAX_BATCHES)
write_queue = queue.Queue(maxsize=WRITE_QUEUE_MAX_BATCHES)

logging_active = threading.Event()
dropped_batches = 0
last_packet_ts = 0.0

writer_thread = None
data_file = None

window_size = DEFAULT_SAMPLE_RATE
imu_window_size = IMU_BUFFER_LEN
plot_running = False
plot_window = None
plot_hooks = {}

stop_reading = threading.Event()
serial_thread = None
serial_port_name = ""

client = None
available_devices = []
selected_device = None
current_device_settings = None
desired_device_settings = None      
desired_device_address = None      
desired_pwm = (False, 1000, 0)     
config_sync_active = False        
desired_device_address_at_connect = [None]
settings_rx = [0]                   
acquiring = False
device_paused = False  
was_acquiring_before_disconnect = False

stream_buffer = bytearray()

IMU_TRACE_NAMES = {
    6: "ACC_X", 7: "ACC_Y", 8: "ACC_Z",
    9: "GYR_X", 10: "GYR_Y", 11: "GYR_Z",
    12: "MAG_X", 13: "MAG_Y", 14: "MAG_Z",
}


class Link:
    DISCONNECTED = "disconnected"
    CONNECTING = "connecting"
    CONNECTED = "connected"
    STREAMING = "streaming"
    STALLED = "stalled"
    LOST = "lost"
    RECONNECTING = "reconnecting"


LINK_LABELS = {
    Link.DISCONNECTED: ("DÃ©connectÃ©", "idle"),
    Link.CONNECTING: ("Connexionâ€¦", "warn"),
    Link.CONNECTED: ("ConnectÃ©", "ok"),
    Link.STREAMING: ("Acquisition", "ok"),
    Link.STALLED: ("Aucune donnÃ©e", "warn"),
    Link.LOST: ("Liaison perdue", "bad"),
    Link.RECONNECTING: ("Reconnexionâ€¦", "warn"),
}

link_state = Link.DISCONNECTED
link_transport = "bluetooth"
transmission_mode = "UNKNOWN"   # USB / BLUETOOTH : conditionne le dÃ©marrage
reconnect_task = None

ui_mailbox = {}


def post_ui(key: str, payload) -> None:
    ui_mailbox[key] = payload


def safe_config(widget, **kwargs) -> None:
    try:
        widget.config(**kwargs)
    except tk.TclError:
        pass


_widget_cache = {}


def config_if_changed(widget, **kwargs) -> None:
    cache = _widget_cache.get(widget)
    if cache is None:
        cache = _widget_cache[widget] = {}
    changed = {k: v for k, v in kwargs.items() if cache.get(k) != v}
    if changed:
        cache.update(changed)
        safe_config(widget, **changed)


def set_var_if_changed(var, value) -> None:
    try:
        if var.get() != value:
            var.set(value)
    except tk.TclError:
        pass


def put_drop_oldest(target: queue.Queue, item) -> None:
    global dropped_batches
    try:
        target.put_nowait(item)
        return
    except queue.Full:
        pass
    try:
        discarded = target.get_nowait()
        dropped_batches += 1
        if target is adc_data_queue:
            lost_local[0] += len(discarded)
        elif target is write_queue and isinstance(discarded, list):
            lost_csv[0] += len(discarded)
    except queue.Empty:
        pass
    try:
        target.put_nowait(item)
    except queue.Full:
        dropped_batches += 1


def drain_queue(target: queue.Queue) -> None:
    while True:
        try:
            target.get_nowait()
        except queue.Empty:
            return


# ---------------------------------------------------------------------------
# Conversion des Ã©chantillons
# ---------------------------------------------------------------------------
def to_int16(raw: int) -> int:
    raw &= 0xFFFF
    return raw - 0x10000 if raw & 0x8000 else raw


def convert_raw_sample(channel: int, raw: int) -> float:
    if 0 <= channel <= 5:
        return (raw / ADC_FULL_SCALE) * ADC_VREF_V
    if 6 <= channel <= 8:
        return (to_int16(raw) / 32767.0) * ACC_RANGE_G
    if 9 <= channel <= 11:
        return to_int16(raw) * (GYR_RANGE_DPS / 32767.0)
    if 12 <= channel <= 14:
        return to_int16(raw) * MAG_SCALE_UT
    if 15 <= channel <= 18:
        return to_int16(raw) / QUAT_SCALE
    raise ValueError(f"Canal {channel} hors plage valide (0-18)")


def extract_samples(data) -> list:
    return [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]


# ---------------------------------------------------------------------------
# Tampon circulaire
# ---------------------------------------------------------------------------
class RingBuffer:

    __slots__ = ("n", "data", "w")

    def __init__(self, size: int, dtype=np.float32):
        self.n = max(2, int(size))
        self.data = np.zeros(self.n * 2, dtype=dtype)
        self.w = 0

    def extend(self, values) -> None:
        v = np.asarray(values, dtype=self.data.dtype)
        k = v.size
        if k == 0:
            return
        n = self.n
        if k >= n:
            v = v[-n:]
            k = n
        w = self.w
        end = w + k
        if end <= n:
            self.data[w:end] = v
            self.data[w + n:end + n] = v
        else:
            first = n - w
            rest = k - first
            self.data[w:n] = v[:first]
            self.data[w + n:2 * n] = v[:first]
            self.data[:rest] = v[first:]
            self.data[n:n + rest] = v[first:]
        self.w = end % n

    def view(self) -> np.ndarray:
        return self.data[self.w:self.w + self.n]

    def resize(self, size: int) -> None:
        size = max(2, int(size))
        if size != self.n:
            self.n = size
            self.data = np.zeros(size * 2, dtype=self.data.dtype)
            self.w = 0

    def clear(self) -> None:
        self.data[:] = 0
        self.w = 0


adc_channels = {name: RingBuffer(DEFAULT_SAMPLE_RATE) for name in ADC_NAMES}
imu_channels = {name: RingBuffer(IMU_BUFFER_LEN) for name in IMU_TRACE_NAMES.values()}


class SignalTrace:

    __slots__ = ("line", "ring", "block", "groups", "planned_n", "pixels", "_out")

    def __init__(self, line, ring: RingBuffer):
        self.line = line
        self.ring = ring
        self.block = 1
        self.groups = 0
        self.planned_n = 0
        self.pixels = 400
        self._out = None
        self.plan(400)

    def plan(self, pixels=None) -> None:
        if pixels:
            self.pixels = max(40, int(pixels))
        n = self.ring.n
        self.planned_n = n
        target = min(n, self.pixels * 2)
        block = max(1, n // max(1, target // 2))

        if block <= 2 or n // block < 2:
            self.block = 1
            self.groups = 0
            self._out = None
            self.line.set_data(np.arange(n, dtype=np.float32),
                               np.zeros(n, dtype=np.float32))
            return

        groups = n // block
        starts = np.arange(groups, dtype=np.float32) * block
        x = np.empty(groups * 2, dtype=np.float32)
        x[0::2] = starts
        x[1::2] = starts + (block - 1)
        self.block = block
        self.groups = groups
        self._out = np.zeros(groups * 2, dtype=np.float32)
        self.line.set_data(x, self._out)

    def refresh(self) -> None:
        if self.ring.n != self.planned_n:
            self.plan()

        y = self.ring.view()
        if self.block == 1:
            if self.line.get_ydata().shape[0] != y.size:
                self.plan()
            self.line.set_ydata(y)
            return

        usable = self.groups * self.block
        if usable > y.size:
            self.plan()
            if self.block == 1:
                self.line.set_ydata(y)
                return
            usable = self.groups * self.block

        blocks = y[:usable].reshape(self.groups, self.block)
        self._out[0::2] = blocks.min(axis=1)
        self._out[1::2] = blocks.max(axis=1)
        self.line.set_ydata(self._out)


class AxesBlitter:

    def __init__(self, canvas):
        self.canvas = canvas
        self.groups = {}
        self.bg = {}
        canvas.mpl_connect("draw_event", self._on_draw)

    def register(self, axes, artist) -> None:
        artist.set_animated(True)
        self.groups.setdefault(axes, []).append(artist)

    def _on_draw(self, _event=None) -> None:
        canvas = self.canvas
        try:
            self.bg = {axes: canvas.copy_from_bbox(axes.bbox)
                       for axes in self.groups if axes.get_visible()}
            for axes, artists in self.groups.items():
                if axes.get_visible():
                    for artist in artists:
                        axes.draw_artist(artist)
        except Exception:
            self.bg = {}

    def invalidate(self) -> None:
        self.bg = {}

    def update(self, axes_iterable) -> None:
        canvas = self.canvas
        if not self.bg:
            canvas.draw_idle()
            return
        try:
            for axes in axes_iterable:
                background = self.bg.get(axes)
                if background is None or not axes.get_visible():
                    continue
                canvas.restore_region(background)
                for artist in self.groups.get(axes, ()):
                    axes.draw_artist(artist)
                canvas.blit(axes.bbox)
        except Exception:
            self.bg = {}
            canvas.draw_idle()


# ---------------------------------------------------------------------------
# Statistiques
# ---------------------------------------------------------------------------
class Statistics:
    def __init__(self):
        self.samples_collected = [0] * N_ADC
        self.samples_sended = [0] * N_ADC
        self.samples_missed = [0] * N_ADC
        self.num_samples = 0
        self.missed_samples = 0


def deserialize_statistics(data):
    """DÃ©code la trame 0x02 : 18 entiers 32 bits (collectÃ©s, envoyÃ©s, perdus
    pour six canaux) puis deux totaux, soit 80 octets (size_t = 4 o sur BioBLU)."""
    if len(data) < 18 * 4:
        stats_reject[0] += 1
        stats_reject[1] = len(data)
        return None
    stats = Statistics()
    values = struct.unpack_from("<18I", data, 0)
    stats.samples_collected = list(values[0:6])
    stats.samples_sended = list(values[6:12])
    stats.samples_missed = list(values[12:18])
    if len(data) >= 80:
        stats.num_samples, stats.missed_samples = struct.unpack_from("<2I", data, 72)
    else:
        stats.num_samples = sum(stats.samples_sended)
        stats.missed_samples = sum(stats.samples_missed)
    return stats


live_counts = [0] * N_TOTAL_CHANNELS      
device_collected = [0] * N_ADC
device_sended = [0] * N_ADC
device_missed = [0] * N_ADC
device_total = [0, 0]                     
device_frames = [0]                      
device_seen = [False]
stats_inbox = collections.deque()        

live_lock = threading.Lock()
live_frames = collections.deque(maxlen=120)   
LIVE_FRAME_STALE_S = 3.0

RATE_WINDOW_S = 30.0
RATE_MIN_SPAN_S = 5.0
RATE_MIN_BURSTS = 4
rate_lock = threading.Lock()
IMU_GROUPS = (("ACC", 6), ("GYR", 9), ("MAG", 12), ("QUAT", 15))
IMU_ROW = {first: N_ADC + k for k, (_n, first) in enumerate(IMU_GROUPS)}
rate_points = [collections.deque(maxlen=20000) for _ in range(N_ADC + len(IMU_GROUPS))]


lost_local = [0]        
lost_csv = [0]          
resync_bytes = [0]     
rx_bytes = [0]         
mtu_size = [0]          
_rate_mark = [0.0, 0]   
link_rate = [0.0]      
frame_counts = {"settings": 0, "stats": 0, "battery": 0,
                "stream": 0, "raw": 0, "unknown": 0, "orphan": 0}
stats_reject = [0, 0]   
LIVE_STATS_MS = 400


def clear_rate_history() -> None:
    with rate_lock:
        for points in rate_points:
            points.clear()
    with live_lock:
        live_frames.clear()


def deserialize_live_statistics(data):
    """Trame 0x05 : 18 x uint32 (collectÃ©s, envoyÃ©s, perdus) + retard en ms."""
    if len(data) < 19 * 4:
        return None
    values = struct.unpack_from("<19I", data, 0)
    return (list(values[0:6]), list(values[6:12]), list(values[12:18]), values[18])


def _live_device_view():
    with live_lock:
        frames = list(live_frames)
    if not frames or time.monotonic() - frames[-1][0] > LIVE_FRAME_STALE_S:
        return None, None
    rates = None
    if len(frames) >= 5 and frames[-1][0] - frames[0][0] >= 4.0:
        t = np.array([f[0] for f in frames])
        t = t - t.mean()
        denominator = float(np.dot(t, t))
        if denominator > 0:
            rates = []
            for i in range(N_ADC):
                n = np.array([f[1][i] for f in frames], dtype=np.float64)
                rates.append(float(np.dot(t, n - n.mean())) / denominator)
    return frames[-1], rates


def update_statistics_display(_payload=None) -> None:
    while stats_inbox:
        stats = stats_inbox.popleft()
        for i in range(N_ADC):
            device_collected[i] += stats.samples_collected[i]
            device_sended[i] += stats.samples_sended[i]
            device_missed[i] += stats.samples_missed[i]
        device_total[0] += stats.num_samples
        device_total[1] += stats.missed_samples
        device_frames[0] += 1
        device_seen[0] = True


def _thousands(value: int) -> str:
    return f"{value:,}".replace(",", "â€¯")


def _pct(value: float) -> str:
    return f"{value:.2f} %".replace(".", ",")


def _fw_buffer_per_channel() -> int:
    active = len(current_device_settings.active_adc()) if current_device_settings else 0
    if not active:
        return 0
    size = min(active * FW_COEF_PER_CHANNEL, FW_BUFFER_MAX)
    return math.ceil((size - 6) / 4) // active


def _channel_rate(index: int):
    with rate_lock:
        points = list(rate_points[index])
    if len(points) < 8:
        return None
    data = np.asarray(points, dtype=np.float64)
    t = data[:, 0]
    keep = t >= t[-1] - RATE_WINDOW_S
    t, n = t[keep], data[keep, 1]
    span = t[-1] - t[0]
    rate = current_sample_rate()
    burst_s = (_fw_buffer_per_channel() / rate) if rate else 0.0
    if span < max(RATE_MIN_SPAN_S, RATE_MIN_BURSTS * burst_s):
        return None
    t = t - t.mean()
    denominator = float(np.dot(t, t))
    if denominator <= 0:
        return None
    return float(np.dot(t, n - n.mean())) / denominator


def _fmt_hz(value) -> str:
    if value is None:
        return "â€¦"
    return (f"{value:.1f}" if value < 200 else f"{value:.0f}").replace(".", ",")


def refresh_live_stats() -> None:
    try:
        rate = current_sample_rate()
        live, live_rates = _live_device_view() if acquiring else (None, None)
        final = device_seen[0] and not acquiring
        for i in range(N_ADC):
            received = live_counts[i]
            hz = live_rates[i] if live_rates is not None else (
                _channel_rate(i) if received else None)
            if live is not None:
                collected = device_collected[i] + live[1][i]
                missed = device_missed[i] + live[3][i]
                loss = missed / collected * 100.0 if collected else None
            elif final and device_collected[i]:
                loss = device_missed[i] / device_collected[i] * 100.0
            elif hz is not None and rate:
                loss = max(0.0, (1.0 - hz / rate) * 100.0)      
            else:
                loss = None
            cells = stats_rows[i]
            config_if_changed(cells[0], text=_thousands(received) if received else "â€”")
            config_if_changed(cells[1], text=_fmt_hz(hz) if received else "â€”")
            config_if_changed(cells[2], text=_pct(loss) if loss is not None else "â€”",
                              style="warn.TLabel" if loss else "muted.TLabel")
        for k, (_name, first) in enumerate(IMU_GROUPS):
            received = live_counts[first]
            cells = stats_rows[N_ADC + k]
            config_if_changed(cells[0], text=_thousands(received) if received else "â€”")
            config_if_changed(cells[1], text=_fmt_hz(_channel_rate(N_ADC + k))
                              if received else "â€”")

        _update_link_rate()
        if final:
            collected, missed = sum(device_collected), sum(device_missed)
            status = (f"Bilan : {_thousands(collected)} collectÃ©s Â· {_thousands(missed)} perdus "
                      f"({_pct(missed / collected * 100.0) if collected else 'â€”'})")
            warn = bool(missed)
        elif acquiring:
            parts = []
            if live is not None and transmission_mode == "BLUETOOTH":
                parts.append(f"en file {live[4]} ms")    
            parts.append(f"{link_rate[0]:.1f} ko/s".replace(".", ","))
            status = " Â· ".join(parts)
            warn = live is not None and transmission_mode == "BLUETOOTH" and live[4] > 150
        else:
            status, warn = "En attente de donnÃ©esâ€¦", False
        config_if_changed(total_samples_label, text=status,
                          style="warn.TLabel" if warn else "muted.TLabel")

        alerts = []
        if lost_csv[0]:
            alerts.append(f"{_thousands(lost_csv[0])} Ã©ch. non Ã©crits dans le CSV")
        if lost_local[0]:
            alerts.append(f"{_thousands(lost_local[0])} Ã©ch. non affichÃ©s")
        if resync_bytes[0]:
            alerts.append(f"flux corrompu ({_thousands(resync_bytes[0])} o)")
        if not acquiring and not device_seen[0] and sum(live_counts[:N_ADC]) \
                and frame_counts["stats"] == 0:
            alerts.append("bilan du dispositif non reÃ§u")
        config_if_changed(missed_samples_label, text=" Â· ".join(alerts),
                          style="warn.TLabel")
    finally:
        root.after(LIVE_STATS_MS, refresh_live_stats)


def _update_link_rate() -> None:
    now = time.monotonic()
    if _rate_mark[0]:
        span = now - _rate_mark[0]
        if span >= 1.0:
            link_rate[0] = (rx_bytes[0] - _rate_mark[1]) / span / 1000.0
            _rate_mark[0], _rate_mark[1] = now, rx_bytes[0]
    else:
        _rate_mark[0], _rate_mark[1] = now, rx_bytes[0]


def reset_live_stats() -> None:
    for i in range(N_TOTAL_CHANNELS):
        live_counts[i] = 0
    clear_rate_history()
    lost_local[0] = 0
    lost_csv[0] = 0
    resync_bytes[0] = 0
    rx_bytes[0] = 0
    _rate_mark[0] = 0.0
    _rate_mark[1] = 0
    link_rate[0] = 0.0


# ---------------------------------------------------------------------------
# RÃ©glages du dispositif
# ---------------------------------------------------------------------------
class DeviceSettings:
    def __init__(self, deviceCollection_settings, deviceConfiguration, deviceCollection,
                 sampleRate_emg, vset, vref, imu_active, acc_freq, gyr_freq, mag_freq,
                 quat_freq, gpio_pins, is_notch_active):
        self.deviceCollection_settings = deviceCollection_settings
        self.deviceConfiguration = deviceConfiguration
        self.deviceCollection = deviceCollection
        self.sampleRate_emg = sampleRate_emg
        self.vset = vset
        self.vref = vref
        self.imu_active = imu_active
        self.acc_freq = acc_freq
        self.gyr_freq = gyr_freq
        self.mag_freq = mag_freq
        self.quat_freq = quat_freq
        self.gpio_pins = gpio_pins
        self.is_notch_active = is_notch_active

    def active_adc(self) -> tuple:
        return tuple(i for i in range(N_ADC)
                     if self.deviceCollection_settings[i] == "ON")

    def __str__(self):
        return (f"Mode {self.deviceCollection} Â· {self.sampleRate_emg} Hz Â· "
                f"Ã©tat {self.deviceConfiguration}\n"
                f"ADC {self.deviceCollection_settings[:N_ADC]}\n"
                f"VSET {self.vset/1000:.1f} V Â· VREF {self.vref/1000:.1f} V Â· "
                f"Notch {self.is_notch_active}\n"
                f"IMU {self.imu_active} â€” ACC {self.acc_freq} Hz, "
                f"GYR {self.gyr_freq} Hz, MAG {self.mag_freq} Hz, "
                f"QUAT {self.quat_freq} Hz\nGPIO {self.gpio_pins}")


def clone_device_settings(settings):
    if settings is None:
        return None
    return DeviceSettings(
        deviceCollection_settings=list(settings.deviceCollection_settings),
        deviceConfiguration=settings.deviceConfiguration,
        deviceCollection=settings.deviceCollection,
        sampleRate_emg=settings.sampleRate_emg,
        vset=settings.vset,
        vref=settings.vref,
        imu_active=settings.imu_active,
        acc_freq=settings.acc_freq,
        gyr_freq=settings.gyr_freq,
        mag_freq=settings.mag_freq,
        quat_freq=settings.quat_freq,
        gpio_pins=list(settings.gpio_pins),
        is_notch_active=settings.is_notch_active,
    )


def convert_device_collection_command(value):
    return {0: "OFF", 1: "ON"}.get(value, "UNKNOWN")


def convert_device_gpio_command(value):
    return {0: "LOW", 1: "HIGH"}.get(value, "UNKNOWN")


def convert_device_notch_command(value):
    return {0: "INACTIVE", 1: "ACTIVE"}.get(value, "UNKNOWN")


def convert_direction_command(value):
    return {0: "USB", 1: "BLUETOOTH", 2: "UNKNOWN"}.get(value, "UNKNOWN")


def convert_emg_sample_rate(value):
    return {0: "500", 1: "1000", 2: "2000", 3: "4000"}.get(value, "UNKNOWN")


def convert_device_configuration(value):
    return {0: "RESET", 1: "START", 2: "STOP",
            3: "PAUSE", 4: "RESTART", 5: "WAITING"}.get(value, "UNKNOWN")


def deserialize_device_settings(data):
    if len(data) < 28:
        return None
    return DeviceSettings(
        deviceCollection_settings=[convert_device_collection_command(d)
                                   for d in data[1:8]],
        deviceConfiguration=convert_device_configuration(data[8]),
        deviceCollection=convert_direction_command(data[9]),
        sampleRate_emg=convert_emg_sample_rate(data[10]),
        vset=struct.unpack("<I", data[11:15])[0],
        vref=struct.unpack("<I", data[15:19])[0],
        imu_active=convert_device_collection_command(data[19]),
        acc_freq=data[20], gyr_freq=data[21], mag_freq=data[22], quat_freq=data[23],
        gpio_pins=[convert_device_gpio_command(data[24]),
                   convert_device_gpio_command(data[25]),
                   convert_device_gpio_command(data[26])],
        is_notch_active=convert_device_notch_command(data[27]),
    )


def parse_and_update_battery_status(data) -> None:
    if len(data) < 14:
        return
    soc = data[0]
    vbat, vsys, vbus = struct.unpack("<iii", data[1:13])
    is_charging = data[13] == 1

    set_var_if_changed(soc_text, f"SOC {soc}%")
    set_var_if_changed(vbat_text, f"VBAT {vbat / 1000.0:.2f} V")
    set_var_if_changed(vsys_text, f"VSYS {vsys / 1000.0:.2f} V")
    set_var_if_changed(vbus_text, f"VBUS {vbus / 1000.0:.2f} V")
    set_var_if_changed(battery_status_text,
                       "En charge" if is_charging else "Sur batterie")

    level = "ok" if soc > 20 else ("warn" if soc > 5 else "bad")
    battery_icon.set_level(soc, PAL[level])
    config_if_changed(battery_bar, value=max(0, min(100, soc)),
                      style=f"{level}.Horizontal.TProgressbar")


def _toggle(button, state_var, active: bool, on_text: str, off_text: str) -> None:
    confirm_pending(button)      # le dispositif a rÃ©pondu : fin de l'attente
    config_if_changed(button, text=on_text if active else off_text,
                      style="on.Toggle.TButton" if active else "off.Toggle.TButton")
    if bool(state_var.get()) != bool(active):
        state_var.set(bool(active))


def update_device_settings_display(device_settings) -> None:
    set_var_if_changed(settings_text, str(device_settings))

    _toggle(imu_power_button, imu_power_state,
            device_settings.imu_active == "ON", "ON", "OFF")
    for i, (button, state) in enumerate(adc_toggle_widgets):
        _toggle(button, state,
                device_settings.deviceCollection_settings[i] == "ON", "ON", "OFF")
    for i, (button, state) in enumerate(gpio_toggle_widgets):
        _toggle(button, state, device_settings.gpio_pins[i] == "HIGH", "HIGH", "LOW")
    _toggle(notch_filter_button, notch_filter_state,
            device_settings.is_notch_active == "ACTIVE", "ACTIVE", "INACTIVE")

    refresh_action_styles()

    set_var_if_changed(analog_power_var, "OFF" if device_settings.vset == 0
                       else f"{device_settings.vset / 1000:.1f}V")
    set_var_if_changed(reference_var, "OFF" if device_settings.vref == 0
                       else f"{device_settings.vref / 1000:.1f}V")
    set_var_if_changed(accelerometer_var, "OFF" if device_settings.acc_freq < 5
                       else f"{device_settings.acc_freq}Hz")
    set_var_if_changed(gyroscope_var, "OFF" if device_settings.gyr_freq < 5
                       else f"{device_settings.gyr_freq}Hz")
    set_var_if_changed(magnetometer_var, "OFF" if device_settings.mag_freq < 5
                       else f"{device_settings.mag_freq}Hz")
    set_var_if_changed(quaternion_var, "OFF" if device_settings.quat_freq < 5
                       else f"{device_settings.quat_freq}Hz")

    for button, name in ((usb_button, "USB"), (bluetooth_button, "BLUETOOTH"),
                         (unknown_button, "UNKNOWN")):
        config_if_changed(button, style="info.Act.TButton"
                          if device_settings.deviceCollection == name
                          else "primary.ActOutline.TButton")


def apply_device_settings(payload) -> None:
    global current_device_settings, desired_device_settings, transmission_mode

    settings, battery = payload
    previous = current_device_settings
    current_device_settings = settings

    if link_state not in (Link.LOST, Link.RECONNECTING, Link.CONNECTING) \
            and not config_sync_active:
        desired_device_settings = clone_device_settings(settings)
        global desired_device_address
        desired_device_address = selected_device.address if selected_device else None

    transmission_mode = settings.deviceCollection
    update_device_settings_display(settings)
    if battery:
        parse_and_update_battery_status(battery)
    update_reference_values(f"{settings.vset / 1000:.1f}V" if settings.vset else "OFF")

    if previous is None or previous.active_adc() != settings.active_adc():
        hook = plot_hooks.get("channels_changed")
        if hook is not None:
            hook(settings.active_adc())

    if previous is None or (previous.acc_freq, previous.gyr_freq, previous.mag_freq,
                            previous.quat_freq) != (settings.acc_freq,
                                                    settings.gyr_freq,
                                                    settings.mag_freq,
                                                    settings.quat_freq):
        hook = plot_hooks.get("imu_changed")
        if hook is not None:
            hook()


# ---------------------------------------------------------------------------
# Journalisation CSV
# ---------------------------------------------------------------------------
def file_writer_thread(target_file) -> None:
    writer = csv.writer(target_file)
    writer.writerow(CSV_HEADER)
    row = ["0"] * N_TOTAL_CHANNELS
    last_channel = -1

    while True:
        batch = write_queue.get()
        if batch is None:
            break
        if batch is FLUSH_SENTINEL:
            try:
                target_file.flush()
                os.fsync(target_file.fileno())
            except OSError:
                pass
            continue
        try:
            for channel, value in batch:
                if channel > MAX_CHANNEL:
                    continue
                if channel > last_channel:
                    row[channel] = value
                else:
                    writer.writerow(row)
                    for i in range(N_ADC):
                        row[i] = "0"
                    row[channel] = value
                last_channel = channel
        except (ValueError, OSError) as exc:
            print(f"Erreur d'Ã©criture CSV : {exc}")
            break
    try:
        target_file.flush()
    except (OSError, ValueError):
        pass


def start_file_writer_thread(target_file) -> None:
    global writer_thread
    if writer_thread is None:
        writer_thread = threading.Thread(target=file_writer_thread,
                                         args=(target_file,), daemon=True)
        writer_thread.start()


def request_flush() -> None:
    if writer_thread is not None:
        try:
            write_queue.put_nowait(FLUSH_SENTINEL)
        except queue.Full:
            pass


def close_writer_thread() -> None:
    global writer_thread
    logging_active.clear()
    if writer_thread is not None:
        try:
            write_queue.put(None, timeout=1)
        except queue.Full:
            drain_queue(write_queue)
            try:
                write_queue.put_nowait(None)
            except queue.Full:
                pass
        writer_thread.join(timeout=3)
        writer_thread = None


def open_data_file() -> bool:
    global data_file
    file_name = file_name_var.get().strip().replace(" ", "_")
    directory = directory_var.get().strip()
    if not file_name.endswith(".csv"):
        file_name += ".csv"
    full_path = os.path.join(directory, file_name)
    try:
        data_file = open(full_path, mode="w", newline="",
                         encoding="utf-8", buffering=1 << 20)
        set_status(f"Enregistrement vers {full_path}")
        return True
    except OSError as exc:
        messagebox.showerror("Erreur",
                             f"Impossible d'ouvrir Â« {full_path} Â».\n{exc}")
        data_file = None
        return False


def close_data_file() -> None:
    global data_file
    if data_file is not None:
        try:
            data_file.close()
        except OSError:
            pass
        data_file = None


def stop_logging() -> None:
    close_writer_thread()
    close_data_file()


# ---------------------------------------------------------------------------
# RÃ©ception
# ---------------------------------------------------------------------------
def _dispatch_batch(batch) -> None:
    global last_packet_ts
    if not batch:
        return
    last_packet_ts = time.monotonic()
    seen = 0
    for channel, _value in batch:
        live_counts[channel] += 1
        if channel < N_ADC:
            seen |= 1 << channel
        else:
            row = IMU_ROW.get(channel)
            if row is not None:
                seen |= 1 << row
    if seen:
        with rate_lock:
            for row in range(len(rate_points)):
                if seen >> row & 1:
                    count = live_counts[row] if row < N_ADC \
                        else live_counts[IMU_GROUPS[row - N_ADC][1]]
                    rate_points[row].append((last_packet_ts, count))
    put_drop_oldest(adc_data_queue, batch)
    if logging_active.is_set():
        put_drop_oldest(write_queue, batch)


def handle_rx(_sender, received_data) -> None:
    global received_segments, expecting_more_segments, last_packet_ts

    if not received_data:
        return
    last_packet_ts = time.monotonic()
    rx_bytes[0] += len(received_data)

    if received_data[0] == START_BYTE_RAW and received_data[-1] == START_BYTE_RAW:
        frame_counts["raw"] += 1
        for sample in extract_samples(received_data[1:-1]):
            if not data_queue.full():
                data_queue.put(sample)
        return

    if received_data[0] == START_BYTE_STREAM and received_data[-1] == START_BYTE_STREAM:
        frame_counts["stream"] += 1
        buffer = stream_buffer
        buffer.extend(received_data[1:-1])
        batch = []
        index = 0
        available = len(buffer)
        convert = convert_raw_sample
        append = batch.append
        scale = ADC_SCALE
        while index < available:
            tag = buffer[index]
            if tag == STREAM_SCAN_ID:
                if available - index < 2:
                    break
                mask = buffer[index + 1]
                if not mask or mask & 0xC0:
                    resync_bytes[0] += 1
                    index += 1
                    continue
                channels = SCAN_CHANNELS[mask]
                end = index + 2 + 2 * len(channels)
                if end > available:
                    break                      
                pos = index + 2
                for channel in channels:
                    append((channel, ((buffer[pos] << 8) | buffer[pos + 1]) * scale))
                    pos += 2
                index = end
            elif tag == STREAM_MSG_ID:
                if available - index < STREAM_MSG_LEN:
                    break
                channel = buffer[index + 1]
                raw = (buffer[index + 2] << 8) | buffer[index + 3]
                index += STREAM_MSG_LEN
                if 0 <= channel <= MAX_CHANNEL:
                    append((channel, convert(channel, raw)))
            else:
                resync_bytes[0] += 1
                index += 1
        if index:
            del buffer[:index]
        _dispatch_batch(batch)
        return

    if received_data[0] != START_BYTE_SETTINGS and not expecting_more_segments:
        frame_counts["orphan"] += 1
        return

    if expecting_more_segments:
        data_to_process = (received_data[1:]
                           if received_data[0] == START_BYTE_SETTINGS
                           else received_data)
        received_segments.extend(data_to_process)
    else:
        received_segments = bytearray(received_data[1:])

    if not received_segments:
        return
    if received_segments[-1] != END_BYTE_SETTINGS:
        expecting_more_segments = True
        return

    complete_data = bytes(received_segments[:-1])
    received_segments = bytearray()
    expecting_more_segments = False
    if not complete_data:
        return

    packet_type = complete_data[0]
    if packet_type == 0x03:
        frame_counts["battery"] += 1
        post_ui("battery", complete_data[1:])
    elif packet_type == 0x05:
        frame_counts["live"] = frame_counts.get("live", 0) + 1
        values = deserialize_live_statistics(complete_data[1:])
        if values is not None:
            with live_lock:
                live_frames.append((time.monotonic(),) + values)
    elif packet_type == 0x02:
        frame_counts["stats"] += 1
        stats = deserialize_statistics(complete_data[1:])
        if stats is not None:
            stats_inbox.append(stats)
            post_ui("stats", None)
    elif packet_type == 0x04:
        settings = deserialize_device_settings(complete_data)
        frame_counts["settings" if settings is not None else "unknown"] += 1
        if settings is not None:
            battery = complete_data[28:] if len(complete_data) >= 42 else b""
            settings_rx[0] += 1
            post_ui("settings", (settings, battery))
    else:
        frame_counts["unknown"] += 1


# ---------------------------------------------------------------------------
# Commandes
# ---------------------------------------------------------------------------
async def _write(payload: bytes) -> None:
    if client is None or not client.is_connected:
        post_ui("link_lost", "bluetooth")
        return
    try:
        await client.write_gatt_char(UART_RX_CHAR_UUID, bytearray(payload))
    except Exception as exc:
        print(f"Ã‰chec d'Ã©criture BLE : {exc}")
        if client is None or not client.is_connected:
            post_ui("link_lost", "bluetooth")


async def resume_from_pause():
    await on_send_command(DeviceConfiguration.STOP)
    await asyncio.sleep(0.15)
    await on_send_command(DeviceConfiguration.START)


async def send_command_stop():
    await _write(bytes([DevicePacketType.DEVICE_CONFIGURATION_REQUEST, 0x02]))


async def send_adc_command(command):
    await _write(bytes([DevicePacketType.COLLECTIONG_CONFIGURATION_REQUEST, command]))


async def send_imu_configuration(config: bytes):
    await _write(config)


async def send_pin_command(command):
    await _write(bytes([DevicePacketType.DIGITAL_GPIO_CONTROL, command]))


async def send_notch_command(command):
    await _write(bytes([DevicePacketType.DIGITAL_FILTER_CONTROL, command]))


async def send_pwm(payload: bytes):
    await _write(payload)


async def on_send_command(command):
    await _write(bytes([DevicePacketType.DEVICE_CONFIGURATION_REQUEST, command]))


async def send_vset_power_command(voltage: int):
    await _write(bytes([DevicePacketType.VSET_VOLTAGE_CONFIGURATION])
                 + struct.pack("<I", voltage))


async def send_vref_power_command(voltage: int):
    await _write(bytes([DevicePacketType.VREF_VOLTAGE_CONFIGURATION])
                 + struct.pack("<I", voltage))


async def set_sample_rate_command(rate: int):
    await _write(bytes([DevicePacketType.ADC_SAMPLE_RATE]) + struct.pack("<I", rate))


async def shutdown_device():
    await _write(bytes([DevicePacketType.SHIP_MODE]))


async def send_via_usb():
    await _write(bytes([DevicePacketType.ACQUISITION_REQUEST, 0x00]))


async def send_via_bluetooth():
    await _write(bytes([DevicePacketType.ACQUISITION_REQUEST, 0x01]))


async def reset_device_configuration() -> None:
    await on_send_command(DeviceConfiguration.STOP)
    await asyncio.sleep(0.2)

    for _on, off in ADC_COMMANDS:
        await send_adc_command(off)
        await asyncio.sleep(0.04)

    await send_notch_command(0)
    await asyncio.sleep(0.05)
    await send_imu_configuration(struct.pack(
        "<BBBBBB", DevicePacketType.IMU_CONFIGURATION, 0, 1, 1, 1, 1))
    await asyncio.sleep(0.05)

    for _on, off in GPIO_COMMANDS:
        await send_pin_command(off)
        await asyncio.sleep(0.04)

    await send_pwm(struct.pack(">BBHB", DevicePacketType.PWM_CONFIGURATION,
                               0, 1000, 0))
    await asyncio.sleep(0.05)
    await send_vref_power_command(0)
    await asyncio.sleep(0.05)
    await send_vset_power_command(0)
    await asyncio.sleep(0.05)
    await set_sample_rate_command(DEFAULT_SAMPLE_RATE)
    await asyncio.sleep(0.05)

    await on_send_command(DeviceConfiguration.RESET)


async def restore_device_configuration(settings=None) -> None:
    if settings is None:
        settings = desired_device_settings
    if settings is None:
        return

    await on_send_command(DeviceConfiguration.STOP)
    await asyncio.sleep(0.2)

    try:
        await set_sample_rate_command(int(settings.sampleRate_emg))
        await asyncio.sleep(0.05)
    except (TypeError, ValueError):
        pass

    await send_vset_power_command(settings.vset)
    await asyncio.sleep(0.05)
    await send_vref_power_command(settings.vref)
    await asyncio.sleep(0.05)

    for i, (on_cmd, off_cmd) in enumerate(ADC_COMMANDS):
        await send_adc_command(
            on_cmd if settings.deviceCollection_settings[i] == "ON" else off_cmd)
        await asyncio.sleep(0.04)

    await send_notch_command(1 if settings.is_notch_active == "ACTIVE" else 0)
    await asyncio.sleep(0.05)

    await send_imu_configuration(struct.pack(
        "<BBBBBB", DevicePacketType.IMU_CONFIGURATION,
        1 if settings.imu_active == "ON" else 0,
        max(1, settings.acc_freq), max(1, settings.gyr_freq),
        max(1, settings.mag_freq), max(1, settings.quat_freq)))
    await asyncio.sleep(0.05)

    for i, (on_cmd, off_cmd) in enumerate(GPIO_COMMANDS):
        await send_pin_command(on_cmd if settings.gpio_pins[i] == "HIGH" else off_cmd)
        await asyncio.sleep(0.04)

    pwm_on, pwm_frequency, pwm_duty = desired_pwm
    if pwm_on:
        await send_pwm(struct.pack(">BBHB", DevicePacketType.PWM_CONFIGURATION,
                                   1, pwm_frequency, pwm_duty))
        await asyncio.sleep(0.05)

    if settings.deviceCollection == "USB":
        await send_via_usb()
    elif settings.deviceCollection == "BLUETOOTH":
        await send_via_bluetooth()


def _settings_signature(settings):
    if settings is None:
        return None
    return (tuple(settings.deviceCollection_settings[:N_ADC]), settings.sampleRate_emg,
            settings.vset, settings.vref, settings.imu_active,
            settings.acc_freq, settings.gyr_freq, settings.mag_freq, settings.quat_freq,
            tuple(settings.gpio_pins), settings.is_notch_active, settings.deviceCollection)


async def _request_device_settings(timeout: float = 1.5) -> bool:
    before = settings_rx[0]
    await _write(bytes([DevicePacketType.ADC_CONFIGURATION_REQUEST]))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if settings_rx[0] != before:
            await asyncio.sleep(0.1)          
            return True
        await asyncio.sleep(0.05)
    return False


async def sync_configuration(address: str, wanted, reconnect: bool) -> str:
    global config_sync_active
    config_sync_active = True
    try:
        answered = await _request_device_settings()
        device = current_device_settings
        if wanted is not None and address == desired_device_address_at_connect[0]:
            if not answered or _settings_signature(device) != _settings_signature(wanted) \
                    or reconnect:
                await restore_device_configuration(wanted)
                await _request_device_settings()
                return "Configuration de l'interface renvoyÃ©e au dispositif."
            return "Dispositif dÃ©jÃ  configurÃ© comme l'interface."
        return ("Configuration lue depuis le dispositif." if answered
                else "Le dispositif n'a pas rÃ©pondu Ã  la demande de configuration.")
    finally:
        config_sync_active = False


# ---------------------------------------------------------------------------
# Liaison : Ã©tats, supervision, reconnexion
# ---------------------------------------------------------------------------
def set_link_state(state: str, detail: str = "") -> None:
    global link_state
    link_state = state
    label, tone = LINK_LABELS.get(state, ("â€”", "idle"))
    if detail:
        label = f"{label} Â· {detail}"
    config_if_changed(status_pill, text=f"  {label}  ", style=f"{tone}.Pill.TLabel")
    try:
        update_controls()
    except NameError:
        pass


def set_status(message: str) -> None:
    config_if_changed(status_message, text=message)


ACTION_TONES = {}
PENDING_MS = 1500
FLASH_MS = 140
_pending_jobs = {}


_flash_jobs = {}


def flash_click(widget) -> None:
    try:
        current = (_widget_cache.get(widget, {}).get("style")
                   or widget.cget("style") or "TButton")
    except tk.TclError:
        return
    if current.endswith(".Toggle.TButton"):
        # Aplat pÃ¢le -> couleur pleine le temps de l'Ã©clair.
        flashed = {"on": "success", "off": "danger",
                   "wait": "warning"}[current.split(".")[0]] + ".Act.TButton"
    elif ".ActOutline." in current:
        flashed = current.replace(".ActOutline.", ".Act.")
    elif ".Act." in current:
        flashed = current.replace(".Act.", ".ActOutline.")
    elif current.endswith(".TButton") and current != "light.TButton":
        flashed = "light.TButton"
    else:
        return
    previous = _flash_jobs.pop(widget, None)
    if previous is not None:
        try:
            widget.after_cancel(previous)
        except tk.TclError:
            pass
    safe_config(widget, style=flashed)

    def restore() -> None:
        _flash_jobs.pop(widget, None)
        try:
            if widget.cget("style") != flashed:
                return          
        except tk.TclError:
            return
        safe_config(widget, style=_widget_cache.get(widget, {}).get("style", current))

    _flash_jobs[widget] = widget.after(FLASH_MS, restore)


def mark_pending(button, message: str = "", text: str = None) -> None:
    job = _pending_jobs.pop(button, None)
    if job is not None:
        try:
            root.after_cancel(job)
        except tk.TclError:
            pass
    if text is None:
        config_if_changed(button, style="wait.Toggle.TButton")
    else:
        config_if_changed(button, text=text, style="wait.Toggle.TButton")
    _pending_jobs[button] = root.after(PENDING_MS, lambda: _pending_expired(button))
    if message:
        set_status(message)


def confirm_pending(button) -> None:
    job = _pending_jobs.pop(button, None)
    if job is not None:
        try:
            root.after_cancel(job)
        except tk.TclError:
            pass


def _pending_expired(button) -> None:
    _pending_jobs.pop(button, None)
    set_status("Le dispositif n'a pas confirmÃ© la commande.")
    if current_device_settings is not None:
        update_device_settings_display(current_device_settings)
    else:
        for candidate, state_var in (adc_toggle_widgets + gpio_toggle_widgets
                                     + [(notch_filter_button, notch_filter_state),
                                        (imu_power_button, imu_power_state)]):
            if candidate is button:
                labels = (("HIGH", "LOW") if (button, state_var) in gpio_toggle_widgets
                          else ("ACTIVE", "INACTIVE")
                          if button is notch_filter_button else ("ON", "OFF"))
                _toggle(button, state_var, bool(state_var.get()), *labels)
                break


def install_click_feedback(widgets) -> None:
    for widget in widgets:
        widget.bind("<ButtonPress-1>",
                    lambda _e, w=widget: flash_click(w), add="+")


_controls_signature = None


ACTION_STATES = {}


def refresh_action_styles() -> None:
    current = (current_device_settings.deviceConfiguration
               if current_device_settings is not None else None)
    for button, name in ACTION_STATES.items():
        tone = ACTION_TONES.get(button, "primary")
        try:
            enabled = str(button.cget("state")) != "disabled"
        except tk.TclError:
            continue
        solid = (current == name) or (button is reset_button and enabled)
        config_if_changed(button, style=f"{tone}.Act.TButton" if solid
                          else f"{tone}.ActOutline.TButton")


def update_controls() -> None:
    global _controls_signature
    signature = (link_state, acquiring, selected_device is not None,
                 bool(imu_power_state.get()), transmission_mode,
                 any_channel_enabled())
    if signature == _controls_signature:
        return                    # appelÃ© Ã  chaque battement du chien de garde
    _controls_signature = signature

    connected = link_state in (Link.CONNECTED, Link.STREAMING, Link.STALLED)
    busy = link_state in (Link.CONNECTING, Link.RECONNECTING)
    idle = connected and not acquiring

    def st(enabled: bool) -> str:
        return "normal" if enabled else "disabled"

    config_if_changed(button_search, state=st(not connected and not busy))
    config_if_changed(button_connect,
                      state=st(not connected and not busy and selected_device is not None))
    reconnecting = link_state == Link.RECONNECTING
    config_if_changed(button_disconnect,
                      text=ic("disconnect", "Annuler") if reconnecting
                      else ic("disconnect", "DÃ©connecter"),
                      state=st(connected or reconnecting))
    safe_config(device_listbox, state=st(not connected and not busy))

    ready = idle and transmission_mode in ("USB", "BLUETOOTH") and any_channel_enabled()
    config_if_changed(start_button, state=st(ready))
    for widget in (stop_button, pause_button, restart_button):
        config_if_changed(widget, state=st(connected and acquiring))
    config_if_changed(reset_button, state=st(connected))
    config_if_changed(shutdown_button, state=st(idle))

    for widget in CONFIG_CONTROLS:
        config_if_changed(widget, state=st(idle))
    for combo in imu_comboboxes:
        config_if_changed(combo, state="readonly" if idle and not imu_power_state.get()
                          else "disabled")
    refresh_action_styles()


def set_controls_enabled(_enabled: bool = True) -> None:
    update_controls()


def _start_hint() -> str:
    if link_state not in (Link.CONNECTED, Link.STREAMING, Link.STALLED):
        return "Connectez un dispositif pour dÃ©marrer une acquisition."
    if acquiring:
        return "Une acquisition est dÃ©jÃ  en cours."
    if transmission_mode not in ("USB", "BLUETOOTH"):
        return "Choisissez d'abord un mode de transmission (USB ou Bluetooth)."
    if not any_channel_enabled():
        return "Activez au moins un canal ADC ou l'IMU."
    return "PrÃªt Ã  dÃ©marrer."


_hint_backup = ""
_hint_active = False


def _show_hint(widget, message: str) -> None:
    global _hint_backup, _hint_active
    try:
        if str(widget.cget("state")) != "disabled":
            return
    except tk.TclError:
        return
    if not _hint_active:
        _hint_backup = status_message.cget("text")
        _hint_active = True
    config_if_changed(status_message,
                      text=message() if callable(message) else message)


def _clear_hint(_event=None) -> None:
    global _hint_active
    if _hint_active:
        _hint_active = False
        config_if_changed(status_message, text=_hint_backup)


def install_hints(mapping) -> None:
    for widget, message in mapping.items():
        widget.bind("<Enter>", lambda _e, w=widget, m=message: _show_hint(w, m),
                    add="+")
        widget.bind("<Leave>", _clear_hint, add="+")


def on_link_lost(reason: str) -> None:
    global acquiring, was_acquiring_before_disconnect
    if link_state in (Link.LOST, Link.RECONNECTING, Link.DISCONNECTED):
        return

    set_link_state(Link.LOST)
    set_status({
        "bluetooth": "Le lien Bluetooth a Ã©tÃ© coupÃ©.",
        "usb": "Le port USB a disparu (cÃ¢ble dÃ©branchÃ© ?).",
        "silence": "Plus aucune donnÃ©e reÃ§ue : dispositif Ã©teint ou hors de portÃ©e.",
    }.get(reason, "Liaison interrompue."))

    stop_reading.set()
    was_acquiring_before_disconnect = acquiring     
    acquiring = False

    if logging_active.is_set():
        request_flush()
        set_status(status_message.cget("text")
                   + " DonnÃ©es enregistrÃ©es jusqu'Ã  la coupure.")

    set_controls_enabled(False)
    hook = plot_hooks.get("link_lost")
    if hook is not None:
        hook(reason)

    if auto_reconnect_var.get():
        start_reconnect(reason)


def on_link_restored() -> None:
    set_link_state(Link.CONNECTED)
    set_status("Liaison rÃ©tablie.")
    set_controls_enabled(True)
    hook = plot_hooks.get("link_restored")
    if hook is not None:
        hook()


def start_reconnect(reason: str) -> None:
    global reconnect_task
    if reason == "usb" or link_transport == "usb":
        set_link_state(Link.RECONNECTING, f"USB 1/{RECONNECT_ATTEMPTS}")
        root.after(1000, lambda: usb_reconnect_step(1))
        return
    if selected_device is None:
        return
    if reconnect_task is not None and not reconnect_task.done():
        return
    set_link_state(Link.RECONNECTING, f"1/{RECONNECT_ATTEMPTS}")
    reconnect_task = asyncio.run_coroutine_threadsafe(ble_reconnect_loop(), loop)


def usb_reconnect_step(attempt: int) -> None:
    if link_state != Link.RECONNECTING:
        return
    if attempt > RECONNECT_ATTEMPTS:
        set_link_state(Link.LOST)
        set_status("Reconnexion USB abandonnÃ©e. Rebranchez le dispositif.")
        stop_logging()
        return
    set_link_state(Link.RECONNECTING, f"USB {attempt}/{RECONNECT_ATTEMPTS}")
    if find_serial_port() is not None:
        on_link_restored()
        start_serial_reader()
        if was_acquiring_before_disconnect:
            resume_acquisition()
        return
    root.after(RECONNECT_DELAYS[min(attempt - 1, len(RECONNECT_DELAYS) - 1)] * 1000,
               lambda: usb_reconnect_step(attempt + 1))


async def ble_reconnect_loop() -> None:
    global client
    _bleak()
    address = selected_device.address
    for attempt in range(1, RECONNECT_ATTEMPTS + 1):
        post_ui("link_state", (Link.RECONNECTING, f"{attempt}/{RECONNECT_ATTEMPTS}"))
        await asyncio.sleep(RECONNECT_DELAYS[min(attempt - 1,
                                                 len(RECONNECT_DELAYS) - 1)])
        if link_state not in (Link.RECONNECTING, Link.LOST):
            return
        try:
            await _disconnect_client()
            await asyncio.sleep(0.3)  
            target = await BleakScanner.find_device_by_address(address, timeout=8.0)
            client = BleakClient(target or address,
                                 disconnected_callback=_on_ble_disconnect)
            await asyncio.wait_for(client.connect(), timeout=15)
            await client.start_notify(UART_TX_CHAR_UUID, handle_rx)
            mtu_size[0] = getattr(client, "mtu_size", 0) or 0
            desired_device_address_at_connect[0] = desired_device_address
            await sync_configuration(address, clone_device_settings(desired_device_settings),
                                     reconnect=True)
            post_ui("link_restored", was_acquiring_before_disconnect)
            return
        except Exception as exc:
            print(f"Tentative {attempt} Ã©chouÃ©e : {exc!r}")
            client = None
    post_ui("reconnect_failed", True)


def resume_acquisition() -> None:
    global acquiring, last_packet_ts, device_paused
    acquiring = True
    device_paused = False
    clear_rate_history()
    last_packet_ts = time.monotonic()
    set_link_state(Link.STREAMING)
    set_status("Configuration restaurÃ©e, acquisition reprise dans le mÃªme fichier.")
    asyncio.run_coroutine_threadsafe(
        on_send_command(DeviceConfiguration.START), loop)


def supervise_link() -> None:
    """Chien de garde : dÃ©tecte un dispositif muet (BLE Â« connectÃ© Â» mais Ã©teint)."""
    try:
        if link_state in (Link.CONNECTED, Link.STREAMING, Link.STALLED) and acquiring \
                and not device_paused:
            silence = time.monotonic() - last_packet_ts
            if silence > LINK_LOST_S:
                on_link_lost("silence")
            elif silence > LINK_STALL_S:
                if link_state != Link.STALLED:
                    set_link_state(Link.STALLED)
                    set_status(f"Aucune donnÃ©e depuis {silence:.0f} s.")
            elif link_state == Link.STALLED:
                set_link_state(Link.STREAMING)
                set_status("RÃ©ception des donnÃ©es rÃ©tablie.")
    finally:
        root.after(LINK_WATCHDOG_MS, supervise_link)


# ---------------------------------------------------------------------------
# Connexion BLE
# ---------------------------------------------------------------------------
async def search_devices():
    _bleak()
    devices = await BleakScanner.discover(timeout=6.0)
    return [d for d in devices if d.name and d.name.startswith("BioBLU")]


async def on_search():
    global available_devices
    post_ui("search_state", "searching")
    try:
        available_devices = await search_devices()
    except Exception as exc:
        print(f"Erreur de recherche BLE : {exc}")
        available_devices = []
    post_ui("device_list", list(available_devices))
    post_ui("search_state", "idle")


def searching() -> None:
    global selected_device
    selected_device = None
    asyncio.run_coroutine_threadsafe(on_search(), loop)


def update_device_list(devices) -> None:
    device_listbox.delete(0, tk.END)
    for device in devices:
        device_listbox.insert(tk.END, f"  {device.name}   ({device.address})")
    set_status(f"{len(devices)} dispositif(s) BioBLU dÃ©tectÃ©(s)."
               if devices else "Aucun dispositif BioBLU dÃ©tectÃ©.")


def select_device(_event=None) -> None:
    global selected_device
    selection = device_listbox.curselection()
    if selection:
        selected_device = available_devices[selection[0]]
        update_controls()


def _on_ble_disconnect(_client) -> None:
    post_ui("link_lost", "bluetooth")


async def on_connect():
    global client, link_transport
    if selected_device is None:
        post_ui("dialog", ("Connexion",
                           "SÃ©lectionnez d'abord un dispositif dans la liste."))
        return

    _bleak()
    link_transport = "bluetooth"
    post_ui("link_state", (Link.CONNECTING, ""))
    try:
        client = BleakClient(selected_device.address,
                             disconnected_callback=_on_ble_disconnect)
        wanted = clone_device_settings(desired_device_settings)
        desired_device_address_at_connect[0] = desired_device_address
        await asyncio.wait_for(client.connect(), timeout=15)
        await client.start_notify(UART_TX_CHAR_UUID, handle_rx)
        mtu_size[0] = getattr(client, "mtu_size", 0) or 0
        post_ui("connected", selected_device.name)
        message = await sync_configuration(selected_device.address, wanted, reconnect=False)
        post_ui("status", message)
    except Exception as exc:
        print(f"Ã‰chec de connexion : {exc}")
        client = None
        post_ui("connect_failed", str(exc))


async def _disconnect_client() -> None:
    global client
    if client is not None and client.is_connected:
        try:
            await client.stop_notify(UART_TX_CHAR_UUID)
        except Exception:
            pass
        try:
            await client.disconnect()
        except Exception:
            pass
    client = None


async def disconnect_device() -> None:
    await _disconnect_client()
    post_ui("disconnected", True)


def user_disconnect() -> None:
    """DÃ©connexion volontaire : pas de reconnexion automatique."""
    global acquiring, was_acquiring_before_disconnect
    acquiring = False
    was_acquiring_before_disconnect = False
    stop_reading.set()
    set_link_state(Link.DISCONNECTED)
    set_status("DÃ©connexion demandÃ©e.")
    stop_logging()
    asyncio.run_coroutine_threadsafe(disconnect_device(), loop)


# ---------------------------------------------------------------------------
# Port sÃ©rie
# ---------------------------------------------------------------------------
def find_serial_port():
    for port in serial.tools.list_ports.comports():
        if USB_VID in port.hwid and USB_PID in port.hwid:
            return port.device
    return None


def open_com_port():
    device = find_serial_port()
    if device is None:
        messagebox.showerror("Dispositif introuvable",
                             "Aucun dispositif BioBLU sur le bus USB.")
        return None
    try:
        return serial.Serial(device, USB_BAUDRATE, timeout=SERIAL_TIMEOUT_S)
    except serial.SerialException as exc:
        messagebox.showerror("Erreur de connexion",
                             f"Impossible d'ouvrir {device} : {exc}")
        return None


def read_com_port(ser) -> None:
    remainder = b""
    convert = convert_raw_sample
    lost = False
    try:
        while not stop_reading.is_set():
            chunk = ser.read(1)
            if not chunk:
                continue
            waiting = ser.in_waiting
            if waiting:
                chunk += ser.read(waiting)
            if b"\n" not in chunk:
                remainder += chunk
                continue

            lines = (remainder + chunk).split(b"\n")
            remainder = lines.pop()
            batch = []
            for line in lines:
                line = line.strip()
                if not line:
                    continue
                parts = line.split(b",")
                if len(parts) != 2:
                    continue
                try:
                    channel = int(parts[0], 16)
                    raw = int(parts[1], 16)
                except ValueError:
                    continue
                if 0 <= channel <= MAX_CHANNEL:
                    batch.append((channel, convert(channel, raw)))
            _dispatch_batch(batch)

    except (serial.SerialException, OSError) as exc:
        # DÃ©branchement Ã  chaud : c'est ici qu'on l'apprend.
        print(f"Liaison sÃ©rie interrompue : {exc}")
        lost = True
    finally:
        drain_queue(adc_data_queue)
        try:
            ser.close()
        except Exception:
            pass
        if lost and not stop_reading.is_set():
            post_ui("link_lost", "usb")


def start_serial_reader() -> None:
    global serial_thread, serial_port_name, link_transport
    stop_reading.clear()
    ser = open_com_port()
    if ser is None:
        return
    link_transport = "usb"
    serial_port_name = ser.port
    serial_thread = threading.Thread(target=read_com_port, args=(ser,), daemon=True)
    serial_thread.start()
    set_status(f"Lecture en cours sur {ser.port}.")


def pump_ui() -> None:
    delay = UI_PUMP_IDLE_MS
    try:
        if not ui_mailbox:
            return
        delay = UI_PUMP_BUSY_MS
        items = list(ui_mailbox.items())
        ui_mailbox.clear()
        for key, payload in items:
            handler = MAILBOX_HANDLERS.get(key)
            if handler is not None:
                try:
                    handler(payload)
                except tk.TclError:
                    pass
    finally:
        root.after(delay, pump_ui)


def _mb_connected(name) -> None:
    config_if_changed(button_connect, text=ic("connect", f"ConnectÃ© : {name}"),
                      style="success.Act.TButton", state="normal")
    set_link_state(Link.CONNECTED)
    set_status(f"ConnectÃ© Ã  {name}.")
    set_controls_enabled(True)


def _mb_connect_failed(message) -> None:
    config_if_changed(button_connect, text=ic("connect", "Connecter"),
                      style="success.ActOutline.TButton", state="normal")
    set_link_state(Link.DISCONNECTED)
    set_status(f"Ã‰chec de connexion : {message}")


def _mb_disconnected(_payload) -> None:
    config_if_changed(button_connect, text=ic("connect", "Connecter"),
                      style="success.ActOutline.TButton", state="normal")
    set_link_state(Link.DISCONNECTED)
    set_controls_enabled(False)


def _mb_link_state(payload) -> None:
    state, detail = payload
    set_link_state(state, detail)
    if state == Link.CONNECTING:
        config_if_changed(button_connect, text=ic("connect", "Connexionâ€¦"), state="disabled")


def _mb_link_restored(resume) -> None:
    on_link_restored()
    config_if_changed(button_connect, text=ic("connect", "ReconnectÃ©"),
                      style="success.Act.TButton", state="normal")
    if resume:
        resume_acquisition()
    else:
        set_status("Configuration restaurÃ©e.")


def _mb_reconnect_failed(_payload) -> None:
    set_link_state(Link.LOST)
    set_status(f"Reconnexion abandonnÃ©e aprÃ¨s {RECONNECT_ATTEMPTS} tentatives. "
               "Fichier CSV fermÃ©.")
    stop_logging()
    config_if_changed(button_connect, text=ic("connect", "Connecter"),
                      style="success.ActOutline.TButton", state="normal")


def _mb_search_state(state) -> None:
    if state == "searching":
        config_if_changed(button_search, text=ic("search", "Rechercheâ€¦"), state="disabled")
        set_status("Recherche de dispositifs BioBLUâ€¦")
    else:
        config_if_changed(button_search, text=ic("search", "Rechercher"), state="normal")


MAILBOX_HANDLERS = {
    "battery": parse_and_update_battery_status,
    "stats": update_statistics_display,
    "settings": apply_device_settings,
    "device_list": update_device_list,
    "search_state": _mb_search_state,
    "connected": _mb_connected,
    "connect_failed": _mb_connect_failed,
    "disconnected": _mb_disconnected,
    "link_state": _mb_link_state,
    "link_lost": on_link_lost,
    "link_restored": _mb_link_restored,
    "reconnect_failed": _mb_reconnect_failed,
    "dialog": lambda payload: messagebox.showinfo(*payload),
    "status": lambda payload: set_status(payload),
}


# ---------------------------------------------------------------------------
# Dimensionnement des tampons
# ---------------------------------------------------------------------------
def current_sample_rate(default: int = DEFAULT_SAMPLE_RATE) -> int:
    if current_device_settings is not None:
        try:
            return int(current_device_settings.sampleRate_emg)
        except (TypeError, ValueError):
            pass
    return default


def imu_rate(default: int = DEFAULT_IMU_RATE) -> int:
    settings = current_device_settings
    if settings is None:
        return default
    rates = [r for r in (settings.acc_freq, settings.gyr_freq,
                         settings.mag_freq, settings.quat_freq)
             if isinstance(r, int) and r >= 5]
    return max(rates) if rates else default


def update_adc_channels(sample_rate: int, time_interval: int) -> int:
    size = max(100, int(sample_rate) * int(time_interval))
    for ring in adc_channels.values():
        ring.resize(size)
    return size


def update_imu_channels(time_interval: int) -> int:
    """Les tampons IMU couvrent la mÃªme durÃ©e que les ADC."""
    size = max(50, int(imu_rate() * int(time_interval)))
    for ring in imu_channels.values():
        ring.resize(size)
    return size


# ---------------------------------------------------------------------------
# FenÃªtre de tracÃ©
# ---------------------------------------------------------------------------
def style_figure(fig, axes_list) -> None:
    fig.set_facecolor(PAL["plot_bg"])
    for ax in axes_list:
        ax.set_facecolor(PAL["plot_bg"])
        ax.tick_params(colors=PAL["muted"])
        ax.xaxis.label.set_color(PAL["muted"])
        ax.yaxis.label.set_color(PAL["muted"])
        ax.title.set_color(PAL["text"])
        for spine in ax.spines.values():
            spine.set_color(PAL["grid"])
        ax.grid(True, color=PAL["grid"], alpha=0.7, lw=0.6)


def start_plot_window() -> None:
    global plot_running, plot_window, window_size, imu_window_size

    if plot_window is not None and plot_window.winfo_exists():
        plot_window.lift()
        return

    _matplotlib()
    plot_running = True
    plot_window = tk.Toplevel(root)
    plot_window.withdraw()
    plot_window.title("BioBLU â€” tracÃ© temps rÃ©el")
    plot_window.iconphoto(False, APP_ICON)

    win_w = max(760, min(int(SCREEN_W * 0.90), 1800))
    win_h = max(520, min(int(SCREEN_H * 0.85), 1150))
    plot_window.geometry(f"{win_w}x{win_h}"
                         f"+{(SCREEN_W - win_w) // 2}+{max(0, (SCREEN_H - win_h) // 4)}")
    plot_window.minsize(560, 420)
    plot_window.columnconfigure(0, weight=1)
    plot_window.rowconfigure(1, weight=1)

    drain_queue(adc_data_queue)

    toolbar = ttk.Frame(plot_window, padding=(PAD * 2, PAD))
    toolbar.grid(row=0, column=0, sticky="ew")

    ttk.Label(toolbar, text="FenÃªtre").grid(row=0, column=0, padx=(0, PAD // 2))
    time_interval_var = tk.StringVar(value="1s")
    time_combo = ttk.Combobox(toolbar, textvariable=time_interval_var, state="readonly",
                              width=5, values=["1s", "2s", "5s", "10s"])
    time_combo.grid(row=0, column=1)

    ttk.Label(toolbar, text="Cadence").grid(row=0, column=2, padx=(PAD * 3, PAD // 2))
    fps_var = tk.StringVar(value="auto")
    fps_combo = ttk.Combobox(toolbar, textvariable=fps_var, state="readonly",
                             width=7, values=list(FPS_CHOICES))
    fps_combo.grid(row=0, column=3)

    all_channels_var = tk.BooleanVar(value=False)
    all_check = ttk.Checkbutton(toolbar, text="Tous les canaux",
                                variable=all_channels_var)
    all_check.grid(row=0, column=4, padx=(PAD * 3, 0))

    paused = tk.BooleanVar(value=False)
    pause_btn = ttk.Button(toolbar, text="Pause", style="warning.ActOutline.TButton")
    pause_btn.grid(row=0, column=5, padx=(PAD * 3, 0))

    perf_label = ttk.Label(toolbar, text="", style="muted.TLabel")
    perf_label.grid(row=0, column=6, sticky="e", padx=(PAD * 3, 0))
    toolbar.columnconfigure(6, weight=1)

    banner = ttk.Label(plot_window, text="", style="bad.Pill.TLabel", anchor="center")

    graph_area = ttk.Frame(plot_window)
    graph_area.grid(row=1, column=0, sticky="nsew", padx=PAD, pady=(0, PAD))
    frame_left = ttk.Frame(graph_area)
    frame_right = ttk.Frame(graph_area)

    dpi = 100
    fig = Figure(figsize=(win_w * 0.6 / dpi, win_h * 0.85 / dpi),
                 dpi=dpi, layout="constrained")
    axs = fig.subplots(3, 2, sharex=True)
    canvas = FigureCanvasTkAgg(fig, master=frame_left)
    canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    fig_imu = Figure(figsize=(win_w * 0.35 / dpi, win_h * 0.85 / dpi),
                     dpi=dpi, layout="constrained")
    axs_imu = fig_imu.subplots(3, 1, sharex=True)
    canvas_imu = FigureCanvasTkAgg(fig_imu, master=frame_right)
    canvas_imu.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    window_size = update_adc_channels(current_sample_rate(), 1)
    imu_window_size = update_imu_channels(1)
    for ring in adc_channels.values():
        ring.clear()
    for ring in imu_channels.values():
        ring.clear()

    label_size = max(7, FONT_SIZE - 1)
    adc_axes = {}
    adc_traces = {}
    for i, name in enumerate(ADC_NAMES):
        ax = axs[i // 2][i % 2]
        (line,) = ax.plot([], [], lw=0.9, color=CHANNEL_COLORS[i])
        ax.set_ylim(0, ADC_VREF_V)
        ax.set_xlim(0, window_size)
        ax.set_title(name, fontsize=label_size + 1, color=CHANNEL_COLORS[i])
        ax.set_ylabel("V", fontsize=label_size)
        ax.tick_params(labelsize=label_size - 1)
        if i >= 4:
            ax.set_xlabel("Ã‰chantillons", fontsize=label_size)
        adc_axes[i] = ax
        adc_traces[i] = SignalTrace(line, adc_channels[name])

    imu_blocks = (
        (0, ("ACC_X", "ACC_Y", "ACC_Z"), "AccÃ©lÃ©romÃ¨tre", "g",
         (-2.0, 2.0)),
        (1, ("GYR_X", "GYR_Y", "GYR_Z"), "Gyroscope", "dps",
         (-10.0, 10.0)),
        (2, ("MAG_X", "MAG_Y", "MAG_Z"), "MagnÃ©tomÃ¨tre", "ÂµT", (-100, 100)),
    )
    imu_scale_limits = {0: (1.0, ACC_RANGE_G), 1: (5.0, GYR_RANGE_DPS), 2: (20.0, 2000.0)}
    imu_traces = {}
    imu_axes = {}
    for idx, names, title, ylabel, ylim in imu_blocks:
        ax = axs_imu[idx]
        for k, name in enumerate(names):
            (line,) = ax.plot([], [], lw=0.9, color=AXIS_COLORS[k], label=name[-1])
            imu_traces[name] = SignalTrace(line, imu_channels[name])
            imu_axes[name] = ax
        ax.set_ylim(*ylim)
        ax.set_xlim(0, imu_window_size)
        ax.set_title(title, fontsize=label_size + 1)
        ax.set_ylabel(ylabel, fontsize=label_size)
        ax.tick_params(labelsize=label_size - 1)
        ax.legend(loc="upper right", fontsize=label_size - 1, ncol=3, framealpha=0.6)
    axs_imu[2].set_xlabel("Ã‰chantillons", fontsize=label_size)

    style_figure(fig, [adc_axes[i] for i in range(N_ADC)])
    style_figure(fig_imu, list(axs_imu))

    IMU_SCALE_STEPS = (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000)

    def rescale_imu() -> bool:
        changed = False
        for idx, names, _title, _unit, _lim in imu_blocks:
            peak = 0.0
            for name in names:
                y = imu_channels[name].view()
                if y.size:
                    peak = max(peak, float(np.max(np.abs(y))))
            low, high = imu_scale_limits[idx]
            ax = axs_imu[idx]
            current = ax.get_ylim()[1]
            if low <= peak * 1.2 <= current and peak > current * 0.25:
                continue
            target = next((v for v in IMU_SCALE_STEPS if v >= max(low, peak * 1.2)), high)
            target = min(target, high)
            if abs(target - current) > 1e-9:
                ax.set_ylim(-target, target)
                changed = True
        return changed

    state = {
        "stacked": None, "resize_job": None, "after_id": None,
        "interval_ms": 1000 // DEFAULT_FPS, "render_ms": 8.0,
        "auto": True, "active": tuple(range(N_ADC)), "dropped": 0,
        "imu_last": 0.0, "imu_scale": 0.0,
    }

    def apply_graph_layout(width: int) -> None:
        stacked = width < 900
        if stacked == state["stacked"]:
            return
        state["stacked"] = stacked
        frame_left.grid_forget()
        frame_right.grid_forget()
        for i in range(2):
            graph_area.columnconfigure(i, weight=0)
            graph_area.rowconfigure(i, weight=0)
        if stacked:
            frame_left.grid(row=0, column=0, sticky="nsew")
            frame_right.grid(row=1, column=0, sticky="nsew")
            graph_area.columnconfigure(0, weight=1)
            graph_area.rowconfigure(0, weight=3)
            graph_area.rowconfigure(1, weight=2)
        else:
            frame_left.grid(row=0, column=0, sticky="nsew")
            frame_right.grid(row=0, column=1, sticky="nsew")
            graph_area.columnconfigure(0, weight=3)
            graph_area.columnconfigure(1, weight=2)
            graph_area.rowconfigure(0, weight=1)

    apply_graph_layout(win_w)
    plot_window.update_idletasks()
    canvas.draw()
    canvas_imu.draw()
    fig.set_layout_engine("none")
    fig_imu.set_layout_engine("none")

    blit_adc = AxesBlitter(canvas)
    for i in range(N_ADC):
        blit_adc.register(adc_axes[i], adc_traces[i].line)
    blit_imu = AxesBlitter(canvas_imu)
    for name, trace in imu_traces.items():
        blit_imu.register(imu_axes[name], trace.line)

    def apply_active_channels(active) -> None:
        if all_channels_var.get():
            active = tuple(range(N_ADC))
        active = tuple(active) if active else tuple(range(N_ADC))
        if active == state["active"]:
            return
        state["active"] = active
        for i in range(N_ADC):
            visible = i in active
            adc_axes[i].set_visible(visible)
            adc_traces[i].line.set_visible(visible)
        blit_adc.invalidate()
        canvas.draw_idle()

    def replan() -> None:
        for i, trace in adc_traces.items():
            ax = adc_axes[i]
            trace.plan(int(ax.bbox.width) if ax.bbox.width > 1 else 400)
        for name, trace in imu_traces.items():
            ax = imu_axes[name]
            trace.plan(int(ax.bbox.width) if ax.bbox.width > 1 else 400)
        blit_adc.invalidate()
        blit_imu.invalidate()
        canvas.draw_idle()
        canvas_imu.draw_idle()

    def on_area_configure(event) -> None:
        if state["resize_job"] is not None:
            try:
                plot_window.after_cancel(state["resize_job"])
            except tk.TclError:
                pass
        width = event.width
        state["resize_job"] = plot_window.after(
            RESIZE_DEBOUNCE_MS, lambda: (apply_graph_layout(width), replan()))

    graph_area.bind("<Configure>", on_area_configure)

    def on_time_change(_event=None) -> None:
        global window_size, imu_window_size
        try:
            interval = int(time_interval_var.get().replace("s", ""))
        except ValueError:
            interval = 1
        window_size = update_adc_channels(current_sample_rate(), interval)
        imu_window_size = update_imu_channels(interval)
        for i in range(N_ADC):
            adc_axes[i].set_xlim(0, window_size)
        for ax in axs_imu:
            ax.set_xlim(0, imu_window_size)
        replan()

    def on_fps_change(_event=None) -> None:
        choice = fps_var.get()
        state["auto"] = choice == "auto"
        if not state["auto"]:
            try:
                state["interval_ms"] = max(MIN_FRAME_MS, 1000 // int(choice.split()[0]))
            except (ValueError, IndexError):
                state["interval_ms"] = 1000 // DEFAULT_FPS

    def toggle_pause() -> None:
        paused.set(not paused.get())
        pause_btn.config(text="Reprendre" if paused.get() else "Pause",
                         style="success.Act.TButton" if paused.get()
                         else "warning.ActOutline.TButton")

    def on_all_channels() -> None:
        state["active"] = ()
        apply_active_channels(current_device_settings.active_adc()
                              if current_device_settings else tuple(range(N_ADC)))

    time_combo.bind("<<ComboboxSelected>>", on_time_change)
    fps_combo.bind("<<ComboboxSelected>>", on_fps_change)
    pause_btn.config(command=toggle_pause)
    all_check.config(command=on_all_channels)

    def show_banner(reason: str) -> None:
        banner.config(text=f"  Liaison interrompue ({reason}) â€” le tracÃ© est figÃ©  ")
        banner.grid(row=2, column=0, sticky="ew", padx=PAD, pady=(0, PAD))

    def hide_banner() -> None:
        banner.grid_remove()

    def retime_imu() -> None:
        """RÃ©ajuste le seul cadran IMU (les ADC ne sont pas concernÃ©s)."""
        global imu_window_size
        try:
            interval = int(time_interval_var.get().replace("s", ""))
        except ValueError:
            interval = 1
        imu_window_size = update_imu_channels(interval)
        for axis in axs_imu:
            axis.set_xlim(0, imu_window_size)
        for name, trace in imu_traces.items():
            axis = imu_axes[name]
            trace.plan(int(axis.bbox.width) if axis.bbox.width > 1 else 400)
        blit_imu.invalidate()
        canvas_imu.draw_idle()

    plot_hooks["imu_changed"] = retime_imu
    plot_hooks["link_lost"] = show_banner
    plot_hooks["link_restored"] = hide_banner
    plot_hooks["channels_changed"] = apply_active_channels
    plot_hooks["retime"] = on_time_change

    def update_plot() -> None:
        if not plot_running or plot_window is None or not plot_window.winfo_exists():
            return
        started = time.perf_counter()

        pending = {}
        total = 0
        while total < MAX_SAMPLES_PER_FRAME:
            try:
                batch = adc_data_queue.get_nowait()
            except queue.Empty:
                break
            total += len(batch)
            for channel, value in batch:
                values = pending.get(channel)
                if values is None:
                    pending[channel] = [value]
                else:
                    values.append(value)

        dirty_adc = set()
        dirty_imu = set()
        active = state["active"]
        for channel, values in pending.items():
            if channel < N_ADC:
                adc_channels[ADC_NAMES[channel]].extend(values)
                if channel in active:
                    dirty_adc.add(channel)
            else:
                name = IMU_TRACE_NAMES.get(channel)
                if name is not None:
                    imu_channels[name].extend(values)
                    dirty_imu.add(name)

        if not paused.get():
            try:
                if dirty_adc:
                    for channel in dirty_adc:
                        adc_traces[channel].refresh()
                    blit_adc.update({adc_axes[c] for c in dirty_adc})
                if dirty_imu and started - state["imu_scale"] >= 1.0:
                    state["imu_scale"] = started
                    if rescale_imu():
                        blit_imu.invalidate()
                        canvas_imu.draw_idle()
                if dirty_imu and started - state["imu_last"] >= IMU_REFRESH_S:
                    state["imu_last"] = started
                    for name in dirty_imu:
                        imu_traces[name].refresh()
                    blit_imu.update({imu_axes[n] for n in dirty_imu})
            except tk.TclError:
                return

        # Cadence adaptative : on vise moins de 50 % du budget en rendu.
        elapsed = (time.perf_counter() - started) * 1000.0
        state["render_ms"] = state["render_ms"] * 0.8 + elapsed * 0.2
        if state["auto"]:
            state["interval_ms"] = int(min(MAX_FRAME_MS,
                                           max(MIN_FRAME_MS,
                                               state["render_ms"] * 2.2)))
        fps = 1000.0 / max(1, state["interval_ms"])
        config_if_changed(perf_label,
                          text=f"{state['render_ms']:.1f} ms/image Â· {fps:.0f} im/s Â· "
                               f"{len(state['active'])} canaux")

        if dropped_batches != state["dropped"]:
            state["dropped"] = dropped_batches
            set_status(f"Saturation : {dropped_batches} lots abandonnÃ©s.")

        state["after_id"] = plot_window.after(state["interval_ms"], update_plot)

    def on_close() -> None:
        global plot_running, plot_window, acquiring
        plot_running = False
        acquiring = False
        stop_reading.set()
        if state["after_id"] is not None:
            try:
                plot_window.after_cancel(state["after_id"])
            except tk.TclError:
                pass
        for key in ("link_lost", "link_restored", "channels_changed", "retime",
                    "imu_changed"):
            plot_hooks.pop(key, None)
        if link_state in (Link.CONNECTED, Link.STREAMING, Link.STALLED):
            asyncio.run_coroutine_threadsafe(send_command_stop(), loop)
            set_link_state(Link.CONNECTED)
        stop_logging()
        if save_button.cget("text") == "ON":
            toggle_file_saving()
            clear_file_entries()
        try:
            plot_window.destroy()
        except tk.TclError:
            pass
        plot_window = None

    plot_window.protocol("WM_DELETE_WINDOW", on_close)
    if current_device_settings is not None:
        apply_active_channels(current_device_settings.active_adc())
    replan()
    plot_window.deiconify()         # affichÃ©e dÃ©jÃ  mise en page
    state["after_id"] = plot_window.after(state["interval_ms"], update_plot)


# ---------------------------------------------------------------------------
# Actions
# ---------------------------------------------------------------------------
def validate_file_name_and_directory() -> bool:
    file_name = file_name_var.get().strip()
    directory = directory_var.get().strip()
    if not file_name or file_name == ".csv" or " " in file_name:
        return False
    return bool(directory) and os.path.isdir(directory)


def acquisition_command(command) -> None:
    global window_size, imu_window_size, dropped_batches, acquiring, last_packet_ts
    global device_paused

    if command == DeviceConfiguration.START:
        if save_button.cget("text") == "ON":
            if not validate_file_name_and_directory():
                messagebox.showerror(
                    "Erreur",
                    "Nom de fichier ou rÃ©pertoire invalide.\n"
                    "Le nom ne doit pas Ãªtre vide, contenir d'espaces, "
                    "ni se rÃ©duire Ã  Â« .csv Â».")
                return
            if not open_data_file():
                return
            drain_queue(write_queue)
            start_file_writer_thread(data_file)
            logging_active.set()

        if stop_pending[0] is not None:
            try:
                root.after_cancel(stop_pending[0])
            except tk.TclError:
                pass
            stop_pending[0] = None
        dropped_batches = 0
        reset_live_stats()
        clear_device_stats()
        device_paused = False
        acquiring = True
        last_packet_ts = time.monotonic()
        set_link_state(Link.STREAMING)
        update_controls()
        lock_file_selection_widgets()

        if plot_window is None or not plot_window.winfo_exists():
            window_size = update_adc_channels(current_sample_rate(), 1)
            imu_window_size = update_imu_channels(1)
            start_plot_window()
        else:
            plot_window.lift()
            retime = plot_hooks.get("retime")
            if retime is not None:
                retime()

        if current_device_settings is not None and \
                current_device_settings.deviceCollection == "USB":
            start_serial_reader()

    if command == DeviceConfiguration.PAUSE:
        device_paused = True
        clear_rate_history()
    elif command == DeviceConfiguration.RESTART:
        device_paused = False
        clear_rate_history()
        last_packet_ts = time.monotonic()
        asyncio.run_coroutine_threadsafe(resume_from_pause(), loop)
        return
    elif command in (DeviceConfiguration.STOP, DeviceConfiguration.RESET):
        device_paused = False

    asyncio.run_coroutine_threadsafe(on_send_command(command), loop)

    if command in (DeviceConfiguration.STOP, DeviceConfiguration.RESET):
        if stop_pending[0] is not None:
            try:
                root.after_cancel(stop_pending[0])
            except tk.TclError:
                pass
        set_status("ArrÃªt demandÃ© : rÃ©ception des derniers Ã©chantillonsâ€¦")
        stop_pending[0] = root.after(STOP_DRAIN_MS, finalize_stop)


def clear_device_stats() -> None:
    for i in range(N_ADC):
        device_collected[i] = 0
        device_sended[i] = 0
        device_missed[i] = 0
    device_total[0] = device_total[1] = 0
    device_frames[0] = 0
    device_seen[0] = False
    stats_inbox.clear()


def reset_everything() -> None:
    """RÃ‰INITIALISER : dispositif ET interface reviennent Ã  l'Ã©tat initial."""
    global desired_device_settings, acquiring, transmission_mode, device_paused
    if not messagebox.askyesno(
            "RÃ©initialiser",
            "Remettre TOUS les paramÃ¨tres Ã  zÃ©ro ?\n\n"
            "ADC, IMU, GPIO, PWM, filtre, alimentations, frÃ©quence "
            "d'Ã©chantillonnage et enregistrement en cours seront rÃ©initialisÃ©s."):
        return

    acquiring = False
    device_paused = False
    stop_reading.set()
    stop_logging()
    drain_queue(adc_data_queue)
    drain_queue(write_queue)
    reset_live_stats()
    clear_device_stats()
    for ring in adc_channels.values():
        ring.clear()
    for ring in imu_channels.values():
        ring.clear()

    for button, state_var in adc_toggle_widgets:
        _toggle(button, state_var, False, "ON", "OFF")
    for button, state_var in gpio_toggle_widgets:
        _toggle(button, state_var, False, "HIGH", "LOW")
    _toggle(notch_filter_button, notch_filter_state, False, "ACTIVE", "INACTIVE")
    _toggle(imu_power_button, imu_power_state, False, "ON", "OFF")
    _toggle(pwm_button, pwm_state, False, "ON", "OFF")
    for variable in (accelerometer_var, gyroscope_var, magnetometer_var,
                     quaternion_var, analog_power_var, reference_var):
        variable.set("OFF")
    duty_cycle_var.set("")
    frequency_var.set("")
    sample_rate_combobox.current(2)
    update_reference_values("OFF")
    if save_button.cget("text") == "ON":
        toggle_file_saving()
    clear_file_entries()
    unlock_file_selection_widgets()
    desired_device_settings = None
    global desired_pwm
    desired_pwm = (False, 1000, 0)
    transmission_mode = "UNKNOWN"
    config_if_changed(usb_button, style="primary.ActOutline.TButton")
    config_if_changed(bluetooth_button, style="primary.ActOutline.TButton")
    if link_state in (Link.STREAMING, Link.STALLED):
        set_link_state(Link.CONNECTED)
    update_controls()
    set_status("RÃ©initialisation complÃ¨te envoyÃ©e au dispositif.")
    asyncio.run_coroutine_threadsafe(reset_device_configuration(), loop)


async def shutdown_and_close() -> None:
    await shutdown_device()
    await asyncio.sleep(1.0)     
    await _disconnect_client()


def confirm_shutdown() -> None:
    global acquiring, was_acquiring_before_disconnect
    if not messagebox.askokcancel(
            "Ã‰teindre le dispositif",
            "Le dispositif va passer en mode transport (ship mode).\n\n"
            "Il ne rÃ©pondra plus et devra Ãªtre rallumÃ© physiquement, "
            "ou rebranchÃ© sur son chargeur.\n\n"
            "Toute acquisition en cours sera interrompue. Continuer ?",
            icon=messagebox.WARNING, default="cancel"):
        return

    acquiring = False
    was_acquiring_before_disconnect = False
    stop_reading.set()
    stop_logging()
    set_link_state(Link.DISCONNECTED)
    set_status("Dispositif Ã©teint (mode transport). "
               "Rallumez-le physiquement pour vous reconnecter.")
    config_if_changed(button_connect, text=ic("connect", "Connecter"),
                      style="success.ActOutline.TButton", state="normal")
    update_controls()
    asyncio.run_coroutine_threadsafe(shutdown_and_close(), loop)


def any_channel_enabled() -> bool:
    return any(var.get() for _b, var in adc_toggle_widgets) or bool(imu_power_state.get())


def select_transmission(mode: str) -> None:
    global transmission_mode
    transmission_mode = mode
    config_if_changed(usb_button, style="info.Act.TButton" if mode == "USB"
                      else "primary.ActOutline.TButton")
    config_if_changed(bluetooth_button, style="info.Act.TButton" if mode == "BLUETOOTH"
                      else "primary.ActOutline.TButton")
    update_controls()
    asyncio.run_coroutine_threadsafe(
        send_via_usb() if mode == "USB" else send_via_bluetooth(), loop)


stop_pending = [None]


def finalize_stop() -> None:
    global acquiring
    stop_pending[0] = None
    acquiring = False
    stop_reading.set()
    _close_after_flush(0)


def _close_after_flush(attempt: int) -> None:
    if not write_queue.empty() and attempt < CSV_FLUSH_MAX_STEPS:
        root.after(CSV_FLUSH_STEP_MS, lambda: _close_after_flush(attempt + 1))
        return
    stop_logging()
    unlock_file_selection_widgets()
    if link_state in (Link.STREAMING, Link.STALLED):
        set_link_state(Link.CONNECTED)
    update_controls()
    set_status(f"Acquisition arrÃªtÃ©e Â· "
               f"{_thousands(sum(live_counts[:N_ADC]))} Ã©chantillons reÃ§us.")


def toggle_button(button, on_command, off_command, state_var) -> None:
    state_var.set(not state_var.get())
    active = state_var.get()
    mark_pending(button, "Commande envoyÃ©e, attente de confirmationâ€¦",
                 text="ON" if active else "OFF")
    update_controls()
    asyncio.run_coroutine_threadsafe(
        send_adc_command(on_command if active else off_command), loop)


def frequency_to_int(frequency_str: str) -> int:
    if not frequency_str or frequency_str == "OFF":
        return 1
    try:
        return int(frequency_str.replace("Hz", ""))
    except ValueError:
        return 1


def toggle_button_imu(button, on_command, off_command, state_var) -> None:
    state_var.set(not state_var.get())
    active = state_var.get()
    mark_pending(button, "Configuration IMU envoyÃ©eâ€¦",
                 text="ON" if active else "OFF")
    update_controls()
    payload = struct.pack(
        "<BBBBBB", DevicePacketType.IMU_CONFIGURATION,
        on_command if active else off_command,
        frequency_to_int(accelerometer_var.get()),
        frequency_to_int(gyroscope_var.get()),
        frequency_to_int(magnetometer_var.get()),
        frequency_to_int(quaternion_var.get()))
    if active:
        lock_imu_selection_widgets()
    else:
        unlock_imu_selection_widgets()
    asyncio.run_coroutine_threadsafe(send_imu_configuration(payload), loop)


def toggle_gpio_button(button, state_var, gpio_name: str) -> None:
    index = {"GPIO0": 0, "GPIO1": 1, "GPIO2": 2}[gpio_name]
    state_var.set(not state_var.get())
    high = state_var.get()
    mark_pending(button, text="HIGH" if high else "LOW")
    on_command, off_command = GPIO_COMMANDS[index]
    asyncio.run_coroutine_threadsafe(
        send_pin_command(on_command if high else off_command), loop)


def toggle_notch_button(button, state_var) -> None:
    state_var.set(not state_var.get())
    active = state_var.get()
    mark_pending(button, text="ACTIVE" if active else "INACTIVE")
    asyncio.run_coroutine_threadsafe(send_notch_command(1 if active else 0), loop)


def read_duty_cycle():
    try:
        duty = float(duty_cycle_var.get().strip())
    except ValueError:
        duty = None
    if duty is None or not 0 <= duty <= 100:
        messagebox.showerror("Rapport cyclique", "Entrez une valeur entre 0 et 100.")
        return None
    return int(round(duty))


def read_frequency():
    # Champ 16 bits dans la trame ('>BBHB') : 65 535 Hz au maximum. En
    # dessous de 489 Hz, 16 MHz / f dÃ©passe le COUNTERTOP 15 bits du PWM.
    try:
        freq = float(frequency_var.get().strip())
    except ValueError:
        freq = None
    if freq is None or not PWM_MIN_HZ <= freq <= 65535:
        messagebox.showerror("FrÃ©quence",
                             f"Entrez une valeur entre {PWM_MIN_HZ} et 65 535 Hz.")
        return None
    return int(round(freq))


def toggle_pwm(button, state_var) -> None:
    duty = read_duty_cycle()
    frequency = read_frequency()
    if duty is None or frequency is None:
        return
    state_var.set(not state_var.get())
    active = state_var.get()
    global desired_pwm
    desired_pwm = (bool(active), frequency, duty)
    config_if_changed(button, text="ON" if active else "OFF",
                      style="on.Toggle.TButton" if active else "off.Toggle.TButton")
    asyncio.run_coroutine_threadsafe(
        send_pwm(struct.pack(">BBHB", DevicePacketType.PWM_CONFIGURATION,
                             1 if active else 0, frequency, duty)), loop)


def send_vset_command() -> None:
    value = analog_power_var.get()
    voltage = 0 if value == "OFF" else int(float(value[:-1]) * 1000)
    asyncio.run_coroutine_threadsafe(send_vset_power_command(voltage), loop)


def send_vref_command() -> None:
    value = reference_var.get()
    voltage = 0 if value == "OFF" else int(float(value[:-1]) * 1000)
    asyncio.run_coroutine_threadsafe(send_vref_power_command(voltage), loop)


def send_sample_rate() -> None:
    try:
        rate = int(float(sample_rate_var.get().replace("Hz", "")))
    except ValueError:
        return
    asyncio.run_coroutine_threadsafe(
        _apply_sample_rate(rate, bool(notch_filter_state.get())), loop)


async def _apply_sample_rate(rate: int, notch_active: bool) -> None:
    await set_sample_rate_command(rate)
    if notch_active:
        await asyncio.sleep(0.05)
        await send_notch_command(1)


def lock_file_selection_widgets() -> None:
    file_name_entry.config(state="disabled")
    directory_button.config(state="disabled")
    directory_entry.config(state="disabled")


def unlock_file_selection_widgets() -> None:
    file_name_entry.config(state="normal")
    directory_button.config(state="normal")
    directory_entry.config(state="readonly")


def lock_imu_selection_widgets() -> None:
    for combo in imu_comboboxes:
        combo.config(state="disabled")


def unlock_imu_selection_widgets() -> None:
    for combo in imu_comboboxes:
        combo.config(state="readonly")


def clear_file_entries() -> None:
    file_name_var.set("")
    directory_var.set("")


def toggle_file_saving() -> None:
    if save_button.cget("text") == "ON":
        config_if_changed(save_button, text="OFF", style="off.Toggle.TButton")
        lock_file_selection_widgets()
    else:
        config_if_changed(save_button, text="ON", style="on.Toggle.TButton")
        unlock_file_selection_widgets()


# ---------------------------------------------------------------------------
# Responsive
# ---------------------------------------------------------------------------
class ResponsiveGrid:

    def __init__(self, frame, cells, min_cell_width: int, pad: int):
        self.frame = frame
        self.cells = list(cells)
        self.hint_width = max(40, int(min_cell_width))
        self.min_cell_width = self.hint_width
        self.pad = pad
        self.columns = 0
        self._measured = False

    def measure(self) -> bool:
        widest = 0
        for label, widget in self.cells:
            for candidate in (label, widget):
                if candidate is not None:
                    widest = max(widest, candidate.winfo_reqwidth())
        if widest > 1:
            self.min_cell_width = max(self.hint_width // 2, widest + self.pad * 2)
            self._measured = True
        return self._measured

    def relayout(self, available_width: int) -> None:
        if not self._measured:
            self.measure()
        usable = max(0, int(available_width) - 4 * self.pad)
        columns = max(1, min(len(self.cells), usable // self.min_cell_width))
        if columns == self.columns:
            return
        for col in range(self.columns):
            self.frame.columnconfigure(col, weight=0, minsize=0)
        for index, (label, widget) in enumerate(self.cells):
            row, col = divmod(index, columns)
            if label is not None:
                label.grid(row=row * 2, column=col, padx=self.pad // 2,
                           pady=(self.pad // 2, 0), sticky="ew")
                widget.grid(row=row * 2 + 1, column=col, padx=self.pad // 2,
                            pady=(0, self.pad // 2), sticky="ew")
            else:
                widget.grid(row=row, column=col, padx=self.pad // 2,
                            pady=self.pad // 2, sticky="ew")
        for col in range(columns):
            self.frame.columnconfigure(col, weight=1, minsize=self.min_cell_width)
        self.columns = columns


RESPONSIVE_GRIDS = []
_layout_state = {"stacked": None, "job": None, "width": 0}


def register_responsive(grid, side: str):
    RESPONSIVE_GRIDS.append((grid, side))
    return grid


def apply_main_layout(width: int) -> None:
    stacked = width < STACK_BREAKPOINT_PX
    if stacked != _layout_state["stacked"]:
        _layout_state["stacked"] = stacked
        if stacked:
            content.columnconfigure(0, weight=1, uniform="")
            content.columnconfigure(1, weight=0, uniform="")
            content.rowconfigure(1, weight=1)
            left_frame.grid_configure(row=0, column=0, sticky="nsew", padx=0)
            right_frame.grid_configure(row=1, column=0, sticky="nsew",
                                       padx=0, pady=(PAD * 2, 0))
        else:
            content.columnconfigure(0, weight=3, uniform="cols")
            content.columnconfigure(1, weight=2, uniform="cols")
            content.rowconfigure(1, weight=0)
            left_frame.grid_configure(row=0, column=0, sticky="nsew", padx=0)
            right_frame.grid_configure(row=0, column=1, sticky="nsew",
                                       padx=(PAD * 2, 0), pady=0)
    left_width = width if stacked else int(width * 0.60)
    right_width = width if stacked else int(width * 0.40)
    for grid, side in RESPONSIVE_GRIDS:
        grid.relayout(left_width if side == "left" else right_width)


def schedule_main_layout(width: int) -> None:
    if width <= 1 or abs(width - _layout_state["width"]) < LAYOUT_WIDTH_THRESHOLD_PX:
        return
    _layout_state["width"] = width
    if _layout_state["job"] is not None:
        try:
            root.after_cancel(_layout_state["job"])
        except tk.TclError:
            pass
    _layout_state["job"] = root.after(RESIZE_DEBOUNCE_MS,
                                      lambda: apply_main_layout(width))


class ScrollableFrame(ttk.Frame):
    def __init__(self, master, on_resize=None, **kwargs):
        super().__init__(master, **kwargs)
        self.on_resize = on_resize
        self._item_width = 0
        self._scroll_job = None
        self._vbar_shown = True
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0)
        self.vbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self._window = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vbar.grid(row=0, column=1, sticky="ns")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)

    def _on_inner_configure(self, _event=None) -> None:
        if self._scroll_job is not None:
            try:
                self.after_cancel(self._scroll_job)
            except tk.TclError:
                pass
        self._scroll_job = self.after(SCROLLREGION_DEBOUNCE_MS, self._sync_scroll)

    def _sync_scroll(self) -> None:
        """Recalcule la zone dÃ©filante et masque la barre si tout tient."""
        bbox = self.canvas.bbox("all")
        if not bbox:
            return
        self.canvas.configure(scrollregion=bbox)
        overflow = (bbox[3] - bbox[1]) - self.canvas.winfo_height()
        if not self._vbar_shown and overflow > 8:
            self._vbar_shown = True
            self.vbar.grid(row=0, column=1, sticky="ns")
        elif self._vbar_shown and overflow < -(self.vbar.winfo_reqwidth() + 24):
            self._vbar_shown = False
            self.vbar.grid_remove()

    def _on_canvas_configure(self, event) -> None:
        width = event.width
        if width != self._item_width:
            self._item_width = width
            self.canvas.itemconfigure(self._window, width=width)
        if self.on_resize is not None:
            self.on_resize(event.width)

    def _bind_wheel(self, _event=None) -> None:
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.canvas.bind_all(sequence, self._on_wheel)

    def _unbind_wheel(self, _event=None) -> None:
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.canvas.unbind_all(sequence)

    def _on_wheel(self, event) -> None:
        if event.num == 4:
            delta = -1
        elif event.num == 5:
            delta = 1
        else:
            delta = -1 if event.delta > 0 else 1
        self.canvas.yview_scroll(delta, "units")


class BatteryGauge(tk.Canvas):

    def __init__(self, master, width=46, height=24, **kwargs):
        super().__init__(master, width=width, height=height,
                         highlightthickness=0, borderwidth=0, **kwargs)
        self._bw, self._bh = width, height
        self._soc = 0
        self._colour = PAL["bad"]
        self.restyle()

    def set_level(self, soc: int, colour: str) -> None:
        if (soc, colour) == (self._soc, self._colour):
            return
        self._soc, self._colour = soc, colour
        self._draw()

    def restyle(self) -> None:
        try:
            self.configure(bg=style.lookup("TFrame", "background") or PAL["surface"])
        except tk.TclError:
            pass
        self._draw()

    def _draw(self) -> None:
        self.delete("all")
        w, h = self._bw, self._bh
        body_w = w - 5
        self.create_rectangle(1, 2, body_w, h - 2, outline=PAL["muted"], width=2)
        self.create_rectangle(body_w + 1, h // 3, w - 1, 2 * h // 3,
                              outline=PAL["muted"], fill=PAL["muted"], width=1)
        usable = body_w - 6
        filled = max(0, min(usable, int(usable * self._soc / 100.0)))
        if filled:
            self.create_rectangle(4, 5, 4 + filled, h - 5,
                                  outline="", fill=self._colour)


def section(parent, title: str, row: int, accent: str = "info", icon: str = ""):
    label = f" {BULLET}  {title} " if USE_ICONS else f" {title} "
    frame = ttk.LabelFrame(parent, text=label, padding=PAD * 2,
                           style=f"{accent}.TLabelframe")
    frame.grid(row=row, column=0, pady=(0, PAD * 2), sticky="ew")
    frame.columnconfigure(0, weight=1)
    return frame


# ---------------------------------------------------------------------------
# FenÃªtre principale
# ---------------------------------------------------------------------------
root = tk.Tk()
root.title("BioBLU â€” GEL-4072")
APP_ICON = make_app_icon()
root.iconphoto(True, APP_ICON)
_mark("Tk crÃ©Ã©")

SCREEN_W = root.winfo_screenwidth()
SCREEN_H = root.winfo_screenheight()
WIN_W = max(900, min(int(SCREEN_W * 0.92), 1600))
WIN_H = max(620, min(int(SCREEN_H * 0.90), 1100))
root.geometry(f"{WIN_W}x{WIN_H}"
              f"+{max(0, (SCREEN_W - WIN_W) // 2)}+{max(0, (SCREEN_H - WIN_H) // 6)}")
root.minsize(min(560, SCREEN_W - 40), min(480, SCREEN_H - 80))

root.withdraw()

FONT_FAMILY = "Segoe UI" if sys.platform.startswith("win") else "Helvetica"
FONT_SIZE = max(8, min(13, int(round(9 * SCREEN_H / 1080))))
PAD = max(2, min(8, int(round(4 * SCREEN_H / 1080))))
CELL_W = int(round(86 * FONT_SIZE / 9))

style = Style()


def blend(colour: str, background: str, ratio: float) -> str:
    c = [int(colour[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(background[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(
        round(c[i] * ratio + b[i] * (1 - ratio)) for i in range(3))


ACTION_COLOURS = {"success": "ok", "danger": "bad", "warning": "warn",
                  "secondary": "idle", "primary": "primary", "info": "info"}


def configure_action_styles() -> None:
    surface = style.lookup("TFrame", "background") or PAL["surface"]
    for tone, key in ACTION_COLOURS.items():
        colour = PAL[key]

        solid = f"{tone}.Act.TButton"
        style.configure(solid, background=colour, foreground=PAL["accent"],
                        bordercolor=colour, lightcolor=colour, darkcolor=colour,
                        focuscolor=colour, borderwidth=1,
                        font=(FONT_FAMILY, FONT_SIZE))
        style.map(solid,
                  background=[("disabled", blend(colour, surface, 0.30)),
                              ("pressed", blend(colour, "#000000", 0.75)),
                              ("active", blend(colour, "#ffffff", 0.82))],
                  foreground=[("disabled", blend(colour, surface, 0.75))],
                  bordercolor=[("disabled", blend(colour, surface, 0.45))])

        outline = f"{tone}.ActOutline.TButton"
        style.configure(outline, background=surface, foreground=colour,
                        bordercolor=colour, lightcolor=surface, darkcolor=surface,
                        focuscolor=surface, borderwidth=1,
                        font=(FONT_FAMILY, FONT_SIZE))
        style.map(outline,
                  background=[("active", blend(colour, surface, 0.22)),
                              ("pressed", blend(colour, surface, 0.42))],
                  foreground=[("disabled", blend(colour, surface, 0.50))],
                  bordercolor=[("disabled", blend(colour, surface, 0.35))])


def configure_toggle_styles() -> None:
    surface = style.lookup("TFrame", "background") or PAL["surface"]
    pale = 0.30 if current_theme == "dark" else 0.16
    edge = 0.55 if current_theme == "dark" else 0.40
    for name, tone in (("on", "ok"), ("off", "bad"), ("wait", "warn")):
        fill = blend(PAL[tone], surface, pale)
        border = blend(PAL[tone], surface, edge)
        text = PAL[tone] if current_theme == "light" else blend(PAL[tone],
                                                                "#ffffff", 0.75)
        target = f"{name}.Toggle.TButton"
        style.configure(target, background=fill, foreground=text,
                        bordercolor=border, lightcolor=fill, darkcolor=fill,
                        focuscolor=fill, borderwidth=1,
                        font=(FONT_FAMILY, FONT_SIZE))
        style.map(target,
                  background=[("disabled", blend(fill, surface, 0.45)),
                              ("pressed", blend(PAL[tone], surface, 0.75)),
                              ("active", blend(PAL[tone], surface, edge))],
                  foreground=[("disabled", PAL["muted"])],
                  bordercolor=[("disabled", blend(border, surface, 0.4))])


def _style_tk_widgets() -> None:
    scroller.canvas.configure(
        bg=style.lookup("TFrame", "background") or PAL["surface"])
    device_listbox.configure(bg=PAL["listbox_bg"], fg=PAL["text"],
                             selectbackground=PAL["listbox_sel"],
                             selectforeground=PAL["text"],
                             highlightthickness=0, borderwidth=0,
                             font=(FONT_FAMILY, FONT_SIZE))
    battery_icon.restyle()
    set_link_state(link_state)


def apply_theme(name: str) -> None:
    global current_theme, PAL
    current_theme = name
    PAL = PALETTES[name]

    available = set(style.theme_names())
    chosen = next((t for t in PAL["theme"] if t in available), PAL["theme"][-1])
    try:
        style.theme_use(chosen)
    except tk.TclError:
        pass

    style.configure("TLabel", font=(FONT_FAMILY, FONT_SIZE))
    style.configure("TButton", font=(FONT_FAMILY, FONT_SIZE))
    style.configure("TCheckbutton", font=(FONT_FAMILY, FONT_SIZE))
    style.configure("TEntry", font=(FONT_FAMILY, FONT_SIZE))
    style.configure("TCombobox", font=(FONT_FAMILY, FONT_SIZE))
    style.configure("TLabelframe.Label", font=(FONT_FAMILY, FONT_SIZE + 1, "bold"))
    style.configure("muted.TLabel", foreground=PAL["muted"])
    style.configure("warn.TLabel", foreground=PAL["warn"])
    style.configure("Header.TFrame", background=PAL["accent"])
    style.configure("Header.TLabel", background=PAL["accent"],
                    foreground=PAL["accent_text"], font=(FONT_FAMILY, FONT_SIZE))
    style.configure("Header.TCheckbutton", background=PAL["accent"],
                    foreground=PAL["accent_text"], font=(FONT_FAMILY, FONT_SIZE))
    style.configure("HeaderTitle.TLabel", background=PAL["accent"],
                    foreground=PAL["accent_text"],
                    font=(FONT_FAMILY, FONT_SIZE + 6, "bold"))
    style.configure("Status.TFrame", background=PAL["surface"])

    for tone in ("ok", "warn", "bad", "idle"):
        style.configure(f"{tone}.Pill.TLabel", background=PAL[tone],
                        foreground=PAL[f"{tone}_text"],
                        font=(FONT_FAMILY, FONT_SIZE, "bold"), padding=(PAD, PAD // 2))
        style.configure(f"{tone}.Battery.TLabel", foreground=PAL[tone],
                        font=(FONT_FAMILY, FONT_SIZE + 12))
        style.configure(f"{tone}.Horizontal.TProgressbar",
                        background=PAL[tone], troughcolor=PAL["grid"])
    for i, colour in enumerate(CHANNEL_COLORS):
        style.configure(f"Ch{i}.TLabel", foreground=colour,
                        font=(FONT_FAMILY, FONT_SIZE, "bold"))

    configure_toggle_styles()
    configure_action_styles()
    root.option_add("*TCombobox*Listbox.font", (FONT_FAMILY, FONT_SIZE))
    _widget_cache.clear()     

    try:
        _style_tk_widgets()
    except (tk.TclError, NameError):
        pass


apply_theme("dark")
_mark("thÃ¨me appliquÃ©")

root.columnconfigure(0, weight=1)
root.rowconfigure(1, weight=1)

# --- En-tÃªte ---------------------------------------------------------------
header = ttk.Frame(root, style="Header.TFrame", padding=(PAD * 3, PAD * 2))
header.grid(row=0, column=0, sticky="ew")
header.columnconfigure(2, weight=1)

ttk.Label(header, text="BioBLU", style="HeaderTitle.TLabel").grid(row=0, column=0,
                                                                 sticky="w")
ttk.Label(header, text="  acquisition EMG Â· IMU",
          style="Header.TLabel").grid(row=0, column=1, sticky="w", padx=(PAD, 0))

status_pill = ttk.Label(header, text="  DÃ©connectÃ©  ", style="idle.Pill.TLabel")
status_pill.grid(row=0, column=3, sticky="e", padx=(0, PAD * 2))

auto_reconnect_var = tk.BooleanVar(value=True)
auto_reconnect_check = ttk.Checkbutton(header, text="Reconnexion auto",
                                       variable=auto_reconnect_var,
                                       style="Header.TCheckbutton")
auto_reconnect_check.grid(row=0, column=4, sticky="e", padx=(0, PAD * 2))

scroller = ScrollableFrame(root, on_resize=schedule_main_layout)
scroller.grid(row=1, column=0, sticky="nsew")

content = scroller.inner
content.columnconfigure(0, weight=3, uniform="cols")
content.columnconfigure(1, weight=2, uniform="cols")
content.rowconfigure(0, weight=1)

left_frame = ttk.Frame(content, padding=PAD * 2)
left_frame.grid(row=0, column=0, sticky="nsew")
right_frame = ttk.Frame(content, padding=PAD * 2)
right_frame.grid(row=0, column=1, sticky="nsew", padx=(PAD * 2, 0))
left_frame.columnconfigure(0, weight=1)
right_frame.columnconfigure(0, weight=1)

# --- Connexion -------------------------------------------------------------
connection_frame = section(left_frame, "Connexion", 0, "primary", "sec_link")
ttk.Label(connection_frame, text="Dispositifs dÃ©tectÃ©s",
          style="muted.TLabel").grid(row=0, column=0, sticky="w")
device_listbox = tk.Listbox(connection_frame, height=4, exportselection=False,
                            activestyle="none")
device_listbox.grid(row=1, column=0, sticky="nsew", pady=(PAD // 2, PAD))
device_listbox.bind("<<ListboxSelect>>", select_device)
connection_frame.rowconfigure(1, weight=1)

connection_buttons = ttk.Frame(connection_frame)
connection_buttons.grid(row=2, column=0, sticky="ew")
button_search = ttk.Button(connection_buttons, text=ic("search", "Rechercher"),
                           style="primary.Act.TButton", command=searching)
button_connect = ttk.Button(
    connection_buttons, text=ic("connect", "Connecter"), style="success.ActOutline.TButton",
    command=lambda: asyncio.run_coroutine_threadsafe(on_connect(), loop))
button_disconnect = ttk.Button(connection_buttons, text=ic("disconnect", "DÃ©connecter"),
                               style="danger.ActOutline.TButton", command=user_disconnect)
register_responsive(ResponsiveGrid(
    connection_buttons,
    [(None, button_search), (None, button_connect), (None, button_disconnect)],
    CELL_W + 30, PAD), "left")

# --- Mode d'envoi ----------------------------------------------------------
sending_mode_frame = section(left_frame, "Mode de transmission", 1, "info", "sec_send")
usb_button = ttk.Button(sending_mode_frame, text=ic("usb", "USB"),
                        style="primary.ActOutline.TButton",
                        command=lambda: select_transmission("USB"))
bluetooth_button = ttk.Button(sending_mode_frame, text=ic("bluetooth", "BLUETOOTH"),
                              style="primary.ActOutline.TButton",
                              command=lambda: select_transmission("BLUETOOTH"))
unknown_button = ttk.Button(sending_mode_frame, text=ic("unknown", "INCONNU"), state="disabled",
                            style="primary.ActOutline.TButton")
register_responsive(ResponsiveGrid(
    sending_mode_frame,
    [(None, usb_button), (None, bluetooth_button), (None, unknown_button)],
    CELL_W + 20, PAD), "left")

# --- Acquisition -----------------------------------------------------------
device_config_frame = section(left_frame, "Acquisition", 2, "success", "sec_run")
start_button = ttk.Button(device_config_frame, text=ic("start", "DÃ‰MARRER"), style="success.Act.TButton",
                          command=lambda: acquisition_command(DeviceConfiguration.START))
stop_button = ttk.Button(device_config_frame, text=ic("stop", "ARRÃŠTER"), style="danger.Act.TButton",
                         command=lambda: acquisition_command(DeviceConfiguration.STOP))
pause_button = ttk.Button(device_config_frame, text=ic("pause", "PAUSE"),
                          style="primary.ActOutline.TButton",
                          command=lambda: acquisition_command(DeviceConfiguration.PAUSE))
restart_button = ttk.Button(
    device_config_frame, text=ic("restart", "RELANCER"), style="primary.ActOutline.TButton",
    command=lambda: acquisition_command(DeviceConfiguration.RESTART))
reset_button = ttk.Button(
    device_config_frame, text=ic("reset", "RÃ‰INITIALISER"),
    style="warning.Act.TButton", command=reset_everything)
waiting_button = ttk.Button(device_config_frame, text=ic("waiting", "ATTENTE"), state="disabled",
                            style="primary.ActOutline.TButton")
register_responsive(ResponsiveGrid(
    device_config_frame,
    [(None, start_button), (None, stop_button), (None, pause_button),
     (None, restart_button), (None, reset_button), (None, waiting_button)],
    CELL_W, PAD), "left")

# --- ADC -------------------------------------------------------------------
emg_config_frame = section(left_frame, "Convertisseurs analogiques", 3, "primary", "sec_adc")

sampling_rate_frame = ttk.Frame(emg_config_frame)
sampling_rate_frame.grid(row=0, column=0, sticky="ew", pady=(0, PAD))
ttk.Label(sampling_rate_frame, text="Ã‰chantillonnage").grid(row=0, column=0,
                                                            padx=(0, PAD))
sample_rate_var = tk.StringVar()
sample_rate_combobox = ttk.Combobox(sampling_rate_frame, textvariable=sample_rate_var,
                                    state="readonly", width=8,
                                    values=["500Hz", "1000Hz", "2000Hz", "4000Hz"])
sample_rate_combobox.grid(row=0, column=1, sticky="ew")
sample_rate_combobox.current(2)
sample_rate_button = ttk.Button(sampling_rate_frame, text=ic("apply", "Appliquer"),
                                style="primary.Act.TButton", command=send_sample_rate)
sample_rate_button.grid(row=0, column=2, padx=(PAD, 0))
sampling_rate_frame.columnconfigure(1, weight=1)

adc_buttons_frame = ttk.Frame(emg_config_frame)
adc_buttons_frame.grid(row=1, column=0, sticky="ew")

emg0_state = tk.BooleanVar(value=False)
emg1_state = tk.BooleanVar(value=False)
emg2_state = tk.BooleanVar(value=False)
imp1_state = tk.BooleanVar(value=False)
imp2_state = tk.BooleanVar(value=False)
imp3_state = tk.BooleanVar(value=False)

_adc_states = [emg0_state, emg1_state, emg2_state, imp1_state, imp2_state, imp3_state]

adc_cells = []
adc_toggle_widgets = []
for index, state_var in enumerate(_adc_states):
    on_cmd, off_cmd = ADC_COMMANDS[index]
    # La pastille reprend exactement la couleur de la courbe du canal.
    label = ttk.Label(adc_buttons_frame, text=f"â— ADC{index}",
                      style=f"Ch{index}.TLabel", anchor="center")
    button = ttk.Button(adc_buttons_frame, text="OFF", style="off.Toggle.TButton")
    button.config(command=lambda b=button, s=state_var, on=on_cmd, off=off_cmd:
                  toggle_button(b, on, off, s))
    adc_cells.append((label, button))
    adc_toggle_widgets.append((button, state_var))

notch_label = ttk.Label(adc_buttons_frame, text="Filtre notch", anchor="center")
notch_filter_state = tk.BooleanVar(value=False)
notch_filter_button = ttk.Button(
    adc_buttons_frame, text="INACTIVE", style="off.Toggle.TButton",
    command=lambda: toggle_notch_button(notch_filter_button, notch_filter_state))
adc_cells.append((notch_label, notch_filter_button))
register_responsive(ResponsiveGrid(adc_buttons_frame, adc_cells, CELL_W - 10, PAD),
                    "left")

# --- IMU -------------------------------------------------------------------
imu_config_frame = section(left_frame, "Centrale inertielle", 4, "info", "sec_imu")
ttk.Label(imu_config_frame, text="Alimentation").grid(row=0, column=0, sticky="w")
imu_power_state = tk.BooleanVar(value=False)
imu_power_button = ttk.Button(
    imu_config_frame, text="OFF", style="off.Toggle.TButton",
    command=lambda: toggle_button_imu(imu_power_button, 1, 0, imu_power_state))
imu_power_button.grid(row=0, column=1, sticky="ew", pady=PAD // 4)

accelerometer_var = tk.StringVar(value="OFF")
gyroscope_var = tk.StringVar(value="OFF")
magnetometer_var = tk.StringVar(value="OFF")
quaternion_var = tk.StringVar(value="OFF")

imu_comboboxes = []
for row, (text, var, freqs) in enumerate([
        ("AccÃ©lÃ©romÃ¨tre", accelerometer_var, range(5, 101, 5)),
        ("Gyroscope", gyroscope_var, range(5, 101, 5)),
        ("MagnÃ©tomÃ¨tre", magnetometer_var, range(5, 71, 5)),
        ("Quaternion", quaternion_var, range(5, 101, 5))], start=1):
    ttk.Label(imu_config_frame, text=text).grid(row=row, column=0, sticky="w")
    combo = ttk.Combobox(imu_config_frame, textvariable=var, state="readonly",
                         width=8, values=["OFF"] + [f"{i}Hz" for i in freqs])
    combo.grid(row=row, column=1, sticky="ew", pady=PAD // 4)
    imu_comboboxes.append(combo)

(accelerometer_combobox, gyroscope_combobox,
 magnetometer_combobox, quaternion_combobox) = imu_comboboxes
imu_config_frame.columnconfigure(0, weight=1)
imu_config_frame.columnconfigure(1, weight=2)

# --- Enregistrement --------------------------------------------------------
file_save_frame = section(left_frame, "Enregistrement", 5, "secondary", "sec_save")
ttk.Label(file_save_frame, text="Journalisation CSV").grid(row=0, column=0, sticky="w")
save_button = ttk.Button(file_save_frame, text="OFF", style="off.Toggle.TButton",
                         command=toggle_file_saving)
save_button.grid(row=0, column=1, sticky="ew", pady=PAD // 4)

ttk.Label(file_save_frame, text="Nom du fichier").grid(row=1, column=0, sticky="w")
file_name_var = tk.StringVar()


def format_file_name(_event=None) -> None:
    name = file_name_var.get().strip().replace(" ", "_")
    if name and not name.endswith(".csv"):
        name += ".csv"
    file_name_var.set(name)


file_name_entry = ttk.Entry(file_save_frame, textvariable=file_name_var)
file_name_entry.grid(row=1, column=1, sticky="ew", pady=PAD // 4)
file_name_entry.bind("<FocusOut>", format_file_name)
file_name_entry.bind("<Return>", format_file_name)

directory_var = tk.StringVar()


def select_directory() -> None:
    selected = filedialog.askdirectory()
    if selected:
        directory_var.set(selected)


directory_button = ttk.Button(file_save_frame, text=ic("folder", "RÃ©pertoireâ€¦"),
                              style="primary.ActOutline.TButton", command=select_directory)
directory_button.grid(row=2, column=0, sticky="ew", pady=PAD // 4)
directory_entry = ttk.Entry(file_save_frame, textvariable=directory_var,
                            state="readonly")
directory_entry.grid(row=2, column=1, sticky="ew", pady=PAD // 4)
file_save_frame.columnconfigure(1, weight=1)
_mark("colonne gauche")

# --- Alimentation ----------------------------------------------------------
battery_frame = section(right_frame, "Alimentation", 0, "warning", "sec_batt")
battery_icon = BatteryGauge(battery_frame)
battery_icon.grid(row=0, column=0, rowspan=2, padx=(0, PAD * 2))
battery_status_text = tk.StringVar(value="Sur batterie")
ttk.Label(battery_frame, textvariable=battery_status_text).grid(row=0, column=1,
                                                                sticky="w")
battery_bar = ttk.Progressbar(battery_frame, maximum=100, value=0,
                              style="bad.Horizontal.TProgressbar")
battery_bar.grid(row=1, column=1, sticky="ew")
battery_frame.columnconfigure(1, weight=1)

voltage_frame = ttk.Frame(battery_frame)
voltage_frame.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(PAD, 0))
vbat_text = tk.StringVar(value="VBAT â€”")
vsys_text = tk.StringVar(value="VSYS â€”")
vbus_text = tk.StringVar(value="VBUS â€”")
soc_text = tk.StringVar(value="SOC â€”")
voltage_cells = [(None, ttk.Label(voltage_frame, textvariable=v, style="muted.TLabel"))
                 for v in (vbat_text, vsys_text, vbus_text, soc_text)]
register_responsive(ResponsiveGrid(voltage_frame, voltage_cells, CELL_W, PAD), "right")

# --- Analogique ------------------------------------------------------------
analog_config_frame = section(right_frame, "Configuration analogique", 1, "warning", "sec_analog")
VOLTAGE_START, VOLTAGE_END, VOLTAGE_STEP = 1.0, 3.4, 0.1
voltages = [VOLTAGE_START + i * VOLTAGE_STEP
            for i in range(int(round((VOLTAGE_END - VOLTAGE_START) / VOLTAGE_STEP)) + 1)]

ttk.Label(analog_config_frame, text="Alimentation analogique").grid(
    row=0, column=0, columnspan=2, sticky="w")
analog_power_var = tk.StringVar(value="OFF")
analog_power_combobox = ttk.Combobox(analog_config_frame, textvariable=analog_power_var,
                                     state="readonly", width=8,
                                     values=["OFF"] + [f"{v:.1f}V" for v in voltages])
analog_power_combobox.grid(row=1, column=0, sticky="ew", pady=PAD // 4)
vset_button = ttk.Button(analog_config_frame, text=ic("apply", "Appliquer"),
                         style="warning.Act.TButton", command=send_vset_command)
vset_button.grid(row=1, column=1, padx=(PAD, 0))

ttk.Label(analog_config_frame, text="RÃ©fÃ©rence").grid(row=2, column=0, columnspan=2,
                                                      sticky="w", pady=(PAD, 0))
reference_var = tk.StringVar(value="OFF")
reference_combobox = ttk.Combobox(analog_config_frame, textvariable=reference_var,
                                  state="readonly", width=8, values=["OFF"])
reference_combobox.grid(row=3, column=0, sticky="ew", pady=PAD // 4)
vref_button = ttk.Button(analog_config_frame, text=ic("apply", "Appliquer"),
                         style="warning.Act.TButton", command=send_vref_command)
vref_button.grid(row=3, column=1, padx=(PAD, 0))
analog_config_frame.columnconfigure(0, weight=1)


def update_reference_values(selected_voltage: str) -> None:
    if not selected_voltage or selected_voltage == "OFF":
        reference_combobox["values"] = ["OFF"]
        return
    try:
        max_voltage = float(selected_voltage[:-1])
    except ValueError:
        reference_combobox["values"] = ["OFF"]
        return
    valid = [v for v in voltages if v <= max_voltage - 1]
    reference_combobox["values"] = ["OFF"] + [f"{v:.1f}V" for v in valid]


analog_power_combobox.bind(
    "<<ComboboxSelected>>",
    lambda _e: update_reference_values(analog_power_combobox.get()))

# --- GPIO ------------------------------------------------------------------
gpio_control_frame = section(right_frame, "Sorties numÃ©riques", 2, "info", "sec_gpio")
gpio0_state = tk.BooleanVar(value=False)
gpio1_state = tk.BooleanVar(value=False)
gpio2_state = tk.BooleanVar(value=False)

gpio_cells = []
gpio_toggle_widgets = []
for text, state_var, name in (("GPIO 1.0", gpio0_state, "GPIO0"),
                              ("GPIO 0.4", gpio1_state, "GPIO1"),
                              ("GPIO 0.26", gpio2_state, "GPIO2")):
    label = ttk.Label(gpio_control_frame, text=text, anchor="center")
    button = ttk.Button(gpio_control_frame, text="LOW", style="off.Toggle.TButton")
    button.config(command=lambda b=button, s=state_var, n=name:
                  toggle_gpio_button(b, s, n))
    gpio_cells.append((label, button))
    gpio_toggle_widgets.append((button, state_var))
register_responsive(ResponsiveGrid(gpio_control_frame, gpio_cells, CELL_W, PAD), "right")

# --- PWM -------------------------------------------------------------------
pwm_control_frame = section(right_frame, "Signal PWM", 3, "primary", "sec_pwm")
duty_cycle_var = tk.StringVar()
frequency_var = tk.StringVar()
pwm_state = tk.BooleanVar(value=False)
duty_label = ttk.Label(pwm_control_frame, text="Rapport cyclique (%)")
duty_cycle_entry = ttk.Entry(pwm_control_frame, textvariable=duty_cycle_var, width=10)
frequency_label = ttk.Label(pwm_control_frame, text="FrÃ©quence (Hz)")
frequency_entry = ttk.Entry(pwm_control_frame, textvariable=frequency_var, width=10)
pwm_output_label = ttk.Label(pwm_control_frame, text="Sortie")
pwm_button = ttk.Button(pwm_control_frame, text="OFF", style="off.Toggle.TButton",
                        command=lambda: toggle_pwm(pwm_button, pwm_state))
register_responsive(ResponsiveGrid(
    pwm_control_frame,
    [(duty_label, duty_cycle_entry), (frequency_label, frequency_entry),
     (pwm_output_label, pwm_button)], CELL_W + 10, PAD), "right")

# --- Statistiques ----------------------------------------------------------
stats_frame = section(right_frame, "Statistiques de transmission", 4, "secondary", "sec_stats")
stats_rows = []
for col, title in enumerate(("canal", "reÃ§us", "Hz", "perte")):
    ttk.Label(stats_frame, text=title, style="muted.TLabel").grid(row=0, column=col, sticky="w")
row_names = [(f"â— ADC{i}", f"Ch{i}.TLabel") for i in range(N_ADC)] + \
    [(name, "TLabel") for name, _first in IMU_GROUPS]
for r, (name, row_style) in enumerate(row_names, start=1):
    ttk.Label(stats_frame, text=name, style=row_style).grid(row=r, column=0, sticky="w")
    cells = []
    for col in (1, 2, 3):
        cell = ttk.Label(stats_frame, text="â€”", style="muted.TLabel")
        cell.grid(row=r, column=col, sticky="w")
        cells.append(cell)
    stats_rows.append(cells)
last_row = len(row_names) + 1
total_samples_label = ttk.Label(stats_frame, style="muted.TLabel", text="En attente de donnÃ©esâ€¦")
total_samples_label.grid(row=last_row, column=0, columnspan=4, sticky="w", pady=(PAD, 0))
missed_samples_label = ttk.Label(stats_frame, style="warn.TLabel", text="")
missed_samples_label.grid(row=last_row + 1, column=0, columnspan=4, sticky="w")
for col in range(4):
    stats_frame.columnconfigure(col, weight=1)

# --- Ã‰tat du dispositif ----------------------------------------------------
settings_frame = section(right_frame, "Ã‰tat du dispositif", 5, "secondary", "sec_state")
settings_text = tk.StringVar(value="En attente de connexionâ€¦")
settings_label = ttk.Label(settings_frame, textvariable=settings_text,
                           style="muted.TLabel", justify="left", wraplength=380)
settings_label.grid(row=0, column=0, sticky="ew")


def _rewrap_settings(event) -> None:
    new_wrap = max(200, event.width - 4 * PAD)
    # Seuil : changer le wraplength modifie la taille demandÃ©e du label, donc
    # celle du cadre ; sans seuil on boucle sur <Configure>.
    if abs(int(settings_label.cget("wraplength") or 0) - new_wrap) > 8:
        settings_label.configure(wraplength=new_wrap)


settings_frame.bind("<Configure>", _rewrap_settings)

ship_mode_frame = section(right_frame, "Mise hors tension", 6, "danger", "sec_off")
shutdown_button = ttk.Button(
    ship_mode_frame, text=ic("power", "Ã‰teindre le dispositif"),
    style="danger.Act.TButton", command=confirm_shutdown)
shutdown_button.grid(row=0, column=0, sticky="ew")

# --- Barre d'Ã©tat ----------------------------------------------------------
status_bar = ttk.Frame(root, style="Status.TFrame", padding=(PAD * 3, PAD))
status_bar.grid(row=2, column=0, sticky="ew")
status_bar.columnconfigure(0, weight=1)
status_message = ttk.Label(status_bar, text="PrÃªt.", style="muted.TLabel")
status_message.grid(row=0, column=0, sticky="w")
ttk.Label(status_bar, style="muted.TLabel",
          text="Gosselin Â· Bouzid Â· Mascret â€” v4.2").grid(row=0, column=1, sticky="e")

ACTION_TONES.update({start_button: "success", stop_button: "danger",
                     pause_button: "warning", restart_button: "info",
                     reset_button: "warning", waiting_button: "secondary"})
ACTION_STATES.update({start_button: "START", stop_button: "STOP",
                      pause_button: "PAUSE", restart_button: "RESTART",
                      reset_button: "RESET", waiting_button: "WAITING"})
for _btn, _tone in ACTION_TONES.items():
    _btn.configure(style=f"{_tone}.Outline.TButton")

# Widgets de configuration : verrouillÃ©s dÃ¨s qu'une acquisition tourne.
CONFIG_CONTROLS = [usb_button, bluetooth_button, sample_rate_combobox,
                   sample_rate_button, notch_filter_button, imu_power_button,
                   analog_power_combobox, vset_button, reference_combobox,
                   vref_button, save_button, duty_cycle_entry, frequency_entry,
                   pwm_button] \
    + [b for b, _ in adc_toggle_widgets] + [b for b, _ in gpio_toggle_widgets]

ACQUISITION_CONTROLS = [start_button, stop_button, pause_button, restart_button,
                        reset_button, usb_button, bluetooth_button, shutdown_button]

install_hints({
    button_search: "Recherche impossible tant qu'un dispositif est connectÃ©.",
    button_connect: "SÃ©lectionnez d'abord un dispositif dans la liste.",
    button_disconnect: "Aucune connexion en cours.",
    start_button: lambda: _start_hint(),
    stop_button: "Aucune acquisition en cours.",
    pause_button: "Aucune acquisition en cours.",
    restart_button: "Aucune acquisition en cours.",
    reset_button: "Connectez un dispositif.",
    shutdown_button: "ArrÃªtez l'acquisition avant d'Ã©teindre le dispositif.",
    sample_rate_combobox: "La configuration est verrouillÃ©e pendant l'acquisition.",
    sample_rate_button: "La configuration est verrouillÃ©e pendant l'acquisition.",
    save_button: "L'enregistrement se rÃ¨gle avant de dÃ©marrer l'acquisition.",
    notch_filter_button: "La configuration est verrouillÃ©e pendant l'acquisition.",
    imu_power_button: "La configuration est verrouillÃ©e pendant l'acquisition.",
    usb_button: "Le mode de transmission se change Ã  l'arrÃªt.",
    bluetooth_button: "Le mode de transmission se change Ã  l'arrÃªt.",
})

install_click_feedback([button_search, button_connect, button_disconnect,
                        start_button, stop_button, pause_button, restart_button,
                        reset_button, sample_rate_button, vset_button, vref_button,
                        directory_button, shutdown_button]
                       + [b for b, _ in adc_toggle_widgets]
                       + [b for b, _ in gpio_toggle_widgets]
                       + [notch_filter_button, imu_power_button, pwm_button,
                          save_button])
_mark("colonne droite")

_style_tk_widgets()
lock_file_selection_widgets()
update_controls()

root.update_idletasks()

_initial_width = max(320, WIN_W - scroller.vbar.winfo_reqwidth() - 4 * PAD)
_layout_state["width"] = _initial_width
settings_label.configure(wraplength=max(200, int(_initial_width * 0.40) - 4 * PAD))
apply_main_layout(_initial_width)

root.update_idletasks()
scroller._sync_scroll()
root.deiconify()          
_mark("interface affichÃ©e")


# ---------------------------------------------------------------------------
# Boucle asyncio et fermeture
# ---------------------------------------------------------------------------
def start_loop() -> None:
    asyncio.set_event_loop(loop)
    try:
        loop.run_forever()
    finally:
        try:
            tasks = [t for t in asyncio.all_tasks(loop) if not t.done()]
            for task in tasks:
                task.cancel()
            if tasks:
                loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
            loop.run_until_complete(loop.shutdown_asyncgens())
        except Exception:
            pass
        loop.close()


loop_thread = threading.Thread(target=start_loop, daemon=True)
loop_thread.start()


def on_closing() -> None:
    global plot_running, acquiring
    plot_running = False
    acquiring = False
    stop_reading.set()
    try:
        asyncio.run_coroutine_threadsafe(_disconnect_client(), loop).result(timeout=5)
    except Exception:
        pass
    stop_logging()
    loop.call_soon_threadsafe(loop.stop)
    loop_thread.join(timeout=3)
    try:
        root.quit()
        root.destroy()
    except tk.TclError:
        pass


root.protocol("WM_DELETE_WINDOW", on_closing)
reset_live_stats()
root.after(UI_PUMP_MS, pump_ui)
root.after(LINK_WATCHDOG_MS, supervise_link)
root.after(LIVE_STATS_MS, refresh_live_stats)
_mark("mainloop")

if __name__ == "__main__":
    root.mainloop()