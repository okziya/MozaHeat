"""
MOZA R9 V2 — оверлей температуры, релиз 1.0 (MozaHeat).

MozaHeat 1.0:
  • финальное имя, иконка MozaHeat.ico;
Из v11:
  • своя иконка MozaTemp.ico — и у exe-файла, и у окна в панели задач;
Из v10:
  • шестерёнка-тумблер теперь реально работает на Windows;
  • всплывающие подсказки на кнопках;
Из v9:
  • шестерёнка работает как тумблер: повторный клик закрывает меню;
Из v8:
  • отдельная кнопка сворачивания ▴/▾ на панели;
  • статус: зелёное ● Подключено при прямом чтении, оранжевое
    ⚠ Закройте Pit House, когда порт занят (данные при этом идут из лога);
  • заголовок с моделью базы (по USB PID) и именем проги;
Из v7:
  • сворачивание в одну строку перенесено с двойного клика в меню —
    случайный двойной клик при переносе окна больше не «прячет» строки
    (именно это и выглядело как пропадание строк);
Из v6:
  • строки больше не срезаются: возврат авторазмера Tk перед замером,
    контрольный дозамер через 60 мс, DPI-awareness для Windows;
  • потолок масштаба во всех режимах: окно не может стать больше экрана;
  • коллизия с краями экрана при переносе — окно не утащить за пределы
    (на нескольких мониторах граница — общий виртуальный экран);
Из v5:
  • при увеличении строки больше не пропадают: окно всегда точно
    подгоняется под контент и не уходит за край экрана;
Из v4:
  • нижняя панель кнопок: − / + (масштаб), ⚙ (меню, открывается
    привязанным к кнопке), ✕ (выход); Ctrl+колесо тоже работает;
  • окно больше не смещается при изменении размера — позиция
    фиксируется на каждом шаге масштаба;
  • окно само подстраивает размер под масштаб, пропорции сохраняются;
  • настройки (масштаб, позиция, прозрачность) запоминаются между
    запусками в %APPDATA%\\moza_temp_overlay.json.

Источник данных:
  1. COM-порт базы (протокол MOZA, VID 0x346E) — опрос раз в 2 с.
  2. Если порт занят/недоступен — автоматический откат на лог Pit House.

Требования: Python 3.9+, pyserial (py -m pip install pyserial)
Запуск:     py moza_temp_direct.py

Управление: ЛКМ — таскать, ПКМ или ⚙ — меню (там же сворачивание),
            Ctrl+колесо и кнопки −/+ — масштаб.
Поверх игры видно в режиме borderless windowed.
"""

import json
import os
import sys
import re
import time
import threading
import tkinter as tk
import tkinter.font as tkfont
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False

# ─────────────────────────── настройки ───────────────────────────

MOZA_VID = 0x346E
POLL_SERIAL_S = 2.0
POLL_LOG_MS = 3000

LOG_PATH = Path(os.path.expandvars(
    r"%LOCALAPPDATA%\MOZA Pit House\Motor_Temprature_Log.log"
))
CFG_PATH = Path(os.path.expandvars(r"%APPDATA%")) / "moza_temp_overlay.json"

WARN = 60
HOT = 72

MIN_SCALE, MAX_SCALE = 0.6, 3.0

COL_BG, COL_OK, COL_WARN, COL_HOT = "#101014", "#5fd38d", "#e8c15a", "#e8615a"
COL_LABEL, COL_DIM = "#8a8a96", "#4a4a55"

# ─────────────────────── серийный протокол MOZA ───────────────────────

FRAME_START = 0x7E
MAGIC = 13
DEV_BASE = 0x13
DEV_BASE_RESP = 0x31
GROUP_READ = 0x2B
GROUP_RESP = GROUP_READ + 0x80

CMD_SENSORS = {4: "mcu", 5: "mosfet", 6: "motor"}
PAYLOAD_BYTES = 2

# определение модели базы по USB PID (0x0012 подтверждён на живой R9 V2)
MODEL_BY_PID = {0x0012: "R9 V2"}


def checksum(data: bytes) -> int:
    return (MAGIC + sum(data)) % 256


def build_read(cmd_id: int) -> bytes:
    body = bytearray()
    body.append(FRAME_START)
    body.append(PAYLOAD_BYTES + 1)
    body.append(GROUP_READ)
    body.append(DEV_BASE)
    body.append(cmd_id)
    body += (1).to_bytes(PAYLOAD_BYTES, "big")
    body.append(checksum(body))
    return bytes(body)


def parse_frames(buf: bytearray) -> dict:
    """Разбор ответов. Кадр: start+len+group+device+body(len)+chk = 5+len байт.
    Проверено на реальных ответах R9 V2."""
    found = {}
    i = 0
    while i < len(buf):
        if buf[i] != FRAME_START:
            i += 1
            continue
        if i + 2 > len(buf):
            break
        length = buf[i + 1]
        frame_end = i + 5 + length
        if frame_end > len(buf):
            break
        frame = bytes(buf[i:frame_end])
        if checksum(frame[:-1]) == frame[-1] \
                and frame[2] == GROUP_RESP and frame[3] == DEV_BASE_RESP:
            cmd = frame[4]
            if cmd in CMD_SENSORS and length == PAYLOAD_BYTES + 1:
                raw = int.from_bytes(frame[5:5 + PAYLOAD_BYTES], "big")
                found[CMD_SENSORS[cmd]] = raw / 100.0
        i = frame_end
    del buf[:i]
    return found


class SerialSource:
    """Состояния: search | nodev | busy | ok | dead."""

    def __init__(self):
        self.data = {}
        self.ts = None
        self.state = "search"
        self.model = None          # модель базы по PID, когда найдена
        self.ok = False
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _find_port(self):
        for p in serial.tools.list_ports.comports():
            if p.vid == MOZA_VID:
                self.model = MODEL_BY_PID.get(p.pid or 0, "Base")
                return p.device
        return None

    def _set_state(self, state):
        self.state = state
        self.ok = state == "ok"

    def _run(self):
        buf = bytearray()
        port = None
        while not self._stop.is_set():
            if port is None:
                name = self._find_port()
                if name is None:
                    self._set_state("nodev")
                    time.sleep(3)
                    continue
                try:
                    port = serial.Serial(name, 115200, timeout=0.3)
                except serial.SerialException:
                    self._set_state("busy")
                    time.sleep(5)
                    continue

            try:
                buf.clear()
                for cmd in CMD_SENSORS:
                    port.write(build_read(cmd))
                    time.sleep(0.05)
                deadline = time.time() + 0.6
                while time.time() < deadline:
                    chunk = port.read(64)
                    if chunk:
                        buf += chunk
                fresh = parse_frames(buf)
                if fresh:
                    self.data.update(fresh)
                    self.ts = time.strftime("%H:%M:%S")
                    self._set_state("ok")
            except serial.SerialException:
                try:
                    port.close()
                except Exception:
                    pass
                port = None
                self._set_state("dead")
            self._stop.wait(POLL_SERIAL_S)


# ─────────────────────── лог Pit House (fallback) ───────────────────────

LOG_RE = re.compile(
    r"(?P<ts>\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}).*?"
    r"控制器温度\[(?P<mcu>[-\d.]+)°C\].*?"
    r"MOS温度\[(?P<mosfet>[-\d.]+)°C\].*?"
    r"电机定子温度\[(?P<motor>[-\d.]+)°C\]"
)


class LogSource:
    def __init__(self, path: Path):
        self.path, self.pos = path, 0

    def poll(self):
        try:
            size = self.path.stat().st_size
        except OSError:
            return None
        if size < self.pos:
            self.pos = 0
        if size == self.pos and self.pos:
            return None
        start = max(0, size - 64 * 1024) if self.pos == 0 else self.pos
        try:
            with self.path.open("r", encoding="utf-8", errors="replace") as f:
                f.seek(start)
                text = f.read()
                self.pos = f.tell()
        except OSError:
            return None
        for line in reversed(text.splitlines()):
            m = LOG_RE.search(line)
            if m:
                d = m.groupdict()
                return {
                    "mcu": float(d["mcu"]),
                    "mosfet": float(d["mosfet"]),
                    "motor": float(d["motor"]),
                    "ts": d["ts"][11:],
                }
        return None


# ─────────────────────────── настройки окна ───────────────────────────

def load_cfg() -> dict:
    try:
        return json.loads(CFG_PATH.read_text(encoding="utf-8"))
    except Exception:
        return {}


def save_cfg(cfg: dict):
    try:
        CFG_PATH.write_text(json.dumps(cfg), encoding="utf-8")
    except Exception:
        pass


# ─────────────────────────── окно ───────────────────────────

def colour_for(v: float) -> str:
    return COL_HOT if v >= HOT else COL_WARN if v >= WARN else COL_OK


class Tooltip:
    """Подсказка под виджетом после наведения курсора (~0.5 с)."""

    def __init__(self, widget, text):
        self.w, self.text = widget, text
        self.tip = None
        self.job = None
        widget.bind("<Enter>", self._schedule, add="+")
        widget.bind("<Leave>", self._hide, add="+")
        widget.bind("<Button-1>", self._hide, add="+")

    def _schedule(self, _e=None):
        self._cancel()
        self.job = self.w.after(500, self._show)

    def _show(self):
        if self.tip:
            return
        x = self.w.winfo_rootx() + self.w.winfo_width() // 2 - 20
        y = self.w.winfo_rooty() + self.w.winfo_height() + 4
        self.tip = tk.Toplevel(self.w)
        self.tip.overrideredirect(True)
        self.tip.attributes("-topmost", True)
        tk.Label(self.tip, text=self.text, font=("Segoe UI", 9),
                 bg="#26262e", fg="#d6d6de", padx=7, pady=3).pack()
        self.tip.geometry(f"+{x}+{y}")

    def _hide(self, _e=None):
        self._cancel()
        if self.tip:
            self.tip.destroy()
            self.tip = None

    def _cancel(self):
        if self.job:
            self.w.after_cancel(self.job)
            self.job = None


class Overlay:
    ROWS = (("motor", "МОТОР"), ("mosfet", "MOSFET"), ("mcu", "КОНТР."))
    # базовые размеры шрифтов при масштабе 1.0
    F_LABEL, F_VALUE, F_PEAK, F_STATUS, F_GRIP = 9, 15, 8, 8, 9

    def __init__(self, root: tk.Tk):
        self.root = root
        cfg = load_cfg()
        self.scale = min(MAX_SCALE, max(MIN_SCALE, cfg.get("scale", 1.0)))
        self.opacity = cfg.get("opacity", 0.85)
        self._pos = cfg.get("pos")          # [x, y] или None

        self.serial_src = SerialSource() if HAVE_SERIAL else None
        self.log_src = LogSource(LOG_PATH)
        self.peaks = {k: 0.0 for k, _ in self.ROWS}
        self.collapsed = False
        self._drag = (0, 0)

        root.overrideredirect(True)
        root.attributes("-topmost", True)
        root.attributes("-alpha", self.opacity)
        root.configure(bg=COL_BG)

        # именованные шрифты: меняем размер — все виджеты перерисовываются сами
        self.fonts = {
            "label": tkfont.Font(family="Consolas", size=self.F_LABEL),
            "value": tkfont.Font(family="Consolas", size=self.F_VALUE, weight="bold"),
            "peak": tkfont.Font(family="Consolas", size=self.F_PEAK),
            "status": tkfont.Font(family="Consolas", size=self.F_STATUS),
            "grip": tkfont.Font(family="Consolas", size=self.F_GRIP),
            "title": tkfont.Font(family="Consolas", size=self.F_LABEL,
                                 weight="bold"),
        }

        self.frame = tk.Frame(root, bg=COL_BG)
        self.frame.pack()
        self.value_lbls, self.peak_lbls, self._rows_widgets = {}, {}, {}

        # заголовок: модель базы подставится, когда база найдётся
        self.title_lbl = tk.Label(self.frame, text="MozaHeat",
                                  font=self.fonts["title"], fg=COL_LABEL,
                                  bg=COL_BG, anchor="w")
        self.title_lbl.grid(row=0, column=0, columnspan=4, sticky="we")

        for r, (key, caption) in enumerate(self.ROWS):
            row = r + 1
            widgets = []
            lbl = tk.Label(self.frame, text=caption, font=self.fonts["label"],
                           fg=COL_LABEL, bg=COL_BG, anchor="w", width=7)
            lbl.grid(row=row, column=0, sticky="w"); widgets.append(lbl)

            v = tk.Label(self.frame, text="--.-", font=self.fonts["value"],
                         fg=COL_DIM, bg=COL_BG, anchor="e", width=5)
            v.grid(row=row, column=1, sticky="e")
            self.value_lbls[key] = v; widgets.append(v)

            unit = tk.Label(self.frame, text="°C", font=self.fonts["label"],
                            fg=COL_LABEL, bg=COL_BG)
            unit.grid(row=row, column=2, sticky="w"); widgets.append(unit)

            p = tk.Label(self.frame, text="peak --.-", font=self.fonts["peak"],
                         fg=COL_DIM, bg=COL_BG, anchor="e", width=9)
            p.grid(row=row, column=3, sticky="e")
            self.peak_lbls[key] = p; widgets.append(p)
            self._rows_widgets[key] = widgets

        self.status = tk.Label(self.frame, text="запуск...",
                               font=self.fonts["status"],
                               fg=COL_DIM, bg=COL_BG, anchor="w")
        self.status.grid(row=len(self.ROWS) + 1, column=0, columnspan=3,
                         sticky="we")

        # нижняя панель кнопок: [-] [+] [меню] [x]
        self.btnbar = tk.Frame(self.frame, bg=COL_BG)
        self.btnbar.grid(row=len(self.ROWS) + 2, column=0, columnspan=4,
                         sticky="we")
        self._buttons = []
        self._make_btn("−", lambda: self._set_scale(self.scale - 0.1),
                       "Уменьшить")
        self._make_btn("+", lambda: self._set_scale(self.scale + 0.1),
                       "Увеличить")
        self.btn_collapse = self._make_btn("▴", self.toggle_collapse,
                                           "Свернуть / развернуть")
        self.btn_menu = self._make_btn("⚙", self._menu_from_button,
                                       "Дополнительно")
        self._make_btn("✕", self.quit, "Закрыть", fg=COL_HOT)

        self._bind_all(root, skip=set(self._buttons) | {self.btnbar})
        self._build_menu()
        self.root.bind("<Control-MouseWheel>", self._on_wheel)

        self._apply_scale(init=True)
        self.root.after(300, self.tick)

    # ---- масштабирование ----

    def _screen_bounds(self):
        """Границы рабочего пространства. На Windows — виртуальный экран
        (учитывает все мониторы), иначе — основной экран Tk."""
        try:
            import ctypes
            u = ctypes.windll.user32
            x = u.GetSystemMetrics(76)   # SM_XVIRTUALSCREEN
            y = u.GetSystemMetrics(77)
            w = u.GetSystemMetrics(78)
            h = u.GetSystemMetrics(79)
            if w > 0 and h > 0:
                return x, y, w, h
        except Exception:
            pass
        return 0, 0, self.root.winfo_screenwidth(), self.root.winfo_screenheight()

    def _clamp_pos(self, x, y, w, h):
        """Коллизия с краями: окно целиком остаётся в пределах экрана."""
        bx, by, bw, bh = self._screen_bounds()
        x = max(bx, min(x, bx + bw - w))
        y = max(by, min(y, by + bh - h))
        return x, y

    def _measure(self):
        self.root.update_idletasks()
        return self.frame.winfo_reqwidth(), self.frame.winfo_reqheight()

    def _fit_window(self, keep=None):
        """Точная подгонка окна под контент, без срезанных строк.
        1) geometry("") возвращает Tk авторазмер — любой ручной geometry
           его отключает, из-за чего строки и срезались;
        2) замер требуемого размера и явная установка с зажатой позицией;
        3) контрольный замер через 60 мс — ловит поздний пересчёт шрифтов,
           который Tk делает уже после update_idletasks."""
        x = keep[0] if keep else self.root.winfo_x()
        y = keep[1] if keep else self.root.winfo_y()
        self.root.geometry("")
        w, h = self._measure()
        x, y = self._clamp_pos(x, y, w, h)
        self.root.geometry(f"{w}x{h}+{x}+{y}")
        self.root.after(60, lambda: self._fit_recheck(x, y))

    def _fit_recheck(self, x, y):
        w, h = self._measure()
        if (w, h) != (self.root.winfo_width(), self.root.winfo_height()):
            x, y = self._clamp_pos(x, y, w, h)
            self.root.geometry(f"{w}x{h}+{x}+{y}")

    def _apply_scale(self, init: bool = False):
        keep = None if init else (self.root.winfo_x(), self.root.winfo_y())
        s = self.scale
        self.fonts["label"].configure(size=max(6, round(self.F_LABEL * s)))
        self.fonts["value"].configure(size=max(8, round(self.F_VALUE * s)))
        self.fonts["peak"].configure(size=max(6, round(self.F_PEAK * s)))
        self.fonts["status"].configure(size=max(6, round(self.F_STATUS * s)))
        self.fonts["grip"].configure(size=max(7, round(self.F_GRIP * s)))
        self.fonts["title"].configure(size=max(7, round(self.F_LABEL * s)))
        pad = round(10 * s)
        self.frame.configure(padx=pad, pady=round(8 * s))
        self.status.grid_configure(pady=(round(6 * s), 0))
        if not init:
            self._fit_window(keep)
            self._save()

    def _set_scale(self, value: float):
        self.scale = min(MAX_SCALE, max(MIN_SCALE, value))
        self._apply_scale()
        # жёсткий потолок независимо от способа изменения:
        # если окно перестало влезать в экран — откатываем масштаб
        w, h = self._measure()
        sw = self.root.winfo_screenwidth()
        sh = self.root.winfo_screenheight()
        if w > sw or h > sh:
            self.scale = max(MIN_SCALE,
                             self.scale * min(sw / w, sh / h) * 0.97)
            self._apply_scale()

    def _on_wheel(self, e):
        self._set_scale(self.scale + (0.1 if e.delta > 0 else -0.1))

    def _make_btn(self, text, cmd, tip, fg=COL_LABEL):
        b = tk.Label(self.btnbar, text=text, font=self.fonts["grip"],
                     fg=fg, bg=COL_BG, padx=6, cursor="hand2")
        b.pack(side="left", expand=True)
        b.bind("<Button-1>", lambda e: cmd())
        b.bind("<Enter>", lambda e: b.configure(bg="#1c1c24"))
        b.bind("<Leave>", lambda e: b.configure(bg=COL_BG))
        Tooltip(b, tip)
        self._buttons.append(b)
        return b

    def _menu_from_button(self):
        # клик, закрывший меню, прилетает сюда уже после возврата из
        # tk_popup — глушим его защитным окном в треть секунды
        if time.monotonic() - self._menu_closed_at < 0.35:
            return
        b = self.btn_menu
        try:
            self.menu.tk_popup(b.winfo_rootx(),
                               b.winfo_rooty() + b.winfo_height())
        finally:
            self.menu.grab_release()
            self._menu_closed_at = time.monotonic()

    # ---- интерактив ----

    def _bind_all(self, w, skip=()):
        if w not in skip:
            w.bind("<Button-1>", self._move_press)
            w.bind("<B1-Motion>", self._move_drag)
            w.bind("<Button-3>", lambda e: self.menu.tk_popup(e.x_root, e.y_root))
        for c in w.winfo_children():
            self._bind_all(c, skip)

    def _move_press(self, e):
        self._drag = (e.x_root - self.root.winfo_x(),
                      e.y_root - self.root.winfo_y())

    def _move_drag(self, e):
        x = e.x_root - self._drag[0]
        y = e.y_root - self._drag[1]
        x, y = self._clamp_pos(x, y,
                               self.root.winfo_width(),
                               self.root.winfo_height())
        self.root.geometry(f"+{x}+{y}")
        self._save_pos_later()

    def _build_menu(self):
        self.menu = tk.Menu(self.root, tearoff=0)
        self.menu.add_command(label="Свернуть / развернуть",
                              command=self.toggle_collapse)
        self.menu.add_command(label="Сбросить пики", command=self.reset_peaks)

        size = tk.Menu(self.menu, tearoff=0)
        for pct in (75, 100, 125, 150, 200, 250):
            size.add_command(label=f"{pct}%",
                             command=lambda p=pct: self._set_scale(p / 100))
        self.menu.add_cascade(label="Размер", menu=size)

        opac = tk.Menu(self.menu, tearoff=0)
        for pct in (100, 85, 70, 50, 35):
            opac.add_command(label=f"{pct}%",
                             command=lambda p=pct: self._set_opacity(p / 100))
        self.menu.add_cascade(label="Прозрачность", menu=opac)

        self.menu.add_separator()
        self.menu.add_command(label="Выход", command=self.quit)

        # момент закрытия меню фиксируется после возврата из tk_popup
        # (нативное меню Windows не шлёт <Unmap>, но tk_popup блокирует)
        self._menu_closed_at = 0.0

    def _set_opacity(self, value: float):
        self.opacity = value
        self.root.attributes("-alpha", value)
        self._save()

    def toggle_collapse(self, _e=None):
        self.collapsed = not self.collapsed
        for key in ("mosfet", "mcu"):
            for w in self._rows_widgets[key]:
                w.grid_remove() if self.collapsed else w.grid()
        self.status.grid_remove() if self.collapsed else self.status.grid()
        self.title_lbl.grid_remove() if self.collapsed else self.title_lbl.grid()
        self.btn_collapse.configure(text="▾" if self.collapsed else "▴")
        self._fit_window()

    def reset_peaks(self):
        self.peaks = {k: 0.0 for k, _ in self.ROWS}

    # ---- сохранение настроек ----

    def _save(self):
        save_cfg({
            "scale": round(self.scale, 2),
            "opacity": self.opacity,
            "pos": [self.root.winfo_x(), self.root.winfo_y()],
        })

    _save_job = None

    def _save_pos_later(self):
        if self._save_job:
            self.root.after_cancel(self._save_job)
        self._save_job = self.root.after(800, self._save)

    def quit(self):
        self._save()
        if self.serial_src:
            self.serial_src.stop()
        self.root.destroy()

    # ---- данные ----

    def _render(self, data: dict):
        for key, _ in self.ROWS:
            if key not in data:
                continue
            val = data[key]
            self.peaks[key] = max(self.peaks[key], val)
            self.value_lbls[key].configure(text=f"{val:4.1f}", fg=colour_for(val))
            self.peak_lbls[key].configure(
                text=f"peak {self.peaks[key]:4.1f}", fg=COL_LABEL)

    def _update_status(self):
        if not self.serial_src:
            self.status.configure(text="нет pyserial", fg=COL_DIM)
            return
        st = self.serial_src.state
        if st == "ok":
            self.status.configure(text="● Подключено", fg=COL_OK)
        elif st == "busy":
            self.status.configure(text="⚠ Закройте Pit House", fg=COL_WARN)
        elif st == "nodev":
            self.status.configure(text="база не найдена (USB)", fg=COL_DIM)
        elif st == "dead":
            self.status.configure(text="переподключение...", fg=COL_WARN)
        else:
            self.status.configure(text="подключение...", fg=COL_DIM)

    def _update_title(self):
        model = self.serial_src.model if self.serial_src else None
        text = f"MOZA {model} · MozaHeat" if model \
            else "MozaHeat"
        if self.title_lbl.cget("text") != text:
            self.title_lbl.configure(text=text)
            self._fit_window()

    def tick(self):
        if self.serial_src and self.serial_src.ok and self.serial_src.data:
            self._render(self.serial_src.data)
        else:
            log = self.log_src.poll()
            if log:
                log.pop("ts", None)
                self._render(log)
        self._update_status()
        self._update_title()
        self.root.after(POLL_LOG_MS, self.tick)

    def place_initial(self):
        self.root.update_idletasks()
        if self._pos:
            self._fit_window(tuple(self._pos))
        else:
            w = self.frame.winfo_reqwidth()
            self._fit_window((self.root.winfo_screenwidth() - w - 40, 40))


def _icon_path():
    """Ищем MozaTemp.ico: в распакованном onefile-бандле или рядом с файлом."""
    base = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    p = base / "MozaHeat.ico"
    return p if p.exists() else None


def main():
    try:  # чёткие шрифты и честные размеры на дисплеях с масштабом 125/150%
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    root = tk.Tk()
    icon = _icon_path()
    if icon:
        try:
            root.iconbitmap(str(icon))
        except Exception:
            pass
    root.title("MozaHeat")
    app = Overlay(root)
    app.place_initial()
    root.mainloop()


if __name__ == "__main__":
    main()
