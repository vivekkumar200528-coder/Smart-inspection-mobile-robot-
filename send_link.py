#!/usr/bin/env python3
"""
ESP32 Smart Robot — Pygame Dashboard

New:
  - Auto-stop on ESP32 side via heartbeat (800ms)
  - Auto-reconnect every 3s if offline
  - Auto re-arm (start + MANUAL) after reconnect
  - Default speed 85 (range 50-200)
Install:  pip install pygame requests
"""

import time, json, socket, threading, queue, sys
import urllib.parse, urllib.request
import pygame

try:
    import requests
    from requests.adapters import HTTPAdapter
    _HAVE_REQUESTS = True
except ImportError:
    _HAVE_REQUESTS = False


# =============================================================
#  API
# =============================================================
class RobotAPI:
    def __init__(self, timeout=2.0):
        self.base = ""
        self.timeout = timeout
        self._lock = threading.Lock()
        self.session = None
        self._new_session()

    def _new_session(self):
        if not _HAVE_REQUESTS: return
        try:
            if self.session: self.session.close()
        except Exception: pass
        self.session = requests.Session()
        self.session.trust_env = False
        self.session.proxies = {}
        self.session.headers.update({
            "Connection": "keep-alive",
            "User-Agent": "ESP32-Dashboard/3.0",
        })
        ad = HTTPAdapter(pool_connections=1, pool_maxsize=2, max_retries=0)
        self.session.mount("http://",  ad)
        self.session.mount("https://", ad)

    def set_base(self, url):
        with self._lock:
            self.base = url.rstrip("/")

    def _get(self, path, params=None):
        with self._lock:
            base = self.base
        if not base:
            return {"error": "not connected"}
        url = base + path
        if params:
            url += "?" + urllib.parse.urlencode(params)
        try:
            if self.session is not None:
                r = self.session.get(url, timeout=self.timeout)
                r.raise_for_status()
                return r.json()
            with urllib.request.urlopen(url, timeout=self.timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except Exception as e:
            msg = f"{type(e).__name__}: {e}"
            try: self._new_session()
            except Exception: pass
            return {"error": msg}

    def data(self):          return self._get("/data")
    def ip(self):            return self._get("/ip")
    def set_mode(self, m):   return self._get("/mode",  {"m": m.upper()})
    def command(self, d):    return self._get("/cmd",   {"d": d.upper()})
    def set_speed(self, v):  return self._get("/speed", {"v": int(v)})
    def start(self):         return self._get("/start")
    def stop(self):          return self._get("/stop")

    def raw_ping(self, timeout=1.0):
        with self._lock:
            base = self.base
        if not base: return "No URL"
        try:
            host = base.split("//")[1].split(":")[0]
            port = int(base.split(":")[-1]) if ":" in base.split("//")[1] else 80
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(timeout)
            s.connect((host, port)); s.close()
            return "OK"
        except Exception as e:
            return str(e)


# =============================================================
#  HTTP worker
# =============================================================
class HttpWorker(threading.Thread):
    def __init__(self, api):
        super().__init__(daemon=True)
        self.api = api
        self.q = queue.Queue(maxsize=200)

    def post(self, kind, payload):
        if kind == "cmd":
            items = []
            while not self.q.empty():
                try: items.append(self.q.get_nowait())
                except queue.Empty: break
            items = [i for i in items if i[0] != "cmd"]
            for i in items:
                try: self.q.put_nowait(i)
                except queue.Full: pass
        try: self.q.put_nowait((kind, payload))
        except queue.Full: pass

    def run(self):
        while True:
            kind, payload = self.q.get()
            try:
                if kind == "cmd":   self.api.command(payload)
                elif kind == "mode":self.api.set_mode(payload)
                elif kind == "speed":self.api.set_speed(payload)
                elif kind == "start":self.api.start()
                elif kind == "stop": self.api.stop()
            except Exception:
                pass


# =============================================================
#  Pygame Dashboard
# =============================================================
class Dashboard:
    POLL_MS       = 400     # faster poll = heartbeat stays fresh
    REPEAT_MS     = 100     # held-key keep-alive
    RECONNECT_MS  = 3000    # try reconnect every 3s
    OFFLINE_AFTER = 2       # consecutive failures before offline

    WIDTH, HEIGHT = 980, 780
    FPS = 60

    BG     = (15, 23, 36)
    FG     = (230, 237, 247)
    CARD   = (27, 38, 56)
    MUTED  = (142, 160, 184)
    ACCENT = (105, 227, 176)
    WARN   = (245, 166, 35)
    DANGER = (255, 93, 93)
    INPUT  = (10, 16, 24)

    def __init__(self):
        pygame.init()
        pygame.display.set_caption("ESP32 Smart Robot — Pygame Dashboard")
        self.screen = pygame.display.set_mode((self.WIDTH, self.HEIGHT))
        self.clock  = pygame.time.Clock()

        self.font_s  = pygame.font.SysFont("consolas", 13)
        self.font_m  = pygame.font.SysFont("consolas", 15)
        self.font_l  = pygame.font.SysFont("consolas", 18, bold=True)
        self.font_xl = pygame.font.SysFont("consolas", 26, bold=True)

        self.api    = RobotAPI()
        self.worker = HttpWorker(self.api)
        self.worker.start()

        self.state = {
            "ip": "—", "ssid": "—", "mode": "MANUAL",
            "temperature": None, "humidity": None,
            "ax": 0.0, "ay": 0.0, "az": 0.0, "magnitude": 0.0,
            "distance": None, "started": False, "speed": 85,
            "speed_min": 50, "speed_max": 200,
            "rssi": 0, "reconnects": 0,
        }
        self.connected    = False
        self.started      = False
        self.held         = set()
        self.fail_streak  = 0

        self.target_base  = ""          # remembered for reconnect
        self.ip_text      = "auto"
        self.port_text    = "80"
        self.input_focus  = None
        self.log_lines    = []

        self.speed        = 85
        self.slider_drag  = False

        self.last_poll      = 0
        self.last_repeat    = 0
        self.last_reconnect = 0
        self.reconnecting   = False

        self.btn_connect_rect  = pygame.Rect(0,0,0,0)
        self._disconnect_rect  = pygame.Rect(0,0,0,0)
        self.btn_start_rect    = pygame.Rect(0,0,0,0)
        self.btn_stop_rect     = pygame.Rect(0,0,0,0)
        self._auto_rect        = pygame.Rect(0,0,0,0)
        self._manual_rect      = pygame.Rect(0,0,0,0)
        self.ip_rect           = pygame.Rect(0,0,0,0)
        self.port_rect         = pygame.Rect(0,0,0,0)
        self.slider_rect       = pygame.Rect(0,0,0,0)
        self.arrow_rects       = {}

        self._log("started — press Connect (leave IP='auto' to scan)")

    def _log(self, msg):
        ts = time.strftime("%H:%M:%S")
        self.log_lines.append(f"[{ts}] {msg}")
        if len(self.log_lines) > 60:
            self.log_lines.pop(0)

    # ---------------------------------------------------------
    #  Network
    # ---------------------------------------------------------
    def _connect(self, auto_reconnect=False):
        ip   = self.ip_text.strip().lower() or "auto"
        port = self.port_text.strip() or "80"
        if not auto_reconnect:
            self._log(f"connecting to {ip}:{port} ...")
        threading.Thread(
            target=self._connect_worker,
            args=(ip, port, auto_reconnect),
            daemon=True
        ).start()

    def _connect_worker(self, ip, port, auto_reconnect):
        candidates = ["192.168.4.1", "192.168.1.4", "10.0.0.4"] if ip == "auto" else [ip]
        for target in candidates:
            base = f"http://{target}:{port}"
            self.api.set_base(base)
            ping = self.api.raw_ping()
            if ping != "OK":
                if not auto_reconnect:
                    self._log(f"  {target} unreachable ({ping})")
                continue
            r = self.api.ip()
            if "error" not in r:
                self.connected   = True
                self.fail_streak = 0
                self.target_base = base
                self._log(f"{'reconnected' if auto_reconnect else 'connected'} → {base}")
                # Re-arm robot after reconnect
                self.worker.post("speed", self.speed)
                self.worker.post("mode",  "MANUAL")
                self.worker.post("start", None)
                self.started = True
                return
        if not auto_reconnect:
            self._log("failed to reach robot")

    def _disconnect(self, manual=True):
        if self.connected:
            self.worker.post("stop", None)
        self.connected = False
        self.started   = False
        self.held.clear()
        self.api.set_base("")
        self.reconnecting = False
        if manual:
            self.target_base = ""
            self._log("disconnected")

    def _start_robot(self):
        if not self.connected: self._log("connect first"); return
        self.worker.post("start", None)
        self.started = True
        self._log("robot ARMED")

    def _stop_robot(self):
        if not self.connected: return
        self.held.clear()
        self.worker.post("stop", None)
        self.started = False
        self._log("robot STOPPED")

    def _send(self, d):
        if not self.connected: return
        if not self.started and d != "S": return
        if self.state.get("mode") == "AUTO" and d != "S": return
        self.worker.post("cmd", d)

    # ---------------------------------------------------------
    #  Polling / reconnect
    # ---------------------------------------------------------
    def _poll(self):
        if not self.connected: return
        j = self.api.data()
        if "error" in j:
            self.fail_streak += 1
            if self.fail_streak >= self.OFFLINE_AFTER:
                self.connected = False
                self.started   = False
                self.held.clear()
                self._log(f"connection lost — will auto-reconnect")
            return
        self.fail_streak = 0
        self.state.update(j)

    def _repeat(self):
        if self.connected and self.started and self.held:
            self.worker.post("cmd", next(iter(self.held)))

    # ---------------------------------------------------------
    #  Drawing
    # ---------------------------------------------------------
    def _text(self, s, x, y, font, color):
        self.screen.blit(font.render(str(s), True, color), (x, y))

    def _card(self, x, y, w, h, title, value, unit, color=None):
        pygame.draw.rect(self.screen, self.CARD, (x, y, w, h), border_radius=6)
        self._text(title, x+12, y+8, self.font_s, self.MUTED)
        self._text(value, x+12, y+28, self.font_xl, color or self.FG)
        wv = self.font_xl.size(str(value))[0]
        if unit:
            self._text(unit, x+16+wv, y+40, self.font_s, self.MUTED)

    def _button(self, rect, label, base_color, text_color=(10,16,24), enabled=True):
        col = base_color if enabled else (60,70,85)
        pygame.draw.rect(self.screen, col, rect, border_radius=6)
        tw, th = self.font_l.size(label)
        self._text(label, rect.x+(rect.w-tw)//2, rect.y+(rect.h-th)//2,
                   self.font_l, text_color if enabled else self.MUTED)

    def _draw(self):
        self.screen.fill(self.BG)
        self._text("ESP32 Smart Robot", 20, 14, self.font_xl, self.FG)

        if self.connected:
            status, scol = "● online", self.ACCENT
        elif self.reconnecting:
            status, scol = "● reconnecting…", self.WARN
        else:
            status, scol = "● disconnected", self.DANGER
        stw = self.font_l.size(status)[0]
        self._text(status, self.WIDTH-stw-20, 18, self.font_l, scol)

        # Connection bar
        pygame.draw.rect(self.screen, self.CARD, (16, 56, self.WIDTH-32, 48),
                         border_radius=6)
        self._text("IP:", 30, 72, self.font_m, self.MUTED)
        self.ip_rect = pygame.Rect(60, 64, 180, 32)
        pygame.draw.rect(self.screen,
                         self.INPUT if self.input_focus != "ip" else (30,45,65),
                         self.ip_rect, border_radius=4)
        pygame.draw.rect(self.screen, self.MUTED, self.ip_rect, 1, border_radius=4)
        cursor = "|" if self.input_focus == "ip" and int(time.time()*2)%2 else ""
        self._text(self.ip_text + cursor, 68, 70, self.font_m, self.FG)

        self._text("Port:", 260, 72, self.font_m, self.MUTED)
        self.port_rect = pygame.Rect(305, 64, 60, 32)
        pygame.draw.rect(self.screen,
                         self.INPUT if self.input_focus != "port" else (30,45,65),
                         self.port_rect, border_radius=4)
        pygame.draw.rect(self.screen, self.MUTED, self.port_rect, 1, border_radius=4)
        self._text(self.port_text, 313, 70, self.font_m, self.FG)

        self.btn_connect_rect = pygame.Rect(385, 64, 120, 32)
        if self.connected:
            self._button(self.btn_connect_rect, "Disconnect", self.DANGER)
        else:
            self._button(self.btn_connect_rect, "Connect",
                         self.WARN if self.reconnecting else self.ACCENT)

        info = (f"IP: {self.state.get('ip','—')}    "
                f"SSID: {self.state.get('ssid','—')}    "
                f"RSSI: {self.state.get('rssi',0)} dBm    "
                f"reconnects: {self.state.get('reconnects',0)}")
        self._text(info, 20, 112, self.font_s, self.MUTED)

        # START / STOP
        self.btn_start_rect = pygame.Rect(16, 134, (self.WIDTH-32)//2 - 8, 48)
        self.btn_stop_rect  = pygame.Rect(self.WIDTH//2, 134,
                                          (self.WIDTH-32)//2 - 8, 48)
        self._button(self.btn_start_rect, "▶  START ROBOT", self.ACCENT,
                     enabled=self.connected)
        self._button(self.btn_stop_rect,  "■  STOP", self.DANGER,
                     enabled=self.connected)

        # Speed slider
        pygame.draw.rect(self.screen, self.CARD, (16, 196, self.WIDTH-32, 70),
                         border_radius=6)
        self._text(f"Motor speed  (range {self.state['speed_min']}–{self.state['speed_max']})",
                   30, 204, self.font_s, self.MUTED)
        self.slider_rect = pygame.Rect(30, 232, self.WIDTH-130, 16)
        pygame.draw.rect(self.screen, self.INPUT, self.slider_rect, border_radius=8)
        vmin, vmax = self.state["speed_min"], self.state["speed_max"]
        frac = max(0.0, min(1.0, (self.speed-vmin)/max(1,(vmax-vmin))))
        fill = pygame.Rect(self.slider_rect.x, self.slider_rect.y,
                           int(self.slider_rect.w*frac), self.slider_rect.h)
        pygame.draw.rect(self.screen, self.ACCENT, fill, border_radius=8)
        knob_x = self.slider_rect.x + int(self.slider_rect.w*frac)
        pygame.draw.circle(self.screen, self.FG,
                           (knob_x, self.slider_rect.y+8), 9)
        self._text(f"{self.speed}", self.WIDTH-90, 226, self.font_l, self.FG)

        # Cards
        cy = 280
        cw = (self.WIDTH-32-3*8)//4
        t = self.state.get("temperature"); h = self.state.get("humidity")
        d = self.state.get("distance")
        t_s = f"{t:.1f}" if isinstance(t,(int,float)) else "—"
        h_s = f"{h:.0f}" if isinstance(h,(int,float)) else "—"
        d_s = f"{d:.0f}" if isinstance(d,(int,float)) else "—"
        dcol = self.DANGER if isinstance(d,(int,float)) and 0 <= d < 20 else self.FG
        self._card(16,            cy, cw, 70, "Temperature", t_s, "°C")
        self._card(16+cw+8,       cy, cw, 70, "Humidity",    h_s, "%")
        self._card(16+2*(cw+8),   cy, cw, 70, "Distance",    d_s, "cm", dcol)
        self._card(16+3*(cw+8),   cy, cw, 70, "Accel |a|",
                   f"{self.state.get('magnitude',0):.2f}", "m/s²")

        # Axes
        pygame.draw.rect(self.screen, self.MUTED,
                         (16, 360, self.WIDTH-32, 40), 1, border_radius=6)
        axes = (f"X: {self.state.get('ax',0):6.2f}    "
                f"Y: {self.state.get('ay',0):6.2f}    "
                f"Z: {self.state.get('az',0):6.2f}")
        self._text("Accelerometer:", 24, 370, self.font_s, self.MUTED)
        self._text(axes, 200, 368, self.font_m, self.FG)

        # Mode
        mode = self.state.get("mode", "MANUAL")
        mcol = self.ACCENT if mode == "AUTO" else self.WARN
        self._text(f"MODE: {mode}", 20, 418, self.font_l, mcol)
        self._auto_rect   = pygame.Rect(self.WIDTH-250, 412, 110, 36)
        self._manual_rect = pygame.Rect(self.WIDTH-130, 412, 110, 36)
        self._button(self._auto_rect,   "AUTO",   self.ACCENT, enabled=self.connected)
        self._button(self._manual_rect, "MANUAL", self.WARN,   enabled=self.connected)

        # Arrow pad
        base_x = self.WIDTH//2 - 100
        base_y = 470
        btn = 60; gap = 8
        self.arrow_rects = {
            "F": pygame.Rect(base_x+btn+gap,        base_y,               btn, btn),
            "L": pygame.Rect(base_x,                base_y+btn+gap,       btn, btn),
            "S": pygame.Rect(base_x+btn+gap,        base_y+btn+gap,       btn, btn),
            "R": pygame.Rect(base_x+2*(btn+gap),    base_y+btn+gap,       btn, btn),
            "B": pygame.Rect(base_x+btn+gap,        base_y+2*(btn+gap),   btn, btn),
        }
        labels = {"F":"▲","B":"▼","L":"◀","R":"▶","S":"■"}
        for k, rect in self.arrow_rects.items():
            pressed = k in self.held
            col = self.ACCENT if pressed else self.CARD
            pygame.draw.rect(self.screen, col, rect, border_radius=8)
            lw, lh = self.font_xl.size(labels[k])
            self._text(labels[k], rect.x+(rect.w-lw)//2, rect.y+(rect.h-lh)//2,
                       self.font_xl, (10,16,24) if pressed else self.FG)

        # Log
        log_top = 640
        pygame.draw.rect(self.screen, self.INPUT,
                         (16, log_top, self.WIDTH-32, self.HEIGHT-log_top-16),
                         border_radius=6)
        self._text("Log", 24, log_top+6, self.font_s, self.MUTED)
        for i, line in enumerate(self.log_lines[-9:]):
            self._text(line, 24, log_top+24+i*15, self.font_s, (159,178,201))

        pygame.display.flip()

    # ---------------------------------------------------------
    #  Events
    # ---------------------------------------------------------
    def _handle_event(self, e):
        if e.type == pygame.QUIT:
            self._disconnect(); pygame.quit(); sys.exit(0)

        if e.type == pygame.MOUSEBUTTONDOWN and e.button == 1:
            mx, my = e.pos
            if self.ip_rect.collidepoint(mx, my):
                self.input_focus = "ip"; return
            if self.port_rect.collidepoint(mx, my):
                self.input_focus = "port"; return
            if self.btn_connect_rect.collidepoint(mx, my):
                self.input_focus = None
                if self.connected:
                    self._disconnect()
                else:
                    self.reconnecting = False
                    self._connect()
                return
            if self.btn_start_rect.collidepoint(mx, my):
                self._start_robot(); return
            if self.btn_stop_rect.collidepoint(mx, my):
                self._stop_robot(); return
            if self._auto_rect.collidepoint(mx, my) and self.connected:
                self.worker.post("mode", "AUTO"); return
            if self._manual_rect.collidepoint(mx, my) and self.connected:
                self.worker.post("mode", "MANUAL"); return
            if self.slider_rect.inflate(0, 30).collidepoint(mx, my):
                self.slider_drag = True; self._set_slider(mx); return
            for k, rect in self.arrow_rects.items():
                if rect.collidepoint(mx, my):
                    if k == "S": self._send("S")
                    else: self.held.add(k); self._send(k)
                    return
            self.input_focus = None

        if e.type == pygame.MOUSEBUTTONUP and e.button == 1:
            self.slider_drag = False
            if self.held:
                self.held.clear(); self._send("S")

        if e.type == pygame.MOUSEMOTION and self.slider_drag:
            self._set_slider(e.pos[0])

        if e.type == pygame.KEYDOWN:
            if self.input_focus:
                if e.key == pygame.K_RETURN:
                    if self.input_focus == "ip":
                        self._connect()
                    self.input_focus = None
                elif e.key == pygame.K_ESCAPE:
                    self.input_focus = None
                elif e.key == pygame.K_BACKSPACE:
                    if self.input_focus == "ip":
                        self.ip_text = self.ip_text[:-1]
                    else:
                        self.port_text = self.port_text[:-1]
                else:
                    ch = e.unicode
                    if ch and (ch.isdigit() or ch == "." or ch.isalpha()):
                        if self.input_focus == "ip" and len(self.ip_text) < 20:
                            self.ip_text += ch
                        elif (self.input_focus == "port"
                              and len(self.port_text) < 5 and ch.isdigit()):
                            self.port_text += ch
                return

            k = e.key
            if k == pygame.K_ESCAPE:
                self._disconnect(); pygame.quit(); sys.exit(0)
            if k == pygame.K_SPACE:
                if self.held: self.held.clear(); self._send("S")
                return
            if k == pygame.K_m:
                cur = self.state.get("mode", "MANUAL")
                self.worker.post("mode", "MANUAL" if cur == "AUTO" else "AUTO")
                return
            d = self._key_to_dir(k)
            if d and d not in self.held:
                self.held.add(d); self._send(d)

        if e.type == pygame.KEYUP:
            if self.input_focus: return
            d = self._key_to_dir(e.key)
            if d:
                self.held.discard(d)
                if not self.held: self._send("S")

    def _key_to_dir(self, key):
        if key in (pygame.K_UP,    pygame.K_w): return "F"
        if key in (pygame.K_DOWN,  pygame.K_s): return "B"
        if key in (pygame.K_LEFT,  pygame.K_a): return "L"
        if key in (pygame.K_RIGHT, pygame.K_d): return "R"
        return None

    def _set_slider(self, mx):
        rel = (mx - self.slider_rect.x) / self.slider_rect.w
        rel = max(0.0, min(1.0, rel))
        vmin, vmax = self.state["speed_min"], self.state["speed_max"]
        self.speed = int(vmin + rel*(vmax-vmin))
        if self.connected:
            self.worker.post("speed", self.speed)

    # ---------------------------------------------------------
    #  Main loop
    # ---------------------------------------------------------
    def run(self):
        while True:
            for e in pygame.event.get():
                self._handle_event(e)

            now = pygame.time.get_ticks()

            if now - self.last_poll >= self.POLL_MS:
                self.last_poll = now
                if self.connected:
                    threading.Thread(target=self._poll, daemon=True).start()

            if now - self.last_repeat >= self.REPEAT_MS:
                self.last_repeat = now
                self._repeat()

            # -------- AUTO-RECONNECT --------
            if (not self.connected and self.target_base
                    and now - self.last_reconnect >= self.RECONNECT_MS):
                self.last_reconnect = now
                self.reconnecting = True
                self._log("[auto-reconnect] attempt")
                self._connect(auto_reconnect=True)

            self._draw()
            self.clock.tick(self.FPS)


def main():
    Dashboard().run()


if __name__ == "__main__":
    main()