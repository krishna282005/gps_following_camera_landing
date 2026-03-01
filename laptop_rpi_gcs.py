import time
import math
import threading
import tkinter as tk
from tkinter import ttk
from pymavlink import mavutil

# =============================================================
# TUNABLE PARAMETERS
# =============================================================
DRONE_CONNECTION     = 'udp:10.0.0.100:14550'
PLATFORM_CONNECTION  = 'COM15'
PLATFORM_BAUD        = 57600

GUIDED_UPDATE_RATE   = 5      # Hz — how often to send follow/velocity commands
SPEED_FAST           = 2.0    # m/s when far from platform
SPEED_SLOW           = 2.0    # m/s when close to platform

ABOVE_PLATFORM_DIST  = 0.6    # meters horizontal — trigger descent phase
SCAN_ALT             = 5.0    # meters — altitude at which vision scan starts
DESCEND_RATE         = 0.8    # m/s — descent speed during GPS_DESCEND phase
FALLBACK_DIST        = 1.5    # meters — if drone drifts this far, back to GPS_FOLLOW
# =============================================================

# ---------------------------------------------------------
# GLOBAL STATE
# ---------------------------------------------------------
drone    = None
platform = None

drone_data = {
    'lat': None, 'lon': None, 'alt': None,
    'mode': 'UNKNOWN', 'hdg': 0,
    'groundspeed': 0, 'airspeed': 0, 'climb': 0,
    'voltage': 0, 'current': 0, 'battery_remaining': 0,
    'satellites': 0, 'gps_fix': 0, 'hdop': 0
}

plat_data = {
    'lat': None, 'lon': None, 'alt': None,
    'hdg': 0, 'groundspeed': 0,
    'vx': 0.0, 'vy': 0.0
}

# States: IDLE → GPS_FOLLOW → GPS_DESCEND → VISION_LAND → LANDED
mission_state      = 'IDLE'
current_target_alt = None
current_speed      = 0.0
last_cmd_time      = time.time()
last_plat_lat      = None
last_plat_lon      = None
last_plat_time     = None

connection_status  = {'drone': False, 'platform': False}

# ---------------------------------------------------------
# MAVLINK HELPERS
# ---------------------------------------------------------
def set_guided_speed(speed_ms):
    if drone:
        drone.mav.command_long_send(
            drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            0, 1, speed_ms, -1, 0, 0, 0, 0
        )

def send_follow_command(lat, lon, alt):
    if drone:
        drone.mav.set_position_target_global_int_send(
            0, drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000,
            int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0
        )

def send_statustext(text: str):
    if drone:
        encoded = text.encode().ljust(50, b'\x00')
        drone.mav.statustext_send(
            mavutil.mavlink.MAV_SEVERITY_INFO, encoded)

def send_scan_start():
    send_statustext('CMD:SCAN_START')
    print(">>> Sent: SCAN_START <<<")

def send_scan_stop():
    send_statustext('CMD:SCAN_STOP')
    print(">>> Sent: SCAN_STOP <<<")

def send_platform_velocity():
    msg = f"VEL:{plat_data['vx']:.3f}:{plat_data['vy']:.3f}"
    send_statustext(msg)

def haversine(lat1, lon1, lat2, lon2):
    R  = 6371000
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a  = math.sin(dp/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1-a))

def estimate_platform_velocity():
    global last_plat_lat, last_plat_lon, last_plat_time
    now = time.time()
    if last_plat_lat and plat_data['lat'] and last_plat_time:
        dt = now - last_plat_time
        if dt > 0.1:
            dlat = (plat_data['lat'] - last_plat_lat) * 110540
            dlon = (plat_data['lon'] - last_plat_lon) * 111320 * math.cos(
                math.radians(plat_data['lat']))
            plat_data['vx'] = round(dlat / dt, 3)
            plat_data['vy'] = round(dlon / dt, 3)
    last_plat_lat  = plat_data['lat']
    last_plat_lon  = plat_data['lon']
    last_plat_time = now

# ---------------------------------------------------------
# CONNECTION THREAD
# ---------------------------------------------------------
def connect_vehicles():
    global drone, platform
    try:
        print("Connecting to Drone...")
        drone = mavutil.mavlink_connection(DRONE_CONNECTION)
        drone.wait_heartbeat()
        connection_status['drone'] = True
        print("Drone Connected!")
        drone.mav.request_data_stream_send(
            drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    except Exception as e:
        print(f"Drone connection failed: {e}")

    try:
        print("Connecting to Platform...")
        platform = mavutil.mavlink_connection(PLATFORM_CONNECTION, baud=PLATFORM_BAUD)
        platform.wait_heartbeat()
        connection_status['platform'] = True
        print("Platform Connected!")
        platform.mav.request_data_stream_send(
            platform.target_system, platform.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_POSITION, 4, 1)
    except Exception as e:
        print(f"Platform connection failed: {e}")

# ---------------------------------------------------------
# LOGIC THREAD — STATE MACHINE
# ---------------------------------------------------------
def logic_thread():
    global mission_state, current_target_alt, current_speed, last_cmd_time

    while mission_state != 'LANDED':

        # Read drone telemetry
        if drone:
            try:
                msg = drone.recv_match(blocking=False)
            except TypeError:
                msg = None
            if msg:
                mt = msg.get_type()
                if mt == 'GLOBAL_POSITION_INT':
                    drone_data['lat'] = msg.lat / 1e7
                    drone_data['lon'] = msg.lon / 1e7
                    drone_data['alt'] = msg.relative_alt / 1000.0
                    drone_data['hdg'] = msg.hdg / 100.0
                elif mt == 'HEARTBEAT':
                    drone_data['mode'] = mavutil.mode_string_v10(msg)
                elif mt == 'VFR_HUD':
                    drone_data['groundspeed'] = msg.groundspeed
                    drone_data['airspeed']    = msg.airspeed
                    drone_data['climb']       = msg.climb
                elif mt == 'SYS_STATUS':
                    drone_data['voltage']           = msg.voltage_battery / 1000.0
                    drone_data['current']           = msg.current_battery / 100.0
                    drone_data['battery_remaining'] = msg.battery_remaining
                elif mt == 'GPS_RAW_INT':
                    drone_data['satellites'] = msg.satellites_visible
                    drone_data['gps_fix']    = msg.fix_type
                    drone_data['hdop']       = msg.eph / 100.0

        # Read platform telemetry
        if platform:
            try:
                msg = platform.recv_match(
                    type=['GLOBAL_POSITION_INT', 'VFR_HUD'], blocking=False)
            except TypeError:
                msg = None
            if msg:
                mt = msg.get_type()
                if mt == 'GLOBAL_POSITION_INT':
                    plat_data['lat'] = msg.lat / 1e7
                    plat_data['lon'] = msg.lon / 1e7
                    plat_data['alt'] = msg.relative_alt / 1000.0
                    plat_data['hdg'] = msg.hdg / 100.0
                    estimate_platform_velocity()
                elif mt == 'VFR_HUD':
                    plat_data['groundspeed'] = msg.groundspeed

        if not (drone_data['lat'] and plat_data['lat']):
            time.sleep(0.01)
            continue

        dist = haversine(drone_data['lat'], drone_data['lon'],
                         plat_data['lat'],  plat_data['lon'])
        now  = time.time()
        dt   = now - last_cmd_time

        # =====================================================
        # STATE MACHINE
        # =====================================================

        # IDLE: wait for GUIDED mode from pilot
        if mission_state == 'IDLE':
            if drone_data['mode'] == 'GUIDED':
                mission_state      = 'GPS_FOLLOW'
                current_target_alt = drone_data['alt']
                print(f">>> STATE: GPS_FOLLOW | cruise alt: {current_target_alt:.1f}m <<<")

        # GPS_FOLLOW: follow platform at cruise altitude
        elif mission_state == 'GPS_FOLLOW':
            if drone_data['mode'] != 'GUIDED':
                mission_state = 'IDLE'
                send_scan_stop()

            elif dt >= (1.0 / GUIDED_UPDATE_RATE):
                # Speed: slow down when getting close
                desired_speed = SPEED_FAST if dist > ABOVE_PLATFORM_DIST * 3 else SPEED_SLOW
                if desired_speed != current_speed:
                    set_guided_speed(desired_speed)
                    current_speed = desired_speed

                # Follow platform at current cruise altitude
                send_follow_command(plat_data['lat'], plat_data['lon'], current_target_alt)
                last_cmd_time = now

                # When directly above (within 2m) → start descending
                if dist <= ABOVE_PLATFORM_DIST:
                    print(f">>> Within {ABOVE_PLATFORM_DIST}m horizontally → GPS_DESCEND <<<")
                    current_target_alt = drone_data['alt']   # start descent from current alt
                    mission_state      = 'GPS_DESCEND'

        # GPS_DESCEND: above platform, descend to SCAN_ALT while still following
        elif mission_state == 'GPS_DESCEND':
            if drone_data['mode'] != 'GUIDED':
                mission_state = 'IDLE'
                send_scan_stop()

            elif dt >= (1.0 / GUIDED_UPDATE_RATE):
                # Reduce target altitude each cycle
                current_target_alt -= DESCEND_RATE * dt
                current_target_alt  = max(current_target_alt, SCAN_ALT)

                # Still follow platform GPS horizontally while descending
                send_follow_command(plat_data['lat'], plat_data['lon'], current_target_alt)
                last_cmd_time = now

                print(f"  Descending: target={current_target_alt:.1f}m  actual={drone_data['alt']:.1f}m  dist={dist:.1f}m")

            # If drone drifted out during descent → back to GPS_FOLLOW
            if dist > FALLBACK_DIST:
                print(f">>> Drifted {dist:.1f}m during descent → GPS_FOLLOW <<<")
                current_target_alt = drone_data['alt']
                mission_state      = 'GPS_FOLLOW'

            # Pilot override
            if drone_data['mode'] != 'GUIDED':
                print(">>> Pilot override during descent → IDLE <<<")
                send_scan_stop()
                mission_state = 'IDLE'

            # Reached scan altitude → hand over to RPi
            if drone_data['alt'] is not None and drone_data['alt'] <= SCAN_ALT + 0.5:
                print(f">>> At scan altitude {drone_data['alt']:.1f}m → VISION_LAND <<<")
                send_scan_start()
                mission_state = 'VISION_LAND'

        # VISION_LAND: RPi drives drone, laptop just sends platform velocity
        elif mission_state == 'VISION_LAND':
            if dt >= (1.0 / GUIDED_UPDATE_RATE):
                send_platform_velocity()
                last_cmd_time = now

            # Drone drifted too far → GPS recovery
            if dist > FALLBACK_DIST:
                print(f">>> Drifted {dist:.1f}m → GPS_FOLLOW recovery <<<")
                send_scan_stop()
                current_target_alt = drone_data['alt']
                mission_state      = 'GPS_FOLLOW'

            # Pilot override
            if drone_data['mode'] not in ['GUIDED', 'LAND']:
                print(">>> Pilot override → IDLE <<<")
                send_scan_stop()
                mission_state = 'IDLE'

            # RPi triggered LAND mode — mission done, let ArduPilot handle it
            if drone_data['mode'] == 'LAND':
                print(">>> LAND mode detected — RPi triggered landing <<<")
                mission_state = 'LANDED'

        time.sleep(0.01)

    print("Mission complete.")

# ---------------------------------------------------------
# GUI
# ---------------------------------------------------------
class DroneGCS:
    def __init__(self, root):
        self.root = root
        self.root.title("Precision Landing GCS")
        self.root.geometry("1300x820")
        self.root.configure(bg='#0d1117')
        self.root.minsize(900, 600)

        self._log_lines  = []
        self._last_state = ''
        self._build_ui()
        self.update_ui()

    # ---------- UI BUILDERS ----------

    def _build_ui(self):
        # Top state bar
        bar = tk.Frame(self.root, bg='#161b22', height=38)
        bar.pack(fill=tk.X)
        bar.pack_propagate(False)

        self.lbl_state = tk.Label(bar, text='STATE: IDLE',
                                   fg='#8b949e', bg='#161b22',
                                   font=('Courier New', 14, 'bold'))
        self.lbl_state.pack(side=tk.LEFT, padx=16, pady=6)

        self.lbl_dist = tk.Label(bar, text='DIST: --  |  ALT: --',
                                  fg='#e3b341', bg='#161b22',
                                  font=('Courier New', 12, 'bold'))
        self.lbl_dist.pack(side=tk.RIGHT, padx=16, pady=6)

        # Body
        body = tk.Frame(self.root, bg='#0d1117')
        body.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        # LEFT — scrollable telemetry panel
        left_outer = tk.Frame(body, bg='#0d1117', width=310)
        left_outer.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 5))
        left_outer.pack_propagate(False)

        self.telem_canvas = tk.Canvas(left_outer, bg='#0d1117',
                                       highlightthickness=0)
        scrollbar = ttk.Scrollbar(left_outer, orient=tk.VERTICAL,
                                   command=self.telem_canvas.yview)
        self.telem_canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self.telem_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.telem_frame = tk.Frame(self.telem_canvas, bg='#0d1117')
        self.telem_window = self.telem_canvas.create_window(
            (0, 0), window=self.telem_frame, anchor='nw')

        self.telem_frame.bind('<Configure>', self._on_telem_configure)
        self.telem_canvas.bind('<Configure>', self._on_canvas_configure)
        self.telem_canvas.bind_all(
            '<MouseWheel>',
            lambda e: self.telem_canvas.yview_scroll(
                int(-1*(e.delta/120)), "units"))

        self._build_telem_content(self.telem_frame)

        # RIGHT — map + log
        right = tk.Frame(body, bg='#0d1117')
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        map_frame = tk.Frame(right, bg='#161b22')
        map_frame.pack(fill=tk.BOTH, expand=True, pady=(0, 5))

        tk.Label(map_frame, text='LIVE MAP', fg='#8b949e', bg='#161b22',
                 font=('Courier New', 9, 'bold')).pack(pady=(4, 0))

        self.canvas = tk.Canvas(map_frame, bg='#0d1117', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=6, pady=4)

        # Mission log
        log_frame = tk.Frame(right, bg='#161b22', height=160)
        log_frame.pack(fill=tk.X)
        log_frame.pack_propagate(False)

        tk.Label(log_frame, text='MISSION LOG', fg='#8b949e', bg='#161b22',
                 font=('Courier New', 9, 'bold')).pack(pady=(4, 0))

        log_inner = tk.Frame(log_frame, bg='#161b22')
        log_inner.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        log_scroll = ttk.Scrollbar(log_inner)
        log_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.log_box = tk.Text(log_inner, bg='#0d1117', fg='#c9d1d9',
                                font=('Courier New', 8), state=tk.DISABLED,
                                wrap=tk.WORD, relief=tk.FLAT, bd=0,
                                yscrollcommand=log_scroll.set)
        self.log_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        log_scroll.config(command=self.log_box.yview)

    def _on_telem_configure(self, event):
        self.telem_canvas.configure(
            scrollregion=self.telem_canvas.bbox("all"))

    def _on_canvas_configure(self, event):
        self.telem_canvas.itemconfig(self.telem_window, width=event.width)

    def _section(self, parent, title, color='#58a6ff'):
        tk.Label(parent, text=f'  {title}  ',
                 fg='#0d1117', bg=color,
                 font=('Courier New', 9, 'bold')).pack(fill=tk.X, pady=(10, 2))

    def _row(self, parent, key, val_color='#58a6ff'):
        f = tk.Frame(parent, bg='#161b22')
        f.pack(fill=tk.X, padx=4, pady=1)
        tk.Label(f, text=key, fg='#8b949e', bg='#161b22',
                 font=('Courier New', 9), width=18, anchor='w').pack(
                     side=tk.LEFT, padx=4)
        lbl = tk.Label(f, text='--', fg=val_color, bg='#161b22',
                       font=('Courier New', 9, 'bold'), width=16, anchor='e')
        lbl.pack(side=tk.RIGHT, padx=4)
        return lbl

    def _build_telem_content(self, parent):
        # Connection
        self._section(parent, 'CONNECTIONS', '#238636')
        self.lbl_drone_conn = tk.Label(parent, text='Drone: --',
                                        fg='#f85149', bg='#0d1117',
                                        font=('Courier New', 9))
        self.lbl_drone_conn.pack(pady=1)
        self.lbl_plat_conn = tk.Label(parent, text='Platform: --',
                                       fg='#f85149', bg='#0d1117',
                                       font=('Courier New', 9))
        self.lbl_plat_conn.pack(pady=1)

        # Trigger zones
        self._section(parent, 'TRIGGER ZONES', '#e3b341')
        for txt in [
            f'Horiz trigger : {ABOVE_PLATFORM_DIST} m',
            f'Scan altitude : {SCAN_ALT} m',
            f'Descend rate  : {DESCEND_RATE} m/s',
            f'Fallback dist : {FALLBACK_DIST} m',
        ]:
            tk.Label(parent, text=txt, fg='#e3b341', bg='#0d1117',
                     font=('Courier New', 8)).pack(anchor='w', padx=10, pady=1)

        # Descent progress (live)
        self._section(parent, 'DESCENT STATUS', '#8957e5')
        self.lbl_target_alt = tk.Label(parent, text='Target Alt : --',
                                        fg='#d2a8ff', bg='#0d1117',
                                        font=('Courier New', 9))
        self.lbl_target_alt.pack(anchor='w', padx=10, pady=1)
        self.lbl_actual_alt = tk.Label(parent, text='Actual Alt : --',
                                        fg='#d2a8ff', bg='#0d1117',
                                        font=('Courier New', 9))
        self.lbl_actual_alt.pack(anchor='w', padx=10, pady=1)
        self.lbl_dist_live = tk.Label(parent, text='Horiz Dist : --',
                                       fg='#d2a8ff', bg='#0d1117',
                                       font=('Courier New', 9))
        self.lbl_dist_live.pack(anchor='w', padx=10, pady=1)

        # Drone telemetry
        self._section(parent, 'DRONE TELEMETRY', '#58a6ff')
        self.d = {}
        for k in ['Mode', 'Latitude', 'Longitude', 'Altitude',
                  'Heading', 'Gnd Speed', 'Air Speed', 'Climb Rate',
                  'Voltage', 'Current', 'Battery %',
                  'Satellites', 'GPS Fix', 'HDOP']:
            self.d[k] = self._row(parent, k, '#58a6ff')

        # Platform telemetry
        self._section(parent, 'PLATFORM TELEMETRY', '#3fb950')
        self.p = {}
        for k in ['Latitude', 'Longitude', 'Altitude',
                  'Heading', 'Gnd Speed', 'Est Vx', 'Est Vy']:
            self.p[k] = self._row(parent, k, '#3fb950')

        # Sent to RPi
        self._section(parent, 'SENT TO Drone', '#8957e5')
        self.c = {}
        for k in ['Last CMD', 'Platform Vx', 'Platform Vy']:
            self.c[k] = self._row(parent, k, '#d2a8ff')

    # ---------- LOGGING ----------

    def log(self, msg):
        self.log_box.config(state=tk.NORMAL)
        self.log_box.insert(tk.END, f'[{time.strftime("%H:%M:%S")}] {msg}\n')
        self.log_box.see(tk.END)
        self.log_box.config(state=tk.DISABLED)

    # ---------- UI UPDATE ----------

    def update_ui(self):
        state_colors = {
            'IDLE':        '#8b949e',
            'GPS_FOLLOW':  '#e3b341',
            'GPS_DESCEND': '#ff9500',
            'VISION_LAND': '#3fb950',
            'LANDED':      '#58a6ff'
        }
        col = state_colors.get(mission_state, '#c9d1d9')
        self.lbl_state.config(text=f'STATE: {mission_state}', fg=col)

        # Log state changes
        if mission_state != self._last_state:
            self.log(f'→ {mission_state}')
            self._last_state = mission_state

        # Distance + altitude bar
        if drone_data['lat'] and plat_data['lat']:
            dist = haversine(drone_data['lat'], drone_data['lon'],
                             plat_data['lat'],  plat_data['lon'])
            alt  = drone_data['alt'] or 0
            self.lbl_dist.config(
                text=f'DIST: {dist:.2f}m  |  ALT: {alt:.2f}m  |  '
                     f'TARGET ALT: {current_target_alt:.1f}m'
                     if current_target_alt else
                     f'DIST: {dist:.2f}m  |  ALT: {alt:.2f}m')

        # Connections
        def conn(lbl, ok, name):
            lbl.config(
                text=f'{name}: {"Connected ✓" if ok else "Disconnected ✗"}',
                fg='#3fb950' if ok else '#f85149')
        conn(self.lbl_drone_conn, connection_status['drone'],    'Drone')
        conn(self.lbl_plat_conn,  connection_status['platform'], 'Platform')

        # Descent status
        tgt = f'{current_target_alt:.1f} m' if current_target_alt else '--'
        act = f'{drone_data["alt"]:.1f} m'  if drone_data['alt']   else '--'
        self.lbl_target_alt.config(text=f'Target Alt : {tgt}')
        self.lbl_actual_alt.config(text=f'Actual Alt : {act}')

        if drone_data['lat'] and plat_data['lat']:
            dist = haversine(drone_data['lat'], drone_data['lon'],
                             plat_data['lat'],  plat_data['lon'])
            self.lbl_dist_live.config(text=f'Horiz Dist : {dist:.2f} m')

        # Drone fields
        fix_types = {0:'No Fix', 1:'No Fix', 2:'2D', 3:'3D',
                     4:'DGPS', 5:'RTK Float', 6:'RTK Fixed'}
        self.d['Mode'].config(      text=drone_data['mode'])
        self.d['Latitude'].config(  text=f"{drone_data['lat']:.7f}°"  if drone_data['lat'] else '--')
        self.d['Longitude'].config( text=f"{drone_data['lon']:.7f}°"  if drone_data['lon'] else '--')
        self.d['Altitude'].config(  text=f"{drone_data['alt']:.2f} m" if drone_data['alt'] else '--')
        self.d['Heading'].config(   text=f"{drone_data['hdg']:.1f}°")
        self.d['Gnd Speed'].config( text=f"{drone_data['groundspeed']:.2f} m/s")
        self.d['Air Speed'].config( text=f"{drone_data['airspeed']:.2f} m/s")
        self.d['Climb Rate'].config(text=f"{drone_data['climb']:.2f} m/s")
        self.d['Voltage'].config(   text=f"{drone_data['voltage']:.2f} V")
        self.d['Current'].config(   text=f"{drone_data['current']:.2f} A")
        self.d['Battery %'].config( text=f"{drone_data['battery_remaining']} %")
        self.d['Satellites'].config(text=str(drone_data['satellites']))
        self.d['GPS Fix'].config(   text=fix_types.get(drone_data['gps_fix'], '?'))
        self.d['HDOP'].config(      text=f"{drone_data['hdop']:.2f}")

        # Platform fields
        self.p['Latitude'].config( text=f"{plat_data['lat']:.7f}°"  if plat_data['lat'] else '--')
        self.p['Longitude'].config(text=f"{plat_data['lon']:.7f}°"  if plat_data['lon'] else '--')
        self.p['Altitude'].config( text=f"{plat_data['alt']:.2f} m" if plat_data['alt'] else '--')
        self.p['Heading'].config(  text=f"{plat_data['hdg']:.1f}°")
        self.p['Gnd Speed'].config(text=f"{plat_data['groundspeed']:.2f} m/s")
        self.p['Est Vx'].config(   text=f"{plat_data['vx']:+.3f} m/s")
        self.p['Est Vy'].config(   text=f"{plat_data['vy']:+.3f} m/s")

        # Sent to RPi
        self.c['Last CMD'].config(   text='VEL' if mission_state == 'VISION_LAND' else
                                         'SCAN_START' if mission_state == 'VISION_LAND' else '--')
        self.c['Platform Vx'].config(text=f"{plat_data['vx']:+.3f} m/s")
        self.c['Platform Vy'].config(text=f"{plat_data['vy']:+.3f} m/s")

        self._draw_map()
        self.root.after(150, self.update_ui)

    # ---------- MAP ----------

    def _draw_map(self):
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 2 or h < 2:
            return

        if not (drone_data['lat'] and plat_data['lat']):
            c.create_text(w//2, h//2, text="Waiting for GPS...",
                          fill='#8b949e', font=('Courier New', 13))
            return

        clat = (drone_data['lat'] + plat_data['lat']) / 2
        clon = (drone_data['lon'] + plat_data['lon']) / 2
        dist = haversine(drone_data['lat'], drone_data['lon'],
                         plat_data['lat'],  plat_data['lon'])

        scale = min(w, h) / max(dist * 2.8, 10)
        cx, cy = w // 2, h // 2

        def to_xy(lat, lon):
            x = (lon - clon) * 111320 * math.cos(math.radians(clat)) * scale
            y = -(lat - clat) * 110540 * scale
            return cx + x, cy + y

        dx, dy = to_xy(drone_data['lat'], drone_data['lon'])
        px, py = to_xy(plat_data['lat'],  plat_data['lon'])

        # Grid
        for i in range(0, w, 40):
            c.create_line(i, 0, i, h, fill='#1c2128', width=1)
        for i in range(0, h, 40):
            c.create_line(0, i, w, i, fill='#1c2128', width=1)

        # Fallback zone
        fb_r = FALLBACK_DIST * scale
        c.create_oval(px-fb_r, py-fb_r, px+fb_r, py+fb_r,
                      outline='#f85149', dash=(2, 6), width=1)
        c.create_text(px, py - fb_r - 10,
                      text=f'fallback {FALLBACK_DIST}m',
                      fill='#f85149', font=('Courier New', 7))

        # Descent trigger zone
        sc_r = ABOVE_PLATFORM_DIST * scale
        c.create_oval(px-sc_r, py-sc_r, px+sc_r, py+sc_r,
                      outline='#ff9500', dash=(4, 4), width=1)
        c.create_text(px, py - sc_r - 10,
                      text=f'descend {ABOVE_PLATFORM_DIST}m',
                      fill='#ff9500', font=('Courier New', 7))

        # Line drone → platform
        c.create_line(dx, dy, px, py, fill='#30363d', width=2, dash=(5, 4))

        # Platform velocity arrow
        pvx = plat_data['vx'] * scale * 4
        pvy = plat_data['vy'] * scale * 4
        if abs(pvx) + abs(pvy) > 2:
            c.create_line(px, py, px + pvy, py - pvx,
                          fill='#3fb950', width=2, arrow=tk.LAST)

        # Platform marker
        r = 14
        c.create_oval(px-r, py-r, px+r, py+r,
                      fill='#1f6feb', outline='#58a6ff', width=2)
        c.create_text(px, py, text='P', fill='white',
                      font=('Courier New', 10, 'bold'))
        c.create_text(px, py + r + 12, text='PLATFORM',
                      fill='#58a6ff', font=('Courier New', 8, 'bold'))

        # Drone marker — color changes per state
        r = 18
        drone_col = {
            'GPS_FOLLOW':  '#da3633',
            'GPS_DESCEND': '#ff9500',
            'VISION_LAND': '#3fb950',
            'LANDED':      '#58a6ff',
        }.get(mission_state, '#da3633')

        c.create_oval(dx-r, dy-r, dx+r, dy+r,
                      fill=drone_col, outline='#ffffff', width=2)
        c.create_text(dx, dy, text='D', fill='white',
                      font=('Courier New', 10, 'bold'))

        # Heading arrow
        hdg_rad = math.radians(drone_data['hdg'])
        c.create_line(dx, dy,
                      dx + r*2.5*math.sin(hdg_rad),
                      dy - r*2.5*math.cos(hdg_rad),
                      fill='white', width=2, arrow=tk.LAST)

        c.create_text(dx, dy - r - 12, text='DRONE',
                      fill='#ff7b72', font=('Courier New', 8, 'bold'))

        # Altitude label next to drone
        if drone_data['alt']:
            tgt_str = f'→{current_target_alt:.1f}m' if current_target_alt else ''
            c.create_text(dx + r + 36, dy,
                          text=f"{drone_data['alt']:.1f}m {tgt_str}",
                          fill='#c9d1d9', font=('Courier New', 8))

        # Bottom status bar
        state_colors = {
            'IDLE': '#8b949e', 'GPS_FOLLOW': '#e3b341',
            'GPS_DESCEND': '#ff9500',
            'VISION_LAND': '#3fb950', 'LANDED': '#58a6ff'
        }
        col = state_colors.get(mission_state, '#c9d1d9')
        c.create_rectangle(0, h-26, w, h, fill='#161b22')
        status_txt = (
            f"STATE: {mission_state}  |  "
            f"dist: {dist:.1f}m  |  "
            f"alt: {drone_data['alt']:.1f}m" if drone_data['alt'] else
            f"STATE: {mission_state}  |  dist: {dist:.1f}m"
        )
        if mission_state == 'GPS_DESCEND' and current_target_alt:
            status_txt += f"  |  target: {current_target_alt:.1f}m"
        if mission_state == 'VISION_LAND':
            status_txt += f"  |  plat vx:{plat_data['vx']:+.2f} vy:{plat_data['vy']:+.2f}"

        c.create_text(w//2, h-13, text=status_txt,
                      fill=col, font=('Courier New', 9, 'bold'))

# ---------------------------------------------------------
# MAIN
# ---------------------------------------------------------
def main():
    conn_thread = threading.Thread(target=connect_vehicles, daemon=True)
    conn_thread.start()
    time.sleep(2)

    logic = threading.Thread(target=logic_thread, daemon=True)
    logic.start()

    root = tk.Tk()
    app  = DroneGCS(root)
    root.mainloop()

if __name__ == "__main__":
    main()