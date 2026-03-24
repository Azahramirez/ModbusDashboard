"""
Secure Modbus TCP Master with Petri Net Visualization and Interactive Coil Control.
Adds a real-time matplotlib Petri net diagram for S1/S2 sensors,
plus interactive buttons/sliders to toggle coils directly from the plot.
"""

import time
import logging
import threading
from logging.handlers import RotatingFileHandler

import matplotlib
matplotlib.use("TkAgg")          # works on most desktops; change to "Qt5Agg" if needed
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.widgets import Button, CheckButtons
from matplotlib.animation import FuncAnimation

from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException, ConnectionException
from pymodbus.pdu import ExceptionResponse

# ========== CONFIGURATION ==========
SLAVE_IP   = "172.31.1.101"
SLAVE_PORT = 502
TIMEOUT    = 10
CONN_RETRIES   = 3
OP_RETRIES     = 3
BACKOFF_FACTOR = 2

# Modbus addresses
ON_COIL    = 1
ROBOT_COIL = 2
S1 = 2          # Discrete input – Sensor 1
S2 = 1          # Discrete input – Sensor 2

COIL_TEST  = 4
COIL_MOTOR = 2
COIL_VALVE = 3

HOLDING_SPEED    = 1
HOLDING_POSITION = 2

POLL_INTERVAL = 2   # seconds between reads

# ========== LOGGING ==========
log_handler = RotatingFileHandler("modbus_master3.log", maxBytes=5*1024*1024, backupCount=3)
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s - %(levelname)s - %(message)s",
    handlers=[log_handler, logging.StreamHandler()],
)
logger = logging.getLogger(__name__)


# ========== MODBUS MASTER ==========
class SecureModbusMaster:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.client = None
        self.connected = False
        self._connect()

    def _connect(self):
        for attempt in range(1, CONN_RETRIES + 1):
            try:
                logger.info(f"Connecting to {self.host}:{self.port} (attempt {attempt})")
                self.client = ModbusTcpClient(self.host, port=self.port,
                                              timeout=TIMEOUT, retries=3)
                if self.client.connect():
                    logger.info("Connection established")
                    self.connected = True
                    return True
                logger.warning(f"Connection failed on attempt {attempt}")
            except Exception as e:
                logger.error(f"Connection exception: {e}")
            time.sleep(BACKOFF_FACTOR ** attempt)
        logger.critical("Could not connect after multiple attempts")
        self.connected = False
        return False

    def _reconnect_if_needed(self):
        if not self.connected or not self.client or not self.client.is_socket_open():
            logger.warning("Connection lost, attempting to reconnect")
            return self._connect()
        return True

    def _execute(self, operation, *args, **kwargs):
        if not self._reconnect_if_needed():
            return None
        for attempt in range(1, OP_RETRIES + 1):
            try:
                result = operation(*args, **kwargs)
                if isinstance(result, ExceptionResponse):
                    logger.error(f"Modbus exception: code {result.exception_code}")
                    return None
                if hasattr(result, "isError") and result.isError():
                    logger.error(f"Modbus operation error: {result}")
                    return None
                return result
            except (ModbusException, ConnectionException, OSError) as e:
                logger.warning(f"Communication error (attempt {attempt}): {e}")
                if attempt == OP_RETRIES:
                    self.connected = False
                    return None
                time.sleep(BACKOFF_FACTOR ** attempt)
            except Exception as e:
                logger.error(f"Unexpected error: {e}", exc_info=True)
                return None

    def read_coil(self, address):
        r = self._execute(self.client.read_coils, address)
        return r.bits[0] if r and hasattr(r, "bits") else None

    def read_discrete_input(self, address):
        r = self._execute(self.client.read_discrete_inputs, address)
        return r.bits[0] if r and hasattr(r, "bits") else None

    def write_coil(self, address, value):
        r = self._execute(self.client.write_coil, address, value)
        if r is not None:
            time.sleep(0.2)
            rb = self.read_coil(address)
            if rb == value:
                logger.info(f"Coil {address} written and verified: {value}")
                return True
            logger.error(f"Verification failed: coil {address} = {rb} (expected {value})")
        return False

    def close(self):
        if self.client:
            self.client.close()
            logger.info("Connection closed")


# ========== PETRI NET VISUALIZER ==========
class PetriNetMonitor:
    """
    Draws a simple Petri net with:
      • Two sensor places  (S1, S2)
      • One transition      (Process)
      • One output place    (Done)
      • Interactive widget panel to toggle writable coils
    Tokens (filled dots) appear inside a place when its sensor is HIGH.
    """

    # Colours
    C_BG        = "#0d1117"
    C_PLACE     = "#1f2937"
    C_PLACE_BD  = "#374151"
    C_TOKEN     = "#22d3ee"
    C_TRANS_OFF = "#374151"
    C_TRANS_ON  = "#10b981"
    C_ARC       = "#6b7280"
    C_LABEL     = "#e5e7eb"
    C_TITLE     = "#f9fafb"
    C_ON_COIL   = "#22d3ee"
    C_OFF_COIL  = "#374151"
    C_CONN_OK   = "#10b981"
    C_CONN_ERR  = "#ef4444"

    # Layout (x, y) in axes-fraction coordinates
    PLACES = {
        "S1":      (0.15, 0.60),
        "S2":      (0.15, 0.35),
        "Process": (0.50, 0.48),   # transition (rectangle)
        "Done":    (0.82, 0.48),
    }
    ARCS = [
        ("S1",  "Process"),
        ("S2",  "Process"),
        ("Process", "Done"),
    ]

    def __init__(self, master: SecureModbusMaster):
        self.master = master

        # Shared state (written by background thread, read by animation)
        self._lock    = threading.Lock()
        self._s1      = False
        self._s2      = False
        self._coil_states: dict[int, bool] = {
            ON_COIL:    False,
            ROBOT_COIL: False,
            COIL_TEST:  False,
            COIL_MOTOR: False,
            COIL_VALVE: False,
        }
        self._connected = master.connected

        # Build figure
        self.fig = plt.figure(figsize=(13, 7), facecolor=self.C_BG)
        self.fig.canvas.manager.set_window_title("Modbus Petri Net Monitor")

        # Axes: left = Petri net, right = coil panel
        self.ax_net   = self.fig.add_axes([0.01, 0.12, 0.62, 0.82])
        self.ax_panel = self.fig.add_axes([0.66, 0.12, 0.32, 0.82])
        for ax in (self.ax_net, self.ax_panel):
            ax.set_facecolor(self.C_BG)
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_edgecolor(self.C_PLACE_BD)

        # Status bar text
        self.status_text = self.fig.text(
            0.5, 0.02, "", ha="center", va="bottom",
            fontsize=9, color=self.C_LABEL,
            fontfamily="monospace",
        )

        # Pre-draw static arcs & labels
        self._draw_static()

        # Dynamic patches & texts (updated each frame)
        self._place_patches: dict[str, plt.Circle | mpatches.FancyBboxPatch] = {}
        self._token_patches: dict[str, plt.Circle] = {}
        self._place_labels:  dict[str, plt.Text]   = {}
        self._draw_dynamic_initial()

        # Coil panel widgets
        self._coil_buttons: dict[int, plt.Text] = {}
        self._coil_rects:   dict[int, mpatches.FancyBboxPatch] = {}
        self._draw_coil_panel()

        # Connection indicator
        self._conn_patch = mpatches.Circle((0.95, 0.97), 0.012,
                                           color=self.C_CONN_OK, transform=self.fig.transFigure,
                                           figure=self.fig, zorder=10)
        self.fig.add_artist(self._conn_patch)
        self.fig.text(0.965, 0.970, "Connected", color=self.C_LABEL,
                      fontsize=8, va="center", transform=self.fig.transFigure)

        # Background polling thread
        self._running = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

        # Animation (redraws at ~5 fps)
        self._anim = FuncAnimation(self.fig, self._update_frame,
                                   interval=200, blit=False, cache_frame_data=False)

        self.fig.canvas.mpl_connect("button_press_event", self._on_click)
        self.fig.canvas.mpl_connect("close_event", self._on_close)

    # ------------------------------------------------------------------
    # Static drawing helpers
    # ------------------------------------------------------------------
    def _ax_pt(self, name):
        """Return (x, y) in ax_net data coords (0-1 space)."""
        return self.PLACES[name]

    def _draw_static(self):
        ax = self.ax_net
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.set_title("Petri Net – Sensor Monitor", color=self.C_TITLE,
                     fontsize=13, fontweight="bold", pad=8)

        # Draw arcs
        for src, dst in self.ARCS:
            sx, sy = self.PLACES[src]
            dx, dy = self.PLACES[dst]
            ax.annotate("", xy=(dx, dy), xytext=(sx, sy),
                        arrowprops=dict(arrowstyle="-|>", color=self.C_ARC,
                                        lw=1.5, mutation_scale=14))

        # Sub-labels above each place
        for name, (x, y) in self.PLACES.items():
            if name != "Process":
                ax.text(x, y + 0.14, name, ha="center", va="bottom",
                        color=self.C_LABEL, fontsize=11, fontweight="bold")

    def _draw_dynamic_initial(self):
        ax = self.ax_net
        R = 0.09  # place circle radius

        for name, (x, y) in self.PLACES.items():
            if name == "Process":
                # Transition = rectangle
                rect = mpatches.FancyBboxPatch(
                    (x - 0.04, y - 0.10), 0.08, 0.20,
                    boxstyle="round,pad=0.01",
                    linewidth=2, edgecolor=self.C_PLACE_BD,
                    facecolor=self.C_TRANS_OFF,
                )
                ax.add_patch(rect)
                self._place_patches[name] = rect
                lbl = ax.text(x, y, "Process", ha="center", va="center",
                              color=self.C_LABEL, fontsize=9, fontweight="bold")
                self._place_labels[name] = lbl
            else:
                circle = plt.Circle((x, y), R, linewidth=2,
                                    edgecolor=self.C_PLACE_BD,
                                    facecolor=self.C_PLACE, zorder=3)
                ax.add_patch(circle)
                self._place_patches[name] = circle

                # Token dot (hidden initially)
                tok = plt.Circle((x, y), R * 0.35,
                                 color=self.C_TOKEN, zorder=4, visible=False)
                ax.add_patch(tok)
                self._token_patches[name] = tok

                # Value label inside circle
                lbl = ax.text(x, y - R * 0.55, "OFF", ha="center", va="top",
                              color=self.C_LABEL, fontsize=8)
                self._place_labels[name] = lbl

    def _draw_coil_panel(self):
        ax = self.ax_panel
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.set_title("Coil Control", color=self.C_TITLE,
                     fontsize=12, fontweight="bold", pad=8)

        coils = [
            (ON_COIL,    "ON Coil"),
            (ROBOT_COIL, "Robot"),
            (COIL_TEST,  "Test"),
            (COIL_MOTOR, "Motor"),
            (COIL_VALVE, "Valve"),
        ]
        n = len(coils)
        for i, (addr, label) in enumerate(coils):
            y = 0.85 - i * (0.70 / n)
            rect = mpatches.FancyBboxPatch(
                (0.08, y - 0.05), 0.84, 0.10,
                boxstyle="round,pad=0.01",
                linewidth=1.5, edgecolor=self.C_PLACE_BD,
                facecolor=self.C_OFF_COIL, zorder=3,
                picker=True,
            )
            rect.set_gid(f"coil_{addr}")
            ax.add_patch(rect)
            self._coil_rects[addr] = rect

            txt = ax.text(0.50, y, f"[{addr}]  {label}  –  OFF",
                          ha="center", va="center",
                          color=self.C_LABEL, fontsize=10,
                          fontweight="bold", zorder=4)
            self._coil_buttons[addr] = txt

        ax.text(0.5, 0.04, "Click a row to toggle coil",
                ha="center", va="bottom", color="#6b7280", fontsize=8)

    # ------------------------------------------------------------------
    # Background polling
    # ------------------------------------------------------------------
    def _poll_loop(self):
        while self._running:
            try:
                s1 = self.master.read_discrete_input(S1)
                s2 = self.master.read_discrete_input(S2)
                coils = {}
                for addr in list(self._coil_states.keys()):
                    v = self.master.read_coil(addr)
                    if v is not None:
                        coils[addr] = v
                with self._lock:
                    if s1 is not None:
                        self._s1 = s1
                    if s2 is not None:
                        self._s2 = s2
                    self._coil_states.update(coils)
                    self._connected = self.master.connected
            except Exception as e:
                logger.warning(f"Poll error: {e}")
            time.sleep(POLL_INTERVAL)

    # ------------------------------------------------------------------
    # Animation update
    # ------------------------------------------------------------------
    def _update_frame(self, _frame):
        with self._lock:
            s1 = self._s1
            s2 = self._s2
            coils = dict(self._coil_states)
            connected = self._connected

        both = s1 and s2

        # --- Places ---
        for name, active in (("S1", s1), ("S2", s2), ("Done", both)):
            tok = self._token_patches[name]
            lbl = self._place_labels[name]
            tok.set_visible(active)
            lbl.set_text("ON" if active else "OFF")
            lbl.set_color(self.C_TOKEN if active else "#6b7280")
            self._place_patches[name].set_edgecolor(
                self.C_TOKEN if active else self.C_PLACE_BD)

        # Transition fires when both sensors active
        rect = self._place_patches["Process"]
        rect.set_facecolor(self.C_TRANS_ON if both else self.C_TRANS_OFF)

        # --- Coil panel ---
        for addr, rect in self._coil_rects.items():
            state = coils.get(addr, False)
            rect.set_facecolor(self.C_ON_COIL if state else self.C_OFF_COIL)
            lbl = self._coil_buttons[addr]
            coil_names = {ON_COIL: "ON Coil", ROBOT_COIL: "Robot",
                          COIL_TEST: "Test", COIL_MOTOR: "Motor", COIL_VALVE: "Valve"}
            lbl.set_text(f"[{addr}]  {coil_names.get(addr, addr)}  –  {'ON' if state else 'OFF'}")
            lbl.set_color(self.C_BG if state else self.C_LABEL)

        # --- Status bar ---
        ts = time.strftime("%H:%M:%S")
        self.status_text.set_text(
            f"{ts}  |  S1={'ON' if s1 else 'OFF'}   S2={'ON' if s2 else 'OFF'}   "
            f"Process={'FIRING' if both else 'idle'}"
        )

        # --- Connection dot ---
        self._conn_patch.set_color(self.C_CONN_OK if connected else self.C_CONN_ERR)

    # ------------------------------------------------------------------
    # Interactivity
    # ------------------------------------------------------------------
    def _on_click(self, event):
        """Toggle the coil whose panel row was clicked."""
        if event.inaxes is not self.ax_panel:
            return
        x, y = event.xdata, event.ydata
        if x is None or y is None:
            return

        coils = [ON_COIL, ROBOT_COIL, COIL_TEST, COIL_MOTOR, COIL_VALVE]
        n = len(coils)
        for i, addr in enumerate(coils):
            cy = 0.85 - i * (0.70 / n)
            if abs(y - cy) < 0.07:
                # Toggle in background thread to avoid blocking UI
                threading.Thread(target=self._toggle_coil,
                                 args=(addr,), daemon=True).start()
                break

    def _toggle_coil(self, addr):
        with self._lock:
            current = self._coil_states.get(addr, False)
        new_val = not current
        logger.info(f"UI request: coil {addr} -> {new_val}")
        success = self.master.write_coil(addr, new_val)
        if success:
            with self._lock:
                self._coil_states[addr] = new_val

    def _on_close(self, _event):
        self._running = False

    # ------------------------------------------------------------------
    def show(self):
        plt.show()


# ========== CONTINUOUS MONITORING (console only, no plot) ==========
def continuous_monitoring(master):
    logger.info("Starting continuous monitoring loop (Ctrl+C to stop)")
    try:
        while True:
            print("Sensor1:", master.read_discrete_input(S1))
            print("Sensor2:", master.read_discrete_input(S2))
            time.sleep(5)
    except KeyboardInterrupt:
        logger.info("Monitoring loop stopped by user")


# ========== MAIN ==========
if __name__ == "__main__":
    import sys

    master = None
    try:
        master = SecureModbusMaster(SLAVE_IP, SLAVE_PORT)
        if not master.connected:
            logger.critical("Cannot proceed without connection. Exiting.")
            sys.exit(1)

        # Launch Petri net visualizer (blocks until window closed)
        monitor = PetriNetMonitor(master)
        monitor.show()

    except KeyboardInterrupt:
        logger.info("Program interrupted by user")
    except Exception as e:
        logger.critical(f"Fatal error: {e}", exc_info=True)
    finally:
        if master:
            master.close()
        logger.info("Program terminated")
