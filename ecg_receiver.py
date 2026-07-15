"""
ECG + IMU BLE Receiver — PC Application
=========================================
Connects to Adafruit Feather nRF52840 running ecg_ble_firmware.ino
Displays 3-channel live ECG + 6-axis IMU (accel + gyro) with pyqtgraph
Logs data to CSV optionally

Requirements:
    pip install bleak pyqtgraph pyqt6 numpy

Usage:
    python ecg_receiver.py
    python ecg_receiver.py --save          # auto-save to CSV
    python ecg_receiver.py --device MAC    # skip scan, connect directly
"""

import asyncio
import argparse
import struct
import sys
import csv
import time
import threading
from collections import deque
from datetime import datetime

import numpy as np
from bleak import BleakScanner, BleakClient

# ── PyQt6 + pyqtgraph ────────────────────────────────────────────────────────
try:
    from PyQt6 import QtWidgets, QtCore
    import pyqtgraph as pg
except ImportError:
    print("ERROR: Install PyQt6 and pyqtgraph first:")
    print("  pip install pyqtgraph pyqt6 numpy bleak")
    sys.exit(1)

# ── BLE UUIDs (must match firmware) ──────────────────────────────────────────
ECG_SERVICE_UUID = "ecce0001-1000-1000-8000-00805f9b34fb"
ECG_CHAR_UUID    = "ecce0002-1000-1000-8000-00805f9b34fb"
IMU_CHAR_UUID    = "ecce0003-1000-1000-8000-00805f9b34fb"
DEVICE_NAME      = "ECG_nRF52840"

# ── Display config ────────────────────────────────────────────────────────────
SAMPLE_RATE      = 128          # Hz — must match firmware SPS_128
WINDOW_SECONDS   = 5            # seconds of data shown on screen
BUFFER_SIZE      = SAMPLE_RATE * WINDOW_SECONDS
CHANNEL_COLORS   = ["#2ecc71", "#3498db", "#e74c3c"]   # green, blue, red
CHANNEL_LABELS   = ["Lead I (CH1)", "Lead II (CH2)", "Lead III (CH3)"]

# ── IMU display config ────────────────────────────────────────────────────────
IMU_SAMPLE_RATE  = 100          # Hz — must match firmware MPU6050 rate
IMU_BUFFER_SIZE  = IMU_SAMPLE_RATE * WINDOW_SECONDS
ACCEL_COLORS     = ["#e67e22", "#1abc9c", "#9b59b6"]    # orange, teal, purple
ACCEL_LABELS     = ["Accel X", "Accel Y", "Accel Z"]
GYRO_COLORS      = ["#f39c12", "#00cec9", "#fd79a8"]    # gold, cyan, pink
GYRO_LABELS      = ["Gyro X", "Gyro Y", "Gyro Z"]


def decode_packet(data: bytes):
    """Decode 13-byte BLE packet into (ch1, ch2, ch3, timestamp_ms)."""
    if len(data) != 13:
        return None
    def to_signed24(b0, b1, b2):
        v = (b0 << 16) | (b1 << 8) | b2
        return v - (1 << 24) if v >= (1 << 23) else v

    ch1 = to_signed24(data[0], data[1], data[2])
    ch2 = to_signed24(data[3], data[4], data[5])
    ch3 = to_signed24(data[6], data[7], data[8])
    ts  = struct.unpack(">I", data[9:13])[0]
    return ch1, ch2, ch3, ts


def decode_imu_packet(data: bytes):
    """Decode 12-byte BLE IMU packet into (ax, ay, az, gx, gy, gz).
    All values are signed 16-bit integers, big-endian."""
    if len(data) != 12:
        return None
    ax, ay, az, gx, gy, gz = struct.unpack(">hhhhhh", data)
    return ax, ay, az, gx, gy, gz


class ECGWindow(QtWidgets.QMainWindow):
    """Main PyQtGraph window — 3 ECG plots + accel plot + gyro plot."""

    # Signals to safely push data from the BLE thread to the GUI thread
    data_received     = QtCore.pyqtSignal(object)
    imu_data_received = QtCore.pyqtSignal(object)

    def __init__(self, save_csv: bool):
        super().__init__()
        self.save_csv   = save_csv
        self.csv_file   = None
        self.csv_writer = None
        self.sample_count     = 0
        self.imu_sample_count = 0
        self.connected  = False

        # Circular buffers — ECG (one per channel)
        self.buffers = [deque([0.0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)
                        for _ in range(3)]
        self.x_axis  = np.linspace(-WINDOW_SECONDS, 0, BUFFER_SIZE)

        # Circular buffers — IMU (accel 3 + gyro 3)
        self.accel_buffers = [deque([0.0] * IMU_BUFFER_SIZE, maxlen=IMU_BUFFER_SIZE)
                              for _ in range(3)]
        self.gyro_buffers  = [deque([0.0] * IMU_BUFFER_SIZE, maxlen=IMU_BUFFER_SIZE)
                              for _ in range(3)]
        self.imu_x_axis    = np.linspace(-WINDOW_SECONDS, 0, IMU_BUFFER_SIZE)

        self._build_ui()
        self._init_csv()
        self.data_received.connect(self._on_data)
        self.imu_data_received.connect(self._on_imu_data)

        # Update timer — 60 Hz refresh
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._refresh_plots)
        self.timer.start(16)   # ~60 fps

    # ── UI ────────────────────────────────────────────────────────────────────
    def _build_ui(self):
        self.setWindowTitle("ECG + IMU Monitor — nRF52840")
        self.setMinimumSize(1100, 900)

        pg.setConfigOptions(antialias=True, background="#1a1a2e", foreground="#ecf0f1")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)
        layout.setSpacing(2)
        layout.setContentsMargins(8, 8, 8, 8)

        # ── Status bar ──
        status_row = QtWidgets.QHBoxLayout()
        self.status_label = QtWidgets.QLabel("⬤  Scanning...")
        self.status_label.setStyleSheet("color:#e74c3c; font-weight:bold; font-size:13px")

        self.sample_label = QtWidgets.QLabel("ECG: 0  |  IMU: 0")
        self.sample_label.setStyleSheet("color:#95a5a6; font-size:12px")

        save_btn = QtWidgets.QPushButton("💾  Save CSV" if not self.save_csv else "💾  Auto-saving")
        save_btn.setCheckable(True)
        save_btn.setChecked(self.save_csv)
        save_btn.setStyleSheet(
            "QPushButton{background:#2c3e50;color:#ecf0f1;border:1px solid #3d5166;"
            "border-radius:4px;padding:4px 12px;font-size:12px}"
            "QPushButton:checked{background:#27ae60}"
        )
        save_btn.toggled.connect(self._toggle_csv)

        status_row.addWidget(self.status_label)

        status_row.addStretch()
        status_row.addWidget(self.sample_label)
        status_row.addSpacing(10)
        status_row.addWidget(save_btn)
        layout.addLayout(status_row)

        # ── ECG section label ──
        ecg_label = QtWidgets.QLabel("─── ECG (3-Lead) ───")
        ecg_label.setStyleSheet("color:#7f8c8d; font-size:11px; font-weight:bold; margin-top:4px")
        ecg_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(ecg_label)

        # ── ECG plot area ──
        self.plots  = []
        self.curves = []

        for i in range(3):
            pw = pg.PlotWidget()
            pw.setLabel("left",   CHANNEL_LABELS[i], color=CHANNEL_COLORS[i])
            pw.setLabel("bottom", "Time (s)"         if i == 2 else "")
            pw.showGrid(x=True, y=True, alpha=0.15)
            pw.setXRange(-WINDOW_SECONDS, 0, padding=0)
            pw.setMouseEnabled(x=False, y=True)
            pw.setMinimumHeight(130)

            curve = pw.plot(pen=pg.mkPen(color=CHANNEL_COLORS[i], width=1.5))
            self.plots.append(pw)
            self.curves.append(curve)
            layout.addWidget(pw, stretch=1)

        # ── IMU section label ──
        imu_label = QtWidgets.QLabel("─── MPU6050 IMU ───")
        imu_label.setStyleSheet("color:#7f8c8d; font-size:11px; font-weight:bold; margin-top:4px")
        imu_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(imu_label)

        # ── Accelerometer plot (3 lines on one widget) ──
        self.accel_plot = pg.PlotWidget()
        self.accel_plot.setLabel("left", "Accel (raw)", color="#e67e22")
        self.accel_plot.showGrid(x=True, y=True, alpha=0.15)
        self.accel_plot.setXRange(-WINDOW_SECONDS, 0, padding=0)
        self.accel_plot.setMouseEnabled(x=False, y=True)
        self.accel_plot.setMinimumHeight(120)
        self.accel_plot.addLegend(offset=(10, 5), labelTextSize="9pt")
        self.accel_curves = []
        for i in range(3):
            curve = self.accel_plot.plot(
                pen=pg.mkPen(color=ACCEL_COLORS[i], width=1.3),
                name=ACCEL_LABELS[i]
            )
            self.accel_curves.append(curve)
        layout.addWidget(self.accel_plot, stretch=1)

        # ── Gyroscope plot (3 lines on one widget) ──
        self.gyro_plot = pg.PlotWidget()
        self.gyro_plot.setLabel("left", "Gyro (raw)", color="#f39c12")
        self.gyro_plot.setLabel("bottom", "Time (s)")
        self.gyro_plot.showGrid(x=True, y=True, alpha=0.15)
        self.gyro_plot.setXRange(-WINDOW_SECONDS, 0, padding=0)
        self.gyro_plot.setMouseEnabled(x=False, y=True)
        self.gyro_plot.setMinimumHeight(120)
        self.gyro_plot.addLegend(offset=(10, 5), labelTextSize="9pt")
        self.gyro_curves = []
        for i in range(3):
            curve = self.gyro_plot.plot(
                pen=pg.mkPen(color=GYRO_COLORS[i], width=1.3),
                name=GYRO_LABELS[i]
            )
            self.gyro_curves.append(curve)
        layout.addWidget(self.gyro_plot, stretch=1)

    # ── CSV ───────────────────────────────────────────────────────────────────
    def _init_csv(self):
        if self.save_csv:
            fname = f"ecg_imu_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.csv_file   = open(fname, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "sample", "device_ts_ms", "pc_ts_ms",
                "ch1", "ch2", "ch3",
                "ax", "ay", "az", "gx", "gy", "gz",
                "source"
            ])
            print(f"[CSV] Saving to {fname}")

    def _toggle_csv(self, enabled: bool):
        self.save_csv = enabled
        if enabled and self.csv_writer is None:
            self._init_csv()
        elif not enabled and self.csv_file:
            self.csv_file.close()
            self.csv_file   = None
            self.csv_writer = None
            print("[CSV] Stopped saving")

    # ── ECG data slot (called on GUI thread) ──────────────────────────────────
    def _on_data(self, decoded):
        ch1, ch2, ch3, dev_ts = decoded
        self.buffers[0].append(float(ch1))
        self.buffers[1].append(float(ch2))
        self.buffers[2].append(float(ch3))
        self.sample_count += 1

        if self.save_csv and self.csv_writer:
            self.csv_writer.writerow([
                self.sample_count, dev_ts,
                int(time.time() * 1000),
                ch1, ch2, ch3,
                "", "", "", "", "", "",
                "ECG"
            ])

        self.sample_label.setText(
            f"ECG: {self.sample_count:,}  |  IMU: {self.imu_sample_count:,}"
        )

    # ── IMU data slot (called on GUI thread) ──────────────────────────────────
    def _on_imu_data(self, decoded):
        ax, ay, az, gx, gy, gz = decoded
        self.accel_buffers[0].append(float(ax))
        self.accel_buffers[1].append(float(ay))
        self.accel_buffers[2].append(float(az))
        self.gyro_buffers[0].append(float(gx))
        self.gyro_buffers[1].append(float(gy))
        self.gyro_buffers[2].append(float(gz))
        self.imu_sample_count += 1

        if self.save_csv and self.csv_writer:
            self.csv_writer.writerow([
                self.imu_sample_count, "",
                int(time.time() * 1000),
                "", "", "",
                ax, ay, az, gx, gy, gz,
                "IMU"
            ])

        self.sample_label.setText(
            f"ECG: {self.sample_count:,}  |  IMU: {self.imu_sample_count:,}"
        )

    # ── Plot refresh (60 Hz timer) ────────────────────────────────────────────
    def _refresh_plots(self):
        # ECG plots
        for i, curve in enumerate(self.curves):
            y = np.array(self.buffers[i])
            curve.setData(self.x_axis, y)
            # Auto-scale Y with small padding
            ptp = y.max() - y.min()
            if ptp > 0:
                margin = ptp * 0.1
                self.plots[i].setYRange(y.min() - margin, y.max() + margin, padding=0)

        # Accel plot
        for i, curve in enumerate(self.accel_curves):
            y = np.array(self.accel_buffers[i])
            curve.setData(self.imu_x_axis, y)
        # Auto-scale accel
        all_accel = np.concatenate([np.array(b) for b in self.accel_buffers])
        ptp = all_accel.max() - all_accel.min()
        if ptp > 0:
            margin = ptp * 0.1
            self.accel_plot.setYRange(all_accel.min() - margin,
                                      all_accel.max() + margin, padding=0)

        # Gyro plot
        for i, curve in enumerate(self.gyro_curves):
            y = np.array(self.gyro_buffers[i])
            curve.setData(self.imu_x_axis, y)
        # Auto-scale gyro
        all_gyro = np.concatenate([np.array(b) for b in self.gyro_buffers])
        ptp = all_gyro.max() - all_gyro.min()
        if ptp > 0:
            margin = ptp * 0.1
            self.gyro_plot.setYRange(all_gyro.min() - margin,
                                     all_gyro.max() + margin, padding=0)

    # ── Status helpers (thread-safe via QMetaObject.invokeMethod) ────────────
    @QtCore.pyqtSlot(str)
    def set_connected(self, name: str):
        self.connected = True
        self.status_label.setText(f"⬤  Connected: {name}")
        self.status_label.setStyleSheet("color:#2ecc71;font-weight:bold;font-size:13px")

    @QtCore.pyqtSlot()
    def set_disconnected(self):
        self.connected = False
        self.status_label.setText("⬤  Disconnected — reconnecting...")
        self.status_label.setStyleSheet("color:#e74c3c;font-weight:bold;font-size:13px")

    def closeEvent(self, event):
        if self.csv_file:
            self.csv_file.close()
        event.accept()


# ── BLE worker (runs in background thread with its own event loop) ────────────
class BLEWorker:
    def __init__(self, window: ECGWindow, target_address: str | None):
        self.window  = window
        self.address = target_address
        self.running = True
        self._dbg_count     = 0
        self._imu_dbg_count = 0

    def _notification_handler(self, sender, data: bytearray):
        if not self.running:
            return
        if len(data) != 13:
            print(f"[DBG] Unexpected ECG packet size: {len(data)} bytes")
            return
        decoded = decode_packet(bytes(data))
        if decoded:
            self._dbg_count += 1
            if self._dbg_count % 128 == 1:   # print every ~1 sec
                ch1, ch2, ch3, ts = decoded
                print(f"[DBG] #{self._dbg_count:>6}  CH1={ch1:>10}  CH2={ch2:>10}  CH3={ch3:>10}  ts={ts}")
            self.window.data_received.emit(decoded)

    def _imu_notification_handler(self, sender, data: bytearray):
        if not self.running:
            return
        if len(data) != 12:
            print(f"[DBG] Unexpected IMU packet size: {len(data)} bytes")
            return
        decoded = decode_imu_packet(bytes(data))
        if decoded:
            self._imu_dbg_count += 1
            if self._imu_dbg_count % 100 == 1:   # print every ~1 sec
                ax, ay, az, gx, gy, gz = decoded
                print(f"[IMU] #{self._imu_dbg_count:>6}  ax={ax:>6}  ay={ay:>6}  az={az:>6}  "
                      f"gx={gx:>6}  gy={gy:>6}  gz={gz:>6}")
            self.window.imu_data_received.emit(decoded)

    async def _run(self):
        while self.running:
            try:
                address = self.address
                if address is None:
                    print(f"[BLE] Scanning for '{DEVICE_NAME}'...")
                    devices = await BleakScanner.discover(timeout=5.0)
                    found = next(
                        (d for d in devices if d.name and DEVICE_NAME in d.name),
                        None
                    )
                    if found is None:
                        print("[BLE] Device not found, retrying...")
                        await asyncio.sleep(2)
                        continue
                    address = found.address
                    print(f"[BLE] Found {found.name} @ {address}")

                async with BleakClient(address, timeout=10.0) as client:
                    print(f"[BLE] Connected to {address}")
                    QtCore.QMetaObject.invokeMethod(
                        self.window, "set_connected",
                        QtCore.Qt.ConnectionType.QueuedConnection,
                        QtCore.Q_ARG(str, DEVICE_NAME)
                    )

                    # Subscribe to ECG notifications
                    await client.start_notify(ECG_CHAR_UUID, self._notification_handler)

                    # Subscribe to IMU notifications
                    try:
                        await client.start_notify(IMU_CHAR_UUID, self._imu_notification_handler)
                        print("[BLE] Subscribed to IMU characteristic")
                    except Exception as e:
                        print(f"[BLE] IMU characteristic not available: {e}")

                    while client.is_connected and self.running:
                        await asyncio.sleep(0.1)

                    await client.stop_notify(ECG_CHAR_UUID)
                    try:
                        await client.stop_notify(IMU_CHAR_UUID)
                    except Exception:
                        pass

            except Exception as e:
                print(f"[BLE] Error: {e}")
                QtCore.QMetaObject.invokeMethod(
                    self.window, "set_disconnected",
                    QtCore.Qt.ConnectionType.QueuedConnection
                )
                await asyncio.sleep(3)

    def start(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(self._run())

    def stop(self):
        self.running = False


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="ECG + IMU BLE Receiver")
    parser.add_argument("--save",   action="store_true", help="Auto-save data to CSV")
    parser.add_argument("--device", type=str, default=None,
                        help="BLE MAC address to connect directly (skip scan)")
    args = parser.parse_args()

    app    = QtWidgets.QApplication(sys.argv)
    window = ECGWindow(save_csv=args.save)
    window.show()

    worker = BLEWorker(window, args.device)
    ble_thread = threading.Thread(target=worker.start, daemon=True)
    ble_thread.start()

    app.aboutToQuit.connect(worker.stop)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
