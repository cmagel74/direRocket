# direRocket Unified Dashboard Application. Full screen telemetry system that combines recieveing and display into a single code
# cd "C:\2025-2026 Flight Code C"
#!/usr/bin/env python3
# python -m venv UDA
# UDA/Scripts/activate
# python direRocketUDA.py

import sys
import os
import socket
import csv #interface for output to .csv
import time #this is utilized for the time control
import math #advance matrix math for camera rotation
import numpy as np
import trimesh #This is required for loading model
import subprocess  # Required to run external .exe files

# GUI Imports. This generates the GUI
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QGroupBox, QGridLayout, 
                             QSlider, QPushButton, QCheckBox)
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QFont, QColor, QPalette

# 3D Graphics Imports. Allows for PyQT to interface with trimesh
import pyqtgraph.opengl as gl
import trimesh.transformations as tf

# --- CONFIGURATION ---
#this are the interface options to go to direwolf. These are the generic port configs so they should work, but may need to be changed
HOST = "127.0.0.1"
PORT = 8001
CSV_FILENAME = "flight_data.csv"

# 1.PATH TO YOUR 3D MODEL
#THIS IS SPECIIFIC TO EACH USER AND MUST BE CHANGED!!!!!
MODEL_PATH = r"C:\2025-2026 Flight Code C\UDA\RocketModel\RocketModel.obj"

# 2. PATH TO DIREWOLF 
#THIS IS SPECIIFIC TO EACH USER AND MUST BE CHANGED!!!!!
DIREWOLF_FOLDER = r"C:\Users\Keyst\Downloads\direwolf-1.8.0-390d4a8_x86_64"
SDRPP_FOLDER = r"C:\Users\Keyst\Desktop\sdrpp_windows_x64"

#this is the internal Kent State packet config for the data, this may need to change. 
DATA_MAPPING = {
    "Timestamp": 0,
    "AccX": 1, "AccY": 2, "AccZ": 3,
    "GyroX": 4, "GyroY": 5, "GyroZ": 6,
    "Mag": 7, "Press": 8,
    "Aux1": 9, "Aux2": 10, "Aux3": 11, "Aux4": 12
}

# KISS Constants. This is the hex representation of the binary for decoding the AX.25 packets
FEND  = 0xC0
FESC  = 0xDB
TFEND = 0xDC
TFESC = 0xDD

#Make direwolf launch command
def launch_external():
        #by ammending with the -r flag you can control the rate. Ie ".\direwolf.exe -r 48000"
        #this likely doesn't need to be changed, but may offer imrpoved performance at 9600 baud
        launch_command_direwolf = f"cd '{DIREWOLF_FOLDER}'; .\direwolf.exe"
        subprocess.Popen(f'start /min powershell -NoExit -Command "{launch_command_direwolf}"', shell=True)
        launch_command_sdrpp= f"cd '{SDRPP_FOLDER}'; .\sdrpp.exe"
        subprocess.Popen(f'start /min powershell -NoExit -Command "{launch_command_sdrpp}"', shell=True)
        subprocess.run(["powershell", "-Command", "exit"], shell=True)

# --- THREAD: TELEMETRY LISTENER ---
class TelemetryWorker(QThread):
    new_packet = pyqtSignal(list)
    connection_status = pyqtSignal(str)

    def run(self):
        # 1. SETUP CSV HEADER
        headers = list(DATA_MAPPING.keys())
        if not os.path.exists(CSV_FILENAME):
            try:
                with open(CSV_FILENAME, 'w', newline='', encoding='utf-8') as f:
                    csv.writer(f).writerow(headers)
                self.connection_status.emit(f"Created {CSV_FILENAME}")
            except Exception as e:
                self.connection_status.emit(f"CSV Error: {e}")

        # 2. CONNECTION LOOP
        while True:
            try:
                self.connection_status.emit(f"Connecting to {HOST}:{PORT}...")
                with socket.create_connection((HOST, PORT), timeout=5.0) as s:
                    self.connection_status.emit("Connected")
                    while True:
                        try:
                            ax25_bytes = self.read_kiss_frame(s)
                            if ax25_bytes:
                                payload = self.extract_payload(ax25_bytes)
                                if payload:
                                    self.process_payload(payload)
                        except socket.timeout:
                            continue
                        except Exception as e:
                            self.connection_status.emit(f"Err: {e}")
                            break
            except Exception as e:
                self.connection_status.emit(f"Connection Failed. Retrying...")
                time.sleep(3)

    def process_payload(self, data_str):
        try:
            row = data_str.split(',')
            
            # --- SAVE TO CSV ---
            with open(CSV_FILENAME, mode='a', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(row)
            
            # Send to GUI
            self.new_packet.emit(row)
            
        except Exception as e:
            print(f"Processing Error: {e}")

    def read_kiss_frame(self, sock):
        frame_buffer = bytearray()
        started = False
        while True:
            byte = sock.recv(1)
            if not byte: raise ConnectionError("Lost")
            b = byte[0]
            if b == FEND:
                if not started:
                    started = True; continue
                else:
                    return self.unescape_kiss(frame_buffer) if frame_buffer else None
            if started: frame_buffer.append(b)

    def unescape_kiss(self, data):
        out = bytearray()
        skip = False
        for i in range(len(data)):
            if skip: skip = False; continue
            b = data[i]
            if b == FESC:
                if i+1 < len(data):
                    if data[i+1] == TFEND: out.append(FEND)
                    elif data[i+1] == TFESC: out.append(FESC)
                    skip = True
            else: out.append(b)
        return bytes(out[1:]) if len(out) > 0 else bytes()

    def extract_payload(self, ax25):
        if len(ax25) < 14: return None
        i = 0
        while i < len(ax25) - 1:
            if (ax25[i+6] & 0x01): 
                i += 7; break
            i += 7
        if i+1 >= len(ax25): return None
        pid = ax25[i+1]
        start = i + 2 if pid == 0xF0 else i + 1
        return ax25[start:].decode('utf-8', errors='ignore').strip()

# --- GUI: MAIN DASHBOARD ---
class RocketDashboard(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Rocket Telemetry & Visualization")
        self.resize(1200, 800)
        
        # State
        self.packet_count = 0
        self.last_packet_time = 0
        self.current_roll = 0.0
        self.current_pitch = 0.0
        self.current_yaw = 0.0
        self.manual_scale = 1.0 
        self.is_dark_mode = False 
        
        # Main Layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        # --- LEFT PANEL: 3D VIEW & CONTROLS ---
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        main_layout.addWidget(left_panel, stretch=2)

        # 1. The 3D Viewer
        self.view_3d = gl.GLViewWidget()
        self.view_3d.setCameraPosition(distance=40, elevation=30)
        
        # Grid & Axis
        self.grid = gl.GLGridItem()
        self.grid.setSize(x=50, y=50)
        self.grid.setSpacing(x=5, y=5)
        self.grid.translate(0, 0, -5) 
        self.view_3d.addItem(self.grid)
        
        axis = gl.GLAxisItem()
        axis.setSize(x=5, y=5, z=5)
        self.view_3d.addItem(axis)
        
        # NOTE: Model loading moved to AFTER controls are created below
            
        left_layout.addWidget(self.view_3d, stretch=1)

        # 2. Control Bar
        scale_control_layout = QHBoxLayout()
        
        # A. Start Direwolf Button
        self.btn_direwolf = QPushButton("Start External Programs")
        self.btn_direwolf.clicked.connect(launch_external)
        self.btn_direwolf.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        scale_control_layout.addWidget(self.btn_direwolf)
        
        scale_control_layout.addSpacing(10)

        # B. Dark Mode Button
        self.btn_theme = QPushButton("Dark Mode")
        self.btn_theme.setCheckable(True)
        self.btn_theme.clicked.connect(self.toggle_dark_mode)
        scale_control_layout.addWidget(self.btn_theme)

        # C. Print Toggle
        self.chk_print = QCheckBox("Log to Terminal")
        self.chk_print.setChecked(False) 
        scale_control_layout.addWidget(self.chk_print)

        scale_control_layout.addSpacing(20)

        # D. Zoom Controls
        self.lbl_title = QLabel("3D Controls:")
        scale_control_layout.addWidget(self.lbl_title)

        self.lbl_scale = QLabel("Zoom: 1.00x")
        self.lbl_scale.setStyleSheet("font-family: Consolas; margin-right: 10px;")
        scale_control_layout.addWidget(self.lbl_scale)
        
        self.slider_scale = QSlider(Qt.Horizontal)
        self.slider_scale.setMinimum(1)
        self.slider_scale.setMaximum(200) 
        self.slider_scale.setValue(100)  
        self.slider_scale.valueChanged.connect(self.update_manual_scale)
        scale_control_layout.addWidget(self.slider_scale)

        self.btn_reset = QPushButton("Reset")
        self.btn_reset.clicked.connect(self.reset_view)
        # Optional: Make it slightly smaller or different color
        self.btn_reset.setFixedWidth(60) 
        scale_control_layout.addWidget(self.btn_reset)
        
        left_layout.addLayout(scale_control_layout, stretch=0)

        # E. Balloon Lighting Switch
        #Check this if model is low visibility!
        self.chk_balloon = QCheckBox("Disable Lighting")
        self.chk_balloon.setChecked(False) 
        self.chk_balloon.stateChanged.connect(self.refresh_lighting) 
        scale_control_layout.addWidget(self.chk_balloon)

        # F. Load Model
        self.rocket_mesh_item = self.load_rocket_model()
        if self.rocket_mesh_item:
            self.view_3d.addItem(self.rocket_mesh_item)

        # --- RIGHT PANEL: DATA ---
        data_panel = QWidget()
        data_layout = QVBoxLayout(data_panel)
        main_layout.addWidget(data_panel, stretch=1)

        # Groups
        self.labels = {}
        self.create_group(data_layout, "System Status", ["Status", "Last Packet", "Total Packets"])
        self.create_group(data_layout, "Acceleration", ["AccX", "AccY", "AccZ"])
        self.create_group(data_layout, "Gyroscope", ["GyroX", "GyroY", "GyroZ"])
        self.create_group(data_layout, "Environment", ["Mag", "Press", "Timestamp"])
        self.create_group(data_layout, "Auxiliary Data Locations (Raw)", ["Aux1", "Aux2", "Aux3", "Aux4"])
        data_layout.addStretch()

        # --- WORKER START ---
        self.worker = TelemetryWorker()
        self.worker.new_packet.connect(self.update_dashboard)
        self.worker.connection_status.connect(self.update_status)
        self.worker.start()

        self.timer = QTimer()
        self.timer.timeout.connect(self.update_timer)
        self.timer.start(100)

        # Initialize Theme
        self.toggle_dark_mode()
                
    def toggle_dark_mode(self):
        app = QApplication.instance()
        palette = QPalette()
        
        if self.btn_theme.isChecked():
            # DARK MODE
            self.is_dark_mode = True
            self.btn_theme.setText("Light Mode")
            palette.setColor(QPalette.Window, QColor(53, 53, 53))
            palette.setColor(QPalette.WindowText, Qt.white)
            palette.setColor(QPalette.Base, QColor(25, 25, 25))
            palette.setColor(QPalette.AlternateBase, QColor(53, 53, 53))
            palette.setColor(QPalette.ToolTipBase, Qt.white)
            palette.setColor(QPalette.ToolTipText, Qt.white)
            palette.setColor(QPalette.Text, Qt.white)
            palette.setColor(QPalette.Button, QColor(53, 53, 53))
            palette.setColor(QPalette.ButtonText, Qt.white)
            palette.setColor(QPalette.BrightText, Qt.red)
            palette.setColor(QPalette.Link, QColor(42, 130, 218))
            palette.setColor(QPalette.Highlight, QColor(42, 130, 218))
            palette.setColor(QPalette.HighlightedText, Qt.black)
            
            self.view_3d.setBackgroundColor(QColor(20, 20, 20))
            self.lbl_title.setStyleSheet("font-weight: bold; color: white;")
            self.lbl_scale.setStyleSheet("font-family: Consolas; color: white;")
            self.chk_print.setStyleSheet("color: white;") 
            for key, lbl in self.labels.items():
                lbl.setStyleSheet("color: cyan;")

        else:
            # LIGHT MODE
            self.is_dark_mode = False
            self.btn_theme.setText("Dark Mode")
            palette = QApplication.style().standardPalette()
            
            self.view_3d.setBackgroundColor(QColor(240, 240, 240))
            self.lbl_title.setStyleSheet("font-weight: bold; color: black;")
            self.lbl_scale.setStyleSheet("font-family: Consolas; color: black;")
            self.chk_print.setStyleSheet("color: black;")
            for key, lbl in self.labels.items():
                lbl.setStyleSheet("color: blue;")

        app.setPalette(palette)

    def load_rocket_model(self):
        try:
            print(f"Loading 3D Model: {MODEL_PATH}")
            if not os.path.exists(MODEL_PATH):
                print(f"Model not found at {MODEL_PATH}")
                return gl.GLBoxItem()
            
            # 1. Load the geometry
            mesh = trimesh.load(MODEL_PATH)
            if isinstance(mesh, trimesh.Scene):
                mesh = mesh.dump(concatenate=True)

            # 2. Center and align
            mesh.vertices -= mesh.center_mass
            z_min = np.min(mesh.vertices[:, 2])
            mesh.apply_translation([0, 0, -z_min])

            # 3. Scale
            max_extent = np.max(mesh.extents)
            if max_extent > 0:
                scale_factor = 15.0 / max_extent
                mesh.apply_scale(scale_factor)
                
            # 4. DYNAMIC IMPORT: Manually read the .mtl file to get the color
            # We derive the .mtl path by swapping the extension from .obj to .mtl
            mtl_path = MODEL_PATH.replace(".obj", ".mtl")
            
            # Default color (Grey) in case import fails
            imported_color = [0.5, 0.5, 0.5, 1.0] 
            
            if os.path.exists(mtl_path):
                try:
                    with open(mtl_path, 'r') as f:
                        for line in f:
                            # Look for the Diffuse Color line (e.g., "Kd 0.97 0.52 0.00")
                            if line.strip().startswith("Kd "):
                                parts = line.split()
                                # Extract the 3 RGB floats and add 1.0 for Alpha
                                r = float(parts[1])
                                g = float(parts[2])
                                b = float(parts[3])
                                imported_color = [r, g, b, 1.0]
                                #print(f"Imported Color from MTL: {imported_color}")
                                break # Stop after finding the first color
                except Exception as e:
                    print(f"Failed to parse MTL file: {e}")
            else:
                print(f"MTL file not found at: {mtl_path}")

            # 5. Apply the imported color to all faces
            colors = np.tile(imported_color, (len(mesh.faces), 1))

            md = gl.MeshData(vertexes=mesh.vertices, faces=mesh.faces)
            md.setFaceColors(colors)

            # 6. Shader Settings
            if self.chk_balloon.isChecked():
                item = gl.GLMeshItem(meshdata=md, smooth=False, shader='balloon', glOptions='opaque')
            else:
                item = gl.GLMeshItem(meshdata=md, smooth=False, shader='shaded', glOptions='opaque')
            return item

        except Exception as e:
            print(f"Error loading model: {e}")
            return gl.GLBoxItem()
    def refresh_lighting(self):
        # 1. Remove the old item if it exists
        if self.rocket_mesh_item:
            self.view_3d.removeItem(self.rocket_mesh_item)
        
        # 2. Load the new item (this will read the checkbox state)
        self.rocket_mesh_item = self.load_rocket_model()
        
        # 3. Add it to the view
        if self.rocket_mesh_item:
            self.view_3d.addItem(self.rocket_mesh_item)
            
            # 4. IMPORTANT: Re-apply the current rotation and scale
            # Otherwise, the rocket will snap back to the starting position!
            self.rotate_model(self.current_roll, self.current_pitch, self.current_yaw)

    def create_group(self, parent_layout, title, keys):
        group = QGroupBox(title)
        layout = QGridLayout()
        group.setLayout(layout)
        for i, key in enumerate(keys):
            layout.addWidget(QLabel(f"{key}:"), i, 0)
            lbl_val = QLabel("--")
            lbl_val.setFont(QFont("Courier New", 12, QFont.Bold))
            lbl_val.setStyleSheet("color: blue;")
            layout.addWidget(lbl_val, i, 1)
            self.labels[key] = lbl_val
        parent_layout.addWidget(group)

    def update_status(self, msg):
        self.labels["Status"].setText(msg)

    def update_timer(self):
        if self.last_packet_time > 0:
            diff = time.time() - self.last_packet_time
            self.labels["Last Packet"].setText(f"{diff:.1f} s ago")

    def update_manual_scale(self, val):
        self.manual_scale = val / 100.0
        self.lbl_scale.setText(f"Zoom: {self.manual_scale:.2f}x")
        self.rotate_model(self.current_roll, self.current_pitch, self.current_yaw)

    def reset_view(self):
        # 1. Reset the Manual Scale Slider
        # This automatically triggers update_manual_scale via the signal
        self.slider_scale.setValue(100) 
        
        # 2. Reset the Camera Position
        # (This handles if the user zoomed out using the mouse scroll wheel)
        self.view_3d.setCameraPosition(distance=40, elevation=30, azimuth=0)

    def update_dashboard(self, row_data):
        self.packet_count += 1
        self.last_packet_time = time.time()
        self.labels["Total Packets"].setText(str(self.packet_count))

        if self.chk_print.isChecked():
            print(f"Packet #{self.packet_count}: {row_data}")

        for key, index in DATA_MAPPING.items():
            if index < len(row_data):
                val = row_data[index]
                if key in self.labels: self.labels[key].setText(val)
        
        try:
            def get_float(idx):
                try: return float(row_data[idx])
                except: return 0.0

            self.current_roll = get_float(DATA_MAPPING["Aux1"])
            self.current_pitch = get_float(DATA_MAPPING["Aux2"])
            self.current_yaw = get_float(DATA_MAPPING["Aux3"])

            self.rotate_model(self.current_roll, self.current_pitch, self.current_yaw)
            
        except Exception as e:
            print(f"Rotation Error: {e}")

    def rotate_model(self, r, p, y):
        if not self.rocket_mesh_item: return
        self.rocket_mesh_item.resetTransform()
        s = self.manual_scale
        self.rocket_mesh_item.scale(s, s, s)
        self.rocket_mesh_item.rotate(r, 1, 0, 0)
        self.rocket_mesh_item.rotate(p, 0, 1, 0)
        self.rocket_mesh_item.rotate(y, 0, 0, 1)

if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion") 
    window = RocketDashboard()
    window.show()
    sys.exit(app.exec_())