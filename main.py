import sys
import serial
import time
from PyQt6.QtWidgets import (QApplication, QWidget, QLabel, QVBoxLayout, 
                             QHBoxLayout, QGridLayout, QFrame)
from PyQt6.QtCore import QTimer, Qt
import pyqtgraph as pg

# 👇 請確認這是你目前的 COM Port
SERIAL_PORT = "COM12"  
BAUD_RATE = 115200

STYLE_SHEET = """
QWidget { background-color: #080b12; color: #e0e0e0; font-family: 'Microsoft JhengHei', sans-serif; }
QFrame.panel { background-color: #111726; border: 1px solid #1e283d; border-radius: 10px; }
QLabel.title { font-size: 22px; font-weight: bold; color: #ffffff; }
QLabel.subtitle { font-size: 12px; color: #8898aa; }
QLabel.panel-title { font-size: 16px; font-weight: bold; color: #c0ccda; padding-bottom: 5px; border-bottom: 1px solid #1e283d; }
QLabel.big-data-name { font-size: 14px; color: #8898aa; font-weight: bold; }
QLabel.big-data-val-x { font-size: 28px; font-weight: bold; color: #4facfe; } 
QLabel.big-data-val-y { font-size: 28px; font-weight: bold; color: #55ff55; } 
QLabel.big-data-val-z { font-size: 28px; font-weight: bold; color: #ff9900; } 
QLabel.list-key { font-size: 14px; color: #8898aa; }
QLabel.list-val { font-size: 14px; color: #e0e0e0; font-weight: bold; }
QLabel.list-val-green { font-size: 14px; color: #55ff55; font-weight: bold; }
"""

class RocketDashboard(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("模型火箭飛行監測系統 - 高度平滑濾波版")
        self.resize(1600, 900)
        self.setStyleSheet(STYLE_SHEET)

        # 歷史資料儲存 (給圖表用)
        self.time_data = []
        self.alt_data = [] 
        self.ax_data, self.ay_data, self.az_data = [], [], []
        self.start_time = time.time()
        
        self.last_alt = 0.0
        self.last_time = time.time()
        
        # 🎯 歸零與濾波核心變數
        self.base_alt = None       # 發射台基準海拔高度
        self.alt_buffer = []       # 儲存最近幾筆相對高度，用來算平均值
        self.filter_window = 15    # 濾波視窗大小 (數字越大越平滑，但太大會有延遲。15 很適合 20Hz 數據)
        
        self.serial = None
        self.init_ui()

        # 啟動定時器 (每 50 毫秒刷新一次)
        self.timer = QTimer()
        self.timer.timeout.connect(self.read_serial_data)
        self.timer.start(50)

    def connect_serial(self):
        if self.serial is not None and self.serial.is_open:
            return
        try:
            self.serial = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
            self.serial.flushInput()
            print(f"✅ 成功連接到 {SERIAL_PORT}！已載入滑動平均濾波器...")
        except Exception:
            self.serial = None

    def create_panel(self):
        frame = QFrame()
        frame.setProperty("class", "panel")
        return frame

    def create_label(self, text, css_class):
        lbl = QLabel(text)
        lbl.setProperty("class", css_class)
        return lbl

    def init_ui(self):
        main_layout = QVBoxLayout()
        main_layout.setContentsMargins(15, 15, 15, 15)
        
        # --- 頂部狀態列 ---
        top_bar = QHBoxLayout()
        title_box = QVBoxLayout()
        title_box.addWidget(self.create_label("🚀 模型火箭飛行監測系統", "title"))
        title_box.addWidget(self.create_label("地面站儀表板 v2.2 (高度滑動平均濾波版)", "subtitle"))
        top_bar.addLayout(title_box)
        top_bar.addStretch(1)
        
        self.lbl_t_plus = QLabel("00:00:00", styleSheet="font-size:24px; font-weight:bold; color:white;")
        top_bar.addWidget(self.lbl_t_plus)
        top_bar.addStretch(1)
        
        self.lbl_conn = QLabel("🔴 檢查連線中...")
        top_bar.addWidget(self.lbl_conn)
        main_layout.addLayout(top_bar)

        content_layout = QHBoxLayout()

        # --- [左欄] 三軸加速度 + 姿態角度 ---
        left_layout = QVBoxLayout()
        
        panel_accel = self.create_panel()
        lay_accel = QVBoxLayout(panel_accel)
        lay_accel.addWidget(self.create_label("三軸加速度 (即時) 🛩️", "panel-title"))
        self.lbl_ax_big = self.create_label("+0.00 g", "big-data-val-x")
        self.lbl_ay_big = self.create_label("+0.00 g", "big-data-val-y")
        self.lbl_az_big = self.create_label("+0.00 g", "big-data-val-z")
        for name, lbl_val in [("AX (側向)", self.lbl_ax_big), ("AY (側向)", self.lbl_ay_big), ("AZ (縱向)", self.lbl_az_big)]:
            lay_accel.addWidget(self.create_label(name, "big-data-name"))
            lay_accel.addWidget(lbl_val)
        
        panel_attitude = self.create_panel()
        lay_att = QVBoxLayout(panel_attitude)
        lay_att.addWidget(self.create_label("姿態角度 (IMU) 📐", "panel-title"))
        self.lbl_pitch = self.create_label("Pitch: 0.0°", "big-data-val-x")
        self.lbl_roll = self.create_label("Roll: 0.0°", "big-data-val-y")
        self.lbl_yaw = self.create_label("Yaw: 0.0°", "big-data-val-z")
        
        self.lbl_pitch.setStyleSheet("font-size: 20px; color: #ff9900;")
        self.lbl_roll.setStyleSheet("font-size: 20px; color: #55ff55;")
        self.lbl_yaw.setStyleSheet("font-size: 20px; color: #4facfe;")
        for lbl_val in [self.lbl_pitch, self.lbl_roll, self.lbl_yaw]:
            lay_att.addWidget(lbl_val)

        left_layout.addWidget(panel_accel)
        left_layout.addWidget(panel_attitude)
        
        # --- [中欄] 趨勢圖表 ---
        mid_layout = QVBoxLayout()
        
        panel_chart1 = self.create_panel()
        lay_c1 = QVBoxLayout(panel_chart1)
        lay_c1.addWidget(self.create_label("平滑相對高度趨勢圖 (m)", "panel-title"))
        self.plot_alt = pg.PlotWidget()
        self.plot_alt.setBackground('#111726')
        self.plot_alt.showGrid(x=True, y=True, alpha=0.2)
        self.curve_alt = self.plot_alt.plot(pen=pg.mkPen('#0088ff', width=2), fillLevel=0, brush=(0, 136, 255, 50))
        lay_c1.addWidget(self.plot_alt)
        
        panel_chart2 = self.create_panel()
        lay_c2 = QVBoxLayout(panel_chart2)
        lay_c2.addWidget(self.create_label("三軸加速度趨勢圖 (g)", "panel-title"))
        self.plot_accel = pg.PlotWidget()
        self.plot_accel.setBackground('#111726')
        self.plot_accel.showGrid(x=True, y=True, alpha=0.2)
        self.plot_accel.addLegend()
        self.curve_ax = self.plot_accel.plot(name="AX", pen=pg.mkPen('#4facfe', width=2))
        self.curve_ay = self.plot_accel.plot(name="AY", pen=pg.mkPen('#55ff55', width=2))
        self.curve_az = self.plot_accel.plot(name="AZ", pen=pg.mkPen('#ff9900', width=2))
        lay_c2.addWidget(self.plot_accel)
        
        mid_layout.addWidget(panel_chart1)
        mid_layout.addWidget(panel_chart2)
        
        # --- [右欄] 詳細狀態清單 ---
        right_layout = QVBoxLayout()
        panel_status = self.create_panel()
        lay_status = QVBoxLayout(panel_status)
        lay_status.addWidget(self.create_label("核心飛行數據 📊", "panel-title"))
        
        status_grid = QGridLayout()
        self.lbl_dict = {}
        status_items = [
            ("飛行狀態", "準備中", True),
            ("相對高度", "0.0 m", False),
            ("垂直速度", "+0.0 m/s", False),
            ("大氣壓力", "0.0 hPa", False),
            ("環境濕度", "0.0 %", False),
            ("GPS 座標", "N/A", False),
            ("電池電量", "0 %", False)
        ]
        for i, (k, v, is_green) in enumerate(status_items):
            lbl_k = self.create_label(k, "list-key")
            lbl_v = self.create_label(v, "list-val-green" if is_green else "list-val")
            self.lbl_dict[k] = lbl_v
            status_grid.addWidget(lbl_k, i, 0)
            status_grid.addWidget(lbl_v, i, 1)
        lay_status.addLayout(status_grid)
        
        right_layout.addWidget(panel_status)
        right_layout.addStretch(1)
        
        content_layout.addLayout(left_layout, stretch=2)
        content_layout.addLayout(mid_layout, stretch=6)
        content_layout.addLayout(right_layout, stretch=2)
        
        main_layout.addLayout(content_layout)
        self.setLayout(main_layout)

    def read_serial_data(self):
        if self.serial is None or not self.serial.is_open:
            self.lbl_conn.setText(f"🔴 未連線 (嘗試連接 {SERIAL_PORT}...)")
            self.lbl_conn.setStyleSheet("color: #ff4d4d; font-weight: bold;")
            self.connect_serial()
            return
        else:
            self.lbl_conn.setText(f"🟢 已連線接收中 ({SERIAL_PORT})")
            self.lbl_conn.setStyleSheet("color: #55ff55; font-weight: bold;")

        try:
            while self.serial.in_waiting > 0:
                line = self.serial.readline().decode("utf-8", errors="ignore").strip()
                
                if "✅【收到火箭數據】:" in line:
                    data_str = line.split("✅【收到火箭數據】:")[1].strip()
                    parts = data_str.split(",")
                    
                    if len(parts) >= 13:
                        try:
                            rocket_time = parts[0]
                            lat_val, lon_val = float(parts[1]), float(parts[2])
                            pressure = float(parts[3])
                            humidity = float(parts[4])
                            raw_alt = float(parts[5]) 
                            batt = float(parts[6]) 
                            ax, ay, az = float(parts[7]), float(parts[8]), float(parts[9])
                            pitch, roll, yaw = float(parts[10]), float(parts[11]), float(parts[12])
                            
                            # 1. 紀錄地表基準高度
                            if self.base_alt is None:
                                self.base_alt = raw_alt
                            
                            # 2. 計算原始相對高度
                            raw_rel_alt = raw_alt - self.base_alt
                            
                            # 3. 🎯 滑動平均濾波 (Moving Average Filter)
                            self.alt_buffer.append(raw_rel_alt)
                            if len(self.alt_buffer) > self.filter_window:
                                self.alt_buffer.pop(0) # 丟棄最舊的資料
                            
                            # 算出平均值，作為最終的平滑相對高度
                            rel_alt = sum(self.alt_buffer) / len(self.alt_buffer)
                            
                            # 4. 垂直速度計算 (改用平滑後的 rel_alt 算，速度也會變穩！)
                            current_t = time.time()
                            dt = current_t - self.last_time
                            vertical_speed = 0.0
                            if dt > 0.05: 
                                vertical_speed = (rel_alt - self.last_alt) / dt
                                self.lbl_dict["垂直速度"].setText(f"{vertical_speed:+.1f} m/s")
                                self.last_alt = rel_alt
                                self.last_time = current_t
                            
                            # 更新畫面文字
                            self.lbl_t_plus.setText(rocket_time.split(" ")[1] if " " in rocket_time else rocket_time)
                            self.lbl_ax_big.setText(f"{ax:+.2f} g")
                            self.lbl_ay_big.setText(f"{ay:+.2f} g")
                            self.lbl_az_big.setText(f"{az:+.2f} g")
                            self.lbl_pitch.setText(f"Pitch (俯仰): {pitch}°")
                            self.lbl_roll.setText(f"Roll (翻滾): {roll}°")
                            self.lbl_yaw.setText(f"Yaw (偏航): {yaw}°")
                            
                            self.lbl_dict["飛行狀態"].setText("上升中" if vertical_speed > 0.4 else "準備 / 待機")
                            self.lbl_dict["相對高度"].setText(f"{rel_alt:.2f} m") # 顯示平滑高度
                            self.lbl_dict["大氣壓力"].setText(f"{pressure:.2f} hPa")
                            self.lbl_dict["環境濕度"].setText(f"{humidity:.1f} %")
                            self.lbl_dict["GPS 座標"].setText(f"{lat_val:.5f}, {lon_val:.5f}")
                            self.lbl_dict["電池電量"].setText(f"{batt} %")

                            # 更新圖表
                            plot_time = current_t - self.start_time
                            self.time_data.append(plot_time)
                            self.alt_data.append(rel_alt) # 餵平滑數據給高度圖
                            self.ax_data.append(ax)
                            self.ay_data.append(ay)
                            self.az_data.append(az)
                            
                            if len(self.time_data) > 100:
                                self.time_data.pop(0)
                                self.alt_data.pop(0)
                                self.ax_data.pop(0)
                                self.ay_data.pop(0)
                                self.az_data.pop(0)
                                
                            self.curve_alt.setData(self.time_data, self.alt_data)
                            self.curve_ax.setData(self.time_data, self.ax_data)
                            self.curve_ay.setData(self.time_data, self.ay_data)
                            self.curve_az.setData(self.time_data, self.az_data)
                            
                        except ValueError as ve:
                            print(f"⚠️ 解析錯誤: {ve}")

        except OSError:
            self.serial.close()
            self.serial = None

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = RocketDashboard()
    window.show()
    sys.exit(app.exec())