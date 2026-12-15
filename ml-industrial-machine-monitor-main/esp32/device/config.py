# ESP32 arm monitor settings. Everything tunable lives here or in model.json.

# True: generate fake telemetry (no STM32 needed). False: read the real UART.
SIMULATE = False

# UART to the STM32 (USART6). ESP32 RX <- STM32 PC6 (TX), ESP32 TX -> STM32 PC7 (RX).
# On an ESP32-WROVER board GPIO16/17 are used by PSRAM: pick other free pins.
UART_ID = 2
UART_RX_PIN = 16
UART_TX_PIN = 17
UART_BAUD = 115200

# Wi-Fi hotspot. Join it and open http://192.168.4.1
AP_SSID = "ARM-MONITOR"
AP_PASSWORD = "armmonitor123"   # at least 8 characters
HTTP_PORT = 80

# "STM32 connected" if a valid line arrived within this many ms
LINK_TIMEOUT_MS = 1000

# Samples kept for the chart (10 Hz -> 300 = 30 s)
HISTORY_LEN = 300

# Baseline detector (fixed current limit), also used when no model is trained.
# Keep it equal to the STM32 threshold so the two can be compared.
FIXED_LIMIT_A = 1.5
FIXED_WARN_FRACTION = 0.8       # WARNING above 80 % of the limit

# Auto-stop: send HALT after this many COLLISION samples in a row (10 Hz).
AUTOSTOP_CONFIRM = 3
AUTOSTOP_DEFAULT = False

MODEL_PATH = "model.json"

# Web control. Manual mode: dashboard sliders send "<b,s,e,wp,wr,c>" to the
# STM32 (same format as ROS). Automate mode: random poses inside AUTO_RANGES.
# Close the ROS slider window while using web control, or ROS overrides it.
MODE_DEFAULT = "manual"
HOME_POSE = [90, 90, 90, 90, 90, 0]
SLIDER_RANGES = [(0, 180), (0, 180), (0, 180), (0, 180), (0, 180), (0, 90)]
AUTO_RANGES = [(40, 140), (60, 120), (60, 120), (50, 130), (40, 140), (0, 60)]
AUTO_PERIOD_MS = (2500, 5000)   # new random pose every 2.5-5 s
