import serial
import time

COM_PORT = 'COM3'   # Your verified ESP32-S3 port
BAUD_RATE = 115200

try:
    ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)
    print(f"[SUCCESS] Connected to ESP32-S3 on {COM_PORT}!")
except Exception as e:
    print(f"[ERROR] Could not connect to {COM_PORT}: {e}")
    print("Reminder: Make sure Arduino Serial Monitor is CLOSED so it doesn't block the port.")
    exit()

def send_command(cmd):
    ser.write((cmd + '\n').encode('utf-8'))
    time.sleep(0.15)
    response = ser.read_all().decode('utf-8', errors='ignore').strip()
    if response:
        print(f"ESP32-S3 Response:\n{response}\n")

print("--- Interactive Hardware Terminal ---")
print("Available test commands: TEST, FWD, BACK, LEFT, RIGHT, STOP, SWIVEL_R, PICK_R")
print("Type 'exit' to quit.\n")

while True:
    cmd = input("Enter command: ").strip()
    if cmd.lower() == 'exit':
        break
    if cmd:
        send_command(cmd)

ser.close()
print("Serial link closed.")
