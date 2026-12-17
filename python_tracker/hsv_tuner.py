import cv2
import numpy as np

def nothing(x):
    pass

cv2.namedWindow("HSV Tuner")
cv2.resizeWindow("HSV Tuner", 450, 300)

cv2.createTrackbar("Lower H", "HSV Tuner", 0, 179, nothing)
cv2.createTrackbar("Lower S", "HSV Tuner", 100, 255, nothing)
cv2.createTrackbar("Lower V", "HSV Tuner", 70, 255, nothing)
cv2.createTrackbar("Upper H", "HSV Tuner", 10, 179, nothing)
cv2.createTrackbar("Upper S", "HSV Tuner", 255, 255, nothing)
cv2.createTrackbar("Upper V", "HSV Tuner", 255, 255, nothing)

# Connect to ESP32-CAM live stream instead of laptop webcam
STREAM_URL = "http://10.155.90.216:81/stream"
cap = cv2.VideoCapture(STREAM_URL)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    print("[ERROR] Could not open ESP32-CAM stream. Make sure the browser tab is CLOSED and laptop is on the 'Rover' hotspot.")
    exit()

print("[INFO] ESP32-CAM HSV Tuner is running. Click inside any video window and press 'ESC' to exit.")

while True:
    ret, frame = cap.read()
    if not ret:
        print("[WARN] Dropped frame, retrying...")
        continue

    frame = cv2.resize(frame, (320, 240))
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lh = cv2.getTrackbarPos("Lower H", "HSV Tuner")
    ls = cv2.getTrackbarPos("Lower S", "HSV Tuner")
    lv = cv2.getTrackbarPos("Lower V", "HSV Tuner")
    uh = cv2.getTrackbarPos("Upper H", "HSV Tuner")
    us = cv2.getTrackbarPos("Upper S", "HSV Tuner")
    uv = cv2.getTrackbarPos("Upper V", "HSV Tuner")

    lower_bound = np.array([lh, ls, lv])
    upper_bound = np.array([uh, us, uv])

    mask = cv2.inRange(hsv, lower_bound, upper_bound)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area > 400:
            x, y, w, h = cv2.boundingRect(largest)
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, f"Area: {int(area)}", (x, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)

    cv2.imshow("Camera View (ESP32-CAM)", frame)
    cv2.imshow("Mask (White = Detected Target)", mask)

    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()