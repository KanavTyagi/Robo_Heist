# #!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import cv2
import requests
import numpy as np
from pyzbar.pyzbar import decode

ESP32_STREAM_URL = "http://10.0.0.197/stream"  # use  with our  ESP32-CAM's IP USE /stream with http otherwise it won't work

print("[INFO] Connecting to ESP32-CAM stream...") # Note for using this you may need to be connected to the same wifi as the ESP32
# Which in our case is ECED 3901

try:
    # Try to establish a connection to the ESP32-CAM stream
    stream = requests.get(ESP32_STREAM_URL, stream=True, timeout=10)
    print("[INFO] Connection to ESP32-CAM established.")
except requests.exceptions.RequestException as e:
    print(f"[ERROR] Could not connect to ESP32-CAM: {e}")
    exit()

byte_buffer = b''

print("[INFO] Reading frames from stream...")

for chunk in stream.iter_content(chunk_size=1024):
    byte_buffer += chunk
    a = byte_buffer.find(b'\xff\xd8')  # Start of JPEG
    b = byte_buffer.find(b'\xff\xd9')  # End of JPEG

    if a != -1 and b != -1:
        print("[DEBUG] JPEG frame detected.")

        jpg = byte_buffer[a:b+2]  # Extract the full JPEG image
        byte_buffer = byte_buffer[b+2:]  # Remove processed data

        # Convert to OpenCV format
        img_array = np.frombuffer(jpg, dtype=np.uint8)
        frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)

        if frame is None:
            print("[ERROR] Failed to decode frame.")
            continue

        print("[DEBUG] Frame successfully decoded.")

        # Convert to grayscale for QR recognition
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Detect QR codes
        qr_codes = decode(gray)

        if qr_codes:
            print(f"[INFO] QR Code detected! {len(qr_codes)} found.")
            for qr in qr_codes:
                qr_data = qr.data.decode('utf-8')
                print(f"[QR CODE] {qr_data}")

                # Draw rectangle around QR code
                points = qr.polygon
                if len(points) == 4:
                    pts = [(p.x, p.y) for p in points]
                    for j in range(4):
                        cv2.line(frame, pts[j], pts[(j+1) % 4], (0, 255, 0), 3)
        else:
            print("[DEBUG] No QR Code detected in this frame.")

        # Show the video stream
        print("[DEBUG] Displaying frame...")
        cv2.imshow("ESP32-CAM QR Code Scanner", frame)

        # Press 'q' to quit
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("[INFO] Quitting program.")
            break

cv2.destroyAllWindows()