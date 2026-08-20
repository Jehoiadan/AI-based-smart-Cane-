from ultralytics import YOLO
import cv2
import numpy as np
import math
import serial
import time

# ==========================================
# ARDUINO CONNECTION
# ==========================================

try:

    arduino = serial.Serial(
        'COM3',
        9600,
        timeout=1
    )

    time.sleep(2)

    print("Arduino Connected")

except:

    arduino = None

    print("Arduino Not Connected")

# ==========================================
# LOAD YOLO MODEL
# ==========================================

model = YOLO("best.pt")

print("YOLO Model Loaded")

# ==========================================
# CAMERA
# ==========================================

cap = cv2.VideoCapture(0)

# ==========================================
# SMOOTHING VARIABLES
# ==========================================

alpha = 0.3

prev_cx = 0
prev_cy = 0
prev_angle = 0

# ==========================================
# MAIN LOOP
# ==========================================

while True:

    ret, frame = cap.read()

    if not ret:
        break

    frame = cv2.resize(
        frame,
        (320, 320)
    )

    output = frame.copy()

    frame_center = frame.shape[1] // 2

    cv2.line(
        output,
        (frame_center, 0),
        (frame_center, frame.shape[0]),
        (0, 255, 255),
        2
    )

    offset = 0
    display_cmd = "NO PATH"

    # ======================================
    # YOLO SEGMENTATION
    # ======================================

    results = model.predict(
        frame,
        imgsz=320,
        conf=0.5,
        verbose=False
    )

    if results[0].masks is not None:

        masks = results[0].masks.data.cpu().numpy()

        largest_contour = None
        largest_area = 0

        for mask in masks:

            mask = (
                mask * 255
            ).astype(np.uint8)

            contours, _ = cv2.findContours(
                mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            for cnt in contours:

                area = cv2.contourArea(cnt)

                if area > largest_area:

                    largest_area = area
                    largest_contour = cnt

        # ==================================
        # NAVIGATION
        # ==================================

        if largest_contour is not None:

            cv2.drawContours(
                output,
                [largest_contour],
                -1,
                (0, 255, 0),
                2
            )

            M = cv2.moments(
                largest_contour
            )

            if M["m00"] > 0:

                cx = int(
                    M["m10"] /
                    M["m00"]
                )

                cy = int(
                    M["m01"] /
                    M["m00"]
                )

                cx = int(
                    alpha * cx +
                    (1 - alpha) * prev_cx
                )

                cy = int(
                    alpha * cy +
                    (1 - alpha) * prev_cy
                )

                prev_cx = cx
                prev_cy = cy

                cv2.circle(
                    output,
                    (cx, cy),
                    8,
                    (0, 0, 255),
                    -1
                )

                # ==========================
                # PATH ORIENTATION
                # ==========================

                vx, vy, x0, y0 = cv2.fitLine(
                    largest_contour,
                    cv2.DIST_L2,
                    0,
                    0.01,
                    0.01
                )

                vx = vx.item()
                vy = vy.item()

                raw_angle = math.degrees(
                    math.atan2(vy, vx)
                )

                display_angle = (
                    90 - raw_angle
                )

                angle = (
                    alpha * display_angle +
                    (1 - alpha) * prev_angle
                )

                prev_angle = angle

                line_length = 300

                dx = int(
                    vx * line_length
                )

                dy = int(
                    vy * line_length
                )

                x1 = int(cx - dx)
                y1 = int(cy - dy)

                x2 = int(cx + dx)
                y2 = int(cy + dy)

                cv2.line(
                    output,
                    (x1, y1),
                    (x2, y2),
                    (255, 0, 0),
                    3
                )

                # ==========================
                # OFFSET CALCULATION
                # ==========================

                error_x = (
                    cx -
                    frame_center
                )

                offset = int(error_x)

                if abs(offset) < 15:
                    offset = 0

                # ==========================
                # USER DISPLAY
                # ==========================

                if offset < -25:

                    display_cmd = "TURN LEFT"

                elif offset > 25:

                    display_cmd = "TURN RIGHT"

                else:

                    display_cmd = "GO FORWARD"

                # ==========================
                # DISPLAY
                # ==========================

                cv2.putText(
                    output,
                    display_cmd,
                    (10, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (0, 255, 0),
                    3
                )

                cv2.putText(
                    output,
                    f"Offset: {offset}",
                    (10, 80),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 255),
                    2
                )

                cv2.putText(
                    output,
                    f"Path Angle: {int(angle)}",
                    (10, 120),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 255),
                    2
                )

                cv2.putText(
                    output,
                    f"Mask Area: {int(largest_area)}",
                    (10, 160),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 255),
                    2
                )

    # ======================================
    # NO DETECTION
    # ======================================

    else:

        offset = 0

        cv2.putText(
            output,
            "NO PATH DETECTED",
            (10, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 0, 255),
            3
        )

    # ======================================
    # SEND OFFSET TO ARDUINO
    # ======================================

    if arduino is not None:

        try:

            arduino.write(
                f"{offset}\n".encode()
            )

        except Exception as e:

            print(
                f"Serial Error: {e}"
            )

    # ======================================
    # DISPLAY WINDOW
    # ======================================

    cv2.imshow(
        "Smart Cane ML Navigation",
        output
    )

    key = cv2.waitKey(1)

    if key == 27:
        break

# ==========================================
# CLEANUP
# ==========================================

cap.release()

cv2.destroyAllWindows()

if arduino is not None:
    arduino.close()