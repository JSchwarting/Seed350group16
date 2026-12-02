"""
================================================================================
DEMO 2: ARUCO MARKER & DIRECTIONAL ARROW DETECTION
================================================================================
Demo Summary:
This script acts as the "eyes" of a robot (running on a Raspberry Pi). It uses a
webcam to find a specific 2-inch navigation target (ArUco Marker ID 0), measures
how far away it is and at what angle, checks whether a green (left) or red 
(right) arrow is next to it, displays live status on an LCD screen, and sends 
the navigation commands over I2C to an Arduino.

Hardware & Sensor Adjustments Built In:
- Lens Undistortion: Uses saved camera calibration data for accurate angles.
- Noise Filtering: Collects 7 frames and takes the median to prevent jitter.
- Color Compensation: Masks out the marker itself and adjusts thresholds to
  account for a camera sensor that biases toward green and washes out red.

FINAL DEMO UPDATE (Nov 20) - search "ARROWVOTE":
- The arrow color used to be decided from ONE frame, so the flag flickered
  (3 or 5 on one line, then back to 1). Now every frame casts a vote
  (none / green / red) into a rolling window of the last ARROW_WINDOW frames
  where the marker was seen. The flag sent to the Arduino is the color with the
  most votes, as long as it has at least ARROW_MIN_VOTES; otherwise no arrow.
  So the flag is steady: 1 = marker only, 3 = marker + green, 5 = marker + red.
- The window is cleared when the marker is lost, so a new marker starts fresh.
- The terminal line now shows the raw per-frame vote AND the steady flag sent.
- GREENFIX: green needed 30% of the marker's area in PIXELS (e.g. "need 3500"
  up close), which it rarely hit. Now 10%, same as red (GREEN_NEED_FRAC).
  Green must still be more than 2x the red pixels.

GREENHSV UPDATE (Dec 2) - search "GREENHSV":
- Copy of detect_aruco_UPDATED.py. The green HSV range was hue 40-90,
  saturation 70+, brightness 50+. Printed green under room lights often reads
  less saturated / darker than that, so the mask came back nearly empty.
  Now hue 35-95, saturation 40+, brightness 35+ (GREEN_LO / GREEN_HI below).
- A small "open" filter (3x3) removes single-pixel speckle from both masks, so
  the looser range doesn't count random noise as green.
- Debug (only when SHOW_WINDOW = True): a second window shows the green mask
  (white = counted as green), and CLICKING on the "Frame" window prints the
  H S V of that pixel, so you can click the arrow and see its real values.
================================================================================
"""
import cv2
import numpy as np
import smbus2
import struct
import time
from collections import deque

# ==================== CONFIGURATION ====================
SHOW_WINDOW = True      # IMPORTANT: Change to False before putting on the robot to
ANGLE_OFFSET = 0.0      # Adjust if camera is slightly off-center
N_AVG = 7               # Averages 7 frames for stability
RED_RATIO = 3.0         # red flag if red pixels > RED_RATIO x green pixels (camera biases green)
MARKER_SIZE_FT = 2.0 / 12.0  # 2-inch marker
ARDUINO_I2C_ADDR = 0x08 # Arduino's address
ARROW_WINDOW = 9        # ARROWVOTE: frames of color votes kept (marker-seen frames only)
ARROW_MIN_VOTES = 3     # ARROWVOTE: votes a color needs (and it must beat the other color)
GREEN_NEED_FRAC = 0.10  # GREENFIX: green pixels needed, as a fraction of the marker's area (was 0.30)
RED_NEED_FRAC = 0.10    # red pixels needed, as a fraction of the marker's area (unchanged)
GREEN_LO = np.array([35, 40, 35])    # GREENHSV: H, S, V lower bound (was 40, 70, 50)
GREEN_HI = np.array([95, 255, 255])  # GREENHSV: upper bound (hue was 90)
CLEAN_KERNEL = np.ones((3, 3), np.uint8)  # GREENHSV: speckle filter for the masks

# ==================== CALIBRATION ====================
calib = np.load("calibration_data.npz")
mtx = calib["camera_matrix"]
dist = calib["dist_coeffs"]
fx = mtx[0, 0]
cx = mtx[0, 2]

# ==================== COMMUNICATION SETUP ====================
try:
    bus = smbus2.SMBus(1)
    print("I2C Bus connected to Arduino.")
except Exception as e:
    print("I2C Arduino Error (expected if not plugged in):", e)
    bus = None

# ==================== ARUCO SETUP ====================
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

# ==================== LCD SETUP ====================
try:
    import board
    import adafruit_character_lcd.character_lcd_rgb_i2c as character_lcd
    lcd = character_lcd.Character_LCD_RGB_I2C(board.I2C(), 16, 2)
    lcd.color = [0, 100, 0]
    lcd.clear()
    lcd.message = "Searching...\n"
except Exception as e:
    print("LCD Error:", e)
    lcd = None

def update_lcd(line1, line2=""):
    """Formats text to exactly 16 characters to overwrite old data."""
    if lcd:
        text = f"{line1[:16]:<16}\n{line2[:16]:<16}"
        lcd.cursor_position(0, 0)
        lcd.message = text

# ==================== CAMERA SETUP ====================
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# GREENHSV: click the "Frame" window to print the HSV of that pixel
last_frame = None
def print_hsv(event, x, y, flags_, param):
    if event == cv2.EVENT_LBUTTONDOWN and last_frame is not None:
        h, s, v = cv2.cvtColor(last_frame[y:y+1, x:x+1], cv2.COLOR_BGR2HSV)[0, 0]
        print(f"CLICK ({x},{y}): H {h}  S {s}  V {v}")
if SHOW_WINDOW:
    cv2.namedWindow("Frame")
    cv2.setMouseCallback("Frame", print_hsv)
mask_view = None

angle_readings = []
dist_readings = []
misses = 0
arrow_votes = deque(maxlen=ARROW_WINDOW)   # ARROWVOTE: 0 = none, 2 = green, 4 = red

# FIXED: Moved outside the loop so they don't reset to zero every frame
distance_ft = 0.0
angle_deg = 0.0

while True:
    ret, frame = cap.read()
    if not ret:
        continue
    last_frame = frame          # GREENHSV: for the click-to-print-HSV tool

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    flags = 0  # Flags should still reset every frame

    if ids is not None and 0 in ids:
        misses = 0
        flags |= 1  # Beacon Detected (bit 0)

        idx = list(ids.flatten()).index(0)
        c = corners[idx][0]
        u = np.mean(c[:, 0])
        v = np.mean(c[:, 1])

        # Remove lens distortion
        pt = cv2.undistortPoints(np.array([[[u, v]]]), mtx, dist, P=mtx)
        u_clean = pt[0, 0, 0]

        # Calculate angle
        raw_angle = np.degrees(np.arctan((cx - u_clean) / fx))
        angle_readings.append(raw_angle)

        # Calculate distance
        pixel_width = np.linalg.norm(c[0] - c[1])
        raw_dist = (MARKER_SIZE_FT * fx) / pixel_width
        dist_readings.append(raw_dist)

    # Arrow color: only look near the marker (box scales with distance)
        w = pixel_width
        x0 = int(max(u - 3*w, 0)); x1 = int(min(u + 3*w, frame.shape[1]))
        y0 = int(max(v - 1.5*w, 0)); y1 = int(min(v + 1.5*w, frame.shape[0]))
        roi = frame[y0:y1, x0:x1].copy()
        cv2.fillPoly(roi, [np.int32(c - [x0, y0])], (0, 0, 0))   # blank the marker
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask_green = cv2.inRange(hsv, GREEN_LO, GREEN_HI)   # GREENHSV: wider range
        # Red range widened (saturation 80+, brightness 50+): this camera washes red out
        mask_red = cv2.bitwise_or(
            cv2.inRange(hsv, np.array([0, 80, 50]), np.array([10, 255, 255])),
            cv2.inRange(hsv, np.array([160, 80, 50]), np.array([180, 255, 255])))
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, CLEAN_KERNEL)  # GREENHSV
        mask_red = cv2.morphologyEx(mask_red, cv2.MORPH_OPEN, CLEAN_KERNEL)      # GREENHSV
        mask_view = mask_green                                                  # GREENHSV
        green_pixels = cv2.countNonZero(mask_green)
        red_pixels = cv2.countNonZero(mask_red)
        need = GREEN_NEED_FRAC * w * w      # GREENFIX: green needs ~10% of a marker's area (was 30%)
        red_need = RED_NEED_FRAC * w * w    # red needs ~10%: the camera under-reads red
        print(f"green {green_pixels}  red {red_pixels}  need {need:.0f}  red_need {red_need:.0f}")
        # The camera is biased toward green: there is almost always a little green
        # in view (25-50 px). So check RED FIRST and only ask that red clearly beats
        # green (RED_RATIO times as many pixels), not that green is zero.
        # ARROWVOTE: this frame's color is only a VOTE, not the flag
        vote = 0
        if red_pixels > red_need and red_pixels > RED_RATIO * green_pixels:
            vote = 4                # Right (red)
        elif green_pixels > need and green_pixels > 2 * red_pixels:
            vote = 2                # Left (green)
        arrow_votes.append(vote)
        n_red = sum(1 for x in arrow_votes if x == 4)
        n_green = sum(1 for x in arrow_votes if x == 2)
        if n_red >= ARROW_MIN_VOTES and n_red > n_green:
            flags |= 4              # Right (red), steady
        elif n_green >= ARROW_MIN_VOTES and n_green > n_red:
            flags |= 2              # Left (green), steady
        if len(angle_readings) >= N_AVG:
            angle_deg = float(np.median(angle_readings)) + ANGLE_OFFSET
            distance_ft = float(np.median(dist_readings))
            angle_readings.clear()
            dist_readings.clear()

            update_lcd(f"Dist: {distance_ft:.2f} ft", f"Ang: {angle_deg:+.2f} deg")

    else:
        angle_readings.clear()
        dist_readings.clear()
        arrow_votes.clear()         # ARROWVOTE: marker lost, start over on the next one
        misses += 1
        if misses > 15:
            update_lcd("Searching...", "No marker")

    # Terminal output for desk testing
    votes_txt = "".join({0: ".", 2: "G", 4: "R"}[x] for x in arrow_votes)   # ARROWVOTE
    print(f"Flag: {flags} | votes [{votes_txt:<{ARROW_WINDOW}}] | Dist: {distance_ft:.2f} ft | Ang: {angle_deg:.2f} deg")

    # Send to Arduino
    if bus:
        try:
            packed_data = struct.pack('<Bff', flags, distance_ft, angle_deg)
            bus.write_i2c_block_data(ARDUINO_I2C_ADDR, 0, list(packed_data))
        except Exception:
            pass

    if SHOW_WINDOW:
        cv2.imshow("Frame", frame)
        if mask_view is not None:
            cv2.imshow("Green mask", mask_view)   # GREENHSV: white = counted as green
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

cap.release()
if SHOW_WINDOW:
    cv2.destroyAllWindows()
if lcd:
    lcd.color = [0, 0, 0]
    lcd.clear()
