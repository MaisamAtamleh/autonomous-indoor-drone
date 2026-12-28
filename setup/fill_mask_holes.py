# ============================================================
# fill_mask_holes.py  -  step 29: hide the WHOLE phone buttons from SLAM, not only their outlines.
#
# Why: make_ui_mask.py marks the overlay STROKES (outlines). Filled buttons - the red record
# button, the red "Account not logged in" bar, the grey round buttons - keep their solid colour
# inside the outline. They never move in the picture, so in front of a plain wall SLAM locked onto
# them: in one flight the position stayed EXACTLY the same for ~1 minute while the drone
# kept turning ("turned 262/414" for 35 steps), and 14.8% of the map points sat on the camera.
#
# What it does: every SMALL closed shape in ui_mask.png is filled in (buttons, labels).
# BIG shapes (the joystick circles: the room inside them stays visible to SLAM) are NOT filled.
# The old mask is kept as ui_mask_before_fill.png  (--undo puts it back).
#
#   cd <project folder>\ORB_SLAM3\build_vs2022\Release
#   python ..\..\..\setup\fill_mask_holes.py
#   python ..\..\..\setup\fill_mask_holes.py --undo
# It also writes ui_mask_filled_check.png: green = newly hidden, white = hidden before.
# ============================================================
import argparse, os, shutil, sys
import numpy as np
import cv2

ap = argparse.ArgumentParser()
ap.add_argument("--max-frac", type=float, default=0.02,
                help="fill closed shapes up to this share of the picture (joystick circles are ~6%%)")
ap.add_argument("--undo", action="store_true", help="put the mask from before back")
ap.add_argument("--mask", default="ui_mask.png")
a = ap.parse_args()

if a.undo:
    if not os.path.exists("ui_mask_before_fill.png"):
        sys.exit("no backup (ui_mask_before_fill.png)")
    shutil.copy("ui_mask_before_fill.png", a.mask)
    sys.exit("restored the mask from before filling")

m = cv2.imread(a.mask, cv2.IMREAD_GRAYSCALE)
if m is None:
    sys.exit(f"{a.mask} not found: run this in the Release folder")
if not os.path.exists("ui_mask_before_fill.png"):
    shutil.copy(a.mask, "ui_mask_before_fill.png")
    base = m
else:
    base = cv2.imread("ui_mask_before_fill.png", cv2.IMREAD_GRAYSCALE)   # always start from the original
stroke = base > 127
h, w = stroke.shape
# close small gaps in the outlines first, so a ring with a tiny break still counts as closed
closed = cv2.morphologyEx(stroke.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0
free = (~closed).astype(np.uint8)
n, lab, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=4)
fill = np.zeros_like(stroke)
filled_n = 0
for i in range(1, n):
    x, y, bw, bh, area = stats[i]
    touches_edge = x == 0 or y == 0 or x + bw >= w or y + bh >= h
    if not touches_edge and area <= a.max_frac * h * w:
        fill |= lab == i
        filled_n += 1
new = stroke | closed | fill
cv2.imwrite(a.mask, new.astype(np.uint8) * 255)
chk = np.zeros((h, w, 3), np.uint8)
chk[stroke] = (255, 255, 255)
chk[new & ~stroke] = (0, 200, 0)
cv2.imwrite("ui_mask_filled_check.png", chk)
print(f"filled {filled_n} closed shapes (buttons/labels): hidden {stroke.mean()*100:.1f}% -> {new.mean()*100:.1f}% "
      f"of the video (size unchanged {w}x{h})")
print("check ui_mask_filled_check.png (green = newly hidden). Undo: fill_mask_holes.py --undo")
