# calibrate_sticks.py - where the DJI Fly virtual joysticks are on YOUR phone.
#
# Needed once per phone model (the screen size decides where the sticks are).
# The result is saved to config\phone_sticks.json and drone_control.py uses it.
# Without this file drone_control.py uses the Samsung Galaxy S21 points, scaled to the screen.
#
# How:
#   1. Phone: Settings > Developer options > "Pointer location" = ON
#      (a line at the top of the screen then shows X and Y of your finger).
#   2. DJI Fly: connect the drone, open the flight screen in MANUAL control so the two
#      joysticks are visible. Hold the phone in landscape, as during a flight.
#   3. Run:  python setup\calibrate_sticks.py   and type the numbers it asks for.
#   4. Turn "Pointer location" OFF again.
import json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
import drone_control as dc

OUT = os.path.join(HERE, "..", "config", "phone_sticks.json")


def ask_xy(prompt):
    while True:
        t = input(f"  {prompt}  (type X Y, e.g. 516 708): ").replace(",", " ").split()
        if len(t) == 2 and all(v.isdigit() for v in t):
            return int(t[0]), int(t[1])
        print("    please type two numbers")


def main():
    print("Finding the phone (ADB)...")
    serial = dc.connect()
    w, h = dc.get_screen_size()
    scr = (max(w, h), min(w, h))
    print(f"Phone {serial}, flight screen {scr[0]}x{scr[1]} (landscape)\n")
    print("Touch each point with Pointer location ON and read X / Y at the top of the screen.")
    lc = ask_xy("LEFT stick: CENTER")
    lu = ask_xy("LEFT stick: the TOP of its circle (drag-up end)")
    rc = ask_xy("RIGHT stick: CENTER")
    ru = ask_xy("RIGHT stick: the TOP of its circle (drag-up end)")
    rl = max(40, abs(lc[1] - lu[1]))          # stick radius in pixels
    rr = max(40, abs(rc[1] - ru[1]))
    cfg = {
        "screen": list(scr),
        "phone": serial,
        "LEFT_CENTER": list(lc),
        "L_POINTS": {"up": [lc[0], lc[1] - rl], "down": [lc[0], lc[1] + rl],
                     "yaw_left": [lc[0] - rl, lc[1]], "yaw_right": [lc[0] + rl, lc[1]]},
        "RIGHT_CENTER": list(rc),
        "R_POINTS": {"forward": [rc[0], rc[1] - rr], "backward": [rc[0], rc[1] + rr],
                     "move_left": [rc[0] - rr, rc[1]], "move_right": [rc[0] + rr, rc[1]]},
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump(cfg, f, indent=1)
    print(f"\nSaved {os.path.normpath(OUT)}")
    print("Test it (drone hovering, space around, thumb near LAND):  python python\\drone_control.py")


if __name__ == "__main__":
    main()
