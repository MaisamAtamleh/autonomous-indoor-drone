# ============================================================
# search_target.py  -  SEARCH: "is the thing I typed in the house, and WHERE is it on the map?"
#
# During the flight (a background thread, started by the mission):
#   every picture door_watch.py looked at (det_merged.txt) is matched with the drone's pose AT THAT PICTURE
#   (door_frame.txt: seq, map id, camera x,y,z, camera forward vector, fx, cx) and EVERY box is saved to
#   Release\search_sightings.csv  -> you can also search for other things AFTER the flight.
# At the end of the mission (report):
#   1) the sightings of the word you typed (synonyms too: sofa = couch, tv = television ...)
#   2) FOUND only if seen in at least SEARCH_MIN_SEEN pictures with score >= SEARCH_MIN_SCORE
#      (one picture = maybe a YOLO mistake)
#   3) WHERE: for each sighting, a ray from the camera toward the box (top-down, x-z). The SLAM map points
#      (map_snapshot.txt) along that ray inside the box = the thing; the NEAR ones (25th percentile) are the
#      thing itself, not the wall behind it. All sightings together -> the MEDIAN point = its place.
#      No map points on the rays -> the rays are crossed (least squares) instead.
#   4) a top-down picture: map points (grey), the drone path (blue), the rays (thin), the thing (RED)
#      -> Release\search_<word>.png  + the numbers printed.
#
# Also on its own, AFTER a flight (any mission - also drone 1, if the recorder ran):
#   python search_target.py chair                       (uses the files in Release)
#   python search_target.py --record                    (only RECORD sightings; run it in a 2nd terminal during
#                                                        a flight of a mission that does not record by itself)
# ============================================================
import csv
import math
import os
import sys
import threading
import time

# Release folder of ORB_SLAM3 (where the SLAM program runs). Found automatically:
#   1) SLAM_RELEASE_DIR if set, 2) ..\ORB_SLAM3\build_vs2022\Release next to this folder (GitHub layout),
#   3) %USERPROFILE%\ORB_SLAM3\build_vs2022\Release.
_SLAM_CANDS = [os.environ.get("SLAM_RELEASE_DIR", ""),
               os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ORB_SLAM3", "build_vs2022", "Release"),
               os.path.expanduser(os.path.join("~", "ORB_SLAM3", "build_vs2022", "Release"))]
RELEASE = os.path.normpath(next((p for p in _SLAM_CANDS if p and os.path.isdir(p)), _SLAM_CANDS[1]))
FRAME_META = os.path.join(RELEASE, "door_frame.txt")
MERGED = os.path.join(RELEASE, "det_merged.txt")
DW_STATUS = os.path.join(RELEASE, "door_status.txt")
SNAP = os.path.join(RELEASE, "map_snapshot.txt")
SNAP_FINAL = os.path.join(RELEASE, "map_snapshot_final.txt")
SIGHTINGS = os.path.join(RELEASE, "search_sightings.csv")

SEARCH_MIN_SEEN = 3        # FOUND = seen in at least this many pictures ...
SEARCH_MIN_SCORE = 0.35    # ... with at least this score
NEAR_PCT = 0.25            # the near part of the map points inside the box = the thing (not the wall behind)
MIN_HALF_DEG = 2.0         # the box window around the ray is at least +-2 deg
SIGN_RIGHT = 1             # +1: a box on the RIGHT of the picture = right of the camera (ORB: x right, y down)

SYNONYMS = {
    "sofa": ("sofa", "couch"), "couch": ("couch", "sofa"),
    "tv": ("tv", "television", "monitor", "tvmonitor"), "television": ("tv", "television", "monitor"),
    "table": ("table", "dining table", "desk"), "dining table": ("dining table", "table"),
    "closet": ("closet", "wardrobe", "cabinet"), "wardrobe": ("wardrobe", "closet", "cabinet"),
    "fridge": ("fridge", "refrigerator"), "refrigerator": ("refrigerator", "fridge"),
    "plant": ("plant", "potted plant"), "laptop": ("laptop", "computer", "notebook"),
    "person": ("person", "people", "man", "woman"), "bottle": ("bottle",), "cup": ("cup", "mug"),
}


def _line(path):
    try:
        with open(path) as f:
            return f.readline().strip()
    except OSError:
        return ""


def words_for(word):
    w = word.strip().lower()
    return SYNONYMS.get(w, (w,))


def matches(word, label):
    label = label.strip().lower()
    import difflib                                       # "teady bear" -> teddy bear (small typos are OK)
    if difflib.SequenceMatcher(None, word.strip().lower(), label).ratio() >= 0.8:
        return True
    return any(s == label or s in label.split() or label in (s,) for s in words_for(word)) or \
        word.strip().lower() in label


# ------------------------------------------------------------ recording (during the flight)
class Recorder(threading.Thread):
    """Saves every box door_watch.py sees, together with the drone pose of THAT picture."""

    def __init__(self, word=None, path=None):
        super().__init__(daemon=True)
        self.word, self.path = word, path or SIGHTINGS
        self.poses = {}            # door_frame seq -> pose dict (kept for the last ~200 pictures)
        self.done_seq = set()
        self.rows = []
        self.hits = 0
        self.stop_flag = False

    def _read_pose(self):
        p = _line(FRAME_META).split(",")
        try:
            seq = int(p[0])
            if int(p[3]) != 1:
                return
            self.poses[seq] = dict(t=float(p[1]), map=int(p[5]), x=float(p[6]), y=float(p[7]), z=float(p[8]),
                                   fx_v=float(p[10]), fz_v=float(p[12]), fx=float(p[16]), cx=float(p[17]))
            if len(self.poses) > 200:
                for k in sorted(self.poses)[:50]:
                    del self.poses[k]
        except (ValueError, IndexError):
            pass

    def _read_boxes(self, out):
        m = _line(MERGED)
        try:
            mseq, body = m.split(";", 1)
            seq = int(mseq)
        except ValueError:
            return
        if seq in self.done_seq:
            return
        pose = self.poses.get(seq)
        if pose is None:                                 # seq numbers differ -> match by the picture TIME
            st = _line(DW_STATUS).split(",")             # door_status.txt: seq, time of the picture, ...
            try:
                if int(st[0]) != seq:
                    return
                t_pic = float(st[1])
            except (ValueError, IndexError):
                return
            best = min(self.poses.values(), key=lambda q: abs(q["t"] - t_pic), default=None)
            if best is None or abs(best["t"] - t_pic) > 0.6:
                return
            pose = best
        self.done_seq.add(seq)
        for b in body.split("|"):
            f = b.split(",")
            if len(f) < 7:
                continue
            try:
                label, score, x1, x2 = f[0].strip().lower(), float(f[1]), float(f[3]), float(f[5])
            except ValueError:
                continue
            ang = math.degrees(math.atan((0.5 * (x1 + x2) - pose["cx"]) / pose["fx"]))
            half = abs(math.degrees(math.atan((x2 - pose["cx"]) / pose["fx"]) -
                                    math.atan((x1 - pose["cx"]) / pose["fx"]))) / 2.0
            row = dict(t=f"{pose['t']:.2f}", seq=seq, map=pose["map"], cam_x=f"{pose['x']:.5f}",
                       cam_y=f"{pose['y']:.5f}", cam_z=f"{pose['z']:.5f}", fwd_x=f"{pose['fx_v']:.4f}",
                       fwd_z=f"{pose['fz_v']:.4f}", label=label, score=f"{score:.3f}", ang=f"{ang:.2f}",
                       half=f"{half:.2f}")
            self.rows.append(row)
            if out:
                out.writerow(row); self.out_f.flush()
            if self.word and matches(self.word, label) and score >= SEARCH_MIN_SCORE:
                self.hits += 1
                if self.hits == SEARCH_MIN_SEEN:
                    print(f"\n  *** SEARCH: '{self.word}' seen {self.hits} times ({label}) - FOUND during the flight ***")

    def run(self):
        try:
            self.out_f = open(self.path, "w", newline="")
            out = csv.DictWriter(self.out_f, fieldnames=["t", "seq", "map", "cam_x", "cam_y", "cam_z", "fwd_x", "fwd_z",
                                                    "label", "score", "ang", "half"])
            out.writeheader()
        except OSError:
            out = None
        while not self.stop_flag:
            self._read_pose()
            self._read_boxes(out)
            time.sleep(0.1)
        if out:
            self.out_f.close()


def start_recording(word=None, path=None):
    r = Recorder(word, path)
    r.start()
    print(f"  SEARCH: recording everything YOLO sees + the drone pose -> {r.path}"
          + (f"   (looking for '{word}')" if word else ""))
    return r


# ------------------------------------------------------------ the map
def load_snapshot():
    path = SNAP_FINAL if (os.path.exists(SNAP_FINAL) and
                          (not os.path.exists(SNAP) or os.path.getmtime(SNAP_FINAL) >= os.path.getmtime(SNAP))) else SNAP
    pts, kfs, map_id = [], [], None
    try:
        with open(path) as f:
            for ln in f:
                p = ln.strip().split(",")
                if p[0] == "M":
                    map_id = int(p[3])
                elif p[0] == "K":
                    kfs.append((int(p[1]), float(p[2]), float(p[3]), float(p[4])))
                elif p[0] == "P":
                    pts.append((float(p[2]), float(p[3]), float(p[4])))
    except (OSError, ValueError, IndexError):
        pass
    kfs = [k[1:] for k in sorted(kfs)]                   # keyframe order (by id) = the drone path
    return pts, kfs, map_id, path


def load_sightings(path=None):
    path = path or SIGHTINGS
    rows = []
    try:
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                try:
                    rows.append(dict(map=int(r["map"]), x=float(r["cam_x"]), z=float(r["cam_z"]),
                                     fwx=float(r["fwd_x"]), fwz=float(r["fwd_z"]), label=r["label"],
                                     score=float(r["score"]), ang=float(r["ang"]), half=float(r["half"])))
                except (KeyError, ValueError):
                    pass
    except OSError:
        pass
    return rows


def ray_dir(s):
    """top-down (x, z) direction from the camera toward the middle of the box"""
    n = math.hypot(s["fwx"], s["fwz"]) or 1.0
    fx, fz = s["fwx"] / n, s["fwz"] / n
    rx, rz = fz, -fx                                     # right of the camera (y down): y x f
    a = math.radians(s["ang"]) * SIGN_RIGHT
    return math.cos(a) * fx + math.sin(a) * rx, math.cos(a) * fz + math.sin(a) * rz


def estimate(sightings, pts):
    """one (x, z) per sighting from the map points inside its box, then the median of all"""
    ests = []
    for s in sightings:
        dx, dz = ray_dir(s)
        bear = math.atan2(dx, dz)
        win = math.radians(max(MIN_HALF_DEG, 0.6 * s["half"]))
        dists = []
        for (px, _py, pz) in pts:
            vx, vz = px - s["x"], pz - s["z"]
            d = math.hypot(vx, vz)
            if d < 1e-6 or vx * dx + vz * dz <= 0:
                continue
            da = (math.atan2(vx, vz) - bear + math.pi) % (2 * math.pi) - math.pi
            if abs(da) <= win:
                dists.append(d)
        if len(dists) >= 3:
            dists.sort()
            d = dists[int(NEAR_PCT * (len(dists) - 1))]
            ests.append((s["x"] + dx * d, s["z"] + dz * d))
    if ests:
        xs = sorted(e[0] for e in ests); zs = sorted(e[1] for e in ests)
        return (xs[len(xs) // 2], zs[len(zs) // 2]), ests, "map points in the box"
    # no map points on the rays -> cross the rays (least squares)
    if len(sightings) >= 2:
        a11 = a12 = a22 = b1 = b2 = 0.0
        for s in sightings:
            dx, dz = ray_dir(s)
            # (I - d d^T) p = (I - d d^T) c
            m11, m12, m22 = 1 - dx * dx, -dx * dz, 1 - dz * dz
            a11 += m11; a12 += m12; a22 += m22
            b1 += m11 * s["x"] + m12 * s["z"]; b2 += m12 * s["x"] + m22 * s["z"]
        det = a11 * a22 - a12 * a12
        if abs(det) > 1e-9:
            return ((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det), [], "rays crossed"
    return None, [], "not enough data"



# ------------------------------------------------------------ a clean map picture
MAP_CLEAN = True          # False = draw every map point (the old picture)
MAP_NEAR_PATH = 2.0       # keep points at most this many "path sizes" from the drone path (top view)
MAP_HEIGHT = 0.8          # keep points within this many "path sizes" above/below the flight height
MAP_MARGIN = 0.8          # the picture shows at most this many 'path sizes' around the path (zoom in)
MAP_MIN_NEIGH = 2         # keep points that have this many points in the same small cell (no lonely points)


def clean_points(pts, kfs):
    """Removes the far WRONG points (bad distance from one camera), the floor/ceiling far from the flight
    height and lonely points. Sizes are relative to the drone path (SLAM units change every run)."""
    if not MAP_CLEAN or not pts or len(kfs) < 5:
        return pts
    try:
        import numpy as np
    except ImportError:
        return pts
    P = np.asarray(pts, float)
    K = np.asarray(kfs, float)[:, :3]
    if len(K) > 400:
        K = K[np.linspace(0, len(K) - 1, 400).astype(int)]
    size = max(np.ptp(K[:, 0]), np.ptp(K[:, 2]), 1e-3)          # how big the flight is, in SLAM units
    d = np.full(len(P), np.inf)
    for i in range(0, len(P), 2000):                                # top-view distance to the nearest path point
        a = P[i:i + 2000]
        dd = (a[:, None, 0] - K[None, :, 0]) ** 2 + (a[:, None, 2] - K[None, :, 2]) ** 2
        d[i:i + 2000] = np.sqrt(dd.min(axis=1))
    keep = (d <= MAP_NEAR_PATH * size) & (np.abs(P[:, 1] - np.median(K[:, 1])) <= MAP_HEIGHT * size)
    Q = P[keep]
    if MAP_MIN_NEIGH > 1 and len(Q):
        cell = size / 30.0
        key = np.floor(Q[:, 0] / cell).astype(np.int64) * 1000003 + np.floor(Q[:, 2] / cell).astype(np.int64)
        _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
        Q = Q[cnt[inv] >= MAP_MIN_NEIGH]
    if len(Q) < 0.3 * len(P):                                       # cleaned too much -> keep the old picture
        return pts
    print(f"  (map picture: {len(P) - len(Q)} far / lonely points left out of {len(P)})")
    return [tuple(q) for q in Q]


# ------------------------------------------------------------ the picture
def draw(word, pts, kfs, sightings, place, ests, out_png):
    try:
        import cv2
        import numpy as np
    except ImportError:
        print("  (no OpenCV / numpy - no picture, only the numbers)"); return None
    pts = clean_points(pts, kfs)          # drop the far wrong points -> the map fills the picture
    if MAP_CLEAN and pts:                 # the same clean points as a .ply (MeshLab / CloudCompare)
        try:
            ply = os.path.join(os.path.dirname(out_png), "map_points_clean.ply")
            with open(ply, "w") as f:
                f.write(f"ply\nformat ascii 1.0\nelement vertex {len(pts)}\nproperty float x\n"
                        "property float y\nproperty float z\nend_header\n")
                for q in pts:
                    f.write(f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f}\n")
            print(f"  clean map (far wrong points out): {ply}")
        except OSError:
            pass
    xs = [p[0] for p in pts] + [k[0] for k in kfs] + ([place[0]] if place else [])
    zs = [p[2] for p in pts] + [k[2] for k in kfs] + ([place[1]] if place else [])
    if not xs:
        return None
    xs_s, zs_s = sorted(xs), sorted(zs)
    lo_x, hi_x = xs_s[int(0.01 * (len(xs_s) - 1))], xs_s[int(0.99 * (len(xs_s) - 1))]
    lo_z, hi_z = zs_s[int(0.01 * (len(zs_s) - 1))], zs_s[int(0.99 * (len(zs_s) - 1))]
    if kfs and MAP_CLEAN and MAP_MARGIN:  # zoom in = at most MAP_MARGIN path sizes around the path
        kx, kz = [k[0] for k in kfs], [k[2] for k in kfs]
        size = max(max(kx) - min(kx), max(kz) - min(kz), 1e-3)
        lo_x, hi_x = max(lo_x, min(kx) - MAP_MARGIN * size), min(hi_x, max(kx) + MAP_MARGIN * size)
        lo_z, hi_z = max(lo_z, min(kz) - MAP_MARGIN * size), min(hi_z, max(kz) + MAP_MARGIN * size)
    if kfs:                               # the whole drone path is always inside the picture
        lo_x, hi_x = min(lo_x, min(k[0] for k in kfs)), max(hi_x, max(k[0] for k in kfs))
        lo_z, hi_z = min(lo_z, min(k[2] for k in kfs)), max(hi_z, max(k[2] for k in kfs))
    if place:
        lo_x, hi_x = min(lo_x, place[0]), max(hi_x, place[0])
        lo_z, hi_z = min(lo_z, place[1]), max(hi_z, place[1])
    W = H = 900; pad = 60
    sc = (min(W, H) - 2 * pad) / max(hi_x - lo_x, hi_z - lo_z, 1e-6)
    img = np.full((H + 60, W, 3), 255, np.uint8)

    def P(x, z):
        return int(pad + (x - lo_x) * sc), int(H - pad - (z - lo_z) * sc)
    for (x, _y, z) in pts:
        cv2.circle(img, P(x, z), 1, (170, 170, 170), -1)
    for i in range(1, len(kfs)):
        cv2.line(img, P(kfs[i - 1][0], kfs[i - 1][2]), P(kfs[i][0], kfs[i][2]), (200, 120, 40), 1)
    if kfs:
        cv2.circle(img, P(kfs[0][0], kfs[0][2]), 6, (200, 120, 40), 2)
        cv2.putText(img, "start", P(kfs[0][0], kfs[0][2]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 120, 40), 1)
    L = 0.25 * max(hi_x - lo_x, hi_z - lo_z)
    for s in sightings:
        dx, dz = ray_dir(s)
        cv2.line(img, P(s["x"], s["z"]), P(s["x"] + dx * L, s["z"] + dz * L), (120, 200, 255), 1)
    for e in ests:
        cv2.circle(img, P(*e), 3, (60, 60, 230), -1)
    if place:
        cv2.circle(img, P(*place), 14, (0, 0, 255), 3)
        cv2.drawMarker(img, P(*place), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(img, word.upper(), (P(*place)[0] + 16, P(*place)[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 0, 255), 2)
    txt = (f"SEARCH '{word}': " + (f"FOUND at x={place[0]:.2f} z={place[1]:.2f}" if place else "NOT FOUND") +
           f"   ({len(sightings)} sightings)   grey = map, blue = drone path, red = {word}")
    cv2.putText(img, txt, (10, H + 35), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite(out_png, img)
    return out_png


# ------------------------------------------------------------ the report (end of the mission)
def report(word, rec=None, open_picture=True, sightings=None, tag=""):
    """FOUND? + where. Returns (x, z) on the map, or None. tag goes into the picture name (_drone1 ...)."""
    if rec is not None:
        rec.stop_flag = True
        time.sleep(0.3)
        sightings = sightings or rec.path
    print(f"\n=== SEARCH{(' ' + tag.strip('_').upper()) if tag else ''}: '{word}' ===")
    sightings_all = load_sightings(sightings)
    pts, kfs, map_id, snap_path = load_snapshot()
    if not sightings_all:
        print(f"  no sightings saved ({sightings or SIGHTINGS}) - was the recorder running?"); return None
    hits = [s for s in sightings_all if matches(word, s["label"]) and s["score"] >= SEARCH_MIN_SCORE]
    if map_id is not None:
        other = [s for s in hits if s["map"] != map_id]
        hits = [s for s in hits if s["map"] == map_id]
        if other:
            print(f"  ({len(other)} sightings were in an OLD SLAM map (tracking was lost) - not used for the place)")
    labels = sorted({s["label"] for s in hits})
    print(f"  seen in {len(hits)} pictures (score >= {SEARCH_MIN_SCORE})" + (f" as: {', '.join(labels)}" if labels else ""))
    if len(hits) < SEARCH_MIN_SEEN:
        seen_labels = {}
        for s in sightings_all:
            seen_labels[s["label"]] = seen_labels.get(s["label"], 0) + 1
        top = ", ".join(f"{k} ({v})" for k, v in sorted(seen_labels.items(), key=lambda kv: -kv[1])[:12])
        print(f"  -> NOT FOUND (needs {SEARCH_MIN_SEEN}+ pictures).  Things that WERE seen: {top}")
        place, ests, how = None, [], ""
    else:
        place, ests, how = estimate(hits, pts)
        if place:
            spread = 0.0
            if len(ests) >= 2:
                spread = sorted(math.hypot(e[0] - place[0], e[1] - place[1]) for e in ests)[len(ests) // 2]
            ruler = meters_per_unit(map_id)
            meters = f"  (~{spread * ruler:.2f} m)" if ruler else ""
            print(f"  -> FOUND '{word}' at map x={place[0]:.3f}, z={place[1]:.3f}  ({how}, {len(ests)} estimates, "
                  f"typical spread {spread:.3f} map units{meters})")
            if kfs:
                d0 = math.hypot(place[0] - kfs[0][0], place[1] - kfs[0][2])
                print(f"     distance from the start of the map: {d0:.3f} units"
                      + (f" = ~{d0 * ruler:.1f} m" if ruler else ""))
        else:
            print(f"  -> seen, but the PLACE could not be worked out ({how})")
    safe = "".join(c if c.isalnum() else "_" for c in word.strip().lower())
    png = draw(word, pts, kfs, hits, place, ests, os.path.join(RELEASE, f"search_{safe}{tag}.png"))
    if png:
        print(f"  map picture: {png}   (map: {os.path.basename(snap_path)}, {len(pts)} points)")
        if open_picture and sys.platform.startswith("win"):
            try:
                os.startfile(png)
            except OSError:
                pass
    return place


def meters_per_unit(map_id):
    """the climb ruler of the room-1 circle (climb_ruler.json) - only if it belongs to THIS map"""
    try:
        import json
        with open(os.path.join(RELEASE, "climb_ruler.json")) as f:
            r = json.load(f)
        if int(r.get("map_id", -1)) != int(map_id) or time.time() - float(r.get("t", 0)) > 3 * 3600:
            return None
        d = math.dist(r["p0"], r["p1"])
        return float(r["climb_m"]) / d if d > 1e-6 else None
    except Exception:
        return None


WORD_FILE = os.path.join(RELEASE, "search_word.txt")      # the word of mission 1 -> mission 2 uses it too


def save_word(word):
    try:
        with open(WORD_FILE, "w") as f:
            f.write((word or "") + "\n")
    except OSError:
        pass


def saved_word():
    w = _line(WORD_FILE)
    return w or None


def ask_word(given=None, default=None):
    if given:
        return given.strip()
    hint = f"ENTER = '{default}' (mission 1's word)" if default else "ENTER = nothing"
    try:
        w = input(f"\n>>> What should the drone SEARCH for? (e.g. chair, tv, bed - {hint}): ").strip()
    except EOFError:
        w = ""
    return w or default or None


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("word", nargs="?", help="what to search for (e.g. chair)")
    ap.add_argument("--record", action="store_true", help="only record sightings until Ctrl+C (2nd terminal)")
    a = ap.parse_args()
    if a.record:
        r = start_recording(a.word)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            r.stop_flag = True
            time.sleep(0.3)
            print(f"\nrecording stopped: {len(r.rows)} boxes saved")
            if a.word:
                report(a.word)
    else:
        w = ask_word(a.word)
        if w:
            report(w)
