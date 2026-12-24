"""Standalone CanMV script for the R01 green delivery mission (640 x 480).

KEY1 starts the mode selected using KEY2. A new session
clears the lock. Outside missions the LCD and legacy $V preview stay live.
"""
import math
import gc
import os
import time


WIDTH = 640
HEIGHT = 480
# RGB565/LAB measurements: shaded block (L/A/B) around (19,-15,6) to
# (31,-24,21); overhead-lit top surface A[-60..-35], B[23..52].
GREEN = (15, 100, -70, -14, 4, 56)
SEND_MS = 50
# The F407 polls USART3 between software I2C transfers. Space characters
# within a packet so the receiver can drain its single-byte data register.
UART_GAP_US = 360
REACQUIRE_MS = 1500
PRETILT_PIXELS = 2400  # Only used for the lock recovery gate.
DIP_MARGIN_PX = 16
DIP_RECOVERY_MS = 600  # One miss and three confirmations at 150 ms/frame.
# At 2300 us a centred diagonal cube reaches y=137, bottom=420; pressed against
# the push plate under 1800 us escort, bottom can reach y+h=480 and right edge 526.
GUIDE_ROI = (136, 112, 390, 368)
# Calibrated static mouth ROI for the wide-open 1240 us posture on white field.
OPEN_GUIDE_ROI = (110, 112, 435, 368)
SEATED_PIXELS = 6000
TARGET, SEATED, ZONE, INSIDE, WAIT, OPPONENT = 1, 2, 4, 8, 16, 32
ZONE_NEAR, MOUTH_EMPTY, ZONE_CLEAR, DROP_OK = 1024, 2048, 4096, 8192
HAZARD = 16384
ROW_END = 131072
DEEP = 262144
PICK = 4194304
PICK_NEAR = 8388608
CUT_CLEAR = 16777216
WING, OBSTRUCTED = 524288, 1048576
DELIVERY_VIEW_BITS = {"ZONE": 32768, "EMPTY": 65536, "DROP": 98304}
# Material-bay bottom in the 1900 us field replay: 268 at A-50 mm,
# 339-340 at A, and 358 at A+20 mm.
ZONE_FRONT_TRIGGER_Y = 310
# Red-bay calibration at 1900 us. Image coordinates start at zero.
RED_ZONE_GATE_Y = 76
RED_ZONE_GATE_ROWS = 9
RED_ZONE_SPAN = 25
RED_ZONE_CONFIRM = 3
RED_ZONE_FLOOR_MARGIN = 8  # Allow a small LAB/RGB difference at the floor edge.
RED_ZONE_PREVIEW = False  # Enable only in a temporary CanMV IDE test script.
RED_ZONE_RAIL = [(8, 65, -2, 48, -63, -8)]
MULTI = 64
CLUSTER = 128
SCATTER = 2097152
ENTRY = 256


def checksum(body):
    value = 0
    for ch in body:
        value ^= ord(ch)
    return "%02X" % value


def mission_frame(session, seq, result, view=None):
    if view is not None:
        track, dx, dy, pixels, flags, zone_dx = result
        result = (track, dx, dy, pixels, flags | DELIVERY_VIEW_BITS[view], zone_dx)
    body = "M,%d,%d,%d,%d,%d,%d,%d,%d" % ((session, seq) + result)
    return "$%s*%s\n" % (body, checksum(body))


def preview_frame(seq, target, count):
    if target is None:
        body = "V,0,0,0,0,0,%d" % seq
    else:
        dx, dy = offset(target)
        body = "V,1,%d,%d,%d,%d,%d" % (min(2, count), dx, dy, target.pixels(), seq)
    return "$%s*%s\n" % (body, checksum(body))


class CommandReader:
    """Retain split UART commands. Each new '$' resynchronizes the stream."""

    def __init__(self):
        self.pending = ""

    def feed(self, data):
        if not data:
            return []
        commands = []
        for value in data:
            ch = chr(value) if isinstance(value, int) else value
            if ch == "$":
                self.pending = "$"
            elif self.pending:
                if len(self.pending) >= 36 or ch in "\r\n":
                    self.pending = ""
                    continue
                self.pending += ch
                if len(self.pending) < 5 or self.pending[-3] != "*":
                    continue
                body, code = self.pending[1:-3], self.pending[-2:]
                self.pending = ""
                fields = body.split(",")
                if (checksum(body) == code.upper() and len(fields) == 3
                        and fields[0] == "C"
                        and fields[1] in ("DIRECT", "RED", "BLUE", "STOP", "LOOK", "GUIDE", "DEEP", "LEFT", "RIGHT", "EDGE", "MIX", "MID", "TRACK", "FAN", "PAD", "RIM", "TIP", "KEEP", "CUT",
                                          "CHECK", "CHECK_RED", "CHECK_BLUE", "ZONE", "EMPTY", "DROP")
                        and fields[2].isdigit() and len(fields[2]) <= 10):
                    session = int(fields[2])
                    if 0 < session <= 2147483647:
                        commands.append((fields[1], session))
        return commands


def is_candidate(blob, allow_bottom=False):
    x, y, w, h = blob.rect()
    short = min(w, h)
    # Small marks on light-blue packaging can fill 70% of a 5 x 4 box.
    # At 14x14 a real distant cube occupied 68.9--83% over 40 frames.
    fill = 80 if short < 6 else (63 if 10 <= short <= 24 else 70)
    # A rotated cube fills only 54.6% of its bounding rectangle at the claw, and
    # closed 1800 us claws can slightly trim width near the push plate.
    # Keep the stricter filter on specks, strips and off-centre fragments.
    if short >= 48 and (max(w, h) * 10 <= short * 13 or
                        (short >= 120 and max(w, h) * 20 <= short * 29)):
        cx, cy = center((x, y, w, h))
        if abs(blob.cx() - cx) * 5 <= w and abs(blob.cy() - cy) * 5 <= h:
            fill = 49
    bottom_ok = (y + h <= HEIGHT) if (allow_bottom and short >= 140 and blob.pixels() >= 15000) else (y + h < HEIGHT)
    return (short >= 4 and max(w, h) * 10 <= short * 17
            and blob.pixels() * 100 >= w * h * fill
            and x > 0 and y > 0 and x + w < WIDTH and bottom_ok)


def is_cluster(blob):
    x, y, w, h = blob.rect()
    short = min(w, h)
    long_ = max(w, h)
    near = short >= 80 and blob.pixels() >= 15000
    return (short >= 20 and blob.pixels() >= 800 and
            long_ * 10 <= short * 45 and
            blob.pixels() * 100 >= w * h * 35 and
            y > 0 and (near or (x > 0 and x + w < WIDTH and y + h < HEIGHT)) and
            not is_candidate(blob))


def center(box):
    x, y, w, h = box
    return x + w // 2, y + h // 2


def clipped_lock(blob, tracker):
    # Only bridge vertical clipping of an existing close target. A partial
    # image cannot start a lock, certify a seat or contribute to separation.
    if not tracker or not tracker.locked or tracker.looking_up or tracker.expired:
        return False
    x, y, w, h = blob.rect()
    old = tracker.box
    if not old or old[2] < 80 or w < 90 or w > 320 or h < 60 or h * 3 < w:
        return False
    if not (y == 0 or (y + h == HEIGHT and not tracker.guide_view)):
        return False
    return (x > 0 and x + w < WIDTH and w * 10 >= h * 7 and
            abs(x + w // 2 - center(old)[0]) <= min(65, old[2] // 2) and
            blob.pixels() * 100 >= w * h * 49)


def offset(blob):
    # Use the same geometric centre as the lock, not the varying centroid
    # of the lit face. A centred real cube measured cx=325, box centre=321.
    x, y = center(blob.rect())
    return x - WIDTH // 2, y - HEIGHT // 2


def overlaps_mouth(box, mouth_roi):
    x, y, w, h = box
    gx, gy, gw, gh = mouth_roi
    cx, cy = center(box)
    if gx <= cx < gx + gw and gy <= cy < gy + gh:
        return True
    dx = max(0, min(x + w, gx + gw) - max(x, gx))
    dy = max(0, min(y + h, gy + gh) - max(y, gy))
    return 3 * dx * dy >= w * h


def inside_guide_roi(box, mouth_roi=GUIDE_ROI):
    x, y, w, h = box
    gx, gy, gw, gh = mouth_roi
    return x >= gx and y >= gy and x + w <= gx + gw and y + h <= gy + gh


def shopb_face(blob):
    # Raised oval, 36-degree inspection. Only a centered, complete face.
    x, y, w, h = blob.rect()
    return (139 <= w <= 175 and 92 <= h <= 120 and 13*h <= 10*w <= 17*h
            and 375 <= y+h < HEIGHT and abs(x+w//2-WIDTH//2) <= 35
            and 12000 <= blob.pixels() <= 21000 and 100*blob.pixels() >= 80*w*h)


def mouth_size(blob):
    x, y, w, h = blob.rect()
    return shopb_face(blob) or (y > 0 and y + h <= HEIGHT and
            min(w, h) >= 150 and max(w, h) <= 340 and
            20 * max(w, h) <= 29 * min(w, h) and
            y + h >= 370 and 90 <= blob.cx() <= 550 and 245 <= blob.cy() <= 395)


def reaches_mouth(blob, roi):
    # At the 2200 us view the front edge must pass into the lower part
    # of the opening. Judge the chosen face, never the combined green area.
    x, y, w, h = blob.rect()
    gx, gy, gw, gh = roi
    overlap = min(x+w, gx+gw) - max(x,gx)
    return (y > 0 and y+h <= HEIGHT and min(w,h) >= 140 and
            y+h >= max(465, gy+gh*2//3) and overlap*5 >= 4*w and
            abs(x+w//2-WIDTH//2) <= 70 and 2*blob.pixels() >= w*h)


def in_guide(blob, blobs, carrying=False, mouth_roi=GUIDE_ROI, open_guide=False):
    # Normalize by this component's own box. A neighbouring block cannot
    # top up the count. Reject intrusions separately below.
    x, y, width, height = blob.rect()
    dx, dy = offset(blob)
    if open_guide:
        if abs(dx) > 105:
            return False
    elif abs(dx) > 48:
        # Allow the measured right-shifted settled cube envelope without white-claw detection.
        if not (48 < dx <= 72 and 45 <= dy <= 120 and
                33000 <= blob.pixels() <= 60000 and
                blob.pixels() * 100 >= 65 * width * height):
            return False
    if (blob.pixels()*100 < 49*width*height or
            (not carrying and not mouth_size(blob)) or
            blob.pixels() < SEATED_PIXELS
            or not inside_guide_roi(blob.rect(), mouth_roi)):
        return False
    for other in blobs:
        if other is blob:
            continue
        ox, oy, ow, oh = other.rect()
        # Ignore tiny glare/reflection specks on white claws while still blocking real fragments.
        if other.pixels() < 60 or ow * oh < 100:
            continue
        # A bright top face can leave a one-line green edge above its front.
        # Never hide a second substantial component or an offset neighbour.
        if (shopb_face(blob) and (oh <= 3 or (oh == 4 and ow <= other.pixels() <= ow+4)) and other.pixels() <= 160 and
                x <= ox and ox+ow <= x+width and 40 <= y-oy <= 110 and
                ((ow*4 >= width*3 and abs(ox+ow//2 - x-width//2) <= min(10, width//16)) or
                 (oh <= 2 and ow <= other.pixels() <= ow+2))):
            continue
        # Thin reflections along the rail on the target edge.
        if (ow <= 10 and oh <= 26 and other.pixels() <= 100 and
                y <= oy and oy+oh <= y+height and
                min(abs(ox-x), abs(ox-(x+width))) <= 10):
            continue
        if overlaps_mouth(other.rect(), mouth_roi):
            return False
    return True


def acquisition_rank(blob, candidates):
    """Prefer a clear approach over a centred but crowded cube."""
    x, y, w, h = blob.rect()
    blockers = 0
    if min(w, h) >= 16:
        for other in candidates:
            if other is blob:
                continue
            ox, oy, ow, oh = other.rect()
            if min(ow, oh) < 12 or oy + oh < y + h // 3:
                continue
            # Include the space in front of the face and half a cube on
            # either side. A neighbour behind the cube is less important.
            if ox < x + w + w // 2 and ox + ow > x - w // 2:
                blockers += 1
    return (min(w, h) < 16, blockers, abs(blob.cx() - WIDTH // 2), -blob.pixels())


class GreenLock:
    """One identity per session. Never promote a new candidate after lock."""

    def __init__(self, checking=False):
        self.checking = checking
        self.box = None
        self.locked = False
        self.hits = 0
        self.lost_since = None
        self.last_seen = None
        self.expired = False
        self.zone_box = None
        self.zone_misses = 0
        self.cluster_box = None
        self.front_pair = None
        self.front_uncertain = False
        self.neighbours = []
        self.looking_up = False
        self.recovery_rise = 0
        # CHECK starts only after both servos have settled at the guide.
        self.mouth_roi = GUIDE_ROI
        self.edge = False
        self.mixed = False
        self.cutting = False
        self.handoff = None
        self.rim = False
        self.pick_pitch = 0
        self.pick_lock = None
        self.wing = 0
        self.deep = False
        self.guide_view = checking
        self.carrying = False
        self.delivery_view = None
        self.pair_rect = None
        self.pair_ms = None

    def select_view(self, command):
        # Snapshot the last ground edge before the camera leaves 12 degrees.
        # Keep this reference fixed while the gimbal is moving.
        if command == "KEEP":
            if self.pick_pitch == 12 and self.handoff is None:
                self.handoff = self.pick_lock
            return
        if command != "TIP" or self.pick_pitch != 12:
            self.handoff = None
        self.delivery_view = None
        self.edge = command == "EDGE"
        self.wing = -1 if command == "LEFT" else 1 if command == "RIGHT" else 0
        self.deep = False
        self.mixed = 32 if command == "MID" else command == "MIX"
        self.cutting = command == "CUT"
        self.rim = command in ("RIM", "TIP")
        self.pick_pitch = 12 if command in ("FAN","RIM") else 32 if command in ("PAD","TIP") else 0
        self.pick_lock = None
        if command in ("MIX", "MID", "TRACK", "FAN", "PAD", "RIM", "TIP", "KEEP", "CUT"):
            self.guide_view = self.looking_up = False
        else:
            self.set_gaze(command == "LOOK")
            self.deep = command == "DEEP"

    def set_gaze(self, looking_up):
        # Preserve the last trusted near-pitch box during intentional occlusion.
        # zone_pair may use the last rectangle as a continuity check for a
        # clipped right bay, but must measure both floors and divider anew.
        self.deep = False
        self.guide_view = not looking_up
        if looking_up:
            self.carrying = True
            self.pair_rect = None
        if self.looking_up == looking_up:
            if self.lost_since is None:
                self.recovery_rise = 0
            return
        self.looking_up = looking_up
        self.recovery_rise = 0
        if self.locked:
            self.hits = 0
            self.last_seen = self.lost_since = None

    def match(self, candidates, rise=0):
        if not self.box:
            return None
        _, _, w, h = self.box
        cx, cy = center(self.box)
        # Allow for pitch and turning, but reject jumps and sudden merged blobs.
        gate = max(56, min(150, max(w, h) * 3 // 2))
        ratio = 3
        if self.lost_since is not None:
            gate = max(48, min(120, max(w, h) * 5 // 4))
            ratio = 2
        choice = None
        for blob in candidates:
            bx, by, bw, bh = blob.rect()
            bx, by = bx + bw // 2, by + bh // 2
            dx, dy = bx - cx, by - cy
            distance_sq = dx * dx + dy * dy
            # A tiny candidate must not jump across the normal 56 px pan gate.
            limit = gate
            if min(w, h, bw, bh) < 6:
                limit = 8 if self.lost_since is not None else 16
            # During a brief dropout on the first downward slew, the image
            # rises. Only extend vertically, close to the original column.
            projected_sq = dx * dx + (dy + rise) * (dy + rise)
            if distance_sq > limit * limit:
                if (not rise or abs(dx) > DIP_MARGIN_PX or dy < -150 or min(bw, bh) < 24
                        or projected_sq > limit * limit):
                    continue
            clipped = (min(w, bw) >= 80 and
                       (self.box[1] == 0 or self.box[1] + h == HEIGHT or
                        blob.rect()[1] == 0 or blob.rect()[1] + bh == HEIGHT))
            if min(w, bw) * 5 < max(w, bw) * ratio or min(h, bh) * 5 < max(h, bh) * (2 if clipped else ratio):
                continue
            # A previously separate block can move into the gate as the
            # camera pans. Reject a match closer to that block's last position,
            # unless the neighbour is accounted for by another candidate or is
            # clearly a much smaller background block behind our foreground cube.
            for nx, ny, nw, nh in self.neighbours:
                if min(nw, bw) * 5 < max(nw, bw) * 2 or min(nh, bh) * 5 < max(nh, bh) * 2:
                    continue
                if ny < cy and nw * nh * 10 < w * h * 7 and bw * bh * 10 >= w * h * 8:
                    continue
                ox, oy = bx - nx, by - ny
                other_dist_sq = ox * ox + oy * oy
                if any(other is not blob and
                       (center(other.rect())[0] - nx) ** 2 +
                       (center(other.rect())[1] - ny) ** 2 < other_dist_sq
                       for other in candidates):
                    continue
                if (other_dist_sq <= distance_sq or
                        (rise and dy < 0 and ox * ox + (oy + rise) * (oy + rise) <= projected_sq)):
                    break
            else:
                if choice is not None:
                    return None
                choice = blob
        return choice

    def update(self, candidates, now, elapsed, prefer_clear=False):
        if self.looking_up:
            # A visible cube can suggest a dip, but cannot move the near lock.
            return self.match(candidates) if self.locked and not self.expired else None
        reference = self.lost_since if self.lost_since is not None else self.last_seen
        if reference is not None and elapsed(now, reference) > REACQUIRE_MS:
            if self.locked:
                self.expired = True
            else:
                self.box = None
                self.hits = 0
        if self.expired:
            return None
        # Never move the trusted box on tentative hits or extend the expiry.
        # A short projection bridges three-frame reconfirmation while slewing.
        rise = 0
        if (self.lost_since is not None and self.last_seen is not None
                and elapsed(now, self.last_seen) <= DIP_RECOVERY_MS):
            rise = self.recovery_rise
        target = self.match(candidates, rise) if self.box else None
        if target is None:
            self.hits = 0
            self.recovery_rise = min(self.recovery_rise, DIP_MARGIN_PX)
            if self.locked:
                if self.lost_since is None:
                    self.lost_since = now
                return None
            if not candidates:
                self.box = None
                return None
            # Rank once at acquisition. A larger newcomer cannot take this lock.
            if prefer_clear and 1 < len(candidates) <= 20:
                target = min(candidates, key=lambda b: acquisition_rank(b, candidates))
            else:
                target = min(candidates, key=lambda b: (abs(b.cx() - WIDTH // 2), -b.pixels()))
        self.hits += 1
        # Keep the last trusted box fixed during reacquisition. A few stray
        # observations must not walk the gate over to a neighbouring cube.
        if not self.locked or self.hits >= 3:
            self.recovery_rise = (DIP_MARGIN_PX if not self.guide_view
                                  and target.pixels() >= PRETILT_PIXELS else 0)
            self.box = tuple(target.rect())
            self.last_seen = now
            self.neighbours = [
                (center(b.rect())[0], center(b.rect())[1], b.rect()[2], b.rect()[3])
                for b in candidates if b is not target
            ]
        elif rise:
            # Measure from the fixed anchor, never sum tentative displacements.
            shift = center(self.box)[1] - center(target.rect())[1]
            self.recovery_rise = max(DIP_MARGIN_PX, min(100, shift))
        if self.hits < 3:
            return None
        self.locked = True
        self.lost_since = None
        return target


# Blue paint in the field has near-neutral LAB a. Purple rail has positive a.
ZONE_COLORS = {
    "RED": [(12, 94, 24, 110, 9, 110)],
    "BLUE": [(12, 78, -11, 8, -68, -16)],
}
LIGHT_BLUE = (28, 87, -22, 12, -42, -7)


def paint_color(rgb):
    r, g, b = rgb
    if r > g + 25 and r > b + 22:
        return "RED"
    if g >= r + 17 and b >= g + 20 and (b - g) * 100 >= b * 24:
        return "BLUE"
    return None


def red_zone_rough(frame):
    """Combined visible red floor in the upper third, with a steering centre."""
    regions = []
    for blob in frame.find_blobs(ZONE_COLORS["RED"], roi=(0, 0, WIDTH, HEIGHT // 3),
                                 pixels_threshold=500, area_threshold=500):
        x, y, w, h = blob.rect()
        if w < 24 or h < 8:
            continue
        if sum(paint_color(frame.get_pixel(x + w * col // 4, y + h * row // 4)) == "RED"
               for col, row in ((2, 2), (1, 2), (3, 2), (2, 1), (2, 3))) >= 2:
            regions.append((blob.pixels(), x, y, w, h))
    if not regions:
        return None
    _, left, top, w, h = max(regions)
    right, bottom = left + w, top + h
    floor_bottom = bottom
    for _, x, y, width, height in regions:
        if (x <= right + 40 and x + width >= left - 40 and
                min(bottom, y + height) - max(top, y) >= min(h, height) // 3):
            left, right = min(left, x), max(right, x + width)
            floor_bottom = max(floor_bottom, y + height)
    return left, right, floor_bottom


def red_zone_row(get_pixel, left, right, y):
    # Every continuous 25-pixel run contains two samples 12 pixels apart.
    # Confirm all pixels around that pair before accepting the row.
    stride = RED_ZONE_SPAN // 2
    previous_red = False
    for x in range(left, right, stride):
        red = paint_color(get_pixel(x, y)) == "RED"
        if red and previous_red:
            run = 0
            for col in range(max(left, x - 2 * stride + 1), min(right, x + stride + 1)):
                if paint_color(get_pixel(col, y)) == "RED":
                    run += 1
                    if run == RED_ZONE_SPAN:
                        return True
                else:
                    run = 0
        previous_red = red
    return False


def red_zone_gate(frame, floor):
    """Find three neighboring red runs, ending at or below the calibrated row."""
    left, right, floor_bottom = floor
    if floor_bottom + RED_ZONE_FLOOR_MARGIN <= RED_ZONE_GATE_Y:
        return False
    start = RED_ZONE_GATE_Y - 2
    get_pixel = frame.get_pixel
    hits = 0
    for y in range(start, start + RED_ZONE_GATE_ROWS):
        hits = hits + 1 if red_zone_row(get_pixel, left, right, y) else 0
        if hits == 3:
            return True
    return False


def purple_rail(rgb):
    r, g, b = rgb
    return b >= 48 and b >= g + 18 and r + 8 >= g and 2 * r + 12 >= b


def rail_y(line, x):
    (a, y), (b, end) = line
    return y + (end - y) * (x - a) // (b - a)


def rail_line(points):
    if len(points) < 4 or points[-1][0] - points[0][0] < 36:
        return None
    line = points[0], points[-1]
    if 5 * sum(abs(y - rail_y(line, x)) <= 9 for x, y in points) >= 4 * len(points):
        return line
    return None


def rail_slope(line):
    (a, y), (b, end) = line
    return (end - y) * 100 // (b - a)


def red_zone_rail(frame, floor):
    """Find the front edge and, if visible, which side edge meets it."""
    left, right, _ = floor
    start, end = max(0, left - 56), min(WIDTH, right + 56)
    rails = frame.find_blobs(RED_ZONE_RAIL, roi=(start, 0, end - start, 320),
                             pixels_threshold=200, area_threshold=200)
    if not rails:
        return None, None
    x, y, w, h = max(rails, key=lambda blob: blob.pixels()).rect()
    points = []
    for col in range(x + 4, x + w, 12):
        for row in range(y + h - 1, y + 2, -3):
            if purple_rail(frame.get_pixel(col, row)) and purple_rail(frame.get_pixel(col, row - 3)):
                points.append((col, row))
                break
    if not points:
        return None, None
    peak = max(range(len(points)), key=lambda i: points[i][1])
    left_arm = rail_line(points[:peak])
    right_arm = rail_line(points[peak + 2:])
    corner = None
    front = rail_line(points)
    if left_arm and right_arm:
        l, r = rail_slope(left_arm), rail_slope(right_arm)
        if l >= 12 and r <= -12 and min(l, -r) <= 75:
            if l >= -r + 30:
                front, corner = right_arm, "LEFT"
            elif -r >= l + 30:
                front, corner = left_arm, "RIGHT"
    if front is None or abs(rail_slope(front)) > 75:
        return None, None
    (x0, _), (x1, _) = front
    votes = 0
    for n in range(1, 6):
        col = x0 + (x1 - x0) * n // 6
        edge = rail_y(front, col)
        if any(paint_color(frame.get_pixel(col, edge - d)) == "RED"
               for d in (14, 24, 36, 50) if edge >= d):
            votes += 1
    return (front, corner) if votes >= 3 else (None, None)


def red_zone_divider(frame, front):
    """Seek a dark band with red floor on both sides, behind the front rail."""
    (left, _), (right, _) = front
    previous = None
    for depth in (30, 44, 58, 72):
        run = None
        candidate = None
        for x in range(left + 10, right - 10, 2):
            y = rail_y(front, x) - depth
            rgb = frame.get_pixel(x, y) if y >= 0 else (255, 255, 255)
            if max(rgb) <= 110 and max(rgb) - min(rgb) <= 42:
                if run is None:
                    run = x
                continue
            if run is not None and 4 <= x - run <= 52:
                a, b = run - 4, x + 4
                ya, yb = rail_y(front, a) - depth, rail_y(front, b) - depth
                if (min(ya, yb) >= 0 and paint_color(frame.get_pixel(a, ya)) == "RED" and
                        paint_color(frame.get_pixel(b, yb)) == "RED"):
                    if candidate is not None:
                        candidate = None
                        break
                    candidate = (run + x) // 2
            run = None
        if candidate is not None:
            if previous is not None and abs(candidate - previous) <= 20:
                return previous
            previous = candidate
    return None


def red_zone_geometry(frame, floor):
    front, corner = red_zone_rail(frame, floor)
    divider = red_zone_divider(frame, front) if front else None
    divider_side = None
    if divider is not None:
        dx = divider - WIDTH // 2
        divider_side = "LEFT" if dx > 24 else "RIGHT" if dx < -24 else "CENTER"
    side = divider_side or corner
    if corner and divider_side and corner != divider_side:
        side = None
    return front, divider, corner, side


class RedZoneSearch:
    """Visual-only coarse-to-geometry transition at the calibrated 1900 us."""
    def __init__(self):
        self.hits = 0
        self.precise = False

    def update(self, frame):
        floor = red_zone_rough(frame)
        if floor is None:
            self.hits = 0
            return None, None, None, None, None
        dx = (floor[0] + floor[1]) // 2 - WIDTH // 2
        if not self.precise:
            self.hits = self.hits + 1 if red_zone_gate(frame, floor) else 0
            self.precise = self.hits >= RED_ZONE_CONFIRM
        if not self.precise:
            return dx, None, None, None, None
        front, divider, corner, side = red_zone_geometry(frame, floor)
        return dx, front, divider, corner, side


def zone_floor(frame, team, x, y):
    return paint_color(frame.get_pixel(x, y)) == team


def on_safe_floor(frame, blob):
    x, y, w, h = blob.rect()
    margin = max(2, min(w, h) // 10)
    painted = total = 0
    for n in (1, 2, 3, 4, 5):
        col, row = x + w * n // 6, y + h * n // 6
        for px, py in ((col, y - margin), (col, y + h - 1 + margin),
                       (x - margin, row), (x + w - 1 + margin, row)):
            if 0 <= px < WIDTH and 0 <= py < HEIGHT:
                total += 1
                if paint_color(frame.get_pixel(px, py)):
                    painted += 1
    return painted * 2 > total


def ground_mm(u, bottom, pitch):
    # Nominal ShopB pinhole and eccentric pivot. Use only a visible ground edge.
    if bottom >= HEIGHT - 1 or bottom < 0:
        return None
    a = pitch * math.pi / 180
    s, c = math.sin(a), math.cos(a)
    t = (bottom - 240) / 560
    if s + t*c <= 0.05:
        return None
    scale = (102 - 6.06*s + 53.97*c) / (s + t*c)
    return ((u-320)*scale/560, -51 + 6.06*c + 53.97*s + (c-t*s)*scale)


def floor_edge(frame, x, y, w, h):
    if w >= 100 and w >= 2*h:
        return True
    stripes = 0
    for i in range(1, 6):
        for row in range(max(y,y+h-8), min(HEIGHT,y+h+36), 3):
            r,g,b = frame.get_pixel(x+w*i//6,row)
            if b >= g+22 and r >= g-5 and 2*r >= b:
                stripes += 1
                break
    return stripes >= 2


def joined_row_end(frame, blob):
    # Resolve a merged triple only when both gaps are visible in several rows.
    x,y,w,h = blob.rect()
    if not (142 <= w <= 161 and 49 <= h <= 62 and 300 <= y+h <= 318
            and abs(x+w//2-320) < 21 and 6*w*h <= 10*blob.pixels()):
        return None
    for u in (x+w//3,x+2*w//3):
        seams = 0
        for v in range(y+8,y+h-3,5):
            for col in range(u-3,u+4):
                r,g,b = frame.get_pixel(col,v)
                if g-r < 50 and g-b < 75:
                    seams += 1
                    break
        if seams < 5:
            return None
    return x+5*w//6-320, y+h//2-240, blob.pixels()//3


def row_endpoint(target, candidates):
    # Only propose a manoeuvre at the home view. F407 verifies its PWM.
    if len(candidates) not in (2,3) or target not in candidates:
        return False
    row = sorted(candidates, key=lambda b: b.rect()[0])
    if target not in (row[0],row[-1]):
        return False
    side = 1 if target is row[-1] else -1
    if not 16 <= side*offset(target)[0] <= 80:
        return False
    prev = None
    for b in row:
        x,y,w,h = b.rect()
        edge = ground_mm(x+w//2, y+h, 12)
        if (edge is None or not 345 <= edge[1] <= 425 or not 35 <= w <= 66
                or not 35 <= h <= 70 or b.pixels()*10 < w*h*6):
            return False
        if prev and (abs(edge[1]-prev[1]) > 25 or not 30 <= edge[0]-prev[0] <= 65):
            return False
        prev = edge
    return True


def opponent_close(frame, team):
    other = "BLUE" if team == "RED" else "RED"
    panels = []
    for region in frame.find_blobs(ZONE_COLORS[other], pixels_threshold=4500, area_threshold=4500):
        x, y, w, h = region.rect()
        if (w >= 175 and h >= 24 and w >= 2*h and floor_edge(frame,x,y,w,h)
                and paint_color(frame.get_pixel(x+w//2,y+h//2)) == other):
            for u,v,a,b in panels:
                if abs(y+h-v-b) <= 25 and min(abs(x-u-a),abs(u-x-w)) <= 64:
                    return True
            panels.append((x,y,w,h))
        if (y + h > 340 and region.pixels() >= 4500
                and floor_edge(frame,x,y,w,h)
                and any(paint_color(frame.get_pixel(x + w * i // 4, y + h * j // 4)) == other
                        for i, j in ((2, 2), (1, 2), (3, 2), (2, 1), (2, 3)))):
            return True
    return False


def corner_hint(frame):
    # Cyan remains a veto on forward travel. Only suggest turning outwards.
    for b in frame.find_blobs([LIGHT_BLUE], roi=(48,112,544,368),
                              pixels_threshold=800, area_threshold=1200):
        x,y,w,h = b.rect()
        if not (52<=w<=95 and 68<=h<=114 and 370<=y+h<=430):
            continue
        for side,edge in ((-1,x),(1,x+w)):
            pt = ground_mm(edge,y+h,12)
            if not pt or not 8 <= -side*pt[0] <= 30 or not 200 <= pt[1] <= 310:
                continue
            votes = 0
            for i in (1,2,3):
                r,g,bl = frame.get_pixel(edge+side*w*i//4,y+h//2)
                if r>g+45 and g>bl+30:
                    votes += 1
            r,g,bl = frame.get_pixel(edge-side*w//3,y-h//3)
            if votes==3 and g>r+55 and g>bl+55:
                return side,int(round(pt[1]))
    return 0,0


def hazard_close(frame, pitch=None):
    # Light-blue blocks are less saturated than the blue floor at the same lighting.
    # Inspect the forward corridor, including both sides of the open guides.
    for blob in frame.find_blobs([LIGHT_BLUE], roi=(48, 112, 544, 368),
                                 pixels_threshold=800, area_threshold=1200):
        x, y, w, h = blob.rect()
        if min(w, h) < 22 or max(w, h) > 3 * min(w, h) or y + h < 230:
            continue
        if pitch == 0:
            if max(x-320, 320-x-w)*40 > 85*w or y+h < 310:
                continue
        elif pitch is not None:
            edge = ground_mm(max(x,min(320,x+w)), y+h, pitch)
            if edge and abs(edge[0]) > 85:
                continue
        votes = 0
        for j in (1, 2, 3):
            for i in (1, 2, 3, 4, 5):
                r, g, b = frame.get_pixel(x + w * i // 6, y + h * j // 4)
                if g >= r + 22 and b >= g + 12 and (b - g) * 100 <= b * 23:
                    votes += 1
                    if votes >= 3:
                        return True
    return False


def zone_pair(frame, team, left, right, previous, released):
    x, y, w, h = left
    u, v, a, b = right
    if u <= x or min(w, a) < 24 or 5 * min(h, b) < 3 * max(h, b):
        return False
    clipped = x <= 1 or u + a >= WIDTH - 1
    if clipped:
        if previous is None and not released:
            return False
        if previous is not None:
            px, py, pw, ph = previous
            if (abs(x - px) > max(40, pw // 4) or abs(y - py) > 40 or
                    abs(w - pw) * 4 > pw or abs(h - ph) * 5 > 2 * ph):
                return False
    elif 4 * min(w, a) < 3 * max(w, a):
        return False
    top, bottom = max(y, v), min(y + h, v + b)
    overlap = 2 if clipped and previous is not None and not released else 3
    if 5 * (bottom - top) < overlap * min(h, b):
        return False
    # The divider is slanted in perspective, so the two rectangular boxes
    # can overlap in x. Check for paint, divider, paint on each image row.
    margin = max(8, min(32, min(w, a) // 6))
    if clipped and (previous is not None or released):
        # Perspective spreads the near end of the divider beyond the
        # bounding boxes when the right floor is partly out of view.
        margin = max(margin, min(100, w // 4))
    inner_left, inner_right = x + w, u
    if abs(inner_left - inner_right) > min(w, a) + margin:
        return False
    start = max(x + w // 4, min(inner_left, inner_right) - margin)
    end = min(u + 3 * a // 4, max(inner_left, inner_right) + margin)
    divider_rows = 0
    for n in (1, 2, 3):
        row = top + (bottom - top) * n // 4
        painted = False
        dark = 0
        for col in range(start, end + 1, 2):
            rgb = frame.get_pixel(col, row)
            if paint_color(rgb) == team:
                if dark >= 2:
                    divider_rows += 1
                    break
                painted = True
            elif painted and max(rgb) <= 110 and max(rgb) - min(rgb) <= 42:
                dark += 1
            else:
                dark = 0
    if divider_rows < 2:
        return False

    for cx, cy, cw, ch in (left, right):
        depth = max(8, min(28, ch // 7))
        for n in (1, 2):
            col = cx + cw * n // 3
            edge = cy + ch
            count = 0
            for row in range(max(cy, edge - depth), min(HEIGHT, edge + 3 * depth), 2):
                r, g, blue = frame.get_pixel(col, row)
                if blue >= g + 22 and r + 5 >= g and 2 * r >= blue:
                    count += 1
                if count >= 2:
                    break
            if count < 2:
                return False
    return True


def zone_inside(frame, team, left, box, released=False):
    if box is None:
        return False
    x, y, w, h = left
    bx, by, bw, bh = box
    # A 40 mm cube must have a plausible scale relative to the 290 mm bay.
    if not released and not (w <= 16 * bw and 3 * bw <= w and h <= 16 * bh and 4 * bh <= 3 * h):
        return False
    if released and not (16 <= min(bw, bh) and 5 * max(bw, bh) <= 9 * min(bw, bh)):
        return False
    margin = max(2, min(bw, bh) // 8)
    x0, y0 = bx - margin, by - margin
    x1 = bx + bw - 1 + margin
    if x0 <= x or y0 <= y or x1 >= x + w - 1:
        return False
    # Check actual floor around the full box, not only its centroid or the
    # enclosing rectangle of a trapezoid. A predicted box alone cannot pass.
    r, g, b = frame.get_pixel(bx + bw // 2, by + bh // 2)
    if g <= r + 10 or g <= b + 5:
        return False
    # Test the normal ring and, after release, allow a narrow visible strip
    # between the cube and the front rail.
    for bottom_margin in ((margin, 2) if released else (margin,)):
        y1 = by + bh - 1 + bottom_margin
        if y1 >= y + h - 1:
            continue
        for n in range(5):
            col = x0 + (x1 - x0) * n // 4
            row = y0 + (y1 - y0) * n // 4
            if not zone_floor(frame, team, col, y0) or not zone_floor(frame, team, col, y1):
                break
            if not zone_floor(frame, team, x0, row) or not zone_floor(frame, team, x1, row):
                break
        else:
            return True
    if released and by + bh <= y + h + 2:
        # Cube settled right behind the purple front rail with no visible red/blue bottom strip.
        y_side_end = min(y + h - 1, by + bh - 1)
        top_ok = left_ok = right_ok = 0
        for n in range(5):
            col = x0 + (x1 - x0) * n // 4
            row = y0 + (y_side_end - y0) * n // 4
            if zone_floor(frame, team, col, y0):
                top_ok += 1
            if zone_floor(frame, team, x0, row):
                left_ok += 1
            if zone_floor(frame, team, x1, row):
                right_ok += 1
        if top_ok == 5 and left_ok >= 4 and right_ok >= 4:
            rail_cols = 0
            for n in (1, 2, 3):
                col = bx + bw * n // 4
                for row in range(min(HEIGHT - 1, by + bh), min(HEIGHT, y + h + 24), 2):
                    r, g, blue = frame.get_pixel(col, row)
                    if blue >= g + 22 and r + 5 >= g and 2 * r >= blue:
                        rail_cols += 1
                        break
            if rail_cols >= 2:
                return True
    return False


def distant_pair(frame, regions, following=False):
    # At a shallow viewing angle the front rail leaves only thin strips of
    # paint visible. Require purple under both strips and a dark divider.
    if len(regions) != 2:
        return None
    left,right = sorted(regions)
    x,y,w,h = left
    a,b,u,v = right
    if (min(x, WIDTH-a-u) < (0 if following else 2) or min(w,u) < 50 or max(w,u) > min(w,u)*1.75
            or abs(y-b)>22 or not -24 <= a-x-w <= 48):
        return None
    for col,row,width,height in (left,right):
        for i in (1,2,3):
            purple = 0
            for j in range(row, row+height+14, 2):
                r,g,bl = frame.get_pixel(col+width*i//4,j)
                if bl >= g+22 and r+5 >= g and 2*r >= bl:
                    purple += 1
            if purple < 2:
                return None
    dark = 0
    for col in range(min(x+w,a)-6,max(x+w,a)+7,2):
        for row in range(min(y,b)-2,max(y+h,b+v)):
            rgb = frame.get_pixel(col,row)
            if max(rgb)<100 and max(rgb)-min(rgb)<40:
                dark += 1
    if dark >= 5:
        return left


def observe_zone(frame, team, box, tracker):
    """640x480, forward-facing, unmirrored. Left bay is the supply bay."""
    previous = tracker.zone_box
    if team not in ZONE_COLORS:
        tracker.zone_box = None
        tracker.zone_misses = 0
        return None
    regions = []
    strips = []
    for blob in frame.find_blobs(ZONE_COLORS[team], pixels_threshold=80, area_threshold=120):
        x, y, w, h = blob.rect()
        if y <= 1 or y + h >= HEIGHT - 1:
            continue
        # Thin far-floor strips can steer in LOOK and distant ZONE. The pair,
        # divider and purple rail tests still apply. Never authorize a
        # crossing, a release or a score from this relaxed aspect ratio.
        far = ((tracker.looking_up and not tracker.delivery_view) or
               (tracker.delivery_view == "ZONE" and tracker.carrying and y+h < 200)) and h >= 6 and w >= 80
        if (tracker.carrying and ((tracker.looking_up and not tracker.delivery_view and y+h<265)
                or (tracker.delivery_view=="ZONE" and y+h<190))
                and 3 <= h <= 65 and w >= 3*h and 50 <= w <= 300):
            strips.append((x,y,w,h))
        if ((22 if far else 9) * h < w or (5 * h > 6 * w and x > 1 and x + w < WIDTH - 1)
                or 5 * blob.pixels() < 2 * w * h):
            continue
        regions.append((x, y, w, h))
        if len(regions) > 12:
            tracker.zone_misses += 1
            if tracker.zone_misses >= 3:
                tracker.zone_box = None
            return None
    regions.sort()
    target = None
    for index, left in enumerate(regions):
        for right in regions[index + 1:]:
            if zone_pair(frame, team, left, right, previous, tracker.delivery_view == "DROP"):
                if target is not None:
                    tracker.zone_misses += 1
                    if tracker.zone_misses >= 3:
                        tracker.zone_box = None
                    return None
                target = left
    if target is None and strips:
        distant = distant_pair(frame, strips, previous is not None)
        if distant:
            tracker.zone_box = distant
            tracker.zone_misses = 0
            return distant[0]+distant[2]//2-320,False
    if target is None:
        tracker.zone_misses += 1
        if tracker.zone_misses >= 3:
            tracker.zone_box = None
        return None
    tracker.zone_box = target
    tracker.zone_misses = 0
    if target[2] > 9 * target[3]:
        return target[0] + target[2] // 2 - 320, False
    return target[0] + target[2] // 2 - 320, zone_inside(frame, team, target, box)


def staggered_faces(frame, blob):
    # Opposite steps on the top and bottom silhouettes locate a contact
    # even when both green faces form one connected component.
    x,y,w,h = blob.rect()
    if not (340 <= w <= 540 and 260 <= h <= 390 and
            10*w >= 11*h and 10*w <= 17*h and blob.pixels() >= 55000):
        return None
    band = h//5
    edges = []
    for row in (y, y+h-band):
        hits = frame.find_blobs([GREEN], roi=(x,row,w,band), x_stride=1, y_stride=1,
                                pixels_threshold=1200, area_threshold=1400)
        if len(hits) != 1:
            return None
        bx,by,bw,bh = hits[0].rect()
        if not (w*3 <= bw*10 <= w*6 and bh*4 >= 3*band):
            return None
        edges.append((bx,bx+bw))
    upper, lower = edges
    if upper[0] > lower[0]:
        upper, lower = lower, upper
    if abs(upper[1]-lower[0]) > 30 or lower[0]-upper[0] < w//4:
        return None
    mid = (upper[1]+lower[0])//2
    if abs(mid-x-w//2) > w//10:
        return None
    faces = []
    for a,b in ((x,mid-9),(mid+9,x+w)):
        hits = frame.find_blobs([GREEN], roi=(a,y,b-a,h), x_stride=1, y_stride=1,
                                pixels_threshold=14000, area_threshold=15000)
        if len(hits) != 1 or not mouth_shape(hits[0]):
            return None
        faces.append(hits[0])
    a,b = [z.rect() for z in faces]
    if abs(a[1]-b[1]) < 45 or abs(a[1]+a[3]-b[1]-b[3]) < 45:
        return None
    return faces


def mouth_shape(blob):
    x,y,w,h = blob.rect()
    return (min(w,h) >= 140 and max(w,h)*10 <= min(w,h)*16 and
            blob.pixels()*10 >= 6*w*h)


def split_front_pair(frame, blob):
    # Two faces above the mouth. Require a thin, persistent valley with
    # green on BOTH sides and enough connected area in both measured ROIs.
    x, y, w, h = blob.rect()
    seams = []
    for step in range(2, 9):
        row = y + h * step // 10
        dark, col = 256, 0
        for j in range(x + 2*w//5, x + 3*w//5 + 1, 2):
            g = frame.get_pixel(j, row)[1]
            if g < dark:
                dark, col = g, j
        dark = max(dark, min(frame.get_pixel(col-1, row)[1], frame.get_pixel(col+1, row)[1]))
        for delta in (-65, -18, 18, 65):
            r, g, b = frame.get_pixel(col+delta, row)
            if g < max(r,b)+16 or g-dark < 30 or dark*4 > g*3:
                break
        else:
            if seams and abs(seams[-1]-col) > 10:
                continue
            seams.append(col)
    if len(seams) < 5 or max(seams)-min(seams) > 26:
        return None
    mid = sum(seams)//len(seams)
    parts = []
    for left, right in ((x,mid), (mid,x+w)):
        roi = (left, y, right-left, h)
        found = frame.find_blobs([GREEN], roi=roi, x_stride=1, y_stride=1,
                                 pixels_threshold=12000, area_threshold=14000)
        if len(found) != 1:
            return None
        part = found[0]
        px, py, pw, ph = part.rect()
        if (px < left or px+pw > right or pw*4 < (right-left)*3 or
                ph*4 < h*3 or part.pixels()*2 < (right-left)*h):
            return None
        parts.append(part)
    return parts


def green_blobs(frame, tracker=None):
    blobs = frame.find_blobs([GREEN], x_stride=1, y_stride=1,
                             pixels_threshold=13, area_threshold=16)
    candidates = []
    continuing = (tracker is not None and tracker.front_pair and
                  not tracker.guide_view and not tracker.looking_up)
    if tracker is not None:
        tracker.front_pair = None
        tracker.stagger = False
        tracker.front_uncertain = False
    for blob in blobs:
        x, y, w, h = blob.rect()
        faces = staggered_faces(frame, blob)
        if faces:
            if tracker is not None:
                tracker.front_pair = faces
                tracker.stagger = True
                tracker.stagger_blob = blob
            candidates.extend(faces)
            continue
        if (0 < x and x+w < WIDTH and 340 <= w <= 540 and 155 <= h <= 310
                and y+h <= (479 if continuing else 345) and 14*h <= 10*w <= 27*h
                and blob.pixels() >= 45000 and blob.pixels()*10 >= 6*w*h):
            parts = split_front_pair(frame, blob)
            if tracker is not None:
                tracker.front_pair = parts
                tracker.front_uncertain = not parts
            if parts:
                candidates.extend(parts)
            continue
        if 10 <= h <= 54 and 16 * h <= 10 * w <= 25 * h and x > 0 and x + w < WIDTH:
            # Two distant faces can touch. A vertical colour edge plus a
            # different lower silhouette is required before splitting them.
            parts = split_pair(frame, blob)
            if parts:
                candidates.extend(parts)
                continue
        allow_bottom = (tracker is not None and
                        (tracker.guide_view or (tracker.locked and not tracker.looking_up)))
        if is_candidate(blob, allow_bottom=allow_bottom) or clipped_lock(blob, tracker):
            candidates.append(blob)
    if (tracker is not None and not tracker.guide_view and not tracker.looking_up
            and not tracker.front_pair and not tracker.front_uncertain):
        faces = [b for b in candidates if b.pixels() >= 15000 and
                 min(b.rect()[2:]) >= 135 and max(b.rect()[2:]) <= 320]
        if len(faces) == 2:
            left, right = sorted(faces, key=lambda b: b.rect()[0])
            x, y, w, h = left.rect()
            u, v, a, b = right.rect()
            if (-25 <= u-x-w <= 80 and abs(y+h-v-b) <= 65 and
                    min(w,a)*3 >= max(w,a)*2 and min(h,b)*3 >= max(h,b)*2
                    and min(y+h,v+b) >= 245 and (continuing or min(y+h,v+b) < 370)):
                tracker.front_pair = [left, right]
    return blobs, candidates


def split_pair(frame, blob):
    x, y, w, h = blob.rect()
    if y == 0 or y + h >= HEIGHT or blob.pixels() * 2 < w * h:
        return None
    best, split = 0, 0
    for col in range(x + w * 2 // 5, x + w * 3 // 5 + 1):
        steps = []
        for j in (3, 4, 5):
            row = y + h * j // 8
            steps.append(frame.get_pixel(col - 2, row)[1] - frame.get_pixel(col + 1, row)[1])
        score = max(min(steps), -max(steps))
        if score > best:
            best, split = score, col
    if best < 12:
        return None
    parts = []
    for left, right in ((x, split), (split, x + w)):
        found = frame.find_blobs([GREEN], roi=(left, y, right - left, h),
                                 x_stride=1, y_stride=1, pixels_threshold=35, area_threshold=45)
        if len(found) != 1 or not is_candidate(found[0]):
            return None
        parts.append(found[0])
    a, b = parts[0].rect(), parts[1].rect()
    if abs((a[1] + a[3]) - (b[1] + b[3])) < max(2, h // 10):
        return None
    return parts


def merged_mouth_pair(frame, blobs, mouth_roi=GUIDE_ROI):
    # At 2300 us two touching upper corners can hide a gap below them.
    # A wide or clipped outline alone never authorizes a separation push.
    # The same pair can alternate between one blob and two edge-clipped blobs.
    x, end, area = WIDTH, 0, 0
    for blob in blobs:
        bx, by, bw, bh = blob.rect()
        if bw >= 140 and bh >= 150 and by <= 305 and by + bh >= 450 and blob.pixels() >= 20000:
            x, end = min(x, bx), max(end, bx + bw)
            area += blob.pixels()
    if end - x < 390 or x > 250 or end < 390 or area < 55000:
        return False
    parts = []
    for part in frame.find_blobs([GREEN], roi=(0, 385, WIDTH, 65),
                                 x_stride=1, y_stride=1,
                                 pixels_threshold=60, area_threshold=100):
        px, py, pw, ph = part.rect()
        if (overlaps_mouth(part.rect(), mouth_roi) and px >= x and px + pw <= end and 140 <= pw <= 310 and
                ph >= 55 and part.pixels() * 10 >= 7 * pw * ph):
            parts.append((px, px + pw))
    if len(parts) != 2:
        return False
    parts.sort()
    left, right = parts
    return (8 <= right[0] - left[1] <= 100 and
            left[0] <= 240 and right[1] >= 400 and
            left[1] >= 165 and right[0] <= 475)


def dark_seam_pair(frame, blobs):
    return seam_rect(frame, blobs, None, False) is not None


def seam_rect(frame, blobs, previous, checking, mouth_roi=GUIDE_ROI):
    # Touching faces can remain connected even in the lower strip. Only
    # inspect dense, two-cube-sized regions spanning the guide at 2300 us.
    for blob in blobs:
        x, y, w, h = blob.rect()
        if not (380 <= w <= 560 and 180 <= h <= 320 and 15*h <= 10*w <= 25*h
                and x <= 250 and x+w >= 390
                and blob.pixels() >= 55000 and 10*blob.pixels() >= 6*w*h):
            continue
        # A fresh CHECK can reacquire the measured 17 mm pose (bottom
        # 367..368). Higher pairs need recent, spatially continuous evidence.
        if previous is not None:
            px, py, pw, ph = previous
            if (y+h < 260 or abs(x-px) > 48 or abs(y-py) > 96 or
                    abs(w-pw) > 60 or abs(h-ph) > 48):
                continue
        elif y+h < (350 if checking else 395):
            continue
        hits = 0
        lo, hi = WIDTH, 0
        run = prev = run_lo = run_hi = 0
        for i in range(7):
            row = y + h * (5 + 2*i) // 22
            dark, col = 256, 0
            for j in range(x + 2*w//5, x + 3*w//5 + 1, 2):
                g = frame.get_pixel(j, row)[1]
                if g < dark:
                    dark, col = g, j
            gx, gy, gw, gh = mouth_roi
            if not (gx <= col < gx + gw and gy <= row < gy + gh):
                run = 0
                continue
            # Require a narrow trough, not a single noisy pixel, one-sided
            # shadow or a broad dark patch. Compare against both green faces.
            dark = max(dark, min(frame.get_pixel(col-1, row)[1],
                                 frame.get_pixel(col+1, row)[1]))
            strong = True
            for offset_x in (-72, -32, 32, 72):
                r, g, b = frame.get_pixel(col+offset_x, row)
                if g < max(r, b) + 18 or g-dark < 26 or 5*dark > 4*g:
                    run = 0
                    break
                if g-dark < 40 or 5*dark > 3*g:
                    strong = False
            else:
                if strong:
                    lo, hi = min(lo, col), max(hi, col)
                    hits += 1
                # Lighter seams must persist on consecutive rows with a
                # shallow slope. The measured seam shifts ~2 px per row.
                if not run or abs(col-prev) > 6:
                    run_lo = run_hi = col
                    run = 0
                run_lo, run_hi = min(run_lo, col), max(run_hi, col)
                prev = col
                run += 1
                if run >= 5 and run_hi-run_lo <= 18:
                    return (x, y, w, h)
        if hits >= 5 and hi-lo <= 18:
            return (x, y, w, h)
    return None


def guide_component(frame, merged, roi):
    # An outer block can touch the upper corner of the inner face in
    # projection. Reject a second object at guide depth, even off centre.
    x,y,w,h = merged.rect()
    if not (w >= 350 and h >= 340 and y+h >= 370 and y <= 90 and
            merged.pixels() >= 55000 and (x < 90 or x+w > WIDTH-90)):
        return None
    def only(region):
        found = frame.find_blobs([GREEN], roi=region, x_stride=1, y_stride=1,
                                 pixels_threshold=100, area_threshold=120)
        return found[0] if len(found) == 1 else None
    base = only((0,270,WIDTH,HEIGHT-270))
    if not base:
        return None
    u,v,bw,bh = base.rect()
    if not (v == 270 and 160 <= bw <= 290 and 100 <= bh < 210 and
            abs(u+bw//2-WIDTH//2) <= 48 and base.pixels()*10 >= 6*bw*bh):
        return None
    # The central half determines the top without including the outer
    # corner. Use a local connected component, never the full frame sum.
    core = only((u+bw//4,0,bw//2,HEIGHT))
    if not core:
        return None
    top = core.rect()[1]
    if not 125 <= top <= 240:
        return None
    face = only((u,top,bw,HEIGHT-top))
    if not face or not mouth_size(face) or not inside_guide_roi(face.rect(),roi):
        return None
    # Require substantial green outside on just one side, above the base.
    left, right = u-x, x+w-u-bw
    if max(left,right) < 110 or min(left,right) > 30:
        return None
    outside = only((0,0,u,HEIGHT) if left > right else (u+bw,0,WIDTH-u-bw,HEIGHT))
    if not outside or outside.pixels() < 12000:
        return None
    ox,oy,ow,oh = outside.rect()
    if oy+oh > 270 or roi[0] <= outside.cx() < roi[0]+roi[2]:
        return None
    return face


def observe_delivery(frame, tracker, team):
    # The camera explicitly measures each view. A missing blob is not an
    # empty-mouth observation unless both open guides are visible.
    if team not in ZONE_COLORS:
        return (0, 0, 0, 0, 0, 0)
    if opponent_close(frame, team):
        return (0, 0, 0, 0, OPPONENT, 0)
    if hazard_close(frame, 20 if tracker.delivery_view=="ZONE" and tracker.carrying else None):
        return (0, 0, 0, 0, HAZARD, 0)
    greens = frame.find_blobs([GREEN], pixels_threshold=60, area_threshold=60)
    if tracker.delivery_view == "EMPTY":
        # Static calibrated wide-open mouth ROI; no white-claw detection needed on white field.
        flags = MOUTH_EMPTY if not any(overlaps_mouth(g.rect(), OPEN_GUIDE_ROI) for g in greens) else 0
        return (0, 0, 0, 0, flags, 0)
    zone = observe_zone(frame, team, None, tracker)
    if zone is None:
        return (0, 0, 0, 0, 0, 0)
    x, y, w, h = tracker.zone_box
    # Count all plausible green material touching the bay, including partial
    # overlaps. A pre-existing block prevents first-trip verification.
    occupants = []
    for g in greens:
        gx, gy, gw, gh = g.rect()
        if gx < x + w and gx + gw > x and gy < y + h and gy + gh > y:
            occupants.append(g)
    flags = ZONE
    if tracker.delivery_view == "ZONE":
        if not occupants:
            flags |= ZONE_CLEAR
            # observe_zone has independently checked both team-colored bays
            # and the purple front edge in this frame.
            if ZONE_FRONT_TRIGGER_Y and y + h >= ZONE_FRONT_TRIGGER_Y:
                flags |= ZONE_NEAR
    elif len(occupants) == 1 and zone_inside(frame, team, tracker.zone_box,
                                             occupants[0].rect(), released=True):
        flags |= DROP_OK
    steer = zone[0]
    if (tracker.delivery_view == "ZONE" and tracker.carrying and flags & ZONE_CLEAR
            and w >= 80 and (y+h < 220 or flags & ZONE_NEAR)):
        # Estimate obliquity from the painted edge. Correct the heading
        # before the divider leaves view. At the near trigger a very skewed
        # front edge is unsafe: a wheel could hit the rail before release.
        edges = []
        for col in (x+w//3, x+2*w//3):
            for row in range(y+h-1,y,-2):
                if zone_floor(frame,team,col,row):
                    edges.append(row)
                    break
        if len(edges)==2:
            rise = edges[1] - edges[0]
            slope = rise*300//w
            if flags & ZONE_NEAR:
                if abs(slope) >= 23:
                    flags = ZONE
            elif abs(slope) > 6:
                steer -= max(-56, min(56, (slope - (5 if slope > 0 else -5))*7))
                steer = max(-320, min(319, steer))
    return (0, 0, 0, 0, flags, steer)


def guard_side_face(blobs):
    # Only after a confirmed probe and LOOK -> GUIDE. A seated cube can
    # slide against either arm, below the old open-guide rectangle.
    close = [b for b in blobs if b.pixels() >= 400 and b.rect()[1]+b.rect()[3] >= 205]
    if len(close) != 1:
        return None
    face = close[0]
    x,y,w,h = face.rect()
    if (160 <= w <= 265 and 115 <= h <= 255 and y+h >= HEIGHT-12
            and 145 <= abs(x+w//2-320) <= 205 and x>0 and x+w<WIDTH
            and 21000 <= face.pixels() <= 51000 and 100*face.pixels() >= 68*w*h):
        return face
    return None


def guard_down(frame):
    # Two arc shoulders, each with a neutral dark stripe below a brighter
    # reference band. The centre alone is often occluded by the cube.
    def shoulder(sign, offset):
        hits = 0
        for d, row in ((135,112),(145,119),(155,125),(165,134),(175,144)):
            x = 320 + sign*d
            ref = frame.get_pixel(x, row+offset)
            arc = frame.get_pixel(x, row)
            if max(arc)-min(arc) <= 24 and min(ref)-max(arc) >= 24:
                hits += 1
        return hits

    left, right = shoulder(-1, -60), shoulder(1, -60)
    if min(left, right) >= 2:
        return True
    # A dark neighbour can mask the outer reference on one side. Require
    # four samples on BOTH shoulders before trusting the inner reference.
    return ((left >= 4 and shoulder(1, 40) >= 4) or
            (right >= 4 and shoulder(-1, 40) >= 4))


def guard_blocker(frame, target, blobs):
    # Project the top of neighbouring 40 mm faces from the 36 deg view.
    # Never interpret the target itself or its thin top edge as a neighbour.
    for b in blobs:
        if b is target or b.pixels() < 350:
            continue
        x,y,w,h = b.rect()
        if min(w,h)<10:
            continue
        u = max(x,min(320,x+w))
        pt = ground_mm(u,y,36)
        if pt and abs(pt[0])*0.72 < 65 and y+h > 260 and abs(u-320)>90:
            return 1 if u<320 else -1
    # Sample projected arm and front arc at the height of the block tops.
    for sign in (-1,1):
        hits = 0
        for u,v in ((42,399),(62,346),(83,271),(103,220),(125,166),
                    (160,138),(196,110),(235,96),(275,87)):
            x = 320+sign*(320-u)
            r,g,b = frame.get_pixel(x,v)
            if max(r,g,b)-min(r,g,b)>42 and max(r,g,b)>72:
                hits += 1
        if hits >= 3:
            return -sign
    return 0


def wing_observation(frame, team, side):
    if hazard_close(frame,36):
        return (0,0,0,0,HAZARD,0)
    if opponent_close(frame,team):
        return (0,0,0,0,OPPONENT,0)
    best = None
    for blob in frame.find_blobs([GREEN], pixels_threshold=350, area_threshold=500):
        x,y,w,h = blob.rect()
        if min(w,h)<24 or y+h>=479:
            continue
        # Inward edge of the outermost face, also for connected silhouettes.
        u = x+w if side<0 else x
        point = ground_mm(u,y+h,36)
        if point is None:
            continue
        lateral, distance = point
        lateral += side*20
        if 10 <= lateral*side <= 95 and 40 < distance < 405:
            score = abs(lateral*side-45)
            if best is None or score<best[0]:
                best = (score,int(round(lateral)),int(round(distance)),blob.pixels())
    if best:
        return (1,best[1],best[2],best[3],WING,0)
    return (0,0,0,0,WAIT,0)


def guard_face(blob):
    # Upper corners beyond the two shoulders belong to the neighbouring row.
    x,y,w,h = blob.rect()
    if x+w <= 90 or x >= 550 or y+h < 100:
        return False
    return not ((x >= 520 or x+w <= 120) and y+h <= 145)


def reject_load(faces, blockers):
    # WAIT|MULTI.dx is the side of the blocker relative to the green face.
    # With no clear left/right separation keep the neutral rejection.
    side = 0
    if len(faces) == 1 and blockers:
        mid = center(faces[0].rect())[0]
        if all(b.cx() > mid + 35 for b in blockers):
            side = 1
        elif all(b.cx() < mid - 35 for b in blockers):
            side = -1
    return (1,side,0,0,WAIT|MULTI,0)


def deep_inspection(frame, team):
    # Closed guard at 50 deg. This branch can confirm a probe only, never start one from SEARCH.
    if opponent_close(frame, team):
        return (0,0,0,0,OPPONENT,0)
    # Ignore colours outside the guard. The opening widens towards the bottom.
    blockers = []
    # A pyramid directly behind the green can leave only a narrow black
    # wedge visible inside the shoulders. Scan this small ROI at full stride.
    for b in frame.find_blobs([(0,14,-10,10,-10,10)], roi=(150,165,340,235),
                              x_stride=1, y_stride=1, pixels_threshold=40, area_threshold=50):
        x,y,w,h = b.rect()
        if min(w,h)>=5 and max(w,h)>=10:
            blockers.append(b)
    for b in frame.find_blobs([(0,14,-10,10,-10,10),(15,95,12,75,18,96),LIGHT_BLUE],
                              roi=(70,95,500,385), pixels_threshold=180, area_threshold=200):
        x,y,w,h = b.rect()
        if abs(b.cx()-320) < min(245, 122 + b.cy()*3//10) and min(w,h)>=10:
            blockers.append(b)
    faces = [b for b in frame.find_blobs([GREEN], pixels_threshold=350, area_threshold=400)
             if guard_face(b)]
    if blockers or len(faces)>1:
        return reject_load(faces, blockers)
    if hazard_close(frame, 50):
        return (0,0,0,0,HAZARD,0)
    if faces:
        # Count bright green even when its yellow component exceeds GREEN.
        # Only a connected highlight on an already substantial normal face
        # can restore the outline. Never count the highlight alone as a load.
        lit = [b for b in frame.find_blobs([GREEN,(15,100,-80,-14,57,82)],
                                          pixels_threshold=350, area_threshold=400)
               if guard_face(b)]
        if len(lit)>1:
            return reject_load(faces, [])
        if lit:
            x,y,w,h = lit[0].rect()
            if lit[0].pixels()>53000 or (w>280 and y+h<HEIGHT-1):
                return reject_load(faces, [])
            # A highlight must be inside the existing silhouette. Extending a
            # frontal patch into the top face would change the probe distance.
            a,d,r,t = faces[0].rect()
            if (faces[0].pixels()>=14000 and 27000<=lit[0].pixels()<=46000 and
                    abs(x-a)<=10 and abs(y-d)<=10 and abs(w-r)<=10 and abs(h-t)<=10 and
                    155<=w<=245 and 185<=h<=275 and y+h<HEIGHT-3 and
                    -84<=y+h//2-240<5 and abs(x+w//2-320)<=42):
                faces = lit
    if not guard_down(frame):
        return (1,0,0,0,OBSTRUCTED,0)
    if faces:
        b = faces[0]
        x,y,w,h = b.rect()
        dx,dy = offset(b)
        if b.pixels()>53000 or (w>280 and y+h<HEIGHT-1):
            return (1,0,0,0,WAIT|MULTI,0)
        # Raised image of a seated cube with both the top and the side green.
        # Cross sections reject disconnected faces and the narrow neck of a pair.
        if (abs(dx)<=42 and -84<=dy<5 and 155<=w<=245 and 185<=h<=275
                and y>4 and y+h<HEIGHT-3 and 25000<=b.pixels()<=46000
                and 56*w*h<=100*b.pixels()<=94*w*h):
            spans = []
            for row in (y+h//4,y+h//2,y+3*h//4):
                cols = []
                for col in range(x,x+w,5):
                    r,g,blue = frame.get_pixel(col,row)
                    if g>r+40 and g>blue+40:
                        cols.append(col)
                if not cols or cols[-1]-cols[0] > len(cols)*5+5:
                    break
                spans.append(len(cols)*5)
            if len(spans)==3 and min(spans)*2>=w and spans[1]*10>=7*w:
                return (1,dx,dy,b.pixels(),TARGET|SEATED|DEEP,0)
        frontal = 140<=w<=200 and 85<=h<=155 and 100*b.pixels()>=65*w*h
        # A diagonal cube shows two dark faces and a brighter green top.
        diagonal = False
        if 185<=w<=230 and 155<=h<=205 and 43*w*h<=100*b.pixels()<=65*w*h:
            top = frame.get_pixel(x+w//2,y+12)
            base = frame.get_pixel(x+w//2,y+2*h//3)
            diagonal = (top[1]>top[0]+60 and top[1]>top[2]+60 and
                        base[1]>base[0]+45 and top[1]>base[1]+35)
        # In shadow the top and the front can both fall inside GREEN.
        # Require a complete, centred silhouette tapering at both ends.
        if (abs(dx)<=32 and 5<=dy<=85 and 185<=w<=255 and 220<=h<=295
                and y+h<HEIGHT-3 and 35000<=b.pixels()<=53000
                and 65*w*h<=100*b.pixels()<=87*w*h):
            spans = []
            for row in (y+h//8, y+h*9//16, y+h*7//8):
                span = 0
                for col in range(x, x+w, 4):
                    r,g,blue = frame.get_pixel(col,row)
                    if g>r+45 and g>blue+45:
                        span += 4
                spans.append(span)
            if min(spans)*100>=w*55 and spans[1]>=max(spans[0],spans[2])+8:
                return (1,dx,dy,b.pixels(),TARGET|SEATED|DEEP,0)
        if (abs(dx)<=48 and -95<=dy<=90 and (frontal or diagonal)
                and 11500<=b.pixels()<=24000):
            return (1,dx,dy,b.pixels(),TARGET|SEATED|DEEP,0)
    return (0,0,0,0,WAIT,0)


def mixed_field(frame, blobs, candidates, pitch=12):
    # Use calibrated stationary scan views. Exclude the dark horizon.
    obstacles = []
    for kind, lab in (("blue", LIGHT_BLUE), ("orange", (15,95,12,75,18,96)),
                      ("black", (0,14,-10,10,-10,10))):
        for b in frame.find_blobs([lab], roi=(0,160,640,320),
                                  pixels_threshold=240, area_threshold=300):
            x,y,w,h = b.rect()
            if 12 <= w <= 240 and 10 <= h <= 200:
                obstacles.append((kind,b))
    if not obstacles and len(candidates) < 2:
        return None, None
    # Approximate footprint clearance, penalising objects across the approach.
    projected = []
    for kind,b in obstacles + [("green",g) for g in blobs]:
        x,y,w,h = b.rect()
        edge = ground_mm(x+w//2,y+h,pitch)
        if edge and edge[1] > 0:
            projected.append((kind,b,edge[0],edge[1],40 if kind=="orange" else 20))
    choice = None
    best = -10000
    for b in candidates:
        x,y,w,h = b.rect()
        edge = ground_mm(x+w//2,y+h,pitch)
        if not edge or x == 0 or x+w >= WIDTH or w > 1.55*h or b.pixels()*10 < 5*w*h:
            continue
        u,v = edge
        gap = cyan = 1000
        for kind,other,a,d,r in projected:
            if other is b:
                continue
            space = math.sqrt((a-u)**2+(d-v)**2)-r-20
            gap = min(gap,space)
            if kind == "blue":
                cyan = min(cyan,space)
            if d < v and abs(a-u*d/max(1,v)) < 65+r:
                gap = -100
        score = min(gap,200) + min(cyan,300)*0.4 - abs(u)*0.1
        if gap >= 32 and cyan >= 55 and score > best:
            choice,best = b,score
    if choice is not None:
        return choice,None
    # A visible dark pyramid adjacent to cyan marks a side of the green core.
    # Aim on the side away from cyan, never directly at a blue face.
    if pitch != 12:
        return None,None
    for kind,b in obstacles:
        x,y,w,h = b.rect()
        if kind!="black" or h < 16 or y+h < 225 or y+h >= 475:
            continue
        u=x+w//2
        for color,other in obstacles:
            a,d,r,t=other.rect()
            if color!="blue" or abs(d+t-y-h)>35 or abs(a+r//2-u)>max(2*w,2*r) or t<21:
                continue
            side=1 if a+r//2 < u else -1
            aim=u+side*w
            if not 0 <= aim < WIDTH or not any(g.pixels()>=1200 and
                    g.rect()[0]-25 <= u <= g.rect()[0]+g.rect()[2]+25 and
                    g.rect()[1] < y for g in blobs):
                continue
            edge=ground_mm(u,y+h,12)
            if edge and 130 <= edge[1] <= 750:
                return None,(0,aim-320,side*int(edge[1]/2),b.pixels(),CLUSTER|SCATTER,0)
    # After the protective row has moved, the pyramid can be out of view.
    # Compare the two ends of the visible green edge instead of its centroid.
    options = []
    for b in blobs:
        x,y,w,h = b.rect()
        if w < 32 or h < 16 or b.pixels() < 520 or y+h < 212:
            continue
        # Require a cluster or neighbouring obstacle, not a lone small face.
        if not is_cluster(b) and not any(ox < x+w+40 and ox+ow > x-40 and
                oy < y+h+50 and oy+oh > y-50 for _,ob in obstacles
                for ox,oy,ow,oh in [ob.rect()]):
            continue
        for side,u in ((-1,x+15),(1,x+w-15),(-1,x+w//4),(1,x+3*w//4)):
            edge = ground_mm(u,y+h,12)
            if not edge or not 130 <= edge[1] <= 750 or not 24 <= u <= 615:
                continue
            cyan = min([abs(a-edge[0]) for kind,other,a,d,r in projected
                        if kind=="blue" and d < edge[1]+60]+[200])
            if cyan > 28:
                options.append((min(cyan,130)-abs(u-320)*0.08,
                                (0,u-320,side*int(edge[1]/2),b.pixels(),CLUSTER|SCATTER,0)))
    if options:
        return None,max(options)[1]
    return None,None


# After a cut, compare visible front edges in ground coordinates. Do not
# treat the centre of a connected group as a new target.
def pickup_view(frame, tracker, team):
    pitch = tracker.pick_pitch
    if opponent_close(frame, team):
        return (0,0,0,0,OPPONENT,0)
    greens = []
    objects = []
    high = pitch==32 and tracker.pick_lock and tracker.pick_lock[1]>=460
    for kind, lab in (("green", (15,100,-80,-14,4,82)), ("cyan", LIGHT_BLUE),
                      ("orange", (15,95,12,75,18,96)), ("black", (0,14,-10,10,-10,10))):
        # Restore the top of a distant, already tracked green. Keep the
        # foreground masks and their rejection thresholds unchanged.
        top = 0 if high and kind=="green" else 65
        for b in frame.find_blobs([lab], roi=(0,top,640,HEIGHT-top),
                                  pixels_threshold=220, area_threshold=240):
            x,y,w,h = b.rect()
            if w < 10 or h < 9 or w >= 620 or (kind=="black" and y==65):
                continue
            if kind=="green":
                greens.append(b)
            bottom = min(y+h,478)
            edge = ground_mm(x+w//2,bottom,pitch)
            if not edge or edge[1] < 45 or edge[1] > 800:
                continue
            left = ground_mm(x,bottom,pitch)[0]
            right = ground_mm(x+w,bottom,pitch)[0]
            u,v = edge
            if kind=="cyan" and left < 35 and right > -35 and v < 125:
                return (0,0,0,0,HAZARD,0)
            objects.append((kind,b,u,v,(right-left)*0.5))
    # At 32 degrees the near edge can leave the image before the target
    # reaches the latch. Check the whole mouth on every frame, even after
    # locking a green. A pyramid mostly behind it may only show a thin tip.
    if pitch == 32:
        for kind,b,u,v,r in objects:
            if kind != "green" and v <= 112 and abs(u) < 70:
                return (0,0,0,0,0,0)
        for b in frame.find_blobs([(0,14,-10,10,-10,10)], roi=(210,300,220,180),
                                  x_stride=1, y_stride=1, pixels_threshold=40, area_threshold=50):
            x,y,w,h = b.rect()
            if min(w,h) >= 5 and max(w,h) >= 10:
                return (0,0,0,0,0,0)
    best = None
    spread = None
    for kind,b,u,v,r in objects:
        if kind!="green" or v>650 or abs(u)>300:
            continue
        x,y,w,h = b.rect()
        if x < 3 or x+w > 637 or r < 13 or h < 16 or w*h > 2*b.pixels():
            continue
        # Only the post-cut rim scan may acquire a supported end of
        # a wide face. It must still pass the mouth and deep checks.
        ends = (0,) if r<=31 else (-1,1)
        for side in ends:
            a = u+side*(r-21)
            if abs(a)>300:
                continue
            if side:
                col = int(x+w*(.5+side*(r-21)/(2*r)))
                hits = 0
                bottom = min(y+h,478)
                for row in (bottom-6,bottom-12,bottom-18):
                    red,g,blue = frame.get_pixel(col,row)
                    if g>red+30 and g>blue+30:
                        hits += 1
                if hits < 2:
                    continue
            space = 180
            for other,ob,ox,oy,radius in objects:
                if ob is b:
                    continue
                # Clearance along the entire entry path, including the
                # swept width of the raised guard and the two short wings.
                lateral = abs(ox-a*min(1,(oy+72)/(v+72)))-radius
                gap = max(lateral,oy-v-20)
                if other=="cyan":
                    gap -= 15
                space = min(space,gap)
            # For an adjacent cube the visible inner edge, not the
            # centre of a clipped face, can already overlap the 116 mm mouth.
            if pitch == 32 and any(ob is not b and oy <= 112 and abs(ox)-rad < 58
                                   for color,ob,ox,oy,rad in objects if color == "green"):
                continue
            if pitch==12 and not tracker.pick_lock and 195<=v<=500:
                # Re-enter beside an obstructed green, away from visible cyan.
                # Aim off centre so one short wing peels off the next face.
                for sign in (-1,1):
                    aim = a+sign*32
                    clearance = min([abs(ox-aim*min(1,(oy+72)/(v+72)))-rad
                                     for color,ob,ox,oy,rad in objects
                                     if color=="cyan" and oy<=v+85]+[120])
                    if clearance<18:
                        continue
                    dx = int(aim*w/(2*r))
                    if abs(dx)>280 or b.pixels()<240:
                        continue
                    rank = min(85,clearance)-abs(dx)*.18-.15*v
                    if spread is None or rank>spread[0]:
                        spread = (rank,dx,sign*int(v/2),b.pixels())
            if tracker.handoff and pitch == 32:
                px, py = tracker.handoff
                if abs(a-px) > 22 or v-py > 25 or py-v > (120 if py<=186 else 25):
                    continue
            elif (space < (36 if pitch==12 else 24) or side) and not tracker.pick_lock:
                if not tracker.rim or v < 130 or space < 4:
                    continue
            score = min(100,space) - .11*v - .18*abs(a) - (50 if side else 0)
            if tracker.pick_lock:
                last_x,last_y = tracker.pick_lock
                drift = abs(a-last_x)+abs(v-last_y)
                if drift>max(75,v*.45):
                    continue
                # An in-place pivot preserves range about the wheel axle
                # (72 mm behind the plate), even when image x changes fast.
                if pitch==32 and last_y>280 and abs(last_x)*5>last_y+55:
                    dr = (a*a+(v+72)**2-last_x*last_x-(last_y+72)**2)/(2*(last_y+72))
                    if abs(dr)>18:
                        continue
                    drift += 2*abs(dr)
                score = -drift
            if best is None or score>best[0]:
                best = (score,int(round(a)),int(round(v)),b.pixels())
    if best:
        if pitch == 32:
            tracker.handoff = None
        tracker.pick_lock = best[1:3]
        return (1,best[1],best[2],best[3],TARGET|PICK|(PICK_NEAR if pitch==32 else 0),0)
    if pitch==12 and greens and not tracker.pick_lock and not tracker.rim:
        if spread:
            cut = (0,spread[1],spread[2],spread[3],CLUSTER|SCATTER,0)
        else:
            _,cut = mixed_field(frame,greens,[],12)
        if cut and observe_zone(frame,team,None,tracker) is None:
            return cut
    return (0,0,0,0,0,0)


def observe(frame, tracker, team, now, elapsed):
    if tracker.delivery_view is not None:
        return observe_delivery(frame, tracker, team)
    official = team in ZONE_COLORS
    if official and tracker.carrying and tracker.looking_up and hazard_close(frame, 8):
        return (0,0,0,0,OPPONENT if opponent_close(frame, team) else HAZARD,0)
    if official and tracker.cutting:
        # Raised guard only. Veto the centre line, leave side clearance
        # to the dedicated pickup and delivery views after withdrawing.
        if opponent_close(frame,team):
            return (0,0,0,0,OPPONENT,0)
        for b in frame.find_blobs([LIGHT_BLUE], roi=(0,112,640,368),
                                  pixels_threshold=500, area_threshold=700):
            x,y,w,h = b.rect()
            if y+h < 310:
                continue
            point = ground_mm(x+w//2,min(y+h,478),32)
            if point and point[1]<120 and abs(point[0])<=12:
                return (0,0,0,0,HAZARD,0)
        return (0,0,0,0,CUT_CLEAR,0)
    if official and tracker.pick_pitch:
        return pickup_view(frame,tracker,team)
    if official and tracker.edge:
        if hazard_close(frame,12):
            return (0,0,0,0,HAZARD,0)
        if opponent_close(frame,team):
            return (0,0,0,0,OPPONENT,0)
        return (0,0,0,0,WAIT,0)
    if official and tracker.wing:
        return wing_observation(frame, team, tracker.wing)
    if official and tracker.deep:
        return deep_inspection(frame, team)
    if official and tracker.guide_view and not tracker.looking_up and hazard_close(frame, 36):
        return (0, 0, 0, 0, HAZARD, 0)
    blobs, candidates = green_blobs(frame, tracker)
    tracker.cluster_box = None
    warning = OPPONENT if official and opponent_close(frame, team) else 0
    if official and tracker.mixed and not warning and not tracker.guide_view and not tracker.looking_up:
        # The ground edge is clipped at the home view. At 120 mm the 40 mm
        # face spans roughly 122 pixels. A clipped central face remains a veto.
        for b in frame.find_blobs([LIGHT_BLUE], roi=(48,112,544,368),
                                  pixels_threshold=800, area_threshold=1200):
            x,y,w,h = b.rect()
            if y+h >= 310 and (tracker.mixed == 32 or h*4 >= 3*w) and x <= 335 and x+w >= 305:
                if tracker.mixed == 32:
                    edge = ground_mm(320,y+h,32)
                    if edge is None or edge[1] < 120:
                        return (0,0,0,0,HAZARD,0)
                elif w >= 122 or y+h >= HEIGHT-1:
                    return (0,0,0,0,HAZARD,0)
    if (official and tracker.mixed and not warning and blobs and not tracker.guide_view and not tracker.looking_up
            and not tracker.locked and not tracker.carrying and not tracker.checking
            and not tracker.front_pair):
        choice,cluster = mixed_field(frame, blobs, candidates, 32 if tracker.mixed == 32 else 12)
        if cluster:
            if observe_zone(frame, team, None, tracker) is not None:
                return (0,0,0,0,HAZARD,0)
            return cluster
        if choice is not None:
            candidates = [choice]
        elif len(candidates) > 1:
            candidates = []
    if (official and tracker.guide_view and tracker.carrying and not tracker.looking_up
            and not warning and not tracker.front_pair and not tracker.front_uncertain):
        face = guard_side_face(blobs)
        if face is None:
            # A bright top can fall outside GREEN. Only restore a complete
            # single outline in the lower guard after a confirmed probe.
            lit = frame.find_blobs([(15,100,-80,-14,4,82)], pixels_threshold=400,
                                   area_threshold=400)
            near = [b for b in lit if b.rect()[1]+b.rect()[3]>=205]
            if len(near)==1:
                b = near[0]
                x,y,w,h = b.rect()
                if (abs(b.cx()-320)<145 and 155<=w<=235 and 165<=h<=235
                        and 235<=y and 462<=y+h<=480 and 26000<=b.pixels()<=43000
                        and 65*w*h<=100*b.pixels()<=96*w*h):
                    face = b
        if face is not None:
            dx,dy=offset(face)
            return (1,dx,dy,face.pixels(),TARGET|SEATED,0)
    if official and not tracker.locked:
        candidates = [b for b in candidates if not on_safe_floor(frame, b)]
    static_mouth = OPEN_GUIDE_ROI if official else GUIDE_ROI
    if tracker.guide_view and not tracker.looking_up:
        for merged in blobs:
            face = guide_component(frame, merged, static_mouth) if merged.rect()[3] >= 340 else None
            if face:
                blobs = [z for z in blobs if z is not merged] + [face]
                candidates = [face]
                tracker.front_pair = None
                tracker.front_uncertain = False
                break
    if tracker.stagger and tracker.guide_view and tracker.front_pair:
        # Only discount a neighbour when its centre is outside the guide,
        # and it ends well above the in-guide face. Keep other obstacles.
        inner = static_mouth
        gx,gy,gw,gh = inner
        near,far = sorted(tracker.front_pair, key=lambda z: -(z.rect()[1]+z.rect()[3]))
        if (inside_guide_roi(near.rect(), inner) and
                min(far.rect()[0]+far.rect()[2], gx+gw)-max(far.rect()[0],gx) < far.rect()[2]//2 and
                not (gx <= far.cx() < gx+gw)):
            blobs = [z for z in blobs if z is not tracker.stagger_blob] + [near]
            candidates = [near]
            tracker.front_pair = None
    # A pair above the guide is an approach target, never a seated cube.
    # A wide silhouette without a seam cannot authorize a push or delivery.
    if tracker.front_uncertain or (tracker.front_pair and (tracker.guide_view or tracker.looking_up)):
        return (int(tracker.locked), 0, 0, 0, WAIT | warning, 0)
    multiple = False
    mouth_roi = static_mouth if tracker.guide_view else GUIDE_ROI
    tracker.mouth_roi = mouth_roi
    if tracker.guide_view:
        candidates = [b for b in candidates if overlaps_mouth(b.rect(), mouth_roi)]
    if tracker.guide_view and (tracker.locked or tracker.checking or tracker.carrying):
        in_mouth = [b for b in blobs if overlaps_mouth(b.rect(), mouth_roi)]
        close = [b for b in candidates if mouth_size(b)]
        multiple = len(close) >= 2
        if not multiple:
            multiple = merged_mouth_pair(frame, in_mouth, mouth_roi)
            if not multiple:
                if tracker.pair_rect and elapsed(now, tracker.pair_ms) > 350:
                    tracker.pair_rect = None
                rect = seam_rect(frame, in_mouth, tracker.pair_rect, tracker.checking, mouth_roi)
                if rect:
                    tracker.pair_rect, tracker.pair_ms = rect, now
                    multiple = True
        if not multiple and tracker.checking and not tracker.locked:
            # Ignore distant greens. A clipped or obstructed near block is
            # unresolved, never an empty mouth or permission to move.
            candidates = [b for b in close if in_guide(b, in_mouth, mouth_roi=mouth_roi, open_guide=official)]
            if not candidates:
                tracker.box = None
                tracker.hits = 0
                for b in in_mouth:
                    x, y, w, h = b.rect()
                    if b.pixels() >= 1200 and y + h >= 320:
                        return (0, 0, 0, 0, WAIT | warning, 0)
                return (0, 0, 0, 0, warning, 0)
    target = tracker.update(
        candidates, now, elapsed, prefer_clear=not tracker.guide_view)
    dx = dy = pixels = zone_dx = 0
    flags = WAIT if multiple or tracker.locked or candidates else 0
    if target is not None:
        flags = TARGET
        if tracker.front_pair and target in tracker.front_pair:
            multiple = True
            tracker.mouth_roi = static_mouth
            if reaches_mouth(target, tracker.mouth_roi):
                flags |= ENTRY
        dx, dy = offset(target)
        pixels = target.pixels()
        if (tracker.guide_view and not multiple and
                in_guide(target, blobs, tracker.carrying and not official, mouth_roi, open_guide=official)):
            if official and not tracker.carrying and shopb_face(target):
                side = guard_blocker(frame,target,blobs)
                if side:
                    return (1,side,0,0,OBSTRUCTED,0)
            # With the raised oval, a near but still high face can jam the
            # front arc. Require deeper entry for smaller or offset faces.
            entry = (88 if pixels >= 15000 else 95) + (16 if abs(dx)>20 else 0)
            if not (official and not tracker.carrying and 12000<=pixels<=21000
                    and dy < entry):
                flags |= SEATED
    if multiple:
        flags |= MULTI
    if (target is None and not multiple and not candidates and
            not tracker.locked and not tracker.looking_up and
            not tracker.guide_view and not tracker.expired):
        clusters = [b for b in blobs if is_cluster(b) and
                    (not official or not on_safe_floor(frame, b))]
        if clusters:
            cluster = max(clusters, key=lambda b: b.pixels())
            tracker.cluster_box = tuple(cluster.rect())
            flags = CLUSTER
            dx, dy = offset(cluster)
            pixels = cluster.pixels()
    if official:
        # Moving gimbal has no pitch feedback in TRACK. For a visible
        # 40 mm face estimate lateral clearance from apparent width.
        if not tracker.guide_view and not tracker.looking_up and not warning:
            if not tracker.mixed and hazard_close(frame, 0):
                side,dist = corner_hint(frame)
                return (0, side, dist, 0, HAZARD, 0)
            if flags == CLUSTER:
                end = joined_row_end(frame, cluster)
                if end and observe_zone(frame, team, None, tracker) is None:
                    return (1,end[0],end[1],end[2],TARGET|ROW_END,0)
            if flags == TARGET and tracker.locked and row_endpoint(target, candidates):
                # Prefer the right endpoint when both are valid. A 1 px
                # area difference must not mirror the entire manoeuvre.
                end = max(candidates, key=lambda b:b.rect()[0])
                if row_endpoint(end, candidates):
                    dx,dy = offset(end)
                    pixels = end.pixels()
                flags |= ROW_END
        flags |= warning
        # The bay remains observable even with the guide entirely out of frame.
        zone = observe_zone(frame, team, target.rect() if target is not None else None, tracker)
        if zone is not None:
            flags &= ~ROW_END
            zone_dx, inside = zone
            flags |= ZONE
            if inside:
                flags |= INSIDE
    return (int(tracker.locked or multiple), dx, dy, pixels, flags, zone_dx)


def paced_sender(write):
    def send(packet):
        for ch in packet:
            write(ch)
            start = time.ticks_us()
            # sleep_us() rounds up to a full millisecond on this Yahboom build.
            while time.ticks_diff(time.ticks_us(), start) < UART_GAP_US:
                pass
    return send


def open_uart():
    try:
        from ybUtils.YbUart import YbUart
    except ImportError:
        # Same Yahboom UART2 pins as k230_offline_lcd_uart.py.
        from machine import FPIOA, UART
        pins = FPIOA()
        pins.set_function(11, FPIOA.UART2_TXD)
        pins.set_function(12, FPIOA.UART2_RXD)
        port = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS,
                    parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
        return (lambda: port.read() if port.any() else None,
                paced_sender(lambda ch: port.write(ch.encode("ascii"))))
    port = YbUart(baudrate=115200)
    return port.read, paced_sender(port.send)


def run(red_zone_preview=False):
    from media.display import Display
    from media.media import MediaManager
    from media.sensor import Sensor
    zone_search = RedZoneSearch() if red_zone_preview else None
    if zone_search is None:
        read, send = open_uart()
    reader = CommandReader()
    tracker = GreenLock()
    session = 0
    seq = 0
    team = None
    sensor = Sensor(width=WIDTH, height=HEIGHT)
    try:
        sensor.reset()
        sensor.set_framesize(width=WIDTH, height=HEIGHT)
        sensor.set_pixformat(Sensor.RGB565)
        try:
            Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
        except Exception:
            Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
        MediaManager.init()
        sensor.run()
        last_send = time.ticks_ms()
        loop_cnt = 0
        while True:
            os.exitpoint()
            if loop_cnt and (loop_cnt & 7) == 0:
                gc.collect()
            loop_cnt += 1
            if zone_search is not None:
                frame = sensor.snapshot()
                start = time.ticks_us()
                dx, front, divider, corner, side = zone_search.update(frame)
                cost = time.ticks_diff(time.ticks_us(), start)
                if front is not None:
                    frame.draw_line(front[0] + front[1], color=(255, 0, 255))
                if divider is not None:
                    y = rail_y(front, divider)
                    frame.draw_cross(divider, y, color=(255, 255, 255))
                frame.draw_string_advanced(8, HEIGHT - 28, 20,
                                           "RED %s dx=%s side=%s %d us" %
                                           ("FINE" if zone_search.precise else "COARSE",
                                            dx, side or "?", cost), color=(255, 255, 0))
                Display.show_image(frame)
                continue
            for command, token in reader.feed(read()):
                if command in ("LOOK", "GUIDE", "DEEP", "LEFT", "RIGHT", "EDGE", "MIX", "MID", "TRACK", "FAN", "PAD", "RIM", "TIP", "KEEP", "CUT", "ZONE", "EMPTY", "DROP"):
                    if token != session:
                        continue
                    if command in ("ZONE", "EMPTY", "DROP"):
                        if tracker.delivery_view != command:
                            tracker.delivery_view = command
                            tracker.zone_box = None
                        continue
                    tracker.select_view(command)
                    continue
                if command == "STOP":
                    if token != session:
                        continue
                    team, session = None, 0
                elif token != session:
                    if command in ("CHECK_RED", "CHECK_BLUE"):
                        team = command[6:]
                    elif command != "CHECK":
                        team = command
                    elif team is None:
                        team = "DIRECT"
                    session = token
                else:
                    continue
                tracker = GreenLock(checking=command.startswith("CHECK"))
                seq = 0
            frame = sensor.snapshot()
            now = time.ticks_ms()
            if session:
                result = observe(frame, tracker, team, now, time.ticks_diff)
                _, dx, dy, pixels, flags, zone_dx = result
                box = (tracker.box if flags & TARGET and not tracker.looking_up else
                       tracker.cluster_box if flags & CLUSTER else None)
            else:
                # Larger targets retain immediate preview priority. Confirm
                # distant specks on three consecutive frames before reporting.
                blobs, candidates = green_blobs(frame, tracker)
                large = [b for b in candidates if min(b.rect()[2:]) >= 6]
                if large or not candidates:
                    if tracker.box is not None:
                        tracker = GreenLock()
                    candidates = large
                    if tracker.front_pair:
                        target = min(tracker.front_pair, key=lambda b: acquisition_rank(b, candidates))
                    else:
                        target = max(large, key=lambda b: b.pixels()) if large else None
                else:
                    target = tracker.update(candidates, now, time.ticks_diff)
                    if target is None and tracker.locked:
                        # Preview can start a fresh streak after a jump.
                        tracker = GreenLock()
                        tracker.update(candidates, now, time.ticks_diff)
                box = target.rect() if target else None
                flags = TARGET if target else 0
                dx = dy = pixels = zone_dx = 0
                if target:
                    dx, dy = offset(target)
                    pixels = target.pixels()
            if time.ticks_diff(now, last_send) >= SEND_MS:
                if session:
                    send(mission_frame(session, seq, result, tracker.delivery_view))
                else:
                    send(preview_frame(seq, target, len(candidates)))
                seq = (seq + 1) % 10000
                last_send = now
            if tracker.front_pair:
                for part in tracker.front_pair:
                    frame.draw_rectangle(list(part.rect()), color=(255, 185, 0))
            if box is not None:
                frame.draw_rectangle(list(box), color=(0, 255, 0))
            if tracker.zone_box is not None:
                frame.draw_rectangle(list(tracker.zone_box), color=(255, 50, 255))
            if not session or tracker.guide_view:
                preview_inside = not session and box is not None and in_guide(target, blobs)
                color = (0, 255, 0) if preview_inside else (255, 255, 0)
                frame.draw_rectangle(list(tracker.mouth_roi if session else GUIDE_ROI), color=color)
            frame.draw_cross(WIDTH // 2, HEIGHT // 2, color=(255, 255, 255))
            if not session:
                status = "GREEN" if box else "SEARCH"
            elif flags & OPPONENT:
                status = "OPPONENT"
            elif tracker.looking_up:
                status = "LOOK"
            elif flags & MULTI:
                status = "MULTI"
            elif tracker.expired:
                status = "EXPIRED"
            elif flags & INSIDE:
                status = "INSIDE"
            elif flags & SEATED:
                status = "IN GUIDE"
            elif flags & TARGET:
                status = "LOCK"
            elif flags & CLUSTER:
                status = "CLUSTER"
            elif tracker.locked:
                status = "LOST"
            else:
                status = "CHECK" if flags & WAIT else "SEARCH"
            frame.draw_string_advanced(8, 8, 20, "%s %s dx=%d dy=%d px=%d zone=%d" %
                                       (team or "PREVIEW", status, dx, dy, pixels, zone_dx),
                                       color=(255, 255, 0))
            Display.show_image(frame)
    finally:
        sensor.stop()
        Display.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()


if __name__ == "__main__":
    run(red_zone_preview=RED_ZONE_PREVIEW)
