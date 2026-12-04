# Lab 8: Autonomous Obstacle Avoidance (sensor-only robot)
import math
import random
import tkinter as tk
from tkinter import ttk, messagebox
from dataclasses import dataclass
from typing import Tuple

TITLE = "Lab 8: Autonomous Obstacle Avoidance"


# ---------------- settings (frozen dataclasses) ----------------
@dataclass(frozen=True)
class World:
    size: float = 240.0
    start: Tuple[float, float] = (15.0, 15.0)
    goal: Tuple[float, float] = (225.0, 225.0)
    obstacles: Tuple[Tuple[float, ...], ...] = (
        (48, 38, 20, 25), (95, 70, 28, 15), (150, 40, 18, 28),
        (60, 120, 25, 18), (125, 135, 18, 28), (170, 95, 15, 20),
        (95, 160, 28, 16),
    )


@dataclass(frozen=True)
class RobotSpec:
    radius: float = 7.0
    accel: float = 180.0
    max_turn: float = 3.2


@dataclass(frozen=True)
class SensorSpec:
    reach: float = 100.0
    avoid: float = 50.0
    angles_deg: Tuple[int, ...] = (-80, -40, 0, 40, 80)

    @property
    def angles(self):
        return [math.radians(a) for a in self.angles_deg]


@dataclass(frozen=True)
class Rules:
    goal_radius: float = 12.0
    goal_stop: float = 10.0
    time_limit: float = 120.0
    attempts: int = 3
    dt: float = 0.05


WORLD, BOT, SENSE, RULES = World(), RobotSpec(), SensorSpec(), Rules()
SENSOR_ANGLES = SENSE.angles

PRESETS = {
    "2. Preset A - Zig-zag": dict(
        start=(15, 120), goal=(225, 120),
        obstacles=[(62, 88, 30, 45), (100, 169, 45, 28), (144, 81, 28, 50),
                   (181, 169, 50, 30), (212, 88, 25, 40), (38, 188, 40, 25)]),
    "3. Preset B - Cluster": dict(
        start=(15, 15), goal=(225, 225),
        obstacles=[(88, 62, 45, 30), (125, 112, 30, 45), (81, 144, 35, 35),
                   (169, 131, 50, 28), (138, 188, 30, 40), (200, 75, 28, 45),
                   (50, 212, 45, 25)]),
}

# ---------------- colours / layout ----------------
BG, CARD = "white", "aliceblue"
TEXT, MUTED = "gray15", "slategray"
ACCENT, GOOD, WARN, BAD = "dodgerblue3", "forestgreen", "darkorange3", "firebrick"
GRID, BORDER = "gray90", "gray25"
OBST = "gray17"
START_COL, GOAL_COL, TRAIL_COL = "seagreen", "crimson", "royalblue"
ML, MT, S, MB, MR = 44, 14, 560, 34, 14
MONO = ("Courier New", 10)


# ---------------- helpers ----------------
def clip(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


class Rect:
    """Axis-aligned rectangle described by its centre and size."""

    def __init__(self, cx, cy, w, h):
        self.cx, self.cy, self.w, self.h = cx, cy, w, h
        self.left, self.right = cx - w / 2, cx + w / 2
        self.bottom, self.top = cy - h / 2, cy + h / 2

    def gap_to(self, p):
        dx = max(self.left - p[0], 0.0, p[0] - self.right)
        dy = max(self.bottom - p[1], 0.0, p[1] - self.top)
        return math.hypot(dx, dy)

    def ray_hit(self, x, y, ang, reach):
        dx, dy = math.cos(ang), math.sin(ang)
        t_near, t_far = 0.0, reach
        for pos, d, lo, hi in ((x, dx, self.left, self.right),
                               (y, dy, self.bottom, self.top)):
            if abs(d) < 1e-9:
                if pos < lo or pos > hi:
                    return None
            else:
                t1, t2 = (lo - pos) / d, (hi - pos) / d
                t_near = max(t_near, min(t1, t2))
                t_far = min(t_far, max(t1, t2))
        return t_near if t_far >= t_near else None

    def push_out(self, x, y, radius):
        qx, qy = clip(x, self.left, self.right), clip(y, self.bottom, self.top)
        dx, dy = x - qx, y - qy
        d = math.hypot(dx, dy)
        if d >= radius:
            return x, y, False
        if d > 1e-6:
            k = (radius - d) / d
            return x + dx * k, y + dy * k, True
        gaps = {"l": x - self.left, "r": self.right - x,
                "b": y - self.bottom, "t": self.top - y}
        side = min(gaps, key=gaps.get)
        if side == "l":
            x = self.left - radius
        elif side == "r":
            x = self.right + radius
        elif side == "b":
            y = self.bottom - radius
        else:
            y = self.top + radius
        return x, y, True


class Course:
    def __init__(self, name, start, goal, boxes):
        self.name = name
        self.start, self.goal = tuple(start), tuple(goal)
        self.boxes = [tuple(float(v) for v in b) for b in boxes]
        self.rects = [Rect(*b) for b in self.boxes]
        self.error = self._validate()

    def _validate(self):
        for label, p in (("Start", self.start), ("Goal", self.goal)):
            if any(r.gap_to(p) < BOT.radius + 4 for r in self.rects):
                return f"{label} is too close to an obstacle."
        return ""

    def scan(self, x, y, ang):
        best = SENSE.reach
        for r in self.rects:
            hit = r.ray_hit(x, y, ang, SENSE.reach)
            if hit is not None and hit < best:
                best = hit
        return best


def random_course(rng=None):
    rng = rng or random.Random()
    target = rng.randint(5, 8)
    placed = []
    for _ in range(2000):
        if len(placed) >= target:
            break
        w, h = rng.uniform(18, 55), rng.uniform(18, 55)
        cx, cy = rng.uniform(40, 200), rng.uniform(40, 200)
        cand = Rect(cx, cy, w, h)
        if cand.gap_to(WORLD.start) < BOT.radius + 55:
            continue
        if cand.gap_to(WORLD.goal) < BOT.radius + 55:
            continue
        crowded = False
        for o in placed:
            gap = max(abs(cx - o[0]) - (w + o[2]) / 2,
                      abs(cy - o[1]) - (h + o[3]) / 2)
            if gap < 30:
                crowded = True
                break
        if not crowded:
            placed.append((round(cx), round(cy), round(w), round(h)))
    return Course("Random", WORLD.start, WORLD.goal, placed)


# ---------------- robot + simulation ----------------
class Simulation:
    def __init__(self, course, vmax=30.0, noise=0.0):
        self.course, self.vmax, self.noise = course, vmax, noise
        self.rng = random.Random()
        self.x, self.y = course.start
        gx, gy = course.goal
        self.theta = math.atan2(gy - self.y, gx - self.x)
        self.v = 0.0
        self.t = 0.0
        self.hits = 0
        self.touching = False
        self.finished = False
        self.status = "Running"
        self.mode = "Go to goal"
        self.reads = [SENSE.reach] * len(SENSOR_ANGLES)
        self.ahead = SENSE.reach
        self.side = 0
        self.escape_left = 0.0
        self.checkpoint = (self.x, self.y)
        self.checkpoint_t = 0.0

    @property
    def to_goal(self):
        return distance((self.x, self.y), self.course.goal)

    def _sense(self):
        out = []
        for a in SENSOR_ANGLES:
            d = self.course.scan(self.x, self.y, self.theta + a)
            if self.noise > 0:
                d = clip(d + self.rng.gauss(0, self.noise), 0, SENSE.reach)
            out.append(d)
        self.reads = out
        self.ahead = out[2]

    def _left_right_space(self):
        return sum(self.reads[3:]), sum(self.reads[:2])

    def _check_stuck(self):
        if self.t - self.checkpoint_t < 3.0:
            return
        moved = distance((self.x, self.y), self.checkpoint)
        if moved < 6.0 and self.to_goal > 20 and self.escape_left <= 0:
            self.escape_left = 1.2
            left, right = self._left_right_space()
            self.side = 1 if left >= right else -1
        self.checkpoint, self.checkpoint_t = (self.x, self.y), self.t

    def _decide(self, heading_err):
        if self.escape_left > 0:
            self.escape_left -= RULES.dt
            self.mode = "Escaping"
            return -0.4 * self.vmax, self.side * BOT.max_turn

        av = clip(1.4 * self.vmax, SENSE.avoid, 75.0)
        closest = min(self.reads)

        if closest >= av:
            self.mode = "Go to goal"
            self.side = 0
            return self.vmax * max(0.3, math.cos(heading_err)), 3.0 * heading_err

        self.mode = "Avoiding"
        if self.side == 0 and self.ahead < av:
            left, right = self._left_right_space()
            self.side = 1 if left >= right else -1

        best_i, best_score = 2, -1e9
        for i, a in enumerate(SENSOR_ANGLES):
            openness = self.reads[i] / SENSE.reach
            alignment = 1.0 - abs(wrap(a - heading_err)) / math.pi
            score = openness + 0.5 * alignment
            if self.side and a * self.side > 0:
                score += 0.15
            if score > best_score:
                best_i, best_score = i, score

        target = SENSOR_ANGLES[best_i]
        blend = clip(closest / av, 0, 1)
        omega = 3.0 * target + 0.6 * heading_err * blend
        speed = self.vmax * clip(self.ahead / av, 0.3, 1.0)
        return speed, omega

    def step(self):
        if self.finished:
            return
        dt = RULES.dt
        gx, gy = self.course.goal
        self._sense()
        heading_err = wrap(math.atan2(gy - self.y, gx - self.x) - self.theta)
        self._check_stuck()
        v_cmd, omega = self._decide(heading_err)

        if v_cmd > 0:
            v_cmd = min(v_cmd, 10 + 1.4 * self.to_goal)
            if self.ahead < 14:
                v_cmd = min(v_cmd, 6.0)

        omega = clip(omega, -BOT.max_turn, BOT.max_turn)
        self.v += clip(v_cmd - self.v, -BOT.accel * dt, BOT.accel * dt)
        self.theta = wrap(self.theta + omega * dt)
        self.x += self.v * math.cos(self.theta) * dt
        self.y += self.v * math.sin(self.theta) * dt
        self.t += dt

        lo, hi = BOT.radius, WORLD.size - BOT.radius
        self.x, self.y = clip(self.x, lo, hi), clip(self.y, lo, hi)
        self._collide()
        self._check_end()

    def _collide(self):
        contact = False
        for r in self.course.rects:
            self.x, self.y, hit = r.push_out(self.x, self.y, BOT.radius)
            contact = contact or hit
        if contact and not self.touching:
            self.hits += 1
        self.touching = contact

    def _check_end(self):
        if self.to_goal < RULES.goal_stop:
            self.status, self.finished, self.v = "Goal reached", True, 0.0
        elif self.t >= RULES.time_limit:
            self.status, self.finished, self.v = "Time out", True, 0.0

    def stop(self):
        if not self.finished:
            self.status, self.finished, self.v = "Stopped", True, 0.0

    def score(self):
        limit = RULES.time_limit
        reached = self.status == "Goal reached"
        goal_pts = 40.0 if reached else 0.0
        hit_pts = max(0.0, 30.0 - 10.0 * self.hits)
        time_pts = 15.0 * clip((limit - self.t) / (limit - 30.0), 0, 1) if reached else 0.0
        pos_pts = 10.0 * clip((40.0 - self.to_goal) / 30.0, 0, 1)
        total = goal_pts + hit_pts + time_pts + pos_pts
        return dict(total=round(total), hits=self.hits, time=self.t,
                    final=(self.x, self.y), reached=reached)


# ---------------- setup dialog ----------------
class SetupDialog(tk.Toplevel):
    def __init__(self, parent, start, goal, obstacles):
        super().__init__(parent)
        self.title("Course inputs")
        self.configure(bg=BG, padx=18, pady=16)
        self.resizable(False, False)
        self.transient(parent)
        self.result = None

        lab = dict(bg=BG, fg=TEXT, font=("Segoe UI", 10))
        ent = dict(bg="white", fg=TEXT, insertbackground=TEXT, relief="solid",
                   bd=1, width=8, font=("Courier New", 11))

        tk.Label(self, text="Set up your obstacle course", bg=BG, fg=ACCENT,
                 font=("Segoe UI Semibold", 14)).grid(row=0, column=0,
                                                      columnspan=3, sticky="w")
        tk.Label(self, text=f"Arena is 0 - {WORLD.size:.0f} cm in both X and Y.",
                 bg=BG, fg=MUTED, font=("Segoe UI", 9)).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(0, 10))

        self.fields = {}
        rows = (("Start position (x y)", "start", start),
                ("Goal position (x y)", "goal", goal))
        for r, (label, key, val) in enumerate(rows, start=2):
            tk.Label(self, text=label, **lab).grid(row=r, column=0, sticky="w", pady=4)
            ex, ey = tk.Entry(self, **ent), tk.Entry(self, **ent)
            ex.insert(0, f"{val[0]:g}")
            ey.insert(0, f"{val[1]:g}")
            ex.grid(row=r, column=1, padx=(10, 4))
            ey.grid(row=r, column=2)
            self.fields[key] = (ex, ey)

        tk.Label(self, text="Number of obstacles", **lab).grid(
            row=4, column=0, sticky="w", pady=4)
        self.count = tk.Entry(self, **ent)
        self.count.insert(0, str(len(obstacles)))
        self.count.grid(row=4, column=1, padx=(10, 4))

        tk.Label(self, text="Obstacle positions - one 'x y width height' per line",
                 **lab).grid(row=5, column=0, columnspan=3, sticky="w", pady=(10, 2))
        self.box = tk.Text(self, width=34, height=8, bg="white", fg=TEXT,
                           insertbackground=TEXT, relief="solid", bd=1,
                           font=("Courier New", 11))
        self.box.insert("1.0", "\n".join(
            f"{o[0]:g} {o[1]:g} {o[2]:g} {o[3]:g}" for o in obstacles))
        self.box.grid(row=6, column=0, columnspan=3, sticky="ew")

        self.msg = tk.Label(self, text="", bg=BG, fg=GOAL_COL, font=("Segoe UI", 9),
                            wraplength=360, justify="left")
        self.msg.grid(row=7, column=0, columnspan=3, sticky="w", pady=(8, 0))

        bar = tk.Frame(self, bg=BG)
        bar.grid(row=8, column=0, columnspan=3, sticky="e", pady=(10, 0))
        tk.Button(bar, text="Cancel", command=self.destroy, bg=CARD, fg=TEXT,
                  relief="flat", padx=14, pady=5, bd=0,
                  font=("Segoe UI", 10)).pack(side="left", padx=6)
        tk.Button(bar, text="Load course", command=self._submit, bg=ACCENT,
                  fg="white", relief="flat", padx=14, pady=5, bd=0,
                  font=("Segoe UI Semibold", 10)).pack(side="left")

        self.bind("<Return>", lambda _e: self._submit())
        self.update_idletasks()
        self.geometry(f"+{parent.winfo_rootx() + 80}+{parent.winfo_rooty() + 60}")
        self.wait_visibility()
        self.grab_set()

    def _point(self, key, name):
        size = WORLD.size
        try:
            x = float(self.fields[key][0].get())
            y = float(self.fields[key][1].get())
        except ValueError:
            raise ValueError(f"{name}: please type two numbers.")
        if not (0 <= x <= size and 0 <= y <= size):
            raise ValueError(f"{name} must be inside the arena (0 - {size:.0f}).")
        return x, y

    def _read_obstacles(self, expected):
        size = WORLD.size
        rows = [ln.replace(",", " ").split()
                for ln in self.box.get("1.0", "end").splitlines() if ln.strip()]
        if len(rows) != expected:
            raise ValueError(f"You said {expected} obstacles but typed {len(rows)} positions.")
        found = []
        for i, parts in enumerate(rows, 1):
            if len(parts) not in (2, 4):
                raise ValueError(f"Obstacle {i}: type 'x y' or 'x y width height'.")
            try:
                nums = [float(p) for p in parts]
            except ValueError:
                raise ValueError(f"Obstacle {i}: numbers only.")
            x, y = nums[0], nums[1]
            w, h = (40.0, 40.0) if len(nums) == 2 else (nums[2], nums[3])
            if not (0 <= x <= size and 0 <= y <= size):
                raise ValueError(f"Obstacle {i} must be inside the arena.")
            if not (10 <= w <= 80 and 10 <= h <= 80):
                raise ValueError(f"Obstacle {i}: width and height must be 10-80 cm.")
            found.append((x, y, w, h))
        return found

    def _submit(self):
        try:
            start, goal = self._point("start", "Start"), self._point("goal", "Goal")
            if distance(start, goal) < 30:
                raise ValueError("Start and goal are too close together.")
            try:
                n = int(float(self.count.get()))
            except ValueError:
                raise ValueError("Number of obstacles must be a whole number.")
            if not 0 <= n <= 20:
                raise ValueError("Number of obstacles must be between 0 and 20.")
            obs = self._read_obstacles(n)
            problem = Course("check", start, goal, obs).error
            if problem:
                raise ValueError(problem + " Move the start, goal or an obstacle.")
        except ValueError as exc:
            self.msg.config(text=str(exc))
            return
        self.result = (start, goal, obs)
        self.destroy()


# ---------------- main application ----------------
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(TITLE)
        self.configure(bg=BG)
        self.resizable(False, False)

        self.custom = dict(start=WORLD.start, goal=WORLD.goal,
                           obstacles=list(WORLD.obstacles))
        self.course = self.sim = self.last_pt = None
        self.attempt = 0
        self.records = [None] * RULES.attempts

        self.var_speed = tk.DoubleVar(value=30)
        self.var_noise = tk.DoubleVar(value=0)
        self.names = ["1. Custom (my inputs)", *PRESETS.keys(), "4. Random (bonus)"]
        self.var_course = tk.StringVar(value=self.names[0])
        self.prev_choice = self.names[0]

        self._build_ui()
        self.after(150, self._startup)
        self.after(20, self._tick)

    def _button(self, parent, text, cmd, bg):
        return tk.Button(parent, text=text, command=cmd, bg=bg, fg=TEXT,
                         relief="flat", bd=0, activebackground="#dbe7fb",
                         cursor="hand2", font=("Segoe UI", 9), padx=6, pady=4,
                         highlightthickness=1, highlightbackground="#d5dce8")

    def _slider(self, parent, text, var, lo, hi, res, fmt):
        lbl = tk.Label(parent, text=text, bg=BG, fg=TEXT, font=("Segoe UI", 9))
        lbl.pack(anchor="w", pady=(6, 0))
        tk.Scale(parent, variable=var, from_=lo, to=hi, resolution=res,
                 orient="horizontal", showvalue=False, bg=BG,
                 troughcolor="#d5dce8", highlightthickness=0, bd=0,
                 activebackground=ACCENT, sliderrelief="flat", length=250,
                 command=lambda v: lbl.config(text=fmt % float(v))).pack(anchor="w")

    def _build_ui(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TCombobox", fieldbackground="white", background=CARD,
                        foreground=TEXT, arrowcolor=TEXT, bordercolor="#c5cddb")
        style.map("TCombobox", fieldbackground=[("readonly", "white")],
                  foreground=[("readonly", TEXT)])
        style.configure("TSeparator", background="#d5dce8")

        left = tk.Frame(self, bg=BG)
        left.pack(side="left", padx=(12, 6), pady=12)
        self.canvas = tk.Canvas(left, width=ML + S + MR, height=MT + S + MB,
                                bg=BG, highlightthickness=0)
        self.canvas.pack()

        right = tk.Frame(self, bg=BG)
        right.pack(side="left", fill="y", padx=(6, 16), pady=12)

        tk.Label(right, text="Course:", bg=BG, fg=TEXT,
                 font=("Segoe UI Semibold", 10)).pack(anchor="w")
        self.combo = ttk.Combobox(right, textvariable=self.var_course,
                                  values=self.names, state="readonly",
                                  font=("Segoe UI", 10), width=26)
        self.combo.pack(anchor="w", pady=(2, 4))
        self.combo.bind("<<ComboboxSelected>>", self._on_choice)

        pair = tk.Frame(right, bg=BG)
        pair.pack(fill="x", pady=(0, 4))
        self._button(pair, "Edit inputs...", self._edit_inputs, CARD).pack(
            side="left", expand=True, fill="x", padx=(0, 3))
        self._button(pair, "New random", self._new_random, CARD).pack(
            side="left", expand=True, fill="x", padx=(3, 0))

        ttk.Separator(right, orient="horizontal").pack(fill="x", pady=8)
        for text, cmd, col in (("Attempt finished", self._finish, "#e3f6e8"),
                               ("Retry this attempt", self._retry, CARD),
                               ("Next attempt", self._next, "#e3eefc"),
                               ("Reset all attempts", self._reset_all, "#fde8e8")):
            self._button(right, text, cmd, col).pack(fill="x", pady=2)

        self._slider(right, "Speed  (30 cm/s)", self.var_speed, 10, 60, 1,
                     "Speed  (%.0f cm/s)")
        self._slider(right, "Sensor noise (cm)   (0.0)", self.var_noise, 0, 5, 0.1,
                     "Sensor noise (cm)   (%.1f)")
        ttk.Separator(right, orient="horizontal").pack(fill="x", pady=8)

        grid = tk.Frame(right, bg=BG)
        grid.pack(anchor="w")
        rows = [("Attempt", "attempt"), ("Status", "status"), ("Mode", "mode"),
                ("Time", "time"), ("x", "x"), ("y", "y"), ("Heading", "head"),
                ("Ahead", "ahead"), ("To goal", "togoal"), ("Hits", "hits")]
        self.sv, self.labels = {}, {}
        for r, (title, key) in enumerate(rows):
            tk.Label(grid, text=f"{title:<8}:", bg=BG, fg=TEXT, font=MONO,
                     anchor="w").grid(row=r, column=0, sticky="w")
            self.sv[key] = tk.StringVar()
            self.labels[key] = tk.Label(grid, textvariable=self.sv[key], bg=BG,
                                        fg=TEXT, font=MONO, anchor="w")
            self.labels[key].grid(row=r, column=1, sticky="w")

        ttk.Separator(right, orient="horizontal").pack(fill="x", pady=8)
        self.score_var = tk.StringVar()
        tk.Label(right, textvariable=self.score_var, bg=BG, fg=TEXT, font=MONO,
                 justify="left", anchor="w").pack(anchor="w")

    def px(self, x):
        return ML + x * S / WORLD.size

    def py(self, y):
        return MT + (WORLD.size - y) * S / WORLD.size

    def pr(self, r):
        return r * S / WORLD.size

    def _startup(self):
        if not self._open_dialog():
            self.var_course.set(self.names[1])
            self._load(self._preset(self.names[1]))
        self.prev_choice = self.var_course.get()

    def _open_dialog(self):
        dlg = SetupDialog(self, self.custom["start"], self.custom["goal"],
                          self.custom["obstacles"])
        self.wait_window(dlg)
        if dlg.result is None:
            return False
        start, goal, obs = dlg.result
        self.custom = dict(start=start, goal=goal, obstacles=obs)
        self.var_course.set(self.names[0])
        self._load(Course("Custom", start, goal, obs))
        return True

    def _preset(self, name):
        p = PRESETS[name]
        return Course(name, p["start"], p["goal"], p["obstacles"])

    def _on_choice(self, _e=None):
        choice, ok = self.var_course.get(), True
        if choice == self.names[0]:
            ok = self._open_dialog()
        elif choice in PRESETS:
            self._load(self._preset(choice))
        else:
            self._load(random_course())
        if ok:
            self.prev_choice = self.var_course.get()
        else:
            self.var_course.set(self.prev_choice)

    def _edit_inputs(self):
        self._open_dialog()
        self.prev_choice = self.var_course.get()

    def _new_random(self):
        self.var_course.set(self.names[-1])
        self.prev_choice = self.names[-1]
        self._load(random_course())

    def _load(self, course):
        self.course = course
        if course.error:
            messagebox.showwarning("Course", course.error)
        self.records = [None] * RULES.attempts
        self.attempt = 0
        self._draw_static()
        self._new_attempt()

    def _new_attempt(self):
        self.sim = Simulation(self.course, self.var_speed.get(), self.var_noise.get())
        self.canvas.delete("trail")
        self.last_pt = (self.sim.x, self.sim.y)
        self._draw_robot()
        self._refresh()

    def _draw_static(self):
        c, size = self.canvas, WORLD.size
        c.delete("all")
        c.create_rectangle(ML, MT, ML + S, MT + S, fill="white", outline=BORDER, width=2)
        for v in range(0, int(size) + 1, 25):
            if 0 < v < size:
                c.create_line(self.px(v), MT, self.px(v), MT + S, fill=GRID)
                c.create_line(ML, self.py(v), ML + S, self.py(v), fill=GRID)
            c.create_text(self.px(v), MT + S + 13, text=str(v), fill=MUTED,
                          font=("Segoe UI", 8))
            c.create_text(ML - 15, self.py(v), text=str(v), fill=MUTED,
                          font=("Segoe UI", 8))
        for r in self.course.rects:
            c.create_rectangle(self.px(r.left), self.py(r.top),
                               self.px(r.right), self.py(r.bottom),
                               fill=OBST, outline=OBST, width=2)
        sx, sy = self.course.start
        c.create_oval(self.px(sx) - 8, self.py(sy) - 8, self.px(sx) + 8,
                      self.py(sy) + 8, fill=START_COL, outline=START_COL)
        c.create_text(self.px(sx) + 6, self.py(sy) + 20, text="Start",
                      fill=START_COL, font=("Segoe UI Semibold", 10))
        gx, gy = self.course.goal
        gr = self.pr(RULES.goal_radius)
        c.create_oval(self.px(gx) - gr, self.py(gy) - gr, self.px(gx) + gr,
                      self.py(gy) + gr, outline=GOAL_COL, width=1, dash=(4, 3))
        c.create_oval(self.px(gx) - 3, self.py(gy) - 3, self.px(gx) + 3,
                      self.py(gy) + 3, fill=GOAL_COL, outline="")
        c.create_text(self.px(gx), self.py(gy) - gr - 9, text="Goal",
                      fill=GOAL_COL, font=("Segoe UI Semibold", 10))

    def _draw_robot(self):
        s, c = self.sim, self.canvas
        c.delete("robot")
        x, y, rr = self.px(s.x), self.py(s.y), self.pr(BOT.radius)
        c.create_oval(x - rr, y - rr, x + rr, y + rr, fill="#2f8fd8",
                      outline="#1f2937", width=2, tags="robot")
        c.tag_raise("robot")

    def _tick(self):
        s = self.sim
        if s and not s.finished:
            s.vmax, s.noise = self.var_speed.get(), self.var_noise.get()
            s.step()
            self.canvas.create_line(self.px(self.last_pt[0]), self.py(self.last_pt[1]),
                                    self.px(s.x), self.py(s.y), fill=TRAIL_COL,
                                    width=2, capstyle="round", tags="trail")
            self.last_pt = (s.x, s.y)
            self._draw_robot()
            self._refresh()
            if s.finished:
                self._record()
        self.after(20, self._tick)

    def _record(self):
        if self.records[self.attempt] is None:
            self.records[self.attempt] = self.sim.score()
        self._refresh()

    def _finish(self):
        if self.sim:
            self.sim.stop()
            self._record()

    def _retry(self):
        self.records[self.attempt] = None
        self._new_attempt()

    def _next(self):
        if self.sim and self.records[self.attempt] is None:
            self.sim.stop()
            self._record()
        if self.attempt >= RULES.attempts - 1:
            messagebox.showinfo("Attempts", f"All {RULES.attempts} attempts are used.\n"
                                "Press 'Reset all attempts' to start over.")
            return
        self.attempt += 1
        self._new_attempt()

    def _reset_all(self):
        self.records = [None] * RULES.attempts
        self.attempt = 0
        self._new_attempt()

    def _refresh(self):
        s = self.sim
        if not s:
            return
        sv = self.sv
        sv["attempt"].set(f"{self.attempt + 1} of {RULES.attempts}")
        sv["status"].set(s.status)
        colours = {"Running": WARN, "Goal reached": GOOD, "Time out": BAD}
        self.labels["status"].config(fg=colours.get(s.status, MUTED))
        sv["mode"].set(s.mode)
        sv["time"].set(f"{s.t:5.1f} s (limit {RULES.time_limit:.0f})")
        sv["x"].set(f"{s.x:6.1f} cm")
        sv["y"].set(f"{s.y:6.1f} cm")
        sv["head"].set(f"{math.degrees(s.theta) % 360:6.1f} deg")
        sv["ahead"].set(f"{s.ahead:6.1f} cm" if s.ahead < SENSE.reach
                        else f"  >{SENSE.reach:.0f} cm")
        sv["togoal"].set(f"{s.to_goal:6.1f} cm")
        sv["hits"].set(str(s.hits))
        self.labels["hits"].config(fg=BAD if s.hits else TEXT)

        lines, best = ["SCORES  (best attempt counts)"], None
        for i, rec in enumerate(self.records, 1):
            if rec is None:
                continue
            lines.append(f"#{i}: {rec['total']}/95  hits {rec['hits']}  {rec['time']:.1f}s")
            lines.append(f"    final pos ({rec['final'][0]:.0f}, {rec['final'][1]:.0f})")
            best = rec["total"] if best is None else max(best, rec["total"])
        if best is None:
            lines.append("(no attempt finished yet)")
        else:
            lines.append(f"Best: {best}/95" + ("  (+5 code marks)" if best >= 95 else ""))
        self.score_var.set("\n".join(lines))


if __name__ == "__main__":
    App().mainloop()