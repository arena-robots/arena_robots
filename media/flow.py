"""Draws the data flow of arena_robots from the robot files, wide and tall, light and dark: flow.py"""

from pathlib import Path

from extract import actions, robots

HERE = Path(__file__).parent
DATA, ACTIONS = robots(), actions()
KINDS = {
    "sensor": ("#b96a00", "#f0a030"),
    "drive": ("#0a58ca", "#6ea8fe"),
    "walk": ("#8a3ab9", "#cf8bf3"),
    "arm": ("#1a7f4b", "#3fc380"),
    "fact": ("#0b7285", "#3bc9db"),
}
LANES = {
    "scan": ("2D Scan", "sensor"),
    "cloud": ("3D Lidar", "sensor"),
    "rgb": ("RGB", "sensor"),
    "depth": ("Depth", "sensor"),
    "imu": ("IMU", "sensor"),
    "contact": ("Contact", "sensor"),
    "diff": ("Differential", "drive"),
    "mecanum": ("Mecanum", "drive"),
    "swerve": ("Swerve", "drive"),
    "omni": ("Omni Wheels", "drive"),
    "ackermann": ("Ackermann", "drive"),
    "gait": ("Gait", "walk"),
    "policy": ("Walking Policy", "walk"),
    "stairs": ("Stairs", "walk"),
    "arm": ("Arm", "arm"),
    "gripper": ("Gripper", "arm"),
    "lift": ("Lift", "arm"),
    "power": ("Power", "fact"),
    "acoustics": ("Noise", "fact"),
}
ROBOTS = [
    [
        ("jackal", "Jackal"),
        ("husky", "Husky"),
        ("dingo", "Dingo"),
        ("boxer", "Boxer"),
        ("ridgeback", "Ridgeback"),
        ("turtlebot", "TurtleBot 4"),
        ("temi", "temi"),
        ("p3at", "Pioneer 3-AT"),
        ("rbtheron", "RB-Theron"),
        ("rbsummit", "RB-Summit"),
        ("rbkairos", "RB-Kairos"),
        ("rbrobout", "RB-Robout"),
        ("rbvogui", "RB-Vogui"),
        ("mpo700", "MPO-700"),
        ("rskomnidirectional", "RSK"),
        ("f1tenth", "F1TENTH"),
    ],
    [
        ("tiago", "TIAGo"),
        ("ridgeback_plus", "Ridgeback Plus"),
        ("rbkairos_plus", "RB-Kairos Plus"),
        ("rbvogui_plus", "RB-Vogui Plus"),
        ("fr3", "FR3"),
    ],
    [("WLP311D", "WLP311D"), ("WLP311E", "WLP311E"), ("go1", "Go1"), ("a1", "A1")],
    [("g1", "G1"), ("h1", "H1"), ("h1_2", "H1-2")],
]
named = {n for g in ROBOTS for n, _ in g}
ROBOTS = [[(n, s) for n, s in g if n in DATA] for g in ROBOTS]
for name in sorted(set(DATA) - named):
    has = set(DATA[name]["has"])
    ROBOTS[1 if "arm" in has else 2 if {"gait", "policy"} & has else 0].append(
        (name, name)
    )
S, D, W, M = [
    [k for k in LANES if LANES[k][1] == kind]
    for kind in ("sensor", "drive", "walk", "arm")
]
BASE = [*D, "gait", "policy"]
FREE = [k for k in BASE if k != "ackermann"]
# what each consumer reads, from its code: lanes, facts derived from the URDF
USERS = [
    [
        ("Isaac Sim", S + BASE + M, ["limits"]),
        ("Gazebo", S + BASE + M, ["limits"]),
        ("MuJoCo", S + BASE + M, ["limits"]),
        (
            "flatsim",
            ["scan", "cloud", "depth", "imu", *D, *M],
            ["outline", "turning", "lidar"],
        ),
    ],
    [
        ("ros2_control", BASE + M, ["wheels"]),
    ],
    [
        ("Nav2", ["scan", "cloud", "depth", *BASE], ["outline", "turning"]),
        (
            "Mesh Navigation",
            ["scan", "cloud", "depth", *FREE, "stairs"],
            ["outline", "height", "lidar"],
        ),
        ("arena_planners", ["scan", "rgb", "depth", *FREE], ["outline", "lidar"]),
        (
            "rosnav_rl",
            ["scan", "rgb", *FREE, "arm", "gripper"],
            ["limits", "outline", "lidar"],
        ),
    ],
    [
        ("Grasp and Lift", ["gripper", "lift"], ["limits"]),
        ("MoveIt Servo", ["arm"], ["limits"]),
        ("MoveIt", ["arm"], ["limits"]),
    ],
    [
        (
            "RL Training",
            ["scan", "rgb", "contact", *BASE, "arm", "gripper"],
            ["limits", "outline", "turning", "lidar"],
        ),
    ],
    [
        ("Evaluation", ["power", "acoustics"], ["outline", "wheels", "mass"]),
    ],
]
# the files USERS and the facts are read from
PACKAGE = "arena_robots/arena_robots/"
CODE = {
    "Isaac Sim": ["served_urdf.py", "Sensor.py"],
    "Gazebo": ["served_urdf.py", "Sensor.py"],
    "MuJoCo": ["served_urdf.py", "Sensor.py"],
    "flatsim": ["served_urdf.py", "Sensor.py", "caps.py"],
    "ros2_control": ["Robot.py", "catalog.py"],
    "Nav2": ["nav2.py", "bringup/mobile/nav2.py"],
    "Mesh Navigation": ["bringup/mobile/meshnav.py", "meshnav_obstacles.py"],
    "arena_planners": ["bringup/mobile/drl.py"],
    "rosnav_rl": ["bringup/mobile/rosnav_rl.py"],
    "MoveIt": ["moveit_factory.py", "bringup/arm/moveit.py"],
    "MoveIt Servo": ["moveit_factory.py"],
    "Grasp and Lift": ["bringup/gripper/direct.py", "bringup/lift/direct.py"],
    "RL Training": ["caps.py"],
    "Evaluation": ["power_publisher.py", "acoustics_publisher.py"],
    "URDF Facts": ["urdf_facts.py"],
    "Task Server": ["task_server.py", "task_kinds.py"],
}
assert {*CODE} == {u[0] for g in USERS for u in g} | {"URDF Facts", "Task Server"}
FACT_ROWS = [["limits", "outline", "height", "mass"], ["turning", "wheels", "lidar"]]
FACTS = {
    "limits": "Joint Limits",
    "outline": "Footprint",
    "height": "Body Height",
    "turning": "Turning Radius",
    "lidar": "Lidar Geometry",
    "wheels": "Wheel Geometry",
    "mass": "Mass",
}
WORK = {
    "turning": "drive",
    "wheels": "drive",
    "lidar": "sensor",
}  # what a fact is about, the others are the whole body
# what runs the actions of a capability, and their color
RUNS = {
    "mobile": (["Nav2", "Mesh Navigation", "arena_planners"], "drive"),
    "gripper": (["Grasp and Lift"], "arm"),
    "lift": (["Grasp and Lift"], "arm"),
    "arm": (["MoveIt"], "arm"),
}
ROS = "ROS\u00a02 Actions"
SPELLED = {"goto_pose": "Go to Pose"}
CHARS = [*map(chr, range(32, 127)), "\u03c0", "\u03c9"]
# advance widths in 1/1000 em, regular and semibold
# fmt: off
ADVANCES = [dict(zip(CHARS, widths, strict=True)) for widths in (
    [274, 284, 392, 591, 539, 818, 800, 230, 302, 302, 417, 684, 217, 400, 217, 390, 539, 539, 539, 539, 539, 539, 539, 539, 539, 539, 217, 217, 684, 684, 684, 448, 955, 645, 573, 619, 701, 506, 488, 686, 710, 266, 357, 580, 471, 898, 748, 754, 560, 754, 598, 531, 524, 687, 621, 934, 590, 553, 570, 302, 379, 302, 684, 415, 268, 509, 588, 462, 589, 523, 313, 589, 566, 242, 242, 497, 242, 861, 566, 586, 588, 589, 348, 424, 339, 566, 479, 723, 459, 484, 452, 302, 239, 302, 684, 627, 808],
    [275, 304, 438, 591, 555, 840, 715, 258, 332, 332, 434, 694, 241, 402, 241, 414, 555, 402, 555, 555, 576, 555, 558, 536, 555, 558, 241, 241, 694, 694, 694, 444, 955, 671, 604, 621, 717, 518, 502, 697, 735, 292, 396, 611, 489, 924, 767, 756, 584, 756, 623, 544, 552, 703, 642, 966, 619, 577, 587, 332, 405, 332, 694, 415, 289, 522, 603, 470, 603, 531, 345, 603, 582, 261, 261, 525, 261, 886, 583, 597, 603, 603, 370, 431, 361, 583, 507, 756, 501, 508, 464, 332, 278, 332, 694, 656, 819],
)]
# fmt: on
FONT = "-apple-system,BlinkMacSystemFont,Segoe UI,Noto Sans,Helvetica,Arial,sans-serif"


def text_width(s: str, size: float, weight: int = 400) -> float:
    """Width of s by the ADVANCES table, the same on every machine."""
    return (
        sum(ADVANCES[weight >= 600].get(c, 600) for c in s.replace("\u00a0", " "))
        * size
        / 1000
    )


def fixed_width(s: str, size: float, weight: int = 400) -> str:
    """SVG attributes that hold a text at its `text_width` in whatever font the viewer has."""
    return f'textLength="{text_width(s, size, weight):.1f}" lengthAdjust="spacingAndGlyphs"'


def mix(a, b, part):
    """Color `a` at `part` over color `b`."""
    return "#" + "".join(
        f"{round(int(a[i : i + 2], 16) * part + int(b[i : i + 2], 16) * (1 - part)):02x}"
        for i in (1, 3, 5)
    )


class Svg:
    def __init__(self, dark):
        self.ink, self.soft, self.bg, self.box, self.edge, self.rule, self.red = (
            (
                "#e6edf3",
                "#9aa4ae",
                "#0d1117",
                "#11161d",
                "#343c47",
                "#39424e",
                "#c8202a",
            )
            if dark
            else (
                "#17181b",
                "#5c6168",
                "#ffffff",
                "#fcfbfa",
                "#d6cfcc",
                "#cfc8c5",
                "#b00000",
            )
        )
        self.kind = {k: v[dark] for k, v in KINDS.items()}
        self.tint = {
            k: mix(c, self.bg, 0.2 if dark else 0.12) for k, c in self.kind.items()
        }
        self.col = {k: self.kind[v[1]] for k, v in LANES.items()}
        self.o = []
        self.boxes, self.texts = [], []

    def text(
        self,
        x,
        y,
        s,
        size=17,
        fill=None,
        anchor="start",
        weight=400,
        turn=None,
        halo=True,
    ):
        long, back = (
            text_width(s, size, weight),
            {"start": 0, "middle": 0.5, "end": 1}[anchor],
        )
        a, up, down = -back * long, 0.72 * size, 0.2 * size
        self.texts.append(
            (s, x - up, y - a - long, x + down, y - a)
            if turn
            else (s, x + a, y - up, x + a + long, y + down)
        )
        at = (
            f'transform="translate({x} {y}) rotate({turn})"'
            if turn
            else f'x="{x}" y="{y}"'
        )
        self.o.append(
            f'<text {at} font-size="{size}" fill="{fill or self.ink}" text-anchor="{anchor}" font-weight="{weight}" stroke="{self.bg}" stroke-width="{5 if halo else 0}" paint-order="stroke" stroke-linejoin="round" {fixed_width(s, size, weight)}>{s}</text>'
        )

    def line(self, d, color=None, w=4.5):
        self.o.append(
            f'<path d="{d}" fill="none" stroke="{color or self.ink}" stroke-width="{w}" stroke-linejoin="round"/>'
        )

    def node(self, x, y, w, s, h=32, sub=None, size=17, kind=None, name=None):
        self.boxes.append((f"box {name or s}", x, y - h / 2, x + w, y + h / 2))
        self.o.append(
            f'<rect x="{x}" y="{y - h / 2}" width="{w}" height="{h}" rx="5" fill="{self.tint[kind] if kind else self.box}" stroke="{self.kind[kind] if kind else self.edge}" stroke-width="1.8"/>'
        )
        if s:
            self.text(
                x + w / 2,
                y + (-2 if sub else 5.5),
                s,
                size,
                anchor="middle",
                weight=500,
                halo=False,
            )
        if sub:
            self.text(x + w / 2, y + 15, sub, 14, self.soft, "middle", halo=False)

    def bar(self, x, y, w, h, s, turn=False, size=17):
        self.boxes.append((f"bar {s}", x, y, x + w, y + h))
        self.o.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="5" fill="{self.red}"/>'
        )
        dx, dy = (6, 0) if turn else (0, 6)
        self.text(
            x + w / 2 + dx,
            y + h / 2 + dy,
            s,
            size,
            "#fff",
            "middle",
            600,
            -90 if turn else None,
            halo=False,
        )

    def ring(self, x, y, key, r=7, w=4):
        self.o.append(
            f'<circle cx="{x}" cy="{y}" r="{r}" fill="{self.bg}" stroke="{self.col.get(key, self.ink)}" stroke-width="{w}"/>'
        )

    def user(self, x, y, w, name, h, reads, facts, size=17):
        """A use case box with one mark per kind of data it reads, black for URDF facts."""
        self.node(x, y, w, "", h, name=name)
        used = {LANES[k][1] for k in reads} | ({"body"} if facts else set())
        for i, k in enumerate(k for k in [*KINDS, "body"] if k in used):
            self.o.append(
                f'<rect x="{x + 7 + i * 7}" y="{y - h / 2 + 6}" width="5" height="{h - 12}" fill="{self.kind.get(k, self.ink)}"/>'
            )
        self.text(x + 46, y + 5.5, name, size, weight=500, halo=False)

    def check(self, path, w, h):
        """Ends the script when boxes or texts overlap, a text leaves its box or something leaves the page."""
        faults = []
        parts = self.boxes + self.texts
        for i, (a, ax, ay, ar, ab) in enumerate(parts):
            if ax < 0 or ay < 0 or ar > w or ab > h:
                faults.append(f"{a} leaves the page")
            for j, (b, bx, by, br, bb) in enumerate(parts[i + 1 :], i + 1):
                if min(ar, br) - max(ax, bx) < 0.5 or min(ab, bb) - max(ay, by) < 0.5:
                    continue
                if (
                    i < len(self.boxes) <= j
                    and ax < (bx + br) / 2 < ar
                    and ay < (by + bb) / 2 < ab
                ):
                    if bx < ax + 1 or br > ar - 1 or by < ay or bb > ab:
                        faults.append(f"text {b} is larger than its {a}")
                else:
                    faults.append(f"{a} overlaps {b}")
        if faults:
            raise SystemExit(f"{path.name}:\n" + "\n".join(faults))

    def save(self, path, w, h):
        self.check(path, w, h)
        path.write_text(
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" font-family="{FONT}"><title>Data flow of arena_robots</title><rect width="{w}" height="{h}" fill="{self.bg}"/>{"".join(self.o)}</svg>\n'
        )


def action(kind):
    return SPELLED.get(kind, kind.replace("_", " ").title())


def wide(dark, path):
    """Files left, robots in the middle, use cases right."""
    g = Svg(dark)
    top, dy, gap = (
        40 + round(max(text_width(s, 18, 600) for grp in ROBOTS for _, s in grp)),
        28,
        5,
    )
    Y, y, last = {}, top, None
    for k, (_, kind) in LANES.items():
        y += 0 if last is None else dy + gap * (kind != last)
        Y[k], last = y, kind
    xh, wh, xt, xl = 14, 156, 186, 198
    xb = max(
        330, 11 + xl + round(max(text_width(v[0], 17, 600) for v in LANES.values()))
    )
    x, X = xb + 54, {}
    for grp in ROBOTS:
        for n, _ in grp:
            X[n] = x
            x += 22
        x += 11
    first, end = min(X.values()), max(X.values())
    xr = end + 30
    ypre = Y["acoustics"] + dy + gap
    yu = ypre + 40
    yf = yu + 49
    for k in LANES:
        g.line(f"M{xt - 2.25} {Y[k]}H{xr}", g.col[k])
    rows = [
        ("sensor", "Sensors, Mounts", "assembly.yaml", S),
        ("drive", "Drive Controller", "control.yaml", D),
        ("walk", "CHAMP, Policies", "gait.yaml, caps.yaml", W),
        ("arm", "Poses, Chains", "SRDF", M),
        ("fact", "Power, Noise", "caps.yaml", ["power", "acoustics"]),
    ]
    for kind, s, sub, ks in rows:
        y, c = sum(Y[k] for k in ks) / len(ks), g.kind[kind]
        g.line(f"M{xh + wh} {y}H{xt + 2}M{xt} {Y[ks[0]]}V{Y[ks[-1]]}", c)
        g.node(xh, y, wh, s, 42, sub, kind=kind)
    g.line(f"M{xh + wh} {ypre}H{xb}M{xh} {yu}H{xb}")
    g.node(xh, ypre, 220, "", 25)
    g.text(xh + 14, ypre + 5.5, "Parts on a Base", weight=500, halo=False)
    g.text(xh + 206, ypre + 5.5, "preset.yaml", 14, g.soft, "end", halo=False)
    g.node(xh, yu, 140, "Vendor URDF", 42, "import, license check", size=15)
    g.node(xh + 154, yu, 94, "Patches, Lint", 42, "Xacro, meshes", size=15)
    g.text(xh + 260, yu - 7, "URDF", weight=600)
    for k, (label, _) in LANES.items():
        g.text(xl, Y[k] - 7, label, 17, g.col[k], weight=600)
    for n in X:
        g.line(f"M{X[n]} {top - 26}V{yu}", g.rule, 2.4)
    g.line(f"M{xb} {yu}H{xr}M{xt} {yu + 21}V{yf}H{xr}")
    g.text(xl, yf - 7, "URDF Facts", weight=600)
    deep = yf + 36 - top + 26
    g.bar(
        xb,
        top - 26,
        26,
        deep,
        "Launch Overrides",
        True,
    )
    g.bar(
        xr,
        top - 26,
        26,
        deep,
        "Served at Launch",
        True,
    )
    step = (end - first + 20) / len(FACT_ROWS[0])
    for row, side in zip(FACT_ROWS, (-1, 1), strict=True):
        for i, k in enumerate(row):
            x = (first + end) / 2 + (i - (len(row) - 1) / 2) * step
            g.line(f"M{x} {yf}V{yf + side * 10}")
            g.node(x - 70, yf + side * 21, 140, FACTS[k], 26, kind=WORK.get(k))
    for n in X:
        for k in DATA[n]["has"]:
            g.ring(X[n], Y[k], k)
        g.ring(X[n], yu, "urdf")
    for grp in ROBOTS:
        for n, s in grp:
            g.text(X[n] + 6, top - 32, s, 18, weight=600, turn=-90)
    xj, xu, wu = xr + 42, xr + 56, 180
    edge = xu + wu
    x1, xs = edge + 20, edge + 64
    h, near, count = 28, 10, sum(map(len, USERS))
    far = (deep - h * count - near * (count - len(USERS))) / (len(USERS) - 1)
    y, at = top - 26, {}
    for grp in USERS:
        for n, *_ in grp:
            at[n] = y + h / 2
            y += h + near
        y += far - near
        ends = [at[grp[0][0]], at[grp[-1][0]]]
        g.line(
            f"M{xr + 26} {sum(ends) / 2}H{xj}M{xj} {ends[0] - 2.25}V{ends[1] + 2.25}"
        )
        for n, reads, facts in grp:
            g.line(f"M{xj} {at[n]}H{xu}")
            g.user(xu, at[n], wu, n, h, reads, facts)

    def upright(x, y0, y1, name, kind=None, sub=None):
        """A slim box from y0 to y1 with its name read from bottom to top."""
        mid, shift = (y0 + y1) / 2, 49 if sub else 0
        g.node(x, mid, 28, "", y1 - y0, kind=kind)
        g.text(
            x + 20, mid + shift, name, anchor="middle", weight=500, turn=-90, halo=False
        )
        if sub:
            g.text(x + 19, mid - shift, sub, 14, g.soft, "middle", turn=-90, halo=False)

    groups = {}
    for k, a in ACTIONS.items():
        groups.setdefault(tuple(RUNS[a["cap"]][0]), []).append(k)
    y, served = 0, []
    for names, ks in sorted(groups.items(), key=lambda g: at[g[0][0]]):
        ys = [at[n] for n in names]
        tall = [text_width(action(k), 17, 500) + 8 for k in ks]
        if len(ks) == 1:
            tall = [max(tall[0], ys[-1] - ys[0] + h)]
        y = max(y, (ys[0] + ys[-1] - sum(tall) - 6 * (len(ks) - 1)) / 2)
        ends = []
        for k, t in zip(ks, tall, strict=True):
            hit = [v for v in ys if y < v < y + t] or [y + t / 2]
            ends += hit
            g.line("".join(f"M{edge + 9} {v}H{x1}" for v in hit))
            g.node(
                x1,
                y + t / 2,
                28,
                "",
                t,
                kind=RUNS[ACTIONS[k]["cap"]][1],
                name=action(k),
            )
            g.text(
                x1 + 20,
                y + t / 2,
                action(k),
                anchor="middle",
                weight=500,
                turn=-90,
                halo=False,
            )
            if ACTIONS[k]["served"]:
                g.line(f"M{x1 + 28} {y + t / 2}H{xs}")
                served += [y, y + t]
            y += t + 6
        g.line("".join(f"M{edge} {v}H{edge + 9}" for v in ys))
        if len(ks) > 1:
            g.line(f"M{edge + 9} {min(ys + ends) - 2.25}V{max(ys + ends) + 2.25}")
    y0, y1 = min(served), max(served)
    g.node(xs, (y0 + y1) / 2, 28, "", y1 - y0, name="Task Server")
    g.text(
        xs + 20,
        (y0 + y1) / 2 + 49,
        "Task Server",
        anchor="middle",
        weight=500,
        turn=-90,
        halo=False,
    )
    g.text(xs + 19, (y0 + y1) / 2 - 49, ROS, 14, g.soft, "middle", turn=-90, halo=False)
    g.save(path, xs + 40, max(yf + 50, round(y1) + 14))


def tall(dark, path):
    """Lanes on top, one row per robot, then the use cases as boxes, for phones."""
    g = Svg(dark)
    w, keys = 420, [*LANES, "urdf"]
    left = max(
        150, round(max(text_width(s, 15, 600) for grp in ROBOTS for _, s in grp)) + 18
    )
    step = min(12.8, (393.3 - left) / (len(keys) - 1))
    if step < 11.6:
        raise SystemExit(
            f"{path.name}:\nrings of neighboring lanes overlap, {len(keys)} lanes beside the longest robot name"
        )
    X = {k: 409 - i * step for i, k in enumerate(keys)}
    Y = {k: 24 + i * 25 for i, k in enumerate(keys)}
    label = {k: v[0] for k, v in LANES.items()} | {"urdf": "URDF"}
    yb = Y["urdf"] + 24
    y, at = yb + 58, {}
    for grp in ROBOTS:
        for n, s in grp:
            at[n] = (y, s, [*DATA[n]["has"], "urdf"])
            y += 25
        y += 12
    ybar = y - 8
    g.boxes.append(("lanes", left, yb + 40, 416, ybar - 8))
    for k in keys:
        g.line(
            f"M{max(118, round(text_width(label[k], 15, 600)) + 20)} {Y[k]}H{X[k]}V{ybar}",
            g.col.get(k),
            3,
        )
        g.text(10, Y[k] + 5, label[k], 15, g.col.get(k), weight=600)
    g.bar(8, yb, w - 16, 28, "Launch Overrides", size=16)
    for yy, s, r in at.values():
        g.line(f"M{left} {yy}H{max(X[k] for k in r)}", g.rule, 1.8)
        for k in r:
            g.ring(X[k], yy, k, 4.4, 2.8)
        g.text(10, yy + 5, s, 15, weight=600)
    g.bar(8, ybar, w - 16, 28, "Served at Launch", size=16)
    yf = ybar + 50
    g.text(26, yf + 5, "URDF Facts", 15, weight=600)
    names = [k for row in FACT_ROWS for k in row if k != "mass"] + ["mass"]
    for i, k in enumerate(names):
        y = yf + 29 + i // 3 * 33
        if i % 3 == 0:
            g.line(f"M16 {y}H{26 if k == 'mass' else 300}", w=3)
        g.node(26 + i % 3 * 129, y, 122, FACTS[k], 26, size=15, kind=WORK.get(k))
    yf = y - 22
    use = {u[0]: u for grp in USERS for u in grp}
    x1, x2, wu, h, xe, pitch = 28, 212, 176, 28, 404, 34
    y, spine = yf + 68, []

    def users(*rows):
        """Rows of use case boxes on the left spine, their heights."""
        nonlocal y
        ys = []
        for row in rows:
            g.line(f"M16 {y}H{x2 if len(row) > 1 else x1}", w=3)
            for x, n in zip((x1, x2), row, strict=False):
                g.user(x, y, wu, n, h, *use.pop(n)[1:3], size=15)
            ys.append(y)
            spine.append(y)
            y += pitch
        return ys

    def gather(ys, to):
        g.line(
            f"M{x2 + wu} {ys[0]}H{xe}V{to}H{x2 + wu}"
            + "".join(f"M{x2 + wu} {v}H{xe}" for v in ys[1:]),
            w=3,
        )

    users(["Isaac Sim", "Gazebo"], ["MuJoCo", "flatsim"])
    y += 12
    users(["ros2_control"])
    y += 12
    ys = users(["Nav2", "Mesh Navigation"], ["rosnav_rl", "arena_planners"])
    for k in [k for k, a in ACTIONS.items() if not a["served"]]:
        names, kind = RUNS[ACTIONS[k]["cap"]]
        yy = y
        users([n for n in names if n in use][:1])
        g.line(f"M{x1 + wu} {yy}H{x2}", w=3)
        g.node(x2, yy, wu, action(k), h, size=15, kind=kind)
    ys += users(
        *([["Grasp and Lift"]] if "Grasp and Lift" in use else []),
        ["MoveIt Servo", "MoveIt"],
    )
    served = [k for k, a in ACTIONS.items() if a["served"]]
    ends = [y + i // 2 * pitch for i in range(len(served))]
    y = ends[-1] + pitch
    gather(ys, y)
    for i, (k, yy) in enumerate(zip(served, ends, strict=True)):
        g.line(f"M{(x1, x2)[i % 2] + wu} {yy}H{xe}", w=3)
        g.node(
            (x1, x2)[i % 2],
            yy,
            wu,
            action(k),
            h,
            size=15,
            kind=RUNS[ACTIONS[k]["cap"]][1],
        )
    g.node(x1, y, x2 + wu - x1, "", h, name="Task Server")
    g.text(x1 + 95, y + 5, "Task Server", 15, weight=500, halo=False)
    g.text(x1 + 182, y + 5, ROS, 13, g.soft, halo=False)
    y += pitch + 12
    users(["RL Training", "Evaluation"])
    assert not use, use
    g.line(f"M16 {ybar + 28}V{spine[-1] + 1.5}", w=3)
    g.save(path, w, y - pitch + 26)


if __name__ == "__main__":
    lost = [
        f"{user}: {PACKAGE}{f}"
        for user, files in CODE.items()
        for f in files
        if not (HERE.parent / PACKAGE / f).is_file()
    ]
    if lost:
        raise SystemExit(
            "gone, correct USERS and CODE in media/flow.py:\n" + "\n".join(lost)
        )
    for theme in ("light", "dark"):
        wide(theme == "dark", HERE / f"flow-{theme}.svg")
        tall(theme == "dark", HERE / f"flow-phone-{theme}.svg")
