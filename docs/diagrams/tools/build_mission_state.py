"""Build docs/diagrams/mission-state.html: the mission manager's state machine
(RaspberryPi_ROS2/src/amr_mission_control/amr_mission_control/mission_manager_node.py, MissionState),
drawn in the diagram-design state-machine style with the blueprint colours.

    python docs/diagrams/tools/build_mission_state.py
    python .claude/skills/diagram-design/scripts/export_svg.py docs/diagrams/mission-state.html docs/diagrams/mission-state.svg --system-fonts
"""
from pathlib import Path

PAPER, INK, MUTED, ACCENT = "#f4f7fb", "#1a2744", "#3d4f72", "#1b4f9c"
INK_RGB, ACC_RGB = "26,39,68", "27,79,156"
W, H = 1000, 600
BW, BH = 144, 72
SLUG = "mission-state"

# name, x, y, sublabel, focal
STATES = {
    "idle":      ("Idle", 96, 180, "waiting for START", False),
    "running":   ("Running", 320, 180, "takes the next task", False),
    "nav":       ("Navigating", 544, 180, "Nav2 goal, docking", False),
    "lifting":   ("Lifting", 768, 180, "lift to rack height", False),
    "dropping":  ("Dropping", 544, 360, "lift down, rack placed", False),
    "returning": ("Returning", 96, 360, "drive to the dock", False),
    "paused":    ("Paused", 320, 40, "goal cancelled, holds", False),
    "error":     ("Error", 768, 360, "e-stop or failed task", True),
}

out = []


def path(points, dashed=False, accent=False):
    """Orthogonal polyline with r=8 rounded elbows."""
    d = [f"M {points[0][0]} {points[0][1]}"]
    for i in range(1, len(points) - 1):
        (x0, y0), (x1, y1), (x2, y2) = points[i - 1], points[i], points[i + 1]
        r = 8
        ax = x1 - r * ((x1 > x0) - (x1 < x0))
        ay = y1 - r * ((y1 > y0) - (y1 < y0))
        bx = x1 + r * ((x2 > x1) - (x2 < x1))
        by = y1 + r * ((y2 > y1) - (y2 < y1))
        d.append(f"L {ax} {ay} Q {x1} {y1} {bx} {by}")
    d.append(f"L {points[-1][0]} {points[-1][1]}")
    colour = ACCENT if accent else MUTED
    marker = "arrow-accent" if accent else "arrow"
    dash = ' stroke-dasharray="5,4"' if dashed else ""
    out.append(f'<path d="{" ".join(d)}" fill="none" stroke="{colour}" stroke-width="{1.4 if accent else 1.2}"{dash} '
               f'marker-end="url(#{SLUG}-{marker})"/>')


labels = []


def label(text, cx, cy, accent=False):
    w = (len(text) * 6 + 12 + 3) // 4 * 4
    labels.append(f'<rect x="{cx - w // 2}" y="{cy - 6}" width="{w}" height="12" rx="2" fill="{PAPER}"/>'
                  f'<text x="{cx}" y="{cy + 3}" fill="{ACCENT if accent else MUTED}" font-size="8" '
                  f'font-family="\'Geist Mono\', monospace" text-anchor="middle" letter-spacing="0.06em">{text}</text>')


def beside(text, x, cy, side="right"):
    w = (len(text) * 6 + 12 + 3) // 4 * 4
    cx = x + 8 + w // 2 if side == "right" else x - 8 - w // 2
    label(text, cx, cy)


# ---------------------------------------------------------------- transitions (drawn before the boxes)
path([(56, 216), (96, 216)])                                   # start -> idle
path([(240, 216), (320, 216)], accent=True); label("START", 280, 202, True)
path([(464, 216), (544, 216)], accent=True); label("NEXT TASK", 504, 202, True)
path([(688, 204), (768, 204)]); label("UNDER RACK", 728, 190)
path([(768, 232), (688, 232)]); label("RACK UP", 728, 246)
path([(616, 252), (616, 360)]); beside("AT DROP ZONE", 616, 300)
path([(544, 380), (400, 380), (400, 252)]); label("RACK DOWN", 472, 366)
path([(336, 252), (336, 412), (240, 412)]); label("QUEUE EMPTY", 288, 398)
path([(168, 360), (168, 252)]); beside("AT DOCK", 168, 300)
path([(376, 180), (376, 112)]); beside("PAUSE", 376, 146)
path([(344, 112), (344, 180)], dashed=True); beside("RESUME", 344, 146, "left")
path([(840, 252), (840, 360)]); beside("TASK FAILED", 840, 300)
path([(840, 432), (840, 480), (64, 480), (64, 240), (96, 240)], dashed=True); label("CLEARED", 452, 466)

# ---------------------------------------------------------------- states
boxes = [f'<circle cx="48" cy="216" r="6" fill="{INK}"/>']
for key, (name, x, y, sub, focal) in STATES.items():
    fill = f"rgba({ACC_RGB},0.08)" if focal else "#ffffff"
    stroke = ACCENT if focal else INK
    tag = f"rgba({ACC_RGB},0.50)" if focal else f"rgba({INK_RGB},0.40)"
    boxes.append(
        f'<rect x="{x}" y="{y}" width="{BW}" height="{BH}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="1"/>'
        f'<rect x="{x + 8}" y="{y + 8}" width="40" height="12" rx="2" fill="none" stroke="{tag}" stroke-width="0.8"/>'
        f'<text x="{x + 28}" y="{y + 17}" fill="{ACCENT if focal else INK}" font-size="7" font-family="\'Geist Mono\', monospace" '
        f'text-anchor="middle" letter-spacing="0.08em">STATE</text>'
        f'<text x="{x + BW // 2}" y="{y + 44}" fill="{INK}" font-size="14" font-weight="600" font-family="\'Geist\', sans-serif" '
        f'text-anchor="middle">{name}</text>'
        f'<text x="{x + BW // 2}" y="{y + 60}" fill="{MUTED}" font-size="9" font-family="\'Geist Mono\', monospace" '
        f'text-anchor="middle">{sub}</text>')

notes = [
    ("FROM ANY STATE", "PAUSE works from Running, Navigating, Lifting and Dropping. E-STOP, or a failed step while navigating, lifting or dropping, goes to Error."),
    ("STOP", "Cancels the task and returns to Idle, unless the e-stop is still latched (then it stays in Error)."),
]
note_svg = []
for i, (head, text) in enumerate(notes):
    y = 532 + i * 22
    note_svg.append(f'<text x="64" y="{y}" fill="{MUTED}" font-size="8" font-family="\'Geist Mono\', monospace" letter-spacing="0.18em">{head}</text>'
                    f'<text x="184" y="{y}" fill="{MUTED}" font-size="11" font-family="\'Geist\', sans-serif" font-style="italic">{text}</text>')

svg = f"""<svg viewBox="0 0 {W} {H}" xmlns="http://www.w3.org/2000/svg" role="img" aria-labelledby="{SLUG}-title {SLUG}-desc">
      <title id="{SLUG}-title">Mission manager state machine</title>
      <desc id="{SLUG}-desc">The mission manager goes from Idle to Running on START, then drives, lifts and drops racks task by task, returns to the dock when the queue is empty, and falls to Error on an e-stop or a failed task.</desc>
      <defs>
        <pattern id="{SLUG}-dots" width="22" height="22" patternUnits="userSpaceOnUse"><circle cx="1" cy="1" r="0.9" fill="rgba({INK_RGB},0.10)"/></pattern>
        <marker id="{SLUG}-arrow" markerWidth="8" markerHeight="6" refX="7" refY="3" orient="auto"><polygon points="0 0, 8 3, 0 6" fill="{MUTED}"/></marker>
        <marker id="{SLUG}-arrow-accent" markerWidth="8" markerHeight="6" refX="7" refY="3" orient="auto"><polygon points="0 0, 8 3, 0 6" fill="{ACCENT}"/></marker>
      </defs>
      <rect width="100%" height="100%" fill="{PAPER}"/>
      <rect width="100%" height="100%" fill="url(#{SLUG}-dots)" opacity="0.55"/>
      {chr(10).join(out)}
      {chr(10).join(labels)}
      {chr(10).join(boxes)}
      {chr(10).join(note_svg)}
    </svg>"""

html = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Mission manager · State machine</title>
  <link href="https://fonts.googleapis.com/css2?family=Instrument+Serif:ital@0;1&family=Geist:wght@400;500;600&family=Geist+Mono:wght@400;500;600&display=swap" rel="stylesheet">
  <style>
    *, *::before, *::after {{ box-sizing: border-box; margin: 0; padding: 0; }}
    body {{ font-family: 'Geist', system-ui, sans-serif; background: {PAPER}; color: {INK}; min-height: 100vh;
           display: flex; align-items: center; justify-content: center; padding: 3rem 2rem; }}
    .frame {{ max-width: 1200px; width: 100%; }}
    .diagram-container {{ width: 100%; overflow-x: auto; }}
    .eyebrow {{ font-family: 'Geist Mono', ui-monospace, monospace; font-size: 0.66rem; font-weight: 500; letter-spacing: 0.18em;
               text-transform: uppercase; color: {MUTED}; margin-bottom: 0.5rem; }}
    h1 {{ font-family: 'Geist', system-ui, sans-serif; font-size: 1.75rem; font-weight: 400; letter-spacing: -0.02em; margin-bottom: 1.5rem; }}
    svg {{ width: 100%; min-width: {W}px; display: block; }}
  </style>
</head>
<body>
  <div class="frame">
    <p class="eyebrow">State machine · LEVERAGE AMR</p>
    <h1>Mission manager</h1>
    <div class="diagram-container">
    {svg}
    </div>
  </div>
</body>
</html>
"""
dest = Path(__file__).resolve().parent.parent / f"{SLUG}.html"
dest.write_text(html, encoding="utf-8")
print(f"wrote {dest}")
