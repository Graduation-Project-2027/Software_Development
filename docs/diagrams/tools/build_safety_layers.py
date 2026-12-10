"""Build docs/diagrams/safety-layers.html: the robot's control layers as an exploded axonometric.

Uses the projection helpers from diagram-design (axonometry.py and exploded_lib.py, MIT, see
LICENSE-diagram-design), with the blueprint colours. Every coordinate comes from one projection.

    python docs/diagrams/tools/build_safety_layers.py
    python .claude/skills/diagram-design/scripts/export_svg.py docs/diagrams/safety-layers.html docs/diagrams/safety-layers.svg --system-fonts
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import axonometry as ax  # noqa: E402
import exploded_lib as ex  # noqa: E402
from axonometry import FONT_LINK, MINIMAL, Rect, outline, prism  # noqa: E402
from exploded_lib import mini  # noqa: E402

# Blueprint skin: the shipped light skin with the blueprint preset's colours.
SWAP = {"45,49,66": "26,39,68", "191,69,32": "27,79,156", "245,245,245": "244,247,251",
        "#2d3142": "#1a2744", "#4f5d75": "#3d4f72", "#5a6580": "#4a6285", "#bf4520": "#1b4f9c",
        "#f5f5f5": "#f4f7fb"}


def blueprint(skin):
    out = {}
    for k, v in skin.items():
        if isinstance(v, tuple):
            out[k] = tuple(None if x is None else _swap(x) for x in v)
        else:
            out[k] = _swap(v)
    return out


def _swap(s):
    for a, b in SWAP.items():
        s = s.replace(a, b)
    return s


ax.SKINS["blueprint"] = blueprint(ax.SKINS["light"])
ex.SKINS["blueprint"] = ax.SKINS["blueprint"]

A = 200   # slab footprint


def chip(P, r, z, h, sk):
    c = prism(P, r, z, z + h)
    return [f'<path d="{c["sil"]}" fill="{sk["chip_side"]}"/>', f'<path d="{c["top"]}" fill="{sk["chip_top"]}"/>']


def drive_detail(P, r, z, sk, focal):
    # Two hub motors and the mainboard between them.
    out = []
    for cx in (r.x0 + 44, r.x1 - 44):
        cy = (r.y0 + r.y1) / 2
        motor = Rect(cx - 28, cy - 28, cx + 28, cy + 28, 28)
        out += mini(P, motor, z, z + 16, sk, sk["shade"], sk["sil"], sk["inner"])
        out.append(f'<path d="{outline(P, motor.inset(10), z + 16)}" fill="none" stroke="{sk["inner"]}" stroke-width="0.8"/>')
        out.append(f'<path d="{outline(P, motor.inset(22), z + 16)}" fill="{sk["chip_top"]}"/>')
    out += chip(P, Rect(r.x0 + 84, r.y0 + 60, r.x0 + 116, r.y1 - 60, 2), z, 4, sk)
    return out


def body_detail(P, r, z, sk, focal):
    # The Blackpill in the middle, the relay to one side, the e-stop button in a corner.
    out = []
    board = Rect(r.x0 + 70, r.y0 + 40, r.x0 + 130, r.y1 - 40, 2)
    out.append(f'<path d="{outline(P, board, z)}" fill="none" stroke="{sk["inner_acc"]}" stroke-width="0.8"/>')
    for k in range(0, 9):
        y = board.y0 + 12 + k * 12
        for x in (board.x0 + 6, board.x1 - 6):
            out.append(f'<path d="{outline(P, Rect(x - 2, y - 2, x + 2, y + 2, 2), z)}" fill="{sk["accent"]}"/>')
    out += chip(P, Rect(board.x0 + 18, (r.y0 + r.y1) / 2 - 12, board.x1 - 18, (r.y0 + r.y1) / 2 + 12, 1), z, 4, sk)
    relay = Rect(r.x0 + 150, r.y0 + 30, r.x0 + 182, r.y0 + 70, 2)
    out += mini(P, relay, z, z + 14, sk, sk["shade"], sk["sil"], sk["inner"])
    button = Rect(r.x0 + 18, r.y1 - 54, r.x0 + 54, r.y1 - 18, 18)
    out += mini(P, button, z, z + 10, sk, sk["shade"], sk["sil"], sk["inner"])
    out.append(f'<path d="{outline(P, button.inset(4), z + 10)}" fill="{sk["accent"]}"/>')
    return out


def can_detail(P, r, z, sk, focal):
    # A twisted pair across the slab with a node on it.
    out = []
    for y in (r.y0 + 92, r.y0 + 108):
        out.append(f'<path d="{outline(P, Rect(r.x0 + 14, y - 2, r.x1 - 14, y + 2, 0), z)}" fill="{sk["chip_side"]}"/>')
    for x in (r.x0 + 36, r.x0 + 84, r.x0 + 132, r.x0 + 172):
        out += chip(P, Rect(x - 10, r.y0 + 86, x + 10, r.y0 + 114, 1), z, 5, sk)
    return out


def pi_detail(P, r, z, sk, focal):
    # SoC, RAM, and the USB / Ethernet stack along one edge.
    out = chip(P, Rect(r.x0 + 60, r.y0 + 70, r.x0 + 110, r.y0 + 120, 2), z, 4, sk)
    out += chip(P, Rect(r.x0 + 124, r.y0 + 78, r.x0 + 150, r.y0 + 112, 1), z, 3, sk)
    for y in (r.y0 + 24, r.y0 + 72, r.y0 + 120):
        port = Rect(r.x1 - 36, y, r.x1 - 8, y + 36, 1)
        out += mini(P, port, z, z + 14, sk, sk["shade"], sk["sil"], sk["inner"])
    return out


def lights_detail(P, r, z, sk, focal):
    # Two bars at the front and two at the back, eight pixels each, and the system bar.
    out = []

    def bar(x0, y0):
        res = []
        for i in range(8):
            px = Rect(x0 + i * 10, y0, x0 + i * 10 + 8, y0 + 8, 1)
            res += mini(P, px, z, z + 3, sk, sk["shade"], sk["sil"], sk["inner"], sk["chip_top"])
        return res

    for x0 in (r.x0 + 12, r.x1 - 90):
        out += bar(x0, r.y0 + 12)
        out += bar(x0, r.y1 - 20)
    out += bar(r.x0 + 61, (r.y0 + r.y1) / 2 - 4)
    return out


DETAIL = {"drive": drive_detail, "body": body_detail, "can": can_detail, "pi": pi_detail, "lights": lights_detail}
_draw = ex.draw_part


def draw_part(P, p, sk, focal, uid):
    if p.kind not in DETAIL:
        return _draw(P, p, sk, focal, uid)
    tones, stroke, inner = ax.styles(sk, focal)
    pr, out = ax.solid(P, p.rect, p.z, p.z + p.t, sk, tones, stroke, inner)
    out += ax.finish(pr, stroke, inner)
    out += DETAIL[p.kind](P, p.rect, p.z + p.t, sk, focal)
    return pr, out


ex.draw_part = draw_part


def figure():
    slab = Rect(0, 0, A, A, 10)
    parts = [
        ex.Part("drive", "Drive", "hoverboard board: stops after 200 ms without HB_CMD", slab, t=18, kind="drive"),
        ex.Part("body", "Body controller", "Blackpill: e-stop latch, relay, 500 ms host watchdog", slab, t=16, kind="body"),
        ex.Part("can", "CAN bus", "1 Mbit/s: every layer above talks through it", slab, t=10, kind="can"),
        ex.Part("pi", "Raspberry Pi", "Pi 5, ROS 2: Nav2, mission manager, CAN bridge", slab, t=14, kind="pi"),
        ex.Part("lights", "Light bars", "NeoPixels: show the state, decide nothing", slab, t=6, kind="lights"),
    ]
    return ex.Figure(
        slug="safety-layers",
        title="AMR control layers · Each one stops the robot on its own",
        desc="Exploded view of the robot's control layers: the hoverboard drive at the base, the body controller with the e-stop, the CAN bus, the Raspberry Pi running ROS 2, and the light bars on top, with the body controller as the focal layer.",
        parts=parts, focus="body", gap_k=0.6,
        caption=("FOCAL LAYER", "The body controller latches the e-stop and cuts drive power. It needs nothing above it."))


def main():
    fig = figure()
    body, vh, _ = ex.build_svg(fig, "blueprint", False, fig.slug)
    sk = ax.SKINS["blueprint"]
    html = MINIMAL.format(eyebrow="Exploded axonometric · LEVERAGE AMR", title=fig.title, font=FONT_LINK,
                          slug=fig.slug, desc=fig.desc, vh=vh, body=body,
                          **{k: sk[k] for k in ("paper", "ink", "muted", "accent")})
    out = HERE.parent / "safety-layers.html"
    out.write_text(html, encoding="utf-8")
    print(f"wrote {out} (viewBox height {vh})")


if __name__ == "__main__":
    main()
