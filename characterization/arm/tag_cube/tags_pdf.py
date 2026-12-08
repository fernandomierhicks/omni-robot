"""The tag cube's tags as a print-at-100% PDF (US Letter): tag36h11 ids 101-103, 30.0 mm black square (border included),
cut on the 37.5 mm square (the white margin), two sets, 100 mm check bars both ways.

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe tags_pdf.py      # -> out/tag_cube_tags.pdf
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                     # noqa: E402
from matplotlib.patches import Rectangle            # noqa: E402

from tag_cube import TAG, TAG_BITS, TAG_PAPER       # noqa: E402

W, H = 215.9, 279.4                                  # Letter, mm
FACE = {101: "the face beside the '101' label\ntop edge -> the entry face (the labels)",
        102: "the face beside the '102' label\ntop edge -> the entry face (the labels)",
        103: "the face beside the '103' label (opposite JAW)\ntop edge -> the entry face (the labels)"}


def tag(ax, i, x0, y0):
    """Tag i with its black square's bottom-left at (x0, y0) mm; crop marks at the 37.5 mm cut square."""
    cell = TAG / 8
    for r, row in enumerate(TAG_BITS[i]):
        for c, b in enumerate(row):
            if b == "0":
                ax.add_patch(Rectangle((x0 + c * cell, y0 + (7 - r) * cell), cell, cell, fc="k", ec="none", lw=0))
    m = (TAG_PAPER - TAG) / 2
    a, b = x0 - m, y0 - m
    s = TAG_PAPER
    for cx, cy, dx, dy in ((a, b, -1, -1), (a + s, b, 1, -1), (a + s, b + s, 1, 1), (a, b + s, -1, 1)):
        ax.plot([cx, cx + 4 * dx], [cy, cy], "k", lw=0.25)
        ax.plot([cx, cx], [cy, cy + 4 * dy], "k", lw=0.25)
    ax.text(x0 + TAG / 2, b + s + 5.5, f"ID {i}   TOP", ha="center", va="bottom", fontsize=7, weight="bold")
    ax.annotate("", (x0 + TAG / 2, b + s + 1.2), (x0 + TAG / 2, b + s + 5.0),
                arrowprops=dict(arrowstyle="->", lw=0.6))
    ax.text(x0 + TAG / 2, b - 5, FACE[i], ha="center", va="top", fontsize=5.5)


def main():
    out = Path(__file__).resolve().parent / "out"
    out.mkdir(exist_ok=True)
    fig = plt.figure(figsize=(W / 25.4, H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")
    ax.text(W / 2, H - 14, "SO-101 tag cube: tag36h11, ids 101-103, black square 30.0 mm", ha="center", fontsize=11,
            weight="bold")
    ax.text(W / 2, H - 20, "Print at 100% / Actual size (no 'fit to page'). Check both 100 mm bars with calipers "
            "(100.0 +- 0.3) before cutting.", ha="center", fontsize=7.5)
    ax.text(W / 2, H - 25, "Cut on the crop marks (37.5 mm square, keep the white margin). Write the ID and an arrow to "
            "TOP on the back first.", ha="center", fontsize=7.5)
    ax.text(W / 2, H - 30, "Glue stick, flat, into the recess with TOP at the recess's notch. Matte office paper.",
            ha="center", fontsize=7.5)
    xs = [40, 93, 146]
    for row, y in enumerate((H - 80, H - 145)):
        for i, x in zip(TAG_BITS, xs):
            tag(ax, i, x, y)
        ax.text(10, y + TAG / 2, f"set {row + 1}", rotation=90, va="center", fontsize=7)
    # check bars
    y = 30
    ax.plot([50, 150], [y, y], "k", lw=0.5)
    for k in range(11):
        ax.plot([50 + 10 * k, 50 + 10 * k], [y, y + (3 if k % 5 else 5)], "k", lw=0.4)
    ax.text(100, y - 4, "100 mm", ha="center", fontsize=7)
    x = 200
    ax.plot([x, x], [15, 115], "k", lw=0.5)
    for k in range(11):
        ax.plot([x, x + (3 if k % 5 else 5)], [15 + 10 * k, 15 + 10 * k], "k", lw=0.4)
    ax.text(x - 3, 65, "100 mm", rotation=90, va="center", ha="right", fontsize=7)
    ax.text(W / 2, 12, "omni-robot characterization/arm/tag_cube (Dec 6, 2026). Tags from the official tag36h11 family.",
            ha="center", fontsize=6, color="0.4")
    fig.savefig(out / "tag_cube_tags.pdf")
    fig.savefig(out / "tag_cube_tags_preview.png", dpi=150)
    print("wrote", out / "tag_cube_tags.pdf")


if __name__ == "__main__":
    main()
