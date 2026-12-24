"""Printable marker cards and the camera calibration board, as PDF.
Print at 100 % scale ("actual size"), never "fit to page"."""

from __future__ import annotations

from pathlib import Path

DPI = 300
PAPER = {"letter": (215.9, 279.4), "a4": (210.0, 297.0)}


def _px(mm: float) -> int:
    return round(mm * DPI / 25.4)


def _page(paper: str, landscape: bool = False):
    from PIL import Image
    w, h = PAPER[paper]
    return Image.new("L", (_px(h), _px(w)) if landscape else (_px(w), _px(h)), 255)


def _ruler(draw, x, y):
    """A 100 mm bar, to prove the printer didn't scale the page."""
    from PIL import ImageFont
    f = ImageFont.load_default(40)
    draw.line([(x, y), (x + _px(100), y)], fill=0, width=4)
    for m in range(0, 101, 10):
        draw.line([(x + _px(m), y - _px(3 if m % 50 else 5)), (x + _px(m), y)], fill=0, width=4)
    draw.text((x, y + 12), "This bar must measure exactly 100 mm (3.94 in)", fill=0, font=f)


def marker_cards(out: str | Path, count: int = 8, size_mm: float = 120.0, paper: str = "letter") -> None:
    import cv2
    from PIL import Image, ImageDraw, ImageFont
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    pages = []
    for i in range(count):
        page = _page(paper)
        draw = ImageDraw.Draw(page)
        n = _px(size_mm)
        # Draw whole modules first, then scale without blurring the edges.
        art = Image.fromarray(cv2.aruco.generateImageMarker(d, i, 800)).resize((n, n), Image.NEAREST)
        x, y = (page.width - n) // 2, _px(35)
        page.paste(art, (x, y))
        b = _px(size_mm + 30)  # cut line: 15 mm of white all round
        draw.rectangle([x - _px(15), y - _px(15), x - _px(15) + b, y - _px(15) + b], outline=170, width=2)
        f = ImageFont.load_default(60)
        draw.text((x - _px(15), y + n + _px(20)), f"LevelBot marker {i}   (this edge down)", fill=0, font=f)
        draw.text((x - _px(15), y + n + _px(28)), "Cut along the gray line. Mount flat.", fill=0, font=f)
        _ruler(draw, x, page.height - _px(35))
        pages.append(page)
    pages[0].save(out, "PDF", resolution=DPI, save_all=True, append_images=pages[1:])


def calibration_board(out: str | Path, paper: str = "letter") -> None:
    import cv2
    from PIL import Image, ImageDraw
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
    board = cv2.aruco.CharucoBoard((11, 8), 20.0, 15.0, d)
    page = _page(paper, landscape=True)
    w, h = _px(220), _px(160)
    art = Image.fromarray(board.generateImage((2200, 1600))).resize((w, h), Image.LANCZOS)
    page.paste(art, ((page.width - w) // 2, _px(12)))
    _ruler(ImageDraw.Draw(page), (page.width - w) // 2, page.height - _px(20))
    page.save(out, "PDF", resolution=DPI)
