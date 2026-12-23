#!/usr/bin/env python3
"""Builds crates/app/assets/AppIcon.icns from crates/app/assets/icon.png.

Requires Pillow for resizing (development-time tool only; the generated .icns is committed
and the release scripts do not need Pillow). Run from anywhere:
    python scripts/make-icns.py
"""

from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / "crates" / "app" / "assets" / "icon.png"
OUTPUT = ROOT / "crates" / "app" / "assets" / "AppIcon.icns"

# ICNS element types and their pixel sizes. Retina variants reuse the same PNG sizes
# under the @2x element types.
CHUNKS = [
    (b"icp4", 16),
    (b"icp5", 32),
    (b"icp6", 64),
    (b"ic07", 128),
    (b"ic08", 256),
    (b"ic09", 512),
    (b"ic10", 1024),
    (b"ic11", 32),
    (b"ic12", 64),
    (b"ic13", 256),
    (b"ic14", 512),
]


def main() -> None:
    source = Image.open(SOURCE).convert("RGBA")

    def png_for(size: int) -> bytes:
        image = source.resize((size, size), Image.Resampling.LANCZOS)
        from io import BytesIO

        buffer = BytesIO()
        image.save(buffer, format="PNG", optimize=True)
        return buffer.getvalue()

    encoded = {size: png_for(size) for _, size in CHUNKS}
    elements = []
    for kind, size in CHUNKS:
        payload = encoded[size]
        elements.append(kind + (8 + len(payload)).to_bytes(4, "big") + payload)
    body = b"".join(elements)
    OUTPUT.write_bytes(b"icns" + (8 + len(body)).to_bytes(4, "big") + body)
    print(f"wrote {OUTPUT} ({OUTPUT.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
