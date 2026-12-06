#!/usr/bin/env python3
# Scandium Scanner - 3D scanning on Linux with the Revopoint MINI and the Kinect for Xbox 360
# Copyright (C) 2026 Henrik Wetterström
#
# This program is free software: you can redistribute it and/or modify it under the terms of the
# GNU General Public License as published by the Free Software Foundation, either version 3 of the
# License, or (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
# even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
# General Public License for more details.
#
# You should have received a copy of the GNU General Public License along with this program. If not,
# see <https://www.gnu.org/licenses/>.
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""Writes an A4 PDF with camera-calibration checkerboards (exact mm, no dependencies).

Usage: make_checkerboard.py [out.pdf]            two small boards for the Revopoint MINI
       make_checkerboard.py --kinect [out.pdf]   one large board for the Kinect (0.6-1.2 m)
"""
import sys

MM = 72 / 25.4  # PDF points per millimetre
W, H = 210, 297  # A4 in mm


def board(ops, x0, y0, cols, rows, sq):
    """Checkerboard with its top-left corner at (x0, y0) mm from the page's top-left."""
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                x = x0 + c * sq
                y = H - (y0 + (r + 1) * sq)  # PDF y axis points up
                ops.append(f"{x*MM:.3f} {y*MM:.3f} {sq*MM:.3f} {sq*MM:.3f} re f")


def text(ops, x, y, size, s):
    s = s.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
    ops.append(f"BT /F1 {size} Tf {x*MM:.3f} {(H-y)*MM:.3f} Td ({s}) Tj ET")


def line(ops, x1, y1, x2, y2, width=0.3):
    ops.append(f"{width*MM:.3f} w {x1*MM:.3f} {(H-y1)*MM:.3f} m {x2*MM:.3f} {(H-y2)*MM:.3f} l S")


def main(path):
    ops = ["0 g 0 G"]
    text(ops, 20, 18, 14, "Revopoint MINI calibration checkerboards")
    text(ops, 20, 25, 9, "Print at 100% / Actual size (no 'fit to page'). Glue flat onto stiff card; keep it flat and clean.")
    text(ops, 20, 30, 9, "Check the print: both lines below must measure exactly 50.0 mm.")
    # scale check: horizontal and vertical 50 mm with end ticks
    line(ops, 20, 38, 70, 38); line(ops, 20, 36, 20, 40); line(ops, 70, 36, 70, 40)
    text(ops, 74, 39, 8, "50 mm")
    line(ops, 100, 33, 100, 83); line(ops, 98, 33, 102, 33); line(ops, 98, 83, 102, 83)
    text(ops, 104, 59, 8, "50 mm")

    # board A: 10 x 7 squares of 7 mm = 70 x 49 mm (9 x 6 inner corners)
    text(ops, 20, 95, 10, "Board A: 10 x 7 squares, 7.0 mm (9 x 6 inner corners) - for close range")
    board(ops, 20, 100, 10, 7, 7.0)

    # board B: 10 x 7 squares of 10 mm = 100 x 70 mm (9 x 6 inner corners)
    text(ops, 20, 170, 10, "Board B: 10 x 7 squares, 10.0 mm (9 x 6 inner corners) - fits the 200 mm turntable")
    board(ops, 20, 175, 10, 7, 10.0)
    text(ops, 20, 260, 8, "Cut each board out with at least one square of white margin all around.")

    write_pdf(path, ops)


def main_kinect(path):
    """One board for the Kinect: 6 x 9 squares of 28 mm (5 x 8 inner corners) on the whole page."""
    ops = ["0 g 0 G"]
    text(ops, 20, 13, 12, "Kinect calibration checkerboard: 6 x 9 squares of 28.0 mm (5 x 8 inner corners)")
    text(ops, 20, 19, 8, "Print at 100% / Actual size. Glue flat onto stiff card or board. The line below must measure 100.0 mm.")
    line(ops, 20, 24, 120, 24)
    line(ops, 20, 22, 20, 26)
    line(ops, 120, 22, 120, 26)
    text(ops, 124, 25, 8, "100 mm")
    board(ops, 21, 35, 6, 9, 28.0)
    write_pdf(path, ops)


def write_pdf(path, ops):
    content = "\n".join(ops).encode("latin-1")
    objs = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W*MM:.3f} {H*MM:.3f}] "
        f"/Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>".encode(),
        b"<< /Length %d >>\nstream\n" % len(content) + content + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    ]
    out = bytearray(b"%PDF-1.4\n")
    offsets = []
    for i, o in enumerate(objs, 1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % i + o + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    for off in offsets:
        out += b"%010d 00000 n \n" % off
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    with open(path, "wb") as f:
        f.write(out)


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--kinect":
        main_kinect(args[1] if len(args) > 1 else "checkerboard-kinect.pdf")
    else:
        main(args[0] if args else "checkerboard.pdf")
