#!/usr/bin/env python3
"""Generate 1:1 vector PDFs of the two-marker landing target.

Matches the SITL model `aruco_cargo_80mm` and the Pi `aruco.yaml`:
DICT_5X5_50, ID 0 outer black square 160 mm, ID 1 outer black square 80 mm.
Each marker is drawn module-by-module as vector rectangles, so printing at
"Actual size / 100 %" gives the exact physical size. A 100 mm scale bar on
every page lets the operator verify the print with a ruler.
"""

import argparse
from pathlib import Path

import cv2
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

DICTIONARY = cv2.aruco.DICT_5X5_50
MODULES = 7  # 5x5 data bits plus a one-module black border


def marker_modules(marker_id):
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    image = cv2.aruco.drawMarker(dictionary, marker_id, MODULES, borderBits=1)
    return image < 128  # True = black module


def draw_marker(pdf, marker_id, size_mm, centre_x, centre_y):
    modules = marker_modules(marker_id)
    cell = size_mm * mm / MODULES
    left = centre_x - size_mm * mm / 2
    top = centre_y + size_mm * mm / 2
    pdf.setFillColorRGB(0, 0, 0)
    pdf.setStrokeColorRGB(0, 0, 0)
    for row in range(MODULES):
        for col in range(MODULES):
            if modules[row, col]:
                # Slight overlap avoids hairline gaps between modules.
                pdf.rect(left + col * cell, top - (row + 1) * cell,
                         cell + 0.05, cell + 0.05, stroke=0, fill=1)


def draw_scale_and_text(pdf, page_w, lines):
    pdf.setFillColorRGB(0, 0, 0)
    pdf.setLineWidth(0.6)
    x0, y0 = 15 * mm, 15 * mm
    pdf.line(x0, y0, x0 + 100 * mm, y0)
    for tick in range(0, 101, 10):
        height = 4 * mm if tick % 50 == 0 else 2 * mm
        pdf.line(x0 + tick * mm, y0, x0 + tick * mm, y0 + height)
    pdf.setFont('Helvetica', 8)
    pdf.drawString(x0, y0 - 4 * mm, '0')
    pdf.drawString(x0 + 96 * mm, y0 - 4 * mm, '100 mm')
    pdf.setFont('Helvetica', 9)
    # Above the scale bar, so long lines also fit on A4.
    for index, text in enumerate(lines):
        pdf.drawString(x0, y0 + 8 * mm + (len(lines) - 1 - index) * 4.5 * mm,
                       text)


def page(pdf, pagesize, marker_id, size_mm, lines):
    page_w, page_h = pagesize
    pdf.setPageSize(pagesize)
    draw_marker(pdf, marker_id, size_mm, page_w / 2, page_h / 2 + 10 * mm)
    # "TOP" arrow: keep ID 0 and ID 1 in the same orientation.
    top_y = page_h / 2 + 10 * mm + size_mm * mm / 2 + 8 * mm
    pdf.setFont('Helvetica-Bold', 11)
    pdf.drawCentredString(page_w / 2, top_y, '^ TOP ^')
    draw_scale_and_text(pdf, page_w, lines)
    pdf.showPage()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    common = 'Print at 100 % / Actual size. Check the scale bar = 100 mm.'

    id0 = args.output_dir / 'landing_target_id0_160mm_A4.pdf'
    pdf = canvas.Canvas(str(id0), pagesize=A4)
    pdf.setTitle('ArUco DICT_5X5_50 ID 0, 160 mm')
    page(pdf, A4, 0, 160, [
        'ArUco DICT_5X5_50  ID 0  outer black square 160 x 160 mm (A4).',
        common,
        'Mount flat on a white matte board >= 330 x 330 mm (as in SITL).'])
    pdf.save()

    id1 = args.output_dir / 'landing_target_id1_80mm_A4.pdf'
    pdf = canvas.Canvas(str(id1), pagesize=A4)
    pdf.setTitle('ArUco DICT_5X5_50 ID 1, 80 mm')
    page(pdf, A4, 1, 80, [
        'ArUco DICT_5X5_50  ID 1  80 x 80 mm (A4).',
        common,
        'Cut on the black edge; glue on top of the',
        '80 x 80 x 50 mm package, same TOP direction as ID 0.'])
    pdf.save()
    print(id0)
    print(id1)


if __name__ == '__main__':
    main()
