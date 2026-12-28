"""One stator pitch, parameterized independently of machine size and winding."""
from math import pi

import numpy as np


def _sections():
    # Widths are percentages of slot pitch. The mouth is relative to body
    # width, tip and shoulder are fractions of depth, rounding scales with fit.
    rows = [
        # name, width, mouth, tip, shoulder, floor, bow, rounding
        ("Classic shoe",       52, 34,  9, 16, 52,  0, 40),
        ("Short shoe",         56, 48,  5, 10, 56,  0, 25),
        ("Deep shoe",          52, 30, 17, 12, 52,  0, 35),
        ("Broad shoe",         60, 20, 10, 18, 60,  0, 32),
        ("Long shoulder",      58, 24,  6, 30, 58,  0, 45),
        ("Narrow tooth",       68, 36,  8, 16, 68,  0, 32),
        ("Wide tooth",         38, 44, 10, 12, 38,  0, 50),
        ("Flat bottom",        54, 36,  8, 12, 54,  0,  0),
        ("Round bottom",       50, 30,  8, 14, 50,  0, 90),
        ("Open radial",        52,100,  0, 12, 52,  0,  0),
        ("Open narrow",        36,100,  0, 12, 36,  0, 15),
        ("Open wide",          66,100,  0, 12, 66,  0, 12),
        ("Open round",         48,100,  0, 12, 48,  0, 85),
        ("Open flared",        38,100,  0,  4, 64,  0, 35),
        ("Open tapered",       64,100,  0,  4, 36,  0, 30),
        ("Semi-open",          54, 72,  5, 10, 54,  0, 28),
        ("Semi-open flared",   44, 68,  7, 12, 64,  0, 42),
        ("Semi-open tapered",  62, 64,  7, 12, 40,  0, 35),
        ("Flared pocket",      40, 35,  8, 15, 66,  0, 50),
        ("Flared flat",        42, 30, 10, 20, 70,  0,  0),
        ("Flared round",       38, 38,  8, 14, 62,  0, 82),
        ("Tapered pocket",     64, 30, 10, 18, 38,  0, 35),
        ("Tapered flat",       68, 32,  7, 20, 32,  0,  0),
        ("Tapered round",      60, 28,  6, 14, 42,  0, 84),
        ("Oval pocket",        40, 45,  6, 18, 36, 22, 78),
        ("Barrel pocket",      46, 34, 10, 15, 46, 16, 42),
        ("Pear pocket",        32, 50,  7, 16, 58, 14, 85),
        ("Bell pocket",        40, 36,  9, 16, 68, -9, 50),
        ("Waisted pocket",     58, 40,  8, 12, 58,-13, 35),
        ("Keyhole pocket",     32, 62, 17, 12, 40, 24, 88),
    ]
    return {name: dict(width=float(width), mouth=float(mouth), tip=float(tip),
                       shoulder=float(shoulder), floor=float(floor), bow=float(bow),
                       rounding=rounding)
            for name, width, mouth, tip, shoulder, floor, bow, rounding in rows}


SECTIONS = _sections()


def fillet_limit(radius, depth, outer, slots, floor):
    base = radius + (-depth if outer else depth)
    return max(0., min(depth * .3, pi * base * floor / (100 * slots) * .9))


def section_shape(name, project):
    if not isinstance(name, str) or name not in SECTIONS:
        raise ValueError("Unknown stator section.")
    shape = SECTIONS[name].copy()
    limit = fillet_limit(project["radius"], project["depth"], project["outer"],
                         project["slots"], shape["floor"])
    shape["fillet"] = limit * shape.pop("rounding") / 100
    return shape


def slot_width(d, depth):
    """Fraction of pitch available to a slot at each radial depth in mm."""
    tip = d.tip * d.depth / 100
    shoulder = d.shoulder * d.depth / 100
    ramp = np.clip((depth - tip) / shoulder, 0, 1)
    width = d.width * (1 + (d.mouth * .01 - 1) * (1-ramp))
    t = np.clip((depth - tip - shoulder) / (d.depth - d.fillet - tip - shoulder), 0, 1)
    width += ((d.floor or d.width) - d.width) * t + 4 * d.bow * t * (1-t)
    width *= .01
    if d.fillet:
        radius = d.radius + (-1 if d.outer else 1) * np.minimum(depth, d.depth)
        h = np.clip(depth - (d.depth - d.fillet), 0, d.fillet)
        trim = d.fillet - np.sqrt(np.maximum(0, d.fillet**2 - h**2))
        width -= trim * d.slots / (pi * radius)
    return width
