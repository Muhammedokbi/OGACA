#!/usr/bin/env python3
"""Shared WGS84 ENU <-> LLA math (same axes as LIO-SAM's gpsTools.hpp).

Used by stable_gps_path.py and by anything else that needs to anchor a
map-frame XY offset to a live GPS fix (e.g. nav2_avoidance escape paths).
"""

import math
from typing import Tuple

WGS84_A = 6378137.0
WGS84_B = 6356752.31424518


def lla_to_ecef(lat_deg: float, lon_deg: float, alt: float) -> Tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)

    earth_r = WGS84_A * WGS84_A / math.sqrt(
        (WGS84_A * math.cos(lat)) ** 2 + (WGS84_B * math.sin(lat)) ** 2
    )

    x = (earth_r + alt) * math.cos(lat) * math.cos(lon)
    y = (earth_r + alt) * math.cos(lat) * math.sin(lon)
    z = ((WGS84_B / WGS84_A) ** 2 * earth_r + alt) * math.sin(lat)
    return x, y, z


def ecef_to_lla(x: float, y: float, z: float) -> Tuple[float, float, float]:
    e = math.sqrt((WGS84_A ** 2 - WGS84_B ** 2) / WGS84_A ** 2)
    e2 = math.sqrt((WGS84_A ** 2 - WGS84_B ** 2) / WGS84_B ** 2)
    p = math.hypot(x, y)
    theta = math.atan2(z * WGS84_A, p * WGS84_B)

    lon = math.atan2(y, x)
    lat = math.atan2(
        z + e2 ** 2 * WGS84_B * math.sin(theta) ** 3,
        p - e ** 2 * WGS84_A * math.cos(theta) ** 3,
    )

    earth_r = WGS84_A ** 2 / math.sqrt(
        (WGS84_A * math.cos(lat)) ** 2 + (WGS84_B * math.sin(lat)) ** 2
    )
    alt = p / math.cos(lat) - earth_r
    return math.degrees(lat), math.degrees(lon), alt


def enu_offset_to_lla(
    east: float,
    north: float,
    up: float,
    origin_lla: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    lat0_deg, lon0_deg, alt0 = origin_lla
    lat0 = math.radians(lat0_deg)
    lon0 = math.radians(lon0_deg)
    ox, oy, oz = lla_to_ecef(lat0_deg, lon0_deg, alt0)

    x = (
        -math.sin(lon0) * east
        - math.cos(lon0) * math.sin(lat0) * north
        + math.cos(lon0) * math.cos(lat0) * up
        + ox
    )
    y = (
        math.cos(lon0) * east
        - math.sin(lon0) * math.sin(lat0) * north
        + math.sin(lon0) * math.cos(lat0) * up
        + oy
    )
    z = math.cos(lat0) * north + math.sin(lat0) * up + oz

    return ecef_to_lla(x, y, z)
