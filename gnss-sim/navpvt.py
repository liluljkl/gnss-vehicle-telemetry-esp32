"""UBX-NAV-PVT frame encoder (u-blox M10 interface description, 92-byte payload)."""

import math
import struct
from dataclasses import dataclass

NAV_PVT_LEN = 92
GPS_WEEK_MS = 604_800_000

# Payload layout, little-endian. Field names follow the u-blox documentation.
_PAYLOAD = struct.Struct("<IHBBBBBBIiBBBBiiiiIIiiiiiIIHH4siHH")
assert _PAYLOAD.size == NAV_PVT_LEN


@dataclass
class Epoch:
    """One navigation solution. Units match what the receiver reports."""

    itow_ms: int
    ground_speed_ms: float
    vel_down_ms: float = 0.0
    heading_deg: float = 0.0
    lat_deg: float = 54.6872
    lon_deg: float = 25.2797
    height_m: float = 120.0
    fix_type: int = 3          # 0 no fix, 2 = 2D, 3 = 3D
    fix_ok: bool = True        # flags bit 0, gnssFixOK
    num_sv: int = 18
    speed_acc_ms: float = 0.15
    h_acc_m: float = 0.8


def checksum(data: bytes) -> bytes:
    """8-bit Fletcher checksum over class, id, length and payload."""
    ck_a = ck_b = 0
    for byte in data:
        ck_a = (ck_a + byte) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return bytes((ck_a, ck_b))


def frame(msg_class: int, msg_id: int, payload: bytes) -> bytes:
    body = struct.pack("<BBH", msg_class, msg_id, len(payload)) + payload
    return b"\xb5\x62" + body + checksum(body)


def nav_pvt_payload(e: Epoch) -> bytes:
    heading = math.radians(e.heading_deg)
    vel_n = e.ground_speed_ms * math.cos(heading)
    vel_e = e.ground_speed_ms * math.sin(heading)
    tow_s = e.itow_ms // 1000
    return _PAYLOAD.pack(
        e.itow_ms,
        2026, 11, 7,                                   # year, month, day
        (tow_s // 3600) % 24, (tow_s // 60) % 60, tow_s % 60,
        0x07,                                          # validDate | validTime | fullyResolved
        20,                                            # tAcc, ns
        0,                                             # nano
        e.fix_type,
        0x01 if e.fix_ok else 0x00,
        0,                                             # flags2
        e.num_sv,
        round(e.lon_deg * 1e7),
        round(e.lat_deg * 1e7),
        round(e.height_m * 1000),                      # height above ellipsoid
        round(e.height_m * 1000),                      # hMSL
        round(e.h_acc_m * 1000),
        round(e.h_acc_m * 1500),                       # vAcc
        round(vel_n * 1000),
        round(vel_e * 1000),
        round(e.vel_down_ms * 1000),
        round(e.ground_speed_ms * 1000),
        round(e.heading_deg * 1e5),
        round(e.speed_acc_ms * 1000),
        round(0.5 * 1e5),                              # headAcc
        120,                                           # pDOP 1.20
        0,                                             # flags3
        bytes(4),
        0, 0, 0,                                       # headVeh, magDec, magAcc
    )


def nav_pvt_frame(e: Epoch) -> bytes:
    return frame(0x01, 0x07, nav_pvt_payload(e))
