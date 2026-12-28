from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any

ANALOG_CHANNELS = 6
ADC_MAX = 4095
VREF = 3.3
ANALOG_SPANS_IN = ((10.0, 15.0), (15.0, 20.0), (20.0, 25.0), (25.0, 30.0), (30.0, 35.0), (35.0, 40.0))
SENTENCE_KEYS = ("GGA", "RMC", "GSV", "GSA", "VTG", "GLL", "other")


@dataclass(frozen=True)
class GpsData:
    """Decoded GNSS fix. Zeroed when valid is False (no fresh NMEA fix)."""

    valid: bool  # True if fix is valid, quality > 0, and last sentence < 5 s old
    lat: float  # Latitude in decimal degrees (negative for south)
    lon: float  # Longitude in decimal degrees (negative for west)
    alt: float  # Altitude above sea level in meters (GGA field 9)
    speed: float  # Speed over ground in knots (RMC field 7)
    course: float  # Course over ground in degrees (RMC field 8)
    sats: int  # Number of satellites used for the fix (GGA field 7)
    quality: int  # NMEA fix quality: 0 invalid, 1 GPS, 2 DGPS, etc. (GGA field 6)
    hdop: float  # Horizontal dilution of precision (GGA field 8)
    time: str  # UTC fix time as HHMMSS.ss from the NMEA sentence


@dataclass(frozen=True)
class GpsDiag:
    """UART I/O and NMEA parser diagnostics since sketch startup."""

    rx_bytes: int  # Total bytes read from the GPS on Serial3
    tx_bytes: int  # Total bytes written to the GPS on Serial3
    rx_rate: float  # Bytes received per second over the last publish interval
    tx_rate: float  # Bytes transmitted per second over the last publish interval
    sentences: int  # Total checksum-valid NMEA sentences parsed
    sentence_rate: float  # Valid NMEA sentences per second over the last publish interval
    checksum_errors: int  # NMEA lines rejected for bad checksum or line overflow
    sentence_counts: dict[str, int]  # Valid sentence counts by type (keys in SENTENCE_KEYS)
    last_nmea: str  # Most recent valid sentence, without the "*checksum" suffix


@dataclass(frozen=True)
class InputData:
    """Typed representation of the single JSON payload sent over Bridge.notify("input_data", ...)."""

    analog_raw: list[int]  # 12-bit ADC readings (0..4095) for A0..A5, at VREF 3.3 V
    gps: GpsData  # Decoded GNSS fix
    diag: GpsDiag  # GPS UART and NMEA parser diagnostics


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _as_int(name: str, value: Any, minimum: int | None = None) -> int:
    _require(isinstance(value, int) and not isinstance(value, bool), f"{name} must be an int")
    if minimum is not None:
        _require(value >= minimum, f"{name} must be >= {minimum}")
    return value


def _as_number(name: str, value: Any) -> float:
    _require(isinstance(value, (int, float)) and not isinstance(value, bool), f"{name} must be a number")
    return float(value)


def _as_str(name: str, value: Any) -> str:
    _require(isinstance(value, str), f"{name} must be a string")
    return value


def _as_bool(name: str, value: Any) -> bool:
    _require(isinstance(value, bool), f"{name} must be a bool")
    return value


def parse_input_data(payload: str) -> InputData:
    _require(isinstance(payload, str) and payload != "", "payload must be a non-empty JSON string")
    data = json.loads(payload)
    _require(isinstance(data, dict), "payload must be a JSON object")

    raw = data["analog_raw"]
    _require(isinstance(raw, list) and len(raw) == ANALOG_CHANNELS, f"analog_raw must be a {ANALOG_CHANNELS}-item list")
    analog_raw: list[int] = []
    for i, value in enumerate(raw):
        analog_raw.append(_as_int(f"analog_raw[{i}]", value, minimum=0))
        _require(analog_raw[i] <= ADC_MAX, f"analog_raw[{i}] must be <= {ADC_MAX}")

    gps_raw = data["gps"]
    _require(isinstance(gps_raw, dict), "gps must be an object")
    gps = GpsData(
        valid=_as_bool("gps.valid", gps_raw["valid"]),
        lat=_as_number("gps.lat", gps_raw["lat"]),
        lon=_as_number("gps.lon", gps_raw["lon"]),
        alt=_as_number("gps.alt", gps_raw["alt"]),
        speed=_as_number("gps.speed", gps_raw["speed"]),
        course=_as_number("gps.course", gps_raw["course"]),
        sats=_as_int("gps.sats", gps_raw["sats"], minimum=0),
        quality=_as_int("gps.quality", gps_raw["quality"], minimum=0),
        hdop=_as_number("gps.hdop", gps_raw["hdop"]),
        time=_as_str("gps.time", gps_raw["time"]),
    )
    _require(-90.0 <= gps.lat <= 90.0, "gps.lat out of range")
    _require(-180.0 <= gps.lon <= 180.0, "gps.lon out of range")
    _require(gps.hdop >= 0.0, "gps.hdop must be >= 0")

    diag_raw = data["diag"]
    _require(isinstance(diag_raw, dict), "diag must be an object")
    counts_raw = diag_raw["sentence_counts"]
    _require(isinstance(counts_raw, dict), "diag.sentence_counts must be an object")
    _require(set(counts_raw.keys()) == set(SENTENCE_KEYS), "diag.sentence_counts keys mismatch")
    sentence_counts = {key: _as_int(f"diag.sentence_counts.{key}", counts_raw[key], minimum=0) for key in SENTENCE_KEYS}
    diag = GpsDiag(
        rx_bytes=_as_int("diag.rx_bytes", diag_raw["rx_bytes"], minimum=0),
        tx_bytes=_as_int("diag.tx_bytes", diag_raw["tx_bytes"], minimum=0),
        rx_rate=_as_number("diag.rx_rate", diag_raw["rx_rate"]),
        tx_rate=_as_number("diag.tx_rate", diag_raw["tx_rate"]),
        sentences=_as_int("diag.sentences", diag_raw["sentences"], minimum=0),
        sentence_rate=_as_number("diag.sentence_rate", diag_raw["sentence_rate"]),
        checksum_errors=_as_int("diag.checksum_errors", diag_raw["checksum_errors"], minimum=0),
        sentence_counts=sentence_counts,
        last_nmea=_as_str("diag.last_nmea", diag_raw["last_nmea"]),
    )

    return InputData(analog_raw=analog_raw, gps=gps, diag=diag)


def analog_to_inches(raw: list[int]) -> list[float]:
    """Map each 0..ADC_MAX reading linearly onto its configured inch span, clamped."""
    return [
        round(low + min(1.0, max(0.0, value / ADC_MAX)) * (high - low), 3)
        for value, (low, high) in zip(raw, ANALOG_SPANS_IN)
    ]
