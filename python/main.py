import json
import time
from datetime import datetime, timezone

from arduino.app_bricks.dbstorage_sqlstore import DBStorageSQLStoreError, SQLStore
from arduino.app_bricks.dbstorage_tsstore import TimeSeriesStore, TimeSeriesStoreError
from arduino.app_bricks.web_ui import WebUI
from arduino.app_utils import App, Bridge

from protocol import ADC_MAX, ANALOG_CHANNELS, ANALOG_SPANS_IN, analog_to_inches, parse_input_data

VREF = 3.3
HISTORY_LIMIT = 120
SNAPSHOT_INTERVAL_MS = 10000
SNAPSHOT_TABLE = "acquisition"
ANALOG_MEASURES = [f"a{i}" for i in range(ANALOG_CHANNELS)]
ANALOG_IN_MEASURES = [f"a{i}_in" for i in range(ANALOG_CHANNELS)]

db = TimeSeriesStore()
snapshot_db = SQLStore("acquisition.db")
ui = WebUI()

latest = {}
history = []
last_snapshot_ts = 0

snapshot_columns = {"id": "INTEGER PRIMARY KEY", "ts": "INTEGER"}
snapshot_columns.update({name: "REAL" for name in ANALOG_MEASURES})
snapshot_columns.update({name: "REAL" for name in ANALOG_IN_MEASURES})
snapshot_columns.update({"lat": "REAL", "lon": "REAL", "alt": "REAL"})
snapshot_db.create_table(SNAPSHOT_TABLE, snapshot_columns)


def write_snapshot(ts: int, volts: list[float], inches: list[float], gps: dict):
    row = {"ts": ts}
    row.update(dict(zip(ANALOG_MEASURES, volts)))
    if gps["valid"]:
        row["lat"] = gps["lat"]
        row["lon"] = gps["lon"]
        row["alt"] = gps["alt"]
    full_row = dict(row)
    full_row.update(dict(zip(ANALOG_IN_MEASURES, inches)))
    try:
        snapshot_db.store(SNAPSHOT_TABLE, full_row)
    except DBStorageSQLStoreError as exc:
        try:
            snapshot_db.store(SNAPSHOT_TABLE, row)
            print(f"SQLStore: inches columns unavailable ({exc})")
        except DBStorageSQLStoreError as fallback_exc:
            print(f"SQLStore write failed: {fallback_exc}")


def on_input_data(payload: str):
    try:
        sample = parse_input_data(payload)
    except (ValueError, KeyError, json.JSONDecodeError) as exc:
        print(f"Invalid input_data payload: {exc}")
        return
    ts = int(time.time() * 1000)
    raw = list(sample.analog_raw)
    volts = [round(value * VREF / ADC_MAX, 4) for value in raw]
    inches = analog_to_inches(raw)
    gps = {
        "valid": sample.gps.valid,
        "lat": round(sample.gps.lat, 6),
        "lon": round(sample.gps.lon, 6),
        "alt": round(sample.gps.alt, 2),
        "speed": round(sample.gps.speed, 2),
        "course": round(sample.gps.course, 2),
        "sats": sample.gps.sats,
        "quality": sample.gps.quality,
        "hdop": round(sample.gps.hdop, 2),
        "time": sample.gps.time,
    }
    diag = {
        "rx_bytes": sample.diag.rx_bytes,
        "tx_bytes": sample.diag.tx_bytes,
        "rx_rate": round(sample.diag.rx_rate, 1),
        "tx_rate": round(sample.diag.tx_rate, 1),
        "sentences": sample.diag.sentences,
        "sentence_rate": round(sample.diag.sentence_rate, 2),
        "checksum_errors": sample.diag.checksum_errors,
        "sentence_counts": dict(sample.diag.sentence_counts),
        "last_nmea": sample.diag.last_nmea,
    }
    message = {
        "ts": ts,
        "analog_raw": raw,
        "analog_v": volts,
        "analog_in": inches,
        "analog_spans_in": [list(span) for span in ANALOG_SPANS_IN],
        "gps": gps,
        "diag": diag,
    }
    latest.clear()
    latest.update(message)
    history.append({
        "ts": ts,
        "analog_v": volts,
        "analog_in": inches,
        "valid": gps["valid"],
        "lat": gps["lat"],
        "lon": gps["lon"],
        "alt": gps["alt"],
        "speed": gps["speed"],
        "sats": gps["sats"],
        "hdop": gps["hdop"],
        "rx_rate": diag["rx_rate"],
        "tx_rate": diag["tx_rate"],
        "sentence_rate": diag["sentence_rate"],
        "checksum_errors": diag["checksum_errors"],
    })
    if len(history) > HISTORY_LIMIT:
        del history[:-HISTORY_LIMIT]

    global last_snapshot_ts
    if ts - last_snapshot_ts >= SNAPSHOT_INTERVAL_MS:
        last_snapshot_ts = ts
        write_snapshot(ts, volts, inches, gps)

    ui.send_message("input_data", message)

    try:
        for name, value in zip(ANALOG_MEASURES, volts):
            db.write_sample(name, value, ts)
        for name, value in zip(ANALOG_IN_MEASURES, inches):
            db.write_sample(name, value, ts)
        for name, value in (
            ("gps_rx_rate", diag["rx_rate"]),
            ("gps_tx_rate", diag["tx_rate"]),
            ("gps_sentence_rate", diag["sentence_rate"]),
            ("gps_checksum_errors", diag["checksum_errors"]),
        ):
            db.write_sample(name, value, ts)
        if gps["valid"]:
            for name, value in (
                ("gps_lat", gps["lat"]),
                ("gps_lon", gps["lon"]),
                ("gps_alt", gps["alt"]),
                ("gps_speed", gps["speed"]),
                ("gps_sats", gps["sats"]),
                ("gps_hdop", gps["hdop"]),
            ):
                db.write_sample(name, value, ts)
    except TimeSeriesStoreError as exc:
        print(f"TimeSeriesStore write failed: {exc}")


def get_latest():
    return {"latest": dict(latest), "history": list(history)}


def get_samples(measure: str, start: str, aggr_window: str):
    samples = db.read_samples(
        measure=measure,
        start_from=start,
        aggr_window=aggr_window,
        aggr_func="mean",
        limit=200,
    )
    return [{"ts": sample[1], "value": sample[2]} for sample in samples]


def get_snapshots():
    rows = []
    for row in snapshot_db.read(SNAPSHOT_TABLE, order_by="ts DESC", limit=50):
        item = dict(row)
        ts = item.pop("ts", None)
        if ts is not None:
            item["datetime"] = datetime.fromtimestamp(ts / 1000, tz=timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S")
        else:
            item["datetime"] = ""
        ordered = {"id": item.pop("id", None), "datetime": item.pop("datetime", "")}
        ordered.update(item)
        rows.append(ordered)
    return rows


Bridge.provide("input_data", on_input_data)
ui.expose_api("GET", "/latest", get_latest)
ui.expose_api("GET", "/samples/{measure}/{start}/{aggr_window}", get_samples)
ui.expose_api("GET", "/snapshots", get_snapshots)

App.run()
