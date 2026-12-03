"""Resolve physical geometry for a new simulation and preserve recorded coordinates."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_MAP = "dimensions-v2"


def load_course(map_id=DEFAULT_MAP):
    return json.loads((HERE / "maps" / map_id / "course.json").read_bytes())


def with_course(cfg):
    course = load_course(cfg.get("map_id", DEFAULT_MAP))
    return dict(cfg, map_id=course["id"], track_texture=course["texture"],
                origin_px=course["origin_px"], span_px=course["span_px"],
                span_x_m=course["span_x_m"], span_y_m=course["span_y_m"],
                start_fraction=course["start_x_m"]/course["span_x_m"])


def historical_record_config(cfg):
    # These archived poses and video control points were registered in the old frame.
    clean = {k:v for k,v in cfg.items()
             if k not in ("map_id","track_texture","origin_px","span_px")}
    return dict(clean, span_x_m=5.20, span_y_m=1.88, start_fraction=.356)
