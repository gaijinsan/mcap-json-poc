import argparse
import base64
import csv
import datetime
import json
import struct
import sys
import typing
from pathlib import Path
from mcap.writer import Writer
from mcap.well_known import SchemaEncoding, MessageEncoding

parser = argparse.ArgumentParser()
parser.add_argument("csv")
parser.add_argument("output")
args = parser.parse_args()

def point_reader(csv_path: typing.Union[str, Path]):
    with open(csv_path, "r") as f:
      for timestring, i, _, x, y, z, _, _, _ in csv.reader(f):
        timestamp = datetime.datetime.strptime(timestring, "%Y%m%dT%H%M%S.%f")
        yield (timestamp, float(i), float(x), float(y), float(z))

float32 = 7  # dataype ID as defined in the schema
pointcloud = {
    "point_stride": (4 + 4 + 4 + 4),  # four bytes per float
    "fields": [
      {"name": "x", "offset": 0, "type": float32},
      {"name": "y", "offset": 4, "type": float32},
      {"name": "z", "offset": 8, "type": float32},
      {"name": "i", "offset": 12, "type": float32},
    ],
}

points = bytearray()
base_timestamp = None
for point_timestamp, i, x, y, z in point_reader(args.csv):
    if base_timestamp is None:
      base_timestamp = point_timestamp
    points.extend(struct.pack("<ffff", x, y, z, i))
assert base_timestamp is not None, "found no points in input csv"
pointcloud["data"] = base64.b64encode(points).decode("utf-8")

pointcloud["pose"] = {
    "position": {"x": 0, "y": 0, "z": 0},
    "orientation": {"x": 0, "y": 0, "z": 0, "w": 1},
}
pointcloud["frame_id"] = "lidar"

with open(args.output, "wb") as f:
    writer = Writer(f)
    writer.start()

    with open(Path(__file__).parent / "PointCloud.json", "rb") as f:
        schema = f.read()

        schema_id = writer.register_schema(
            name="foxglove.PointCloud",
            encoding=SchemaEncoding.JSONSchema,
            data=schema,
        )

        channel_id = writer.register_channel(
            topic="pointcloud",
            message_encoding=MessageEncoding.JSON,
            schema_id=schema_id,
        )

        pointcloud["timestamp"] = {
            "sec": int(base_timestamp.timestamp()),
            "nsec": base_timestamp.microsecond * 1000,
        }

    writer.add_message(
        channel_id,
        log_time=int(base_timestamp.timestamp() * 1e9),
        data=json.dumps(pointcloud).encode("utf-8"),
        publish_time=int(base_timestamp.timestamp() * 1e9),
    )

    writer.finish()
