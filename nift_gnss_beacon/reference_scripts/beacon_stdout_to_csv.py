import sys
import csv
import ast
import time
from pathlib import Path

# Output CSV
OUT_DIR = Path(__file__).resolve().parent.parent / "data"
OUT_DIR.mkdir(exist_ok=True)

CSV_PATH = OUT_DIR / "beacon_from_stdout.csv"

FIELDS = [
    "recv_ts",
    "beacon_id",
    "latitude",
    "longitude",
    "elevation",
    "speed",
    "heading",
    "source"
]

csv_file = open(CSV_PATH, "a", newline="")
writer = csv.DictWriter(csv_file, fieldnames=FIELDS)

if csv_file.tell() == 0:
    writer.writeheader()

print(f"📥 Writing beacon data to {CSV_PATH}", file=sys.stderr)

for line in sys.stdin:
    line = line.strip()

    if not line.startswith("Beacon update:"):
        continue

    try:
        # Extract "{...}"
        payload_str = line.split("Beacon update:", 1)[1].strip()
        data = ast.literal_eval(payload_str)
    except Exception as e:
        print("❌ Parse error:", e, file=sys.stderr)
        continue

    recv_ts = time.time()

    # Case 1: state.dynamics
    if isinstance(data.get("state"), dict) and "dynamics" in data["state"]:
        dyn = data["state"]["dynamics"]
        row = {
            "recv_ts": recv_ts,
            "beacon_id": data.get("id"),
            "latitude": dyn.get("latitude"),
            "longitude": dyn.get("longitude"),
            "elevation": dyn.get("elevation"),
            "speed": dyn.get("velocity"),
            "heading": dyn.get("heading"),
            "source": "state_dynamics"
        }

    # Case 2: flat J2735 style
    else:
        row = {
            "recv_ts": recv_ts,
            "beacon_id": data.get("id") or data.get("idFixed") or data.get("idTemporary"),
            "latitude": data.get("latitude"),
            "longitude": data.get("longitude"),
            "elevation": data.get("elevation"),
            "speed": data.get("speed"),
            "heading": data.get("heading"),
            "source": "j2735_bsm"
        }

    writer.writerow(row)
    csv_file.flush()
