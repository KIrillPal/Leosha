# Leo replay guide

On the live web UI, select **Record**, enter a description and choose **Start recording**.
The timer belongs to the bridge. You can close the page or switch tabs and stop from any live page.
**Replays** lists the sessions. Select a row to open the reusable playback tab.
**Download** saves the SQLite archive. Keep the 32-character ID as the filename.
Treat these archives as private. They contain camera images, addresses, settings and logs.

## Playback

The dark bar shows recording time, link status, last telemetry age, the last command sent
and the last command reported by the Pi. Pause, drag to seek, choose a speed, or jump to an
event. Navigation carries the current time, play state and speed. The player runs without
a live camera, ROS, or robot. Capture Image saves a recorded frame. Controls are read-only.
Calibration shows recorded parameters, stages and feedback.

Use **Packets** to filter events and select a row. **Previous** and **Next** step through the
entire event stream, including events with the same timestamp. Binary fields are summarized in
the browser. The file retains the original multipart messages. Higher playback speeds can skip
screen updates. Step through packets for an exact comparison.

## Network

The badge in the tab strip follows the selected recording. Live pages poll the web server.
Network shows completed one-second intervals from the last 1, 2 or 5 minutes. Hover over
any chart to compare signal, message count, data rate and cumulative volume at the same time.
Volume starts at zero at the beginning of each selected window. kB and MB use decimal units.
Each multipart message counts once. RX includes telemetry and handshake requests. TX includes
commands and handshake replies accepted by the local socket. These counters exclude protocol
framing, VPN traffic and retries. The live bridge keeps the last five minutes in memory.

The Pi samples Wi-Fi once a second in a separate thread. It prefers the access point beacon
average from the active USB adapter and falls back to station signal when needed. The value
travels as `diagnostics.wifi_dbm`. Signal gaps indicate missing data, including older recordings
without this field. The other charts are reconstructed from raw application frames.

## Standalone playback

Run from the project root using Python 3.10+ and a local directory containing downloaded archives.

```sh
python3 -m pip install flask msgpack numpy scipy pyzmq
PYTHONPATH=src/server:src/shared python3 -m leo_server.nodes.web_ui.replays ./archives --port 8090
```

Open http://127.0.0.1:8090/ locally. No client, ROS services, or connection to the original
server is needed. On the prepared Windows workstation, put the files in
`Leo-Replay\archives` and double-click `Start Leo Replay.cmd`. Close with Ctrl+C.

## Data contract, version 1

The bridge records application messages at the ZMQ boundary. RX is captured before decoding.
TX means the local PUB socket accepted the bytes. A disconnected subscriber may receive nothing.
The client can conflate commands. A sequence difference between TX and applied commands is normal.

- `info.meta` is a MessagePack map. `created` is Unix time in seconds. `origin_ns` uses the
  server monotonic clock. `duration` is seconds, `bytes` counts raw wire payload, `missing`
  counts positive telemetry sequence gaps within a session. Check `state` before using results.
- `events` is ordered by `id`. `ns` is a server monotonic offset in nanoseconds.
  `kind` identifies the stream, `peer` is the network endpoint when available, and `body`
  contains MessagePack. For hello, reply, rx, tx, tx_failed and reply_failed, the decoded body
  is a list of the original frames. RX carries a header followed by JPEG bytes, possibly empty.
- `diagnostics.ticks` in telemetry overlaps across packets. Each row holds client monotonic ns,
  last command sequence, command age in ms, applied speed and steering, motor throttle,
  pan and tilt servo setpoints, and watchdog cut. Deduplicate by client timestamp within a
  session. The first rows can reference commands from before Record. These are control outputs.
  Physical motion requires independent sensor evidence. Client and server clocks have separate origins.
- The recording includes initial runtime settings, optional seed image/scan, UI observations
  at about 20 Hz, changed map images, graph samples at about 1 Hz, mode and input events,
  warnings, module transitions, link status and sequence/time discontinuities.
  `feedback` indexes the same steering data for fast time-based seeks.
- Last known images and scans can remain visible during silence. Check RX age and module
  status. No measurements are interpolated through a gap. Unreceived packets, client activity
  beyond the telemetry overlap, OS-level network traffic, and physical state cannot be recovered.
  This is server-side observation playback. It does not rerun every ROS algorithm or drive hardware.

Read the raw application frames from the project root with `PYTHONPATH=src/server:src/shared`.

```python
import sqlite3
from pathlib import Path
from leo_server.recording import unpack
from leo_protocol.protocol import unpack_command, unpack_telemetry

path = next(Path("archives").glob("*.sqlite"))
db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
print(unpack(db.execute("SELECT meta FROM info").fetchone()[0]))
for ns, kind, body in db.execute("SELECT ns,kind,body FROM events WHERE kind IN ('rx','tx') ORDER BY id"):
    frames = unpack(body)
    try:
        packet = (unpack_telemetry if kind == "rx" else unpack_command)(*frames)
    except Exception as error:
        print(ns, kind, error)
        continue
    print(ns, kind, packet.seq)
db.close()
```

## Storage and throughput

The default archive directory in the container is `/opt/leo/data/replays`. Set `LEO_REPLAYS`
consistently for the bridge and web process to change it. The writer commits periodically
(about 250 ms). After an abrupt shutdown keep any adjacent WAL files with the database until
SQLite recovery. An unfinalized file is labelled interrupted. A full queue or low space stops
capture and marks the result incomplete. The limits are 4096 queued events, 64 MiB pending
wire payload and a 2 GiB free disk threshold. There is no automatic deletion.

To measure the writer separately from transport and the ROS control loop, use a completed
recording on the same filesystem. The benchmark repeats the tail into a temporary directory,
checks the selected raw messages and snapshots byte for byte, and checks SQLite integrity.
It opens a private IPC endpoint and does not transmit to Leo.

```sh
PYTHONPATH=src/server:src/shared python3 tools/benchmark_replay.py /path/to/ID.sqlite --seconds 12 --factor 10 20 40 --repeats 20
```

A stationary run at 640 px width and about 30 camera frames/s used about 0.74 MB/s on disk.
Allow extra space for motion, larger JPEGs and mapping. In a short test on ccmplanner the
writer verified 59,760 events from 240 seconds of repeated samples in 6.1 seconds. An 80x
attempt filled the queue and was marked incomplete. The tests measure short bursts through the writer.
Transport rates and sustained disk capacity may differ.
