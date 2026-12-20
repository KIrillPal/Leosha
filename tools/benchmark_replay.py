"""Benchmark the actual replay writer on an accelerated copy of an archive.
No ROS topics, no robot sockets. Use the same volume for a comparable result.
"""
import argparse
from contextlib import closing
import itertools
import collections
import sqlite3
import tempfile
import time
from pathlib import Path

from leo_server.recording import Recorder, rpc, unpack


def measure(path, seconds, factor, repeats):
    db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)
    meta = unpack(db.execute("SELECT meta FROM info").fetchone()[0])
    duration = min(meta["duration"], seconds)
    start = round((meta["duration"] - duration) * 1e9)
    rows = list(db.execute("SELECT ns,kind,peer,body FROM events WHERE ns>=? "
                           "AND kind IN ('tx','rx','ui','/leo/ui','graph') ORDER BY id", (start,)))
    db.close()
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        root = Path(tmp)
        recorder = Recorder(root, lambda: {})
        try:
            key = rpc(root, "start", dict(description="load test",snapshot={}))["active"]["id"]
            count = collections.Counter()
            begin = time.monotonic()
            for index,(ns,kind,peer,blob) in enumerate(itertools.chain.from_iterable(itertools.repeat(rows,repeats))):
                target = begin+((index//len(rows))*duration+(ns-start)/1e9)/factor
                delay = target-time.monotonic()
                if delay>.0001:
                    time.sleep(delay)
                item = unpack(blob)
                if kind in ("rx","tx"):
                    item=tuple(item)
                recorder.emit(kind,item,peer)
                count[kind] += 1
            result = rpc(root, "stop", key, timeout=10000)
            elapsed = time.monotonic()-begin
            m = result.get("saved")
            if m is None:
                # The worker may already have stopped after hitting its limit.
                with closing(sqlite3.connect(root/(key+".sqlite"))) as history:
                    m = unpack(history.execute("SELECT meta FROM info").fetchone()[0])
            if m["state"] != "complete":
                print(dict(target=factor, state=m["state"], peak_queue=m["peak_queue"],
                           reason=m.get("reason",result.get("error"))))
                return
            assert all(m["counts"][k]==n for k,n in count.items()), result
            copy = sqlite3.connect(root/(key+".sqlite"))
            check = copy.execute("SELECT kind,peer,body FROM events WHERE kind IN ('rx','tx','ui','/leo/ui','graph') ORDER BY id")
            for _ in range(repeats):
                for row in rows:
                    assert next(check) == row[1:]
            assert next(check,None) is None
            assert copy.execute("PRAGMA integrity_check").fetchone()[0] == "ok"
            copy.close()
            print(dict(source_sec=duration*repeats,target=factor,elapsed=round(elapsed,3),
                       speedup=round(duration*repeats/elapsed,2),peak_queue=m["peak_queue"],
                       rx_s=round(count["rx"]/elapsed),tx_s=round(count["tx"]/elapsed),
                       wire_MB_s=round(m["bytes"]/1e6/elapsed,2),
                       disk_MB_s=round((root/(key+".sqlite")).stat().st_size/1e6/elapsed,2),
                       verified=len(rows)*repeats))
        finally:
            recorder.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive",type=Path)
    parser.add_argument("--seconds",type=float,default=10)
    parser.add_argument("--factor",type=float,nargs="+",default=[5,10,20])
    parser.add_argument("--repeats",type=int,default=1)
    args=parser.parse_args()
    if args.seconds <= 0 or args.repeats < 1 or min(args.factor) <= 0:
        parser.error("Use positive durations, rates and counts.")
    for factor in args.factor:
        measure(args.archive,args.seconds,factor,args.repeats)
