#!/usr/bin/env python3
"""Latency decomposition from a bench.py run directory (timing/aim/io JSONL)."""
import argparse, json, statistics
from pathlib import Path

def load(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]

def pct(values, q):
    if not values:
        return None
    values = sorted(values)
    k = (len(values)-1)*q/100.0
    lo, hi = int(k), min(len(values)-1, int(k)+1)
    return values[lo] + (values[hi]-values[lo])*(k-lo)

def summarize(values):
    return {"n": len(values), "p50": pct(values,50), "p95": pct(values,95),
            "mean": statistics.fmean(values) if values else None}

def main():
    p=argparse.ArgumentParser(); p.add_argument("run", type=Path); p.add_argument("--out", type=Path)
    a=p.parse_args(); run=a.run
    timing=load(run/"timing.jsonl") if (run/"timing.jsonl").exists() else []
    aim=load(run/"aim.jsonl") if (run/"aim.jsonl").exists() else []
    io=load(run/"io.jsonl") if (run/"io.jsonl").exists() else []
    result={
        "capture_age_ms": summarize([r["capture_age_ms"] for r in timing if "capture_age_ms" in r]),
        "processing_ms": summarize([r["processing_ms"] for r in timing if "processing_ms" in r]),
        "result_age_ms": summarize([r["result_age_ms"] for r in timing if r.get("result_age_ms",-1)>=0]),
        "aim_age_ms": summarize([r["age_ms"] for r in aim if "age_ms" in r]),
        "io_command_interval_ms": summarize([1000*(io[i]["t"]-io[i-1]["t"]) for i in range(1,len(io))
                                              if io[i]["t"]>io[i-1]["t"]]),
        "io_can_fire_ratio": (sum(bool(r.get("can_fire")) for r in io)/len(io)) if io else None,
        "io_settled_ratio": (sum(bool(r.get("settled")) for r in io)/len(io)) if io else None,
        "frames_timing": len(timing), "frames_aim": len(aim), "frames_io": len(io),
    }
    text=json.dumps(result, indent=2, ensure_ascii=False)
    print(text)
    if a.out:
        a.out.parent.mkdir(parents=True,exist_ok=True); a.out.write_text(text+"\n")
if __name__=="__main__": main()
