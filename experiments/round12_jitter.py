#!/usr/bin/env python3
"""Corner/pose jitter diagnostics from detections.jsonl and aim.jsonl."""
import argparse, json, math, statistics
from pathlib import Path

def load(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]

def pct(v,q):
    if not v: return None
    v=sorted(v); k=(len(v)-1)*q/100; lo=int(k); hi=min(len(v)-1,lo+1)
    return v[lo]+(v[hi]-v[lo])*(k-lo)

def main():
    p=argparse.ArgumentParser(); p.add_argument("run", type=Path); p.add_argument("--out", type=Path)
    a=p.parse_args(); run=a.run
    det=load(run/"detections.jsonl") if (run/"detections.jsonl").exists() else []
    aim=load(run/"aim.jsonl") if (run/"aim.jsonl").exists() else []
    centers=[]; radii=[]
    for r in det:
        ds=r.get("detections") or []
        if not ds: continue
        d=max(ds,key=lambda x:x.get("confidence",0))
        c=d["corners"]; cx=sum(x[0] for x in c)/4; cy=sum(x[1] for x in c)/4
        centers.append((r["frame"],cx,cy)); w=math.dist(c[0],c[1]); radii.append(w)
    dc=[math.hypot(centers[i][1]-centers[i-1][1], centers[i][2]-centers[i-1][2])
        for i in range(1,len(centers)) if centers[i][0]==centers[i-1][0]+1]
    positions=[r["position"] for r in aim if r.get("position")]
    dp=[math.dist(positions[i],positions[i-1]) for i in range(1,len(positions))]
    ranges=[math.hypot(p[0],p[1]) for p in positions]
    result={"detections":len(det),"center_jitter_px":{"n":len(dc),"p50":pct(dc,50),"p95":pct(dc,95)},
            "plate_width_px":{"n":len(radii),"p50":pct(radii,50),"p95":pct(radii,95)},
            "pose_step_m":{"n":len(dp),"p50":pct(dp,50),"p95":pct(dp,95)},
            "range_m":{"n":len(ranges),"p50":pct(ranges,50),"p95":pct(ranges,95)},
            "range_step_abs_m":{"n":len(dp),"p50":pct([abs(ranges[i]-ranges[i-1]) for i in range(1,len(ranges))],50)}}
    text=json.dumps(result,indent=2,ensure_ascii=False); print(text)
    if a.out: a.out.parent.mkdir(parents=True,exist_ok=True); a.out.write_text(text+"\n")
if __name__=="__main__": main()
