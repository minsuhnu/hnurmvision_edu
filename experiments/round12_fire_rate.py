#!/usr/bin/env python3
"""Fire-gate/rate diagnostics from io.jsonl and score JSON files."""
import argparse, json, statistics
from pathlib import Path

def load(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]

def main():
    p=argparse.ArgumentParser(); p.add_argument("run", type=Path); p.add_argument("--out", type=Path)
    a=p.parse_args(); run=a.run
    io=load(run/"io.jsonl") if (run/"io.jsonl").exists() else []
    reasons={"no_control":0,"not_settled":0,"no_shoot_request":0,"allow_fire_off":0}
    for r in io:
        if not r.get("can_control"): reasons["no_control"]+=1
        elif not r.get("settled"): reasons["not_settled"]+=1
        elif not r.get("cmd_shoot"): reasons["no_shoot_request"]+=1
        elif not r.get("allow_fire"): reasons["allow_fire_off"]+=1
    fire=[r["t"] for r in io if r.get("can_fire")]
    edges=[]
    previous=False
    for r in io:
        current=bool(r.get("can_fire"))
        if current and not previous: edges.append(r["t"])
        previous=current
    gaps=[1000*(edges[i]-edges[i-1]) for i in range(1,len(edges)) if edges[i]>edges[i-1]]
    scores={}
    for f in run.glob("*_scores.json"):
        d=json.loads(f.read_text())
        for target in d.get("targets",[]):
            if target.get("shots",0):
                scores[f.stem]=target
    result={"frames":len(io),"can_fire_frames":len(fire),
            "can_fire_ratio":len(fire)/len(io) if io else None,
            "reasons":reasons,
            "fire_interval_ms":{"n":len(gaps),"p50":statistics.median(gaps) if gaps else None,
                                 "p95":sorted(gaps)[int(0.95*(len(gaps)-1))] if gaps else None},
            "can_fire_rising_edges":len(edges),
            "scores":scores}
    shots=sum(v.get("shots",0) for v in scores.values())
    seconds=sum(v.get("test_seconds",0) for v in scores.values())
    result["shots"]=shots; result["score_seconds"]=seconds
    result["effective_hz"]=shots/seconds if seconds>0 else None
    text=json.dumps(result,indent=2,ensure_ascii=False); print(text)
    if a.out: a.out.parent.mkdir(parents=True,exist_ok=True); a.out.write_text(text+"\n")
if __name__=="__main__": main()
