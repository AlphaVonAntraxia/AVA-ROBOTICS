"""Run paired, seeded, closed-loop missions; wall-clock planning times vary."""
import argparse
import csv
from pathlib import Path
from statistics import mean
from ava_robotics.simulation import Simulation

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--seeds",type=int,default=10)
    p.add_argument("--start-seed",type=int,default=42)
    p.add_argument("--output",type=Path,default=Path("results"))
    a=p.parse_args()
    if a.seeds<1: p.error("--seeds must be positive")
    rows=[]
    for scenario in ("open","static","dynamic"):
        for seed in range(a.start_seed,a.start_seed+a.seeds):
            for algo in ("astar","dijkstra"):
                rows.append(Simulation(seed,scenario,algo).run())
        print("Completed",scenario,flush=True)
    a.output.mkdir(parents=True,exist_ok=True)
    with (a.output/"benchmark_runs.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys()); writer.writeheader(); writer.writerows(rows)
    summary=[]
    for scenario in ("open","static","dynamic"):
        for algo in ("astar","dijkstra"):
            group=[r for r in rows if r["scenario"]==scenario and r["algorithm"]==algo]
            successful=[r for r in group if r["success"]]
            summary.append(dict(scenario=scenario,algorithm=algo,runs=len(group),
                successes=len(successful),success_pct=100*mean(r["success"] for r in group),
                collisions=sum(r["collision_events"] for r in group),
                timeouts=sum(r["outcome"]=="timeout" for r in group),
                mean_success_time_s=round(mean(r["sim_seconds"] for r in successful),3) if successful else "",
                mean_success_distance_m=round(mean(r["distance_m"] for r in successful),3) if successful else "",
                mean_expanded=round(mean(r["expanded"] for r in group),2),
                mean_replans=round(mean(r["replans"] for r in group),2),
                mean_dynamic_replans=round(mean(r["dynamic_replans"] for r in group),2),
                mean_coverage_pct=round(mean(r["coverage_pct"] for r in group),2),
                mean_planning_ms=round(mean(r["planning_ms"] for r in group),4)))
    with (a.output/"benchmark_summary.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=summary[0].keys()); writer.writeheader(); writer.writerows(summary)
    for r in summary: print(r)
    print(f"{len(rows)} missions saved to {a.output}")
if __name__=="__main__": main()
