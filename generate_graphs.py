"""Generate figures directly from benchmark_summary.csv."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def main():
    with open("results/benchmark_summary.csv",newline="") as f:
        rows=list(csv.DictReader(f))
    output=Path("docs/graphs"); output.mkdir(parents=True,exist_ok=True)
    scenarios=["open","static","dynamic"]
    for key,title,ylabel,name in [
        ("success_pct","Mission success rate","Success (%)","success_rate"),
        ("mean_expanded","Expanded nodes per mission","Nodes (all plans)","expanded_nodes"),
        ("mean_replans","Replanning effort","Replans per mission","replans"),
        ("mean_dynamic_replans","Moving-obstacle-triggered replans","Replans per mission","dynamic_replans"),
        ("mean_success_time_s","Completion time for successful missions","Simulated seconds","completion_time"),
        ("mean_coverage_pct","Observed map coverage","Coverage (%)","map_coverage")]:
        fig,ax=plt.subplots(figsize=(8,4.6))
        for j,(algo,color) in enumerate([("astar","#147d93"),("dijkstra","#e59b44")]):
            data=[next(r for r in rows if r["scenario"]==sc and r["algorithm"]==algo) for sc in scenarios]
            vals=[float(r[key]) if r[key] else float("nan") for r in data]
            bars=ax.bar([i+(j-.5)*.34 for i in range(3)],vals,width=.34,label="A*" if j==0 else "Dijkstra",color=color)
            ax.bar_label(bars,fmt="%.1f",padding=3,fontsize=9)
        ax.set_xticks(range(3),[s.title() for s in scenarios])
        ax.set_title(title,loc="left",weight="bold")
        ax.set_ylabel(ylabel); ax.legend(frameon=False,loc="upper left",bbox_to_anchor=(0,1.01))
        ax.grid(axis="y",alpha=.22); ax.set_axisbelow(True)
        ax.spines[["top","right"]].set_visible(False)
        if key=="success_pct": ax.set_ylim(0,120)
        else: ax.margins(y=.20)
        fig.tight_layout(); fig.savefig(output/f"{name}.png",dpi=150); plt.close(fig)
    print("Generated six benchmark figures.")
if __name__=="__main__": main()
