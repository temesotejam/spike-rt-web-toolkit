import csv, pathlib, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from baseline import P
out=pathlib.Path("simulation/output")
for file in sorted(out.glob("*.csv")):
    rows=list(csv.DictReader(file.open()))
    firmware = file.stem == "firmware_trajectory"
    x=[float(r["x_mm" if firmware else "x"]) for r in rows];y=[float(r["y_mm" if firmware else "y"]) for r in rows]
    fig,ax=plt.subplots(figsize=(8,6))
    ax.plot(*zip(*P),color="black",linewidth=5,label="Reference course")
    ax.plot(x,y,color="tab:blue",label="Simulated trajectory")
    ax.set_aspect("equal");ax.legend();ax.set_title("Original firmware — host plant" if firmware else file.stem+" mm/s — "+("sensor feedback" if file.stem.startswith(("sensor","stress")) else "oracle baseline"))
    if firmware: ax.scatter(x[-1],y[-1],color="tab:red",label="Final pose");ax.legend()
    ax.set_xlabel("x [mm]");ax.set_ylabel("y [mm]")
    fig.savefig(file.with_suffix(".png"),dpi=130)
    if file.stem in ("run_300","sensor_300"):
        robot,=ax.plot([],[],"o-",color="tab:red",linewidth=3)
        status=ax.text(.02,.02,"",transform=ax.transAxes)
        def update(i):
            r=rows[i];h=float(r["heading"])
            robot.set_data([x[i],x[i]+100*math.cos(h)],[y[i],y[i]+100*math.sin(h)])
            status.set_text(f't={r["t"]} s  B={float(r["B"]):.0f} D={float(r["D"]):.0f}')
            return robot,status
        anim=FuncAnimation(fig,update,frames=range(0,len(rows),3),interval=100,blit=True)
        anim.save(file.with_suffix(".gif"),writer=PillowWriter(fps=10),dpi=80)
    plt.close(fig)
