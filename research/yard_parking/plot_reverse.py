"""Draw the Budapest hard reverse maneuver from yard_parking_test --trace-dir."""
import json
import os
from pathlib import Path
import shutil
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import animation, pyplot as plt
from matplotlib.patches import Polygon
import numpy as np

out = Path(sys.argv[1])
scenario = next((Path(__file__).parent/"out/scen").glob("kaarfor_budapest_*.json"))
study = json.loads(scenario.read_text())
g = study["grid"]
grid = np.fromfile(scenario.with_name(g["file"]), np.uint8).reshape(g["ny"],g["nx"])
spot = next(p for p in study["spots"] if p["index"]==5)
base = scenario.stem+"__park_5__header_measured__"
def trace(kind):
    return np.genfromtxt(out/(base+kind+".csv"), delimiter=",", names=True)

run, plan = trace("run"), trace("plans")
fig, ax = plt.subplots(figsize=(12,7),dpi=120)
fig.subplots_adjust(left=.06,right=.99,bottom=.1,top=.9)
ax.imshow(grid, origin="lower", cmap="Greys", vmin=0, vmax=4, interpolation="nearest",
          extent=[g["x0"],g["x0"]+g["nx"]*g["res"],g["y0"],g["y0"]+g["ny"]*g["res"]])
ax.set(xlim=(-9,39),ylim=(-65,-37),xlabel="Yard x (m)",ylabel="Yard y (m)")
ax.set_aspect("equal")
ax.grid(alpha=.16)

def direction(a):
    return np.array([np.cos(a),np.sin(a)])

def box(p,a,front,rear,w):
    u = direction(a)
    return p+np.array([[-rear,-w],[front,-w],[front,w],[-rear,w]]) @ np.array([u,[-u[1],u[0]]])

# RigModel dimensions. The unloading target is the trailer rear centre.
ax.add_patch(Polygon(box([spot["x"],spot["y"]],spot["yaw"],13.699,0,1.275),
                     fc="none",ec="k",ls="--",lw=1.6,label="Target trailer pose"))
reverse = plan[plan["dir"]<0]
ax.plot(reverse["ax"],reverse["ay"],"--",color="#333333",label="Planned trailer axle")
truck, = ax.plot([],[],color="#186e42",lw=2.4,label="Tractor drive axle")
trailer, = ax.plot([],[],color="#c54e0b",lw=2.4,label="Trailer axle")
bodies = [ax.add_patch(Polygon(np.zeros((4,2)),ec="black",fc=c,alpha=.72)) for c in ["#91cca7","#edb98f"]]
pin, = ax.plot([],[],"ko",ms=5)
ax.legend(loc="upper left",framealpha=.94)
ax.set_title("Budapest    /    Reverse parking    /    Bay 5",loc="left",fontsize=15,pad=14)
label=ax.set_title("",loc="right",fontsize=13,pad=14)
first = np.flatnonzero(run["v"]<-.1)[0]
def draw(i):
    r=run[i]
    xy=np.array([r["x"],r["y"]])
    pivot=xy-.513*direction(r["th"])
    bodies[0].set_xy(box(xy,r["th"],4.658,2,1.25))
    bodies[1].set_xy(box(pivot,r["th"]-r["beta"],1.588,12.111,1.275))
    pin.set_data([pivot[0]],[pivot[1]])
    truck.set_data(run["x"][first:i+1],run["y"][first:i+1])
    trailer.set_data(run["ax"][first:i+1],run["ay"][first:i+1])
    label.set_text(f't = {r["t"]:.1f} s      Hitch angle = {np.degrees(r["beta"]):.1f}°')

for i,name in [(np.abs(run["beta"]).argmax(),"articulation"),(-1,"parked")]:
    draw(i%len(run))
    fig.savefig(out/(name+".png"))
matplotlib.rcParams["animation.ffmpeg_path"]=shutil.which("ffmpeg") or str(Path(os.environ["LOCALAPPDATA"])/"SimulationTools/ffmpeg.exe")
film=animation.FuncAnimation(fig,draw,frames=range(first,len(run)),repeat=False)
film.save(out/"reverse.mp4",writer=animation.FFMpegWriter(fps=10,codec="libx264",extra_args=["-threads","3","-pix_fmt","yuv420p"]))
