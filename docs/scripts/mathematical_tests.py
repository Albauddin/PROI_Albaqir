"""Generate the synthetic M1 test plate in proi_dev. No Gazebo or recordings."""
import ast
from pathlib import Path
import subprocess
import sys
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Ellipse
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "analysis"))
from summarize_uncertainty import noise_statistics, sample_poses

SENSORS = ROOT / "src/sensor_models"


def cpp_data(tmp):
    # Reuse the exact CompleteAlignment setup, including the outlier and
    # the default run. Prefix runs expose the final RMSE at each step.
    test = (SENSORS / "test/test_icp.cpp").read_text()
    fixture = test.split("TEST(ICP, CompleteAlignment)", 1)[1].split("{", 1)[1]
    fixture = fixture.split("ASSERT_TRUE", 1)[0]
    code = r"""
#include <iostream>
#include <iomanip>
#include "sensor_models/icp_2d.hpp"
#include "sensor_models/lidar_observation.hpp"
#include "sensor_models/wheel_odometry.hpp"
using namespace sensor_models;
int main() {
  std::cout << std::setprecision(17);
  WheelOdometry travel(0.033, 0.160), spin(0.033, 0.160);
  for(int i=0; i<10; ++i) {
    travel.update(1,1);
    std::cout << "travel " << travel.getX() << "\n";
  }
  spin.update(-1,1);
  std::cout << "yaw " << spin.getTheta() << "\n";
  for(auto p : scanToPoints({1,1,1,1}, 0, std::acos(-1.0)/2, 0.12, 3.5))
    std::cout << "point " << p.x << " " << p.y << "\n";
  for(auto p : scanToPoints({0.05f,INFINITY,-INFINITY,NAN,4,1},0,0.1,0.12,3.5))
    std::cout << "beam " << p.beam_index << " " << p.angle << "\n";
""" + fixture + r"""
  if(!result.converged || result.correspondences != target.size()) return 1;
  for(size_t i=0; i<target.size(); ++i) {
    auto before = transformPoint(source[i], initial);
    auto after = transformPoint(source[i], result.pose);
    std::cout << "cloud " << before.x << " " << before.y << " "
              << after.x << " " << after.y << " "
              << target[i].x << " " << target[i].y << "\n";
  }
  for(size_t k=0; k<=result.iterations; ++k) {
    auto step = runIcp(source,target,initial,0.3,k);
    std::cout << "rmse " << step.rmse << "\n";
  }
}
"""
    binary = tmp / "fixture"
    subprocess.run(["g++", "-std=c++17", "-I/usr/include/eigen3",
                    "-I" + str(SENSORS / "include"), "-x", "c++", "-", "-o", binary],
                   input=code, text=True, check=True)
    data = {}
    for line in subprocess.check_output([binary], text=True).splitlines():
        key, *values = line.split()
        data.setdefault(key, []).append(list(map(float, values)))
    print("ICP correspondence RMSE in metres:", data["rmse"])
    return {k: np.array(v) for k, v in data.items()}


def uncertainty_data(tmp):
    source = (ROOT / "analysis/test_uncertainty_summary.py").read_text()
    test = next(n for n in ast.parse(source).body
                if isinstance(n, ast.FunctionDef) and n.name == "test_model_export")
    assignment = next(n for n in test.body if isinstance(n, ast.Assign)
                      and n.targets[0].id == "errors")
    errors = np.array(ast.literal_eval(assignment.value.args[0]))
    stats = noise_statistics(errors)
    path = tmp / "poses.csv"
    path.write_text("time_ns,x,y,yaw\n0,0,0,%s\n100000000,2,0,%s\n" %
                    tuple(np.radians([179, -179])))
    mid = sample_poses(path, np.array([50_000_000]))[0]
    return errors[:, :2], np.array(stats["covariance"])[:2, :2], mid


BG, PANEL, GRID = "#090f19", "#121e2e", "#30445c"
WHITE, MUTED = "#f4f8ff", "#b4c6da"
GREEN, BLUE, GOLD, PINK = "#54e2c2", "#79baff", "#ffc674", "#ed9ec9"


def draw(d, errors, cov, mid):
    fig = plt.figure(figsize=(16, 11.6), facecolor=BG)
    # Layout coordinates are in hundredths of an inch, measured from the top.
    def text(x, y, value, size=14, color=WHITE, bold=False, align="left"):
        fig.text(x/1600, 1-y/1160, value, fontsize=size, color=color, ha=align,
                 va="center", weight="bold" if bold else "normal")

    def axes(x, y, w, h):
        ax = fig.add_axes([x/1600, 1-(y+h)/1160, w/1600, h/1160])
        ax.set_facecolor("none")
        ax.tick_params(colors=MUTED, labelsize=11, length=0, pad=6)
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(color=GRID, lw=.7)
        return ax

    def card(x, y, num, title, color, left, right):
        fig.add_artist(FancyBboxPatch((x/1600, 1-(y+474)/1160), 750/1600, 474/1160,
                       boxstyle="round,pad=0,rounding_size=0.014", transform=fig.transFigure,
                       facecolor=PANEL, edgecolor=GRID, zorder=-1))
        text(x+30, y+45, num, 16, color, True)
        text(x+91, y+44, title, 22, WHITE, True)
        text(x+31, y+104, left, 14, color, True)
        text(x+402, y+104, right, 14, color, True)

    text(40, 54, "Mathematical tests", 31, WHITE, True)
    text(42, 105, "PROI   /   M1     •     Synthetic fixtures and algorithm outputs", 15, MUTED)
    text(1558, 64, "SENSOR MODELLING", 14, GREEN, True, "right")
    card(36, 152, "01", "Wheel odometry", GREEN, "Ten equal steps", "Turn in place")
    card(814, 152, "02", "LiDAR preprocessing", BLUE, "Four cardinal beams", "Range rejection")
    card(36, 652, "03", "ICP alignment", GOLD, "Five inliers", "Correspondence RMSE")
    card(814, 652, "04", "Uncertainty", PINK, "Wrapped interpolation", "Residual covariance")

    def arrow(ax, a, b, color, style="-"):
        ax.annotate("", xy=b, xytext=a, arrowprops=dict(
            arrowstyle="-|>", color=color, lw=2, linestyle=style, mutation_scale=15))

    def robot(ax, x, y, r, angle, color):
        ax.add_patch(Circle((x,y), r, ec=color, fc=PANEL, lw=2, zorder=4))
        rot = np.array([[np.cos(angle), np.sin(angle)], [-np.sin(angle), np.cos(angle)]])
        for side in (-1, 1):
            box = np.array([[-.44,.78],[.44,.78],[.44,1.08],[-.44,1.08]])
            ax.add_patch(Polygon((box*[1,side]) @ rot*r+[x,y], color=color, zorder=5))
        tri = np.array([[.66,0],[-.34,.4],[-.34,-.4]])
        ax.add_patch(Polygon(tri @ rot*r+[x,y], color=color, zorder=5))

    ax = axes(65, 285, 317, 223)
    ax.set(xlim=(-.06,.39), ylim=(-.15,.15), aspect="equal")
    ax.axis("off")
    steps = np.r_[0, d["travel"].ravel()]
    ax.plot(steps, steps*0, "o-", color=GREEN, ms=5)
    robot(ax,0,0,.043,0,MUTED)
    robot(ax,steps[-1],0,.043,0,GREEN)
    arrow(ax,(0,.086),(.33,.086),GREEN)
    for x, label in [(0,"0"),(.33,"0.33 m")]:
        ax.text(x,-.09,label,ha="center",color=MUTED,fontsize=13)
    ax = axes(452, 285, 280, 223)
    ax.set(xlim=(-1.5,1.5), ylim=(-1.2,1.2), aspect="equal")
    ax.axis("off")
    angle = d["yaw"].item()
    robot(ax, 0, 0, .6, angle, GREEN)
    arrow(ax,(.65,0),(1.4,0),MUTED,"--")
    arrow(ax,(.65*np.cos(angle),.65*np.sin(angle)),(1.4*np.cos(angle),1.4*np.sin(angle)),GREEN)
    t = np.linspace(0, angle)
    ax.plot(np.cos(t),np.sin(t),color=GREEN,lw=2)
    arrow(ax,(0,.98),(-.83,.63),GREEN)
    arrow(ax,(0,-.98),(.83,-.63),GREEN)
    text(67, 550, "Both wheels advance 1 rad per step.", 13, MUTED)
    text(438, 550, "Left −1 rad   /   Right +1 rad", 13, MUTED)
    text(67, 588, "Forward travel   0.33 m", 14, GREEN, True)
    text(438, 588, f"Yaw   +{angle:.4f} rad", 14, GREEN, True)

    ax = axes(844, 289, 313, 223)
    ax.set(xlim=(-1.4,1.4), ylim=(-1.22,1.22), aspect="equal")
    ax.axis("off")
    for x,y in d["point"]:
        ax.plot([0,x],[0,y],color=BLUE,lw=2)
        ax.plot(x,y,"o",ms=9,color=BLUE)
    robot(ax,0,0,.23,0,WHITE)
    ax.text(1.13,0,"x",color=MUTED,va="center",fontsize=13)
    ax.text(.14,1,"y",color=MUTED,va="center",fontsize=13)
    ax = axes(1213, 292, 310, 211)
    ax.set(xlim=(-.55,5.55),ylim=(-1.5,1.55))
    ax.axis("off")
    ax.axhline(0,color=GRID,lw=2)
    for i, label in enumerate(["0.05","+∞","−∞","NaN","4","1"]):
        valid = i == int(d["beam"][0,0])
        color = GREEN if valid else PINK
        ax.plot(i,0,"o" if valid else "x",ms=11,mew=2.5,color=color)
        ax.text(i,.6,label,color=WHITE,fontsize=12,ha="center")
        ax.text(i,-.75,str(i),color=MUTED,fontsize=12,ha="center")
    text(845,550,"1 m returns at 90° intervals",13,MUTED)
    text(1216,550,"Range (m) above   /   index below",13,MUTED)
    text(845,588,"Four Cartesian points",14,BLUE,True)
    text(1216,588,"Beam 5 survives at 0.5 rad",14,BLUE,True)

    ax = axes(85, 797, 285, 220)
    ax.set(aspect="equal",xlim=(-.1,2.1),ylim=(-.6,2.1),xticks=[0,1,2],yticks=[0,1,2])
    x,y,a,b,u,v = d["cloud"].T
    ax.scatter(u,v,facecolors="none",edgecolors=GREEN,s=135,lw=1.6)
    ax.scatter(x,y,marker="x",c=GOLD,s=58,lw=2)
    ax.scatter(a,b,c=WHITE,s=18)
    text(66,1063,"×  Initial",13,GOLD,True)
    text(173,1063,"○  Target",13,GREEN,True)
    text(287,1063,"•  Fit",13,WHITE,True)
    text(66,1099,"Map axes in m. Outlier off scale.",13,MUTED)
    ax = axes(494, 804, 245, 204)
    trace = d["rmse"].ravel()*1000
    ax.plot(range(len(trace)),trace,"o-",color=GOLD,lw=2.5,ms=8)
    ax.set(xticks=range(len(trace)),ylim=(-.06*max(trace),1.15*max(trace)))
    text(438,1063,"Iteration limit   /   RMSE in mm",13,MUTED)
    text(438,1099,"0 = initial guess",13,GOLD,True)

    ax = axes(897, 807, 247, 194)
    ax.set(xlim=(-6,106),ylim=(178.65,181.35),xticks=[0,50,100],
           yticks=[179,180,181],yticklabels=["179°","180°","181°"])
    ax.plot([0,100],[179,181],"o-",lw=2,color=BLUE,ms=8)
    ax.plot(50,np.degrees(mid[2]),"o",color=PINK,ms=11)
    text(845,1063,"Time in ms   /   181° ≡ −179°",13,MUTED)
    text(845,1099,"50 ms   →   1 m, 180°",14,PINK,True)
    ax = axes(1230, 795, 292, 218)
    vals, vecs = np.linalg.eigh(cov)
    center = errors.mean(axis=0)
    ax.add_patch(Ellipse(center, *np.sqrt(vals)*2,
                         angle=np.degrees(np.arctan2(*vecs[:,0][::-1])),
                         facecolor="#392f49",edgecolor=PINK,lw=2))
    ax.set(aspect="equal",xlim=(-.03,.23),ylim=(-.03,.23),
           xticks=[0,.1,.2],yticks=[0,.1,.2])
    ax.scatter(*errors.T,c=WHITE,s=54,zorder=3)
    ax.scatter(*center,marker="+",c=PINK,s=150,lw=2.5,zorder=4)
    text(1216,1063,"x / y residuals (m)   •   3 samples",13,MUTED)
    text(1216,1099,"+  Mean    /    1σ ellipse",14,PINK,True)
    fig.savefig(ROOT / "docs/assets/m1/mathematical_tests.png", dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        draw(cpp_data(tmp), *uncertainty_data(tmp))
