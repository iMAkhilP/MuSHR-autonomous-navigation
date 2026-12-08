"""Draw a recorded mission in map coordinates without opening a simulator."""
import json
from pathlib import Path

import numpy as np

from mushr_projects.resources import writable_output


def plot_recording(recording, output):
    """Export a top-down figure from a standalone capture or circuit recording."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle, Rectangle
    from matplotlib.ticker import FuncFormatter

    recording = Path(recording)
    output = writable_output(output)
    metadata = json.loads((recording/"metadata.json").read_text(encoding="utf-8"))
    overlays = json.loads((recording/"overlays.json").read_text(encoding="utf-8"))
    if not overlays:
        raise ValueError("The recording contains no trajectory overlays")

    figure = Figure(figsize=(10,7))
    FigureCanvasAgg(figure)
    ax = figure.subplots()
    figure.subplots_adjust(left=.10, right=.77, bottom=.12, top=.91)
    ax.set(aspect="equal", xlabel="Map x (m)", ylabel="Map y (m)",
           title=metadata.get("circuit",metadata.get("scenario","MuSHR")))
    ax.grid(alpha=.18)

    for barrier in metadata.get("barriers",[]):
        for edge in ("inner","outer"):
            points = np.asarray(barrier[edge])
            closed = np.vstack((points,points[0]))
            ax.plot(*closed.T,color=".48",lw=1,label="Physical barrier")
    for box in metadata.get("boxes",[]):
        xy = np.array([box["x"],box["y"]])
        if box["shape"]=="cylinder":
            patch = Circle(xy,box["hx"])
        else:
            half = np.array([box["hx"],box["hy"]])
            patch = Rectangle(xy-half,*(half*2))
        details = "Obstacle at launch" if box.get("moving") else "Physical obstacle"
        patch.set(facecolor="#bf452f",alpha=.65,label=details)
        ax.add_patch(patch)

    routes_file = recording/"routes.npz"
    metrics_file = recording/"metrics.json"
    if routes_file.is_file():
        times = None
        if metrics_file.is_file():
            events = json.loads(metrics_file.read_text(encoding="utf-8")).get("events",[])
            with np.load(recording/"trajectory.npz",allow_pickle=False) as samples:
                times = samples["observation_time"] if "observation_time" in samples else samples["time"]
        else:
            events = []
        with np.load(routes_file,allow_pickle=False) as routes:
            ax.plot(*routes["0"].T,color=".3",ls=":",lw=1.5,label="Reference")
            for event in events:
                i = int(np.argmin(abs(times-event["time"])))
                if event["event"] in ("obstructed_bypass","recovery_connector"):
                    route_id = str(overlays[i]["route_id"])
                    if route_id in routes:
                        ax.plot(*routes[route_id].T,color="#d59024",lw=2.5,label="Local plan")
                if event["event"] in ("rejoined","safe_stop"):
                    ax.scatter(*overlays[i]["truth"],marker="x",zorder=8,label=event["event"].replace("_"," "))
    else:
        previous = None
        for row in overlays:
            path = row.get("route")
            if path and path != previous:
                tracking = metadata.get("application")=="track"
                ax.plot(*np.asarray(path).T,color=".35" if tracking else "#d59024",ls=":",
                        lw=1.3,label="Reference" if tracking else "Planned route")
                previous = path

    trail = np.asarray([row["truth"] for row in overlays])
    ax.plot(*trail.T,color="#1b648d",lw=1.4,label="Physical rear axle")
    estimate = np.asarray([row["estimate"][:2] for row in overlays if "estimate" in row])
    if len(estimate):
        ax.plot(*estimate.T,color="#338165",lw=.95,ls="--",label="Estimated rear axle")
    telemetry = recording/"telemetry.npz"
    if telemetry.is_file():
        with np.load(telemetry,allow_pickle=False) as samples:
            if "odometry" in samples:
                ax.plot(*samples["odometry"][:,:2].T,ls=":",color="#cb6521",lw=1.,label="Raw odometry")
    if "goal" in overlays[-1]:
        ax.scatter(*overlays[-1]["goal"][:2],marker="*",s=55,color="#a37d0b",zorder=5,label="Goal")
    ax.scatter(*trail[-1],color="black",s=15,marker="s",zorder=6,label="Final position")

    # Keep map proportions on ordinary courses. Expand the lateral axis when
    # equal map scales would compress the plotted geometry into a thin strip.
    bounds = ax.dataLim
    if bounds.width > 0 and bounds.height < 0.1 * bounds.width:
        ax.set_aspect("auto")
        ax.set_title(f"{ax.get_title()}\nExpanded y scale")
        figure.set_layout_engine("constrained")
        max_abs_y = max(abs(bounds.ymin), abs(bounds.ymax))
        if 0 < max_abs_y <= 1e-4:
            ax.set_ylabel("Map y (µm)")
            ax.yaxis.set_major_formatter(FuncFormatter(lambda metres, _: f"{metres * 1e6:g}"))
        elif 0 < max_abs_y <= 1e-2:
            ax.set_ylabel("Map y (mm)")
            ax.yaxis.set_major_formatter(FuncFormatter(lambda metres, _: f"{metres * 1e3:g}"))
        else:
            ax.ticklabel_format(axis="y", style="plain", useOffset=False)

    handles, labels = ax.get_legend_handles_labels()
    legend = dict(zip(labels,handles))
    ax.legend(legend.values(),legend.keys(),loc="center left",bbox_to_anchor=(1.02,.5))
    output.parent.mkdir(parents=True,exist_ok=True)
    figure.savefig(output,dpi=150,bbox_inches="tight")
    return output
