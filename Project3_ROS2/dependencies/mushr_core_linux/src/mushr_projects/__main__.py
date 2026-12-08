"""Local command dispatcher. Use python -m mushr_projects --help."""
import argparse
import importlib.metadata as metadata
import json
import site
import sys
from pathlib import Path

from mushr_projects.resources import UPSTREAM, UPSTREAM_SHA as REVISION, verify_vendor


def verify():
    import cvxpy
    import mujoco

    if sys.prefix == sys.base_prefix or sys.version_info[:2] != (3, 12) or site.ENABLE_USER_SITE:
        raise RuntimeError("Run with the isolated Python 3.12 virtual environment")
    verify_vendor()
    xml = UPSTREAM / "models" / "mushr" / "mush_nano.xml"
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    packages = {k: metadata.version(k) for k in ("cvxpy", "osqp", "numpy", "scipy", "matplotlib", "pillow")}
    packages["mujoco"] = mujoco.__version__
    print(json.dumps(dict(python=sys.executable, packages=packages,
        solvers=cvxpy.installed_solvers(), upstream=REVISION, physics_time=data.time), indent=2))


def main():
    parser = argparse.ArgumentParser(description="MuSHR physical simulation and recording tools.")
    parser.add_argument("command", choices=["track", "navigate", "verify", "visualize", "replay", "plot", "reconstruct"])
    args = parser.parse_args(sys.argv[1:2])
    tail = sys.argv[2:]
    if args.command in ("track","navigate"):
        app = argparse.ArgumentParser(prog="mushr_projects " + args.command)
        app.add_argument("--circuit", choices=["technical_v1"])
        app.add_argument("--track-width", type=float, choices=[1.0,2.1], help="Circuit width between barrier faces (metres)")
        app.add_argument("--laps", type=int, default=1)
        app.add_argument("--sector", nargs=2, type=float, metavar=("START_M","LENGTH_M"))
        app.add_argument("--record", type=Path, help="Write a new recording directory")
        if args.command == "track":
            from mushr_projects.applications.tracking import read_config, track
            app.add_argument("--scenario", choices=read_config()["scenarios"], default="straight")
            app.add_argument("--controller", choices=["mpc","pure_pursuit"], default="mpc")

        else:
            from mushr_projects.applications.autonomy import CFG, navigate
            app.add_argument("--scenario", choices=json.loads(CFG.read_text())["cases"], default="integrated")
            app.add_argument("--seed", type=int, default=11)
            app.add_argument("--obstacles", type=int, choices=[1,2,3],default=1)
        options = app.parse_args(tail)
        if options.circuit:
            from mushr_projects.applications.circuit import run
            metrics = run(args.command,options)
            print(json.dumps(metrics))
            raise SystemExit(0 if metrics["success"] else 1)
        if options.sector or options.track_width or options.laps != 1 or "--obstacles" in tail:
            app.error("Circuit options require --circuit")
        if options.record:
            from mushr_projects.visualization.capture import capture
            result = capture(args.command, options.scenario, options.record,
                             getattr(options,"controller","mpc"), getattr(options,"seed",11))
        else:
            result = track(options.scenario, options.controller) if args.command=="track" else navigate(options.scenario, options.seed)
        print(json.dumps({"scenario": options.scenario, "success":result.success,
                          "simulation_seconds":result.time,"final_state":result.final_state.tolist()}))
        if not result.success:
            raise SystemExit(1)
    elif args.command == "verify":
        verify()
    else:
        from mushr_projects.visualization.cli import main as visualization
        visualization(args.command, tail)


if __name__ == "__main__":
    main()

