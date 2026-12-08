"""Local command dispatcher. Use python -m mushr_projects --help."""
import argparse
import importlib.metadata as metadata
import json
import site
import sys
from pathlib import Path

from mushr_projects.resources import MODEL, UPSTREAM_SHA, verify_vendor


def verify():
    import cvxpy
    import mujoco

    if sys.version_info[:2] != (3, 11) or site.ENABLE_USER_SITE:
        raise RuntimeError("Use isolated Python 3.11 or set PYTHONNOUSERSITE=1")
    verify_vendor()
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    print(json.dumps(dict(python=sys.executable, packages={k: metadata.version(k) for k in
        ("mujoco","cvxpy","osqp","numpy","scipy","matplotlib","pillow")},
        solvers=cvxpy.installed_solvers(), upstream=UPSTREAM_SHA, physics_time=data.time), indent=2))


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
        if args.command == "track":
            if options.scenario == "solver_failure" and options.controller != "mpc":
                app.error("solver_failure requires --controller mpc")
            if options.circuit and options.scenario in {"solver_failure", "disturbance"}:
                app.error("Fault scenarios require the standalone tracking course")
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
        summary = {"scenario": options.scenario, "success": result.success,
                   "simulation_seconds": result.time, "final_state": result.final_state.tolist()}
        if args.command == "track":
            summary["events"] = result.events
        print(json.dumps(summary))
        if not result.success:
            raise SystemExit(1)
    elif args.command == "verify":
        verify()
    else:
        from mushr_projects.visualization.cli import main as visualization
        visualization(args.command, tail)


if __name__ == "__main__":
    main()

