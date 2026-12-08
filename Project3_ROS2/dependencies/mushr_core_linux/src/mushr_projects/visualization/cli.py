"""Main-package command-line interfaces for optional capture, replay and mapping."""
import argparse
import json
from pathlib import Path


def main(command, argv):
    parser = argparse.ArgumentParser(prog="mushr_projects "+command)
    if command == "visualize":
        parser.add_argument("application", choices=["track", "navigate"])
        parser.add_argument("--scenario")
        parser.add_argument("--seed", type=int, default=11)
        parser.add_argument("--controller", choices=["mpc", "pure_pursuit"], default="mpc")
        parser.add_argument("--output", type=Path, required=True, help="New capture directory")
        parser.add_argument("--format", choices=["gif", "mp4", "png"], default="mp4")
    elif command == "plot":
        parser.add_argument("recording", type=Path)
        parser.add_argument("output", type=Path)
        opt = parser.parse_args(argv)
        from .topdown import plot_recording
        print(plot_recording(opt.recording, opt.output))
        return
    elif command == "reconstruct":
        parser.add_argument("recording", type=Path)
        parser.add_argument("output", type=Path)
        parser.add_argument("--voxel", type=float, default=0., help="Voxel edge length in metres")
        parser.add_argument("--preview", type=Path)
        opt = parser.parse_args(argv)
        from .reconstruction import reconstruct
        print(json.dumps(reconstruct(opt.recording, opt.output, opt.voxel, opt.preview)))
        return
    else:
        parser.add_argument("recording", type=Path)
        parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--fps",type=int,default=60,help="Offline video frames per second (default: 60)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--nearest",dest="interpolate",action="store_false",default=False,
                      help="Restore the nearest actual recorded state (default)")
    mode.add_argument("--interpolate",action="store_true",help="Interpolate physical poses for offline display")
    parser.add_argument("--view", choices=["follow", "overview"], default="follow")
    parser.add_argument("--no-overlays",action="store_true",help="Hide trajectories and HUD; retain LiDAR returns")
    parser.add_argument("--no-camera",action="store_true",help="Hide the recorded RGB inset")
    parser.add_argument("--interactive", action="store_true", help="Open a native viewer after simulation")
    opt = parser.parse_args(argv)
    if not 0 < opt.fps <= 120:
        parser.error("--fps must lie in (0,120]")
    if command == "visualize":
        from .capture import capture
        recording = opt.output
        if opt.application == "navigate" and opt.controller != "mpc":
            parser.error("Navigation uses MPC")
        scenario = opt.scenario or ("straight" if opt.application=="track" else "integrated")
        result = capture(opt.application, scenario, recording, opt.controller, opt.seed)
        output = recording/("replay."+opt.format)
    else:
        recording, output = opt.recording, opt.output
        if output is None and not opt.interactive:
            parser.error("Specify an output or --interactive")
    from .replay import Playback, render_replay
    if output:
        print(render_replay(recording, output, opt.fps, view=opt.view, overlays=not opt.no_overlays,
                            interpolate=opt.interpolate,camera=not opt.no_camera))
    if opt.interactive:
        displayed = Playback(recording,not opt.no_overlays,opt.view,camera=False).interactive()
        print(f"Displayed {displayed} physical replay samples")
    if command == "visualize" and not result.success:
        raise SystemExit(1)
