"""Run every test from the plan's table many times in the simulator and print the results.

    python3 sim/evaluate.py              # 10 runs per row, like the plan asks of the robot
    python3 sim/evaluate.py --runs 30 --csv results/sim_evaluation.csv
    python3 sim/evaluate.py --noise 2        # everything twice as noisy and slippery
    python3 sim/evaluate.py --sweep          # pass rates as the noise grows: where does it break?
    python3 sim/evaluate.py --placements     # every way a volunteer could place the boxes

A run passes like on the real robot: the block's true center ends within 5 cm
of the target's (the ruler check), or for L4 the robot says unsolvable
without pushing. The simulator's numbers are guesses, so treat this as a check
that the code works, not as our real success rate.
"""
import argparse
import csv
import itertools
import statistics

import setup_path  # noqa: F401
from maze_pusher import maze, planner
from maze_pusher.sim import world
from maze_pusher.sim.runner import run

ROWS = [("L1", False, "9/10"), ("L2", False, "8/10"), ("L3", False, "7/10"),
        ("L4", False, "10/10"), ("L2", True, "7/10"), ("L5", False, "stretch")]

# The simulator's guesses about the real world that --noise scales: wheel slip,
# odometry error, AMCL error, tag jitter, and how much a pushed box twists.
NOISE_NAMES = ["PUSH_SLIP", "ODOM_SCALE_STD", "AMCL_XY_STD", "AMCL_THETA_STD",
               "TAG_XY_STD", "TAG_YAW_STD", "ROTATION_NOISE"]
BASE = {name: getattr(world, name) for name in NOISE_NAMES}
SWEEP = [1.0, 1.5, 2.0, 3.0]


def set_noise(factor):
    for name in NOISE_NAMES:
        setattr(world, name, BASE[name] * factor)


def run_row(layout, nudge, seed):
    """One run, judged like the real robot. Returns (passed, true error, mission)."""
    sim, mission = run(layout, seed=seed, nudge=nudge)
    error = sim.block_error()
    if layout == "L4":
        passed = mission.result == "UNSOLVABLE" and mission.pushes == 0
    else:
        passed = mission.result == "DONE" and error <= 0.05
    return passed, error, mission


def sweep(runs):
    print(f"pass rates with every noise number multiplied ({runs} runs each)\n")
    print(f"{'test':10s}" + "".join(f"{f'x{f:g}':>8s}" for f in SWEEP))
    for layout, nudge, _ in ROWS:
        name = layout + (" nudge" if nudge else "")
        cells = []
        for factor in SWEEP:
            set_noise(factor)
            passed = sum(run_row(layout, nudge, seed)[0] for seed in range(runs))
            cells.append(f"{passed}/{runs}")
        print(f"{name:10s}" + "".join(f"{c:>8s}" for c in cells), flush=True)
    set_noise(1.0)


def placements():
    """Every way to put the block, alone or with the obstacle, in the bottom room or corridor.

    Correct means: deliver the block (ruler check), or say UNSOLVABLE without
    pushing when the planner, knowing the true cells, finds no plan.
    """
    cells = [(c, r) for r in range(2) for c in range(5) if (c, r) != maze.START] + [(2, 2)]
    cases = [(block, None) for block in cells] + list(itertools.permutations(cells, 2))
    right = 0
    for seed, (block, obstacle) in enumerate(cases):
        maze.LAYOUTS["placed"] = {"block": block, "obstacle": obstacle}
        sim, mission = run("placed", seed=seed)
        if planner.plan(maze.START, block, obstacle) is None:
            correct = mission.result == "UNSOLVABLE" and mission.pushes == 0
        else:
            correct = mission.result == "DONE" and sim.block_error() <= 0.05
        right += correct
        if not correct:
            print(f"  block {block}, obstacle {obstacle}: {mission.events[-1][1]} "
                  f"(really {100 * sim.block_error():.1f} cm off)", flush=True)
    del maze.LAYOUTS["placed"]
    print(f"{right}/{len(cases)} placements handled correctly")


def main():
    parser = argparse.ArgumentParser(description="Evaluate the mission in the simulator.")
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--csv", help="also save every run to this CSV file")
    parser.add_argument("--noise", type=float, default=1.0, help="multiply every noise number by this")
    parser.add_argument("--sweep", action="store_true", help="print pass rates at x1, x1.5, x2, and x3 noise")
    parser.add_argument("--placements", action="store_true", help="try every box placement in the bottom room")
    args = parser.parse_args()
    if args.sweep:
        sweep(args.runs)
        return
    if args.placements:
        placements()
        return
    set_noise(args.noise)

    table, rows = [], []
    for layout, nudge, bar in ROWS:
        name = layout + (" nudge" if nudge else "")
        runs = []
        for seed in range(args.runs):
            passed, error, mission = run_row(layout, nudge, seed)
            runs.append((passed, error, mission))
            rows.append({"test": name, "seed": seed, "passed": passed, "result": mission.result,
                         "true_error_cm": round(100 * error, 1), "pushes": mission.pushes,
                         "corrections": mission.corrections, "time_s": round(mission.time, 1),
                         "last_event": mission.events[-1][1] if mission.events else ""})
            print(f"  {name:9s} seed {seed:2d}: {mission.result:10s} error {100 * error:5.1f} cm", flush=True)
        done = [r for r in runs if r[2].result == "DONE"]
        table.append((name, sum(r[0] for r in runs), len(runs), bar,
                      statistics.mean(100 * r[1] for r in done) if done else float("nan"),
                      statistics.mean(r[2].corrections for r in runs),
                      statistics.mean(r[2].time for r in runs)))

    print(f"\n{'test':10s} {'passed':>8s} {'plan bar':>9s} {'mean error':>11s} {'corrections':>12s} {'time':>7s}")
    for name, passed, total, bar, error, corrections, time in table:
        err = "-" if name == "L4" else f"{error:.1f} cm"
        print(f"{name:10s} {passed:>4d}/{total:<3d} {bar:>9s} {err:>11s} {corrections:>12.1f} {time:>6.0f}s")
    if args.csv:
        with open(args.csv, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"\nsaved {len(rows)} runs to {args.csv}")


if __name__ == "__main__":
    main()
