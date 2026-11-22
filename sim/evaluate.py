"""Run every test from the plan's table many times in the simulator and print the results.

    python3 sim/evaluate.py              # 10 runs per row, like the plan asks of the robot
    python3 sim/evaluate.py --runs 30 --csv results/sim_evaluation.csv

A run passes like on the real robot: the block's true center ends within 5 cm
of the target's (the ruler check), or for L4 the robot says unsolvable
without pushing. The simulator's numbers are guesses, so treat this as a check
that the code works, not as our real success rate.
"""
import argparse
import csv
import statistics

import setup_path  # noqa: F401
from maze_pusher.sim.runner import run

ROWS = [("L1", False, "9/10"), ("L2", False, "8/10"), ("L3", False, "7/10"),
        ("L4", False, "10/10"), ("L2", True, "7/10")]


def main():
    parser = argparse.ArgumentParser(description="Evaluate the mission in the simulator.")
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--csv", help="also save every run to this CSV file")
    args = parser.parse_args()

    table, rows = [], []
    for layout, nudge, bar in ROWS:
        name = layout + (" nudge" if nudge else "")
        runs = []
        for seed in range(args.runs):
            sim, mission = run(layout, seed=seed, nudge=nudge)
            error = sim.block_error()
            if layout == "L4":
                passed = mission.result == "UNSOLVABLE" and mission.pushes == 0
            else:
                passed = mission.result == "DONE" and error <= 0.05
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
