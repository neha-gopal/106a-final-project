# Simulator results, 11/23

These come from the simulator, not the robot. Its noise numbers are guesses until Session 1, so treat these as evidence that the code handles noise, not as our real success rate. Reproduce them with `python3 sim/evaluate.py`, `--sweep`, and `--placements`.

## The plan's test table, 10 runs each

| Test | Passed | Plan bar | Mean error | Corrections | Time |
| --- | --- | --- | --- | --- | --- |
| L1 | 10/10 | 9/10 | 2.1 cm | 0.5 | 53 s |
| L2 | 10/10 | 8/10 | 2.1 cm | 1.3 | 91 s |
| L3 | 9/10 | 7/10 | 1.9 cm | 1.4 | 105 s |
| L4 | 10/10 | 10/10 | - | 0.0 | 3 s |
| L2 nudge | 10/10 | 7/10 | 1.6 cm | 2.0 | 126 s |
| L5 (stretch) | 10/10 | - | 2.1 cm | 3.0 | 262 s |

The one L3 miss reported DONE, but the block was really 5.1 cm off, just over the ruler check.

## Noise sweep

Every noise number was multiplied: wheel slip, odometry error, AMCL error, tag jitter, and how much a pushed box twists.

| Test | ×1 | ×1.5 | ×2 | ×3 |
| --- | --- | --- | --- | --- |
| L1 | 10/10 | 9/10 | 7/10 | 5/10 |
| L2 | 10/10 | 9/10 | 8/10 | 2/10 |
| L3 | 9/10 | 10/10 | 5/10 | 2/10 |
| L4 | 10/10 | 10/10 | 10/10 | 10/10 |
| L2 nudge | 10/10 | 8/10 | 5/10 | 3/10 |
| L5 | 10/10 | 9/10 | 9/10 | 2/10 |

The mission holds up at 1.5× the guessed noise and starts failing at 2×. L4 never fails, because the robot says UNSOLVABLE before it pushes anything. In Session 1, measure the real noise carefully; if it is near 2× these guesses, tune before trying L3 and the nudge test.

## Volunteer placements

The robot tried every way to put the block, alone or with the obstacle, in the bottom room or corridor: 100 placements. It handled 100 of 100 correctly. When a plan existed, it delivered the block within 5 cm. When none did, it said UNSOLVABLE without pushing. That includes placements where one box hides the other from the start cell.

**Rerun later on 11/23, after the simulator started rounding speeds the way the real TurtleBot does:** 98 of 100. Both misses delivered the block but ended 5.1 and 5.2 cm off, just over the ruler check. Every search still found both boxes without touching a hidden one. On the same rerun, the test table with 20 runs per row gave L1 20/20, L2 20/20, L3 20/20, L4 20/20, nudge 20/20, and L5 19/20.
