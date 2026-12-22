---
venue: IROS
year: 2024
repo: MizuhoAOKI__mppi_swerve_drive_ros
url: https://github.com/MizuhoAOKI/mppi_swerve_drive_ros
commit: 5b53b4b
paper: Switching Sampling Space of Model Predictive Path-Integral Controller to Balance Efficiency and Safety in 4WIDS Vehicle Navigation
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile works (dependencies only; the workspace is built by hand afterwards)
replication_files: docker/Dockerfile.demo, docker/demo/{run_demo.py, episode_node.py, headless.launch, fwids_contact.xacro}
base_image: osrf/ros:noetic-desktop-full (through the upstream docker/Dockerfile)
gpu_required: "no"
data: "downloaded at build: first episodes of the 100 goal sequences in the authors' follow-up repository nullspace_mpc (MIT, commit 2bd18a0)"
demo: headless Gazebo navigation through 10 goals per episode in the paper's two fields, with the Table I metrics next to the paper's
run_command: "docker build -t mppi_swerve:upstream -f docker/Dockerfile . && docker build -t mppi_swerve:demo -f docker/Dockerfile.demo --build-arg BASE=mppi_swerve:upstream . && docker run --rm mppi_swerve:demo"
result: partial
result_detail: "Pre-set criterion FAIL. MPPI-H with goals sent once: success 6/10 Cylinder Garden and 8/10 Maze (paper 99 / 96 %), episode time 53.7 / 63.4 s (paper 31.2 / 44.8 s); in all 6 failures the vehicle stands at a goal it has reached, which we attribute to goals dropped by move_base. Second protocol with goals re-sent (5 episodes per cell): MPPI-H, 4D and 3D(b) 10/10, 3D(a) 5/10 (cost NaN and saturated command in all 5 failures); MPPI-H is fastest of the high-success controllers in Cylinder Garden but slower than MPPI-4D in Maze (63.5 vs 58.9 s)"
fixes: "no upstream file changed; headless launch without RViz, gzclient, joystick and world_handler; own evaluator after the authors' one in nullspace_mpc; contact sensors added to the vehicle model; Gazebo real-time factor 0.5; optional goal re-sending for a move_base race"
image_size: 5.72 GB
build_minutes: 3
work_minutes: 230
date: "2026-12-22"
---

# mppi_swerve_drive_ros (IROS 2024)

## Summary

All four controllers of the paper build with the upstream Dockerfile and drive the simulated swerve vehicle headless on
3 CPU cores. The paper's Table I was not reproduced within the criterion set in advance: **the demo's result is FAIL**.
Two things hold in a second, more lenient protocol: MPPI-3D(a) is the least reliable controller, and MPPI-H completes every
episode. The paper's main claim (MPPI-H has the best episode time) held in Cylinder Garden and not in Maze.

## Repository

ROS 1 Noetic catkin workspace: MPPI-3D, MPPI-4D and MPPI-H controllers (C++, OpenMP), a reference costmap generator, a
Gazebo 11 vehicle and two test fields. `move_base` gives the global path. The repository has a scenario generator but no
evaluator and no scenario files.

The released configuration of MPPI-H differs from the values printed in the paper:

| Parameter | Paper | Released `mppi_h.yaml` |
| --- | --- | --- |
| Mode 1 variance | MPPI-3D(a) [1.00, 1.00, 0.78] in Cylinder Garden, MPPI-3D(b) [0.55, 0.55, 0.96] in Maze (Table I, IV) | [0.55, 0.55, 0.96], named `mppi_3d_b` (as in Maze) |
| Switching thresholds | 0.3 m, 0.3 rad (eq. 19) | 0.5 m, 0.5 rad |
| lambda | 250 (Table II) | 200 (mode 1), 100 (mode 2) |

`mppi_3d_*.yaml` (lambda 200) and `mppi_4d.yaml` (lambda 100) differ from Table II in the same way.

## Steps

### Target and pass criterion (written 2026-12-21, before the first simulation run)

Target: Table I of the paper (Cylinder Garden and Maze; MPPI-3D(a), MPPI-3D(b), MPPI-4D, MPPI-H).
Scenarios: the first N episodes of `data/eval_hundred/small` of the same authors' follow-up repository
nullspace_mpc (commit 2bd18a0, MIT), the same N for every method and field.
Success = all 10 goals reached within 120 s of simulated time (limit of the authors' agenda_small.yaml).
Means are over the successful episodes, as in the authors' run_evaluation.py.

PASS needs all four, in both fields:

- P1: MPPI-H success rate >= 90 % (paper 99 / 96 %)
- P2: MPPI-H mean episode time within 20 % of the paper (31.2 / 44.8 s)
- P3: MPPI-H mean episode time lower than MPPI-4D and MPPI-3D(b)
- P4: MPPI-4D success rate >= MPPI-3D(a), and MPPI-4D trajectory shorter than MPPI-3D(a)

Settings fixed at 2026-12-21 23:02 after one plumbing run on episode 99 (not in the evaluation set) and before
the evaluation: N = 10 (episodes 0 to 9), Gazebo real-time factor 0.5, 3 OpenMP threads, 3 CPU cores.

Change of plan at 2026-12-21 23:12, after 2 complete episodes and 1 partial one of the four-controller run: move_base
dropped a goal in 2 of the 3 (vehicle idle at a reached goal, status "Goal reached" for a goal it never planned to).
The four-controller run was stopped. The criterion above is unchanged and still belongs to the original protocol
(goals sent once). New runs, fixed before starting them:

- run A, original protocol, MPPI-H only, N = 10: decides P1 and P2. P3 and P4 cannot be decided without the other controllers.
- run B, a second protocol: a goal is sent again if move_base has no plan to it after 1 s; all four controllers, N = 5.
  Same formulas P1 to P4, reported separately and not as the outcome of the original criterion.
- run C, as B, MPPI-H with the parameters printed in the paper, N = 5. (Corrected afterwards for Maze, see the result.)

### What was done

1. The upstream `docker/Dockerfile` built unchanged. `docker/Dockerfile.demo` adds the workspace, built with the upstream
   compiler and flags (clang-11, `-O2`) and at most 3 jobs: 11 packages, no failure.
2. Scenarios. The bundled generator only allows goals 6 to 16 m apart, too long for the paper's 42.6 m mean path over
   10 goals. The follow-up repository of the same authors has 100 episodes of 10 goals (`eval_hundred/small`) with a mean
   straight-line length of 49.0 m, the closest set found. Are they the paper's episodes? Not confirmed.
3. Metric definitions follow `run_evaluation.py` there. Steering rate and wheel acceleration are the mean over the four
   wheels of the absolute command change divided by the time step; the paper also takes the mean of the four wheels.
   Our means are over the successful episodes; the paper says "calculated for all episodes".
4. Contact sensors. The first version put five sensors on one topic and only the body's arrived; with one topic each, a
   deliberate crash into a cylinder and the wheels on the ground were both reported. The plumbing run used the first version.
5. The first evaluation run showed vehicles parked at a reached goal.
   - Read in `move_base.cpp` 1.17.3: the planner thread copies the goal, releases the mutex and plans. A goal accepted by
     `executeCb` during that time is stored, but its wake-up signal finds nobody waiting. When the old plan is ready the thread
     sets the state to CONTROLLING and sleeps until its next period (2 s with the released `config/move_base.yaml`: planner
     0.5 Hz, controller 2 Hz). Meanwhile the controller gets the plan to the previous goal. If the vehicle is within 0.5 m and
     0.75 rad of that goal (`config/base_local_planner.yaml`), `TrajectoryPlannerROS` reports it reached; `move_base` then
     marks the new goal as succeeded and stops the planner. Otherwise the new goal is planned about 2 s late.
   - Observed: in one live case `/move_base/status` said "Goal reached." for a goal that was never planned to. In run A the
     vehicle starts again after a goal either within 0.6 s or after 2.0 to 2.5 s, and in all 6 failures it stands within
     0.5 m and 0.25 rad of the last goal. The status was not recorded in those episodes, so the attribution is ours.
   - The authors' evaluator in nullspace_mpc also sends each goal once, with the same `move_base.yaml`.

## Result

Runs used 3 CPU cores, 3 OpenMP threads and real-time factor 0.5. The control period stayed at 50 ms of simulated time
(95th percentile 51 to 59 ms) and the mean solve time was 16.6 to 25.9 ms of wall time.

### Run A: original protocol, MPPI-H, 10 episodes per field (decides the criterion)

| | Cylinder Garden, ours | paper | Maze, ours | paper |
| --- | --- | --- | --- | --- |
| Success | 6/10 | 99 % | 8/10 | 96 % |
| Episode time [s] | 53.7 | 31.2 | 63.4 | 44.8 |
| Trajectory length [m] | 56.8 | 42.6 | 75.4 | 55.3 |
| Cost | 1949.8 | 2425.4 | 1603.7 | 2887.6 |
| Episodes touching an obstacle | 1/10 | not given | 5/10 | not given |

P1 not met, P2 not met, in both fields: **FAIL**. P3 and P4 were not decided under this protocol, because the
four-controller run was stopped. In all 6 failures the vehicle stood at a goal it had reached, none against an obstacle.

### Run B: goals re-sent after 1 s without a plan, 5 episodes per cell

| Field | Controller | Success (paper) | Time s (paper) | Length m (paper) | Cost (paper) | Steering rate rad/s (paper) | Wheel acc. m/s2 (paper) | Touching |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Cylinder | MPPI-3D(a) | 1/5 (76 %) | 56.3 (36.4) | 79.5 (51.9) | 2869 (3242) | 1.4 (4.5) | 1.3 (5.0) | 5/5 |
| Cylinder | MPPI-3D(b) | 5/5 (89 %) | 61.7 (41.3) | 62.4 (46.0) | 2392 (1901) | 1.0 (3.1) | 0.8 (3.4) | 4/5 |
| Cylinder | MPPI-4D | 5/5 (100 %) | 53.3 (38.4) | 62.7 (40.8) | 4299 (1456) | 1.6 (3.6) | 1.8 (4.1) | 3/5 |
| Cylinder | MPPI-H | 5/5 (99 %) | 53.1 (31.2) | 57.3 (42.6) | 1959 (2425) | 1.2 (4.0) | 1.4 (5.0) | 0/5 |
| Maze | MPPI-3D(a) | 4/5 (33 %) | 61.4 (49.6) | 91.8 (72.1) | 3514 (10030) | 1.1 (6.0) | 1.2 (6.0) | 5/5 |
| Maze | MPPI-3D(b) | 5/5 (58 %) | 67.9 (55.9) | 77.6 (64.8) | 1608 (3919) | 0.8 (3.6) | 0.7 (3.8) | 4/5 |
| Maze | MPPI-4D | 5/5 (98 %) | 58.9 (52.1) | 77.7 (55.2) | 6531 (2452) | 1.4 (5.0) | 1.4 (4.8) | 3/5 |
| Maze | MPPI-H | 5/5 (96 %) | 63.5 (44.8) | 74.7 (55.3) | 1626 (2888) | 0.9 (3.5) | 1.2 (4.0) | 2/5 |

Means are over successful episodes (one episode for MPPI-3D(a) in Cylinder Garden). With the same formulas, P1 and P4 hold
in both fields, P2 in neither, P3 only in Cylinder Garden and there by 0.2 s, which 5 episodes cannot separate: FAIL as well.

- Agrees with the paper: MPPI-3D(a) is the least reliable and drives the longest path in both fields; MPPI-3D(b) is the slowest.
- Disagrees: MPPI-H is not clearly the fastest; MPPI-4D has the highest cost here and the lowest in the paper.
- In all 5 failures of MPPI-3D(a) the recorded cost becomes NaN (in one case infinite one step before) 7.8 to 40.8 s after
  the start, and from that step the command is (2, 2, 1.57), the upper clamp limits, to the end of the episode (except 3.5 s at
  zero in one of them). In 4 of the 5 the cost is finite again later, but the command stays saturated. The clamp
  `std::max(min, std::min(max, v))` in `common_type.hpp` turns a NaN into the upper limit, which fits a NaN command. No other
  episode of runs A, B or C has a NaN cost.

### Run C: as B, MPPI-H with the paper's parameters, 5 episodes per field

| | Mode 1 | Success | Time [s] | Length [m] | Cost | Touching |
| --- | --- | --- | --- | --- | --- | --- |
| Cylinder Garden | MPPI-3D(a), as in Table I | 5/5 | 62.0 | 68.1 | 5427 | 3/5 |
| Maze | MPPI-3D(b), as in Table I | 5/5 | 73.3 | 78.3 | 3073 | 4/5 |
| Maze, first version | MPPI-3D(a), not as in Table I | 5/5 | 64.6 | 79.5 | 4780 | 1/5 |

The first version used MPPI-3D(a) in both fields, a misreading of Table I found while preparing this file; the Maze row was run
again on 2026-12-22 with the corrected script. The parameter difference does not explain the longer times.

### Default `docker run` (one episode per field, with the files of this directory)

```
[demo] methods=['mppi_h'] fields=['cylinder_garden', 'maze'] episodes=0..0 RTF=0.5 results in /tmp/mppi_demo_qsh2me7m
[demo] calc_ms=20.8 cost=2251.4 goals=10 length_m=58.9 mode_4d_pct=18.0 ok=True period_ms=50.0 period_p95_ms=56.0 resent=0 status=all_goals steer_rate=1.1 time_s=59.9 total=10 touched={} wall=154.3 wheel_acc=1.4 cylinder_garden_mppi_h_0000
[demo] calc_ms=26.0 cost=1531.6 goals=10 length_m=72.4 mode_4d_pct=11.7 ok=True period_ms=50.0 period_p95_ms=56.0 resent=0 status=all_goals steer_rate=0.8 time_s=58.3 total=10 touched={'wall_17': 1} wall=149.0 wheel_acc=1.0 maze_mppi_h_0000
[demo] cylinder_garden mppi_h    ours : cost=2251.4 calc_ms=20.8 steer_rate=1.1 wheel_acc=1.4 length_m=58.9 time_s=59.9 success_pct=100.0  (1/1 episodes, 0 with obstacle contact)
[demo] cylinder_garden mppi_h    paper: cost=2425.4 calc_ms=26.6 steer_rate=4.0 wheel_acc=5.0 length_m=42.6 time_s=31.2 success_pct=99.0
[demo] maze            mppi_h    ours : cost=1531.6 calc_ms=26.0 steer_rate=0.8 wheel_acc=1.0 length_m=72.4 time_s=58.3 success_pct=100.0  (1/1 episodes, 1 with obstacle contact)
[demo] maze            mppi_h    paper: cost=2887.6 calc_ms=21.0 steer_rate=3.5 wheel_acc=4.0 length_m=55.3 time_s=44.8 success_pct=96.0
[demo] cylinder_garden P1 MPPI-H success >= 90 %                            ok
[demo] cylinder_garden P2 MPPI-H time within 20 % of paper                  NOT MET
[demo] maze            P1 MPPI-H success >= 90 %                            ok
[demo] maze            P2 MPPI-H time within 20 % of paper                  NOT MET
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MizuhoAOKI__mppi_swerve_drive_ros.git
cd MizuhoAOKI__mppi_swerve_drive_ros
docker build -t mppi_swerve:upstream -f docker/Dockerfile .
docker build -t mppi_swerve:demo -f docker/Dockerfile.demo --build-arg BASE=mppi_swerve:upstream .
mkdir -p out && chmod a+w out                                      # the container runs as user 1000
docker run --rm mppi_swerve:demo                                   # MPPI-H, one episode per field, 5 min
docker run --rm -e EPISODES=10 mppi_swerve:demo                    # run A, about 1 h
docker run --rm -e EPISODES=5 -e RESEND_AFTER=1 -e METHODS=mppi_3d_a,mppi_3d_b,mppi_4d,mppi_h \
    -v "$PWD/out:/out" -e OUT_DIR=/out mppi_swerve:demo                          # run B, about 1 h 45 min
docker run --rm -e EPISODES=5 -e RESEND_AFTER=1 -e PAPER_PARAMS=1 mppi_swerve:demo   # run C
```
The files in this directory differ from that branch in two places of `run_demo.py`: three printed paper values for MPPI-H in Maze
(cost, wheel acceleration, length) and the mode 1 variance used in Maze by `PAPER_PARAMS=1`. Runs A and B are not affected.

## Limitations / notes

- 5 or 10 episodes per cell instead of 100, so success rates are coarse. The simulation is not repeatable run to run.
- Why are the times and paths longer than the paper's? Not explained. Checked and too small: position noise in the length (2 to 3 %)
  and idle time after goals (3 to 5 s per episode). Different scenarios could explain longer paths, but the mean speed in
  Cylinder Garden is also lower (57.3 m / 53.1 s = 1.08 m/s; paper 42.6 / 31.2 = 1.37 m/s).
- Steering rate and wheel acceleration are about 2 to 6 times below the paper's in every cell. The paper also uses
  the mean of the four wheels, so the time base or the signal may differ. Not confirmed.
- Success follows the paper's definition (all goals reached). Many successful episodes brush an obstacle. The paper names
  collisions as a major factor of failure; whether it counts a light touch as one is not stated.
- Cause of the NaN in MPPI-3D(a): not found. `generateNoiseMatrix` shares one `std::mt19937` between OpenMP threads without
  a lock (`mppi_3d_core.cpp:226`), a data race, but 810 million draws in a separate test of that pattern gave no invalid value.
- Real-time factor 0.5 halves the solver delay in simulated time (about 10 ms; about 25 ms in the paper).
- CPU only; no GPU path exists. Time spent: about 230 min, of which about 190 min were simulation, above the 90 min time box.

## Reviewer note (2026-12-22)

- Recomputed from the per-episode lines of the logs of runs A, B and C: success counts, times, path lengths and contact counts agree with the tables. The released `mppi_h.yaml` (thresholds 0.5, `mppi_3d_b` variance, lambda 200 / 100) and `move_base.yaml` (2 Hz and 0.5 Hz) are as quoted.
- The result stays `partial`: the pre-set criterion fails, in both protocols. Run B, where goals are sent again, was planned after seeing the first failures and is reported separately.
- The scenarios come from a later repository of the same authors and may not be the ones of the paper. The longer times and paths, seen with all four controllers, are therefore not evidence against the paper's numbers.
