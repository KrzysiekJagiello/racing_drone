# A2RL track (approximate)

Track of the A2RL drone race (April 2025, indoor hall 100 x 30 m), as flown in:

> S. A. Bahnam, R. Ferede, T. M. Blaha, A. E. Lang, E. Lucassen, Q. Missinne, A. E. C. Verraest,
> C. De Wagter, G. C. H. E. de Croon, "MonoRace: Winning Champion-Level Drone Racing with Robust
> Monocular AI", arXiv:2601.15222, 2026.

From the paper: 11 square gates with a 1.5 m opening, a split-S (upper gate, then the gate under it in
the opposite direction), 2 laps per race, track 76 x 18 x 5.4 m. Their fastest race: 16.56 s for
2 laps, top speed 28.23 m/s.

`gates.csv` (world frame, drone spawn at (0, 0) heading 90 deg) was read off the top view in Fig. 2B
of the paper, accuracy about 0.5 m and 15 deg. Not in the paper, chosen here:
- heights: 2.0 m, the upper split-S gate (5) 4.5 m,
- frame bar 0.45 m wide to carry the ArUco tags,
- the two double gates the paper mentions are not modelled.

## Generate

    python3 make_track.py --gates-csv a2rl/gates.csv --opening 1.5 --name a2rl_track --model-dir --out track_out/a2rl
    cp track_out/a2rl/waypoints_*.csv a2rl/
    cp track_out/a2rl/tags_start_frame.csv ../src/vio_launcher/config/track/a2rl_tags_start_frame.csv
    python3 trajectory.py a2rl/waypoints_start_frame.csv --method min_snap --gate-vel normal --laps 2 --start 0 0 2 \
        --max-tilt 42.8 --max-thrust 1.6 --max-acc 99 --max-jerk 80 --max-speed 9 --max-speed-z 5 --max-acc-z 7 \
        --out traj_a2rl_minsnap_2_laps

- `--gate-vel normal` (level through every gate): with the default `climb` the split-S dives below the ground.
- `--start 0 0 2`: hover at the height of gate 0, which is only 3 m ahead. From the default 3 m the run starts
  with a descent while accelerating, and OpenVINS diverged there in 2 of 11 test flights (0 of 10 from 2 m).

Faster (47.4 s instead of 56.7 s), each segment fitted to its own limits:

    python3 trajectory.py a2rl/waypoints_start_frame.csv --method min_snap --gate-vel normal --laps 2 --start 0 0 2 \
        --max-tilt 35 --max-thrust 1.6 --max-acc 99 --max-jerk 80 --max-speed 20 --max-speed-z 5 --max-acc-z 7 \
        --peak-opt --out traj_a2rl_minsnap_2_laps_peak_t35

- `--max-tilt 35` leaves 10 deg to ANGLE_MAX (45) for the controller. With 42.8 (41.7 s) the lean saturated
  and the drone missed the gates by up to 2 m.

## Fly

    WORLD=iris_a2rl_rgb.sdf TAGS=a2rl_tags_start_frame.csv ./tmux_vio.sh correct
    ./fly_track.sh race_track_tools/traj_a2rl_minsnap_2_laps.csv --vio

## Half scale

`../a2rl_half/gates.csv`: the same gates with x * 0.5 and y * 0.5 + 1.5, so gate 0 stays 3 m ahead of the
spawn. Heights, headings and the 1.5 m opening are unchanged.

    python3 make_track.py --gates-csv a2rl_half/gates.csv --opening 1.5 --name a2rl_half_track --model-dir --out track_out/a2rl_half
    cp track_out/a2rl_half/waypoints_*.csv a2rl_half/
    cp track_out/a2rl_half/tags_start_frame.csv ../src/vio_launcher/config/track/a2rl_half_tags_start_frame.csv
    python3 trajectory.py a2rl_half/waypoints_start_frame.csv --method min_snap --gate-vel normal --laps 2 --start 0 0 2 \
        --max-tilt 38 --max-thrust 1.6 --max-acc 99 --max-jerk 80 --max-speed 30 --max-speed-z 5 --max-acc-z 7 \
        --peak-opt --out traj_a2rl_half_2_laps_peak_t38

    WORLD=iris_a2rl_half_rgb.sdf TAGS=a2rl_half_tags_start_frame.csv ./tmux_vio.sh correct
    ./fly_track.sh race_track_tools/traj_a2rl_half_2_laps_peak_t38.csv --vio

32.9 s for 2 laps. The limits that work on the full track work here too: up to 38 deg with ANGLE_MAX 45 the gates
are passed 0.17 m from the centre on average, 0.39 m at worst.
