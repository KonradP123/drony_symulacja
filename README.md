# Crazyflie: from your simulator to the arena

Fly your own planner and controller on a simulated Crazyflie that runs the real firmware, then fly
**the same code** on a real one in the mocap arena.

```bash
./cf load crazyflie-student-sitl.tar.gz   # or ./cf build (needs internet)
./cf sim                                  # flies the example; the result is in flights/
```

You need Linux with Docker, 5 GB of disk and at least 4 CPU cores. No GPU, no ROS installation.

- **Students:** [docs/STUDENT_GUIDE.md](docs/STUDENT_GUIDE.md)
- How realistic the simulation is: [docs/calibration.md](docs/calibration.md)

| Path | |
|---|---|
| `student_ws/src/student_stack/` | **your code goes here** |
| `config/` | drone, limits, simulation profiles, arena setup |
| `flights/` | results of every flight |
| `cf_lab/`, `sim/`, `docker/` | the lab software |
| `vendor/` | unchanged copies of the lab's bridge and Crazyflie server |
