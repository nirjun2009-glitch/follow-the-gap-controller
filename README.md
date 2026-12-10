# Follow-the-Gap Reactive Controller with Lap Counter and Lap Timer

- **Author:** Parajuli Nirjala
- **Course:** Vehicle sensor
- **Platform:** F1TENTH Gym Simulator + ROS 2 Humble
- **Track:** São Paulo

A reactive (map-free) autonomous racing controller based on the **Follow-the-Gap** method. It drives using only LiDAR data, and includes an automatic **lap counter** and a **per-lap timer**.

**Demo videos:**

- [Video 1](https://youtu.be/uqAai-2Ydtk)
- [Video 2](https://youtu.be/lPpPL692M3Y)
**ROS 2 Bag Recordings (Challenge 1 & Challenge 2):**

- [Download Ros bags on Google Drive](https://drive.google.com/drive/folders/1LqHDCQ_JwCP3PKCew28eXSE3b6EzWkE4?usp=drive_link)

---

## 1. Approach: Follow-the-Gap

Follow-the-Gap is a reactive method: the car does not use a map or a planned path. At every LiDAR scan it looks for the safest free space ahead and steers toward it.

**Steps performed on each Lida R scan:**

1. **Preprocess the scan.** Replace invalid readings (`inf`/`Nan`) and clip the maximum range. Keep only the frontal field of view (about ±90°) and smooth the ranges with a moving average.
2. **Find the closest obstacle.** Locate the minimum range in the scan.
3. **Safety bubble.** Set all points within a radius of the closest obstacle to zero, so the car never aims at a wall edge.
4. **Find the largest gap.** Find the longest run of consecutive non-zero ranges (above a distance threshold).
5. **Choose the target point.** Select the best point in that gap (the farthest point or the center of the gap).
6. **Compute the steering angle.** Convert the index of the target point into an angle using the Li DAR angle increment.
7. **Set the speed.** Drive slower when the steering angle is large and faster on straights.

**Key parameters** (edit in `src/reactive_node.py`):

| `bubble_radius` | Safety bubble size around closest obstacle | `0.45` |
| `car_half_width` | Disparity extender safety padding (m) | `0.30` |
| `disparity_threshold` | Distance jump to detect obstacle edge (m) | `0.35` |
| `max_speed` | Speed on straights (m/s) | `4.2` |
| `min_speed` | Speed in sharp turns (m/s) | `1.6` |
| `max_steer` | Steering limit (rad) | `0.4189` |


## 2. Code Structure

```
follow-the-gap-controller/
├── src/
│   ├── reactive_node.py      # Main Follow-the-Gap controller node
│   ├── lap_counter.py        # Lap counting logic
│   └── lap_timer_node.py     # Lap timing node (prints and saves lap times)
├── saopaulo_lap_times.csv    # Example output: recorded lap times
├── saopaulo.rviz             # RViz configuration
├── run_sim.sh                # Script to launch the simulation
└── README.md
```

**ROS 2 topics:**
| Node | Subscribes to | Publishes to |
|---|---|---|
| `reactive_node.py` | `/scan` (Laser Scan) | `/drive` (AckermannDriveStamped) |
| `lap_timer_node.py` | `/ego_racecar/odom` (Odometry) | lap info / console / CSV |

---

## 3. Lap Counter and Lap Timer

**Lap counter.** The start position of the car is saved when the node starts. A lap is counted when the car:

1. has first moved away from the start zone (so it doesn't count while sitting at the start),
2. returns inside the start zone (within a given radius), and
3. at least a minimum lap time has passed (prevents false counts).

**Lap timer.** The timer starts at launch and restarts at each completed lap. For every lap it:

- prints `Lap N completed in XX.XX s` to the terminal,
- tracks the best lap,
- appends the result to `saopaulo_lap_times.csv`.

**Example output:**

```
('''Lap 1 completed in 42.31 s''')
('''Lap 2 completed in 40.87 s  (best)''')
('''Lap 3 completed in 41.05 s''')
```

---

## 4. Installation and Execution

### Requirements

- Ubuntu 22.04
- ROS 2 Humble
- F1TENTH Gym with ROS bridge (`f1tenth_gym` / `f1tenth_gym_ros`)
- Python 3 with `numpy`

### Setup

```bash
git clone https://github.com/nirjun2009-glitch/follow-the-gap-controller.git
cd follow-the-gap-controller
source /opt/ros/humble/setup.bash
pip install numpy
```

### Run

**Terminal 1: launch the simulator** (São Paulo track):

```bash
./run_sim.sh
```

**Terminal 2: run the controller:**

```bash
python3 src/reactive_node.py
```

**Terminal 3: run the lap timer:**

```bash
python3 src/lap_timer_node.py
```

**Optional: visualize in RViz:**

```bash
rviz2 -d saopaulo.rviz
```

The car should start driving by itself. Laps and lap times appear in Terminal 3.

## 5. Results

| Challenge | Track | Laps Completed | Collisions | Status |
|---|---|---|---|---|
| **Challenge 1 (Static Obstacles)** | São Paulo | 10 | 0 | Completed |
| **Challenge 2 (Dynamic Overtaking — 4 Vehicles)** | São Paulo | 10 | 0 | Completed |




