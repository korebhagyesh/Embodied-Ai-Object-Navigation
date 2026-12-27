# Embodied AI-Inspired Autonomous Warehouse Inventory Inspection

A research-inspired autonomous mobile robot for identifying,
locating and reporting misplaced industrial warehouse components
using ROS 2, LiDAR, RGB-D perception, Nav2 and machine learning.

## Problem Statement

Misplaced industrial components can delay production, maintenance
and inventory operations. Manual warehouse inspections are repetitive
and time-consuming.

## Proposed Solution

An autonomous mobile robot checks the expected storage location
of a requested component, searches alternative racks, verifies
its identity, estimates its position and records inspection results.

## System Architecture

```mermaid
flowchart TD
    A[Component Request] --> B[SQLite Inventory Database]
    B --> C[Targeted Search Planner]
    C --> D[Nav2 Autonomous Navigation]
    E[LiDAR and Odometry] --> D
    D --> F[Warehouse Inspection]
    F --> G[RGB-D Camera]
    G --> H[ArUco Detection]
    G --> I[HOG-SVM Label Detection]
    I --> H
    H --> J[Depth and TF Localization]
    J --> K[Inventory Location Verification]
    K --> L[Inspection Report and Evidence]
    L --> M[Streamlit Dashboard]
```

## Implemented Features

- Custom differential-drive mobile robot
- Industrial warehouse simulation
- 360-degree LiDAR and RGB-D camera
- SLAM mapping and AMCL localization
- Autonomous navigation using Nav2
- ArUco marker-based component identification
- 3D component localization
- Targeted and systematic inventory search
- Misplaced component detection
- SQLite inspection database
- Streamlit analytics dashboard
- HOG-SVM machine learning perception
- Hybrid perception integration and simulation validation

## Inventory Components

| Component | Expected rack |
|---|---|
| MOTOR-001 | Rack A |
| SENSOR-002 | Rack B |
| ACTUATOR-003 | Rack C |
| GEARBOX-004 | Rack D |

## Search Strategy Comparison

Preliminary results for MOTOR-001 misplaced at Rack C,
based on two successful targeted trials and one successful
systematic trial before additional dataset collection.

| Metric | Systematic | Targeted |
|---|---:|---:|
| Mean search time | 136.73 s | 70.84 s |
| Mean search distance | 13.814 m | 4.3345 m |

Observed reductions:

- Search time: 48.2%
- Search distance: 68.6%

Time is measured using wall-clock time. Distance is estimated
using wheel odometry. These are preliminary simulation results.

## Machine Learning Dataset

- 716 collected camera images
- 230 exact grayscale duplicates excluded
- 457 unique training images
- 29 unique testing images
- 360 positive training patches
- 185 background training patches
- 324 HOG features per patch

## Visual Perception Evaluation

| Condition | Standard ArUco | ML-assisted | ML region recall |
|---|---:|---:|---:|
| Clean | 100% | 100% | 94.74% |
| Low light | 100% | 100% | 100% |
| Motion blur | 52.63% | 52.63% | 94.74% |
| Low resolution | 94.74% | 100% | 100% |

Evaluation used 19 automatically annotated test images
under controlled synthetic degradations.

The ML-assisted and contour-assisted methods both recovered
one additional marker under reduced resolution.
Motion blur remained a limitation for identity decoding.

## Final Hybrid Perception Validation

| Parameter | Result |
|---|---|
| Component | GEARBOX-004 |
| Expected location | Rack D |
| Actual location | Rack D |
| Status | CORRECT_LOCATION |
| Search time | 23.86 s |
| Search distance | 2.615 m |
| Total distance | 5.354 m |
| Measured depth | 1.087 m |
| Estimated map position (m) | (2.713, -1.966, 0.333) |
| Return to home | Successful |

An initial hybrid mission failed because floating-point pixel
coordinates caused an exception in the depth localization node.

After converting the coordinates to integers, the robot
successfully completed the hybrid inspection mission.

This confirms end-to-end integration in one simulation trial.
It does not establish that ML-assisted decoding was necessary
for the successful identification.

## Experimental Records

- [Inventory mission results](docs/results/mission_results.json)
- [Perception evaluation results](docs/results/perception_evaluation.csv)

## Technologies

ROS 2 Jazzy, Gazebo Harmonic, RViz2, Nav2, SLAM Toolbox,
AMCL, OpenCV, Python, NumPy, HOG, SVM, TF2, SQLite,
Streamlit, Pandas, Matplotlib, URDF and SDF.

## Running the Project

Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic,
Nav2, OpenCV with ArUco support and CV Bridge.

Build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Start the simulation:

```bash
ros2 launch amr_basics warehouse_navigation.launch.py
```

In a separate sourced terminal, start detection:

```bash
python3 scripts/detect_inventory.py
```

In another sourced terminal, start localization:

```bash
python3 scripts/localize_inventory.py --ros-args -p use_sim_time:=true
```

Execute an inventory mission:

```bash
python3 scripts/run_inventory_mission.py MOTOR-001 --strategy targeted --ros-args -p use_sim_time:=true
```

Use --strategy systematic for the alternative search method.

The marker arrangement can be changed using
scripts/add_inventory_markers.py with the normal or misplaced
scenario. Restart the simulation after modifying the world.

### Hybrid Perception

Run instead of the original detector:

```bash
python3 scripts/detect_inventory_hybrid.py --ros-args -r /inventory/hybrid_detections:=/inventory/detections -r /inventory/hybrid_annotated_image:=/inventory/annotated_image
```

### Dashboard

After completing an inventory mission:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-dashboard.txt
.venv/bin/python -m streamlit run dashboard/app.py
```

Open http://localhost:8501.

The trained SVM model is included in models/.
Dataset collection, annotation, training and evaluation scripts
are included. Generated raw datasets are excluded from Git.

## Research References

1. Chaplot et al. (2020).
   [Object Goal Navigation using Goal-Oriented Semantic Exploration](https://arxiv.org/abs/2007.00643).

2. Garrido-Jurado et al. (2014).
   [Automatic generation and detection of highly reliable fiducial markers under occlusion](https://doi.org/10.1016/j.patcog.2014.01.005).

3. Dalal and Triggs (2005).
   [Histograms of Oriented Gradients for Human Detection](https://doi.org/10.1109/CVPR.2005.177).

4. Macenski et al. (2020).
   [The Marathon 2: A Navigation System](https://arxiv.org/abs/2003.00368).

This project adapts research concepts to a known-map warehouse
simulation rather than reproducing the full learned exploration policy.

## Limitations and Future Work

- Simulation-only validation
- Limited independent testing
- Fiducial-labelled packages rather than unlabelled component recognition
- Intermittent navigation failures
- Additional hybrid mission trials
- Physical robot and sensor calibration experiments
- Active viewpoint adjustment for unreadable labels
- Integration with warehouse management systems

## Author

Bhagyesh Sanjay Kore

M.Eng. Mechatronics & Robotics
Hochschule Schmalkalden, Germany

## Inspection Evidence

### Mission 1 - MOTOR-001 - CORRECT_LOCATION

![Inspection evidence](docs/media/mission_1.png)

### Mission 3 - MOTOR-001 - MISPLACED

![Inspection evidence](docs/media/mission_3.png)

### Mission 5 - MOTOR-001 - MISPLACED

![Inspection evidence](docs/media/mission_5.png)

### Mission 6 - MOTOR-001 - MISPLACED

![Inspection evidence](docs/media/mission_6.png)

### Mission 8 - GEARBOX-004 - CORRECT_LOCATION

![Inspection evidence](docs/media/mission_8.png)

## Project Demonstration

[Watch the autonomous warehouse inventory inspection demonstration](docs/media/inventory_inspection_demo.mp4)
