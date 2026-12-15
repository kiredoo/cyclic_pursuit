# Crazyflie cyclic pursuit

**Physical flight experiments · UC San Diego MURO Lab · September 2024–May 2025**

I implemented a decentralized cyclic-pursuit controller in ROS 2 and tested it on Crazyflie quadcopters using Crazyswarm2 and OptiTrack motion capture. Two and three drones sustained circular pursuit. In the four-drone trial, one drone flipped mid-flight and the formation broke down. The cause remains unknown.

**[Watch the three-drone flight demo on YouTube](https://youtu.be/4xbHbPymu4Y)**

![Recorded planar paths of the three Crazyflies during the successful flight](docs/figures/real-three-crazyflies.svg)

The three colored lines trace the drones’ measured positions in the horizontal plane. Circles mark the first recorded positions and crosses mark the last.

| Physical trial | Observed outcome |
| --- | --- |
| Two Crazyflies | Both drones repeatedly orbited after their initial approach. |
| Three Crazyflies | All three drones repeatedly orbited a common region. |
| Four Crazyflies | One drone flipped and the group lost formation. |

[See the trajectories from all three trials](docs/real-flight-results.md) · [Download the recorded-flight summary (CSV)](docs/real-flight-summary.csv)

## Original code

- [ROS 2 controller package](src/cyclic_pursuit/) — controller, launch file, parameters, landing helper, pose publisher, and original package tests.
- [Cyclic pursuit notebook](isaac_ws/cyclic.ipynb) and [parameter tuning notebook](isaac_ws/tuning_params.ipynb) — the two notebooks from the original project.
- [MATLAB flight-recording script](matlab/cyclic_pursuit_result_analysis.m) — includes the three original flight bags in the same folder. Some script sections reference [earlier recordings](https://github.com/kiredoo/cyclic_pursuit/tree/1ea9ef5873f255aebb098f91e9a5fcdb64cc8b63/rosbag).
- [Crazyswarm2 project files](crazyswarm2-overrides/) — files that differ from the historical upstream dependency. Their paths are relative to the Crazyswarm2 root. The [complete lab copy of Crazyswarm2](https://github.com/kiredoo/cyclic_pursuit/tree/1ea9ef5873f255aebb098f91e9a5fcdb64cc8b63/src/crazyswarm2) includes the matching dependencies.
- [Original WSL2 and Crazyradio notes](wsl2-tutorial.md).

The notebooks come from main at `fa304c3`, the flight software from `ros2_isaac` at `1ea9ef5`, and the MATLAB files from `analysis` at `f1dad02`. The ROS 2 package is the historical experiment version and can command physical hardware when launched.

## Contributions

I implemented the inter-agent control term, integrated the controller with ROS 2, tuned it for the flight area, and conducted the experiments. Sudhanshu Shankar developed the earlier beacon controller. Scott Addams and Arnau Marzabal helped with the Crazyflie hardware and OptiTrack setup.

Isaac Lin · [Robotics portfolio](https://isaaclinrobotics.dev/)
