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

## Contributions

I implemented the inter-agent control term, integrated the controller with ROS 2, tuned it for the flight area, and conducted the experiments. Sudhanshu Shankar developed the earlier beacon controller. Scott Addams and Arnau Marzabal helped with the Crazyflie hardware and OptiTrack setup.

Isaac Lin · [Robotics portfolio](https://isaaclinrobotics.dev/)
