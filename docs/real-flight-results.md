# Recorded flight results

[Project overview](../README.md) · [Three-drone flight video](https://youtu.be/4xbHbPymu4Y)

The trial outcomes come from Isaac Lin’s May 2025 MURO Lab report. The plots trace the recorded ROS 2 poses in chronological order, simplified for readability. Each circle marks a starting position and each cross an endpoint.

## Two Crazyflies

Both drones entered repeated circular motion. The smallest estimated 3-D separation in the recording was 0.164 m, below the 0.5 m guideline used for these tests.

![Recorded paths of two Crazyflies during circular pursuit](figures/real-two-crazyflies.svg)

## Three Crazyflies

All three drones orbited a common region. The recording contains three pose streams over a shared interval of 104.84 seconds.

![Recorded paths of three Crazyflies during circular pursuit](figures/real-three-crazyflies.svg)

## Four Crazyflies

One drone flipped mid-flight and disrupted the formation. The trial was unsuccessful. The available evidence did not establish the cause of the flip.

![Recorded paths during the unsuccessful four-drone trial](figures/real-four-crazyflies.svg)

## Recording notes

The [flight summary (CSV)](real-flight-summary.csv) lists the common recording interval, topic counts, and estimated minimum separations for each trial. The estimates use 3-D poses interpolated to a shared 20 Hz timeline. The final column includes only samples where every drone’s recorded height exceeded 0.35 m. The planar plots show the flight paths; use the CSV for the distance measurements.
