<div align="center">

# A Low-Cost Autonomous Diffusing Gas Source Detection System with a UGV and Empirical Observability Gramian

**[Sachin Giri](https://github.com/sachingirime), Brandon LiWang, Alan Kuang, Derek Hollenbeck, YangQuan Chen**

University of California, Merced

**2025 11th International Conference on Mechanical and Electronics Engineering (ICMEE)** · pp. 228–233

[![DOI](https://img.shields.io/badge/DOI-10.1109%2FICMEE68468.2025.11749834-blue)](https://doi.org/10.1109/ICMEE68468.2025.11749834)
[![Video](https://img.shields.io/badge/Video-YouTube-FF0000?logo=youtube&logoColor=white)](https://youtu.be/9f1_wOJrBkM)
[![Simulation](https://img.shields.io/badge/Simulation-emgr--source--seeking-555)](https://github.com/sachingirime/emgr-source-seeking)

</div>

<p align="center">
  <a href="https://youtu.be/9f1_wOJrBkM"><img src="assets/field_run.gif" width="54%" alt="UGV field run"/></a>
  <img src="assets/trajectory.jpg" width="42%" alt="UGV trajectory"/>
  <br/><em>Left: the autonomous field run around the ethanol source (8× speed; click for the full video). Right: the startup circle, then the EMGR-guided waypoints, converging ~1.8 m from the true source.</em>
</p>

## Abstract

In this paper, we propose a novel implementation of a source-seeking algorithm in an unmanned ground vehicle (UGV) platform. The UGV autonomously navigates towards the diffusing source as parameters estimated by Maximum Likelihood Estimation (MLE) which is developed upon observed sensor data. The trajectory for UGV is guided by the Empirical Observability Gramian (EMGR). The UGV platform is built with a low-cost chassis, Raspberry Pi 4B companion computer, Pixhawk controller, GPS module and ceramic metal oxide gas sensor. Wifi signal with TCP/IP protocol is leveraged to maintain the wireless communication between the UGV and the Ground control station (GCS) running on MATLAB environment. The approach is validated through experiments demonstrating robust source localization under varying environmental conditions. This framework shows promise for applications in environmental monitoring and hazardous gas leak detection.

## Overview

This is the hardware follow-up to our ACC 2025 simulation study ([emgr-source-seeking](https://github.com/sachingirime/emgr-source-seeking)). There, the empirical observability Gramian (EMGR) was the best of CRLB, FIM and EMGR for guiding a mobile sensor. Here, the same MLE + EMGR loop runs in closed loop on a UGV that costs about $940.

<p align="center">
  <img src="assets/system_diagram.jpg" width="46%" alt="System block diagram"/>
  &nbsp;
  <img src="assets/ugv_platform.jpg" width="30%" alt="UGV platform"/>
</p>

- **Hardware:** a Drone Dojo rover chassis, a Raspberry Pi 4B companion computer, a Pixhawk autopilot, a u-blox NEO-7M GPS, and a Figaro TGS 2600 gas sensor read through an Arduino Uno. The test source is 1 L of 90% ethanol.
- **Communication:** the Pi talks to the Pixhawk over MAVLink (serial UART). It streams GPS position and gas readings to a MATLAB ground station over TCP/IP on WiFi, and receives the next waypoint back.
- **Algorithm:** the UGV first drives a 5 m startup circle around the area. After that, each cycle runs MLE on the source location θ, emission rate μ and diffusivity κ, accumulates the local observability Gramian at candidate points, and moves to the point with the lowest unobservability index, $\varsigma_{\min}^{-1}$. If no candidate passes the threshold, it falls back to D-optimality, $-\ln\det W$.

## Results

<p align="center">
  <img src="assets/localization_error.jpg" width="40%" alt="Localization error"/>
  &nbsp;
  <img src="assets/theta_evolution.jpg" width="44%" alt="Source estimate evolution"/>
</p>

- Localization error dropped from **5.25 m → 1.80 m** within a few EMGR waypoints.
- There was **no wind sensor**. A gust at step 2 pushed the MLE estimate about 13 m off (right plot), and EMGR's choice of informative waypoints brought it back on track.

## Code

```
gcs/                          # Ground control station (MATLAB, runs on the laptop)
├── auto_seeker.m             # TCP client: startup circle, data logging, waypoint loop
└── nextwaypoint.m            # MLE (θ, μ, κ) + EMGR next-waypoint selection
ugv/                          # Onboard (Raspberry Pi + Arduino)
├── rpi_server.py             # TCP server: Pixhawk control via DroneKit, Arduino gas readings, telemetry
└── arduino_gas_sensor/
    └── arduino_gas_sensor.ino  # Reference sketch for reading the TGS 2600 (see note below)
```

**On the UGV** (Raspberry Pi):

```bash
pip install dronekit pyserial
python3 ugv/rpi_server.py --connect /dev/serial0     # Pixhawk serial port; TCP server on port 65432
```

**On the ground station.** You need MATLAB with the [Optimization Toolbox](https://www.mathworks.com/products/optimization.html) (`fmincon`) and the [Mapping Toolbox](https://www.mathworks.com/products/mapping.html) (`geodetic2enu`). Set `raspi_ip` in `gcs/auto_seeker.m` to your Pi's IP address, then run:

```matlab
cd gcs
auto_seeker
```

`auto_seeker.m` drives the startup circle and then launches `nextwaypoint.m` in a second MATLAB session. The two exchange data through `initial_measurements.csv` and `next_points_geo.csv`, and stop once the UGV converges.

> **Note:** `rpi_server.py` expects Arduino lines in the form `raw=<int> voltage=<float>`. The included sketch is a reference for reading the TGS 2600 and prints a different format, so adjust its `Serial.print` lines to match.

## Citation

```bibtex
@inproceedings{giri2025ugv,
  title     = {A Low-Cost Autonomous Diffusing Gas Source Detection System with a {UGV} and Empirical Observability Gramian},
  author    = {Giri, Sachin and LiWang, Brandon and Kuang, Alan and Hollenbeck, Derek and Chen, YangQuan},
  booktitle = {2025 11th International Conference on Mechanical and Electronics Engineering (ICMEE)},
  pages     = {228--233},
  year      = {2025},
  publisher = {IEEE},
  doi       = {10.1109/ICMEE68468.2025.11749834}
}
```

## Acknowledgements

This work was funded in part by the [Center for Methane Emission Research and Innovation](https://methane.ucmerced.edu) through the UC Merced Climate Action Seed Funds grant. It was also partly supported by the DOE MSIPP grant "Development and testing of unmanned aerial systems for real-time methane leak detection".
