# Self-Driving Car Simulation using CARLA and YOLOv4-tiny

## Overview
The **Self-Driving Car Simulation** is an autonomous driving research project built using **CARLA**, the open-source urban driving simulator.  
The simulation demonstrates driving behaviors for an ego vehicle, sensor data collection, and AI-controlled traffic in realistic 3D environments.


## Features
- **Ego Vehicle Control** – Manual and autonomous control of a simulated vehicle.
- **Sensor Suite** – Includes camera, LiDAR, depth, and semantic-segmentation sensors.
- **Traffic and Pedestrian Simulation** – Realistic NPC vehicles and walkers controlled via CARLA’s Traffic Manager.
- **Scenario Management** – Launch MAPS, spawn vehicles, configure weather, and control simulation dynamics programmatically.
- **Data Collection** – Record sensor streams (e.g. RGB, depth, semantic segmentation) for ML training and analysis.


## Technologies Used
- **CARLA Simulator** – Open-source driving simulator built on Unreal Engine  
- **Python API** – Client scripts for controlling vehicles, sensors, and simulation logic 
- **Scenario Runner / Traffic Manager** – For generating realistic urban traffic scenarios
  
### Prerequisites
- Ubuntu 22.04 or Windows 11 with a modern GPU 
- CARLA Simulator (compatible version 0.9.x or UE5-based build)
- Python 3.x (with supporting CARLA Python API)

### Installation & Setup

1. **Clone this repository**:
   ```bash
   git clone https://github.com/yourusername/carla-self-driving-simulation.git
   cd carla-self-driving-simulation
2. **Download and install CARLA**
You can either use the prebuilt version or build it from source by following the CARLA documentation.
Install CARLA’s Python API:

  ```bash
  pip install carla


