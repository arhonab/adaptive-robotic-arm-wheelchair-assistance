# Adaptive Robotic Arm System for Wheelchair Assistance in Autonomous Vehicles

A Webots robotics simulation and control prototype designed to assist individuals with upper-body motor disabilities in independently folding, stowing, and deploying a wheelchair when boarding or exiting personal vehicles.

> **Recognition & Publications:**
> - Co-authored **IEEE Conference Publication**
> - **Bronze Medallion** — Waterloo-Wellington Science & Engineering Fair (2023)
> - Guided by Prof. Sandip Ray (Department of Electrical and Computer Engineering, University of Florida)


![Webots Simulation Demo](assets/simulation_demo.png)


## System Overview
1. **Vehicle Mounting & Hardware Layout:** A 7-DOF articulated robotic arm (`IprHd6m90`) positioned between the vehicle entry/trunk zone and wheelchair, equipped with gripper pressure sensors, proximity/distance sensors, and a 4-mode push-button control interface.
2. **4-Stage Operating Workflow:**
   - **Mode 1:** Detect and securely grip the wheelchair prior to boarding.
   - **Mode 2:** Fold the wheelchair and stow it inside the vehicle trunk.
   - **Mode 3:** Retrieve and unfold the wheelchair upon arrival at the destination.
   - **Mode 4:** Release grip and return the arm to its resting position.

3. **Simulation World & Controller:**
   - `worlds/wheelchair_assistance.wbt` — Full R2023b Webots environment featuring the custom wheelchair assembly, `IprHd6m90` manipulator, and vehicle model.
   - `controllers/mobility_ipr/mobility_ipr.py` — Closed-loop Python controller managing joint kinematics, gripper distance sensors, and target pick-and-stow sequences.


## Repository Structure
- `worlds/wheelchair_assistance.wbt` — Main Webots simulation world file.
- `protos/IprHd6m90.proto` — Custom 7-DOF robotic arm prototype definition.
- `controllers/mobility_ipr/mobility_ipr.py` — Python robot controller script.
- `docs/research_poster.pdf` — Technical research poster covering methodology, safety analysis, limitations, and references.
- `assets/simulation_demo.png` — Webots 3D simulation preview.


## Running the Simulation
1. Install [Webots](https://cyberbotics.com) (R2023b or newer) and Python 3.8+.
2. Clone this repository and open `worlds/wheelchair_assistance.wbt` in Webots.
3. Press **Play** on the Webots simulation toolbar.
