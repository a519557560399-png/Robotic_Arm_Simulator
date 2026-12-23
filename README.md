

# Interactive Two-Link Robotic Arm Kinematics Simulator

I built this project to understand how a robotic arm moves and how mathematics is used to control its position.

The project simulates a two-link planar robotic arm using Python. It allows users to change joint angles, observe the arm's movement in real time and calculate the position of its end-effector.

I also implemented inverse kinematics, which allows the arm to move towards a selected target position instead of manually adjusting the joints.

## Project Preview

![Two-Link Robotic Arm Simulator](images/robotic_arm_simulator.png)

## What can it do?

- **Move the robotic arm:** Control both joints using interactive sliders.
- **Calculate its position:** Use forward kinematics to find the end-effector coordinates.
- **Reach a target:** Use inverse kinematics to calculate the required joint angles.
- **Explore different configurations:** Switch between elbow-up and elbow-down positions.
- **Check reachability:** Identify whether a target lies within the arm's working range.
- **Visualise the workspace:** Display the minimum and maximum reach of the robotic arm.
- **Track movement:** Watch the end-effector leave a trajectory as the arm moves.
- **Save movement data:** Export the recorded trajectory as a CSV file.
- **Reset or clear:** Return the arm to its initial position or clear its movement trail independently.

## Tools and Technologies

- Python – Main programming language
- NumPy – Mathematical calculations and trigonometry
- Matplotlib – Robotic arm visualisation
- Matplotlib Widgets – Interactive sliders, buttons and input controls
- CSV – Saving end-effector trajectory data

## A little about the mathematics

The simulated arm has two links:

| Parameter             |   Value |
| --------------------- | ------: |
| First link length     | 5 units |
| Second link length    | 4 units |
| Maximum reach         | 9 units |
| Minimum reach         |  1 unit |
| Initial Joint 1 angle |     45° |
| Initial Joint 2 angle |     30° |

Forward kinematics calculates the end-effector position using the joint angles.

Inverse kinematics works in the opposite direction: it takes a target X–Y position and calculates the joint angles required to reach it.

The simulator also checks whether the requested target is physically reachable within the arm's workspace.

## How to run the project

Make sure Python is installed on your system.

Install the required libraries:

```bash
pip install numpy matplotlib
```

Clone this repository:

```bash
git clone YOUR_GITHUB_REPOSITORY_URL
```

Navigate to the project folder:

```bash
cd Robotic_Arm_Simulator
```

Run the application:

```bash
python main.py
```

## What I learned from building this

Working on this project helped me understand the practical relationship between mathematics and robotics.

Some of the things I explored while developing it include:

- Implementing forward and inverse kinematics.
- Working with joint angles and coordinate transformations.
- Understanding the reachable workspace of a robotic manipulator.
- Handling invalid inputs and unreachable target positions.
- Building an interactive simulation using Python.
- Recording and exporting movement data for further analysis.

## Project Status

The software simulation is completed and its interactive features have been tested.

This is currently a software-based robotic arm simulator, not a physical robotic arm. Hardware implementation is outside the scope of this version.

## Done By

**Adarsh**

Electronics and Instrumentation Engineering
M. S. Ramaiah Institute of Technology, Bengaluru

