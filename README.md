# CiberRato Robot Agents

Python agents that drive a simulated robot through unknown mazes: control, mapping, planning and localization.

![Python](https://img.shields.io/badge/Python-agents-3776AB?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-013243?logo=numpy&logoColor=white)
![Qt](https://img.shields.io/badge/Simulator-C%2B%2B%20%2F%20Qt%205-41CD52?logo=qt&logoColor=white)

## About

These agents were built for the Mobile and Intelligent Robotics course at the University of Aveiro (RMI 2024/25).
They run in the CiberRato simulator. The team finished **1st overall** in the course competition: first in three of
the four challenges and second in the other.

This repository is a fork of the simulator. The agents live in `agent/`.

## Screenshots

Recorded headless in the course's 2024/25 labs.

![Challenge 1 at the end of the run](docs/c1-control.png)

<sub>Challenge 1 at the end of the run: 2,580 points with 2 collisions.</sub>

![Challenge 3 exploring the maze](docs/c3-planning.png)

<sub>Challenge 3, exploring the maze to find the target spots.</sub>

![Challenge 4 after exploring the maze](docs/c4-localization.png)

<sub>Challenge 4, after exploring the whole maze without GPS and without a collision.</sub>

## Features

- Wall-following control with two PD controllers on the infrared sensors.
- Maze mapping cell by cell, with BFS to the nearest unexplored area.
- Shortest closed route through the target spots, computed with BFS.
- Localization without GPS: dead reckoning, a Kalman filter on the compass and wall recalibration.

## How it works

```mermaid
flowchart LR
    A[Agent in Python] -- "commands, UDP 6000" --> S[Simulator]
    S -- sensor readings --> A
    S --> V[Viewer]
    A --> M[.map file]
    A --> P[.path file]
```

| Challenge | Task | Approach | Output |
|---|---|---|---|
| C1. Control | lap an unknown circuit fast, without touching the walls | Two PD controllers on the infrared sensors: one sets the speed from the front sensor, the other steers from the left and right ones. Thresholds on the same readings detect intersections. | none |
| C2. Mapping | explore an unknown maze and record it | Moves cell by cell with GPS and compass, records the walls and heads for the next unvisited neighbour. When boxed in, BFS finds the nearest known cell with unexplored neighbours. | `<outfile>.map` |
| C3. Planning | find the target spots and the shortest closed route through them | Explores like C2 and finds two targets with the ground sensor. BFS computes the route start, target 1, target 2, start. Exploration stops once the route through known cells is as short as the best possible one. | `<outfile>.path` |
| C4. Localization, mapping and planning | the same without GPS, with noisy sensors | Dead reckoning from the motor commands, a Kalman filter on the compass, and a recalibration against a wall every 30 cells. A planner picks the cheapest tour through the beacons. | both |

## Getting started

### Prerequisites

- gcc, CMake and Qt 5 to build the simulator
- Python 3 for the agents

### Build the simulator

```bash
sudo apt-get install build-essential cmake qtmultimedia5-dev
mkdir build && cd build
cmake ..
make
```

### Run a challenge

Start the simulator and viewer, then the agent in a second terminal:

```bash
pip install -r requirements.txt      # from the repository root
./startC2                            # simulator and viewer (startC1 to startC4)
cd agent/C2
python3 main.py --outfile maze       # options: --host --pos --robname --map --outfile
```

For challenge 4, `run.sh` runs the agent from a `venv/` (create it with `build.sh`) and copies the `.map` and
`.path` files to the repository root.

> [!NOTE]
> `agent/C4/robot.py` ships with `DEBUG = True`, a tuning mode that logs extra data and can fail at start.
> Set it to `False` for a normal run.

The challenge descriptions and the final presentation are in `challenge/`.

## The simulator

CiberRato simulates robots moving through a labyrinth. The MicroRato competition, held every year at the University
of Aveiro, uses it for its Explorer league.

| Directory | Contents |
|---|---|
| `simulator/` | simulator source |
| `Viewer/` | visualizer source |
| `logplayer/` | log player source |
| `GUISample/`, `robsample/`, `jClient/`, `pClient/` | sample agents in C++, C, Java and Python |
| `Labs/` | labyrinths from past competitions, including `rmi-2425` |

Simulator by Nuno Lau, Artur C. Pereira, Andreia Melo, Antonio Neves, Joao Figueiredo, Miguel Rodrigues and Eurico
Pedrosa. Copyright (C) 2001-2024 Universidade de Aveiro.
