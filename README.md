# Lawn Mower CCPP

[![CI](https://github.com/muthanii/lawn_mower_ccpp/actions/workflows/ci.yml/badge.svg)](https://github.com/muthanii/lawn_mower_ccpp/actions/workflows/ci.yml) [![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.23554288.svg)](https://doi.org/10.5281/zenodo.23554288)


Intelligent complete coverage path planning (CCPP) for an autonomous 4WD skid-steer lawn mower robot, using soft computing techniques.

The planner splits the lawn into boustrophedon cells and plans their order by the battery energy of a skid-steer model: it chooses the decomposition direction by energy and orders the cells with a genetic algorithm, with particle swarm optimization as a variant. It is compared with a re-implementation of Xie et al. (2024). A fuzzy path tracker and models of the robot's electronics make the faculty's radio-controlled mower drive itself in Gazebo.

## Get started

The project runs in a dev container, on GitHub Codespaces or on your computer (Windows 11, WSL2, Docker and an NVIDIA GPU).

[![Open in GitHub Codespaces](https://github.com/codespaces/badge.svg)](https://codespaces.new/muthanii/lawn_mower_ccpp?quickstart=1&devcontainer_path=.devcontainer%2Fcodespaces%2Fdevcontainer.json)

In the container, build the packages from the workspace root:

```bash
colcon build --symlink-install
source install/setup.bash
```

[`docs/setup.md`](docs/setup.md) has the full setup, GitHub sign-in, container settings and troubleshooting.

## Robot

All robot parameters live in one config file, `src/lawn_mower_robot/config/robot/<robot>.yaml`. The planner, energy model, controller and Gazebo launch read it, so you select a robot with a launch argument, for example `robot:=pioneer3at`. The Pioneer 3-AT is a placeholder until the faculty robot is measured. `faculty_robot_estimate` has the size of the faculty robot, with estimates for the values that are not measured. See [`src/lawn_mower_robot/README.md`](src/lawn_mower_robot/README.md).

## Planning

`src/lawn_mower_planning` plans the coverage path: BCD cells, lanes, A* transitions and the transition table that all cell-ordering methods share. It has our method (the decomposition direction chosen by energy, and the energy-ordering GA and PSO), the Xie et al. (2024) HGACO baseline and the experiment runner. See [`src/lawn_mower_planning/README.md`](src/lawn_mower_planning/README.md).

## Autonomy and simulation

The faculty robot is driven by radio control. Two packages make it autonomous in simulation:

- `src/lawn_mower_electronics` models the electronics: the radio receiver, the controller that the retrofit adds, the motor driver, the blade, the battery monitor, the IMU and the bumper. There is no GNSS receiver for now: the simulation takes the robot's pose from Gazebo. See [`src/lawn_mower_electronics/README.md`](src/lawn_mower_electronics/README.md).
- `src/lawn_mower_navigation` has the fuzzy path tracker, the coverage mission and the Gazebo launch. See [`src/lawn_mower_navigation/README.md`](src/lawn_mower_navigation/README.md).

Mow the demo lawn in Gazebo:

```bash
ros2 launch lawn_mower_navigation coverage_sim.launch.py
```

Screenshots of the simulation and the results of those runs are in [`docs/simulation.md`](docs/simulation.md).

## Paper

The journal paper is in `paper/`, for *Biomimetic Intelligence and Robotics*. It is posted as a preprint on Preprints.org:

> Alsaadi, M., & Majeed, A. I. (2026). Intelligent complete coverage path planning for an autonomous lawn mower robot using soft computing techniques. *Preprints*. https://doi.org/10.20944/preprints202612.0499.v1

Build the PDF from the workspace root with `latexmk -pdf paper/main.tex`. [`docs/paper.md`](docs/paper.md) describes the folders, the build and the references.

The MSc thesis is drafted in `thesis/`. Build it with `latexmk -xelatex thesis/main.tex`; [`thesis/README.md`](thesis/README.md) describes it.

## Documentation

More in [`docs/`](docs/README.md): [setup](docs/setup.md), [paper](docs/paper.md) and [simulation screenshots](docs/simulation.md).

## Commits and releases

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

[MIT](LICENSE)
