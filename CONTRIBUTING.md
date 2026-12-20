# Contributing

Questions, bug reports and ideas are welcome in the Issues. Small changes can go straight into a pull request. For a large change, please open an issue first so that we can discuss the direction.

## What would help most

- **Real photos of the sea.** The YOLO model has only seen pictures from Gazebo. Wanted: boats, jukungs, tugs and buoys in Indonesian waters, taken from about 1 m above the water, with permission to publish them.
- **A MAVROS adapter.** The `mavros_node` here is a stand-in. A real vessel needs a translation between the messages in `jaladhi_msgs` and `mavros_msgs`, followed by a test with ArduPilot SITL. See [docs/methods.md](docs/methods.md#pixhawk).
- **Rules 18 and 19.** Vessels engaged in fishing, sailing vessels, night and fog are not handled yet.
- **The Arduino program on real hardware.** So far it has only been tested with simulated sensors on a computer.

## Testing a change

Run the unit tests after every change:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest -q ros2_ws/src/jaladhi_control analysis
```

If the change affects the avoidance, the tracker or the physics of the vessel, compare the random encounters as well. The seeds are fixed, so you can compare the results before and after case by case:

```bash
python3 evaluation/monte_carlo.py --n 100 --start 4000 --name check
```

This writes `evaluation/results/check.json`, which you can compare with the first 100 cases in `evaluation/results/random.json`. Put the results in the pull request: collisions, safe distances and broken rules.

Finally, run one scenario in Gazebo, for example `python3 evaluation/run_scenario.py crossing_right`.

## Code style

- Everything in the repository is in English: code, comments, documents and the web panel.
- Python lines have at most 99 characters, and `flake8` gives no warnings.
- Datasheet values have a source in [docs/hardware.md](docs/hardware.md). Estimates are marked (k).
- `cad/export_gazebo.py` makes the 3D shapes in `ros2_ws/src/jaladhi_gazebo/models`. Change the CAD model, not the `.obj` files.
