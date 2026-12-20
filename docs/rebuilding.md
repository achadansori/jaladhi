# Rebuilding from scratch

Each step uses the results of the step before it. All results are already in the repository, so start with the part that you change. If only the software changes, step 4 is enough.

Run all commands from the main folder of the repository.

## 1. 3D models

This needs FreeCAD (tried with version 26.3). The dimensions of the vessel are at the top of [cad/jaladhi.py](../cad/jaladhi.py).

```bash
cad/run_cad.sh jaladhi.py          # Jaladhi, its mass and its centre of gravity
cad/run_cad.sh vessels.py          # fishing boat, jukung, tug, buoys, platform
cad/run_cad.sh export_gazebo.py    # shapes and SDF files for Gazebo
```

If the FreeCAD command on your computer is not `freecad`, set the variable `FREECAD`, for example `FREECAD=/opt/FreeCAD.AppImage cad/run_cad.sh jaladhi.py`.

You can ignore the message `No valid GL context found!` from FreeCAD. Each script writes its output to `cad/*.log`.

The vessel can also be changed by hand: open `cad/jaladhi.FCStd` in FreeCAD, save it, and run only `export_gazebo.py`.

## 2. Design study

```bash
python3 analysis/make_tables.py      # tables for the physics in Gazebo
python3 analysis/design_study.py     # stability, speed, motion in waves, frame
python3 analysis/plot_study.py       # charts in docs/images
```

## 3. Detection

Make the dataset and the notebook (run `source ros2_ws/install/setup.bash` first):

```bash
python3 vision/make_dataset.py
python3 vision/make_notebook.py
```

Open `vision/train_yolov8n_colab.ipynb` in Google Colab with a T4 GPU, upload the contents of `vision/upload/`, and run all cells. Put the resulting `.pt` and `.onnx` files in `vision/model/`, then prepare and measure them:

```bash
python3 vision/prepare_onnx.py               # ONNX file that OpenCV 4.6 can read
python3 vision/measure_detection.py          # precision, recall and chance of detection
python3 evaluation/camera_calibration.py     # errors of bearing and distance in Gazebo
```

## 4. Tests

Run `source ros2_ws/install/setup.bash` first. The numbers go to `evaluation/results/`, the charts to `docs/images/` and the videos to `docs/videos/`.

| Command | What it does |
|---|---|
| `python3 -m pytest -q ros2_ws/src/jaladhi_control analysis` | unit tests |
| `python3 arduino/test/run_test.py` | Arduino program with simulated sensors |
| `python3 evaluation/run_scenario.py crossing_right` | one scenario in Gazebo, 3–4 minutes |
| `python3 evaluation/run_scenario.py survey --film` | a scenario with recording |
| `python3 evaluation/make_video.py survey --speed 4` | its video |
| `python3 evaluation/monte_carlo.py --n 400 --start 4000 --name random` | random encounters |
| `python3 evaluation/camera_count.py --n 96 --start 4000` | comparison of the number of cameras |
| `python3 evaluation/plot_results.py` | charts of all results |

Options of `monte_carlo.py`: `--no-avoidance` switches the avoidance off, `--turning` makes the other vessels turn on the way, and `--survey` runs full surveys.

The random tests use fixed seeds (`--start`), so you can compare the results case by case before and after a change.

## 5. Video

See [video/README.md](../video/README.md#rebuilding).
