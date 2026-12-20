# Introduction video

[jaladhi_story.mp4](jaladhi_story.mp4) is 45.5 seconds long, 1080 × 1920 at 30 fps, with music. About 70 % of it is footage from Gazebo; the rest are charts made from data.

## Scenes and sources

| Second | Picture | Content and source |
|---|---|---|
| 0–3 | Gazebo, `survey` run | A vessel without a crew that looks for wind |
| 3–5.5 | chart | Global temperature 1880–2025; the eleven warmest years are the last eleven: [NASA GISTEMP v4](https://data.giss.nasa.gov/gistemp/graphs_v4/graph_data/Global_Mean_Estimates_based_on_Land_and_Ocean_Data/graph.txt), [WMO 2026](https://wmo.int/node/38416) |
| 5.5–7.5 | chart | 76.7 % of greenhouse gas emissions come from energy, shown as 77 %: [WRI Climate Watch 2026](https://www.wri.org/insights/4-charts-explain-greenhouse-gas-emissions-countries-and-sectors) |
| 7.5–9.5 | Gazebo | Wind turbines at sea |
| 9.5–12 | chart | 0.15 GW installed (Sidrap 75 MW, Jeneponto 72 MW) out of a potential of 155 GW, so 1 dot in 1,000: [ESDM 2024](https://www.esdm.go.id/id/media-center/arsip-berita/hingga-2030-pemerintah-bidik-tambahan-kapasitas-terpasang-pltb-5-gw-), [National Energy Council via ANTARA 2026](https://www.antaranews.com/berita/5838435/anggota-den-maksimalkan-pemanfaatan-potensi-ebt-3688-giga-watt), [Sidrap](https://www.esdm.go.id/id/berita-unit/direktorat-jenderal-ebtke/pltb-sidrap-pembangkit-listrik-angin-terbesar-di-indonesia), [Jeneponto](https://esdm.go.id/id/media-center/arsip-berita/pltb-tolo-sukses-beroperasi-komersial-tahap-ii-siap-dikembangkan) (all in Indonesian) |
| 12–15 | chart | Only 0.69 % of Indonesia's land has wind of 5.8 m/s or more (yearly mean at 100 m), so 7 dots in 1,000: [Global Wind Atlas 4](https://globalwindatlas.info/en/area/Indonesia); the limit of 5.8 m/s is from the [EIA](https://www.eia.gov/energyexplained/wind/where-wind-power-is-harnessed.php) |
| 15–18.5 | Gazebo | Wind of 6 m/s carries only 63 % of the power of wind of 7 m/s, because the power is ½ρv³ |
| 18.5–23.5 | Gazebo, `survey` run | One wind measurement mast at sea costs about 10 million euros: [Carbon Trust](https://www.carbontrust.com/news/2017/05/carbon-trust-drives-industry-acceptance-of-new-floating-lidar-systems/) |
| 23.5–28.5 | Gazebo, `crossing_left_yields` run, then a section through the sea | A sample point in the Madura Strait (113.25° E, 7.65° S), where the vessel is during the tests: mean wind 5.2 m/s at 10 m, most often from the south, from Global Wind Atlas 4; depth 37 m from GEBCO 2020 |
| 28.5–31.5 | Gazebo from Jaladhi's front camera, `crossing_right` run, 2.2 times faster | The box is the output of the trained YOLOv8n on these pictures (it found the boat in 102 of 102 pictures); the distance comes from the tracker during the test |
| 31.5–34.5 | Gazebo, `paper` run | The camera tracks the boat at 48–50 m, the LiDAR a buoy at 7–8 m; the LiDAR range of 12 m is from the RPLIDAR A2M12 datasheet |
| 34.5–39.5 | Gazebo, `crossing_right` run, 10.5 times faster | Without a turn the two vessels would meet at the cross. Jaladhi turns right (COLREG Rule 15) and passes 18 m behind the boat |
| 39.5–42 | chart | 400 random encounters: 337 collisions without avoidance, 0 with it: [random.json](../evaluation/results/random.json), [random_no_avoidance.json](../evaluation/results/random_no_avoidance.json) |
| 42–45.5 | Gazebo, `survey` run | Ending |

The Global Wind Atlas values were read on 24 December 2026 and are stored in [data/gwa.json](data/gwa.json).

**Where the 0.69 % comes from.** For each area, the website gives the mean wind of the windiest 2, 4, 6 % of the land and so on. The share of the land was calculated from the curves of the 38 provinces. Together they match the curve for the whole of Indonesia (largest difference 0.018 m/s). The seven dots on the map are in the right provinces, but their exact places inside the provinces are only approximate.

## The Gazebo footage

The movements of the vessel, the boats and the buoys are the ones recorded in the tests (`evaluation/results/gazebo_*.npz`). They are played again in Gazebo with the sea and the sky of the simulation and filmed with a separate camera. Roll and pitch are calculated again from the same waves.

Added only for the video: wakes, foam, reflections of the hulls, evening colours, wind turbines and the measurement mast. The turbines have the size of the NREL 5 MW reference turbine, with a rotor of 126 m. None of this was part of the tests.

## Credits

Data from the Global Wind Atlas may be reused if the source is named ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)). The video shows the credit on screen. The [terms of use](https://globalwindatlas.info/en/about/TermsOfUse) also ask for these two texts, for example in the description of an upload or on a website:

> Data obtained from the Global Wind Atlas version 4.0, a free, web-based application developed, owned and operated by the Technical University of Denmark (DTU). The Global Wind Atlas version 4.0 is released in partnership with the World Bank Group, utilizing data provided by Vortex, using funding provided by the Energy Sector Management Assistance Program (ESMAP). For additional information: https://globalwindatlas.info

> Neil N. Davis, Jake Badger, Andrea N. Hahmann, Brian O. Hansen, Niels G. Mortensen, Mark Kelly, Xiaoli G. Larsén, Bjarke T. Olsen, Rogier Floors, Gil Lizcano, Pau Casso, Oriol Lacave, Albert Bosch, Ides Bauwens, Oliver James Knight, Albertine Potter van Loon, Rachel Fox, Tigran Parvanyan, Søren Bo Krohn Hansen, Duncan Heathfield, Marko Onninen, Ray Drummond; The Global Wind Atlas: A high-resolution dataset of climatologies and associated web-based application; Bulletin of the American Meteorological Society, Volume 104: Issue 8, Pages E1507-E1525, August 2023, DOI: https://doi.org/10.1175/BAMS-D-21-0075.1

The music is calculated by `sound.py` and contains no recordings of other people.

## Notes

- All pictures of the vessel are simulated, and it has never been built. Every scene with footage says "Simulation (Gazebo)".
- Jaladhi measures the wind about 1 m above the water, while turbines use the wind at 100 m. The vessel helps to choose places first; it does not replace a measurement mast or a floating LiDAR.
- The wind and the depth at the sample point come from the Global Wind Atlas and GEBCO models, not from measurements by Jaladhi.

## Rebuilding

Besides the ROS 2 workspace, you need `python3-cairo`, `python3-gi`, `gir1.2-pango-1.0` and the Open Sans font (`fonts-open-sans`).

The Gazebo footage is too large for the repository. Record it first, which takes about two minutes:

```bash
source ros2_ws/install/setup.bash
cmake -S video/gazebo -B video/gazebo/build
cmake --build video/gazebo/build
python3 video/gazebo/make_models.py
python3 video/gazebo/shots.py
python3 video/gazebo/detect.py
```

Then make the sound and the video, about one minute:

```bash
python3 video/sound.py
python3 video/render.py
```

To change the text, edit `scenes.py` and run `render.py` again. The animation in the main README comes from the shot `avoiding`.

| File | Contents |
|---|---|
| `scenes.py` | every scene and its timing; all text is here |
| `drawing.py` | shapes, movement and lettering |
| `sound.py` | music, sea and sounds, calculated from the same data |
| `render.py` | puts pictures and sound together into an MP4 |
| `data.json`, `data/` | data for the charts |
| `gazebo/shots.py` | the nine shots: movement of the vessels, camera and light |
| `gazebo/water.py` | wakes, foam and reflections |
| `gazebo/detect.py` | YOLOv8n on the shot from the front camera |
| `gazebo/make_models.py` | the turbine and the measurement mast |
| `gazebo/film_world.py`, `recorder.py`, `film_system.cpp`, `projection.py` | build the Gazebo world and record it |
| `recordings/` | the recorded footage with the positions of camera and vessels in each picture (not in the repository) |
