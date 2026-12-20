# Jaladhi

Jaladhi adalah kapal permukaan tanpa awak (ASV) untuk survei lepas pantai yang menghindari kapal lain menurut aturan COLREG. Repositori ini berisi model 3D kapalnya di FreeCAD, programnya di ROS 2, dan simulasinya di Gazebo, dengan laut, cuaca, dan perahu seperti di perairan Indonesia.

![Jaladhi memberi jalan kepada perahu yang memotong dari kanan](docs/gambar/menghindar.gif)

*Perahu memotong dari kanan. Menurut Aturan 15 Jaladhi yang memberi jalan, jadi ia belok ke kanan dan lewat di buritan perahu.*

Proyek ini membangun ulang [tugas akhir Jaladhi](https://achadansori.com/projects/jaladhi/) di Politeknik Elektronika Negeri Surabaya, penerus [Jalavahana](https://achadansori.com/projects/jalavahana/). Kapal yang pertama panjangnya 90 cm dan sudah diuji di laut dekat Gili Ketapang ([paper](paper/jaladhi-ieee-paper.pdf)). Versi ini lebih besar dan juga menghindari kapal yang bergerak, tetapi **belum pernah dibuat. Semua hasil di sini berasal dari simulasi.**

**In English:** Jaladhi is an autonomous survey catamaran that keeps clear of other vessels by the COLREG rules, using five cameras (YOLOv8n) and a 2D LiDAR. This repository holds the FreeCAD model, the ROS 2 Jazzy nodes, the Gazebo Harmonic simulation and the test results. This version has only been simulated, not built. The documentation is in Indonesian, the code comments are in English.

## Kapalnya

![Model Jaladhi di FreeCAD](cad/png/jaladhi.png)

| | |
|---|---|
| Lambung | katamaran 180 × 93 cm, 40 kg |
| Penggerak | 4 thruster T200 bersudut 45°, kecepatan sampai 2,2 m/s |
| Penginderaan | 5 kamera C920 melingkar, LiDAR RPLIDAR A2M12, GPS RTK HERE3 |
| Pengendali | Jetson Nano, Pixhawk 2.4.8, ATmega2560 |
| Alat survei | echosounder Ping2, sensor kecepatan dan arah angin |

Angka dari datasheet, pengkabelan, dan sumbernya ada di [docs/perangkat.md](docs/perangkat.md).

## Menjalankan simulasi

Yang diperlukan adalah Ubuntu 24.04 dengan [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Paket lainnya, termasuk Gazebo Harmonic:

```bash
sudo apt install build-essential git ffmpeg libeigen3-dev python3-colcon-common-extensions python3-flask python3-matplotlib python3-opencv python3-pil python3-pytest python3-scipy ros-jazzy-joy ros-jazzy-ros-base ros-jazzy-ros-gz
```

Unduh repositorinya (sekitar 110 MB) dan bangun:

```bash
git clone https://github.com/achadansori/jaladhi.git
cd jaladhi/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Lalu jalankan salah satu skenario:

```bash
source install/setup.bash
ros2 launch jaladhi_gazebo simulasi.launch.py skenario:=silang_kanan
```

Buka http://localhost:8080 dan tekan **Muat rute skenario**, **Kirim waypoint**, **Nyalakan motor**, lalu **Otomatis**. Untuk mengemudi sendiri, pilih **Manual** dan pakai tombol panah.

![Panel web](docs/gambar/panel_web.jpg)

*Panel web saat Jaladhi memberi jalan kepada perahu dari kanan. Garis oranye adalah rencana jalannya.*

| Skenario | Isi |
|---|---|
| `berhadapan` | Aturan 14, perahu datang dari depan |
| `silang_kanan` | Aturan 15, perahu memotong dari kanan |
| `silang_kiri_patuh` | Aturan 17, perahu dari kiri memberi jalan |
| `silang_kiri_bandel` | Aturan 17b, perahu dari kiri tidak memberi jalan |
| `menyusul` | Aturan 13, menyusul jukung yang pelan |
| `disusul` | Aturan 13 dan 17, disusul kapal tunda |
| `survei` | survei bolak-balik dekat anjungan dengan lalu lintas ramai |
| `paper` | lintasan Tabel IV di paper, diperbesar 4 kali: pelampung dan perahu diam |

Pilihan lain: `laut:=jawa` mengganti keadaan laut, `hindar:=false` mematikan penghindaran, dan `gui:=false` menjalankan simulasi tanpa jendela Gazebo. Daftar lengkapnya muncul dengan `ros2 launch jaladhi_gazebo simulasi.launch.py --show-args`.

Di laptop dengan Ryzen 7 7730U dan tanpa GPU terpisah, simulasi tanpa jendela Gazebo berjalan 0,6 sampai 0,9 kali waktu nyata.

## Hasil

| Uji | Hasil |
|---|---|
| 8 skenario di Gazebo dengan program lengkap | semua selesai tanpa pelanggaran aturan, jarak terdekat ke kapal yang bergerak 13,3 m |
| 400 pertemuan acak yang diarahkan bertabrakan | 0 tabrakan; dengan penghindaran dimatikan 337 |
| 200 pertemuan dengan kapal yang berbelok di tengah jalan | 1 tabrakan |
| 120 survei penuh dengan 2 sampai 4 kapal lewat | 0 tabrakan, semua selesai |
| YOLOv8n pada 72 gambar simulasi yang tidak ikut dilatih | mAP50 0,886 |

Rincian dan grafiknya ada di [docs/hasil-uji.md](docs/hasil-uji.md). Cara kerja tiap bagian dijelaskan di [docs/metode.md](docs/metode.md).

Video skenario: [survei](docs/film/survei.mp4), [memotong dari kanan](docs/film/silang_kanan.mp4), [dari kiri tidak memberi jalan](docs/film/silang_kiri_bandel.mp4), [berhadapan](docs/film/berhadapan.mp4). Ada juga [video pengenalan 45 detik](video/jaladhi_story.mp4).

## Isi repositori

| Folder | Isi |
|---|---|
| [cad/](cad) | model FreeCAD Jaladhi dan kapal halangan, dibuat dengan skrip Python |
| [analysis/](analysis) | studi desain: stabilitas, hambatan, gerak di ombak, kekuatan rangka |
| [ros2_ws/](ros2_ws) | paket ROS 2: `jaladhi_control` (program kapal), `jaladhi_gazebo` (simulasi), `jaladhi_msgs` |
| [arduino/](arduino) | program ATmega2560 untuk sensor angin dan kedalaman |
| [vision/](vision) | dataset, notebook Google Colab, dan model YOLOv8n |
| [uji/](uji) | skenario Gazebo, pertemuan acak, kalibrasi kamera, dan hasilnya |
| [video/](video) | video pengenalan dan daftar sumber datanya |
| [docs/](docs) | [metode](docs/metode.md), [perangkat](docs/perangkat.md), [hasil uji](docs/hasil-uji.md), [cara membuat ulang](docs/membuat-ulang.md) |
| [paper/](paper) | paper tentang kapal yang pertama |

## Batasan

- **Belum pernah di laut.** Sebelum dipakai di kapal asli, model YOLO harus dilatih lagi dengan foto asli.
- **Kapal yang berbelok dari dekat ke arah Jaladhi** tidak selalu bisa dihindari.
- **Hanya siang hari dan cuaca terang.** Lampu navigasi, kabut (Aturan 19), kapal yang sedang menangkap ikan, dan kapal layar (Aturan 18) belum ditangani.
- **Pixhawk di simulasi adalah tiruan**, bukan ArduPilot. Kapal asli memerlukan MAVROS dan adaptor kecil.
- **Panel web tidak memakai kata sandi.** Bawaannya hanya bisa dibuka dari komputer yang sama.

Daftar lengkapnya ada di [docs/hasil-uji.md](docs/hasil-uji.md#batasan).

## Ikut mengembangkan

Bantuan yang paling diperlukan: foto perahu Indonesia di laut untuk melatih ulang YOLO, dan adaptor MAVROS supaya programnya bisa dicoba dengan ArduPilot. Cara menguji perubahan dan daftar pekerjaan lain ada di [CONTRIBUTING.md](CONTRIBUTING.md).

## Mengutip

Bila memakai proyek ini dalam tulisan ilmiah, sebutkan papernya:

> M. A. Ansori, A. Irwansyah, N. Tamami, dan A. Darmawan, "Unmanned Autonomous Surface Vehicle with LiDAR and Vision Based Collision Avoidance for Offshore Renewable Energy Exploration", Politeknik Elektronika Negeri Surabaya.

## Lisensi dan sumber data

Kode, model 3D, dan dokumen di repositori ini berlisensi [MIT](LICENSE), kecuali yang berikut:

- **Model deteksi** (`.pt` dan `.onnx`) dilatih dengan [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) dan mengikuti lisensinya, AGPL-3.0. Perhatikan ini bila proyeknya akan dijual atau kodenya ditutup.
- **Paper**: hak ciptanya pada para penulis.
- **Ombak dan angin di simulasi** (`analysis/data`): [Open-Meteo](https://open-meteo.com/), CC BY 4.0.
- **Angin di video** (`video/data/gwa.json`): [Global Wind Atlas 4](https://globalwindatlas.info/), CC BY 4.0. Kreditnya ada di [video/README.md](video/README.md#kredit).
- **Garis pantai di peta panel** (`pesisir.json`): © kontributor [OpenStreetMap](https://www.openstreetmap.org/copyright), ODbL.
- **Kedalaman laut** (`video/data/gebco_*.npz`): GEBCO Compilation Group (2020), GEBCO 2020 Grid.

Metode penghindarannya mengikuti [Johansen, Cristofaro, dan Perez (2016)](https://torarnj.folk.ntnu.no/colregs_cams.pdf). Ukuran perahu halangan diambil dari [tugas akhir ITS tentang perahu Gili Ketapang](https://repository.its.ac.id/81199/1/04411640000010-Undergraduate_Thesis.pdf).
