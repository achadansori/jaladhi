# Membuat ulang dari awal

Tiap langkah memakai hasil langkah sebelumnya. Semua hasilnya sudah ada di repositori, jadi mulailah dari bagian yang diubah. Bila hanya programnya yang berubah, cukup langkah 4.

Semua perintah dijalankan dari folder utama repositori.

## 1. Model 3D

Perlu FreeCAD (dicoba dengan versi 26.3). Ukuran kapal ada di bagian atas [cad/jaladhi.py](../cad/jaladhi.py).

```bash
cad/run_cad.sh jaladhi.py          # Jaladhi, massa, dan titik beratnya
cad/run_cad.sh vessels.py          # perahu, jukung, kapal tunda, pelampung, anjungan
cad/run_cad.sh export_gazebo.py    # bentuk dan berkas SDF untuk Gazebo
```

Bila perintah FreeCAD di komputer Anda bukan `freecad`, isikan ke variabel `FREECAD`, misalnya `FREECAD=/opt/FreeCAD.AppImage cad/run_cad.sh jaladhi.py`.

Pesan `No valid GL context found!` dari FreeCAD bisa diabaikan. Hasil tiap skrip dicatat di `cad/*.log`.

Kapalnya juga bisa diubah dengan tangan: buka `cad/jaladhi.FCStd` di FreeCAD, simpan, lalu jalankan `export_gazebo.py` saja.

## 2. Studi desain

```bash
python3 analysis/buat_data.py      # tabel untuk fisika di Gazebo
python3 analysis/analisis.py       # stabilitas, kecepatan, gerak di ombak, rangka
python3 analysis/gambar.py         # grafik di docs/gambar
```

## 3. Deteksi

Buat dataset dan notebook (perlu `source ros2_ws/install/setup.bash`):

```bash
python3 vision/buat_dataset.py
python3 vision/buat_notebook.py
```

Buka `vision/latih_yolov8n_colab.ipynb` di Google Colab dengan GPU T4, unggah isi `vision/unggah/`, dan jalankan semua sel. Taruh berkas `.pt` dan `.onnx` hasilnya di `vision/model/`, lalu siapkan dan ukur:

```bash
python3 vision/siapkan_onnx.py     # ONNX yang bisa dibaca OpenCV 4.6
python3 vision/ukur_deteksi.py     # presisi, recall, dan peluang terdeteksi
python3 uji/kalibrasi_kamera.py    # galat arah dan jarak di Gazebo
```

## 4. Uji

Perlu `source ros2_ws/install/setup.bash`. Angkanya masuk ke `uji/hasil/`, grafiknya ke `docs/gambar/`, videonya ke `docs/film/`.

| Perintah | Isi |
|---|---|
| `python3 -m pytest -q ros2_ws/src/jaladhi_control analysis` | uji satuan |
| `python3 arduino/uji/uji.py` | program Arduino dengan tiruan sensor |
| `python3 uji/jalankan_skenario.py silang_kanan` | satu skenario di Gazebo, 3–4 menit |
| `python3 uji/jalankan_skenario.py survei --film` | skenario yang direkam |
| `python3 uji/buat_film.py survei --cepat 4` | videonya |
| `python3 uji/monte_carlo.py --n 400 --mulai 4000 --nama acak` | pertemuan acak |
| `python3 uji/kamera.py --n 96 --mulai 4000` | perbandingan jumlah kamera |
| `python3 uji/gambar_uji.py` | grafik dari semua hasil |

Pilihan untuk `monte_carlo.py`: `--tanpa` mematikan penghindaran, `--belok` membuat kapal lain berbelok di tengah jalan, dan `--survei` menjalankan survei penuh.

Uji acak memakai angka acak yang tetap (`--mulai`), jadi hasilnya bisa dibandingkan kasus demi kasus sebelum dan sesudah programnya diubah.

## 5. Video

Lihat [video/README.md](../video/README.md#membuat-ulang).
