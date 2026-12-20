# Ikut mengembangkan

Pertanyaan, laporan kesalahan, dan usulan silakan ditulis di Issues. Untuk perubahan kecil langsung kirim pull request. Untuk perubahan besar, buka issue dulu supaya arahnya bisa dibahas.

## Yang paling diperlukan

- **Foto laut asli.** Model YOLO baru dilatih dengan gambar Gazebo. Yang dicari: perahu, jukung, kapal tunda, dan pelampung di perairan Indonesia, difoto dari ketinggian sekitar 1 m di atas air, dengan izin untuk dipublikasikan.
- **Adaptor MAVROS.** `mavros_node` di sini tiruan. Kapal asli memerlukan penerjemah antara pesan di `jaladhi_msgs` dan `mavros_msgs`, lalu uji dengan ArduPilot SITL. Lihat [docs/metode.md](docs/metode.md#pixhawk).
- **Aturan 18 dan 19.** Kapal yang sedang menangkap ikan, kapal layar, malam hari, dan kabut belum ditangani.
- **Program Arduino di perangkat asli.** Baru diuji dengan tiruan sensor di komputer.

## Menguji perubahan

Jalankan uji satuan setelah tiap perubahan:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 -m pytest -q ros2_ws/src/jaladhi_control analysis
```

Bila perubahannya menyangkut penghindaran, pelacak, atau fisika kapal, bandingkan juga pertemuan acaknya. Undiannya tetap, jadi hasil sebelum dan sesudah bisa dibandingkan kasus demi kasus:

```bash
python3 uji/monte_carlo.py --n 100 --mulai 4000 --nama coba
```

Perintah itu menulis `uji/hasil/coba.json`, yang bisa dibandingkan dengan 100 kasus pertama di `uji/hasil/acak.json`. Tulis hasilnya di pull request: jumlah tabrakan, jarak aman, dan pelanggaran aturan.

Terakhir, jalankan satu skenario di Gazebo, misalnya `python3 uji/jalankan_skenario.py silang_kanan`.

## Gaya kode

- Komentar dan nama di dalam kode berbahasa Inggris, dokumen dan panel web berbahasa Indonesia.
- Baris Python paling panjang 99 huruf, tanpa peringatan dari `flake8`.
- Angka dari datasheet diberi sumber di [docs/perangkat.md](docs/perangkat.md). Angka perkiraan ditandai (k).
- Bentuk 3D di `ros2_ws/src/jaladhi_gazebo/models` dibuat oleh `cad/export_gazebo.py`. Ubah model CAD-nya, bukan berkas `.obj`-nya.
