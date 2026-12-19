# Video pengenalan

[jaladhi_story.mp4](jaladhi_story.mp4) berdurasi 45,5 detik, 1080 × 1920, 30 fps, dengan musik. Sekitar 70 % isinya rekaman Gazebo; sisanya grafik dari data. Tulisannya berbahasa Inggris.

## Isi dan sumber

| Detik | Gambar | Isi dan sumber |
|---|---|---|
| 0–3 | Gazebo, uji `survei` | Kapal tanpa awak yang mencari angin |
| 3–5,5 | grafik | Suhu bumi 1880–2025; sebelas tahun terpanas adalah sebelas tahun terakhir: [NASA GISTEMP v4](https://data.giss.nasa.gov/gistemp/graphs_v4/graph_data/Global_Mean_Estimates_based_on_Land_and_Ocean_Data/graph.txt), [WMO 2026](https://wmo.int/node/38416) |
| 5,5–7,5 | grafik | 76,7 % emisi gas rumah kaca berasal dari energi, ditulis 77 %: [WRI Climate Watch 2026](https://www.wri.org/insights/4-charts-explain-greenhouse-gas-emissions-countries-and-sectors) |
| 7,5–9,5 | Gazebo | Turbin angin di laut |
| 9,5–12 | grafik | Terpasang 0,15 GW (Sidrap 75 MW, Jeneponto 72 MW) dari potensi 155 GW, jadi 1 dari 1.000 titik: [ESDM 2024](https://www.esdm.go.id/id/media-center/arsip-berita/hingga-2030-pemerintah-bidik-tambahan-kapasitas-terpasang-pltb-5-gw-), [Dewan Energi Nasional lewat ANTARA 2026](https://www.antaranews.com/berita/5838435/anggota-den-maksimalkan-pemanfaatan-potensi-ebt-3688-giga-watt), [Sidrap](https://www.esdm.go.id/id/berita-unit/direktorat-jenderal-ebtke/pltb-sidrap-pembangkit-listrik-angin-terbesar-di-indonesia), [Jeneponto](https://esdm.go.id/id/media-center/arsip-berita/pltb-tolo-sukses-beroperasi-komersial-tahap-ii-siap-dikembangkan) |
| 12–15 | grafik | Hanya 0,69 % daratan Indonesia berangin 5,8 m/s ke atas (rata-rata tahunan, tinggi 100 m), jadi 7 dari 1.000 titik: [Global Wind Atlas 4](https://globalwindatlas.info/en/area/Indonesia); batas 5,8 m/s dari [EIA](https://www.eia.gov/energyexplained/wind/where-wind-power-is-harnessed.php) |
| 15–18,5 | Gazebo | Angin 6 m/s hanya membawa 63 % daya angin 7 m/s, karena daya angin ½ρv³ |
| 18,5–23,5 | Gazebo, uji `survei` | Satu tiang ukur angin di laut sekitar 10 juta euro: [Carbon Trust](https://www.carbontrust.com/news/2017/05/carbon-trust-drives-industry-acceptance-of-new-floating-lidar-systems/) |
| 23,5–28,5 | Gazebo, uji `silang_kiri_patuh`, lalu penampang laut | Titik contoh di Selat Madura (113,25° BT, 7,65° LS), yaitu tempat kapal saat uji: angin rata-rata 5,2 m/s pada 10 m, paling sering dari selatan, dari Global Wind Atlas 4; kedalaman 37 m dari GEBCO 2020 |
| 28,5–31,5 | Gazebo dari kamera depan Jaladhi, uji `silang_kanan`, dipercepat 2,2 kali | Kotaknya keluaran YOLOv8n hasil latihan pada gambar ini (perahu terdeteksi di 102 dari 102 gambar), jaraknya dari pelacak saat uji |
| 31,5–34,5 | Gazebo, uji `paper` | Kamera melacak perahu pada 48–50 m, LiDAR pelampung pada 7–8 m; jangkauan LiDAR 12 m sesuai datasheet RPLIDAR A2M12 |
| 34,5–39,5 | Gazebo, uji `silang_kanan`, dipercepat 10,5 kali | Tanpa belok, kedua kapal bertemu di tanda silang. Jaladhi belok ke kanan (COLREG Aturan 15) dan lewat di buritan perahu pada jarak 18 m |
| 39,5–42 | grafik | 400 pertemuan acak: 337 tabrakan tanpa penghindaran, 0 dengan penghindaran: [acak.json](../uji/hasil/acak.json), [acak_tanpa.json](../uji/hasil/acak_tanpa.json) |
| 42–45,5 | Gazebo, uji `survei` | Penutup |

Angka Global Wind Atlas dibaca pada 24 Desember 2026 dan disimpan di [data/gwa.json](data/gwa.json).

**Dari mana 0,69 %.** Situs itu memberi, untuk tiap daerah, rata-rata angin dari 2, 4, 6 % bagian yang paling berangin dan seterusnya. Sebaran luasnya dihitung dari kurva ke-38 provinsi. Gabungannya cocok dengan kurva untuk seluruh Indonesia (selisih paling besar 0,018 m/s). Ketujuh titik di peta ditaruh di provinsi yang benar, tetapi letak persisnya di dalam provinsi hanya perkiraan.

## Rekaman Gazebo

Gerak kapal, perahu, dan pelampung sama dengan yang tercatat saat uji (`uji/hasil/gazebo_*.npz`). Rekaman itu diputar ulang di Gazebo dengan laut dan langit dari simulasi, lalu diambil dengan kamera film. Oleng dan angguknya dihitung lagi dari gelombang yang sama.

Yang ditambahkan khusus untuk video: jejak ombak, buih, pantulan lambung, warna senja, turbin angin, dan tiang ukur. Turbinnya seukuran turbin acuan NREL 5 MW, dengan baling-baling 126 m. Semua itu tidak ikut dalam uji.

## Kredit

Data Global Wind Atlas boleh dipakai ulang dengan menyebut sumbernya ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)). Kreditnya sudah ada di layar. [Syarat pemakaiannya](https://globalwindatlas.info/en/about/TermsOfUse) juga meminta dua teks ini dicantumkan, misalnya di keterangan unggahan atau di situs:

> Data obtained from the Global Wind Atlas version 4.0, a free, web-based application developed, owned and operated by the Technical University of Denmark (DTU). The Global Wind Atlas version 4.0 is released in partnership with the World Bank Group, utilizing data provided by Vortex, using funding provided by the Energy Sector Management Assistance Program (ESMAP). For additional information: https://globalwindatlas.info

> Neil N. Davis, Jake Badger, Andrea N. Hahmann, Brian O. Hansen, Niels G. Mortensen, Mark Kelly, Xiaoli G. Larsén, Bjarke T. Olsen, Rogier Floors, Gil Lizcano, Pau Casso, Oriol Lacave, Albert Bosch, Ides Bauwens, Oliver James Knight, Albertine Potter van Loon, Rachel Fox, Tigran Parvanyan, Søren Bo Krohn Hansen, Duncan Heathfield, Marko Onninen, Ray Drummond; The Global Wind Atlas: A high-resolution dataset of climatologies and associated web-based application; Bulletin of the American Meteorological Society, Volume 104: Issue 8, Pages E1507-E1525, August 2023, DOI: https://doi.org/10.1175/BAMS-D-21-0075.1

Musiknya dihitung sendiri oleh `suara.py`, tanpa rekaman orang lain.

## Catatan

- Semua gambar kapalnya simulasi, dan kapal ini belum pernah dibuat. Keterangan "Simulation (Gazebo)" ada di tiap adegan rekaman.
- Jaladhi mengukur angin sekitar 1 m di atas air, sedangkan turbin memakai angin di 100 m. Kapal ini untuk memilih titik lebih dulu, bukan pengganti tiang ukur atau LiDAR apung.
- Angka angin dan kedalaman di titik contoh berasal dari model Global Wind Atlas dan GEBCO, bukan hasil ukur Jaladhi.

## Membuat ulang

Selain workspace ROS 2 yang sudah dibangun, perlu `python3-cairo`, `python3-gi`, `gir1.2-pango-1.0`, dan huruf Open Sans (`fonts-open-sans`).

Rekaman Gazebo tidak disimpan di repositori karena besar. Buat dulu, sekitar dua menit:

```bash
source ros2_ws/install/setup.bash
cmake -S video/gazebo -B video/gazebo/build
cmake --build video/gazebo/build
python3 video/gazebo/buat_model.py
python3 video/gazebo/bidikan.py
python3 video/gazebo/deteksi.py
```

Lalu suara dan videonya, sekitar satu menit:

```bash
python3 video/suara.py
python3 video/render.py
```

Untuk mengganti tulisan, ubah `adegan.py` lalu jalankan `render.py` lagi. Animasi di README utama berasal dari bidikan `hindar`.

| Berkas | Isi |
|---|---|
| `adegan.py` | tiap adegan dan susunan waktunya; semua tulisan ada di sini |
| `gambar.py` | bentuk, gerak, dan huruf |
| `suara.py` | musik, laut, dan bunyi, dihitung dari data yang sama |
| `render.py` | menyusun gambar dan suara menjadi MP4 |
| `data.json`, `data/` | data untuk grafiknya |
| `gazebo/bidikan.py` | sembilan bidikan: gerak kapal, kamera, dan cahaya |
| `gazebo/air.py` | jejak ombak, buih, dan pantulan |
| `gazebo/deteksi.py` | YOLOv8n pada bidikan kamera depan |
| `gazebo/buat_model.py` | turbin dan tiang ukur |
| `gazebo/dunia_film.py`, `rekam.py`, `film_system.cpp`, `proyeksi.py` | menyusun dunia Gazebo dan merekamnya |
| `rekaman/` | hasil rekaman, beserta letak kamera dan kapal di tiap gambar (tidak disimpan di repositori) |
