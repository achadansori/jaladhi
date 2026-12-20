# Hasil uji

Semua angka di sini berasal dari simulasi. Data mentahnya ada di [uji/hasil/](../uji/hasil), [analysis/hasil.json](../analysis/hasil.json), dan [vision/model/deteksi.json](../vision/model/deteksi.json). Perintah untuk mengulangnya ada di [membuat-ulang.md](membuat-ulang.md).

## Desain kapal

| | Hasil |
|---|---|
| Massa dan sarat | 40,3 kg, 0,108 m |
| Kecepatan tertinggi | 2,16 m/s |
| Jarak tempuh di air tenang, 1,0 m/s | 25 km dalam 6,9 jam (118 W). Yang habis lebih dulu baterai elektronik, dengan beban 31 W (k) |
| Jarak tempuh di air tenang, 1,5 m/s | 10 km dalam 1,9 jam (459 W; sampai 747 W melawan ombak `jawa_kasar`) |
| Stabilitas | GM 1,53 m; lengan penegak terbesar 0,28 m pada kemiringan 14°, habis pada 60° |
| Gerak di laut terkasar (`jawa_kasar`, ombak 1,08 m) | oleng terbesar 15,1°, angguk terbesar 15,5° |
| Rangka | tegangan terbesar 35 MPa dari batas luluh 200 MPa, dengan faktor 2 |
| Laut yang tercakup | semua jam di Selat Madura dan 90 % jam di Laut Jawa, 2024–2025 |

Tanda (k) berarti perkiraan, bukan angka dari datasheet.

![Stabilitas](gambar/stabilitas.png)

![Kecepatan, daya, dan jarak tempuh](gambar/kecepatan.png)

![Gerak kapal di ombak](gambar/gerak_kapal.png)

![Keadaan laut](gambar/laut.png)

## Deteksi YOLOv8n

Model dilatih di Google Colab (Tesla T4, 100 epoch, 8 menit) dengan 504 gambar, lalu diuji dengan 72 gambar dari dunia Gazebo yang tidak dipakai melatih.

| Kelas | Presisi | Recall | F1 | mAP50 |
|---|---|---|---|---|
| boat | 0,941 | 0,955 | 0,948 | 0,975 |
| head (haluan) | 0,818 | 0,614 | 0,701 | 0,687 |
| buoy | 0,957 | 0,983 | 0,970 | 0,995 |
| rata-rata | 0,905 | 0,851 | 0,873 | 0,886 |

Paper mencatat presisi 0,989 dan F1 0,9945, tetapi dengan gambar yang berbeda, jadi angkanya tidak bisa dibandingkan langsung. Kelas `head` paling lemah karena haluan perahu yang jauh hanya beberapa piksel. Program memakainya sebagai petunjuk arah saja, tidak untuk memutuskan ada atau tidaknya kapal.

Jarak dari kamera diperiksa dengan 6.250 gambar lain: simpangannya 7–13 % pada jarak 8–170 m, dan hanya 1 benda palsu yang lolos.

## Skenario di Gazebo

Program lengkap berjalan di ROS 2. Gazebo membuat gambar kelima kamera, YOLOv8n mencari kapal di gambar itu, dan perintahnya sampai ke keempat thruster. Kapal lain tidak menghindar, kecuali di `silang_kiri_patuh`.

| Skenario | Jarak lambung terkecil | Aturan dipatuhi | Waypoint meleset paling jauh |
|---|---|---|---|
| `paper` | 6,4 m, pelampung | tidak ada kapal bergerak | 0,50 m; waypoint 2 dilewati, paling dekat 14,8 m |
| `berhadapan` | 16,5 m, perahu | ya | 0,53 m |
| `silang_kanan` | 17,6 m, perahu | ya | 0,59 m |
| `silang_kiri_patuh` | 21,0 m, perahu | ya | 0,54 m |
| `silang_kiri_bandel` | 14,2 m, perahu | ya | 0,40 m |
| `menyusul` | 17,1 m, jukung | ya | 0,49 m |
| `disusul` | 20,5 m, kapal tunda | ya | 0,45 m |
| `survei` | 10,6 m, pelampung merah | 3 dari 3 | 0,87 m |

Di skenario `paper`, waypoint 2 hanya 0,7 m dari titik perahu (2,7 m setelah diperbesar 4 kali). Letaknya di dalam jarak aman perahu, jadi waypoint itu dilewati.

![Lintasan di Gazebo](gambar/skenario_gazebo.png)

Dengan penghindaran dimatikan, jarak di skenario `berhadapan` tinggal 0,6 m. Posisi dari GNSS dan Pixhawk tiruan meleset 4 cm (RMS, terburuk), oleng dan angguknya 0,17°, arah haluannya 1,5°. YOLOv8n mengolah 14 gambar per detik di CPU, jadi sekitar 3 per kamera.

Video dari belakang kapal dan dari kelima kamera: [survei](film/survei.mp4), [memotong dari kanan](film/silang_kanan.mp4), [dari kiri tidak memberi jalan](film/silang_kiri_bandel.mp4), [berhadapan](film/berhadapan.mp4).

## Pertemuan acak

Gazebo terlalu lambat untuk ratusan percobaan. Karena itu ada simulator cepat, [cepat.py](../uji/cepat.py). Fisika dan program kapalnya sama, tetapi hasil YOLO ditiru dengan galat yang terukur dari 6.250 gambar kalibrasi di atas.

**400 pertemuan** diundi: jenis kapal, haluan, kecepatan, keadaan laut, dan benda di sekitarnya. Semuanya diarahkan bertabrakan, dan kapal lain tidak pernah menghindar. Undian ini tidak dipakai saat mengembangkan program.

| | Dengan penghindaran | Tanpa |
|---|---|---|
| Tabrakan | 0 | 337 |
| Jarak aman (5 m ke kapal bergerak, 2 m ke benda diam) | 399 | 0 |
| Sampai tujuan | 400 | 400 |
| Aturan COLREG dipatuhi (kasus dengan satu kapal) | 131 dari 135 | – |

![Pertemuan acak](gambar/pertemuan_acak.png)

- Jarak terdekat 2,4 m, dengan perahu cepat yang tersembunyi di belakang perahu lain sampai jaraknya sekitar 25 m.
- Empat pelanggaran, semuanya terhadap perahu dari kiri, dengan jarak minimal 7,0 m. Tiga kali gerak perahu yang pelan belum terbaca jelas. Sekali ombak membelokkan laju Jaladhi sesaat, lalu ia menghindar terlalu dini.

**200 pertemuan dengan kapal yang berbelok** 15° sampai 75° di tengah jalan, kadang justru ke arah Jaladhi: 1 tabrakan, 197 dengan jarak aman. Tabrakan itu dengan kapal tunda yang berbelok ke kanan dari jarak 17 m, saat Jaladhi juga sedang menghindar ke kanan.

**120 survei penuh**, masing-masing 3 sampai 5 lintasan dengan 2 sampai 4 kapal lewat: 0 tabrakan, 119 dengan jarak aman (paling dekat 4,1 m), 120 selesai. Waktunya 1,17 kali waktu tanpa gangguan, paling lama 1,69 kali. Dari 856 waypoint, 5 dilewati karena ada benda diam di situ, dan yang lain meleset paling jauh 2,7 m.

## Berapa kamera yang diperlukan

Paper memakai satu kamera ke depan. Aturan 5 meminta pengamatan ke segala arah, dan uji acak menunjukkan alasannya:

![Jumlah kamera](gambar/jumlah_kamera.png)

Dengan satu kamera, kapal yang datang dari samping atau buritan baru terlihat oleh LiDAR pada 12 m. Itu terlambat: jarak amannya hanya tercapai di 80 % dari 96 pertemuan yang sama. Dengan lima kamera, di semuanya.

## Batasan

- **Belum pernah di laut.** Fisika, sensor, dan gambar semuanya buatan komputer. Sebelum dipakai, model YOLO harus dilatih lagi dengan foto asli.
- **Kapal yang berbelok dari dekat ke arah Jaladhi tidak selalu bisa dihindari.** Itu berakhir dengan tabrakan pada 1 dari 200 pertemuan di atas, dan sekali lagi pada undian lain yang datanya tidak disimpan. Keduanya kapal tunda, yang berbelok 54° dari jarak 17 m dan 75° dari jarak 31 m.
- **Kapal yang tertutup kapal lain** baru dihindari setelah keduanya terpisah di gambar.
- **Hanya siang hari dan cuaca terang.** Lampu navigasi pada malam hari dan jarak pandang terbatas (Aturan 19) belum ditangani.
- **Aturan 18 belum tercakup.** Kapal ikan yang sedang menebar jaring, kapal layar, dan kapal yang terbatas geraknya diperlakukan seperti kapal motor biasa.
- **Pixhawk-nya tiruan**, bukan ArduPilot. Kapal asli memerlukan MAVROS dan adaptor kecil, lihat [metode.md](metode.md#pixhawk).
- **Jejak palsu bisa muncul** bila dua perahu segaris tepat di sambungan dua kamera. Di rekaman Gazebo di atas, dalam radius 90 m, itu terjadi sekali: selama 0,4 detik pada jarak 85 m, dan Jaladhi menilainya tidak berbahaya.
- **Program Arduino** baru diuji di komputer dengan tiruan sensor, belum dikompilasi untuk ATmega2560.
- **RPLIDAR A2M12 adalah LiDAR dalam ruangan**, dan lima C920 pada satu hub USB Jetson Nano belum pernah dicoba.
- **Tidak bisa tegak sendiri.** Seperti katamaran lain, kapal ini tetap terbalik bila miring lebih dari 60°. Kriteria cuaca IMO terpenuhi sampai angin 16 m/s pada oleng 15°, tetapi kriteria luas kurva GZ dari HSC Code tidak (0,041 dari 0,118 m rad).
- **Panel web tidak memakai kata sandi.** Bawaannya hanya bisa dibuka dari komputer yang sama. Buka untuk jaringan lain (`alamat:=0.0.0.0`) hanya di Wi-Fi tertutup milik kapal.
