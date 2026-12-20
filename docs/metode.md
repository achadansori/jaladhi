# Metode

Dokumen ini menjelaskan cara kerja tiap bagian dan di mana kodenya. Angka perangkat ada di [perangkat.md](perangkat.md), hasil uji di [hasil-uji.md](hasil-uji.md).

## Dari paper ke versi ini

| Bagian paper | Di paper | Di sini | Alasan |
|---|---|---|---|
| Lambung (III-A, Tabel I) | katamaran 90 × 44,4 cm, 7,4 kg | katamaran 180 × 93 cm, 40,3 kg | gelombang Selat Madura dan Laut Jawa sampai 1 m |
| Propulsi | 4 brushless, Omni-X 45° | sama, T200 | surge, sway, dan yaw tetap bisa diatur terpisah |
| Pengendali (III-B, Gambar 2) | ATmega2560, Jetson Nano, Pixhawk 2.4.8 | sama | |
| LiDAR | A2M12, sektor 90–270°, dekat | A2M12, 360°, dekat | kapal lain bisa datang dari buritan |
| Kamera | 1 × C920 ke depan | 5 × C920 melingkar | Aturan 5: pengamatan ke segala arah |
| Deteksi (III-E) | YOLOv8n, kelas boat, head, buoy | sama, dilatih ulang | |
| Node ROS (III-C, Gambar 3) | remote, vision, lidar, mavros, navigation | sama, ditambah arduino, web, dan perangkat | |
| Perintah ke Pixhawk | RC override, 10 kanal PWM | sama | |
| Penghindaran (III-D) | lintasan baru, lalu kembali ke rute | simulasi ke depan dengan COLREG | kapal yang bergerak perlu aturan |
| Kendali web (IV-F) | Flask, telemetri, video, waypoint, CSV | sama, ditambah peta kapal lain dan aturannya | |
| Survei (IV-G) | kedalaman, angin, karang | kedalaman, angin | kedalaman di lokasi baru sekitar 37 m (GEBCO), terlalu dalam untuk kamera karang |

## Kapal dan laut

**Model 3D.** Semua bagian digambar dengan skrip Python di FreeCAD ([cad/](../cad)): 326 bagian dalam 144 komponen, tidak ada yang bertabrakan. Massa, titik berat, dan inersia dihitung dari model ke [massa.json](../analysis/massa.json), lalu dipakai apa adanya di Gazebo.

**Fisika.** Satu berkas C++, [dynamics.hpp](../ros2_ws/src/jaladhi_gazebo/include/jaladhi/dynamics.hpp), dipakai oleh plugin Gazebo, studi desain, dan uji acak. Jadi yang dibuktikan di studi adalah yang berjalan di Gazebo.

- Lambung dibagi menjadi irisan. Tiap irisan menghitung gaya apung dari permukaan gelombang di tempat itu, massa tambah, redaman, dan gaya samping.
- Hambatan air tenang: gesekan ITTC-57 ditambah hambatan gelombang Michell untuk dua lambung.
- Gaya thruster dibaca dari tabel uji T200 menurut PWM dan tegangan, lalu berkurang oleh laju maju dan saat baling-baling mendekati permukaan.
- Koefisien yang tidak ada di datasheet ditandai (k) di dalam berkas itu.

**Laut.** Empat keadaan laut dari data Open-Meteo 2024–2025 per jam di Selat Madura dan Laut Jawa, spektrum JONSWAP. Pilihan kelima, `datar`, tanpa ombak dan angin. Kedalaman dari GEBCO. Faktor bentuk JONSWAP 3,3 adalah nilai umum; ukuran khusus untuk Indonesia tidak ditemukan.

| Nama | Tinggi signifikan | Periode puncak | Angin |
|---|---|---|---|
| `selat_tenang` | 0,14 m | 3,3 s | 3,6 m/s |
| `selat_ombak` | 0,44 m | 3,6 s | 8,1 m/s |
| `jawa` | 0,58 m | 4,7 s | 6,0 m/s |
| `jawa_kasar` | 1,08 m | 5,5 s | 9,0 m/s |

## Dari kamera ke arah belok

Badan kapal dan haluannya terdeteksi seperti di paper, tetapi letaknya di gambar tidak langsung menentukan arah belok. Yang menentukan adalah gerak kapal itu dan aturan yang berlaku:

| Langkah | Masukan | Hasil |
|---|---|---|
| [Penglihatan](#penglihatan) | gambar lima kamera | kotak `boat` (seluruh badan), `head` (haluan), dan `buoy` |
| [Pelacak](#pelacak) | kotak dan LiDAR | posisi, haluan, dan kecepatan tiap kapal |
| [Aturan COLREG](#aturan-colreg) | arah relatif, haluan, dan kecepatan | siapa yang memberi jalan |
| [Penghindaran](#penghindaran) | aturan dan semua jejak | haluan dan kecepatan Jaladhi untuk detik berikutnya |

## Penglihatan

**Dataset.** 720 gambar dari Gazebo (504 latih, 144 validasi, 72 uji, yaitu 70/20/10 seperti paper) dengan kapal, pelampung, laut, cuaca, dan posisi matahari acak. Kotak label dihitung dari model 3D, jadi tidak ada label tangan. Pelatihan mengikuti paper: laju belajar 0,01, batch 16, 100 epoch, augmentasi hanya cermin, potong acak, dan putaran kecil.

**Dari kotak ke arah dan jarak** ([vision.py](../ros2_ws/src/jaladhi_control/jaladhi_control/vision.py)). Garis air sebuah kapal yang jaraknya *d* tampak lebih rendah dari horizon sebesar atan(0,99 m / *d*). Pada 50 m, meleset satu piksel saja sudah berarti hampir 6 m, jadi:

1. Garis horizon dicari di dalam gambar untuk mengoreksi sikap kapal.
2. Tepi bawah kotak dikoreksi dengan bias YOLO yang diukur di [kalibrasi_kamera.py](../uji/kalibrasi_kamera.py).
3. Bila kamera miring, tepi kotak jatuh di sudut lambung, bukan di tengahnya. Ini juga dikoreksi.
4. Lambung yang terpotong tepi gambar mendapat koreksi 1,5 piksel lagi, dan makin sempit potongannya, makin kecil bobotnya.

## Pelacak

[tracker.py](../ros2_ws/src/jaladhi_control/jaladhi_control/tracker.py) menggabungkan kelima kamera dan LiDAR dengan satu Extended Kalman Filter untuk tiap kapal. Yang ditaksir: posisi, kecepatan, lebar tampak, dan tinggi air di tempat kapal itu.

- **Lebar yang membesar.** Kotak yang membesar 5 % per detik berarti kapal itu tiba dalam 20 detik, berapa pun jaraknya. Petunjuk ini tidak terganggu gelombang, sedangkan garis air terganggu.
- **Kapal yang berbelok.** Kapal yang terlihat dari depan juga melebar di gambar saat berbelok, padahal tidak lebih dekat. Karena itu lebar tampaknya dibiarkan berubah sendiri, setara haluan yang bergoyang 3° tiap akar detik. Tanpa ini, kapal tunda 2,0 m/s yang berbelok ditaksir melaju 4,5 m/s. Begitu arah sebuah kapal menyimpang dari lintasan lurusnya, saringan mengizinkan perubahan kecepatan sampai 10 kali lebih besar, sehingga arah barunya diketahui beberapa detik lebih cepat.
- **Koordinat polar.** Kamera mengukur sudut dan perbandingan jarak, jadi koreksinya dilakukan dalam bentuk itu. Dalam x dan y, saringan terlalu mudah percaya pada jarak yang pendek.
- **Sambungan kamera.** Lambung yang terpotong di tepi dua gambar disatukan: sisi kiri dari kamera yang satu, sisi kanan dari kamera sebelahnya. Garis airnya diambil dari potongan yang lebar. Tanpa aturan ini, secuil lambung di tepi gambar pernah membuat kapal sejauh 86 m ditaksir 48 m. Kapal yang sejak awal terlihat di sambungan juga langsung menjadi satu jejak, bukan satu untuk tiap potongan. Dua jejak dari satu kapal bisa mendapat aturan yang berbeda.
- **Kilau dan buih.** Benda yang garis airnya dekat tetapi lebarnya kurang dari 0,4 m tidak dijadikan jejak. Kotak palsu seperti itu pernah tersambung ke kapal lain yang jauh.
- **Haluan (kelas `head`).** Letak haluan di dalam kotak menunjukkan seberapa jauh kapal itu mengarah ke kiri atau ke kanan, sebelum gerakannya terlihat. Mendekat atau menjauh tidak bisa dibaca dari situ: haluan jukung yang tinggi tetap terdeteksi di 69 % gambar yang diambil dari serong belakang. Itu diputuskan dari gerak kapalnya, dan selama masih ragu kapal dianggap mendekat.
- **LiDAR.** Memperbaiki jarak di bawah 12 m. Pantulan yang belum cocok dengan jejak mana pun tetap dianggap halangan.

Paper mencocokkan kedua sensor sebelum bertindak. Di sini jejak dari satu sensor pun sudah dihindari, asalkan sudah terlihat minimal 4 kali selama 0,5 detik. Di luar 12 m hanya kamera yang bisa melihat, dan menunggu LiDAR berarti terlambat.

## Aturan COLREG

[colreg.py](../ros2_ws/src/jaladhi_control/jaladhi_control/colreg.py) memilih aturan saat risiko tabrakan mulai, lalu mempertahankannya sampai kapal itu lewat dan aman (Aturan 8d dan 13d). Arah Jaladhi yang dinilai adalah arah rutenya, bukan haluan sesaat. Jadi aturannya tidak berganti ketika Jaladhi sedang menghindari benda lain atau kembali ke garis. Perahu yang sangat pelan sering baru ketahuan bergerak ketika sudah di samping. Kalau Jaladhi datang dari buritannya, aturannya tetap 13, bukan 15.

| Keadaan | Aturan | Yang dilakukan |
|---|---|---|
| kapal lain datang dari depan, selisih haluan di bawah 22,5° dari berlawanan | 14 | belok ke kanan, berpapasan kiri dengan kiri |
| kapal lain memotong dari kanan | 15 | beri jalan, tidak memotong di depan haluannya |
| kapal lain memotong dari kiri | 17 | pertahankan haluan dan kecepatan |
| kapal dari kiri tidak memberi jalan | 17a(ii), 17b, 17c | ikut menghindar bila lambung hampir pasti bertemu dalam 26 s, paling lambat 18 s sebelumnya, dan tidak ke kiri |
| Jaladhi menyusul | 13 | beri ruang, dan kembali ke rute setelah cukup jauh di depannya |
| Jaladhi disusul | 13, 17 | pertahankan haluan dan kecepatan |

Aturan 8b juga dipakai: perubahan haluan di bawah 30° dihindari karena sulit terlihat oleh kapal lain. **Aturan 18 belum tercakup.** Kapal yang sedang menangkap ikan, kapal layar, dan kapal yang terbatas geraknya dikenali dari sosok benda dan lampu, sedangkan modelnya hanya punya tiga kelas.

## Penghindaran

[sbmpc.py](../ros2_ws/src/jaladhi_control/jaladhi_control/sbmpc.py) mengikuti metode [Johansen, Cristofaro, dan Perez (2016)](https://torarnj.folk.ntnu.no/colregs_cams.pdf). Tiap detik, 13 perubahan haluan (−90° sampai 90°) dikalikan 4 kecepatan (penuh, setengah, berhenti, mundur) disimulasikan 60 detik ke depan. Di luar metode aslinya ada 12 pilihan yang mengikuti rute sampai waypoint berikutnya, baru berbelok sesudahnya. Tanpa itu kapal sudah menghindari benda di ruas rute berikutnya dan melewatkan waypoint yang sebenarnya bebas.

Tujuh pilihan lagi dipakai untuk menyusul kapal yang pelan: keluar 12, 18, atau 24 m ke kiri atau kanan lalu jalan sejajar rute, atau langsung sejajar dari tempatnya sekarang. Tanpa itu Jaladhi menjauh terus dari rute, kembali ke belakang kapal yang sama, lalu mengulanginya.

Tiap pilihan diberi biaya untuk:

- jarak ke lambung lain, termasuk ketidakpastian jejaknya
- melanggar aturan yang berlaku
- meninggalkan rute, melambat, dan berganti-ganti keputusan

Pilihan termurah dikirim ke Pixhawk. Waypoint yang terlewat jauh karena menghindar didatangi lagi. Perubahan haluannya lalu dihitung dari arah kembali ke waypoint itu, bukan dari garis rute yang menjauhinya. Waypoint itu dilewati bila ada benda diam tepat di situ, atau bila sudah tiga kali terhalang. Yang dilewati ditulis di log dan di panel. Jarak yang diinginkan ke lambung lain: 14 m untuk kapal bergerak, 6 m untuk kapal diam, 4 m untuk pelampung, 10 m untuk anjungan di peta.

## Pixhawk

[pixhawk.py](../ros2_ws/src/jaladhi_control/jaladhi_control/pixhawk.py) adalah tiruan untuk simulasi, **bukan ArduPilot**. Isinya EKF 13 keadaan untuk sikap dan posisi, kendali laju putar dan kecepatan, pencampuran empat thruster, serta mode MANUAL, HOLD, dan GUIDED.

- Sakelar di remote selalu berlaku, jadi orang bisa mengambil alih kapan saja.
- Bila perintah Jetson berhenti lebih dari 1 detik, mode menjadi HOLD: kapal menahan posisi.
- Di bawah 12,0 V motor dimatikan.

| Kanal | Isi | 1100 µs | 1900 µs |
|---|---|---|---|
| 1 | laju putar | 30 °/s ke kiri | 30 °/s ke kanan |
| 3 | kecepatan | −2,2 m/s | 2,2 m/s |
| 4 | samping | 0,5 m/s ke kiri | 0,5 m/s ke kanan |
| 5 | mode | MANUAL | GUIDED (tengah: HOLD) |
| 7 | arming | mati | hidup |

Di kapal asli, node ini diganti Pixhawk dengan ArduPilot dan MAVROS. Program ini memakai pesan `OverrideRC`, `RCOut`, dan `State` dari [jaladhi_msgs](../ros2_ws/src/jaladhi_msgs), bukan dari `mavros_msgs`, jadi masih perlu adaptor kecil. Skala kanalnya juga harus disesuaikan dengan parameter ArduPilot.

## Node ROS 2

```
kamera ×5 ──► vision ──┐
LiDAR ──────► lidar ───┤
Pixhawk ◄──► mavros ───┼──► navigation ──► RC override ──► mavros ──► ESC ×4
remote ──────► remote ─┘         │
ATmega2560 ─► arduino ──► web ◄──┘
```

| Node | Masuk | Keluar |
|---|---|---|
| `vision_node` | `/jaladhi/kamera_*`, odometri | `/vision/objek` |
| `lidar_node` | `/scan`, odometri | `/lidar/objek` |
| `navigation_node` | `/vision/objek`, `/lidar/objek`, odometri | `/mavros/rc/override`, `/navigasi/status`, `/navigasi/jejak` |
| `mavros_node` | IMU, GNSS, kompas, `/mavros/rc/*` | `/mavros/local_position/odom`, `/mavros/state`, PWM |
| `remote_node` | `/joy`, `/remote/web` | `/mavros/rc/in` |
| `arduino_node` | serial NMEA 0183 | `/angin`, `/sonar` |
| `web_node` | semua di atas | halaman web, perintah |
| `perangkat_node` | nilai tepat dari Gazebo | sinyal dengan galat datasheet, **hanya di simulasi** |
