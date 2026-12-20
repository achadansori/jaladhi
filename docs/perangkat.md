# Perangkat Jaladhi

Angka tanpa tanda diambil dari datasheet atau halaman produsen, sumbernya ada di bagian akhir. **(k)** berarti perkiraan, belum dari datasheet; ukur dulu pada alat yang asli sebelum dipakai untuk hitungan penting.

Kolom "di simulasi" menunjukkan bagaimana angka itu dipakai: di Gazebo, di [devices.py](../ros2_ws/src/jaladhi_control/jaladhi_control/devices.py), atau di program kapal.

## Persepsi dan navigasi

| Perangkat | Dari datasheet | Di simulasi |
|---|---|---|
| **RPLIDAR A2M12** [1] | 16.000 titik/s, 10 putaran/s (5–15), langkah 0,225°, jangkauan 0,2–12 m (benda putih) atau 10 m (benda hitam), galat 1 % sampai 3 m, 2 % sampai 5 m, 2,5 % di atasnya [2], laser 785 nm kelas 1, UART 256000 baud, 5 V 450–600 mA, 190 g, 0–40 °C | 1.600 sinar per putaran, 10 Hz. Galat di atas air memakai Tabel II paper (12 m terbaca 12,8 m), lalu [lidar.py](../ros2_ws/src/jaladhi_control/jaladhi_control/lidar.py) mengoreksinya balik |
| **Logitech C920**, 5 buah [3] | bidang pandang 70,42° × 43,3°, 1080p 30 fps, fokus 3,67 mm, 162 g | 640 × 360, bidang pandang sama. Melingkar tiap 72° pada tiang, 0,99 m di atas air |
| **HERE3 RTK** [4] | u-blox M8P-2, 8 Hz, 2,5 m tanpa RTK dan 0,025 m dengan RTK, kompas ICM20948, DroneCAN 1 Mbit/s, 48,8 g | 8 Hz, galat 0,025 m yang bergeser perlahan; kompas 10 Hz dengan sisa kalibrasi 1,5° **(k)** |
| **Pixhawk 2.4.8** [5] | MPU6000, 81,5 × 50 × 15,5 mm, 38 g | derau giro 0,005 °/s/√Hz dan akselerometer 400 µg/√Hz **(k)**, 50 Hz. Otaknya tiruan, lihat [metode.md](metode.md#pixhawk) |
| **Jetson Nano** [6] | 472 GFLOPS, 5–10 W, 100 × 80 × 29 mm, 248 g | YOLOv8n diminta 15 gambar/s. Paper mengukur 29,8 gambar/s dengan TensorRT |

## Propulsi dan daya

| Perangkat | Dari datasheet | Di simulasi |
|---|---|---|
| **T200**, 4 buah, Omni-X 45° [7] | 5,25 kgf maju dan 4,1 kgf mundur pada 16 V, 24 A, baling-baling 76 mm, 427 g | tabel uji Blue Robotics 10–20 V [8] di [t200.csv](../ros2_ws/src/jaladhi_gazebo/data/t200.csv): PWM dan tegangan menentukan gaya dan arus |
| **Basic ESC**, 4 buah [9] | 30 A, 1100–1900 µs, berhenti di 1500 µs, zona mati ±25 µs, 16,3 g | sama, termasuk zona mati |
| **Baterai Li-ion 4S 14,8 V 18 Ah**, 5 buah [10] | 266,4 Wh, 60 A terus-menerus, batas bawah 12 V, 1.152 g | 4 untuk thruster (2 per lambung), 1 untuk elektronik. Tegangan turun oleh arus dan sisa isi |
| **Power Sense Module** [11] | 100 A, 11,0 V/V, 37,8788 A/V, 0,330 V saat arus nol | dibaca lewat ADC 12 bit 3,3 V |
| **Buck 5 V 5 A dan pemutus NMOS**, 4 pasang | seperti Gambar 2 paper; ukuran dan massa **(k)** | hanya di model 3D |

Arus terbesar per lambung 2 × 24 = 48 A, masih di bawah 2 × 60 A dari baterai dan 100 A dari sensor daya.

## Sensor survei

| Perangkat | Dari datasheet | Di simulasi |
|---|---|---|
| **Anemometer RS-FSJT-N01** [12] | 0–30 m/s, langkah 0,1 m/s, galat ±(0,2 + 0,03 v) m/s **(k)**, mulai berputar 0,5 m/s, 10–30 V, RS485 Modbus 4800 baud, register 0 = laju × 10 | sama |
| **Arah angin RS-FXJT-N01** [13] | hanya 8 arah, 10–30 V, RS485 Modbus, register 0 = arah 0–7, register 1 = derajat | langkah 45°, goyangan baling 5° **(k)** |
| **Echosounder Ping2** [14] | 115 kHz, sudut 25°, 0,3–100 m, resolusi 0,5 %, 4,5–5,5 V 100 mA (puncak 900 mA), UART 115200 baud 3,3 V, 187 g | 0,14 m di bawah garis air, 2 Hz |
| **Arduino Mega 2560** | 101,5 × 53,3 mm, 37 g **(k)** | baris NMEA 0183 yang sama dengan program aslinya |
| **FS-iA10B** [15] | 10 kanal PWM, 19,3 g | 10 kanal di `/mavros/rc/in` |

## Rangka

Profil aluminium 40 × 40 ringan [16]: 1,74 kg/m, luas 6,46 cm², momen inersia 9,00 cm⁴. Bahan 6063-T66 dengan batas luluh 200 MPa [17]. Tegangan terbesar 35,3 MPa pada laut terkasar dengan faktor 2, jadi rangka ini jauh dari batasnya.

## Pengkabelan

| Dari | Ke | Jalur |
|---|---|---|
| Kamera C920 × 5 | Jetson | USB lewat hub |
| RPLIDAR A2M12 | Jetson | adaptor USB–UART, 256000 baud |
| Arduino Mega | Jetson | USB, 115200 baud, NMEA 0183 |
| Pixhawk | Jetson | USB atau TELEM2, MAVLink |
| HERE3 | Pixhawk | CAN |
| FS-iA10B | Pixhawk | RC IN |
| Radio telemetri | Pixhawk | TELEM1 |
| Sensor daya | Pixhawk | ADC |
| ESC 1–4 | Pixhawk | MAIN OUT 1–4: haluan kiri, haluan kanan, buritan kiri, buritan kanan |

### Arduino Mega 2560

Program: [jaladhi_atmega2560.ino](../arduino/jaladhi_atmega2560/jaladhi_atmega2560.ino). Tidak memerlukan pustaka tambahan.

| Pin | Tersambung ke |
|---|---|
| 18 (TX1), 19 (RX1) | DI dan RO modul MAX485 |
| 22 | DE dan RE modul MAX485, digabung |
| 16 (TX2) | Ping2 kabel hijau (RX) |
| 17 (RX2) | Ping2 kabel putih (TX) |
| 13 | LED, berkedip bila ketiga sensor menjawab |

- Kedua sensor angin berada di satu jalur RS485: hijau ke A, biru ke B, cokelat ke 10–30 V, hitam ke GND.
- **Ganti dulu alamat salah satu sensor angin.** Keduanya keluar dari pabrik dengan alamat 1. Sambungkan sensor arah angin sendirian, kirim `alamat 2` dari Serial Monitor (115200 baud), lalu matikan dan nyalakan sensornya.
- Panah di dasar sensor arah angin harus menunjuk ke haluan.
- Ping2 bisa menarik 0,9 A sesaat. Beri 5 V sendiri, jangan dari pin 5 V Arduino.

Program ini baru diuji di komputer dengan tiruan sensor, termasuk 1 % byte rusak dan penggantian alamat: `python3 arduino/uji/uji.py`. Program ini belum pernah dikompilasi untuk ATmega2560, jadi periksa dulu dengan Arduino IDE.

## Yang perlu diperhatikan saat membangun

1. **LiDAR ini untuk dalam ruangan.** Begitu tertulis di datasheet-nya. Di model ada tudung percikan, tetapi untuk lepas pantai sebaiknya diganti tipe luar ruangan yang kedap air.
2. **Lima C920 pada satu hub USB 2.0** belum teruji di Jetson Nano. Mulailah dari 640 × 360 MJPEG dan periksa apakah kelima kamera bisa terbuka bersamaan.
3. **C920 tidak kedap air.** Rumah kameranya **(k)** masih harus dibuat atau dibeli.
4. **Kapal kecil di Indonesia umumnya tidak memancarkan AIS.** PM 18/2022 [18] mewajibkan AIS kelas B hanya untuk kapal ikan mulai 60 GT dan kapal penumpang serta barang nonkonvensi mulai 35 GT. Itu sebabnya kamera dan LiDAR tetap menjadi sensor utama.

## Sumber

1. [Datasheet RPLIDAR A2M12](https://cdn.robotshop.com/media/r/rpk/rb-rpk-22/pdf/rplidar-a2m12-360-laser-range-scanner-datasheet.pdf)
2. [Slamtec A2, spesifikasi](https://www.slamtec.com/en/Lidar/A2Spec)
3. [Logitech C920, spesifikasi](https://support.logi.com/hc/en-au/articles/360023307294-C920-Technical-Specifications)
4. [CubePilot HERE3](https://docs.cubepilot.org/user-guides/here-3/here-3-manual)
5. [ArduPilot, Pixhawk](https://ardupilot.org/copter/docs/common-pixhawk-overview.html)
6. [NVIDIA Jetson Nano](https://developer.nvidia.com/embedded/jetson-nano-developer-kit), massa dari [Waveshare](https://www.waveshare.com/jetson-nano-developer-kit.htm)
7. [Blue Robotics T200](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t200-thruster-r2-rp/)
8. [Data uji T200 10–20 V](https://cad.bluerobotics.com/T200-Public-Performance-Data-10-20V-September-2019.xlsx)
9. [Basic ESC](https://bluerobotics.com/store/thrusters/speed-controllers/besc30-r3/)
10. [Baterai 14,8 V 18 Ah](https://bluerobotics.com/store/comm-control-power/batteries/battery-li-4s-18ah-r3)
11. [Power Sense Module](https://bluerobotics.com/store/comm-control-power/control/psm-asm-r2-rp/)
12. [RS-FSJT-N01, halaman ESPHome](https://devices.esphome.io/devices/renke-rs-fsjt-n01-wind-speed)
13. [RS-FXJT-N01, halaman ESPHome](https://devices.esphome.io/devices/renke-rs-fxjt-n01-wind-direction)
14. [Ping2](https://bluerobotics.com/store/sonars/echosounders/ping-sonar-r2-rp/) dan [protokol Ping](https://docs.bluerobotics.com/ping-protocol/)
15. [FlySky FS-iA10B](https://www.flysky-cn.com/ia10b-canshu)
16. [item, profil 8 40x40 ringan](https://www.item24.com/en-id/perfil-8-40x40-4no-l-natural-48911)
17. [RS PRO, profil aluminium](https://docs.rs-online.com/a3d9/A700000016255280.pdf)
18. [PM 18/2022, BN 833/2022](https://www.peraturan.go.id/files/bn833-2022.pdf)

Sumber 12 dan 13 adalah catatan pemakai yang dikumpulkan ESPHome, bukan datasheet pabrik. Rumus galat anemometer ±(0,2 + 0,03 v) belum ada sumbernya, karena itu ditandai (k); halaman ESPHome menulis ±0,3 m/s.
