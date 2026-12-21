#  Door Counter Node — ESP32-S3 Low-Power Sensor

Node sensor hemat energi berbasis **ESP32-S3-DevKitC-1** dan sensor magnetik **MC-38** untuk menghitung jumlah pembukaan pintu, ditenagai **2× baterai AA Alkaline** tanpa regulator eksternal.

Proyek akhir mata kuliah Sistem Tertanam, Departemen Teknik Komputer, Institut Teknologi Sepuluh Nopember (ITS), Semester Ganjil 2026/2027.

##  Fitur Utama

- **Event-driven deep-sleep**: perangkat tidur dan bangun hanya saat pintu dibuka (interupsi EXT1).
- **Light-sleep debounce**: jendela debounce 50 ms dan menunggu pintu tertutup dengan arus lebih rendah.
- **BLE on-demand**: radio BLE hanya aktif 60 detik, dipicu buka–tutup pintu 3× dalam 6 detik atau tombol BOOT.
- **Penyimpanan data aman**: hitungan disimpan di RTC memory dan disinkronkan ke NVS (setiap 5 kejadian, setiap 1 jam, atau saat sesi BLE berakhir).
- **Pemantauan lewat HP**: aplikasi Bluetooth Electronics (profil HM-10, UUID FFE0/FFE1) dengan tombol reset, simpan paksa, dan deep-sleep.

##  Komponen

| Komponen | Jumlah |
|---|---|
| ESP32-S3-DevKitC-1 | 1 |
| Magnetic Door Switch MC-38 (NC) | 1 set |
| Baterai AA Alkaline + holder 2× AA | 2 sel |
| Breadboard & kabel jumper | 1 set |

## Pengawatan

| Komponen | Pin ESP32-S3 |
|---|---|
| MC-38 kabel 1 | GPIO 4 (internal pull-up) |
| MC-38 kabel 2 | GND |
| Baterai (+) | 3V3 |
| Baterai (−) | GND |
| Tombol BOOT | GPIO 0 (EXT0, pemicu BLE) |

> Lepas baterai saat memprogram via USB-C, dan cabut USB-C saat menguji dengan baterai.

##  Lingkungan Pengembangan

- Visual Studio Code + PlatformIO
- Board `esp32-s3-devkitc-1`, framework Arduino-ESP32 core 3.x
- Hanya pustaka bawaan core (tanpa library pihak ketiga)
- Serial Monitor 115200 bps

##  Hasil Singkat

| Fase | Arus terukur |
|---|---|
| Active (80 MHz) | 32 mA |
| Light-Sleep | 6 mA |
| Deep-Sleep | 3 mA |

Dengan asumsi 50 pembukaan pintu per hari, arus rata-rata ≈ **3,012 mA**, sehingga baterai 2000 mAh bertahan sekitar **27,67 hari** (ideal), atau ±10,6× lebih awet dibanding operasi aktif terus-menerus.

> Arus deep-sleep masih 3 mA karena LED daya, LED RGB, dan regulator pada development board. Dengan PCB kustom tanpa komponen tersebut, arus ditargetkan < 20 µA.

##  Demo

[Video demo](https://drive.google.com/file/d/1EOovIOzlHs5qb9mNerMpsorMhCQPa-c-/view?usp=sharing)

## Tim

| Nama | NRP |
|---|---|
| Riggy Fahmi Abyan | 5024241045 |
| Nayaka Shafarrel Razaan Nalaprassya | 5024241057 |

