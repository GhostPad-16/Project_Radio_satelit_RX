# Receiver Final — Kelompok 3

ESP32 + E220-400T22D. Firmware `receiver.ino` (501 baris) menerima CSV radio, memvalidasi JSON dan CRC-16/MODBUS, menghitung metrik sesi, dan mengirim CSV 12 kolom ke USB serial.

## Persiapan
Arduino IDE, board ESP32 Dev Module, library ArduinoJson versi 7 (menggunakan `JsonDocument`), USB serial 115200 baud dengan New Line, UART radio 9600 baud 8N1.

| Pin modul | ESP32 / catu |
|---|---|
| TXD | GPIO16 (RX2) |
| RXD | GPIO17 (TX2) |
| M0 | GPIO25 |
| M1 | GPIO26 |
| AUX | GPIO27 |
| GND | Ground bersama |
| VCC | Catu stabil sesuai spesifikasi modul; panduan proyek menggunakan 5 V |

Firmware mengaktifkan packet RSSI pada alamat 0x05 mask 0x80 dan ambient RSSI pada 0x03 mask 0x20 secara sementara (C2), dengan verifikasi readback. Mode normal M0=M1=LOW. Konfigurasi RF kedua modul harus kompatibel; RX tidak otomatis menyamakan kanal/air rate/daya. Header lama tetap disertakan tetapi logika RX final ada langsung di `receiver.ino`; `RSSI_BYTE_WAIT_MS` pada header lama bukan timeout aktif (firmware final memakai jeda akhir frame 150 ms).

## Prosedur
1. Upload dan buka Serial Monitor. Pastikan `Ready: YES`, `PACKET RSSI: ON`, `AMBIENT RSSI: ON`.
2. Saat TX standby, lihat sequence TX dengan `STATUS`. Pada RX kirim `START,<sequence>`.
3. RX mengukur 10 sampel ambient (sekitar 10 detik). Tunggu `STATUS: SIAP MENERIMA DATA`. Jika gagal, sesi dibatalkan.
4. TX kirim `jarak,LOS` atau `jarak,NLOS` sesuai kondisi aktual. Target 10 paket. RX memeriksa format, header, kesesuaian field dan CRC.
5. Setelah TX selesai dan RX selesai menerima, kirim `END` pada RX. Simpan ringkasan akhir, termasuk paket gagal. Gunakan `STATUS` untuk statistik sementara; `DEBUG,ON/OFF` untuk detail diagnostik.

## Output
`seq_num,tick_ms,temp,hum,message,rssi_dBm,ambient_rssi_dBm,snr_est_dB,pdr_percent,plr_percent,throughput_bps,jitter_ms`

Hanya paket valid unik dalam sesi aktif menjadi baris CSV. Data invalid, di luar sesi dan duplikat tidak menghasilkan baris CSV. Baris `#` untuk diagnostik, termasuk `# CSV_HEADER`, `# SESSION_START` dan `# SESSION_END` yang diperlukan logger. Lihat `../docs/INTEGRASI_KELOMPOK_4.md` untuk kontrak persis dan `../docs/PANDUAN_KELOMPOK_5.md` untuk definisi metrik.

## Keterbatasan
Nilai RSSI 0x00 ditandai NA/indikasi saturasi; nilai mendekati 0 dBm tetap perlu validasi. SNR adalah estimasi selisih RSSI, bukan SNR demodulator. Paket awal pernah terpotong setelah cold boot; koneksi jumper pernah tidak stabil. Catat hasil gagal dan jangan memulai sesi bila perangkat belum siap.

## Dashboard
`logger_dashboard.py` adalah referensi lama untuk Kelompok 4, belum kompatibel penuh dan belum diuji end-to-end dengan firmware final. Jangan gunakan sebagai logger final sebelum masalah pada panduan integrasi ditangani.
