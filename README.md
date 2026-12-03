# Cek Kesuburan Tanah Kebun — Sensor NPK RS485 + ESP32 + LCD I2C

Sayur di kebun bisa kerdil bukan karena kurang disiram, melainkan karena
tanahnya kekurangan hara. Alat ini menusukkan sensor NPK ke tanah lalu
membaca kadar tiga hara sekaligus — nitrogen (N), fosfor (P), dan kalium
(K) — dalam miligram per kilogram (mg/kg), lalu menampilkannya di LCD.

> 🎥 **Video demo (YouTube Shorts):** https://youtube.com/shorts/57i0wfabMcI

## Angka yang dipakai alat ini

- Sensor NPK tanah RS485 (tipe umum yang beredar, mis. JXBS-3001-NPK):
  protokol **Modbus RTU**, alamat slave default **1**, baud **9600**,
  8N1, function **0x03** (read holding registers). Register **0x001E**
  = nitrogen, **0x001F** = fosfor, **0x0020** = kalium, masing-masing
  1 register 16-bit, satuan **mg/kg** (0-1999 mg/kg). Alamat register
  0x001E-0x0020 adalah pemetaan standar yang dipakai sebagian besar
  sensor NPK RS485 di pasaran — cek datasheet sensor masing-masing
  sebelum pakai.
- MAX485: transceiver RS485 half-duplex; DE dan RE digabung ke satu pin
  GPIO (HIGH = kirim, LOW = terima). A/B sensor ke A/B modul.
- Ambang hara cukup (pedoman umum kesuburan tanah kebun, mg/kg):
  nitrogen di atas **100**, fosfor di atas **50**, kalium di atas
  **100**. Di bawah ambang = kurang, buzzer + LED merah; ketiganya di
  atas ambang = subur, LED hijau.
- LCD 16x2 I2C alamat 0x27 (sebagian modul 0x3F), SDA GPIO21, SCL GPIO22.
- Pengukuran dan tampilan tiap **2 detik**.

## Cara kerja

Tiap 2 detik ESP32 mengirim satu permintaan Modbus function 0x03 untuk
3 register sekaligus mulai 0x001E (N), 0x001F (P), 0x0020 (K). Sensor
menjawab 6 byte data + CRC16. Tidak ada library Modbus yang dipakai —
protokolnya diimplementasikan mentah di sketch (kirim frame + CRC16
Modbus + parse respons), jadi cara kerjanya terlihat jelas di kode.

Frame permintaan: alamat slave (1 byte) + function (1 byte) + alamat
register (2 byte) + jumlah register (2 byte) + CRC16 Modbus (2 byte,
low dulu). Respons: alamat + function + jumlah byte data + data + CRC16.
CRC16 polinomial 0xA001, nilai awal 0xFFFF. Respons yang CRC-nya tidak
cocok atau angkanya di luar 0-1999 mg/kg dibuang.

Hasilnya tampil di LCD: baris 1 N dan P, baris 2 K dan status (SUBUR
atau KURANG). Kalau salah satu hara di bawah ambang, buzzer berbunyi
dan LED merah menyala; kalau ketiganya cukup, LED hijau yang menyala.
Bila `USE_TELEGRAM` 1, hasil ukur juga dikirim ke Telegram (sekali per
perubahan status).

## Wiring

| Komponen | Pin modul | ESP32 / lain |
|---|---|---|
| Sensor NPK RS485 | A | A modul MAX485 |
| Sensor NPK RS485 | B | B modul MAX485 |
| Sensor NPK RS485 | VCC | Adaptor 12V sendiri |
| Sensor NPK RS485 | GND | GND |
| Modul MAX485 | RO | GPIO16 (RX2) |
| Modul MAX485 | DI | GPIO17 (TX2) |
| Modul MAX485 | DE + RE (digabung) | GPIO4 |
| Modul MAX485 | VCC | 5V |
| Modul MAX485 | GND | GND |
| LCD 16x2 I2C (0x27) | SDA | GPIO21 |
| LCD 16x2 I2C (0x27) | SCL | GPIO22 |
| LCD 16x2 I2C (0x27) | VCC | 5V |
| LCD 16x2 I2C (0x27) | GND | GND |
| Buzzer aktif HIGH | + | GPIO25 |
| Buzzer aktif HIGH | - | GND |
| LED merah (seri 220 ohm) | Anoda | GPIO33 |
| LED merah (seri 220 ohm) | Katoda | GND |
| LED hijau (seri 220 ohm) | Anoda | GPIO32 |
| LED hijau (seri 220 ohm) | Katoda | GND |
| ESP32 | VIN | USB 5V |

Skema lengkap: [schematic.png](schematic.png)

> Sensor NPK RS485 umumnya dicatu 12-24 V (bukan 5 V). Beri sensor
> adaptor 12 V sendiri; JANGAN ambil dari pin 5V ESP32. Yang digabung
> hanya GND-nya, supaya sinyal RS485 punya acuan yang sama.

## Konfigurasi

Semua pengaturan ada di bagian atas sketch, tanpa magic number:

- `USE_TELEGRAM` — 0 tanpa Telegram (default), 1 kirim hasil ukur ke
  Telegram (isi `WIFI_SSID`, `WIFI_PASS`, `BOT_TOKEN`, `CHAT_ID`).
- `ALAMAT_SLAVE_NPK` — 1 (alamat slave default sensor).
- `BAUD_MODBUS` — 9600, `REGISTER_AWAL` — 0x001E, `JUMLAH_REGISTER` — 3.
- `AMBANG_NITROGEN_MGKG` — 100, `AMBANG_FOSFOR_MGKG` — 50,
  `AMBANG_KALIUM_MGKG` — 100.
- `INTERVAL_UKUR_MS` — 2000 (ukur dan tampil tiap 2 detik).
- `ALAMAT_LCD` — 0x27 (sebagian modul memakai 0x3F).

## Compile terverifikasi

Diuji dengan arduino-cli 1.6.0, ESP32 core 4.0.0, board esp32:esp32:esp32:

| Varian | Flash | RAM |
|---|---|---|
| Tanpa Telegram (`USE_TELEGRAM 0`) | 317.813 byte (24% dari 1.310.720) | 24.624 byte (7% dari 327.680) |
| Dengan Telegram (`USE_TELEGRAM 1`) | 1.090.581 byte (83% dari 1.310.720) | 51.920 byte (15% dari 327.680) |

Sketch 14.853 byte.

## Library yang dipakai

Semua ada di folder [libraries/](libraries/) (folder library di top-level
zip, tinggal ekstrak ke folder libraries Arduino):

- LiquidCrystal_I2C 1.1.2
- UniversalTelegramBot 1.3.0 (hanya bila `USE_TELEGRAM` 1)
- ArduinoJson 6.21.5 (hanya bila `USE_TELEGRAM` 1)

## Lisensi

MIT — lihat [LICENSE](LICENSE).
