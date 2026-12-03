// CekKesuburanTanahNpkRs485 — Cek kesuburan tanah kebun dengan sensor NPK RS485
// ESP32 + sensor NPK RS485 (Modbus RTU) + modul MAX485 + LCD I2C 16x2 + buzzer
// ---------------------------------------------------------------------------
// Sayur di kebun bisa kerdil bukan karena kurang disiram, melainkan karena
// tanahnya kekurangan hara. Alat ini menusukkan sensor NPK ke tanah lalu
// membaca kadar tiga hara sekaligus — nitrogen (N), fosfor (P), dan kalium
// (K) — dalam miligram per kilogram (mg/kg), lalu menampilkannya di LCD.
//
// Sensor NPK memakai protokol Modbus RTU lewat RS485. Tidak ada library
// Modbus yang terinstal di sini, jadi protokolnya diimplementasikan mentah
// di bawah (kirim frame + CRC16 Modbus + parse respons) — tanpa library
// tambahan, dan cara kerjanya terlihat jelas di kode.
//
// Cara kerja: tiap 2 detik ESP32 mengirim satu permintaan Modbus function
// 0x03 (read holding registers) untuk 3 register sekaligus mulai 0x001E
// (N), 0x001F (P), 0x0020 (K). Sensor menjawab 6 byte data + CRC16.
// Ketiga angka ditampilkan di LCD (baris 1: N dan P, baris 2: K dan
// status). Kalau salah satu hara di bawah ambang, buzzer berbunyi dan
// LED merah menyala; kalau ketiganya cukup, LED hijau yang menyala.
// Bila USE_TELEGRAM 1, hasil ukur juga dikirim ke Telegram.
//
// Wiring (lihat schematic.png):
//   Sensor NPK RS485        A  -> A modul MAX485, B -> B modul MAX485
//                           VCC -> 12V (adaptor sendiri, lihat catatan)
//                           GND -> GND (gabung dengan GND ESP32)
//   Modul MAX485            RO -> GPIO16 (RX2 ESP32)
//                           DI -> GPIO17 (TX2 ESP32)
//                           DE + RE (digabung) -> GPIO4
//                           VCC -> 5V, GND -> GND
//   LCD 16x2 I2C (0x27)     SDA -> GPIO21, SCL -> GPIO22,
//                           VCC -> 5V, GND -> GND
//   Buzzer aktif HIGH       +  -> GPIO25, - -> GND
//   LED merah (seri 220 ohm) anoda -> GPIO33, katoda -> GND
//   LED hijau (seri 220 ohm) anoda -> GPIO32, katoda -> GND
//   ESP32                   VIN -> USB 5V
//
// CATATAN DAYA: sensor NPK RS485 umumnya dicatu 12-24 V (bukan 5 V).
// Beri sensor adaptor 12 V sendiri; JANGAN ambil dari pin 5V ESP32.
// Yang digabung hanya GND-nya, supaya sinyal RS485 punya acuan yang sama.
//
// Alamat register 0x001E-0x0020 adalah pemetaan standar sensor NPK RS485
// yang beredar (mis. JXBS-3001-NPK / RK520-05): 0x001E nitrogen, 0x001F
// fosfor, 0x0020 kalium, masing-masing 1 register 16-bit, satuan mg/kg.
// Cek datasheet sensor masing-masing sebelum pakai — sebagian sensor
// memakai alamat register berbeda.
//
// Library yang dipakai:
//   LiquidCrystal_I2C 1.1.2
//   UniversalTelegramBot 1.3.0 + ArduinoJson 6.21.5 (hanya bila USE_TELEGRAM 1)
// ---------------------------------------------------------------------------

// ------------------------- Saklar fitur ------------------------------------
// 1 = kirim hasil ukur ke Telegram (butuh WiFi + token bot), 0 = tanpa Telegram
#define USE_TELEGRAM 0

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

#if USE_TELEGRAM
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#endif

// ------------------------- Konfigurasi -------------------------------------
// Pin RS485 (modul MAX485). DE dan RE digabung ke satu pin: HIGH saat
// mengirim, LOW saat menerima (half-duplex).
constexpr uint8_t PIN_MAX485_DE_RE = 4;   // DE + RE modul MAX485
constexpr uint8_t PIN_UART_RX2     = 16;  // RX2 ESP32 <- RO MAX485
constexpr uint8_t PIN_UART_TX2     = 17;  // TX2 ESP32 -> DI MAX485

// Pin I2C (pin default Wire ESP32, dipakai LCD).
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;

// Pin alarm dan indikator (aktif HIGH).
constexpr uint8_t PIN_BUZZER    = 25;  // buzzer aktif HIGH
constexpr uint8_t PIN_LED_MERAH = 33;  // LED merah: ada hara kurang
constexpr uint8_t PIN_LED_HIJAU = 32;  // LED hijau: tanah subur

// Alamat I2C LCD (sebagian modul memakai 0x3F).
constexpr uint8_t ALAMAT_LCD = 0x27;
constexpr uint8_t LCD_KOLOM  = 16;
constexpr uint8_t LCD_BARIS  = 2;

// --- Modbus RTU (sensor NPK) ---
constexpr uint8_t  ALAMAT_SLAVE_NPK = 1;      // alamat slave default sensor
constexpr uint32_t BAUD_MODBUS      = 9600;   // baud sensor NPK
constexpr uint8_t  FUNGSI_BACA      = 0x03;   // read holding registers
constexpr uint16_t REGISTER_AWAL    = 0x001E; // register nitrogen
constexpr uint16_t JUMLAH_REGISTER  = 3;      // N, P, K sekaligus
constexpr uint8_t  PANJANG_RESPONS  = 11;     // 1+1+1+6+2 byte
constexpr uint16_t JEDA_ANTAR_BYTE_MS = 100;  // batas tunggu satu byte
constexpr uint16_t JEDA_SETELAH_KIRIM_MS = 10;  // jeda DE HIGH -> LOW

// Ambang hara cukup, dalam mg/kg (pedoman umum kesuburan tanah kebun).
// Di bawah ambang = kurang, buzzer + LED merah.
constexpr uint16_t AMBANG_NITROGEN_MGKG = 100;
constexpr uint16_t AMBANG_FOSFOR_MGKG   = 50;
constexpr uint16_t AMBANG_KALIUM_MGKG   = 100;

// Nilai maksimum sensor (0-1999 mg/kg); di luar ini dianggap data rusak.
constexpr uint16_t NILAI_MAKS_MGKG = 1999;

// Interval ukur dan tampil, dalam milidetik.
constexpr uint32_t INTERVAL_UKUR_MS = 2000;
constexpr uint32_t BAUD_SERIAL      = 115200;

#if USE_TELEGRAM
// Isi dengan data WiFi dan bot Telegram sendiri sebelum upload.
const char *WIFI_SSID = "NAMA_WIFI";
const char *WIFI_PASS = "PASSWORD_WIFI";
const char *BOT_TOKEN = "TOKEN_BOT_TELEGRAM";
const char *CHAT_ID   = "ID_CHAT_TELEGRAM";
#endif

// LCD 16x2 I2C.
LiquidCrystal_I2C lcd(ALAMAT_LCD, LCD_KOLOM, LCD_BARIS);

#if USE_TELEGRAM
WiFiClientSecure telegramClient;
UniversalTelegramBot bot(BOT_TOKEN, telegramClient);
#endif

// Hasil ukur terakhir (mg/kg) + penanda pernah berhasil dibaca.
uint16_t kadarNitrogenMgKg = 0;
uint16_t kadarFosforMgKg   = 0;
uint16_t kadarKaliumMgKg   = 0;
bool sensorPernahDibaca = false;
bool telegramTerkirim = false;  // kirim sekali per perubahan status

uint32_t waktuUkurTerakhirMs = 0;  // pencatat jadwal ukur

// ------------------------- Modbus RTU mentah -------------------------------
// Hitung CRC16 Modbus (polinomial 0xA001, nilai awal 0xFFFF) dari data.
// Dipakai untuk frame permintaan maupun untuk memeriksa respons sensor.
uint16_t hitungCrc16Modbus(const uint8_t *data, uint8_t panjang) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < panjang; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// Baca N, P, K dari sensor lewat Modbus RTU function 0x03.
// Mengirim frame: [slave][0x03][reg hi][reg lo][jumlah hi][jumlah lo][CRC lo][CRC hi]
// lalu menunggu respons 11 byte: [slave][0x03][6][N hi][N lo][P hi][P lo]
// [K hi][K lo][CRC lo][CRC hi], dan memeriksa CRC-nya.
// Mengembalikan true bila respons lengkap, CRC cocok, dan ketiga angka
// masuk akal (0-1999 mg/kg).
bool bacaNpk(uint16_t &nitrogen, uint16_t &fosfor, uint16_t &kalium) {
  uint8_t permintaan[8];
  permintaan[0] = ALAMAT_SLAVE_NPK;
  permintaan[1] = FUNGSI_BACA;
  permintaan[2] = static_cast<uint8_t>(REGISTER_AWAL >> 8);
  permintaan[3] = static_cast<uint8_t>(REGISTER_AWAL & 0xFF);
  permintaan[4] = static_cast<uint8_t>(JUMLAH_REGISTER >> 8);
  permintaan[5] = static_cast<uint8_t>(JUMLAH_REGISTER & 0xFF);
  const uint16_t crc = hitungCrc16Modbus(permintaan, 6);
  permintaan[6] = static_cast<uint8_t>(crc & 0xFF);  // CRC low dulu
  permintaan[7] = static_cast<uint8_t>(crc >> 8);

  // Bersihkan sisa byte lama, lalu kirim (DE/RE HIGH = mode kirim).
  while (Serial2.available()) {
    Serial2.read();
  }
  digitalWrite(PIN_MAX485_DE_RE, HIGH);
  Serial2.write(permintaan, sizeof(permintaan));
  Serial2.flush();
  delay(JEDA_SETELAH_KIRIM_MS);
  digitalWrite(PIN_MAX485_DE_RE, LOW);  // kembali ke mode terima

  // Tunggu respons 11 byte; gagal bila ada byte yang tidak kunjung datang.
  uint8_t respons[PANJANG_RESPONS];
  uint8_t diterima = 0;
  uint32_t batasTunggu = millis() + JEDA_ANTAR_BYTE_MS * PANJANG_RESPONS;
  while (diterima < PANJANG_RESPONS && millis() < batasTunggu) {
    if (Serial2.available()) {
      respons[diterima++] = static_cast<uint8_t>(Serial2.read());
      batasTunggu = millis() + JEDA_ANTAR_BYTE_MS;
    }
  }
  if (diterima != PANJANG_RESPONS) {
    Serial.println("NPK: respons tidak lengkap, cek wiring A/B MAX485!");
    return false;
  }

  // Periksa alamat slave, fungsi, dan jumlah byte data.
  if (respons[0] != ALAMAT_SLAVE_NPK || respons[1] != FUNGSI_BACA ||
      respons[2] != JUMLAH_REGISTER * 2) {
    Serial.println("NPK: format respons salah, dibuang.");
    return false;
  }

  // Periksa CRC16 (2 byte terakhir, low dulu).
  const uint16_t crcTerima =
      static_cast<uint16_t>(respons[9]) |
      (static_cast<uint16_t>(respons[10]) << 8);
  if (hitungCrc16Modbus(respons, 9) != crcTerima) {
    Serial.println("NPK: CRC tidak cocok, dibuang.");
    return false;
  }

  nitrogen = (static_cast<uint16_t>(respons[3]) << 8) | respons[4];
  fosfor   = (static_cast<uint16_t>(respons[5]) << 8) | respons[6];
  kalium   = (static_cast<uint16_t>(respons[7]) << 8) | respons[8];

  // Tolak angka di luar jangkauan sensor supaya data rusak tidak tampil.
  return nitrogen <= NILAI_MAKS_MGKG && fosfor <= NILAI_MAKS_MGKG &&
         kalium <= NILAI_MAKS_MGKG;
}

// ------------------------- Penilaian kesuburan -----------------------------
// True bila ada hara yang kurang (di bawah ambang); false bila ketiganya cukup.
bool adaHaraKurang(uint16_t nitrogen, uint16_t fosfor, uint16_t kalium) {
  return nitrogen < AMBANG_NITROGEN_MGKG || fosfor < AMBANG_FOSFOR_MGKG ||
         kalium < AMBANG_KALIUM_MGKG;
}

// Sebutkan hara yang kurang, dipisah koma ("N, P" / "K" / "tidak ada").
void sebutHaraKurang(uint16_t nitrogen, uint16_t fosfor, uint16_t kalium,
                     char *teks, uint8_t ukuranTeks) {
  teks[0] = '\0';
  if (nitrogen < AMBANG_NITROGEN_MGKG) {
    strncat(teks, "N", ukuranTeks - strlen(teks) - 1);
  }
  if (fosfor < AMBANG_FOSFOR_MGKG) {
    if (teks[0] != '\0') {
      strncat(teks, ", ", ukuranTeks - strlen(teks) - 1);
    }
    strncat(teks, "P", ukuranTeks - strlen(teks) - 1);
  }
  if (kalium < AMBANG_KALIUM_MGKG) {
    if (teks[0] != '\0') {
      strncat(teks, ", ", ukuranTeks - strlen(teks) - 1);
    }
    strncat(teks, "K", ukuranTeks - strlen(teks) - 1);
  }
}

// ------------------------- Tampilan ----------------------------------------
// Tulis hasil ukur + status ke LCD (baris 1: N dan P, baris 2: K dan status)
// dan ke Serial. Buzzer + LED merah menyala bila ada hara kurang,
// LED hijau bila tanah subur.
void tampilkanHasil(uint16_t nitrogen, uint16_t fosfor, uint16_t kalium) {
  const bool kurang = adaHaraKurang(nitrogen, fosfor, kalium);
  char baris1[LCD_KOLOM + 1];
  char baris2[LCD_KOLOM + 1];
  snprintf(baris1, sizeof(baris1), "N:%u P:%u", nitrogen, fosfor);
  snprintf(baris2, sizeof(baris2), "K:%u %s", kalium,
           kurang ? "KURANG" : "SUBUR");

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(baris1);
  lcd.setCursor(0, 1);
  lcd.print(baris2);

  digitalWrite(PIN_BUZZER, kurang ? HIGH : LOW);
  digitalWrite(PIN_LED_MERAH, kurang ? HIGH : LOW);
  digitalWrite(PIN_LED_HIJAU, kurang ? LOW : HIGH);

  Serial.print("NPK: N=");
  Serial.print(nitrogen);
  Serial.print(" P=");
  Serial.print(fosfor);
  Serial.print(" K=");
  Serial.print(kalium);
  Serial.print(" mg/kg -> ");
  if (kurang) {
    char haraKurang[16];
    sebutHaraKurang(nitrogen, fosfor, kalium, haraKurang, sizeof(haraKurang));
    Serial.print("KURANG (");
    Serial.print(haraKurang);
    Serial.println(")");
  } else {
    Serial.println("SUBUR");
  }
}

#if USE_TELEGRAM
// Kirim hasil ukur ke Telegram (sekali per perubahan status, supaya tidak
// membanjiri chat bila tanah terus-menerus kurang).
void kirimTelegram(uint16_t nitrogen, uint16_t fosfor, uint16_t kalium) {
  const bool kurang = adaHaraKurang(nitrogen, fosfor, kalium);
  if (telegramTerkirim == kurang) {
    return;  // status sama seperti pengiriman terakhir, tidak usah kirim lagi
  }
  telegramTerkirim = kurang;

  char pesan[200];
  if (kurang) {
    char haraKurang[16];
    sebutHaraKurang(nitrogen, fosfor, kalium, haraKurang, sizeof(haraKurang));
    snprintf(pesan, sizeof(pesan),
             "Tanah kebun KURANG hara (%s)! N=%u, P=%u, K=%u mg/kg. "
             "Saatnya tambah pupuk.",
             haraKurang, nitrogen, fosfor, kalium);
  } else {
    snprintf(pesan, sizeof(pesan),
             "Tanah kebun SUBUR. N=%u, P=%u, K=%u mg/kg. "
             "Belum perlu tambah pupuk.",
             nitrogen, fosfor, kalium);
  }
  if (bot.sendMessage(CHAT_ID, pesan, "")) {
    Serial.println("Telegram terkirim.");
  } else {
    Serial.println("Telegram gagal, cek WiFi dan token bot.");
  }
}
#endif

// ------------------------- setup / loop ------------------------------------
void setup() {
  Serial.begin(BAUD_SERIAL);
  delay(500);

  pinMode(PIN_MAX485_DE_RE, OUTPUT);
  digitalWrite(PIN_MAX485_DE_RE, LOW);  // mulai di mode terima
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_MERAH, OUTPUT);
  pinMode(PIN_LED_HIJAU, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED_MERAH, LOW);
  digitalWrite(PIN_LED_HIJAU, LOW);

  // Serial2 (HardwareSerial) untuk Modbus RS485: RX2 GPIO16, TX2 GPIO17.
  Serial2.begin(BAUD_MODBUS, SERIAL_8N1, PIN_UART_RX2, PIN_UART_TX2);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Cek hara tanah");
  lcd.setCursor(0, 1);
  lcd.print("NPK RS485...");

#if USE_TELEGRAM
  telegramClient.setInsecure();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi tersambung: ");
  Serial.println(WiFi.localIP());
#endif

  Serial.println("Cek kesuburan tanah NPK siap.");
}

void loop() {
  // Ukur tiap 2 detik, tanpa delay() supaya loop tetap responsif.
  const uint32_t sekarang = millis();
  if (sekarang - waktuUkurTerakhirMs < INTERVAL_UKUR_MS) {
    return;
  }
  waktuUkurTerakhirMs = sekarang;

  uint16_t nitrogen = 0, fosfor = 0, kalium = 0;
  if (!bacaNpk(nitrogen, fosfor, kalium)) {
    // Sensor belum menjawab (mis. belum ditancap atau wiring A/B terbalik):
    // LCD tetap di pesan tunggu, alarm mati.
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_LED_MERAH, LOW);
    digitalWrite(PIN_LED_HIJAU, LOW);
    if (!sensorPernahDibaca) {
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Sensor NPK");
      lcd.setCursor(0, 1);
      lcd.print("tidak menjawab..");
    }
    return;
  }

  kadarNitrogenMgKg = nitrogen;
  kadarFosforMgKg   = fosfor;
  kadarKaliumMgKg   = kalium;
  sensorPernahDibaca = true;
  tampilkanHasil(nitrogen, fosfor, kalium);

#if USE_TELEGRAM
  kirimTelegram(nitrogen, fosfor, kalium);
#endif
}
