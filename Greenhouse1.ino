  // ============================================================
  // IoT Greenhouse Monitor + Auto Irrigation
  // ESP32 Asterion
  // Sensor  : DHT22, Soil Moisture (DIGITAL - GPIO32), BH1750
  // Aktuator: Relay Pompa (Active LOW - GPIO19)
  // LED     : Merah (kedip alarm), Hijau (normal), Biru (pompa)
  //           LED Builtin ESP (indikator WiFi)
  // Output  : OLED, Buzzer, Google Sheets
  // Library OLED: U8g2
  // ============================================================

  #include <DHT.h>
  #include <Wire.h>
  #include <U8g2lib.h>
  #include <BH1750.h>
  #include <WiFi.h>
  #include <HTTPClient.h>

  // ============================================================
  // KONFIGURASI PIN
  // ============================================================
  #define PIN_DHT           4
  #define PIN_SOIL          32    // Digital Input (D0 dari modul sensor)
  #define PIN_RELAY         19
  #define PIN_BUZZER        26
  #define PIN_LED_MERAH     27
  #define PIN_LED_HIJAU     14
  #define PIN_LED_BIRU      13
  #define LED_BUILTIN_ESP   2
  #define I2C_SDA           21
  #define I2C_SCL           22

  // ============================================================
  // KONFIGURASI SENSOR & DISPLAY
  // ============================================================
  #define DHT_TYPE    DHT22
  #define OLED_WIDTH  128
  #define OLED_HEIGHT 64
  #define OLED_ADDR   0x3C
  #define BH1750_ADDR 0x23

  DHT dht(PIN_DHT, DHT_TYPE);
  BH1750 lightMeter(BH1750_ADDR);

  // >> Untuk SH1106 128x64:
  U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL, I2C_SDA);
  // >> Untuk SSD1306 128x64 (uncomment jika pakai SSD1306):
  // U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL, I2C_SDA);

  // ============================================================
  // KONFIGURASI WIFI & GOOGLE SHEETS
  // ============================================================
  const char* WIFI_SSID     = "di";
  const char* WIFI_PASSWORD = "Mizeraldi";
  const char* SHEET_URL     = "https://script.google.com/macros/s/AKfycbxGwQE3JcUHR1GNuUsQ2GHON1Fq9ozFAUGg7N25JB_d9S3saDnURhOUh4j7t8Nar0IV/exec";

  // ============================================================
  // THRESHOLD SOIL MOISTURE (DIGITAL)
  // ============================================================
  // Sensor digital soil moisture output D0:
  //   HIGH (1) = tanah KERING  -> relay ON  (pompa menyiram)
  //   LOW  (0) = tanah BASAH   -> relay OFF (pompa berhenti)
  //
  // Jika logika terbalik (modul sensor berbeda), tukar:
  //   #define SOIL_DIGITAL_KERING  LOW
  //   #define SOIL_DIGITAL_BASAH   HIGH
  //
  // Kalibrasi: putar potensio di modul sensor sampai LED indikator
  // modul menyala saat tanah kering dan mati saat tanah cukup basah.
  //
  #define SOIL_DIGITAL_KERING   HIGH   // 1 -> pompa ON
  #define SOIL_DIGITAL_BASAH    LOW    // 0 -> pompa OFF

  // ============================================================
  // THRESHOLD SENSOR LAINNYA
  // ============================================================
  const float SUHU_PANAS_TERIK   = 32.0;    // Celcius, suhu darurat pompa
  const float SUHU_POMPA_OFF     = 28.0;    // Celcius, batas aman matikan pompa darurat
  const float SUHU_FROST         = 15.0;    // Celcius, batas frost
  const float HUMI_JAMUR         = 85.0;    // %, batas risiko jamur
  const float CAHAYA_KURANG      = 1000.0;  // lux, cahaya terlalu redup
  const float CAHAYA_LEBIH       = 60000.0; // lux, cahaya terlalu terang
  const unsigned long DURASI_PANAS = 5000;  // ms, delay timer suhu panas terik

  // ============================================================
  // DURASI ALARM PRA-SIRAM
  // Sebelum pompa menyala, sistem alarm selama 8 detik:
  // LED merah kedip cepat + buzzer tit tiap ~1.2 detik
  // ============================================================
  const unsigned long DURASI_ALARM_PRA_SIRAM = 8000; // ms

  // ============================================================
  // VARIABEL GLOBAL
  // ============================================================
  float  suhu           = 0;
  float  kelembaban     = 0;
  int    statusTanah    = 0;    // hasil digitalRead: 0=basah, 1=kering
  float  nilaiCahaya    = 0;
  bool   pompaNyala     = false;
  bool   statusAlarm    = false;
  String kondisiTanaman = "";
  String alasanPompa    = "";
  String statusPompa    = "STANDBY";

  // Buffer moving average untuk suhu, humi, cahaya
  const int BUFFER_SIZE = 5;
  float bufferSuhu[BUFFER_SIZE]   = {0};
  float bufferHumi[BUFFER_SIZE]   = {0};
  float bufferCahaya[BUFFER_SIZE] = {0};
  int   bufferIndex = 0;

  unsigned long waktuSensor     = 0;
  unsigned long waktuSheets     = 0;
  unsigned long waktuPanasMulai = 0;
  unsigned long waktuKedipLED   = 0;
  bool          panasTerikTimer  = false;
  bool          statusKedipMerah = false;

  // --- Variabel Alarm Pra-Siram ---
  bool          sedangAlarmPraSiram = false;  // flag fase alarm 8 detik
  unsigned long waktuAlarmPraSiram  = 0;      // kapan alarm pra-siram dimulai
  String        alasanPraSiram      = "";     // alasan diteruskan ke pompa
  unsigned long lastBuzzerPra       = 0;      // timer buzzer pra-siram
  unsigned long lastOledPra         = 0;      // timer OLED countdown

  const long INTERVAL_SENSOR      = 2000;
  const long INTERVAL_SHEETS      = 2000;
  const long INTERVAL_KEDIP       = 300;    // kedip normal alarm
  const long INTERVAL_KEDIP_CEPAT = 100;   // kedip cepat alarm pra-siram

  static int halamanOLED = 0;

  // ============================================================
  // SETUP
  // ============================================================
  void setup() {
    Serial.begin(115200);
    Serial.println("====================================");
    Serial.println("  Greenhouse IoT + Auto Irrigation  ");
    Serial.println("====================================");

    pinMode(PIN_RELAY,        OUTPUT);
    pinMode(PIN_BUZZER,       OUTPUT);
    pinMode(PIN_LED_MERAH,    OUTPUT);
    pinMode(PIN_LED_HIJAU,    OUTPUT);
    pinMode(PIN_LED_BIRU,     OUTPUT);
    pinMode(LED_BUILTIN_ESP,  OUTPUT);
    pinMode(PIN_SOIL,         INPUT);   // Digital Input dari modul sensor

    // Kondisi awal aman: relay OFF
    digitalWrite(PIN_RELAY,       LOW);
    digitalWrite(PIN_BUZZER,      LOW);
    digitalWrite(PIN_LED_MERAH,   LOW);
    digitalWrite(PIN_LED_HIJAU,   LOW);
    digitalWrite(PIN_LED_BIRU,    LOW);
    digitalWrite(LED_BUILTIN_ESP, LOW);

    Wire.begin(I2C_SDA, I2C_SCL);
    dht.begin();
    Serial.println("[OK] DHT22  -> GPIO4");

    u8g2.begin();
    u8g2.setFont(u8g2_font_5x7_tf);
    Serial.println("[OK] OLED U8g2 -> GPIO21/22");

    if (!lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE)) {
      Serial.println("[ERROR] BH1750 gagal!");
    } else {
      Serial.println("[OK] BH1750 -> GPIO21/22");
    }

    Serial.println("[OK] Soil   -> GPIO32 (DIGITAL)");
    Serial.println("[OK] Relay  -> GPIO19 (Active LOW)");
    Serial.println("[OK] LED Merah->GPIO27 | Hijau->GPIO14 | Biru->GPIO13");
    Serial.println("[INFO] Soil threshold: KERING=HIGH(1), BASAH=LOW(0)");

    // Tampil layar boot OLED
    tampilBoot();

    // Welcome sequence: melodi buzzer + LED kedip
    welcomeSequence();

    // Konek WiFi
    hubungWifi();

    digitalWrite(PIN_LED_HIJAU, HIGH);
    Serial.println("[STANDBY] Sistem siap, LED Hijau ON.");
  }

  // ============================================================
  // LOOP UTAMA
  // ============================================================
  void loop() {
    unsigned long sekarang = millis();

    // Proses alarm pra-siram (non-blocking, selalu dicek)
    prosesAlarmPraSiram();

    if (sekarang - waktuSensor >= INTERVAL_SENSOR) {
      waktuSensor = sekarang;
      bacaSensor();
      hitungMovingAvg();
      cekLogikaPompa();
      cekAlarm();
      tampilOLED();
      kirimSerial();
    }

    kelopLEDMerah();

    if (sekarang - waktuSheets >= INTERVAL_SHEETS) {
      waktuSheets = sekarang;
      if (WiFi.status() == WL_CONNECTED) {
        kirimGoogleSheets();
      } else {
        Serial.println("[WARN] WiFi terputus, skip kirim Sheets.");
        digitalWrite(LED_BUILTIN_ESP, LOW);
      }
    }
  }

  // ============================================================
  // FUNGSI: WELCOME SEQUENCE
  // Buzzer: melodi tit-tit-tit-tit-TIIIIT (naik, diakhiri nada panjang)
  // LED   : bergantian merah-hijau-biru, lalu semua menyala bersamaan
  // ============================================================
  void welcomeSequence() {
    Serial.println("[BOOT] Welcome sequence...");

    // --- Fase 1: LED bergiliran cepat 3 putaran ---
    for (int i = 0; i < 3; i++) {
      digitalWrite(PIN_LED_MERAH, HIGH); delay(70);
      digitalWrite(PIN_LED_MERAH, LOW);
      digitalWrite(PIN_LED_HIJAU, HIGH); delay(70);
      digitalWrite(PIN_LED_HIJAU, LOW);
      digitalWrite(PIN_LED_BIRU,  HIGH); delay(70);
      digitalWrite(PIN_LED_BIRU,  LOW);
      delay(30);
    }

    delay(80);

    // --- Fase 2: Melodi welcome ---
    // Nada 1: pendek - LED merah
    digitalWrite(PIN_LED_MERAH, HIGH);
    digitalWrite(PIN_BUZZER, HIGH); delay(70);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_LED_MERAH, LOW);
    delay(70);

    // Nada 2: pendek - LED hijau
    digitalWrite(PIN_LED_HIJAU, HIGH);
    digitalWrite(PIN_BUZZER, HIGH); delay(70);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_LED_HIJAU, LOW);
    delay(70);

    // Nada 3: pendek - LED biru
    digitalWrite(PIN_LED_BIRU, HIGH);
    digitalWrite(PIN_BUZZER, HIGH); delay(70);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_LED_BIRU, LOW);
    delay(50);

    // Nada 4: lebih pendek - LED merah+hijau
    digitalWrite(PIN_LED_MERAH, HIGH);
    digitalWrite(PIN_LED_HIJAU, HIGH);
    digitalWrite(PIN_BUZZER, HIGH); delay(55);
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_LED_MERAH, LOW);
    digitalWrite(PIN_LED_HIJAU, LOW);
    delay(40);

    // Nada 5: PANJANG - semua LED nyala = "SELAMAT DATANG!"
    digitalWrite(PIN_LED_MERAH, HIGH);
    digitalWrite(PIN_LED_HIJAU, HIGH);
    digitalWrite(PIN_LED_BIRU,  HIGH);
    digitalWrite(PIN_BUZZER, HIGH); delay(450);
    digitalWrite(PIN_BUZZER, LOW);

    // Fade out LED satu per satu
    delay(100); digitalWrite(PIN_LED_MERAH, LOW);
    delay(100); digitalWrite(PIN_LED_BIRU,  LOW);
    delay(100); digitalWrite(PIN_LED_HIJAU, LOW);
    delay(120);

    // --- Fase 3: Dua kedip hijau konfirmasi sistem OK ---
    for (int i = 0; i < 2; i++) {
      digitalWrite(PIN_LED_HIJAU, HIGH); delay(60);
      digitalWrite(PIN_LED_HIJAU, LOW);  delay(60);
    }

    delay(200);
    Serial.println("[BOOT] Welcome selesai.");
  }

  // ============================================================
  // FUNGSI: BACA SEMUA SENSOR
  // ============================================================
  void bacaSensor() {
    float bacaSuhu = dht.readTemperature();
    float bacaHumi = dht.readHumidity();

    if (!isnan(bacaSuhu) && !isnan(bacaHumi)) {
      bufferSuhu[bufferIndex] = bacaSuhu;
      bufferHumi[bufferIndex] = bacaHumi;
    } else {
      Serial.println("[WARN] Gagal baca DHT22.");
    }

    // Soil Moisture DIGITAL: HIGH=kering, LOW=basah
    statusTanah = digitalRead(PIN_SOIL);
    Serial.print("[SOIL] Digital = ");
    Serial.println(statusTanah == HIGH ? "KERING (1)" : "BASAH (0)");

    float bacaCahaya = lightMeter.readLightLevel();
    if (bacaCahaya >= 0) {
      bufferCahaya[bufferIndex] = bacaCahaya;
    }

    bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  }

  // ============================================================
  // FUNGSI: MOVING AVERAGE
  // ============================================================
  void hitungMovingAvg() {
    float tS = 0, tH = 0, tC = 0;
    for (int i = 0; i < BUFFER_SIZE; i++) {
      tS += bufferSuhu[i];
      tH += bufferHumi[i];
      tC += bufferCahaya[i];
    }
    suhu        = tS / BUFFER_SIZE;
    kelembaban  = tH / BUFFER_SIZE;
    nilaiCahaya = tC / BUFFER_SIZE;
  }

  // ============================================================
  // FUNGSI: MULAI ALARM PRA-SIRAM
  // Dipanggil sekali saat kondisi kering/panas terdeteksi.
  // Pompa BELUM nyala — sistem alarm 8 detik dulu.
  // ============================================================
  void mulaiAlarmPraSiram(String alasan) {
    if (sedangAlarmPraSiram || pompaNyala) return;

    sedangAlarmPraSiram = true;
    waktuAlarmPraSiram  = millis();
    lastBuzzerPra       = millis();
    lastOledPra         = millis();
    alasanPraSiram      = alasan;

    Serial.println("============================================");
    Serial.println("[ALARM PRA-SIRAM] MULAI! Pompa nyala setelah 8 detik.");
    Serial.println("[ALARM PRA-SIRAM] Alasan: " + alasan);
    Serial.println("============================================");

    // Matikan LED hijau & biru, siapkan mode alarm
    digitalWrite(PIN_LED_HIJAU, LOW);
    digitalWrite(PIN_LED_BIRU,  LOW);

    // Bunyi awal: 3 bunyi pendek sebagai peringatan pertama
    for (int i = 0; i < 3; i++) {
      digitalWrite(PIN_LED_MERAH, HIGH);
      digitalWrite(PIN_BUZZER, HIGH); delay(250);
      digitalWrite(PIN_BUZZER, LOW);
      digitalWrite(PIN_LED_MERAH, LOW);
      delay(120);
    }
  }

  // ============================================================
  // FUNGSI: PROSES ALARM PRA-SIRAM (non-blocking di loop)
  // Selama 8 detik: LED merah kedip cepat + buzzer periodik
  // Setelah 8 detik: pompa dinyalakan otomatis
  // ============================================================
  void prosesAlarmPraSiram() {
    if (!sedangAlarmPraSiram) return;

    unsigned long sekarang = millis();
    unsigned long selang   = sekarang - waktuAlarmPraSiram;

    if (selang < DURASI_ALARM_PRA_SIRAM) {
      // --- Kedip LED merah cepat ---
      if (sekarang - waktuKedipLED >= INTERVAL_KEDIP_CEPAT) {
        waktuKedipLED    = sekarang;
        statusKedipMerah = !statusKedipMerah;
        digitalWrite(PIN_LED_MERAH, statusKedipMerah ? HIGH : LOW);
      }

      // --- Buzzer tit tiap 1.2 detik ---
      if (sekarang - lastBuzzerPra >= 1200) {
        lastBuzzerPra = sekarang;
        digitalWrite(PIN_BUZZER, HIGH);
        delay(160);
        digitalWrite(PIN_BUZZER, LOW);
      }

      // --- Update OLED countdown tiap 0.5 detik ---
      if (sekarang - lastOledPra >= 500) {
        lastOledPra = sekarang;
        int countdown = (int)((DURASI_ALARM_PRA_SIRAM - selang) / 1000) + 1;
        tampilOLEDAlarmPraSiram(countdown);
      }

    } else {
      // --- 8 detik selesai: nyalakan pompa ---
      sedangAlarmPraSiram = false;
      statusKedipMerah    = false;
      digitalWrite(PIN_LED_MERAH, LOW);
      digitalWrite(PIN_BUZZER,    LOW);

      Serial.println("[ALARM PRA-SIRAM] Selesai. Pompa dinyalakan sekarang!");
      nyalakanPompa(alasanPraSiram);
      alasanPraSiram = "";
    }
  }

  // ============================================================
  // FUNGSI: TAMPIL OLED COUNTDOWN ALARM PRA-SIRAM
  // ============================================================
  void tampilOLEDAlarmPraSiram(int detik) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_5x7_tf);

    u8g2.drawStr(0, 7, "== GREENHOUSE MONITOR ==");
    u8g2.drawHLine(0, 9, 128);

    u8g2.drawStr(10, 22, "!! PERINGATAN !!");
    u8g2.drawStr(0,  32, "Kondisi kritis!");
    u8g2.drawStr(0,  42, "Penyiraman segera.");

    char buf[28];
    snprintf(buf, sizeof(buf), "Mulai dalam : %d detik", detik);
    u8g2.drawStr(0, 52, buf);

    u8g2.drawHLine(0, 54, 128);
    u8g2.drawStr(0, 63, "!! ALARM PRA-SIRAM !!");
    u8g2.sendBuffer();
  }

  // ============================================================
  // FUNGSI: LOGIKA POMPA
  // ============================================================
  void cekLogikaPompa() {
    unsigned long sekarang = millis();

    // Jika sedang alarm pra-siram, jangan proses logika pompa
    if (sedangAlarmPraSiram) return;

    // --- Logika Darurat: Suhu Panas Terik (timer 5 detik) ---
    if (suhu > SUHU_PANAS_TERIK && !panasTerikTimer) {
      panasTerikTimer = true;
      waktuPanasMulai = sekarang;
      Serial.println("[INFO] Suhu panas terdeteksi, timer 5 detik mulai...");
    }

    if (suhu <= SUHU_PANAS_TERIK && panasTerikTimer && !pompaNyala) {
      panasTerikTimer = false;
      Serial.println("[INFO] Suhu normal kembali, timer direset.");
    }

    if (panasTerikTimer && !pompaNyala &&
        (sekarang - waktuPanasMulai >= DURASI_PANAS)) {
      mulaiAlarmPraSiram("DARURAT: Suhu panas terik " + String(suhu, 1) + "C");
      panasTerikTimer = false;
    }

    // --- Matikan pompa darurat jika suhu turun & tanah basah ---
    if (pompaNyala && alasanPompa.indexOf("DARURAT") >= 0) {
      if (suhu < SUHU_POMPA_OFF && statusTanah == SOIL_DIGITAL_BASAH) {
        matikanPompa("Suhu normal & tanah cukup basah");
      }
    }

    // --- Logika Utama: Tanah Kering -> alarm pra-siram dulu ---
    if (!pompaNyala && statusTanah == SOIL_DIGITAL_KERING) {
      mulaiAlarmPraSiram("Tanah kering terdeteksi (digital HIGH)");
    }

    // --- Matikan pompa jika tanah sudah basah (bukan darurat) ---
    if (pompaNyala && alasanPompa.indexOf("DARURAT") < 0) {
      if (statusTanah == SOIL_DIGITAL_BASAH) {
        matikanPompa("Tanah sudah cukup basah (digital LOW)");
      }
    }
  }

  // ============================================================
  // FUNGSI: NYALAKAN POMPA (Relay Active LOW)
  // ============================================================
  void nyalakanPompa(String alasan) {
    pompaNyala  = true;
    alasanPompa = alasan;
    statusPompa = "MENYIRAM";

    digitalWrite(PIN_RELAY,     HIGH);   
    digitalWrite(PIN_LED_MERAH, LOW);
    digitalWrite(PIN_LED_HIJAU, LOW);
    digitalWrite(PIN_LED_BIRU,  HIGH);  // LED Biru = pompa aktif
    digitalWrite(PIN_BUZZER,    LOW);

    Serial.println("============================================");
    Serial.println("[POMPA ON ] RELAY = LOW (AKTIF)");
    Serial.println("[POMPA ON ] Status : PROSES PENYIRAMAN AKTIF");
    Serial.println("[POMPA ON ] Alasan : " + alasan);
    Serial.println("============================================");
  }

  // ============================================================
  // FUNGSI: MATIKAN POMPA (Relay Active LOW)
  // ============================================================
  void matikanPompa(String alasan) {
    pompaNyala  = false;
    alasanPompa = "";
    statusPompa = "STANDBY";

    digitalWrite(PIN_RELAY,     LOW);  // Active LOW: HIGH = relay OFF
    digitalWrite(PIN_LED_BIRU,  LOW);
    digitalWrite(PIN_LED_HIJAU, HIGH);  // LED Hijau = standby

    Serial.println("============================================");
    Serial.println("[POMPA OFF] RELAY = HIGH (MATI)");
    Serial.println("[POMPA OFF] Status : PENYIRAMAN SELESAI");
    Serial.println("[POMPA OFF] Alasan : " + alasan);
    Serial.println("============================================");
  }

  // ============================================================
  // FUNGSI: CEK ALARM
  // ============================================================
  void cekAlarm() {
    bool adaAlarm      = false;
    bool adaKekeringan = false;
    kondisiTanaman     = "";

    // Suhu
    if (suhu < SUHU_FROST) {
      kondisiTanaman += "FROST ";
      adaAlarm = true;
    } else if (suhu > SUHU_PANAS_TERIK) {
      kondisiTanaman += "PANAS_TERIK ";
      adaAlarm = true;
    } else if (suhu >= 18 && suhu <= 27) {
      kondisiTanaman += "SUHU_OPTIMAL ";
    } else {
      kondisiTanaman += "SUHU_WASPADA ";
    }

    // Kelembaban
    if (kelembaban > HUMI_JAMUR) {
      kondisiTanaman += "RISIKO_JAMUR ";
      adaAlarm = true;
    } else if (kelembaban >= 60 && kelembaban <= 80) {
      kondisiTanaman += "HUMI_OPTIMAL ";
    } else {
      kondisiTanaman += "HUMI_WASPADA ";
    }

    // Tanah Digital
    if (statusTanah == SOIL_DIGITAL_KERING) {
      kondisiTanaman += "TANAH_KERING ";
      adaAlarm      = true;
      adaKekeringan = true;
    } else {
      kondisiTanaman += "TANAH_OPTIMAL ";
    }

    // Cahaya
    if (nilaiCahaya < CAHAYA_KURANG) {
      kondisiTanaman += "CAHAYA_KURANG";
    } else if (nilaiCahaya > CAHAYA_LEBIH) {
      kondisiTanaman += "CAHAYA_BERLEBIH";
      adaAlarm = true;
    } else {
      kondisiTanaman += "CAHAYA_OPTIMAL";
    }

    if (pompaNyala)          kondisiTanaman += " | POMPA_MENYIRAM";
    if (sedangAlarmPraSiram) kondisiTanaman += " | PRA_SIRAM";

    statusAlarm = adaAlarm;

    // Jangan ubah LED jika alarm pra-siram atau pompa sedang aktif
    if (!pompaNyala && !sedangAlarmPraSiram) {
      if (adaKekeringan || adaAlarm) {
        digitalWrite(PIN_LED_HIJAU, LOW);
        digitalWrite(PIN_LED_BIRU,  LOW);
      } else {
        digitalWrite(PIN_LED_MERAH, LOW);
        digitalWrite(PIN_LED_BIRU,  LOW);
        digitalWrite(PIN_LED_HIJAU, HIGH);
        statusKedipMerah = false;
      }
    }
  }

  // ============================================================
  // FUNGSI: KEDIP LED MERAH & BUZZER NON-BLOCKING
  // (Pola Kedip Biasa dengan Jeda Lebih Lama)
  // ============================================================
  void kelopLEDMerah() {
    // Alarm pra-siram (saat tanah kering/panas darurat) punya sistem sendiri
    if (sedangAlarmPraSiram) return; 

    if (statusAlarm && !pompaNyala) {
      unsigned long sekarang = millis();
      
      // Mengatur jeda kedip menjadi 1000 milidetik (1 detik).
      // Anda bisa mengubah angka 1000 ini jika dirasa kurang lama atau terlalu lama.
      unsigned long jedaKedipLama = 1000; 

      if (sekarang - waktuKedipLED >= jedaKedipLama) {
        waktuKedipLED    = sekarang;
        statusKedipMerah = !statusKedipMerah; // Membalikkan status (Nyala -> Mati -> Nyala)
        
        // LED dan Buzzer menyala & mati secara BERSAMAAN
        digitalWrite(PIN_LED_MERAH, statusKedipMerah ? HIGH : LOW);
        digitalWrite(PIN_BUZZER, statusKedipMerah ? HIGH : LOW);
      }
    } else {
      // Jika kondisi sudah aman atau pompa sedang menyala
      statusKedipMerah = false;
      if (!pompaNyala && !statusAlarm) {
        // Matikan LED dan Buzzer
        digitalWrite(PIN_LED_MERAH, LOW);
        digitalWrite(PIN_BUZZER, LOW);
      }
    }
  }
  // ============================================================
  // FUNGSI: TAMPIL OLED UTAMA (3 halaman bergantian)
  // ============================================================
  void tampilOLED() {
    // Saat alarm pra-siram, OLED dikelola oleh prosesAlarmPraSiram
    if (sedangAlarmPraSiram) return;

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_5x7_tf);

    // Header
    u8g2.drawStr(0, 7, "== GREENHOUSE MONITOR ==");
    u8g2.drawHLine(0, 9, 128);

    if (halamanOLED == 0) {
      // --- Halaman 1: Data Sensor ---
      char buf[32];

      snprintf(buf, sizeof(buf), "Suhu  : %.1f C", suhu);
      u8g2.drawStr(0, 20, buf);

      snprintf(buf, sizeof(buf), "Humi  : %.1f %%", kelembaban);
      u8g2.drawStr(0, 30, buf);

      u8g2.drawStr(0, 40, statusTanah == SOIL_DIGITAL_KERING
                          ? "Tanah : KERING"
                          : "Tanah : BASAH OK");

      snprintf(buf, sizeof(buf), "Cahaya: %.0f lx", nilaiCahaya);
      u8g2.drawStr(0, 50, buf);

      u8g2.drawStr(105, 20, "1/3");

    } else if (halamanOLED == 1) {
      // --- Halaman 2: Status Pompa ---
      char buf[32];

      u8g2.drawStr(0, 20, pompaNyala ? "POMPA: >> MENYIRAM <<" : "POMPA: STANDBY");

      if (pompaNyala) {
        u8g2.drawStr(0, 30, "Status:");
        if (alasanPompa.indexOf("DARURAT") >= 0) {
          u8g2.drawStr(0, 40, "Darurat-Panas Terik");
          snprintf(buf, sizeof(buf), "Suhu: %.1f C", suhu);
          u8g2.drawStr(0, 50, buf);
        } else {
          u8g2.drawStr(0, 40, "Tanah Kering");
          u8g2.drawStr(0, 50, "Sensor: HIGH (1)");
        }
      } else {
        u8g2.drawStr(0, 30, "Sistem Standby");
        u8g2.drawStr(0, 40, "Semua kondisi");
        u8g2.drawStr(0, 50, "dalam batas aman");
      }

      u8g2.drawStr(105, 20, "2/3");

    } else {
      // --- Halaman 3: Alarm & Kondisi ---
      u8g2.drawStr(0, 20, statusAlarm ? "Alarm: !! ADA ALARM" : "Alarm: Tidak Ada");
      u8g2.drawStr(0, 30, "Kondisi:");

      String k  = kondisiTanaman;
      String k1 = k.substring(0, 21);
      String k2 = k.length() > 21 ? k.substring(21, 42) : "";

      u8g2.drawStr(0, 40, k1.c_str());
      u8g2.drawStr(0, 50, k2.c_str());

      u8g2.drawStr(105, 20, "3/3");
    }

    // Footer
    u8g2.drawHLine(0, 54, 128);
    if      (pompaNyala)  u8g2.drawStr(0, 63, ">> SEDANG MENYIRAM <<");
    else if (statusAlarm) u8g2.drawStr(0, 63, "!! PERIKSA TANAMAN");
    else                  u8g2.drawStr(0, 63, "   SISTEM NORMAL OK");

    u8g2.sendBuffer();
    halamanOLED = (halamanOLED + 1) % 3;
  }

  // ============================================================
  // FUNGSI: SERIAL MONITOR
  // ============================================================
  void kirimSerial() {
    Serial.println("====================================");
    Serial.print("Suhu        : "); Serial.print(suhu, 1);        Serial.println(" C");
    Serial.print("Kelembaban  : "); Serial.print(kelembaban, 1);   Serial.println(" %");
    Serial.print("Tanah (D)   : "); Serial.println(statusTanah == SOIL_DIGITAL_KERING
                                                    ? "KERING (1)"
                                                    : "BASAH  (0)");
    Serial.print("Cahaya      : "); Serial.print(nilaiCahaya, 1);  Serial.println(" lux");
    Serial.print("Relay Pompa : "); Serial.println(pompaNyala
                                                    ? "LOW  (ON  - MENYIRAM)"
                                                    : "HIGH (OFF - STANDBY)");
    Serial.print("Alarm Pra   : "); Serial.println(sedangAlarmPraSiram ? "AKTIF" : "TIDAK");
    Serial.print("Kondisi     : "); Serial.println(kondisiTanaman);
    Serial.print("Alarm       : "); Serial.println(statusAlarm ? "ADA" : "TIDAK ADA");
    Serial.print("WiFi        : "); Serial.println(WiFi.status() == WL_CONNECTED
                                                    ? "TERHUBUNG"
                                                    : "OFFLINE");
    Serial.println("====================================");
  }

 // ============================================================
// FUNGSI: KIRIM KE GOOGLE SHEETS (MENGGUNAKAN METODE GET)
// ============================================================
void kirimGoogleSheets() {
  Serial.println("[SHEETS] Mengirim data...");

  String tanahStatus = (statusTanah == SOIL_DIGITAL_KERING) ? "KERING" : "BASAH";

  // URL-encode manual agar spasi dan simbol aman dikirim via URL
  String kondisiAman = kondisiTanaman;
  kondisiAman.replace(" ", "%20");
  kondisiAman.replace("|", "%7C");

  // Susun parameter URL. Nama variabel (tanah_adc, tanah_persen, dll) 
  // sudah dicocokkan 100% dengan kebutuhan Apps Script
  String queryParams = "?suhu=" + String(suhu, 1) +
                       "&kelembaban=" + String(kelembaban, 1) +
                       "&tanah_adc=" + tanahStatus +
                       "&tanah_persen=0" +
                       "&cahaya=" + String(nilaiCahaya, 1) +
                       "&pompa=" + String(pompaNyala ? "MENYIRAM" : "STANDBY") +
                       "&kondisi=" + kondisiAman +
                       "&alarm=" + String(statusAlarm ? "ADA" : "TIDAK_ADA");

  // Gabungkan URL Spreadsheet dengan parameter datanya
  String fullUrl = String(SHEET_URL) + queryParams;

  HTTPClient http;
  http.begin(fullUrl);
  
  // Menggunakan STRICT follow redirects, sangat stabil untuk metode GET
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  // Kunci perubahan: Kita ganti HTTP POST menjadi HTTP GET
  int httpCode = http.GET();
  
  Serial.print("[SHEETS] HTTP Code: "); Serial.println(httpCode);

  if (httpCode == 200) {
    Serial.println("[SHEETS] Berhasil! Response: " + http.getString());
    digitalWrite(LED_BUILTIN_ESP, HIGH);
  } else {
    Serial.println("[SHEETS] Gagal. Code: " + String(httpCode));
    Serial.println("[SHEETS] Response: " + http.getString());
  }
  http.end();
}
  // ============================================================
  // FUNGSI: LAYAR BOOT (U8g2)
  // ============================================================
  void tampilBoot() {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(10, 12, "GREENHOUSE IoT");
    u8g2.drawStr(10, 24, "Auto Irrigation");
    u8g2.setFont(u8g2_font_5x7_tf);
    u8g2.drawStr(5,  38, "DHT22+SoilDig+BH1750");
    u8g2.drawStr(10, 50, "ESP32 Asterion");
    u8g2.drawStr(25, 62, "Initializing...");
    u8g2.sendBuffer();
    delay(1500);
  }

  // ============================================================
  // FUNGSI: KONEKSI WIFI
  // ============================================================
  void hubungWifi() {
    Serial.println("====================================");
    Serial.print("Konek ke WiFi: "); Serial.println(WIFI_SSID);

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_5x7_tf);
    u8g2.drawStr(0, 10, "Konek WiFi...");
    u8g2.drawStr(0, 22, WIFI_SSID);
    u8g2.drawStr(0, 38, "Mohon tunggu...");
    u8g2.sendBuffer();

    WiFi.disconnect(true);
    delay(500);
    WiFi.mode(WIFI_STA);
    delay(500);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int coba    = 0;
    int maxCoba = 30;

    while (WiFi.status() != WL_CONNECTED && coba < maxCoba) {
      delay(500);
      Serial.print(".");
      coba++;
      digitalWrite(LED_BUILTIN_ESP, coba % 2 == 0 ? HIGH : LOW);

      char buf[24];
      snprintf(buf, sizeof(buf), "Mencoba %d/%d", coba, maxCoba);
      u8g2.clearBuffer();
      u8g2.setFont(u8g2_font_5x7_tf);
      u8g2.drawStr(0, 10, "Konek WiFi...");
      u8g2.drawStr(0, 22, WIFI_SSID);
      u8g2.drawStr(0, 38, "Mohon tunggu...");
      u8g2.drawStr(0, 52, buf);
      u8g2.sendBuffer();
    }

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_5x7_tf);

    if (WiFi.status() == WL_CONNECTED) {
      digitalWrite(LED_BUILTIN_ESP, HIGH);
      Serial.println("\n[OK] WiFi TERHUBUNG!");
      Serial.print("[OK] IP: "); Serial.println(WiFi.localIP());

      u8g2.drawStr(0, 10, "WiFi Terhubung!");
      u8g2.drawStr(0, 24, "IP Address:");
      u8g2.drawStr(0, 36, WiFi.localIP().toString().c_str());

      char rssi[20];
      snprintf(rssi, sizeof(rssi), "Signal: %d dBm", WiFi.RSSI());
      u8g2.drawStr(0, 50, rssi);
    } else {
      digitalWrite(LED_BUILTIN_ESP, LOW);
      Serial.println("\n[WARN] WiFi GAGAL!");

      u8g2.drawStr(0, 10, "WiFi GAGAL!");
      u8g2.drawStr(0, 24, "Cek SSID/Password");
      u8g2.drawStr(0, 38, "Mode OFFLINE aktif"); 
    }

    u8g2.sendBuffer();
    delay(2000);
  }
