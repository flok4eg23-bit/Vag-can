/*
 * ============================================================================
 * VAG CAN DOCTOR v1.1 (С ВОЗВРАТОМ ПО WI-FI OTA) — ДИАГНОСТИКА CAN-ШИНЫ
 * ============================================================================
 * Плата: ESP32-C3 Super Mini
 * Настройки Arduino IDE для OTA (.ino.bin):
 *   Board: ESP32C3 Dev Module | Flash Mode: DIO | USB CDC On Boot: Enabled
 *   Partition Scheme: Minimal SPIFFS (1.9MB APP with OTA)  <-- ОБЯЗАТЕЛЬНО!
 *
 * Как пользоваться (полностью без USB-C!):
 *  1. В Arduino IDE нажми Скетч -> Экспорт бинарного файла (Ctrl+Alt+S).
 *  2. Залей VAG_CAN_Doctor.ino.bin в OBD-блок через приложение (Авто/OTA -> 1. OTA OBD-II).
 *  3. Подключи телефон к Wi-Fi: VAG_CAN_TEST (пароль: vag12345), открой http://192.168.4.1
 *  4. После теста внизу этой же страницы выбери VAG_Universal_OBD_Master.ino.bin
 *     и нажми «Вернуть прошивку OBD по Wi-Fi (OTA)» — блок сам вернётся в штатный режим!
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>

static const int        PIN_TX_NUM   = 21;
static const int        PIN_RX_NUM   = 20;
static const gpio_num_t PIN_CAN_TX   = GPIO_NUM_21;
static const gpio_num_t PIN_CAN_RX   = GPIO_NUM_20;
static const int        PIN_VBAT_ADC = 4;
static const int        PIN_LED      = 8;

static const char* AP_SSID = "VAG_CAN_TEST";
static const char* AP_PASS = "vag12345";

WebServer server(80);

struct DiagReport {
  uint32_t runCount;
  float    vbat;
  int      rxWhenTxHigh;
  int      rxWhenTxLow;
  int      swapRxWhenHigh;
  int      swapRxWhenLow;
  uint32_t rx500kPassive;
  uint32_t rx250kPassive;
  uint32_t rx100kPassive;
  String   passiveSample;
  bool     txOk;
  uint32_t obdRespCount;
  String   obdSample;
  uint32_t twaiState;
  uint32_t tec;
  uint32_t rec;
  uint32_t busErr;
  uint32_t txFailed;
  uint32_t arbLost;
  String   verdictTitle;
  String   verdictClass;
  String   verdictText;
};

DiagReport rep;

static float readVbat() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) { sum += analogReadMilliVolts(PIN_VBAT_ADC); delay(2); }
  return (sum / 8.0f) * 5.545f / 1000.0f;
}

static String fmtFrame(const twai_message_t& m) {
  char buf[64];
  int n = snprintf(buf, sizeof(buf), "0x%03lX [%u]:", (unsigned long)m.identifier, (unsigned)m.data_length_code);
  for (int i = 0; i < m.data_length_code && i < 8; i++) {
    n += snprintf(buf + n, sizeof(buf) - n, " %02X", m.data[i]);
  }
  return String(buf);
}

static uint32_t listenPassive(const twai_timing_config_t& tcfg, uint32_t durMs, String& sampleOut) {
  twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_LISTEN_ONLY);
  gcfg.rx_queue_len = 32;
  twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gcfg, &tcfg, &fcfg) != ESP_OK) return 0;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return 0; }

  uint32_t cnt = 0, t0 = millis();
  twai_message_t m;
  while (millis() - t0 < durMs) {
    if (twai_receive(&m, pdMS_TO_TICKS(20)) == ESP_OK) {
      cnt++;
      if (cnt <= 4) {
        if (sampleOut.length() > 0) sampleOut += "\n";
        sampleOut += fmtFrame(m);
      }
    }
  }
  twai_stop();
  twai_driver_uninstall();
  return cnt;
}

static void runFullCanDiagnostics() {
  digitalWrite(PIN_LED, LOW);
  rep = {};
  rep.runCount++;
  rep.vbat = readVbat();

  Serial.println("\n================ VAG CAN DOCTOR v1.1 (OTA) ================");
  Serial.printf("VBAT: %.2f V\n", rep.vbat);

  // --- TEST 1: RAW GPIO ECHO (GPIO21 TX -> GPIO20 RX) ---
  pinMode(PIN_TX_NUM, OUTPUT);
  pinMode(PIN_RX_NUM, INPUT_PULLUP);
  digitalWrite(PIN_TX_NUM, HIGH); delay(5);
  rep.rxWhenTxHigh = digitalRead(PIN_RX_NUM);
  digitalWrite(PIN_TX_NUM, LOW);  delay(5);
  rep.rxWhenTxLow  = digitalRead(PIN_RX_NUM);
  digitalWrite(PIN_TX_NUM, HIGH); delay(2);

  // --- TEST 1B: CHECK IF TX/RX ARE SWAPPED (GPIO20 -> GPIO21) ---
  bool echoNormal = (rep.rxWhenTxHigh == 1 && rep.rxWhenTxLow == 0);
  if (!echoNormal) {
    pinMode(PIN_RX_NUM, OUTPUT);
    pinMode(PIN_TX_NUM, INPUT_PULLUP);
    digitalWrite(PIN_RX_NUM, HIGH); delay(5);
    rep.swapRxWhenHigh = digitalRead(PIN_TX_NUM);
    digitalWrite(PIN_RX_NUM, LOW);  delay(5);
    rep.swapRxWhenLow  = digitalRead(PIN_TX_NUM);
    digitalWrite(PIN_RX_NUM, HIGH); delay(2);
  }
  pinMode(PIN_TX_NUM, INPUT);
  pinMode(PIN_RX_NUM, INPUT);

  // --- TEST 2: PASSIVE SNIFFER (500k, then 250k & 100k if silent) ---
  twai_timing_config_t t500 = TWAI_TIMING_CONFIG_500KBITS();
  twai_timing_config_t t250 = TWAI_TIMING_CONFIG_250KBITS();
  twai_timing_config_t t100 = TWAI_TIMING_CONFIG_100KBITS();
  rep.rx500kPassive = listenPassive(t500, 1200, rep.passiveSample);
  if (rep.rx500kPassive == 0) {
    String s250, s100;
    rep.rx250kPassive = listenPassive(t250, 700, s250);
    if (rep.rx250kPassive > 0) rep.passiveSample = "[250k]\n" + s250;
    else {
      rep.rx100kPassive = listenPassive(t100, 700, s100);
      if (rep.rx100kPassive > 0) rep.passiveSample = "[100k]\n" + s100;
    }
  }

  // --- TEST 3: ACTIVE OBD-II PING @ 500 KBPS ---
  twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
  gcfg.rx_queue_len = 32; gcfg.tx_queue_len = 8;
  twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gcfg, &t500, &fcfg) == ESP_OK && twai_start() == ESP_OK) {
    const uint32_t reqIds[3] = { 0x7DF, 0x7E0, 0x7E1 };
    const uint8_t  pids[3]   = { 0x00,  0x0C,  0x05  };
    for (int r = 0; r < 3; r++) {
      twai_message_t tx = {};
      tx.identifier = reqIds[r];
      tx.data_length_code = 8;
      tx.data[0] = 0x02; tx.data[1] = 0x01; tx.data[2] = pids[r];
      if (twai_transmit(&tx, pdMS_TO_TICKS(100)) == ESP_OK) rep.txOk = true;
      uint32_t t0 = millis();
      twai_message_t rx;
      while (millis() - t0 < 250) {
        if (twai_receive(&rx, pdMS_TO_TICKS(20)) == ESP_OK) {
          if (rx.identifier >= 0x7E8 && rx.identifier <= 0x7EF) {
            rep.obdRespCount++;
            if (rep.obdRespCount <= 5) {
              if (rep.obdSample.length() > 0) rep.obdSample += "\n";
              rep.obdSample += fmtFrame(rx);
            }
          }
        }
      }
    }
    twai_status_info_t st = {};
    if (twai_get_status_info(&st) == ESP_OK) {
      rep.twaiState = (uint32_t)st.state;
      rep.tec       = st.tx_error_counter;
      rep.rec       = st.rx_error_counter;
      rep.busErr    = st.bus_error_count;
      rep.txFailed  = st.tx_failed_count;
      rep.arbLost   = st.arb_lost_count;
    }
    twai_stop();
    twai_driver_uninstall();
  }

  // --- AUTOMATED VERDICT ---
  bool echoSwap = (rep.swapRxWhenHigh == 1 && rep.swapRxWhenLow == 0);
  if (rep.obdRespCount > 0) {
    rep.verdictClass = "ok";
    rep.verdictTitle = "ВСЁ РАБОТАЕТ! ЭБУ ОТВЕЧАЕТ ПО CAN 500 кбит/с";
    rep.verdictText  = "Трансивер исправен, провода CAN-H/CAN-L правильные, ЭБУ двигателя ответил на OBD-запросы. Можно возвращать основную прошивку OBD-мастера ниже по Wi-Fi.";
  } else if (!echoNormal && echoSwap) {
    rep.verdictClass = "err";
    rep.verdictTitle = "ПЕРЕПУТАНЫ ПРОВОДА TX И RX (GPIO21 / GPIO20)!";
    rep.verdictText  = "Эхо сработало в обратную сторону (20 -> 21). Поменяй местами провода CTX и CRX на трансивере: CTX (TXD) должен идти на GPIO21, а CRX (RXD) — на GPIO20.";
  } else if (rep.rxWhenTxHigh == 1 && rep.rxWhenTxLow == 1) {
    rep.verdictClass = "err";
    rep.verdictTitle = "ТРАНСИВЕР НЕ ПЕРЕДАЁТ (RX ЗАЛИП В HIGH)";
    rep.verdictText  = "При замыкании TX в LOW выход RX остался в HIGH. Причины: 1) нет питания 3.3В на SN65HVD230 (или стоит 5В TJA1050 от 3.3В); 2) 8-я нога Rs на чипе в обрыве (режим Standby); 3) обрыв провода GPIO21/GPIO20 или неисправен трансивер.";
  } else if (rep.rxWhenTxHigh == 0 && rep.rxWhenTxLow == 0) {
    rep.verdictClass = "err";
    rep.verdictTitle = "ЛИНИЯ RX ИЛИ CAN ЗАМКНУТА (RX ЗАЛИП В LOW)";
    rep.verdictText  = "Выход CRX постоянно притянут к земле. Проверь отсутствие КЗ между CAN-H и CAN-L, КЗ на GND и исправность трансивера.";
  } else if (rep.rx500kPassive > 0 && rep.obdRespCount == 0) {
    rep.verdictClass = "warn";
    rep.verdictTitle = "ШИНА CAN 500k ЖИВАЯ, НО ЭБУ НЕ ОТВЕТИЛ НА OBD";
    rep.verdictText  = "Трансивер и провода исправны — пакеты в шине видны! Но ЭБУ не ответил на 0x7DF/0x7E0. Проверь: включено ли зажигание, либо на этом авто диагностика идёт через гейтвей/K-Line.";
  } else if (rep.rx250kPassive > 0 || rep.rx100kPassive > 0) {
    rep.verdictClass = "warn";
    rep.verdictTitle = "ОБНАРУЖЕНА ДРУГАЯ СКОРОСТЬ CAN (НЕ 500 кбит/с)";
    rep.verdictText  = "Трафик есть на 250 или 100 кбит/с (возможно, подключено к шине Comfort CAN вместо моторной/диагностической 500 кбит/с).";
  } else if (rep.tec >= 128 || rep.twaiState == TWAI_STATE_BUS_OFF || rep.txFailed > 0 || rep.busErr > 0) {
    rep.verdictClass = "err";
    rep.verdictTitle = "ТРАНСИВЕР ИСПРАВЕН, НО НЕТ ОТВЕТА ОТ ШИНЫ (ACK ERROR)";
    rep.verdictText  = "Плата ESP32 и трансивер работают идеально (эхо OK), но никто в машине не подтвердил (ACK) ни один пакет. Проверь: 1) поменяй местами CAN-H и CAN-L; 2) проверь пины 6 и 14 в вилке OBD-II (часто паяют зеркально); 3) попробуй выпаять резистор 120 Ом (121) на модуле SN65HVD230.";
  } else {
    rep.verdictClass = "warn";
    rep.verdictTitle = "ТРАНСИВЕР ИСПРАВЕН, В ШИНЕ ПОЛНАЯ ТИШИНА";
    rep.verdictText  = "Эхо на столе/в плате прошло, но от машины нет ни одного пакета. Проверь зажигание, контакт пинов 6/14 в колодке OBD-II и наличие CAN-шины на этой модели авто.";
  }
  Serial.println("VERDICT: " + rep.verdictTitle);
  digitalWrite(PIN_LED, HIGH);
}

static String buildHtml() {
  String s = F("<!DOCTYPE html><html lang='ru'><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
               "<title>VAG CAN Doctor v1.1</title><style>"
               "body{font-family:system-ui,sans-serif;background:#0b111a;color:#f1f5f9;margin:0;padding:14px;}"
               ".card{background:#131d2b;border:1px solid #26364d;border-radius:12px;padding:13px;margin-bottom:10px;}"
               ".ok{border-color:#22c55e;background:#0f2417;}.warn{border-color:#f59e0b;background:#241c0c;}.err{border-color:#ef4444;background:#291014;}"
               "h2{margin:0 0 6px;font-size:17px;}h3{margin:0 0 8px;font-size:13.5px;color:#38bdf8;}"
               ".row{display:flex;justify-content:space-between;padding:4px 0;border-bottom:1px solid #1e2c3e;font-size:13px;}"
               ".row:last-child{border:none;}pre{background:#090e16;padding:8px;border-radius:8px;font-size:11.5px;overflow-x:auto;margin:6px 0 0;color:#86efac;}"
               "button{width:100%;padding:13px;border:none;border-radius:10px;background:#0284c7;color:#fff;font-size:15px;font-weight:700;cursor:pointer;}"
               ".btn-g{background:#16a34a;margin-top:8px;}"
               "input[type=file]{width:100%;color:#cbd5e1;background:#090e16;padding:9px;border-radius:8px;border:1px dashed #334155;box-sizing:border-box;}"
               ".bar{height:8px;background:#1e293b;border-radius:99px;overflow:hidden;margin-top:8px;display:none;}"
               ".fill{height:100%;width:0%;background:#22c55e;transition:width .15s;}"
               "</style></head><body>");
  s += "<div class='card " + rep.verdictClass + "'><h2>" + rep.verdictTitle + "</h2><div style='font-size:13px;line-height:1.45'>" + rep.verdictText + "</div></div>";

  s += "<div class='card'><h3>1. Тест трансивера и пинов (GPIO21 TX → GPIO20 RX)</h3>";
  s += "<div class='row'><span>Напряжение АКБ (GPIO4)</span><b>" + String(rep.vbat, 2) + " В</b></div>";
  s += "<div class='row'><span>TX=HIGH → RX (норма = 1)</span><b>" + String(rep.rxWhenTxHigh) + "</b></div>";
  s += "<div class='row'><span>TX=LOW → RX (норма = 0)</span><b>" + String(rep.rxWhenTxLow) + "</b></div>";
  if (!(rep.rxWhenTxHigh == 1 && rep.rxWhenTxLow == 0)) {
    s += "<div class='row'><span>Проверка перепутанных (20→21)</span><b>H:" + String(rep.swapRxWhenHigh) + " / L:" + String(rep.swapRxWhenLow) + "</b></div>";
  }
  s += "</div>";

  s += "<div class='card'><h3>2. Прослушка шины (Listen-Only)</h3>";
  s += "<div class='row'><span>Пакетов 500 кбит/с (VAG OBD)</span><b>" + String(rep.rx500kPassive) + "</b></div>";
  s += "<div class='row'><span>Пакетов 250 / 100 кбит/с</span><b>" + String(rep.rx250kPassive) + " / " + String(rep.rx100kPassive) + "</b></div>";
  if (rep.passiveSample.length() > 0) s += "<pre>" + rep.passiveSample + "</pre>";
  s += "</div>";

  s += "<div class='card'><h3>3. Активный запрос ЭБУ (0x7DF / 0x7E0 @ 500k)</h3>";
  s += "<div class='row'><span>Ответов от ЭБУ (0x7E8..0x7EF)</span><b>" + String(rep.obdRespCount) + "</b></div>";
  s += "<div class='row'><span>Ошибки TX (TEC) / RX (REC)</span><b>" + String(rep.tec) + " / " + String(rep.rec) + "</b></div>";
  s += "<div class='row'><span>Bus Errors / TX Failed</span><b>" + String(rep.busErr) + " / " + String(rep.txFailed) + "</b></div>";
  if (rep.obdSample.length() > 0) s += "<pre>" + rep.obdSample + "</pre>";
  s += "</div>";

  s += "<form action='/rerun' method='POST' style='margin-bottom:10px'><button type='submit'>🔄 Повторить диагностику</button></form>";

  // Built-in Wi-Fi OTA block to flash back VAG_Universal_OBD_Master.ino.bin!
  s += F("<div class='card'><h3 style='color:#4ade80'>⬆️ Вернуть прошивку OBD по Wi-Fi (OTA)</h3>"
         "<div style='font-size:12px;color:#94a3b8;margin-bottom:8px'>Выбери файл <b>VAG_Universal_OBD_Master.ino.bin</b> — после загрузки блок перезагрузится и вернёт штатную сеть <b>VAG_Telemetry_XXXX</b>.</div>"
         "<input type='file' id='f' accept='.bin,*/*'>"
         "<button class='btn-g' type='button' onclick='upOta()'>Загрузить прошивку по Wi-Fi</button>"
         "<div class='bar' id='ob'><div class='fill' id='of'></div></div>"
         "<div id='os' style='font-size:12.5px;margin-top:7px;color:#cbd5e1'></div></div>"
         "<script>function upOta(){const f=document.getElementById('f').files[0];if(!f){alert('Выбери файл .ino.bin!');return;}"
         "const fd=new FormData();fd.append('update',f);const x=new XMLHttpRequest();"
         "document.getElementById('ob').style.display='block';document.getElementById('os').innerText='Загрузка...';"
         "x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded/e.total*100);document.getElementById('of').style.width=p+'%';document.getElementById('os').innerText='Загрузка: '+p+'%';}};"
         "x.onload=()=>{document.getElementById('os').innerText=x.status===200?'Готово! Перезагрузка в штатную прошивку...':'Ошибка OTA ('+x.status+')';};"
         "x.onerror=()=>{document.getElementById('os').innerText='Ошибка сети!';};"
         "x.open('POST','/ota');x.send(fd);}</script></body></html>");
  return s;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, HIGH);
  analogReadResolution(12);
  delay(400);

  runFullCanDiagnostics();

  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", HTTP_GET, []() { server.send(200, "text/html; charset=utf-8", buildHtml()); });
  server.on("/rerun", HTTP_POST, []() {
    runFullCanDiagnostics();
    server.sendHeader("Location", "/");
    server.send(303, "text/plain", "OK");
  });
  server.on("/ota", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "FAIL");
    if (ok) { delay(600); ESP.restart(); }
  }, []() {
    HTTPUpload& u = server.upload();
    if (u.status == UPLOAD_FILE_START) {
      digitalWrite(PIN_LED, LOW);
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (u.status == UPLOAD_FILE_WRITE) {
      Update.write(u.buf, u.currentSize);
    } else if (u.status == UPLOAD_FILE_END) {
      Update.end(true);
      digitalWrite(PIN_LED, HIGH);
    }
  });
  server.begin();
}

void loop() {
  server.handleClient();
}
