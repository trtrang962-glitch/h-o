/*
 ============================================================================
  FLYCAM PRO - Quadcopter bay + camera FPV + tay cầm điều khiển
  MỘT FILE DUY NHẤT cho cả máy bay và tay cầm (chọn vai trò ở bên dưới)
  Board: Arduino Uno R3 (ATmega328P)          Thư viện cần cài: RF24 (TMRh20)
 ============================================================================
  CÁCH DÙNG
   1. Cài thư viện "RF24" (Sketch > Include Library > Manage Libraries).
   2. Chọn vai trò bằng cách bỏ // trước đúng MỘT dòng #define bên dưới.
   3. Nạp vào máy bay (ROLE_DRONE), sau đó đổi dòng và nạp vào tay cầm
      (ROLE_TRANSMITTER). Tool > Board > Arduino Uno.
   4. Mở Serial Monitor 9600 baud để xem thông số / chỉnh PID.
   5. GPS + xem vị trí/hành trình trên điện thoại: xem sơ đồ chân GPS/BLE bên dưới.

  ----------------------------- SƠ ĐỒ CHÂN: MÁY BAY ------------------------
   D3  ESC M0 (Trước-Trái, CW)     D5  ESC M1 (Trước-Phải, CCW)
   D6  ESC M2 (Sau-Trái,  CCW)     D9  ESC M3 (Sau-Phải,  CW)
   D7  NRF24 CE        D8  NRF24 CSN     D11 MOSI   D12 MISO   D13 SCK
   A4  MPU6050 SDA     A5  MPU6050 SCL   (VCC 5V / GND)
   D4  LED trạng thái  A1  Còi buzzer (active)
   D10 Servo nghiêng camera (gimbal 1 trục)
   A2  Bật/tắt nguồn camera + VTX (qua MOSFET hoặc relay 5V/12V)
   A0  Đo pin 3S: cầu phân áp 10k (từ +pin) / 3.3k (xuống GND) -> A0
   GPS NEO-6M/M8N: TX -> D0 (RX Arduino), VCC 5V, GND. Không cần nối D1.
   !! RÚT dây GPS khỏi D0 mỗi khi nạp code qua USB (D0 dùng chung với USB).
  ----------------------------- SƠ ĐỒ CHÂN: TAY CẦM ------------------------
   A0 Cần ga (trái, trục dọc)   A1 Xoay yaw (trái, trục ngang)
   A2 Nghiêng roll (phải, ngang) A3 Tiến/lùi pitch (phải, dọc)
   A4 Biến trở nghiêng camera
   D2 Công tắc ARM (->GND)   D3 Công tắc ACRO/ANGLE (->GND)
   D4 Công tắc camera ON (->GND)  D5 Nút "tìm máy bay" (->GND)
   D6 Còi buzzer   D9 LED liên kết   NRF24 như máy bay (D7,D8,D11-D13)
   Bluetooth BLE (HM-10/JDY-23): RXD <- D1 qua chia áp 1k/2k (5V->3.3V), VCC, GND.
   !! RÚT dây BLE khỏi D1 khi nạp code. Điện thoại mở trang bản đồ để nhận dữ liệu.
  ----------------------------- AN TOÀN ------------------------------------
   * LẦN ĐẦU TEST: THÁO HẾT CÁNH QUẠT.
   * Chỉ arm được khi: ga thấp + công tắc ARM vừa gạt từ OFF sang ON + IMU ổn
     + máy gần nằm ngang + pin không cạn.
   * Mất sóng: máy tự cân bằng và giảm ga dần rồi tắt (failsafe).
   * Lật quá 75 độ (chế độ ANGLE) -> tự tắt động cơ.
   * Pin yếu: còi kêu; pin cạn: giới hạn ga để hạ cánh.
 ============================================================================
*/

// ======================= CHỌN VAI TRÒ (chỉ bỏ // MỘT dòng) =================
#define ROLE_DRONE
//#define ROLE_TRANSMITTER
// ===========================================================================

#if defined(ROLE_DRONE) == defined(ROLE_TRANSMITTER)
#error "Hãy chọn ĐÚNG MỘT vai trò: ROLE_DRONE hoặc ROLE_TRANSMITTER"
#endif

#include <SPI.h>
#include <RF24.h>
#ifdef ROLE_DRONE
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#endif

// ========================= PHẦN DÙNG CHUNG ================================
const byte    RADIO_ADDR[6] = "FLY01";
const uint8_t RADIO_CH      = 108;        // kênh 2.508 GHz, tránh Wi-Fi

enum : uint8_t { F_ARM = 0x01, F_ACRO = 0x02, F_CAM = 0x04, F_BEEP = 0x08 };
enum : uint8_t { S_ARMED = 1, S_LOWBAT = 2, S_IMUERR = 4, S_ACRO = 8, S_GPSFIX = 16 };

struct __attribute__((packed)) CtrlPkt {     // tay cầm -> máy bay (9 byte)
  uint16_t thr;            // 1000..2000 us
  int8_t   roll, pitch, yaw;   // -100..100
  uint8_t  camTilt;        // 0..255
  uint8_t  flags;
  uint8_t  seq;
  uint8_t  crc;
};
struct __attribute__((packed)) TelPkt {      // máy bay -> tay cầm (20 byte, ACK payload)
  uint16_t vbat;           // mV
  int8_t   roll, pitch;
  uint8_t  state;
  int32_t  lat, lon;       // độ x 1e-7
  int16_t  alt;            // mét (GPS)
  uint8_t  spd;            // km/h
  uint8_t  hdg2;           // hướng bay / 2 (độ)
  uint8_t  sats;           // số vệ tinh
  uint8_t  hdop;           // HDOP x 10
  uint8_t  crc;
};

RF24 radio(7, 8);

uint8_t crc8(const void *p, uint8_t n) {
  const uint8_t *b = (const uint8_t *)p; uint8_t c = 0xA5;
  while (n--) {
    c ^= *b++;
    for (uint8_t i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

bool radioInit(bool isDrone) {
  if (!radio.begin() || !radio.isChipConnected()) return false;
  radio.setChannel(RADIO_CH);
  radio.setDataRate(RF24_250KBPS);
  radio.setPALevel(RF24_PA_LOW);
  radio.setCRCLength(RF24_CRC_16);
  radio.setAutoAck(true);
  radio.enableDynamicPayloads();
  radio.enableAckPayload();
  radio.setRetries(2, 5);
  if (isDrone) { radio.openReadingPipe(1, RADIO_ADDR); radio.startListening(); }
  else         { radio.openWritingPipe(RADIO_ADDR);    radio.stopListening(); }
  return true;
}

// ===========================================================================
// ============================ VAI TRÒ: MÁY BAY =============================
// ===========================================================================
#ifdef ROLE_DRONE

// ---- Chân ----
const uint8_t ESC_PIN[4] = {3, 5, 6, 9};
const uint8_t PIN_LED = 4, PIN_CAMSERVO = 10, PIN_BUZZ = A1, PIN_CAMPWR = A2, PIN_VBAT = A0;
const uint8_t MPU_ADDR = 0x68;

// ---- Thông số bay ----
const uint32_t LOOP_US       = 4000;      // 250 Hz
const uint16_t FAILSAFE_MS   = 400;
const float    MAX_ANGLE     = 30.0;      // độ (ANGLE)
const float    MAX_YAW_RATE  = 200.0;     // độ/s
const float    ACRO_RATE     = 300.0;     // độ/s (ACRO)
const float    EXPO          = 0.35;      // 0 = tuyến tính
const float    ALPHA         = 0.98;      // bộ lọc bù
const float    I_LIM         = 60.0;      // giới hạn tích phân (us)
const uint16_t ESC_MIN = 1000, ESC_IDLE = 1100, ESC_MAX = 2000;
const uint16_t THR_ARM_MAX = 1050, THR_LIMIT = 1850, THR_CRIT_LIMIT = 1500;
const float    FS_DESCENT    = 120.0;     // us/giây khi mất sóng
// ---- Pin 3S ----
const bool     USE_VBAT = true;
const uint8_t  CELLS    = 3;
const float    VDIV     = 4.03;           // (10k+3.3k)/3.3k
const uint16_t V_WARN = CELLS * 3500, V_CRIT = CELLS * 3300;

// ---- Cấu hình lưu EEPROM ----
struct Settings { uint16_t magic; float kp, ki, kd, ky, kr, rollTrim, pitchTrim; };
const uint16_t CFG_MAGIC = 0xF1A2;
Settings cfg;
void cfgDefaults() { cfg = {CFG_MAGIC, 4.0, 0.5, 1.2, 0.8, 1.2, 0.0, 0.0}; }
void cfgLoad()     { EEPROM.get(0, cfg); if (cfg.magic != CFG_MAGIC) cfgDefaults(); }
void cfgSave()     { EEPROM.put(0, cfg); }

// ---- Trạng thái ----
Servo esc[4], camServo;
float roll = 0, pitch = 0, gx = 0, gy = 0, gz = 0;
float gx0 = 0, gy0 = 0, gz0 = 0, iR = 0, iP = 0, vbat = 0, fsThr = 1000, camAngle = 90;
bool  armed = false, armLock = true, imuOk = false, radioOk = false, linkOk = false;
bool  everRx = false, debugOn = false, lowBat = false, critBat = false;
uint8_t  imuFail = 0;
uint32_t tLoop = 0, lastRx = 0, tDbg = 0, chirpUntil = 0;
CtrlPkt rx = {1000, 0, 0, 0, 128, 0, 0, 0};
TelPkt  tel = {0, 0, 0, 0, 0};
char sbuf[20]; uint8_t sn = 0;

// ---- GPS: đọc NMEA ($xxGGA, $xxRMC) từ UART cứng, tự kiểm checksum ----
struct GpsData { int32_t lat, lon; int16_t alt; uint8_t spd, hdg2, sats, hdop; bool fix; uint32_t tFix; };
GpsData gps = {0, 0, 0, 0, 0, 0, 99, false, 0};
char nbuf[84]; uint8_t nn = 0; bool inNmea = false;

int32_t nmeaCoord(const char *s, char hemi) {        // "ddmm.mmmm" -> độ x 1e-7 (chỉ dùng số nguyên)
  const char *dot = strchr(s, '.');
  if (!dot || dot - s < 3) return 0;
  uint8_t dl = dot - s - 2;
  int32_t deg = 0;
  for (uint8_t i = 0; i < dl; i++) deg = deg * 10 + (s[i] - '0');
  int32_t m = (s[dl] - '0') * 10 + (s[dl + 1] - '0'), fr = 0;
  const char *q = dot + 1;
  for (uint8_t k = 0; k < 5; k++) { fr *= 10; if (*q >= '0' && *q <= '9') fr += *q++ - '0'; }
  int32_t r = deg * 10000000L + ((m * 100000L + fr) * 5L) / 3;
  return (hemi == 'S' || hemi == 'W') ? -r : r;
}
void gpsParse(char *s) {
  char *f[13]; uint8_t n = 0; f[n++] = s;
  for (char *p = s; *p && n < 13; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  if (!strcmp(f[0] + 2, "GGA") && n >= 10) {
    gps.fix  = atoi(f[6]) > 0;
    gps.sats = (uint8_t)atoi(f[7]);
    gps.hdop = (uint8_t)constrain((int)(atof(f[8]) * 10), 0, 255);
    gps.alt  = (int16_t)atof(f[9]);
    if (gps.fix) { gps.lat = nmeaCoord(f[2], f[3][0]); gps.lon = nmeaCoord(f[4], f[5][0]); gps.tFix = millis(); }
  } else if (!strcmp(f[0] + 2, "RMC") && n >= 9 && f[2][0] == 'A') {
    gps.spd  = (uint8_t)constrain((int)(atof(f[7]) * 1.852), 0, 255);
    gps.hdg2 = (uint8_t)(atof(f[8]) / 2);
  }
}
void gpsFeed(char c) {
  if (c == '$') { nn = 0; inNmea = true; return; }
  if (!inNmea) return;
  if (c == '\r' || c == '\n') {
    inNmea = false; nbuf[nn] = 0;
    char *st = strchr(nbuf, '*'); if (!st) return;
    uint8_t x = 0; for (char *q = nbuf; q < st; q++) x ^= *q;
    if (x == (uint8_t)strtol(st + 1, NULL, 16)) { *st = 0; gpsParse(nbuf); }
    return;
  }
  if (nn < sizeof(nbuf) - 1) nbuf[nn++] = c; else inNmea = false;
}

void writeAllEsc(uint16_t us) { for (uint8_t i = 0; i < 4; i++) esc[i].writeMicroseconds(us); }
float expoCurve(float x) { return x * (1.0 - EXPO) + x * x * x * EXPO; }

// ---- MPU6050 ----
void mpuWrite(uint8_t r, uint8_t v) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(r); Wire.write(v); Wire.endTransmission();
}
bool imuInit() {
  Wire.begin(); Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);          // chống treo bus I2C
#endif
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
  if (Wire.read() != 0x68) return false;    // WHO_AM_I
  mpuWrite(0x6B, 0x00);                     // đánh thức
  mpuWrite(0x1A, 0x03);                     // lọc thông thấp ~44 Hz
  mpuWrite(0x1B, 0x08);                     // gyro ±500 dps  (65.5 LSB)
  mpuWrite(0x1C, 0x08);                     // accel ±4 g     (8192 LSB)
  return true;
}
bool imuRead(float &ax, float &ay, float &az, float &gx_, float &gy_, float &gz_) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  int16_t v[7];
  for (uint8_t i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)(((uint16_t)hi << 8) | lo);
  }
  ax = v[0]; ay = v[1]; az = v[2];
  gx_ = v[4] / 65.5; gy_ = v[5] / 65.5; gz_ = v[6] / 65.5;
  return true;
}
void calibrateGyro() {
  float ax, ay, az, a, b, c, sx = 0, sy = 0, sz = 0; int n = 0;
  for (int i = 0; i < 400; i++) {
    if (imuRead(ax, ay, az, a, b, c)) { sx += a; sy += b; sz += c; n++; }
    delay(3);
  }
  if (n) { gx0 = sx / n; gy0 = sy / n; gz0 = sz / n; }
}
void calibrateLevel() {                     // đặt máy nằm phẳng rồi gọi
  float ax, ay, az, a, b, c, sr = 0, sp = 0; int n = 0;
  for (int i = 0; i < 200; i++) {
    if (imuRead(ax, ay, az, a, b, c)) {
      sr += atan2(ay, az) * RAD_TO_DEG;
      sp += atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG; n++;
    }
    delay(3);
  }
  if (n) { cfg.rollTrim = sr / n; cfg.pitchTrim = sp / n; }
  Serial.println(F("LEVEL xong. Gõ SAVE để lưu."));
}

// ---- Serial CLI: chỉnh PID khi đang test ----
void printCfg() {
  Serial.print(F("KP=")); Serial.print(cfg.kp); Serial.print(F(" KI=")); Serial.print(cfg.ki);
  Serial.print(F(" KD=")); Serial.print(cfg.kd); Serial.print(F(" KY=")); Serial.print(cfg.ky);
  Serial.print(F(" KR=")); Serial.print(cfg.kr); Serial.print(F(" TRIM=")); Serial.print(cfg.rollTrim);
  Serial.print(','); Serial.println(cfg.pitchTrim);
  Serial.println(F("Lenh: KP= KI= KD= KY= KR= LEVEL SAVE RESET DEBUG ?  (chi khi chua arm)"));
}
void handleCmd(char *s) {
  if (!strcmp(s, "DEBUG")) { debugOn = !debugOn; return; }
  if (!strcmp(s, "?"))     { printCfg(); return; }
  if (armed) { Serial.println(F("Dang arm - bo qua lenh")); return; }
  if      (!strncmp(s, "KP=", 3)) cfg.kp = atof(s + 3);
  else if (!strncmp(s, "KI=", 3)) cfg.ki = atof(s + 3);
  else if (!strncmp(s, "KD=", 3)) cfg.kd = atof(s + 3);
  else if (!strncmp(s, "KY=", 3)) cfg.ky = atof(s + 3);
  else if (!strncmp(s, "KR=", 3)) cfg.kr = atof(s + 3);
  else if (!strcmp(s, "LEVEL"))   { calibrateLevel(); return; }
  else if (!strcmp(s, "SAVE"))    { cfgSave(); Serial.println(F("Da luu EEPROM")); return; }
  else if (!strcmp(s, "RESET"))   { cfgDefaults(); }
  else { Serial.println(F("Lenh khong hop le")); return; }
  printCfg();
}
void serialPoll() {
  while (Serial.available()) {
    char c = Serial.read();
    gpsFeed(c);                                          // GPS và lệnh CLI dùng chung UART
    if (c == '\n' || c == '\r') { if (sn && sbuf[0] != '$') { sbuf[sn] = 0; handleCmd(sbuf); } sn = 0; }
    else if (sn < sizeof(sbuf) - 1) sbuf[sn++] = toupper(c);
  }
}

void fatal(uint8_t blinks) {                // lỗi phần cứng: đèn nháy, động cơ tắt
  writeAllEsc(ESC_MIN);
  for (;;) {
    for (uint8_t i = 0; i < blinks; i++) { digitalWrite(PIN_LED, HIGH); delay(150); digitalWrite(PIN_LED, LOW); delay(150); }
    delay(900);
  }
}

void setup() {
  Serial.begin(9600);                                   // 9600 = tốc độ mặc định của GPS NEO-6M
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_BUZZ, OUTPUT); pinMode(PIN_CAMPWR, OUTPUT);
  digitalWrite(PIN_CAMPWR, HIGH);                       // camera bật mặc định
  for (uint8_t i = 0; i < 4; i++) esc[i].attach(ESC_PIN[i], ESC_MIN, ESC_MAX);
  writeAllEsc(ESC_MIN);
  camServo.attach(PIN_CAMSERVO); camServo.write(90);
  cfgLoad();

  imuOk = imuInit();
  if (!imuOk) { Serial.println(F("LOI: khong thay MPU6050")); fatal(2); }
  calibrateGyro();
  float ax, ay, az, a, b, c;
  if (imuRead(ax, ay, az, a, b, c)) {
    roll  = atan2(ay, az) * RAD_TO_DEG - cfg.rollTrim;
    pitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG - cfg.pitchTrim;
  }
  radioOk = radioInit(true);
  if (!radioOk) { Serial.println(F("LOI: khong thay NRF24L01")); fatal(3); }
  radio.writeAckPayload(1, &tel, sizeof(tel));
  if (USE_VBAT) vbat = analogRead(PIN_VBAT) * (5000.0 / 1023.0) * VDIV;

  Serial.println(F("FLYCAM PRO - MAY BAY san sang. Go ? de xem cau hinh."));
  digitalWrite(PIN_BUZZ, HIGH); delay(80); digitalWrite(PIN_BUZZ, LOW);
  tLoop = micros();
}

void indicators(bool acroOrFind) {
  uint32_t ms = millis(); bool led, buz = false;
  if (armed)       led = true;
  else if (!linkOk) led = (ms % 1000) < 100;            // chờ tay cầm
  else             led = (ms % 1000) < 500;             // sẵn sàng
  if (armed && !linkOk)  buz = (ms / 150) & 1;
  else if (lowBat)       buz = (ms % 1000) < 150;
  else if (acroOrFind)   buz = (ms / 300) & 1;          // nút "tìm máy bay"
  if (ms < chirpUntil)   buz = true;
  digitalWrite(PIN_LED, led); digitalWrite(PIN_BUZZ, buz);
}

void loop() {
  while (micros() - tLoop < LOOP_US) {}
  uint32_t now = micros();
  float dt = (now - tLoop) * 1e-6; tLoop = now;
  if (dt > 0.02) dt = 0.02;
  uint32_t ms = millis();
  serialPoll();

  // ---- 1. Nhận lệnh + gửi telemetry kèm ACK ----
  if (radio.available()) {
    CtrlPkt p; radio.read(&p, sizeof(p));
    if (p.crc == crc8(&p, sizeof(p) - 1)) { rx = p; lastRx = ms; everRx = true; }
    radio.writeAckPayload(1, &tel, sizeof(tel));
  }
  linkOk = everRx && (ms - lastRx) < FAILSAFE_MS;

  // ---- 2. Pin ----
  if (USE_VBAT) {
    vbat = vbat * 0.98 + 0.02 * (analogRead(PIN_VBAT) * (5000.0 / 1023.0) * VDIV);
    lowBat  = vbat > 6000 && vbat < V_WARN;             // >6V: có pin thật
    critBat = vbat > 6000 && vbat < V_CRIT;
  }

  // ---- 3. Lệnh hiệu lực (failsafe) ----
  CtrlPkt c = rx;
  static bool wasLink = false;
  if (!linkOk) {
    if (wasLink) fsThr = rx.thr;
    c.roll = c.pitch = c.yaw = 0; c.flags &= ~F_ACRO;
    if (armed) { fsThr -= FS_DESCENT * dt; if (fsThr < 1100) { armed = false; armLock = true; } }
    c.thr = (uint16_t)max(fsThr, 1000.0f);
  }
  wasLink = linkOk;
  bool acro = c.flags & F_ACRO;

  // ---- 4. IMU + bộ lọc bù ----
  float ax, ay, az;
  if (imuRead(ax, ay, az, gx, gy, gz)) {
    imuFail = 0; imuOk = true;
    gx -= gx0; gy -= gy0; gz -= gz0;
    float accRoll  = atan2(ay, az) * RAD_TO_DEG - cfg.rollTrim;
    float accPitch = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG - cfg.pitchTrim;
    float mag = sqrt(ax * ax + ay * ay + az * az) / 8192.0;   // đơn vị g
    float a = (mag > 0.75 && mag < 1.25) ? ALPHA : 1.0;       // bỏ accel khi rung/gia tốc mạnh
    roll  = a * (roll  + gx * dt) + (1 - a) * accRoll;
    pitch = a * (pitch + gy * dt) + (1 - a) * accPitch;
  } else if (++imuFail >= 5) { imuOk = false; armed = false; armLock = true; }

  // ---- 5. ARM / DISARM ----
  if (linkOk) {
    if (!(c.flags & F_ARM)) { armed = false; armLock = false; }
    else if (!armed && !armLock && imuOk && !critBat && c.thr < THR_ARM_MAX &&
             fabs(roll) < 20 && fabs(pitch) < 20) {
      armed = true; iR = iP = 0; chirpUntil = ms + 200;
    }
  }
  if (armed && !acro && (fabs(roll) > 75 || fabs(pitch) > 75)) { armed = false; armLock = true; } // lật

  // ---- 6. PID + mixer ----
  if (armed && imuOk && c.thr >= THR_ARM_MAX) {
    float sr = expoCurve(c.roll / 100.0f), sp = expoCurve(c.pitch / 100.0f), sy = expoCurve(c.yaw / 100.0f);
    float oR, oP, oY = cfg.ky * (-sy * MAX_YAW_RATE - gz);
    if (!acro) {                                        // ANGLE: tự cân bằng
      float eR = sr * MAX_ANGLE - roll, eP = -sp * MAX_ANGLE - pitch;
      iR = constrain(iR + eR * cfg.ki * dt, -I_LIM, I_LIM);
      iP = constrain(iP + eP * cfg.ki * dt, -I_LIM, I_LIM);
      oR = cfg.kp * eR + iR - cfg.kd * gx;
      oP = cfg.kp * eP + iP - cfg.kd * gy;
    } else {                                            // ACRO: điều khiển tốc độ quay
      iR = iP = 0;
      oR = cfg.kr * ( sr * ACRO_RATE - gx);
      oP = cfg.kr * (-sp * ACRO_RATE - gy);
    }
    float t = min((uint16_t)c.thr, critBat ? THR_CRIT_LIMIT : THR_LIMIT);
    float m[4] = { t + oP + oR + oY,     // M0 Trước-Trái
                   t + oP - oR - oY,     // M1 Trước-Phải
                   t - oP + oR - oY,     // M2 Sau-Trái
                   t - oP - oR + oY };   // M3 Sau-Phải
    for (uint8_t i = 0; i < 4; i++) esc[i].writeMicroseconds(constrain((int)m[i], ESC_IDLE, ESC_MAX));
  } else {
    iR = iP = 0; writeAllEsc(ESC_MIN);
  }

  // ---- 7. Camera: gimbal nghiêng + bật/tắt nguồn ----
  float target = 40.0 + c.camTilt * (100.0 / 255.0);    // 40..140 độ
  camAngle += (target - camAngle) * 0.1;
  camServo.write((int)camAngle);
  digitalWrite(PIN_CAMPWR, (c.flags & F_CAM) ? HIGH : LOW);

  // ---- 8. Telemetry + chỉ báo ----
  tel.vbat = (uint16_t)vbat;
  tel.roll = (int8_t)constrain(roll, -127, 127); tel.pitch = (int8_t)constrain(pitch, -127, 127);
  tel.state = (armed ? S_ARMED : 0) | (lowBat ? S_LOWBAT : 0) | (imuOk ? 0 : S_IMUERR) | (acro ? S_ACRO : 0);
  bool gpsOk = gps.fix && (ms - gps.tFix) < 3000;
  if (gpsOk) tel.state |= S_GPSFIX;
  tel.lat = gps.lat; tel.lon = gps.lon; tel.alt = gps.alt; tel.spd = gps.spd;
  tel.hdg2 = gps.hdg2; tel.sats = gps.sats; tel.hdop = gps.hdop;
  tel.crc = crc8(&tel, sizeof(tel) - 1);
  indicators(c.flags & F_BEEP);

  // ---- 9. Debug (10 Hz) ----
  if (debugOn && ms - tDbg >= 200) {
    tDbg = ms;
    Serial.print(armed ? F("ARM ") : F("DIS ")); Serial.print(acro ? F("ACRO ") : F("ANGL "));
    Serial.print(F("R=")); Serial.print(roll, 1); Serial.print(F(" P=")); Serial.print(pitch, 1);
    Serial.print(F(" Thr=")); Serial.print(c.thr); Serial.print(F(" V=")); Serial.print(vbat / 1000.0, 2);
    Serial.println(linkOk ? F(" LINK") : F(" NOLINK"));
  }
}
#endif  // ROLE_DRONE

// ===========================================================================
// ============================ VAI TRÒ: TAY CẦM =============================
// ===========================================================================
#ifdef ROLE_TRANSMITTER

const uint8_t PIN_THR = A0, PIN_YAW = A1, PIN_ROLL = A2, PIN_PITCH = A3, PIN_CAMTILT = A4;
const uint8_t PIN_ARM = 2, PIN_MODE = 3, PIN_CAMSW = 4, PIN_FIND = 5, PIN_BUZZ = 6, PIN_LED = 9;
const int DEAD = 25;                         // vùng chết quanh tâm joystick (ADC)
const uint8_t SEND_MS = 10;                  // 100 Hz

int center[4];
CtrlPkt tx = {1000, 0, 0, 0, 128, 0, 0, 0};
TelPkt  tel = {0, 0, 0, 0, 0};
bool armLatch = true, telValid = false;
uint32_t tSend = 0, lastAck = 0, tPrint = 0;

int readAvg(uint8_t pin) { int s = 0; for (uint8_t i = 0; i < 4; i++) s += analogRead(pin); return s / 4; }

int8_t stick(uint8_t idx, uint8_t pin, bool invert) {
  int v = readAvg(pin) - center[idx];
  if (abs(v) < DEAD) v = 0; else v += (v > 0) ? -DEAD : DEAD;
  long o = constrain((long)v * 100L / (480 - DEAD), -100L, 100L);
  return (int8_t)(invert ? -o : o);
}

void setup() {
  Serial.begin(9600);                         // 9600: khớp module BLE HM-10
  pinMode(PIN_ARM, INPUT_PULLUP); pinMode(PIN_MODE, INPUT_PULLUP);
  pinMode(PIN_CAMSW, INPUT_PULLUP); pinMode(PIN_FIND, INPUT_PULLUP);
  pinMode(PIN_BUZZ, OUTPUT); pinMode(PIN_LED, OUTPUT);
  delay(300);
  center[0] = readAvg(PIN_YAW); center[1] = readAvg(PIN_ROLL); center[2] = readAvg(PIN_PITCH);
  if (!radioInit(false)) {                   // lỗi NRF24: nháy đèn liên tục
    for (;;) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(120); }
  }
  digitalWrite(PIN_BUZZ, HIGH); delay(80); digitalWrite(PIN_BUZZ, LOW);
  Serial.println(F("FLYCAM PRO - TAY CAM san sang"));
}

void loop() {
  uint32_t ms = millis();
  if (ms - tSend < SEND_MS) return;
  tSend = ms;

  // ---- Đọc cần điều khiển ----
  tx.thr     = (uint16_t)constrain(map(readAvg(PIN_THR), 30, 990, 1000, 2000), 1000, 2000);
  tx.yaw     = stick(0, PIN_YAW,   false);
  tx.roll    = stick(1, PIN_ROLL,  false);
  tx.pitch   = stick(2, PIN_PITCH, true);        // đẩy cần lên = bay tới (đảo nếu ngược)
  tx.camTilt = (uint8_t)constrain(map(readAvg(PIN_CAMTILT), 0, 1023, 0, 255), 0, 255);

  // ---- Công tắc (ARM có khóa an toàn: phải gạt OFF rồi ON sau khi cấp điện) ----
  bool armSw = digitalRead(PIN_ARM) == LOW;
  if (!armSw) armLatch = false;
  tx.flags = 0;
  if (armSw && !armLatch)               tx.flags |= F_ARM;
  if (digitalRead(PIN_MODE)  == LOW)    tx.flags |= F_ACRO;
  if (digitalRead(PIN_CAMSW) == LOW)    tx.flags |= F_CAM;
  if (digitalRead(PIN_FIND)  == LOW)    tx.flags |= F_BEEP;
  tx.seq++;
  tx.crc = crc8(&tx, sizeof(tx) - 1);

  // ---- Gửi + nhận telemetry ----
  if (radio.write(&tx, sizeof(tx))) {
    lastAck = ms;
    if (radio.isAckPayloadAvailable()) {
      TelPkt t; radio.read(&t, sizeof(t));
      if (t.crc == crc8(&t, sizeof(t) - 1)) { tel = t; telValid = true; }
    }
  }
  bool link = (ms - lastAck) < 300;

  // ---- LED + còi ----
  digitalWrite(PIN_LED, link ? HIGH : ((ms / 250) & 1));
  bool buz = false;
  if (telValid && link && (tel.state & S_LOWBAT)) buz = (ms % 1000) < 200;    // pin yếu
  if (!link && lastAck != 0)                      buz = (ms / 100) & 1;       // mất liên kết
  if (telValid && link && (tel.state & S_IMUERR)) buz = true;
  digitalWrite(PIN_BUZZ, buz);

  // ---- Gửi dữ liệu cho điện thoại 2 Hz (UART -> module BLE; cũng hiện trên Serial Monitor) ----
  if (ms - tPrint >= 500) {
    tPrint = ms;
    if (link && telValid) {
      Serial.print(F("$FC,")); Serial.print(tel.vbat);   Serial.print(',');
      Serial.print(tel.roll);  Serial.print(',');         Serial.print(tel.pitch); Serial.print(',');
      Serial.print(tel.state); Serial.print(',');         Serial.print(tel.lat);   Serial.print(',');
      Serial.print(tel.lon);   Serial.print(',');         Serial.print(tel.alt);   Serial.print(',');
      Serial.print(tel.spd);   Serial.print(',');         Serial.print(tel.hdg2 * 2); Serial.print(',');
      Serial.print(tel.sats);  Serial.print(',');         Serial.println(tel.hdop);
    } else Serial.println(F("$NL"));                      // mất liên kết với máy bay
  }
}
#endif  // ROLE_TRANSMITTER
