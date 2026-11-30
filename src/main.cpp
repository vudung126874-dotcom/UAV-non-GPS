#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h> 
#include "SensorsGY87.h"
#include "SensorVL53L1X.h"
#include "SensorPMW3901.h"
#include "SensorCompass.h"
#include "PIDController.h"

const int PIN_PMW_CS = 5;
const int PIN_MOTOR_1 = 25; // Front-Left  (FL)
const int PIN_MOTOR_2 = 26; // Front-Right (FR)
const int PIN_MOTOR_3 = 27; // Rear-Right  (RR)
const int PIN_MOTOR_4 = 33; // Rear-Left   (RL) 

const int LEDC_FREQ_HZ = 50;
const int LEDC_RESOLUTION_BITS = 16;
const int LEDC_CH_1 = 0, LEDC_CH_2 = 1, LEDC_CH_3 = 2, LEDC_CH_4 = 3;

const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;
const int ESC_ARM_US = 1000;

// ===============================================================================
const char *ssid = "ESP32_Drone_AP";
const char *password = "12345678";
const int localPort = 4210;
WiFiUDP udp;
char packetBuffer[255];

const int TELEMETRY_PORT = 4211;
IPAddress groundStationIP;
bool groundStationKnown = false;
unsigned long lastTelemetryMillis = 0;
const unsigned long TELEMETRY_PERIOD_MS = 50;

SensorsGY87 gy87;
SensorVL53L1X_Module vl53;
SensorPMW3901 pmw;
SensorCompass compass;
Preferences prefs;

PIDController posX_PID(0.0, 0.0, 0.0);
PIDController posY_PID(0.0, 0.0, 0.0);
PIDController altitudePID(0.0, 0.0, 0.0);
PIDController rollAnglePID(0.0, 0.0, 0.0);
PIDController rollRatePID(0.0, 0.0, 0.0);
PIDController pitchAnglePID(0.0, 0.0, 0.0);
PIDController pitchRatePID(0.0, 0.0, 0.0);


PIDController yawAnglePID(0.0, 0.0, 0.0);
PIDController yawRatePID(0.0, 0.0, 0.0);

const float MAX_TILT_ANGLE_DEG   = 15.0f;
const float MAX_ANGLE_RATE_DPS   = 200.0f;
const float MAX_RATE_CORRECTION  = 400.0f;
const float MAX_ALT_CORRECTION   = 300.0f;

float targetPosX = 0.0;
float targetPosY = 0.0;
float targetAltitude = 1.0;
float targetThrottleBase = 1200.0;
float targetYaw = 0.0; 

float currentRoll = 0.0, currentPitch = 0.0;


float rollOffsetAtArm = 0.0f;
float pitchOffsetAtArm = 0.0f;
float currentRateRoll = 0.0, currentRatePitch = 0.0, currentRateYaw = 0.0;
float currentAltitude = 0.0;
float currentPosX = 0.0, currentPosY = 0.0;
float currentYaw = 0.0;


unsigned long lastCompassReadMs = 0;
const unsigned long COMPASS_READ_PERIOD_MS = 50; // 20Hz, đủ mượt cho yaw


unsigned long lastTofReadMs = 0;
const unsigned long TOF_READ_PERIOD_MS = 50; // khớp đúng startContinuous(50)
float lastTofDist = -1.0f; // giữ giá trị cũ giữa các lần đọc thực sự


int tofFailStreak = 0;
const int TOF_FAIL_STREAK_THRESHOLD = 20; // ~1 giây liên tục lỗi (20 x 50ms)


float baroAltitudeOffset = 0.0f;
bool baroCalibrated = false;

bool motorsArmed = false;
unsigned long lastPacketMillis = 0;
const unsigned long FAILSAFE_TIMEOUT_MS = 500;

unsigned long lastLoopMicros = 0;
const unsigned long LOOP_PERIOD_US = 10000;



bool imuOK = false;
bool imuCalibrated = false;
bool baroOK = false;
bool tofOK = false;
bool flowOK = false;
bool compassOK = false; 

// ============================ HÀM HỖ TRỢ ============================

void writeMotorUs(int channel, float microseconds) {
  microseconds = constrain(microseconds, ESC_MIN_US, ESC_MAX_US);
  uint32_t maxDuty = (1UL << LEDC_RESOLUTION_BITS) - 1;
  uint32_t duty = (uint32_t)((microseconds / 20000.0f) * maxDuty);
  ledcWrite(channel, duty);
}

void resetAllPIDs() {
  
  posX_PID.reset();
  posY_PID.reset();
  altitudePID.reset();
  rollAnglePID.reset();
  rollRatePID.reset();
  pitchAnglePID.reset();
  pitchRatePID.reset();
  yawAnglePID.reset();
  yawRatePID.reset();
}


float shortestYawError(float target, float current) {
  float error = target - current;
  while (error > 180.0f) error -= 360.0f;
  while (error < -180.0f) error += 360.0f;
  return error;
}

void disarmMotors() {
  motorsArmed = false;
  resetAllPIDs();
  writeMotorUs(LEDC_CH_1, ESC_ARM_US);
  writeMotorUs(LEDC_CH_2, ESC_ARM_US);
  writeMotorUs(LEDC_CH_3, ESC_ARM_US);
  writeMotorUs(LEDC_CH_4, ESC_ARM_US);
}


bool canArm() {
  bool hasAltitudeSource = tofOK || baroOK;

  return imuOK && imuCalibrated && flowOK && hasAltitudeSource;
}

void runCompassCalibration() {
  if (!compassOK) {
    Serial.println("[CAL] Không có la bàn, không thể hiệu chỉnh.");
    return;
  }
  if (motorsArmed) {
    Serial.println("[CAL] TỪ CHỐI: phải DISARM trước khi hiệu chỉnh la bàn.");
    return;
  }

  const unsigned long CAL_DURATION_MS = 15000; // 15 giây để xoay đủ 360°
  Serial.println("[CAL] Bắt đầu hiệu chỉnh la bàn — XOAY DRONE BẰNG TAY ĐỦ 360°");
  Serial.println("[CAL] trong 15 giây tới (động cơ vẫn tắt, an toàn tuyệt đối)...");

  int16_t minX = 32767, maxX = -32768;
  int16_t minY = 32767, maxY = -32768;
  int16_t minZ = 32767, maxZ = -32768;
  unsigned long startMs = millis();
  unsigned long lastReportMs = startMs;
  int sampleCount = 0;

  while (millis() - startMs < CAL_DURATION_MS) {
    int16_t mx, my, mz;
    if (compass.getRawMagnetometer(mx, my, mz)) {
      minX = min(minX, mx); maxX = max(maxX, mx);
      minY = min(minY, my); maxY = max(maxY, my);
      minZ = min(minZ, mz); maxZ = max(maxZ, mz);
      sampleCount++;
    }
    if (millis() - lastReportMs >= 2000) {
      lastReportMs = millis();
      int secLeft = (CAL_DURATION_MS - (millis() - startMs)) / 1000;
      Serial.printf("[CAL] Còn %d giây... (đã lấy %d mẫu)\n", secLeft, sampleCount);
    }
    delay(20);
  }

  if (sampleCount < 20) {
    Serial.println("[CAL] THẤT BẠI: quá ít mẫu đọc được, kiểm tra lại la bàn.");
    return;
  }

  float offsetX = (minX + maxX) / 2.0f;
  float offsetY = (minY + maxY) / 2.0f;
  float offsetZ = (minZ + maxZ) / 2.0f;

  compass.setCalibrationOffset(offsetX, offsetY, offsetZ);

  // Lưu bền vào flash (NVS) — giữ nguyên qua các lần mất điện/reset, không
  // cần hiệu chỉnh lại mỗi lần khởi động.
  prefs.begin("compass_cal", false);
  prefs.putFloat("offX", offsetX);
  prefs.putFloat("offY", offsetY);
  prefs.putFloat("offZ", offsetZ);
  prefs.end();

  Serial.printf("[CAL] HOÀN TẤT. Offset: X=%.1f Y=%.1f Z=%.1f (đã lưu vào flash)\n",
                offsetX, offsetY, offsetZ);
}

void handleSetPidCommand(char *cmd) {
  char name[16];
  float kp, ki, kd;
  int parsed = sscanf(cmd, "SET_PID,%15[^,],%f,%f,%f", name, &kp, &ki, &kd);
  if (parsed != 4) {
    Serial.println("[SET_PID] Sai định dạng. Đúng: SET_PID,<TEN>,<Kp>,<Ki>,<Kd>");
    return;
  }

  PIDController *target = nullptr;
  if (strcmp(name, "POSX") == 0) target = &posX_PID;
  else if (strcmp(name, "POSY") == 0) target = &posY_PID;
  else if (strcmp(name, "ALT") == 0) target = &altitudePID;
  else if (strcmp(name, "ROLL_ANGLE") == 0) target = &rollAnglePID;
  else if (strcmp(name, "ROLL_RATE") == 0) target = &rollRatePID;
  else if (strcmp(name, "PITCH_ANGLE") == 0) target = &pitchAnglePID;
  else if (strcmp(name, "PITCH_RATE") == 0) target = &pitchRatePID;
  else if (strcmp(name, "YAW_ANGLE") == 0) target = &yawAnglePID;
  else if (strcmp(name, "YAW_RATE") == 0) target = &yawRatePID;

  if (target == nullptr) {
    Serial.printf("[SET_PID] Tên không hợp lệ: '%s'\n", name);
    return;
  }

  target->setTunings(kp, ki, kd);
  target->reset(); // tránh integral cũ (theo hệ số trước) gây giật khi đổi hệ số
  Serial.printf("[SET_PID] %s: Kp=%.3f Ki=%.3f Kd=%.3f (CHƯA lưu vào code, chỉ tạm thời)\n",
                name, kp, ki, kd);
}

void handleIncomingPacket(int len) {
  packetBuffer[len] = '\0';

  if (strncmp(packetBuffer, "ARM", 3) == 0) {
    if (!canArm()) {
      Serial.println("[CMD] TỪ CHỐI ARM: thiếu cảm biến bắt buộc (xem log lúc khởi động).");
      return;
    }
    motorsArmed = true;
    resetAllPIDs();

    // BÙ LỆCH LẮP ĐẶT: ghi lại Roll/Pitch hiện tại làm mốc 0 mới — bù cho
    // việc board GY-87 không nằm phẳng hoàn toàn trên khung drone. Từ giờ,
    // PID roll/pitch sẽ dùng (currentRoll - rollOffsetAtArm) thay vì
    // currentRoll thô — nếu drone THỰC SỰ cân bằng lúc ARM, sai số sẽ là 0
    // đúng như mong đợi, thay vì báo lệch do offset cơ khí của board.
    // QUAN TRỌNG: phải giữ drone THẬT SỰ CÂN BẰNG lúc bấm ARM, nếu không góc
    // nghiêng thật lúc đó sẽ bị "đóng băng" thành mốc 0 sai.
    rollOffsetAtArm = currentRoll;
    pitchOffsetAtArm = currentPitch;
    Serial.printf("[CMD] Bù lệch lắp đặt: RollOffset=%.2f° PitchOffset=%.2f°\n",
                  rollOffsetAtArm, pitchOffsetAtArm);

    // SỬA LỖI QUAN TRỌNG: khóa targetYaw theo ĐÚNG hướng hiện tại lúc ARM,
    // thay vì để mặc định 0° (hướng bắc từ la bàn). Trước đây, nếu drone
    // không tình cờ đang hướng bắc lúc arm, yawAnglePID sẽ cố xoay drone về
    // 0° với sai số góc rất lớn, sinh ra tín hiệu hiệu chỉnh yaw cực mạnh,
    // làm 2 động cơ đối diện (theo đường chéo) bị đẩy xuống dưỡng ngưỡng ESC
    // nhận diện "dừng" trong khi 2 động cơ còn lại bị đẩy lên cao — đúng
    // hiện tượng "2 động cơ quay, 2 động cơ không quay" đã gặp phải.
    if (compass.isOK()) {
      targetYaw = currentYaw;
      Serial.printf("[CMD] Khóa targetYaw theo hướng hiện tại: %.1f°\n", targetYaw);
    }
    Serial.println("[CMD] Motors ARMED");
    return;
  }
  if (strncmp(packetBuffer, "DISARM", 6) == 0) {
    disarmMotors();
    Serial.println("[CMD] Motors DISARMED");
    return;
  }
  if (strncmp(packetBuffer, "CAL_COMPASS", 11) == 0) {
    runCompassCalibration();
    return;
  }
  if (strncmp(packetBuffer, "SET_PID", 7) == 0) {
    handleSetPidCommand(packetBuffer);
    return;
  }

  // Hỗ trợ cả 2 định dạng: "x,y,alt" (giữ nguyên yaw cũ) hoặc "x,y,alt,yaw"
  // (cập nhật cả yaw) — tương thích ngược với ứng dụng Qt cũ chưa có ô nhập yaw.
  float x, y, alt, yaw;
  int parsed = sscanf(packetBuffer, "%f,%f,%f,%f", &x, &y, &alt, &yaw);
  if (parsed == 4) {
    targetPosX = x;
    targetPosY = y;
    targetAltitude = alt;
    targetYaw = yaw;
    lastPacketMillis = millis();
    Serial.printf("[SETPOINT] Nhận OK (4 trường): X=%.2f Y=%.2f Alt=%.2f Yaw=%.1f\n", x, y, alt, yaw);
  } else if (parsed == 3) {
    targetPosX = x;
    targetPosY = y;
    targetAltitude = alt;
    lastPacketMillis = millis();
    Serial.printf("[SETPOINT] Nhận OK (3 trường): X=%.2f Y=%.2f Alt=%.2f\n", x, y, alt);
  } else {
    // QUAN TRỌNG: log rõ khi gói tin KHÔNG khớp cả ARM/DISARM/CAL_COMPASS/
    // SET_PID lẫn định dạng setpoint — trước đây trường hợp này bị BỎ QUA
    // HOÀN TOÀN không một dòng log nào, khiến không thể biết gói tin có tới
    // nơi hay không, hay tới nơi nhưng sai định dạng.
    Serial.printf("[SETPOINT] LỖI parse (parsed=%d): nội dung gói tin = \"%s\"\n", parsed, packetBuffer);
  }
}

#include <functional>

bool retryInit(const char *name, std::function<bool()> initFn) {
  const int MAX_ATTEMPTS = 5;
  for (int attempt = 1; attempt <= MAX_ATTEMPTS; attempt++) {
    if (initFn()) {
      if (attempt > 1) {
        Serial.printf("  [%s] Thành công sau %d lần thử.\n", name, attempt);
      }
      return true;
    }
    Serial.printf("  [%s] Thử lần %d/%d thất bại, thử lại...\n", name, attempt, MAX_ATTEMPTS);
    delay(200);
  }
  Serial.printf("  [%s] THẤT BẠI sau %d lần thử — kiểm tra lại dây/nguồn.\n", name, MAX_ATTEMPTS);
  return false;
}

void enableMPU6050Bypass() {
  const uint8_t MPU_ADDR = 0x68;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6A); // USER_CTRL
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(10);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x37); // INT_PIN_CFG
  Wire.write(0x02);
  Wire.endTransmission(true);
  delay(10);
}



void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.softAP(ssid, password);
  udp.begin(localPort);

  Wire.begin(21, 22);
  Wire.setClock(100000); 

  imuOK = retryInit("IMU/MPU6050", [&]() { return gy87.init(); });
  baroOK = gy87.isBaroOK(); // baro được init cùng lúc bên trong gy87.init()

  if (imuOK) {
    enableMPU6050Bypass();

    Serial.println("[IMU] Đặt drone nằm yên, hoàn toàn phẳng, không rung, không cầm tay...");
    delay(500); // để rung động lúc cấp nguồn/đặt drone xuống lắng hẳn trước khi lấy mẫu
    bool gyroCalOK = gy87.calibrateGyroBias(500);
    gy87.primeAngleFilter(100);
    imuCalibrated = gyroCalOK; // primeAngleFilter() luôn "xong", nhưng nếu bias lỗi thì không nên cho ARM
    if (!imuCalibrated) {
      Serial.println("[IMU] CẢNH BÁO: hiệu chuẩn gyro thất bại — ARM sẽ bị từ chối cho tới khi khởi động lại với I2C ổn định.");
    }
  }

  tofOK = retryInit("VL53L1X", [&]() { return vl53.init(); });
  flowOK = retryInit("PMW3901", [&]() { return pmw.init(PIN_PMW_CS); });
  compassOK = compass.init(); // la bàn không bắt buộc, không cần retry mạnh

  if (compassOK) {
    prefs.begin("compass_cal", true); // chế độ chỉ đọc
    float offX = prefs.getFloat("offX", 0.0f);
    float offY = prefs.getFloat("offY", 0.0f);
    float offZ = prefs.getFloat("offZ", 0.0f);
    prefs.end();
    compass.setCalibrationOffset(offX, offY, offZ);
    if (offX != 0.0f || offY != 0.0f || offZ != 0.0f) {
      Serial.printf("Compass: đã nạp hiệu chỉnh cũ từ flash (X=%.1f Y=%.1f Z=%.1f)\n", offX, offY, offZ);
    } else {
      Serial.println("Compass: CHƯA hiệu chỉnh — gửi lệnh 'CAL_COMPASS' qua UDP để hiệu chỉnh (lúc chưa arm).");
    }
  }

  if (tofOK && baroOK) {
    const int CAL_SAMPLES = 20;
    float sumTof = 0, sumBaro = 0;
    int validCount = 0;
    Serial.println("Đang hiệu chỉnh Baro theo TOF — giữ drone yên, trong tầm đo TOF (0-4m)...");
    for (int i = 0; i < CAL_SAMPLES; i++) {
      float tofSample = vl53.getDistanceMeters();
      float baroSample = gy87.getBarometricAltitude();
      if (tofSample > 0 && tofSample < 4.0) {
        sumTof += tofSample;
        sumBaro += baroSample;
        validCount++;
      }
      delay(50); // khớp tốc độ cập nhật TOF
    }
    if (validCount >= CAL_SAMPLES / 2) { // ít nhất nửa số mẫu hợp lệ mới tin cậy
      float avgTof = sumTof / validCount;
      float avgBaro = sumBaro / validCount;
      baroAltitudeOffset = avgBaro - avgTof;
      baroCalibrated = true;
      Serial.printf("Hiệu chỉnh Baro xong: offset=%.2fm (avgTof=%.3fm, avgBaro=%.2fm, %d/%d mẫu hợp lệ)\n",
                    baroAltitudeOffset, avgTof, avgBaro, validCount, CAL_SAMPLES);
    } else {
      Serial.println("CẢNH BÁO: Không đủ mẫu TOF hợp lệ để hiệu chỉnh Baro — "
                      "drone có thể đang ở ngoài tầm đo TOF (0-4m) lúc khởi động. "
                      "Baro sẽ dùng giá trị thô, có thể gây nhảy độ cao nếu phải "
                      "chuyển từ TOF sang Baro trong lúc bay.");
    }
  }

  Serial.println("===== KẾT QUẢ KHỞI TẠO CẢM BIẾN =====");
  Serial.printf("  IMU (MPU6050):     %s\n", imuOK ? "OK" : "LỖI");
  Serial.printf("  Baro (BMP180):     %s\n", baroOK ? "OK" : "LỖI (không dùng được độ cao >4m)");
  Serial.printf("  ToF (VL53L1X):     %s\n", tofOK ? "OK" : "LỖI");
  Serial.printf("  Optical Flow (PMW3901): %s\n", flowOK ? "OK" : "LỖI");
  Serial.printf("  Compass:           %s\n", compassOK ? "OK (Yaw Angle Hold)" : "KHÔNG CÓ (Yaw Rate dự phòng)");
  Serial.printf("  => Cho phép ARM: %s\n", canArm() ? "CÓ" : "KHÔNG — kiểm tra lại phần cứng ở trên");
  Serial.println("======================================");

  ledcSetup(LEDC_CH_1, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);
  ledcSetup(LEDC_CH_2, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);
  ledcSetup(LEDC_CH_3, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);
  ledcSetup(LEDC_CH_4, LEDC_FREQ_HZ, LEDC_RESOLUTION_BITS);
  ledcAttachPin(PIN_MOTOR_1, LEDC_CH_1);
  ledcAttachPin(PIN_MOTOR_2, LEDC_CH_2);
  ledcAttachPin(PIN_MOTOR_3, LEDC_CH_3);
  ledcAttachPin(PIN_MOTOR_4, LEDC_CH_4);

  disarmMotors();

  lastPacketMillis = millis();
  lastLoopMicros = micros();

  Serial.println("Hệ thống Drone: Autonomous Position Control đã sẵn sàng!");
  Serial.println("Gửi 'ARM' qua UDP để cho phép động cơ quay (nếu đủ cảm biến).");
}

// ============================ LOOP ============================

void loop() {
  unsigned long nowMicros = micros();

  if (nowMicros - lastLoopMicros >= LOOP_PERIOD_US) {
    float dt = (nowMicros - lastLoopMicros) / 1000000.0f;
    lastLoopMicros += LOOP_PERIOD_US;

    int packetSize = udp.parsePacket();
    if (packetSize > 0 && packetSize < 255) {
      groundStationIP = udp.remoteIP();
      groundStationKnown = true;
      // SỬA LỖI: cập nhật mốc failsafe ngay khi nhận BẤT KỲ gói tin hợp lệ nào
      // (ARM, DISARM, CAL_COMPASS, SET_PID, hay setpoint) — không chỉ khi
      // nhận setpoint như trước. Mục đích của failsafe là phát hiện MẤT KẾT
      // NỐI (link còn sống hay không), không phải "có setpoint mới hay
      // không" — trước đây chỉ setpoint mới cập nhật mốc này, khiến lệnh ARM
      // gửi riêng lẻ (không kèm setpoint ngay sau) bị coi là "mất kết nối"
      // và tự DISARM ngay lập tức.
      lastPacketMillis = millis();
      int len = udp.read(packetBuffer, 254);
      if (len > 0) handleIncomingPacket(len);
    }

    if (motorsArmed && (millis() - lastPacketMillis > FAILSAFE_TIMEOUT_MS)) {
      Serial.println("[FAILSAFE] Mất kết nối UDP -> DISARM động cơ!");
      disarmMotors();
    }

    if (tofOK) {
      if (millis() - lastTofReadMs >= TOF_READ_PERIOD_MS) {
        lastTofReadMs = millis();
        lastTofDist = vl53.getDistanceMeters();
      }
      if (lastTofDist > 0 && lastTofDist < 4.0) {
        currentAltitude = lastTofDist;
        tofFailStreak = 0; // TOF đọc lại tốt, reset bộ đếm lỗi liên tiếp
      } else {
        tofFailStreak++;
        if (tofFailStreak >= TOF_FAIL_STREAK_THRESHOLD && baroOK) {
        
          float rawBaro = gy87.getBarometricAltitude();
          currentAltitude = baroCalibrated ? (rawBaro - baroAltitudeOffset) : rawBaro;
          if (tofFailStreak == TOF_FAIL_STREAK_THRESHOLD) { // chỉ in 1 lần lúc mới chuyển
            Serial.printf("[TOF-LOST] t=%lu mất TOF liên tục %d chu kỳ -> chuyển hẳn sang Baro (%s)\n",
                          millis(), tofFailStreak, baroCalibrated ? "đã hiệu chỉnh" : "CHƯA hiệu chỉnh, có thể lệch");
          }
        }
      
      }
    } else if (baroOK) {
      float rawBaro = gy87.getBarometricAltitude();
      currentAltitude = baroCalibrated ? (rawBaro - baroAltitudeOffset) : rawBaro;
    }

    if (imuOK) {
      bool imuReadOK = gy87.updateIMU(currentRoll, currentPitch, currentRateRoll, currentRatePitch, currentRateYaw);
      if (!imuReadOK) {
        Serial.printf("[IMU-FAIL] t=%lu đọc I2C thất bại chu kỳ này\n", millis());
      }
    }

    bool compassLiveOK = compass.isOK();
    if (compassLiveOK && (millis() - lastCompassReadMs >= COMPASS_READ_PERIOD_MS)) {
      lastCompassReadMs = millis();
      int prevFailCount = compass.getConsecutiveFailures();
      currentYaw = compass.getHeadingDegrees(currentRoll, currentPitch);
      if (compass.getConsecutiveFailures() > prevFailCount) {
        Serial.printf("[COMPASS-FAIL] t=%lu đọc I2C thất bại (lần lỗi liên tiếp: %d)\n",
                      millis(), compass.getConsecutiveFailures());
      }
    }

    float dummyVelX = 0.0f, dummyVelY = 0.0f;
    if (flowOK) {
      pmw.update(currentAltitude, dt, dummyVelX, dummyVelY, currentPosX, currentPosY);
    }

    float desiredPitchFromPos = posX_PID.compute(targetPosX, currentPosX, dt);
    float desiredRollFromPos  = posY_PID.compute(targetPosY, currentPosY, dt);

    desiredPitchFromPos = constrain(desiredPitchFromPos, -MAX_TILT_ANGLE_DEG, MAX_TILT_ANGLE_DEG);
    desiredRollFromPos  = constrain(desiredRollFromPos, -MAX_TILT_ANGLE_DEG, MAX_TILT_ANGLE_DEG);


    float rollCorrected = currentRoll - rollOffsetAtArm;
    float pitchCorrected = currentPitch - pitchOffsetAtArm;

    float desiredRollRate = rollAnglePID.compute(desiredRollFromPos, rollCorrected, dt);
    desiredRollRate = constrain(desiredRollRate, -MAX_ANGLE_RATE_DPS, MAX_ANGLE_RATE_DPS);
    float rollCorrection = rollRatePID.compute(desiredRollRate, currentRateRoll, dt);
    rollCorrection = constrain(rollCorrection, -MAX_RATE_CORRECTION, MAX_RATE_CORRECTION);

    float desiredPitchRate = pitchAnglePID.compute(desiredPitchFromPos, pitchCorrected, dt);
    desiredPitchRate = constrain(desiredPitchRate, -MAX_ANGLE_RATE_DPS, MAX_ANGLE_RATE_DPS);
    float pitchCorrection = pitchRatePID.compute(desiredPitchRate, currentRatePitch, dt);
    pitchCorrection = constrain(pitchCorrection, -MAX_RATE_CORRECTION, MAX_RATE_CORRECTION);

    float throttleCorrection = altitudePID.compute(targetAltitude, currentAltitude, dt);
    throttleCorrection = constrain(throttleCorrection, -MAX_ALT_CORRECTION, MAX_ALT_CORRECTION);
    float finalThrottle = constrain(targetThrottleBase + throttleCorrection, ESC_MIN_US, ESC_MAX_US);

    // --- YAW: 2 chế độ tùy có la bàn hay không ---
    float yawCorrection = 0.0f;
    if (compassLiveOK) {
      // Chế độ Yaw Angle Hold: giữ đúng hướng targetYaw, xử lý wrap-around 0-360
      float yawAngleError = shortestYawError(targetYaw, currentYaw);
      float desiredYawRate = yawAnglePID.compute(yawAngleError, 0.0f, dt); // error đã tính sẵn nên setpoint=error, measured=0
      desiredYawRate = constrain(desiredYawRate, -MAX_ANGLE_RATE_DPS, MAX_ANGLE_RATE_DPS);
      yawCorrection = yawRatePID.compute(desiredYawRate, currentRateYaw, dt);
      yawCorrection = constrain(yawCorrection, -MAX_RATE_CORRECTION, MAX_RATE_CORRECTION);
    } else if (imuOK) {
      // Chế độ dự phòng: không giữ hướng tuyệt đối, chỉ triệt tiêu xoay ngoài
      // ý muốn (setpoint tốc độ góc = 0) — giúp drone không tự xoay lung tung
      // dù không có la bàn để biết đang hướng về đâu.
      yawCorrection = yawRatePID.compute(0.0f, currentRateYaw, dt);
      yawCorrection = constrain(yawCorrection, -MAX_RATE_CORRECTION, MAX_RATE_CORRECTION);
    }

    float m1_FL = finalThrottle + rollCorrection - pitchCorrection + yawCorrection;
    float m2_FR = finalThrottle - rollCorrection - pitchCorrection - yawCorrection;
    float m3_RR = finalThrottle - rollCorrection + pitchCorrection + yawCorrection;
    float m4_RL = finalThrottle + rollCorrection + pitchCorrection - yawCorrection;

    // Lệnh motor thực sự được gửi ra (sau khi giới hạn PWM). Khi DISARM hoặc
    // failsafe, telemetry báo ESC_ARM_US thay vì giá trị mixer chưa áp dụng.
    float motor1OutUs = ESC_ARM_US;
    float motor2OutUs = ESC_ARM_US;
    float motor3OutUs = ESC_ARM_US;
    float motor4OutUs = ESC_ARM_US;

    if (motorsArmed) {
      
      if (!canArm()) {
        Serial.println("[SAFETY] Mất cảm biến bắt buộc trong lúc bay -> DISARM!");
        disarmMotors();
      } else {
        motor1OutUs = constrain(m1_FL, ESC_MIN_US, ESC_MAX_US);
        motor2OutUs = constrain(m2_FR, ESC_MIN_US, ESC_MAX_US);
        motor3OutUs = constrain(m3_RR, ESC_MIN_US, ESC_MAX_US);
        motor4OutUs = constrain(m4_RL, ESC_MIN_US, ESC_MAX_US);
        writeMotorUs(LEDC_CH_1, motor1OutUs);
        writeMotorUs(LEDC_CH_2, motor2OutUs);
        writeMotorUs(LEDC_CH_3, motor3OutUs);
        writeMotorUs(LEDC_CH_4, motor4OutUs);
      }
    } else {
      writeMotorUs(LEDC_CH_1, ESC_ARM_US);
      writeMotorUs(LEDC_CH_2, ESC_ARM_US);
      writeMotorUs(LEDC_CH_3, ESC_ARM_US);
      writeMotorUs(LEDC_CH_4, ESC_ARM_US);
    }

    if (groundStationKnown && (millis() - lastTelemetryMillis >= TELEMETRY_PERIOD_MS)) {
      lastTelemetryMillis = millis();
      udp.beginPacket(groundStationIP, TELEMETRY_PORT);
      // 12 trường gốc + 19 trường giám sát bộ điều khiển = 31 trường CSV.
      udp.printf("%lu,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.1f,%.2f,%.3f,"
                 "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                 "%.4f,%.4f,%.4f,%.1f,"
                 "%d,%d,%d,%d,%d,"
                 "%.0f,%.0f,%.0f,%.0f\n",
                 millis(), motorsArmed ? 1 : 0,
                 currentPosX, currentPosY, currentAltitude,
                 currentRoll, currentPitch, currentRateRoll, currentRatePitch,
                 finalThrottle, currentYaw, currentRateYaw,
                 desiredRollRate, desiredPitchRate,
                 rollCorrection, pitchCorrection, yawCorrection, throttleCorrection,
                 targetPosX, targetPosY, targetAltitude, targetYaw,
                 imuOK ? 1 : 0, flowOK ? 1 : 0, tofOK ? 1 : 0,
                 baroOK ? 1 : 0, compassLiveOK ? 1 : 0,
                 motor1OutUs, motor2OutUs, motor3OutUs, motor4OutUs);
      udp.endPacket();
    }
  }
}
