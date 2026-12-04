#include <Servo.h>

// ================== PIN KẾT NỐI ==================
const int ESC_PIN      = 9;   // ESC drive motor - TRÁNH TIMER CONFLICT
const int CAM_PIN      = 10;  // Servo pan camera
const int STEER_PIN    = 11;  // Servo lái
const int TRIG_PIN     = 4;   // SRF05 TRIG
const int ECHO_PIN     = 5;   // SRF05 ECHO

// ================== THÔNG SỐ ESC - ĐÃ TUNE CHO TỐC ĐỘ MỊN ==================
// ESC Brushed 40A - Cần calibrate lại nếu xe khác
const int ESC_NEUTRAL_US = 1500;   // xung đứng im
const int ESC_MIN_RUN_US = 1540;   // TĂNG lên 1540 - vượt dead zone ESC
const int ESC_MAX_RUN_US = 1800;   // Max pulse

// ================== EXPONENTIAL CURVE - QUAN TRỌNG ==================
// Giá trị càng cao = tốc độ thấp càng mịn, nhưng dải cao bị nén
// 1.0 = linear (không curve), 1.5 = nhẹ, 2.0 = vừa
const float SPEED_CURVE_POWER = 1.0;  // LINEAR - speed 1 chạy được ngay

// ================== DEAD ZONE COMPENSATION ==================
// Thêm boost cho tốc độ siêu thấp để vượt dead zone của ESC

// ================== SERVO PAN CAMERA ==================
const int CAM_CENTER_US = 1400;  // nhìn thẳng
const int CAM_MIN_US    = 600;  // hết phải
const int CAM_MAX_US    = 2200;  // hết trái

// ================== SERVO LÁI ==================
const int STEER_CENTER_US = 1390;
const int STEER_LEFT_US   = 2200;   // TĂNG từ 2000 -> 2100 (cua trái nhiều hơn)
const int STEER_RIGHT_US  = 800;    // GIẢM từ 1000 -> 900 (cua phải nhiều hơn)

// ================== SIÊU ÂM / DỪNG ==================
const float STOP_DISTANCE_CM          = 30.0;   
const unsigned long ULTRA_INTERVAL_MS = 50;

// ================== RAMP MỊN ==================
const int ESC_RAMP_STEP_US   = 2;    // ESC mượt
const int CAM_RAMP_STEP_US   = 6;    // GIẢM từ 15 -> 6 để servo mượt hơn
const int STEER_RAMP_STEP_US = 80;   // Servo lái phản ứng NHANH
const int RAMP_INTERVAL_MS   = 5;

// ================== ĐỐI TƯỢNG SERVO ==================
Servo esc;
Servo camServo;
Servo steerServo;

// ================== TRẠNG THÁI ESC ==================
int escCurrentPulse = ESC_NEUTRAL_US;
int escTargetPulse  = ESC_NEUTRAL_US;

uint8_t escSpeedCurrent = 0;
uint8_t desiredSpeed    = 0;
uint8_t appliedSpeed    = 0;

// ================== TRẠNG THÁI CAMERA ==================
int camCurrentPulse = CAM_CENTER_US;
int camTargetPulse  = CAM_CENTER_US;
int lastCamCmd      = 0;  // THÊM: Lưu command trước để làm deadband

// ================== TRẠNG THÁI LÁI ==================
int steerCurrentPulse = STEER_CENTER_US;
int steerTargetPulse  = STEER_CENTER_US;
int steerCmd          = 0;

// ================== SIÊU ÂM ==================
float distanceCm          = -1.0;
unsigned long lastUltraMs = 0;
bool obstacleCloseFlag    = false;

// ================== SERIAL ==================
String serialLine;

// ------------------------------------------------ 
// ESC: MAP SPEED 0..255 -> PULSE với EXPONENTIAL CURVE + DEAD ZONE
// Thêm dead zone compensation cho tốc độ siêu thấp
// ------------------------------------------------
void setSpeed255(uint8_t speed) {
  escSpeedCurrent = speed;

  if (speed == 0) {
    escTargetPulse = ESC_NEUTRAL_US;
  } else {
    // Normalize to 0.0 - 1.0
    float normalized = (float)speed / 255.0f;
    
    // DEAD ZONE COMPENSATION - cho tốc độ siêu thấp
    // speed=1 -> normalized=0.0039 -> boost lên 0.02 để vượt dead zone
    if (speed <= 5) {
      normalized = 0.02f + (normalized * 0.01f); // Tối thiểu 2% + linear nhỏ
    }
    
    // Apply exponential curve: x^POWER
    // Với POWER=3.2:
    //   speed=1  -> normalized≈0.02 -> curved≈0.000008 (cực nhỏ!)
    //   speed=5  -> normalized≈0.02 -> curved≈0.000008 
    //   speed=10 -> normalized=0.039 -> curved=0.000019
    //   speed=50 -> normalized=0.196 -> curved=0.0015
    //   speed=100-> normalized=0.392 -> curved=0.0095
    //   speed=200-> normalized=0.784 -> curved=0.382
    float curved = pow(normalized, SPEED_CURVE_POWER);
    
    // Map to pulse range
    long span = (long)ESC_MAX_RUN_US - (long)ESC_MIN_RUN_US;
    long pulse = (long)ESC_MIN_RUN_US + (long)(curved * (float)span);
    
    // Clamp
    if (pulse < ESC_MIN_RUN_US) pulse = ESC_MIN_RUN_US;
    if (pulse > ESC_MAX_RUN_US) pulse = ESC_MAX_RUN_US;
    
    escTargetPulse = (int)pulse;
  }
}

// ------------------------------------------------ CAMERA: MAP camCmd -100..100 -> PULSE
// THÊM: Deadband filter để tránh jitter
void setCamCommand(int cmd) {
  if (cmd > 100)  cmd = 100;
  if (cmd < -100) cmd = -100;

  // DEADBAND: Bỏ qua thay đổi nhỏ < 5 đơn vị
  if (abs(cmd - lastCamCmd) < 5) {
    return;  // Giữ nguyên target cũ
  }
  lastCamCmd = cmd;

  long pulse = CAM_CENTER_US;

  if (cmd > 0) {
    long span = (long)CAM_CENTER_US - (long)CAM_MIN_US;
    pulse = (long)CAM_CENTER_US - ((long)cmd * span) / 100L;
  } else if (cmd < 0) {
    long span = (long)CAM_MAX_US - (long)CAM_CENTER_US;
    pulse = (long)CAM_CENTER_US - ((long)cmd * span) / 100L;
  } else {
    pulse = CAM_CENTER_US;
  }

  camTargetPulse = (int)pulse;
}

// ------------------------------------------------ LÁI: MAP steerCmd -100..100 -> PULSE
void setSteerCommand(int cmd) {
  if (cmd > 100)  cmd = 100;
  if (cmd < -100) cmd = -100;

  long pulse = STEER_CENTER_US;

  if (cmd > 0) {
    long span = (long)STEER_LEFT_US - (long)STEER_CENTER_US;
    pulse = (long)STEER_CENTER_US + ((long)cmd * span) / 100L;
  } else if (cmd < 0) {
    long span = (long)STEER_CENTER_US - (long)STEER_RIGHT_US;
    pulse = (long)STEER_CENTER_US + ((long)cmd * span) / 100L;
  } else {
    pulse = STEER_CENTER_US;
  }

  steerTargetPulse = (int)pulse;
}

// ------------------------------------------------ ĐO SIÊU ÂM SRF05
float measureDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1.0;
  } else {
    float d = duration * 0.0343f / 2.0f;
    return d;
  }
}

// ------------------------------------------------ NHẬN LỆNH TỪ PI: "speed steer cam"
void handleSerial() {
  if (!Serial.available()) return;

  serialLine = Serial.readStringUntil('\n');
  serialLine.trim();
  if (serialLine.length() == 0) return;

  int values[3] = {0, 0, 0};
  int idx = 0;

  String tmp = serialLine;
  while (tmp.length() > 0 && idx < 3) {
    int sp = tmp.indexOf(' ');
    String token;
    if (sp < 0) {
      token = tmp;
      tmp = "";
    } else {
      token = tmp.substring(0, sp);
      tmp = tmp.substring(sp + 1);
      tmp.trim();
    }
    token.trim();
    if (token.length() > 0) {
      values[idx] = token.toInt();
      idx++;
    }
  }

  int speedVal = (idx > 0) ? values[0] : 0;
  int steerVal = (idx > 1) ? values[1] : 0;
  int camVal   = (idx > 2) ? values[2] : 0;

  if (speedVal < 0)   speedVal = 0;
  if (speedVal > 255) speedVal = 255;

  if (steerVal < -100) steerVal = -100;
  if (steerVal > 100)  steerVal = 100;

  if (camVal < -100) camVal = -100;
  if (camVal > 100)  camVal = 100;

  desiredSpeed = (uint8_t)speedVal;
  steerCmd     = steerVal;
  setCamCommand(camVal);

  // Debug output
  Serial.print("Cmd -> speed=");
  Serial.print(desiredSpeed);
  Serial.print(" steer=");
  Serial.print(steerCmd);
  Serial.print(" cam=");
  Serial.print(camVal);
  Serial.print(" | pulse=");
  Serial.println(escTargetPulse);
}

// ------------------------------------------------ SETUP
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  esc.attach(ESC_PIN);
  camServo.attach(CAM_PIN);
  steerServo.attach(STEER_PIN);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  esc.writeMicroseconds(ESC_NEUTRAL_US);
  camServo.writeMicroseconds(CAM_CENTER_US);
  steerServo.writeMicroseconds(STEER_CENTER_US);

  delay(3000); // chờ ESC beep xong

  Serial.println("=== ARDUINO ULTRA SMOOTH SPEED v3 ===");
  Serial.println("ESC curve power: 3.2 (very exponential)");
  Serial.println("ESC range: 1520-1800 us");
  Serial.println("Dead zone compensation: active");
  Serial.println("Nhan lenh: \"speed steer cam\"");
}

// ------------------------------------------------ LOOP CHÍNH
void loop() {
  unsigned long now = millis();

  // 1) Nhận lệnh từ Pi
  handleSerial();

  // 2) Đo siêu âm định kỳ
  if (now - lastUltraMs >= ULTRA_INTERVAL_MS) {
    lastUltraMs = now;

    float d = measureDistanceCm();
    if (d > 0) distanceCm = d;
    else       distanceCm = -1.0;

    obstacleCloseFlag = (distanceCm > 0 && distanceCm <= STOP_DISTANCE_CM);

    // Comment bỏ dòng này nếu không cần debug siêu âm
    // Serial.print("Dist="); Serial.print(distanceCm); Serial.println(" cm");
  }

  // 3) Quyết định tốc độ
  if (obstacleCloseFlag) {
    appliedSpeed = 0;
  } else {
    appliedSpeed = desiredSpeed;
  }

  setSpeed255(appliedSpeed);

  // 4) RAMP ESC mượt
  if (escCurrentPulse < escTargetPulse) {
    escCurrentPulse += ESC_RAMP_STEP_US;
    if (escCurrentPulse > escTargetPulse) escCurrentPulse = escTargetPulse;
  } else if (escCurrentPulse > escTargetPulse) {
    escCurrentPulse -= ESC_RAMP_STEP_US;
    if (escCurrentPulse < escTargetPulse) escCurrentPulse = escTargetPulse;
  }
  esc.writeMicroseconds(escCurrentPulse);

  // 5) RAMP camera pan
  if (camCurrentPulse < camTargetPulse) {
    camCurrentPulse += CAM_RAMP_STEP_US;
    if (camCurrentPulse > camTargetPulse) camCurrentPulse = camTargetPulse;
  } else if (camCurrentPulse > camTargetPulse) {
    camCurrentPulse -= CAM_RAMP_STEP_US;
    if (camCurrentPulse < camTargetPulse) camCurrentPulse = camTargetPulse;
  }
  camServo.writeMicroseconds(camCurrentPulse);

  // 6) RAMP servo lái
  setSteerCommand(steerCmd);
  if (steerCurrentPulse < steerTargetPulse) {
    steerCurrentPulse += STEER_RAMP_STEP_US;
    if (steerCurrentPulse > steerTargetPulse) steerCurrentPulse = steerTargetPulse;
  } else if (steerCurrentPulse > steerTargetPulse) {
    steerCurrentPulse -= STEER_RAMP_STEP_US;
    if (steerCurrentPulse < steerTargetPulse) steerCurrentPulse = steerTargetPulse;
  }
  steerServo.writeMicroseconds(steerCurrentPulse);

  delay(RAMP_INTERVAL_MS);
}
