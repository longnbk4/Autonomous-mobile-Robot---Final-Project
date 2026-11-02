#include <Arduino.h>
#include "driver/pcnt.h"
#include "wheel_pid.h"

// ==================== Pin / phần cứng ====================
// Sơ đồ chân robot mới: driver PWM + IN1/IN2 (TB6612/L298 kiểu 1 chân PWM +
// 2 chân chiều), khác với BTS7960 2-PWM-input của robot cũ.
// Trái/phải đã đổi chỗ cho nhau (so với bản gốc) để quay đầu robot - đuôi
// cũ thành đầu mới - mà không phải đấu lại dây vật lý.
#define ENC_LEFT_FRONT_A 8
#define ENC_LEFT_FRONT_B 9
#define ENC_RIGHT_FRONT_A 6
#define ENC_RIGHT_FRONT_B 7

const int L_PWM_PIN = 16;
const int L_IN1_PIN = 14;
const int L_IN2_PIN = 15;
const int R_PWM_PIN = 10;
const int R_IN1_PIN = 12;
const int R_IN2_PIN = 13;

const int CH_L = 0;
const int CH_R = 1;

const int PWM_FREQ = 2000;
const int PWM_RES = 8; // 8-bit

// Encoder / gearbox - motor JGA25, 400 RPM (không tải), tỉ số truyền 21.3.
// CHƯA XÁC NHẬN: ENCODER_PULSES_PER_REV đang để tạm giá trị cũ (13.0 - của
// motor robot trước), cần thay bằng đúng số xung/vòng (PPR) in trên tem/
// datasheet của JGA25 này, nếu không RPM đo được sẽ sai tỉ lệ.
const float ENCODER_PULSES_PER_REV = 13.0f; // TODO: xác nhận PPR thật của JGA25
const float EDGE_COUNT = 2.0f;
const float GEARBOX_RATIO = 21.3f;
const float TICKS_PER_REV = ENCODER_PULSES_PER_REV * EDGE_COUNT * GEARBOX_RATIO;

// Giới hạn an toàn cho setpoint nhận từ web tool (RPM có dấu). JGA25 400RPM
// không tải -> để dư biên 1 chút, chịu tải thực tế sẽ thấp hơn 400.
const float RPM_SETPOINT_LIMIT = 450.0f;

// Bật/tắt PID runtime qua lệnh "P,0"/"P,1" - khi tắt, áp PWM thẳng theo tỉ
// lệ tuyến tính từ setpoint RPM (feedforward thuần, không có vòng phản hồi)
// để test cô lập motor/encoder, không bị PID khuếch đại nếu đo RPM đang sai.
bool enablePid = true;

// ==================== PID (full-authority) ====================
// Khác với main.cpp sản phẩm (PID chỉ "trim" quanh feedforward tuyến tính),
// ở đây PID điều khiển toàn quyền PWM từ sai số RPM - để đồ thị đáp ứng phản
// ánh đúng hành vi thật của riêng bộ PID, không bị feedforward che khuất.
// Kp/Ki/Kd tìm được ở đây dùng làm PID chính (thay hẳn feedforward) khi đưa
// về robot thật, hoặc làm điểm khởi đầu để tính lại hệ số trim nếu vẫn muốn
// giữ kiến trúc feedforward + trim.
WheelPID leftPid(0.0f, 0.0f, 0.0f, -255.0f, 255.0f);
WheelPID rightPid(0.0f, 0.0f, 0.0f, -255.0f, 255.0f);

volatile int16_t tickLeft = 0;
volatile int16_t tickRight = 0;
int16_t pidPrevTickLeft = 0;
int16_t pidPrevTickRight = 0;

float setpointLeft = 0.0f;  // RPM có dấu, âm = lùi
float setpointRight = 0.0f;

const unsigned long PID_INTERVAL_MS = 20; // 50Hz
unsigned long lastPidMillis = 0;

// An toàn: mất kết nối với web tool (không có lệnh mới) -> dừng xe.
const unsigned long CMD_TIMEOUT_MS = 500;
unsigned long lastCmdMillis = 0;

void setupPCNT(pcnt_unit_t unit, int pinA, int pinB) {
  pcnt_config_t pcntConfig;
  pcntConfig.pulse_gpio_num = pinA;
  pcntConfig.ctrl_gpio_num = pinB;
  pcntConfig.channel = PCNT_CHANNEL_0;
  pcntConfig.unit = unit;
  pcntConfig.pos_mode = PCNT_COUNT_INC;
  pcntConfig.neg_mode = PCNT_COUNT_DEC;
  pcntConfig.lctrl_mode = PCNT_MODE_REVERSE;
  pcntConfig.hctrl_mode = PCNT_MODE_KEEP;
  pcntConfig.counter_h_lim = 32767;
  pcntConfig.counter_l_lim = -32768;

  pcnt_unit_config(&pcntConfig);
  // Lọc glitch tối đa (1023 = giới hạn phần cứng PCNT, ~12.8us @ 80MHz) để
  // chịu nhiễu điện từ dây PWM/motor bên cạnh tốt hơn - vẫn đủ thưa so với
  // độ rộng pulse encoder thật ở tốc độ tối đa của JGA25 (~450 RPM).
  pcnt_set_filter_value(unit, 1023);
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void set_motor_pwm(int pwmChannel, int in1Pin, int in2Pin, int pwm, int dir) {
  // dir: 0 stop, 1 forward (IN1=L/IN2=H), 2 backward (IN1=H/IN2=L)
  // Đã xác nhận bằng test thực tế (quay tay encoder đúng dấu, nhưng bấm
  // Tiến lại chạy lùi) rằng chiều motor cần đảo so với chiều "dir=1=H/L"
  // mặc định - chỉ đảo IN1/IN2 ở đây, KHÔNG đụng vào dấu encoder (đã xác
  // nhận đúng bằng test quay tay riêng).
  if (dir == 1) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else if (dir == 2) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
    pwm = 0;
  }
  ledcWrite(pwmChannel, pwm);
}

void signedToDirPwm(float value, int &dir, int &pwm) {
  int rounded = (int)roundf(value);
  if (rounded > 0) {
    dir = 1;
    pwm = constrain(rounded, 0, 255);
  } else if (rounded < 0) {
    dir = 2;
    pwm = constrain(-rounded, 0, 255);
  } else {
    dir = 0;
    pwm = 0;
  }
}

void applyStop() {
  setpointLeft = 0.0f;
  setpointRight = 0.0f;
  leftPid.reset();
  rightPid.reset();
  set_motor_pwm(CH_L, L_IN1_PIN, L_IN2_PIN, 0, 0);
  set_motor_pwm(CH_R, R_IN1_PIN, R_IN2_PIN, 0, 0);
}

// Giao thức text đơn giản qua Serial (USB), 1 lệnh / dòng, kết thúc bằng \n:
//   K,<kp>,<ki>,<kd>   - set gains cho cả 2 bánh
//   V,<left>,<right>   - set setpoint RPM có dấu cho bánh trái/phải
//   P,<0|1>            - tắt/bật PID (0 = feedforward tuyến tính thuần)
//   S                  - dừng ngay + reset PID
void handleLine(char *line) {
  lastCmdMillis = millis();
  if (line[0] == 'K') {
    float kp, ki, kd;
    if (sscanf(line, "K,%f,%f,%f", &kp, &ki, &kd) == 3) {
      leftPid.setGains(kp, ki, kd);
      rightPid.setGains(kp, ki, kd);
      Serial.printf("OK,K,%.4f,%.4f,%.4f\n", kp, ki, kd);
    }
  } else if (line[0] == 'V') {
    float l, r;
    if (sscanf(line, "V,%f,%f", &l, &r) == 2) {
      setpointLeft = constrain(l, -RPM_SETPOINT_LIMIT, RPM_SETPOINT_LIMIT);
      setpointRight = constrain(r, -RPM_SETPOINT_LIMIT, RPM_SETPOINT_LIMIT);
    }
  } else if (line[0] == 'P') {
    int v;
    if (sscanf(line, "P,%d", &v) == 1) {
      enablePid = (v != 0);
      leftPid.reset();
      rightPid.reset();
      Serial.printf("OK,P,%d\n", enablePid ? 1 : 0);
    }
  } else if (line[0] == 'S') {
    applyStop();
  }
}

void readSerialCommands() {
  static char buf[64];
  static uint8_t idx = 0;
  while (Serial.available()) {
    int c = Serial.read();
    if (c < 0) break;
    char ch = (char)c;
    if (ch == '\n' || ch == '\r') {
      if (idx > 0) {
        buf[idx] = '\0';
        handleLine(buf);
        idx = 0;
      }
    } else if (idx < (uint8_t)(sizeof(buf) - 1)) {
      buf[idx++] = ch;
    } else {
      idx = 0; // overflow -> reset
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(50);

  pinMode(ENC_LEFT_FRONT_A, INPUT_PULLUP);
  pinMode(ENC_LEFT_FRONT_B, INPUT_PULLUP);
  pinMode(ENC_RIGHT_FRONT_A, INPUT_PULLUP);
  pinMode(ENC_RIGHT_FRONT_B, INPUT_PULLUP);

  setupPCNT(PCNT_UNIT_0, ENC_LEFT_FRONT_A, ENC_LEFT_FRONT_B);
  setupPCNT(PCNT_UNIT_1, ENC_RIGHT_FRONT_A, ENC_RIGHT_FRONT_B);

  pinMode(L_IN1_PIN, OUTPUT);
  pinMode(L_IN2_PIN, OUTPUT);
  pinMode(R_IN1_PIN, OUTPUT);
  pinMode(R_IN2_PIN, OUTPUT);
  digitalWrite(L_IN1_PIN, LOW);
  digitalWrite(L_IN2_PIN, LOW);
  digitalWrite(R_IN1_PIN, LOW);
  digitalWrite(R_IN2_PIN, LOW);

  ledcSetup(CH_L, PWM_FREQ, PWM_RES);
  ledcAttachPin(L_PWM_PIN, CH_L);
  ledcWrite(CH_L, 0);

  ledcSetup(CH_R, PWM_FREQ, PWM_RES);
  ledcAttachPin(R_PWM_PIN, CH_R);
  ledcWrite(CH_R, 0);

  lastCmdMillis = millis();
  lastPidMillis = millis();
  Serial.println("READY,diff_tune_PID");
}

void loop() {
  int16_t tmpL = 0, tmpR = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &tmpL);
  pcnt_get_counter_value(PCNT_UNIT_1, &tmpR);
  tickLeft = tmpL;
  tickRight = tmpR;

  readSerialCommands();

  if (millis() - lastCmdMillis > CMD_TIMEOUT_MS) {
    applyStop();
  }

  unsigned long now = millis();
  if (now - lastPidMillis >= PID_INTERVAL_MS) {
    float dt = (now - lastPidMillis) / 1000.0f;
    lastPidMillis = now;

    int deltaL = (int)tickLeft - (int)pidPrevTickLeft;
    int deltaR = (int)tickRight - (int)pidPrevTickRight;
    if (deltaL > 10000) deltaL -= 32768;
    if (deltaL < -10000) deltaL += 32768;
    if (deltaR > 10000) deltaR -= 32768;
    if (deltaR < -10000) deltaR += 32768;
    pidPrevTickLeft = tickLeft;
    pidPrevTickRight = tickRight;

    if (dt > 0.0f) {
      float measuredLeft  = ((float)deltaL / TICKS_PER_REV) * (60.0f / dt);
      float measuredRight = ((float)deltaR / TICKS_PER_REV) * (60.0f / dt);

      // Chặn sanity: nếu nhiễu điện lọt qua bộ lọc PCNT và tạo ra 1 mẫu RPM
      // phi thực tế (vượt xa tốc độ tối đa động cơ có thể đạt), giới hạn lại
      // để PID không phản ứng điên loạn theo 1 giá trị ảo.
      measuredLeft  = constrain(measuredLeft,  -RPM_SETPOINT_LIMIT * 1.5f, RPM_SETPOINT_LIMIT * 1.5f);
      measuredRight = constrain(measuredRight, -RPM_SETPOINT_LIMIT * 1.5f, RPM_SETPOINT_LIMIT * 1.5f);

      float outLeft, outRight;
      if (enablePid) {
        outLeft  = leftPid.compute(setpointLeft,  measuredLeft,  dt);
        outRight = rightPid.compute(setpointRight, measuredRight, dt);
      } else {
        // Feedforward tuyến tính thuần: setpoint RPM quy đổi thẳng ra PWM
        // theo tỉ lệ RPM_SETPOINT_LIMIT -> 255, không qua vòng phản hồi.
        outLeft  = (setpointLeft  / RPM_SETPOINT_LIMIT) * 255.0f;
        outRight = (setpointRight / RPM_SETPOINT_LIMIT) * 255.0f;
      }

      int dirL, pwmL, dirR, pwmR;
      signedToDirPwm(outLeft, dirL, pwmL);
      signedToDirPwm(outRight, dirR, pwmR);

      set_motor_pwm(CH_L, L_IN1_PIN, L_IN2_PIN, pwmL, dirL);
      set_motor_pwm(CH_R, R_IN1_PIN, R_IN2_PIN, pwmR, dirR);

      long pwmSignedL = (dirL == 2) ? -(long)pwmL : (long)pwmL;
      long pwmSignedR = (dirR == 2) ? -(long)pwmR : (long)pwmR;

      // D,<t_ms>,<sp_left>,<meas_left>,<pwm_left>,<sp_right>,<meas_right>,<pwm_right>
      Serial.printf("D,%lu,%.2f,%.2f,%ld,%.2f,%.2f,%ld\n",
                    now, setpointLeft, measuredLeft, pwmSignedL,
                    setpointRight, measuredRight, pwmSignedR);
    }
  }
}
