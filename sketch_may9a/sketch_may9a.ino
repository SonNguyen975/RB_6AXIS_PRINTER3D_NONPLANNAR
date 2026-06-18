#include <Arduino.h>
#include <U8g2lib.h>

// ==========================================
// CẤU HÌNH PHẦN CỨNG RAMPS 1.5
// ==========================================
U8G2_ST7920_128X64_1_SW_SPI u8g2(U8G2_R0, 23, 17, 16, 8);

#define HEATER_0_PIN       10   
#define FAN_PIN            9    
#define TEMP_0_PIN         A13  
#define E_STEP_PIN         26   
#define E_DIR_PIN          28   
#define E_ENABLE_PIN       24   
#define BTN_EN1            31   
#define BTN_EN2            33   
#define BTN_ENC            35   
#define BEEPER_PIN         37   
#define MAX_TEMP           260.0 

// ==========================================
// BIẾN HỆ THỐNG & TRẠNG THÁI
// ==========================================
float target_temp = 0.0;            
float current_temp = 0.0;           
int fan_speed = 0;                  
int print_percent = 0;              
String file_name = "Wait ROS2...";  
String line_info = "-/-";           
String eta_info = "--:--:--";       
int menu_mode = 0;                  
float feedrate = 1200.0; 

// CÁC TRẠNG THÁI CỦA QUÁ TRÌNH IN
bool is_printing = false;           
bool is_heating = false;            
bool is_purging = false;            
bool is_retracting = false;         
unsigned long action_start_ms = 0;  
bool auto_fan_active = false;       

// ==========================================
// BIẾN ĐIỀU KHIỂN & PID
// ==========================================
float Kp = 18.5, Ki = 0.18, Kd = 55.0; 
float error, last_error, integral;
int pid_output = 0;

int last_en1_state;
unsigned long last_temp_ms = 0;       
unsigned long last_lcd_ms = 0;        
unsigned long last_ros_report_ms = 0; 
unsigned long last_move_ms = 0;    

void setup() {
  Serial.begin(115200);
  pinMode(HEATER_0_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  pinMode(BEEPER_PIN, OUTPUT);
  pinMode(E_STEP_PIN, OUTPUT);
  pinMode(E_DIR_PIN, OUTPUT);
  pinMode(E_ENABLE_PIN, OUTPUT);
  
  digitalWrite(E_ENABLE_PIN, HIGH); 
  pinMode(BTN_EN1, INPUT_PULLUP);
  pinMode(BTN_EN2, INPUT_PULLUP);
  pinMode(BTN_ENC, INPUT_PULLUP);
  
  last_en1_state = digitalRead(BTN_EN1); 
  
  // Khởi động màn hình LCD
  u8g2.begin();
  
  // Màn hình Boot Screen Cá Nhân Hóa
  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(15, 25, "Nguyen Van Son");
    u8g2.drawStr(22, 45, "Smart3Dx Lab");
    u8g2.drawHLine(0, 55, 128);
  } while (u8g2.nextPage());
  delay(2000); // Hiển thị boot screen trong 2 giây
}

float readTemperature() {
  long sum_raw = 0;
  for (int i = 0; i < 40; i++) sum_raw += analogRead(TEMP_0_PIN);
  float raw_avg = (float)sum_raw / 40.0;
  if (raw_avg < 15) return 299.0; 
  if (raw_avg > 1010) return 0.0; 
  float resistance = 4700.0 / (1023.0 / raw_avg - 1.0);
  float steinhart = log(resistance / 100000.0) / 3950.0 + 1.0 / (25.0 + 273.15);
  return (1.0 / steinhart) - 273.15;
}

void runExtruderMotor(bool forward, int speed_us, long steps) {
  digitalWrite(E_ENABLE_PIN, LOW);
  digitalWrite(E_DIR_PIN, forward ? HIGH : LOW);
  
  for(long i = 0; i < steps; i++) {
    digitalWrite(E_STEP_PIN, HIGH);
    delayMicroseconds(speed_us); 
    digitalWrite(E_STEP_PIN, LOW);
    delayMicroseconds(speed_us); 
  }
}

void readROS2() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    
    if (cmd.startsWith("PRINT:")) {
      file_name = cmd.substring(6);
      target_temp = 205.0; 
      is_printing = true;
      is_heating = true;   
      is_purging = false;
      is_retracting = false;
      line_info = "HEATING";
      eta_info = "Calc..."; 
      digitalWrite(BEEPER_PIN, HIGH); delay(100); digitalWrite(BEEPER_PIN, LOW);
    } 
    else if (cmd.startsWith("PROGRESS:")) {
      print_percent = cmd.substring(9).toInt();
    } 
    else if (cmd.startsWith("LINE:")) {
      line_info = cmd.substring(5);
    }
    else if (cmd.startsWith("ETA:")) { 
      eta_info = cmd.substring(4);
    }
    else if (cmd.startsWith("M104")) {
      int s_idx = cmd.indexOf('S');
      if (s_idx != -1) {
        target_temp = cmd.substring(s_idx + 1).toFloat();
        is_heating = (target_temp > 0);
        if (is_heating) {
          line_info = "HEATING";
          digitalWrite(BEEPER_PIN, HIGH); delay(50); digitalWrite(BEEPER_PIN, LOW);
        }
      }
    }
    else if (cmd.startsWith("M105")) {
      Serial.print("TEMP:");
      Serial.println(current_temp);
    }
    else if (cmd.startsWith("G1")) {
      int e_idx = cmd.indexOf('E');
      int f_idx = cmd.indexOf('F');

      if (f_idx != -1) {
        int end_f = cmd.indexOf(' ', f_idx);
        if (end_f == -1) end_f = cmd.length();
        feedrate = cmd.substring(f_idx + 1, end_f).toFloat(); 
      }

      if (e_idx != -1) {
        int end_e = cmd.indexOf(' ', e_idx);
        if (end_e == -1) end_e = cmd.length();
        float e_val = cmd.substring(e_idx + 1, end_e).toFloat();
        long steps = round(abs(e_val) * 93.0); 
        
        if (steps > 0 && feedrate > 0) {
           if (current_temp < 0.0) {        // nhớ sửa lại 180 do
             Serial.println("WARN: Nhiet do chua dat, khoa moto!");
           } else {
             int speed_us = 1000000.0 / (feedrate * 4.0);
             speed_us = constrain(speed_us, 400, 4000); 
             runExtruderMotor(e_val > 0, speed_us, steps); 
           }
        }
      }
    }
    else if (cmd == "STOP") {
      is_printing = false;
      is_heating = false;
      is_purging = false;
      is_retracting = false; 

      target_temp = 0; 
      analogWrite(HEATER_0_PIN, 0);
      digitalWrite(E_ENABLE_PIN, HIGH); 
      
      line_info = "STOP"; 
      eta_info = "DONE"; 
      
      digitalWrite(BEEPER_PIN, HIGH); delay(50); digitalWrite(BEEPER_PIN, LOW); delay(50); digitalWrite(BEEPER_PIN, HIGH);
      delay(50); digitalWrite(BEEPER_PIN, LOW);
    }
    
    // 🔥 DÒNG QUAN TRỌNG NHẤT LÀ ĐÂY: Trả lời "ok" cho mọi lệnh để Python đi tiếp
    Serial.println("ok");
  }
}

void manageHeater() {
  if (millis() - last_temp_ms > 500) {
    current_temp = readTemperature();
    last_temp_ms = millis();

    // SMART FAN TUNING
    if (target_temp > 20) {
      auto_fan_active = true;
      float overshoot = current_temp - target_temp; 
      
      if (overshoot < 0) {
        analogWrite(FAN_PIN, 0);
      } 
      else if (overshoot >= 2.0 && overshoot <= 5.0) {
        long overshoot_int = (long)(overshoot * 10);
        int auto_pwm = map(overshoot_int, 20, 50, 76, 153);
        analogWrite(FAN_PIN, auto_pwm);
      } 
      else if (overshoot > 5.0) {
        analogWrite(FAN_PIN, 255); 
      } 
      else {
        analogWrite(FAN_PIN, 0); 
      }
    } else {
      if (current_temp > 50.0) {
        auto_fan_active = true;
        analogWrite(FAN_PIN, 150); 
      } else {
        auto_fan_active = false;
        analogWrite(FAN_PIN, fan_speed);
      }
    }

    // PID ĐIỀU NHIỆT
    if (target_temp > 20) {
      error = target_temp - current_temp;
      if (abs(error) < 25) integral += error; else integral = 0;
      integral = constrain(integral, -150, 150);
      float derivative = error - last_error;
      last_error = error;
      pid_output = constrain((int)((Kp * error) + (Ki * integral) + (Kd * derivative)), 0, 255);
    } else { 
      pid_output = 0; 
      integral = 0; 
    }
    analogWrite(HEATER_0_PIN, pid_output);
  }
}

void handleAutoSequences() {
  static unsigned long stable_start_ms = 0;

  if (is_heating) {
    if (abs(current_temp - target_temp) <= 10) {
      if (stable_start_ms == 0) {
        stable_start_ms = millis();
        line_info = "STABILIZING"; 
      } 
      else if (millis() - stable_start_ms > 5000) { 
        is_heating = false;
        is_purging = true;
        action_start_ms = millis();
        line_info = "PURGING";
        Serial.println("STATUS:PURGING");
        stable_start_ms = 0; 
      }
    } else {
      stable_start_ms = 0;
      if (target_temp > 0) {
        line_info = "HEATING";
      }
    }
  }

  if (is_purging) {
    if (millis() - action_start_ms < 15000) { 
      runExtruderMotor(true, 1250, 50); 
    } else {
      is_purging = false;
      line_info = "PRINTING";
      digitalWrite(E_ENABLE_PIN, HIGH); 
      Serial.println("STATUS:READY_TO_PRINT"); 
    }
  }

  if (is_retracting) {
    if (millis() - action_start_ms < 10000) { 
      runExtruderMotor(false, 750, 50); 
    } else {
      is_retracting = false;
      line_info = "DONE";
      digitalWrite(E_ENABLE_PIN, HIGH); 
    }
  }
}

void readEncoder() {
  static unsigned long last_btn_ms = 0;
  if (digitalRead(BTN_ENC) == LOW && (millis() - last_btn_ms > 400)) {
    menu_mode = (menu_mode + 1) % 3; 
    digitalWrite(BEEPER_PIN, HIGH); delay(30); digitalWrite(BEEPER_PIN, LOW);
    last_btn_ms = millis();
  }

  int current_en1 = digitalRead(BTN_EN1);
  if (current_en1 != last_en1_state) {
    if (millis() - last_move_ms > 60) {
      if (digitalRead(BTN_EN2) != current_en1) { 
        if (menu_mode == 0 && !is_printing) target_temp = min(MAX_TEMP, target_temp + 5.0);
        else if (menu_mode == 1) fan_speed = min(255, fan_speed + 25);
        else if (menu_mode == 2) {
          if (current_temp >= 180.0) runExtruderMotor(true, 1000, 10); 
        }
      } else { 
        if (menu_mode == 0 && !is_printing) target_temp = max(0.0f, target_temp - 5.0);
        else if (menu_mode == 1) fan_speed = max(0, fan_speed - 25);
        else if (menu_mode == 2) {
          if (current_temp >= 180.0) runExtruderMotor(false, 1000, 10);
        }
      }
      if (!auto_fan_active && menu_mode == 1) analogWrite(FAN_PIN, fan_speed);
      last_move_ms = millis();
    }
    last_en1_state = current_en1;
  }
  if (menu_mode == 2 && current_temp >= 180.0 && !is_printing && !is_purging && !is_retracting) {
     digitalWrite(E_ENABLE_PIN, HIGH); 
  }
}

void capNhatLCD() {
  if (millis() - last_lcd_ms < 350) return;
  last_lcd_ms = millis();
  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_ncenB08_tr);
    u8g2.drawStr(25, 12, "Smart3Dx Lab");
    u8g2.drawHLine(0, 15, 128);
    
    // GIAO DIỆN LCD ETA
    u8g2.setCursor(0, 28); 
    String disp_name = file_name.length() > 8 ? file_name.substring(0, 6) + ".." : file_name;
    u8g2.print("F:"); u8g2.print(disp_name);
    
    u8g2.setCursor(72, 28); 
    u8g2.print("T-"); u8g2.print(eta_info); 
    
    u8g2.setCursor(0, 42); 
    u8g2.print("L:"); u8g2.print(line_info);
    if(is_printing && !is_heating && !is_purging) { u8g2.print(" ["); u8g2.print(print_percent); u8g2.print("%]"); }

    u8g2.setCursor(0, 60);
    if (menu_mode == 0) u8g2.print(">T:"); else u8g2.print(" T:");
    u8g2.print(current_temp, 0); u8g2.print("/"); u8g2.print(target_temp, 0);

    u8g2.setCursor(65, 60);
    if (menu_mode == 1) u8g2.print(">F:"); else u8g2.print(" F:");
    if (auto_fan_active) u8g2.print("AUT");
    else { u8g2.print(map(fan_speed, 0, 255, 0, 100)); u8g2.print("%"); }
    
    u8g2.setCursor(110, 60);
    if (menu_mode == 2) u8g2.print(">E"); else u8g2.print(" E");
  } while (u8g2.nextPage());
}

void loop() {
  readROS2();
  manageHeater();
  handleAutoSequences();
  readEncoder();
  capNhatLCD();

  if (millis() - last_ros_report_ms > 1000) {
    last_ros_report_ms = millis();
    Serial.print("TEMP:");
    Serial.println(current_temp);
  }
}