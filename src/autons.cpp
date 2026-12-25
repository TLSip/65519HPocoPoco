#include "main.h"
#include "subsystems.hpp"

using namespace pros;

// Khai báo dùng chung thiết bị từ main.cpp
extern MotorGroup cascade;
extern Motor DR2B;
extern MotorGroup toggle;
extern Optical toggle_sensor;
extern adi::Pneumatics claw;

const int DRIVE_SPEED = 127;
const int TURN_SPEED = 127;
const int SWING_SPEED = 100;

// =========================================================================
// 1. CÁC HẰNG SỐ PID (Tinh chỉnh lại bằng PID Tuner trên sân)
// =========================================================================

void default_constants() {
  chassis.pid_drive_constants_set(16.0, 0.0, 110.0);
  chassis.pid_heading_constants_set(5.5, 0.0, 15.0);
  chassis.pid_turn_constants_set(4.5, 0.05, 16.0, 15.0);
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);

  chassis.pid_turn_exit_condition_set(50_ms, 3_deg, 150_ms, 5_deg, 250_ms, 250_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(25_ms, 1_in,300_ms, 3_in, 250_ms, 250_ms);

  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  chassis.slew_turn_constants_set(1_deg, 100);
  chassis.slew_drive_constants_set(5_in, 60);
  chassis.slew_swing_constants_set(5_in, 55);

  chassis.odom_turn_bias_set(0.9);
  chassis.odom_look_ahead_set(7_in);
  chassis.odom_boomerang_distance_set(16_in);
  chassis.odom_boomerang_dlead_set(0.625);

  chassis.pid_angle_behavior_set(ez::shortest);
}

// =========================================================================
// 2. CÁC HÀM PHỤ TRỢ ĐƠN GIẢN
// =========================================================================

// =========================================================================
// 2. CÁC HÀM PHỤ TRỢ DÙNG ODOMETRY
// =========================================================================

// Tiến / lùi thẳng bằng Odometry (đơn vị: inch)
// Nếu dis > 0 thì đi tới, dis < 0 thì đi lùi
void fd(double dis, int speed) {
  bool use_slew = (fabs(dis) > 8.0);
  chassis.pid_drive_set(dis, speed, use_slew);
  chassis.pid_wait();
}
void fd_async(double dis, int speed) {
  bool use_slew = (fabs(dis) > 8.0);
  chassis.pid_drive_set(dis, speed, use_slew);
}

// Xoay tại chỗ đến góc tuyệt đối (đơn vị: độ)
void turn(double degree, int speed) {
  chassis.pid_turn_set(degree, speed);
  chassis.pid_wait();
}
void swing(ez::e_swing side, double degree, int speed, int opp_speed = 0) {
  chassis.pid_swing_set(side, degree, speed, opp_speed);
  chassis.pid_wait();
}

// Hoặc tách riêng trái / phải cho gọn hơn khi viết auton:
void swing_L(double degree, int speed, int opp_speed = 0) {
  chassis.pid_swing_set(ez::LEFT_SWING, degree, speed, opp_speed);
  chassis.pid_wait();
}

void swing_R(double degree, int speed, int opp_speed = 0) {
  chassis.pid_swing_set(ez::RIGHT_SWING, degree, speed, opp_speed);
  chassis.pid_wait();
}

// (Tùy chọn) Di chuyển thẳng đến một tọa độ (X, Y) trên sân
// is_fwd = true là đi tới, false là đi lùi

void move_cascade(int power, uint32_t time_ms) {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  cascade.move(power);
  delay(time_ms);
  cascade.brake();
}

void move_dr2b(int power, uint32_t time_ms) {
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.move(power);
  delay(time_ms);
  DR2B.brake();
}

// void spin_toggle_until_blue(uint32_t timeout) {
//   toggle.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
//   uint32_t start = millis();
//   while (millis() - start < timeout) {
//     double hue = toggle_sensor.get_hue();
//     int proximity = toggle_sensor.get_proximity();
//     if (proximity > 100 && hue > 190 && hue < 250) break;
//     toggle.move(127);
//     delay(10);
//   }
//   toggle.brake();
// }

void spin_toggle_until_blue(uint32_t timeout = 800) {
  toggle.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  uint32_t start = millis();
  int confirm_count = 0; // Đếm số lần đọc đúng liên tiếp để chống nhiễu ánh sáng

  while (millis() - start < timeout) {
    double hue = toggle_sensor.get_hue();
    int proximity = toggle_sensor.get_proximity();

    // Nới nhẹ ngưỡng proximity (>= 60) và dải màu xanh dương (180 - 260) để bắt nhạy hơn
    bool is_blue = (proximity >= 60) && (hue > 180 && hue < 260);

    if (is_blue) {
      confirm_count++;
      // Xác nhận đúng 2 lần liên tiếp (20ms) thì dừng ngay lập tức -> tránh dừng nhầm do lóa sáng
      if (confirm_count >= 2) break;
    } else {
      confirm_count = 0;
    }

    // Chạy nhanh 127 lúc đầu; nếu thấy vật thể ở gần nhưng chưa đúng màu thì giảm xuống 80 để không quay lố
    int speed = (proximity >= 60) ? 80 : 127;
    toggle.move(speed);
    delay(10);
  }

  toggle.brake();
}

// void spin_toggle_until_red(uint32_t timeout) {
//   toggle.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
//   uint32_t start = millis();
//   while (millis() - start < timeout) {
//     double hue = toggle_sensor.get_hue();
//     int proximity = toggle_sensor.get_proximity();
//     if (proximity > 100 && (hue < 20 || hue > 340)) break;
//     toggle.move(127);
//     delay(10);
//   }
//   toggle.brake();
// }

// Tối ưu xoay toggle tìm màu đỏ (có lọc nhiễu + tự hạ tốc độ khi gần + không block quá lâu)
void spin_toggle_until_red(uint32_t timeout = 800) {
  toggle.set_brake_mode(E_MOTOR_BRAKE_BRAKE);
  uint32_t start = millis();
  int confirm_count = 0; // Đếm số lần đọc đúng liên tiếp để chống nhiễu ánh sáng

  while (millis() - start < timeout) {
    double hue = toggle_sensor.get_hue();
    int proximity = toggle_sensor.get_proximity();

    // Nới nhẹ ngưỡng proximity (>= 60) và dải màu đỏ (nhỏ hơn 25 hoặc lớn hơn 335) để bắt nhạy hơn
    bool is_red = (proximity >= 60) && (hue < 25 || hue > 335);

    if (is_red) {
      confirm_count++;
      // Xác nhận đúng 2 lần liên tiếp (20ms) thì dừng ngay -> tránh dừng nhầm do lóa sáng
      if (confirm_count >= 2) break;
    } else {
      confirm_count = 0;
    }

    // Chạy nhanh 127 lúc đầu; khi thấy vật thể ở gần nhưng chưa đúng màu thì giảm xuống 80 để không quay lố
    int speed = (proximity >= 60) ? 80 : 127;
    toggle.move(speed);
    delay(10);
  }

  toggle.brake();
}

// Bản chạy song song bằng pros::Task (dùng kèm fd_async để không phải đứng chờ)
void spin_toggle_red_async(uint32_t timeout = 800) {
  pros::Task([timeout]() {
    spin_toggle_until_red(timeout);
  });
}

// =========================================================================
// 3. CÁC BÀI AUTON (Chuyển từ LemLib sang EZ-Template Odom)
// =========================================================================

void auto_alliance_1_blue() {
  // cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  // DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  // toggle_sensor.set_led_pwm(100);
  // toggle_sensor.set_integration_time(20);
  // delay(50);
  // spin_toggle_until_blue(1500);
  // fd_async(13,127);
  // move_cascade(127, 200);
  // move_dr2b(-127, 50);
  // //nâng casscade và đi tiến
  // chassis.pid_wait();
  // turn (90,127);
  // //xoay ra goal
  // fd(12,70);
  // //đi tới goal
  // move_cascade(-127, 150);
  // delay(80);
  // claw.set_value(true);
  // //ăn pin đầu
  // delay(100);
  // fd(-14,127);
  // turn(45,127);
  // fd_async(15.6,127);
  // move_cascade(-127, 100);
  // chassis.pid_wait();
  // fd(6.4,50);
  // claw.set_value(false);
  // delay(100);
  // fd_async(6,127);
  // move_cascade(127, 250);
  // chassis.pid_wait();
  // //lấy pin & cup 1
  
  // turn(180,127);
  // fd(22, 70);
  // move_cascade(-127, 80);

  // claw.set_value(true);
  // delay(50);
  // //ăn pin & cup 1
  // fd(-16.5,127);
  // turn(135,127);
  // fd_async(18,127);
  // move_cascade(-127, 300);
  // chassis.pid_wait();
  // fd(7,40);
  // claw.set_value(false);
  // //lấy pin & cup 2
  // delay(80);
  // fd_async(5,127);
  // move_cascade(127, 500);
  // chassis.pid_wait();
  // //ăn pin & cup 2
  // turn (273,127);
  // fd(18,127);
  // move_cascade(-127,100);
  // claw.set_value(true);
  // delay(100);
  // //ăn pin & cup 2
  // fd(-20,127);

  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_red(1500);
  fd_async(13,127);
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  //nâng casscade và đi tiến
  chassis.pid_wait();
  turn (90,127);
  //xoay ra goal
  fd(12,70);
  //đi tới goal
  move_cascade(-127, 150);
  delay(80);
  claw.set_value(true);
  //ăn pin đầu
  delay(100);
  fd(-14,127);
  turn(45,127);
  fd_async(15.5,127);
  move_cascade(-127, 100);
  chassis.pid_wait();
  fd(7,50);
  claw.set_value(false);
  delay(100);
  fd_async(6,127);
  move_cascade(127, 250);
  chassis.pid_wait();
  //lấy pin & cup 1
  
  turn(180,127);
  fd(22, 70);
  move_cascade(-127, 80);

  claw.set_value(true);
  delay(50);
  //ăn pin & cup 1
  fd(-16.5,127);
  turn(135,127);
  fd_async(18,127);
  move_cascade(-127, 300);
  chassis.pid_wait();
  fd(7,40);
  claw.set_value(false);
  //lấy pin & cup 2
  delay(80);
  fd_async(5,127);
  move_cascade(127, 500);
  chassis.pid_wait();
  //ăn pin & cup 2
  turn (270,127);
  fd(17,127);
  move_cascade(-127,100);
  claw.set_value(true);
  delay(100);
  //ăn pin & cup 2
  fd(-20,127);

}

void auto_alliance_2_blue() {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_blue(1500);
  //
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  swing_R(-55,127);
  //nâng casscade và đi tiến

  //xoay ra goal
  fd(12,50);
  //đi tới goal
  move_cascade(-127, 200);
  delay(80);
  claw.set_value(true);
  // //ăn pin 
  fd(-10,127);
  turn (-92,127);
  fd_async(5.2,127);
  move_cascade(-127, 200);
  chassis.pid_wait();
  swing_R(-175, 127);
  claw.set_value(false);
  // //an pin & cup o goc
  swing_R(-50, 127);
  move_cascade(127,300);
  fd(10,127);
  move_cascade(-127,150);
  claw.set_value(true);
  delay(100);
  fd(-15,127);
  turn(90,127);
  fd_async(20,127);
  move_cascade(-127,200);
  chassis.pid_wait();
  //xong
}
void auto_alliance_3_blue() {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_blue(1500);
  fd_async(14.5,127);
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  //nâng casscade và đi tiến
  chassis.pid_wait();
  turn (-90,127);
  //xoay ra goal
  fd(12,70);
  //đi tới goal
  move_cascade(-127, 150);
  delay(80);
  claw.set_value(true);
  //ăn pin đầu
  delay(100);
  fd(-14,127);
  turn(-45,127);
  fd_async(15,127);
  move_cascade(-127, 100);
  chassis.pid_wait();
  fd(7,50);
  claw.set_value(false);
  delay(100);
  fd_async(6,127);
  move_cascade(127, 250);
  chassis.pid_wait();
  //lấy pin & cup 1
  
  turn(-180,127);
  fd(22, 70);
  move_cascade(-127, 80);

  claw.set_value(true);
  delay(50);
  //ăn pin & cup 1
  fd(-16.5,127);
  turn(-135,127);
  fd_async(18,127);
  move_cascade(-127, 300);
  chassis.pid_wait();
  fd(7,40);
  claw.set_value(false);
  //lấy pin & cup 2
  delay(80);
  fd_async(5,127);
  move_cascade(127, 500);
  chassis.pid_wait();
  //ăn pin & cup 2
  turn (-270,127);
  fd(16,127);
  move_cascade(-127,100);
  claw.set_value(true);
  delay(100);
  //ăn pin & cup 2
  fd(-20,127);

}

void auto_alliance_1_red() {
  //chạy đc bên đỏ
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_red(1500);
  fd_async(13,127);
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  //nâng casscade và đi tiến
  chassis.pid_wait();
  turn (90,127);
  //xoay ra goal
  fd(12,70);
  //đi tới goal
  move_cascade(-127, 150);
  delay(80);
  claw.set_value(true);
  //ăn pin đầu
  delay(100);
  fd(-14,127);
  turn(45,127);
  fd_async(15.5,127);
  move_cascade(-127, 100);
  chassis.pid_wait();
  fd(7,50);
  claw.set_value(false);
  delay(100);
  fd_async(6,127);
  move_cascade(127, 250);
  chassis.pid_wait();
  //lấy pin & cup 1
  
  turn(180,127);
  fd(22, 70);
  move_cascade(-127, 80);

  claw.set_value(true);
  delay(50);
  //ăn pin & cup 1
  fd(-16.5,127);
  turn(135,127);
  fd_async(18,127);
  move_cascade(-127, 300);
  chassis.pid_wait();
  fd(7,40);
  claw.set_value(false);
  //lấy pin & cup 2
  delay(80);
  fd_async(5,127);
  move_cascade(127, 500);
  chassis.pid_wait();
  //ăn pin & cup 2
  turn (270,127);
  fd(17,127);
  move_cascade(-127,100);
  claw.set_value(true);
  delay(100);
  //ăn pin & cup 2
  fd(-20,127);

}

void auto_alliance_2_red() {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_red(1500);
  //
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  swing_R(-55,127);
  //nâng casscade và đi tiến

  //xoay ra goal
  fd(12,50);
  //đi tới goal
  move_cascade(-127, 200);
  delay(80);
  claw.set_value(true);
  // //ăn pin 
  fd(-10,127);
  turn (-92,127);
  fd_async(5.2,127);
  move_cascade(-127, 200);
  chassis.pid_wait();
  swing_R(-175, 127);
  claw.set_value(false);
  // //an pin & cup o goc
  swing_R(-50, 127);
  move_cascade(127,300);
  fd(10,127);
  move_cascade(-127,150);
  claw.set_value(true);
  delay(100);
  fd(-15,127);
  turn(90,127);
  fd_async(20,127);
  move_cascade(-127,200);
  chassis.pid_wait();
  //xong
}

void auto_alliance_3_red() {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_red(1500);
  fd_async(14.5,127);
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  //nâng casscade và đi tiến
  chassis.pid_wait();
  turn (-90,127);
  //xoay ra goal
  fd(12,70);
  //đi tới goal
  move_cascade(-127, 150);
  delay(80);
  claw.set_value(true);
  //ăn pin đầu
  delay(100);
  fd(-14,127);
  turn(-45,127);
  fd_async(15,127);
  move_cascade(-127, 100);
  chassis.pid_wait();
  fd(7,50);
  claw.set_value(false);
  delay(100);
  fd_async(6,127);
  move_cascade(127, 250);
  chassis.pid_wait();
  //lấy pin & cup 1
  
  turn(-180,127);
  fd(22, 70);
  move_cascade(-127, 80);

  claw.set_value(true);
  delay(50);
  //ăn pin & cup 1
  fd(-16.5,127);
  turn(-135,127);
  fd_async(18,127);
  move_cascade(-127, 300);
  chassis.pid_wait();
  fd(7,40);
  claw.set_value(false);
  //lấy pin & cup 2
  delay(80);
  fd_async(5,127);
  move_cascade(127, 500);
  chassis.pid_wait();
  //ăn pin & cup 2
  turn (-270,127);
  fd(16,127);
  move_cascade(-127,100);
  claw.set_value(true);
  delay(100);
  //ăn pin & cup 2
  fd(-20,127);

}

void test(){
  
}

void auto_skills() {
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);
  delay(50);
  spin_toggle_until_blue(1500);
  fd_async(14.5,127);
  move_cascade(127, 200);
  move_dr2b(-127, 50);
  //nâng casscade và đi tiến
  chassis.pid_wait();
  turn (90,127);
  //xoay ra goal
  fd(12,70);
  //đi tới goal
  move_cascade(-127, 150);
  delay(80);
  claw.set_value(true);
  //ăn pin đầu
  delay(100);
  fd(-14,127);
  turn(45,127);
  fd_async(15,127);
  move_cascade(-127, 100);
  chassis.pid_wait();
  fd(7,50);
  claw.set_value(false);
  delay(100);
  fd_async(6,127);
  move_cascade(127, 300);
  chassis.pid_wait();
  //lấy pin & cup 1
  
  turn(180,127);
  fd(22, 70);
  move_cascade(-127, 80);

  claw.set_value(true);
  delay(50);
  //ăn pin & cup 1
  fd(-16.5,127);
  turn(135,127);
  fd_async(18,127);
  move_cascade(-127, 300);
  chassis.pid_wait();
  fd(7,40);
  claw.set_value(false);
  //lấy pin & cup 2
  delay(80);
  fd_async(5,127);
  move_cascade(127, 600);
  chassis.pid_wait();
  //ăn pin & cup 2
  turn (270,127);
  fd(16,127);
  move_cascade(-127,100);
  claw.set_value(true);
  //ăn pin & cup 2
  fd_async(-35,100);
  move_cascade(-127, 500);
  chassis.pid_wait();
  fd(5, 127);
  turn (180,127);
  fd(8,127);
  fd(5,40);
  delay(100);
  claw.set_value(false);
  //ăn load 1
  fd_async(-10,127);
  move_dr2b(127,1000);
  move_cascade(127, 600);
  turn (270,90);
  fd_async(30, 50);

  chassis.pid_wait();
  claw.set_value(true);
  //---------------------------thầy nghĩa làm-----------------------------------//
}