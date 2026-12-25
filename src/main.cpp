#include "main.h"

using namespace pros;

// =========================================================================
// 1. CẤU HÌNH PHẦN CỨNG (Theo đúng cổng bên LemLib)
// =========================================================================

// Khung gầm EZ-Template (4 motor xanh: Trái -18, -17 | Phải 20, 19 | IMU 14)
ez::Drive chassis(
    {-18, -17},   // Cổng motor trái (số âm đảo chiều)
    {20, 19},     // Cổng motor phải
    14,           // Cổng IMU
    2.75,         // Đường kính bánh xe (inch)
    450           // RPM bánh xe
);

// Bánh Tracking Wheel (Vertical: 12, Horizontal: 11)
ez::tracking_wheel horiz_tracker(11, 2.0, 3.75);
ez::tracking_wheel vert_tracker(12, 2.0, 1.5);

// Cơ cấu & cảm biến
// =========================================================================
// 2. KHỞI TẠO (INITIALIZE)
// =========================================================================

void initialize() {
  ez::ez_template_print();
  delay(500);

  // Gắn tracking wheel cho Odometry
  chassis.odom_tracker_back_set(&horiz_tracker);
  chassis.odom_tracker_left_set(&vert_tracker);

  // Cấu hình lái
  chassis.opcontrol_curve_buttons_toggle(false);
  chassis.opcontrol_drive_activebrake_set(0);
  chassis.opcontrol_curve_default_set(1.0, 1.0);

  // Gán hằng số PID từ autons.cpp
  default_constants();

  // Bộ chọn Auton trên màn hình Brain
  ez::as::auton_selector.autons_add({
      {"Alliance 1 blue", auto_alliance_1_blue},
      {"Alliance 1 red", auto_alliance_1_red},
      {"Alliance 3 blue", auto_alliance_3_blue},
      {"Alliance 2 red", auto_alliance_2_red},
      {"Alliance 2 blue", auto_alliance_2_blue},
      {"Alliance 3 red", auto_alliance_3_red},
      {"Skills", auto_skills},
      {"test",test},

  });

  // Khởi tạo chassis & màn hình
  chassis.initialize();
  ez::as::initialize();

  // Bật đèn cảm biến màu 1 lần duy nhất
  toggle_sensor.set_led_pwm(100);
  toggle_sensor.set_integration_time(20);

  // Chế độ phanh giữ cứng cho cơ cấu nâng & toggle
  cascade.set_brake_mode_all(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle.set_brake_mode(E_MOTOR_BRAKE_HOLD);

  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
}

void disabled() {}
void competition_initialize() {}

// =========================================================================
// 3. CHẠY TỰ ĐỘNG (AUTONOMOUS)
// =========================================================================

void autonomous() {
  chassis.pid_targets_reset();
  chassis.drive_imu_reset();
  chassis.drive_sensor_reset();
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);

  ez::as::auton_selector.selected_auton_call();
}

// =========================================================================
// 4. HIỂN THỊ MÀN HÌNH (EZ SCREEN TASK)
// =========================================================================

void ez_screen_task() {
  while (true) {
    if (!pros::competition::is_connected()) {
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        if (ez::as::page_blank_is_on(0)) {
          ez::screen_print(
              "X: " + util::to_string_with_precision(chassis.odom_x_get()) +
              "\nY: " + util::to_string_with_precision(chassis.odom_y_get()) +
              "\nTheta: " + util::to_string_with_precision(chassis.odom_theta_get()) +
              "\nLED PWM: " + std::to_string(toggle_sensor.get_led_pwm()),
              1);
        }
      }
    } else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }
    delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

// =========================================================================
// 5. PHÍM TẮT TEST (B + DOWN chạy Auton, X mở PID Tuner)
// =========================================================================

void ez_template_extras() {
  if (!pros::competition::is_connected()) {
    if (master.get_digital_new_press(DIGITAL_X))
      chassis.pid_tuner_toggle();

    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    chassis.pid_tuner_iterate();
  }
}

// =========================================================================
// 6. ĐIỀU KHIỂN BẰNG TAY (OPCONTROL)
// =========================================================================

void opcontrol() {
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);
  cascade.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  DR2B.set_brake_mode(E_MOTOR_BRAKE_HOLD);
  toggle.set_brake_mode(E_MOTOR_BRAKE_HOLD);

  cascade.tare_position();
  DR2B.tare_position();

  bool claw_state = false;
  bool block_state = false;
  bool toggle_state = false;

  while (true) {
    ez_template_extras(); // Cho phép bấm B+DOWN test auton và X chỉnh PID

    // Lái robot kiểu Split Arcade (cần trái tiến/lùi, cần phải quay)
    chassis.opcontrol_arcade_standard(ez::SPLIT);

    // --- 1. CASCADE (L1 / L2) ---
    if (master.get_digital(DIGITAL_L1)) {
      cascade.move(127);
    } else if (master.get_digital(DIGITAL_L2)) {
      cascade.move(-70);
    } else {
      cascade.brake();
    }

    // --- 2. DR2B (R1 / R2) ---
    if (master.get_digital(DIGITAL_R1)) {
      DR2B.move(100);
    } else if (master.get_digital(DIGITAL_R2)) {
      DR2B.move(-30);
    } else {
      DR2B.brake();
    }

    // --- 3. CLAW (Y) ---
    if (master.get_digital_new_press(DIGITAL_Y)) {
      claw_state = !claw_state;
      claw.set_value(claw_state);
    }

    // --- 4. BLOCK (DOWN) ---
    if (master.get_digital_new_press(DIGITAL_DOWN)) {
      block_state = !block_state;
      block.set_value(block_state);
    }

    // --- 5. TOGGLE (RIGHT - tự dừng khi thấy màu đỏ) ---
    if (master.get_digital_new_press(DIGITAL_RIGHT)) {
      toggle_state = !toggle_state;
    }

    double hue = toggle_sensor.get_hue();
    int proximity = toggle_sensor.get_proximity();
    bool is_red = (proximity > 100) && (hue < 20 || hue > 340);
    // bool is_blue = (proximity > 100) && (hue > 190 && hue < 250);

    if (toggle_state && !is_red) {
      toggle.move(78);
    } else {
      toggle.brake();
    }

    delay(ez::util::DELAY_TIME);
  }
}