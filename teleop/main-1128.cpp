#include "main.h"
#include "lemlib/api.hpp" 
#include "pros/misc.h"

// === 底盘电机 ===
pros::MotorGroup left_motors({-5, -8}); 
pros::MotorGroup right_motors({6, 7}); 

// === 升降系统电机 ===
pros::Motor liftL(-10, pros::v5::MotorGears::green); 
pros::Motor liftR(4, pros::v5::MotorGears::green); 

// === 吸入系统电机 (只保留 9 号口) ===
pros::Motor ground_intake(9);   

// === 气动系统 ===
pros::ADIDigitalOut piston_angle('A'); // 控制角度
pros::ADIDigitalOut piston_clamp('B'); // 控制夹子

// === 传感器 ===
pros::IMU inertial_sensor(21); 
pros::Rotation sensor_turn(2);   
pros::Rotation sensor_lift(3);   
pros::Controller master(pros::E_CONTROLLER_MASTER);

// === 底盘配置 ===
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 11.4, lemlib::Omniwheel::NEW_325, 450, 2);
lemlib::ControllerSettings lateral_controller(10, 0, 15, 0, 1, 100, 0, 0, 0);
lemlib::ControllerSettings angular_controller(3, 0, 5, 0, 1, 100, 0, 0, 0);
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &inertial_sensor);
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

// ==========================================
// === 任务函数区 ===
// ==========================================

void drive(void* param) {
    while (true) {
        int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(leftY, rightX*0.8);
        pros::delay(20);
    }
}

void mechanism_control(void* param) {
    bool angle_state = false; 
    bool clamp_state = false;
    
    // 用于记录上一次按键的状态
    bool last_R1 = false;
    bool last_R2 = false;

    // 新增：用于防抖的时间计数器
    uint32_t last_angle_time = 0;
    uint32_t last_clamp_time = 0;

    while (true) {
        // 获取当前系统时间 (毫秒)
        uint32_t now = pros::millis();

        // 1. Lift 升降 (L1 上, L2 下)
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            liftL.move(127);
            liftR.move(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            liftL.move(-127);
            liftR.move(-127);
        } else {
            liftL.brake();
            liftR.brake();
        }

        // 2. 气动控制角度 (R1 键切换)
        bool current_R1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        // 边缘检测 + 200ms防抖
        if (current_R1 && !last_R1 && (now - last_angle_time > 200)) { 
            angle_state = !angle_state; 
            piston_angle.set_value(angle_state); 
            last_angle_time = now; // 记录按下的时间
            master.rumble(".");    // 手柄震动反馈 (代表成功触发)
        }
        last_R1 = current_R1;

        // 3. 气动控制夹子 (R2 键切换)
        bool current_R2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        // 边缘检测 + 200ms防抖
        if (current_R2 && !last_R2 && (now - last_clamp_time > 200)) {
            clamp_state = !clamp_state;
            piston_clamp.set_value(clamp_state);
            last_clamp_time = now; // 记录按下的时间
            master.rumble(".");    // 手柄震动反馈
        }
        last_R2 = current_R2;

        // 4. 地板吸入 (X 吸入, 下方向键 吐出)
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
            ground_intake.move(127); 
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
            ground_intake.move(-127); 
        } else {
            ground_intake.brake(); 
        }

        pros::delay(20);
    }
}

// ==========================================
// === PROS 生命周期函数 ===
// ==========================================

void initialize() {
    left_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});
    right_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});

    liftL.tare_position();
    liftR.tare_position();
    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // 只有 9 号口需要初始化了
    ground_intake.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE); 

    // 传感器初始化
    sensor_turn.reset_position();
    sensor_lift.reset_position();

    // 气动初始化 (默认缩回)
    piston_angle.set_value(false);
    piston_clamp.set_value(false);

    master.clear();
    pros::lcd::initialize();
    
    chassis.calibrate();

    new pros::Task([&]() {
        while (true) {
            pros::lcd::print(0, "X: %f Y: %f", chassis.getPose().x, chassis.getPose().y);
            pros::lcd::print(1, "Theta: %f", chassis.getPose().theta);
            pros::lcd::print(2, "LiftAngle: %f", sensor_lift.get_position() / 100.0); 
            pros::delay(50);
        }
    });
}

void disabled() {}
void competition_initialize() {}

void autonomous() {
    // 自动阶段测试代码 (目前留空)
}

void opcontrol() {
    // 保留底盘和机构控制线程
    pros::Task drive_thread(drive);
    pros::Task mech_thread(mechanism_control);
}