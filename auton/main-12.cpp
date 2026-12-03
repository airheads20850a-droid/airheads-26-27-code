#include "main.h"
#include "lemlib/api.hpp" 
#include "pros/misc.h"

// === 底盘电机 ===
pros::MotorGroup left_motors({-5, -8}); 
pros::MotorGroup right_motors({6, 7}); 

// === 升降系统电机 ===
pros::Motor liftL(-10, pros::v5::MotorGears::green); 
pros::Motor liftR(4, pros::v5::MotorGears::green); 

// === 气动系统 ===
pros::ADIDigitalOut piston_angle('A'); // true=收紧, false=张开
pros::ADIDigitalOut piston_clamp('B'); // true=夹紧, false=松开

// === 传感器 ===
pros::IMU inertial_sensor(21); 
pros::Rotation sensor_turn(2);   
pros::Rotation sensor_lift(3);   
pros::Controller master(pros::E_CONTROLLER_MASTER);

// === 底盘配置 ===
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 11.4, lemlib::Omniwheel::NEW_325, 450, 2);
lemlib::ControllerSettings lateral_controller(10, 0, 15, 0, 1, 100, 0, 0, 80);
lemlib::ControllerSettings angular_controller(3, 0, 5, 0, 1, 100, 0, 0, 80);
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
    bool clamp_state = false; 
    bool angle_state = true; 
    
    bool last_R1 = false;
    bool last_R2 = false;
    uint32_t last_R1_time = 0;
    uint32_t last_R2_time = 0;

    while (true) {
        uint32_t now = pros::millis();

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            liftL.move(127); liftR.move(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            liftL.move(-127); liftR.move(-127);
        } else {
            liftL.brake(); liftR.brake();
        }

        bool current_R1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        if (current_R1 && !last_R1 && (now - last_R1_time > 200)) {
            angle_state = !angle_state;
            piston_angle.set_value(angle_state);
            last_R1_time = now; 
            master.rumble(".");    
        }
        last_R1 = current_R1;

        bool current_R2 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        if (current_R2 && !last_R2 && (now - last_R2_time > 200)) {
            clamp_state = !clamp_state;
            piston_clamp.set_value(clamp_state);
            last_R2_time = now; 
            master.rumble(".");    
        }
        last_R2 = current_R2;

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

    sensor_turn.reset_position();
    sensor_lift.reset_position();

    piston_angle.set_value(true); 
    piston_clamp.set_value(true); 

    master.clear();
    pros::lcd::initialize();
    chassis.calibrate();

    new pros::Task([&]() {
        while (true) {
            pros::lcd::print(0, "X: %f Y: %f", chassis.getPose().x, chassis.getPose().y);
            pros::lcd::print(1, "Theta: %f", chassis.getPose().theta);
            pros::lcd::print(2, "Lift: %f", sensor_lift.get_position() / 100.0); // 屏幕上显示 Lift 高度
            pros::delay(50);
        }
    });
}

void disabled() {}
void competition_initialize() {}

// ==========================================
// === 15秒自动主程序 ===
// ==========================================

void autonomous() {
    chassis.setPose(0, 0, 0); 
    pros::delay(200); 

    piston_angle.set_value(true); 
    piston_clamp.set_value(true); 

    // 1. Toggle 两次
    chassis.tank(40, 40); 
    pros::delay(600);       
    chassis.tank(-60, -60); 
    pros::delay(600); 
    
    chassis.tank(40, 40); 
    pros::delay(600); 
    chassis.tank(-60, -60); 
    pros::delay(600); 
    
    chassis.tank(0, 0); 
    chassis.setPose(0, 0, 0); 
    pros::delay(200);

    // 2. 向前走一点
    chassis.moveToPoint(0, 12, 1500); 
    chassis.waitUntilDone();

    // ====================
    // 3. 升 Lift（已加大功率）
    // ====================
    liftL.move(70); // 【修改】把 40 改成 80 或 100
    liftR.move(70);
    pros::delay(800); // 先升 0.8 秒。注意观察屏幕上的 Lift 读数，决定时间长短
    liftL.brake();
    liftR.brake();

    // 4. 右转 90 度
    chassis.turnToHeading(90, 1500); 

    // 5. 前进，到 Goal 上
    chassis.moveToPoint(26, 15, 2000); 
    chassis.waitUntilDone();

    // 6. Score
    liftL.move(-65); 
    liftR.move(-65);
    pros::delay(800);
    liftL.brake();
    liftR.brake();
    piston_clamp.set_value(false); 
    pros::delay(500); 

    // 结束，原地停机
    chassis.tank(0, 0);
    while(true) { pros::delay(20); }
}

// ==========================================
// === 遥控阶段 ===
// ==========================================

void opcontrol() {
    pros::Task drive_thread(drive);
    pros::Task mech_thread(mechanism_control);
    
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            // 【关键修复】同时挂起底盘和机构线程！
            drive_thread.suspend(); 
            mech_thread.suspend(); 
            
            autonomous();
            
            // 恢复线程
            drive_thread.resume();
            mech_thread.resume();
        }
        pros::delay(20);
    }
}