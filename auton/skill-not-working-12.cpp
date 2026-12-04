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
pros::ADIDigitalOut piston_angle('B'); // 角度控制
pros::ADIDigitalOut piston_clamp('A'); // 夹子控制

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
    piston_clamp.set_value(true); // 初始夹紧

    master.clear();
    pros::lcd::initialize();
    chassis.calibrate();

    new pros::Task([&]() {
        while (true) {
            pros::lcd::print(0, "X: %f Y: %f", chassis.getPose().x, chassis.getPose().y);
            pros::lcd::print(1, "Theta: %f", chassis.getPose().theta);
            pros::lcd::print(2, "Lift: %f", sensor_lift.get_position() / 100.0); 
            pros::delay(50);
        }
    });
}

void disabled() {}
void competition_initialize() {}

// ==========================================
// === 战术动作库 ===
// ==========================================

// 降 Lift 并松开夹子得分
void scoreBall() {
    liftL.move(-127); 
    liftR.move(-127);
    pros::delay(600); // 降到底
    liftL.brake();
    liftR.brake();
    
    piston_clamp.set_value(false); // 松夹放球
    pros::delay(400); 
}

// 抓取动作 (从 Loader 或地上)
void grabBall() {
    piston_clamp.set_value(false); // 张开
    pros::delay(200);
    // 此时 Lift 已经降到底了
    piston_clamp.set_value(true); // 夹紧
    pros::delay(200); 
}

// 去 Loader 拿球并回 Goal 1 得分 (按照你的文字描述写的)
void loaderToGoal1() {
    // 1. 从当前位置后退一些
    chassis.moveToPoint(chassis.getPose().x - 10, chassis.getPose().y, 1000, {.forwards = false});
    
    // 2. 右转90度
    chassis.turnToHeading(90, 1000);
    
    // 3. 后退撞墙
    left_motors.move(-60); 
    right_motors.move(-60);
    pros::delay(300);
    left_motors.brake(); 
    right_motors.brake();
    // 强制重置坐标（假设右墙在 X=60，具体数值根据你们场地改）
    chassis.setPose(60, chassis.getPose().y, chassis.getPose().theta); 
    
    // 4. 向前一些
    chassis.moveToPoint(50, chassis.getPose().y, 1000);
    
    // 5. 左转90度 (面向 Loader)
    chassis.turnToHeading(180, 1000); 
    
    // 6. Lift 降到最低
    liftL.move(-127); 
    liftR.move(-127);
    pros::delay(600);
    liftL.brake(); 
    liftR.brake();
    
    // 7. 前进，从 loader 里拿球
    chassis.moveToPoint(50, -20, 1500); // 假设 Loader 在 Y=-20 的位置
    grabBall();
    
    // 8. 后退
    chassis.moveToPoint(45, -20, 1000, {.forwards = false});
    
    // 9. 右转90度
    chassis.turnToHeading(90, 1000);
    
    // 10. 升一些 lift
    liftL.move(127); 
    liftR.move(127);
    pros::delay(600);
    liftL.brake(); 
    liftR.brake();
    
    // 11. 前进到 Goal
    chassis.moveToPoint(26, 15, 2000);
    
    // 12. 降 lift，松开夹子，score
    scoreBall();
}

// 去另一个 Goal 2 得分的循环 (类似逻辑)
void loaderToGoal2() {
    chassis.moveToPoint(chassis.getPose().x - 10, chassis.getPose().y, 1000, {.forwards = false});
    chassis.turnToHeading(90, 1000);
    
    left_motors.move(-60); right_motors.move(-60);
    pros::delay(300);
    left_motors.brake(); right_motors.brake();
    chassis.setPose(60, chassis.getPose().y, chassis.getPose().theta); 
    
    chassis.moveToPoint(50, chassis.getPose().y, 1000);
    chassis.turnToHeading(180, 1000); 
    
    liftL.move(-127); liftR.move(-127);
    pros::delay(600);
    liftL.brake(); liftR.brake();
    
    chassis.moveToPoint(50, -20, 1500); // 去 Loader
    grabBall();
    
    chassis.moveToPoint(45, -20, 1000, {.forwards = false});
    chassis.turnToHeading(90, 1000);
    
    liftL.move(127); liftR.move(127);
    pros::delay(600);
    liftL.brake(); liftR.brake();
    
    // 去另一个 Goal (假设在 X=26, Y=45)
    chassis.moveToPoint(26, 45, 2000); 
    scoreBall();
}


// ==========================================
// === 60秒 Skills 主程序 ===
// ==========================================

void autonomous() {

    chassis.setPose(0, 0, 0); 
    pros::delay(200); 

    piston_angle.set_value(true);
    piston_clamp.set_value(true); // 夹紧预装
    liftL.move(25); 
    liftR.move(25);

    // 1. 先做 Toggle
    chassis.tank(40, 40); pros::delay(600);       
    chassis.tank(-60, -60); pros::delay(600); 
    chassis.tank(40, 40); pros::delay(600); 
    chassis.tank(-60, -60); pros::delay(600); 
    
    chassis.tank(0, 0); 
    chassis.setPose(0, 0, 0); 
    pros::delay(200);

    // 2. 第一球 (预装球)：不需要升降 lift
    chassis.moveToPoint(0, 12, 1500); 
    chassis.turnToHeading(88, 1000); 
    chassis.moveToPoint(26, 15, 2000); // 去右侧 Goal 1
    chassis.waitUntilDone();
    
    piston_clamp.set_value(false); // 直接松夹放球！
    pros::delay(400); 
    
    chassis.moveToPoint(-3, 15, 1000, {.forwards = false}); // 退后

    // 3. 第二球 (中场球)
    chassis.turnToPoint(17, 36, 1000); 
    chassis.moveToPoint(17, 36, 2000); 
    chassis.waitUntilDone();

    // 捡球
    piston_clamp.set_value(true); // 夹紧
    pros::delay(200); 

    //升一点lift
    liftL.move(127); 
    liftR.move(127);
    pros::delay(300);

    chassis.moveToPoint(26, 44, 2000); 
    chassis.turnToPoint(26, 16, 1000); 
    chassis.moveToPoint(26, 16, 2000); 
    chassis.waitUntilDone();

    // 放下 (有降 lift 动作)
    liftL.move(-127); 
    liftR.move(-127);
    pros::delay(350);
    piston_clamp.set_value(false); // 放球
    pros::delay(100);
    chassis.moveToPoint(26, 30, 1000, {.forwards = false}); // 退后
/*
    // 4. 连续 3 个球循环 (去 Loader 拿，回 Goal 1 得分)
    for (int i = 0; i < 3; i++) {
        loaderToGoal1();
        chassis.moveToPoint(26, 30, 1000, {.forwards = false}); // 退后准备下一次
    }

    // 5. 另一个 Goal 的 5 个球 (去 Loader 拿，回 Goal 2 得分)
    for (int i = 0; i < 5; i++) {
        loaderToGoal2();
        chassis.moveToPoint(26, 30, 1000, {.forwards = false}); // 退后准备下一次
    }

    // 6. Toggle 并回中场
    piston_angle.set_value(false); 
    pros::delay(300);

    chassis.turnToPoint(0, 0, 1000);
    chassis.moveToPoint(0, 0, 2000); 

    // 结束，停机
    chassis.tank(0, 0);
    while(true) { pros::delay(20); }*/
}

// ==========================================
// === 遥控阶段 ===
// ==========================================

void opcontrol() {
    pros::Task drive_thread(drive);
    pros::Task mech_thread(mechanism_control);
    
    while (true) {
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            drive_thread.suspend(); 
            mech_thread.suspend(); 
            
            autonomous();
            
            drive_thread.resume();
            mech_thread.resume();
        }
        pros::delay(20);
    }
}