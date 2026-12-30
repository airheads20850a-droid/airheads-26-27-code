#include "lemlib/api.hpp" // IWYU pragma: keep
#include "main.h"
#include "pros/misc.h"

// === 底盘电机 ===
pros::MotorGroup left_motors({-5, -8}); 
pros::MotorGroup right_motors({6, 7}); 

// === 升降系统电机 ===
pros::Motor liftL(-10, pros::v5::MotorGears::green); 
pros::Motor liftR(4, pros::v5::MotorGears::green); 
pros::Motor liftM(3, pros::v5::MotorGears::green);

// === 气动系统 ===
pros::adi::DigitalOut piston_clamp('A'); 

// === 传感器 ===
pros::IMU inertial_sensor(21); 
pros::Rotation sensor_turn(2);    
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::Distance dist_front(11); 
pros::Distance dist_right(12); 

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
    bool last_R1 = false;
    uint32_t last_R1_time = 0;

    while (true) {
        uint32_t now = pros::millis();

        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            liftL.move(127); liftR.move(127); liftM.move(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            liftL.move(-80); liftR.move(-80); liftM.move(-80);
        } else {
            liftL.brake(); liftR.brake(); liftM.brake();
        }

        bool current_R1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        if (current_R1 && !last_R1 && (now - last_R1_time > 200)) {
            clamp_state = !clamp_state;
            piston_clamp.set_value(clamp_state);
            last_R1_time = now; 
            master.rumble(".");    
        }
        last_R1 = current_R1;

        pros::delay(20);
    }
}

void initialize() {
    left_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});
    right_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});
    left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    liftL.tare_position();
    liftR.tare_position();
    liftM.tare_position();
    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftM.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    sensor_turn.reset_position();
    piston_clamp.set_value(false); 

    master.clear();
    pros::lcd::initialize();

    chassis.calibrate();
	new pros::Task([&]() {
        while (true) {
            pros::lcd::print(0, "X: %f", chassis.getPose().x);
            pros::lcd::print(1, "Y: %f", chassis.getPose().y);
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta);
			pros::lcd::print(3, "Average Lift Position: %f", (liftL.get_position() + liftR.get_position()) / 2);
			pros::lcd::print(4, "Drivetrain Temp: %f", (left_motors.get_temperature()+right_motors.get_temperature())/2);
			pros::lcd::print(5, 	"Lift Temp: %f", (liftL.get_temperature()+liftR.get_temperature()+liftM.get_temperature())/3);
			pros::delay(50);
			
		}
	});
}

void disabled() {}
void competition_initialize() {}

// ==========================================
// === 战术动作库 ===
// ==========================================

// 降 Lift 并松开夹子得分 (利用传感器闭环)
void openClaw() {
    piston_clamp.set_value(true); 
}

// 升一点 Lift (准备移动)
void liftUpALittle() {
    liftL.move(127); liftR.move(127);
    pros::delay(300); 
    liftL.brake(); liftR.brake();
}

// 抓取动作
void closeClaw() {
    piston_clamp.set_value(false); 
}

void lift_to(int degrees) {
    liftL.move_absolute(degrees, 100);
    liftR.move_absolute(degrees, 100);
    liftM.move_absolute(degrees, 100);
}

// 去 Loader 并利用前向传感器抓球
// 使用你的 M10 数据点 (19.4, 30.8)
void goToLoaderAndGrab() {
    // 1. 降 Lift
    lift_to(-50);

    // 2. 粗定位到 M10 记录的位置
    chassis.moveToPoint(62.7, 11.4, 2500, {.forwards = false, .maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.turnToHeading(180, 1000, {.maxSpeed = 60}); 
    chassis.waitUntilDone();
    
    // 3. 用传感器微调靠近 Loader
    chassis.moveToPoint(chassis.getPose().x, -3.5, 1500, {.maxSpeed = 80});
    /*
    while (pros::millis() - start_time < 1000) {
        int d = dist_front.get();
        if (d > 0 && d < 10) break; // 靠到 60mm 以内
        pros::delay(10);
    }*/
    
    // 4. 物理重置坐标 (防止后续累积误差)
    // 假设 Loader 前固定坐标，可根据实际情况微调 y 值
    chassis.waitUntilDone();
    pros::delay(200);
    
    closeClaw();
    chassis.setPose(chassis.getPose().x, 0, 180); 
    pros::delay(200);
    
}

// ==========================================
// === Skills 自动主程序（基于你的真实数据） ===
// ==========================================

void autonomous() {
    chassis.setPose(0, 0, 0); 
    liftL.tare_position();
    liftR.tare_position();
    liftM.tare_position();

    // Step 1: Toggle to red
    chassis.tank(40, 40); pros::delay(500);       
    chassis.tank(-60, -60); pros::delay(500); 
    chassis.tank(40, 40); pros::delay(500); 
    chassis.tank(-70, -70); pros::delay(500); 
    chassis.tank(0, 0); 
    chassis.setPose(0, 0, 0);
    pros::delay(200);

    piston_clamp.set_value(false); // 夹紧预装
    lift_to(250);

    // Step 2: Score preload (使用 M5/M6)
    chassis.moveToPoint(0, 12.2, 1500);
    chassis.turnToHeading(92.3, 1000);
    chassis.moveToPoint(17.5, 12.2, 1500,{.maxSpeed = 60});
    chassis.waitUntilDone();
    lift_to(-50);
    pros::delay(500);
    //chassis.setPose(17.5, 12, 92.3);
    openClaw();
    pros::delay(500);


    // Step 3: Grab pin/cup on (2,2) (使用 M10)
    // 退回到 (0,13)
    chassis.moveToPoint(0, 12.4, 1000, {.forwards = false}); // 退后
    lift_to(-50);
    chassis.turnToPoint(19.8, 31.8, 1000, {.maxSpeed = 60}); //EVIL
    chassis.waitUntilDone();
    chassis.moveToPoint(19.8, 31.8, 1500, {.maxSpeed = 50});
    chassis.waitUntilDone();
    closeClaw();
    // 这里可以加前向传感器对准（因为 DistF=19mm 非常近）
    pros::delay(600); 
    lift_to(600); // 升起一点，准备移动

    // Score the pin (使用 M8/M9)
    chassis.moveToPoint(23.5, 36.5, 2000);
    chassis.turnToPoint(23.5, 17, 1000, {.maxSpeed = 60});
    chassis.moveToPoint(23.5, 17, 2500, {.maxSpeed = 60});
	chassis.waitUntilDone();
    lift_to(-50);
	pros::delay(500);
	openClaw();
    pros::delay(200);
    

	// get field object #2
	chassis.moveToPoint(chassis.getPose().x, 36.5, 1000, {.forwards=false});
	chassis.turnToPoint(41.8, 18.6, 1000, {.maxSpeed=60}); //evil
	chassis.moveToPoint(41.8, 18.6, 2000, {.maxSpeed=50});
	chassis.waitUntilDone();
	pros::delay(200);
	closeClaw();
	pros::delay(200);
	lift_to(1200);

	// score field object #2
	chassis.moveToPoint(48.4, 12.4, 2000);
	chassis.turnToHeading(270, 1000, {.maxSpeed = 60});
	chassis.moveToPoint(29.5, 12.4, 2500, {.maxSpeed=60});
	chassis.waitUntilDone();
    lift_to(-50);
	pros::delay(500);
    // chassis.setPose(32, 11.4, 270);
	openClaw();
    pros::delay(200);
    // Step 5-6: Matchload on (1,2) twice 
    // 使用测得 M10 去拿球，M11 去得分

    goToLoaderAndGrab(); // 去 M10
        
    // 去 Goal 得分 (M11)
    chassis.moveToPoint(chassis.getPose().x, 12.4, 1000, {.forwards = false, .maxSpeed=60});
    lift_to(1400);
    //chassis.turnToHeading(270, 1000);
    chassis.turnToPoint(29.5, 12.4, 2000);
    chassis.waitUntilDone();
    chassis.setPose(62.7, 12.4, -90); 
    chassis.moveToPoint(29.5, 12.4, 2500, {.maxSpeed=60}); // 退回 M10
    chassis.waitUntilDone();
    pros::delay(400);
    // chassis.setPose(32, 11.4, 270);
    lift_to(750);
    pros::delay(200);
    openClaw();
    pros::delay(200);

    goToLoaderAndGrab(); // 去 M10
        
    // 去 Goal 得分 (M11)
    chassis.moveToPoint(chassis.getPose().x, 12.4, 1000, {.forwards = false, .maxSpeed=60});
    lift_to(1800);
    //chassis.turnToHeading(270, 1000);
    chassis.turnToPoint(29.5, 12.4, 2000);
    chassis.waitUntilDone();
    chassis.setPose(62.7, 12.4, -90); 
    chassis.moveToPoint(29.5, 12.4, 2500, {.maxSpeed=60}); // 退回 M10
    chassis.waitUntilDone();
    pros::delay(400);
    lift_to(1300);
    pros::delay(200);
    // chassis.setPose(32, 11.4, 270);
    openClaw();
    pros::delay(200);

    lift_to(-50);
    chassis.moveToPoint(0, 60, 2000, {.forwards = false});

    

    /*// Step 7-11: Do same for goal (2,1) (x5)
    // 使用 M13 拿球，M14 得分
    for (int i = 0; i < 5; i++) {
        // 去 M13 拿球
        chassis.moveToPoint(23.5, 18.9, 2000);
        chassis.turnToHeading(183.3, 1000);
        liftL.move(-127); liftR.move(-127); pros::delay(600); liftL.brake(); liftR.brake();
        
        // 使用前向传感器靠近 (M13 距离是 22mm)
        chassis.tank(30, 30);
        uint32_t start_time = pros::millis();
        while (pros::millis() - start_time < 1000) {
            int d = dist_front.get();
            if (d > 0 && d < 40) break; 
            pros::delay(10);
        }
        chassis.tank(0, 0);
        closeClaw();
        liftUpALittle();
        
        // 去 M14 得分
        chassis.moveToPoint(24.4, 35.6, 2000);
        chassis.turnToHeading(184.0, 1000);
        openClaw();
    }

    // Step 12: Toggle to red
    // Step 13: Finish in midfield
    chassis.moveToPoint(0, 0, 3000); 
*/
    // 结束
    chassis.tank(0, 0);
    while(true) { pros::delay(20); }
}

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
