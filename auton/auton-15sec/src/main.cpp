#include "lemlib/api.hpp" // IWYU pragma: keep
#include "main.h"
#include "pros/misc.h"

// === 底盘电机 ===
pros::MotorGroup left_motors({-5, -15, -8}); 
pros::MotorGroup right_motors({6, 16, 7}); 

// === 升降系统电机 ===
pros::Motor liftL(-10, pros::v5::MotorGears::green); 
pros::Motor liftR(4, pros::v5::MotorGears::green); 
pros::Motor liftM(3, pros::v5::MotorGears::green);

// === 气动系统 ===
pros::adi::DigitalOut piston_clamp('A'); 

// === 传感器 ===
pros::IMU inertial_sensor(2);   
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::Distance dist_front(11); 
pros::Distance dist_right(12); 


// === tracking wheels ===
pros::Rotation horizontal_encoder(-14);
lemlib::TrackingWheel horizontal_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, -1.75);
pros::Rotation vertical_encoder(13);
lemlib::TrackingWheel vertical_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 2);


// === 底盘配置 ===
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 11.4, lemlib::Omniwheel::NEW_325, 450, 2);
lemlib::ControllerSettings lateral_controller(10, 0, 100, 0, 0, 100, 0, 0, 80);
lemlib::ControllerSettings slower_lateral_controller(5, 4, 0, 0, 0, 100, 0, 0, 80);
lemlib::ControllerSettings angular_controller(0, 0, 0, 0, 0, 100, 0, 0, 80);
lemlib::OdomSensors sensors(&vertical_wheel, nullptr, &horizontal_wheel, nullptr, &inertial_sensor);
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

// ==========================================
// === 任务函数区 ===
// ==========================================


void lift_to(int degrees) {
    liftL.move_absolute(degrees, 100);
    liftR.move_absolute(degrees, 100);
    liftM.move_absolute(degrees, 100);
}

void lift_move(int dir) {
    liftL.move(127*dir);
    liftM.move(127*dir);
    liftR.move(127*dir);
}

void lift_stop() {
    liftL.brake();
    liftM.brake();
    liftR.brake();
}


void drive(void* param) {
    while (true) {
        int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(leftY, rightX*0.85);
        pros::delay(20);
    }
}

void mechanism_control(void* param) {
    bool clamp_state = true; 
    bool ignoreFirst = true;
    bool last_R1 = false;
    uint32_t last_R1_time = 0;
    bool macroingLift = false;
    int avgLiftPos = 0;
    int targetLiftPos = 0;

    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftM.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    while (true) {
        uint32_t now = pros::millis();
        avgLiftPos = (liftL.get_position()+liftR.get_position()+liftM.get_position())/3;

        // cascade go up
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            lift_move(127);

        // cascade go down
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) && avgLiftPos > 0) {
            lift_move(-127);

        } else {
            // wonder if this would work with a while if we kept movement, claw, and cascade as seperate threads
            if (macroingLift) {
                float curPos = (liftL.get_position() + liftR.get_position())/2;
                if (curPos < targetLiftPos) {
                    lift_move(127);
                } else {
                    macroingLift = false;
                    lift_stop(); 
                }

            } else {
                lift_stop();
            }
        }

        bool current_R1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        if (current_R1 && !last_R1 && (now - last_R1_time > 200)) {
            clamp_state = !clamp_state;
            piston_clamp.set_value(clamp_state);
            
            // matchloading
            if (clamp_state == false && avgLiftPos < 300) {
                if (ignoreFirst) {
                    ignoreFirst = false;
                } else {
                    macroingLift = true;
                    targetLiftPos = liftL.get_position()+200;
                }
            }

            last_R1_time = now; 
        }
        last_R1 = current_R1;

        pros::delay(20);
    }
}

lemlib::Pose poseB(0, 24, 0);

void initialize() {
    left_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::green, pros::MotorGears::blue});
    right_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::green, pros::MotorGears::blue});

    left_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});
    right_motors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue});
    //left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    liftL.tare_position();
    liftR.tare_position();
    liftM.tare_position();
    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftM.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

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
            pros::lcd::print(6, 	"Error: %f", chassis.getPose().distance(poseB));
            pros::lcd::print(7, 	"AngleError: %f", chassis.getPose().angle(poseB));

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

// 抓取动作
void closeClaw() {
    piston_clamp.set_value(false); 
}

// ==========================================
// === AUTON ===
// ==========================================

void autonomous() {
    chassis.setPose(0, 0, 0); 
    liftL.tare_position();
    liftR.tare_position();
    liftM.tare_position();

    //left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    //right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    chassis.moveToPoint(poseB, 10000);

    /*
    left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);*/

    // Step 1: Toggle to red
    /*chassis.tank(40, 40); pros::delay(350);       
    chassis.tank(-60, -60); pros::delay(350); 
    chassis.tank(40, 40); pros::delay(400); 
    chassis.tank(-70, -70); pros::delay(400); 
    chassis.tank(0, 0); 
    chassis.setPose(0, 0, 0);
    pros::delay(200);

    piston_clamp.set_value(false); // 夹紧预装
    lift_to(350);

    // Step 2: Score preload (使用 M5/M6)
    chassis.moveToPoint(0, 12.2, 1500);
    chassis.turnToHeading(92.3, 1000);
    chassis.moveToPoint(17.5, 12.2, 1500,{.maxSpeed = 60});
    chassis.waitUntilDone();
    lift_to(-50);
    pros::delay(500);
    //chassis.setPose(17.5, 12, 92.3);
    openClaw();
    pros::delay(200);


    // Step 3: Grab pin/cup on (2,2) (使用 M10)
    // 退回到 (0,13)
    chassis.moveToPoint(0, 12.4, 1000, {.forwards = false}); // 退后
    lift_to(-50);
    chassis.turnToPoint(19.5, 30, 1000, {.maxSpeed = 60}); //EVIL
    chassis.waitUntilDone();
    chassis.moveToPoint(19.5, 30, 1500, {.maxSpeed = 50});
    chassis.waitUntilDone();
    closeClaw();
    // 这里可以加前向传感器对准（因为 DistF=19mm 非常近）
    pros::delay(200); 
    lift_to(600); // 升起一点，准备移动

    // Score the pin (使用 M8/M9)
    chassis.moveToPoint(23.5, 36.5, 2000);
    chassis.turnToPoint(23.5, 17.5, 1000, {.maxSpeed = 60});
    chassis.moveToPoint(23.5, 17.5, 2000, {.maxSpeed = 60});
	chassis.waitUntilDone();
    lift_to(-50);
	pros::delay(200);
	openClaw();
    pros::delay(200);*/
    





	/*// get field object #2
	chassis.moveToPoint(chassis.getPose().x, 36.5, 900, {.forwards=false});
	chassis.turnToPoint(41, 17.8, 900, {.maxSpeed=70}); //evil
	chassis.moveToPoint(41, 17.8, 2000, {.maxSpeed=60});
	chassis.waitUntilDone();
	pros::delay(200);
	closeClaw();
	pros::delay(200);
	lift_to(1200);

	// score field object #2
	chassis.moveToPoint(48.4, 12.4, 2000);
	chassis.turnToHeading(270, 1000, {.maxSpeed = 70});
	chassis.moveToPoint(29.5, 12.4, 1000, {.maxSpeed=60});
	chassis.waitUntilDone();
    lift_to(-50);
	pros::delay(500);
    // chassis.setPose(32, 11.4, 270);
	openClaw();
    pros::delay(200);
    lift_to(-50);*/
/*
    // Step 3: Grab pin/cup on (2,2) (使用 M10)
    // 退回到 (0,13)
    chassis.moveToPoint(0, 11.5, 1000, {.forwards = false}); // 退后
    lift_to(-50);

    // she was cooking up shit in a kettle
    chassis.moveToPose(0, 11.5, 1000, {.forwards = false}); // 退后


    /*chassis.turnToPoint(19.8, 30.7, 1000, {.maxSpeed = 60});
    chassis.waitUntilDone();
    chassis.moveToPoint(19.8, 30.7, 2000, {.maxSpeed = 50});
    chassis.waitUntilDone();
    closeClaw();
    // 这里可以加前向传感器对准（因为 DistF=19mm 非常近）
    pros::delay(600); 
    lift_to(600); // 升起一点，准备移动

    // Score the pin (使用 M8/M9)
    chassis.moveToPoint(24.5, 36.5, 2000);
    chassis.turnToPoint(24.5, 17.5, 1000, {.maxSpeed = 60});
    chassis.moveToPoint(24.5, 17.5, 2000, {.maxSpeed = 60});
	chassis.waitUntilDone();
    lift_to(300);
	pros::delay(200);
	openClaw();
    pros::delay(200);
    lift_to(-50);*/
}

void opcontrol() {
    pros::Task drive_thread(drive);
    pros::Task mech_thread(mechanism_control);
    pros::delay(20);
}
