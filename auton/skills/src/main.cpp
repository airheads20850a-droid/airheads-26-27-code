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
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 11.4, lemlib::Omniwheel::NEW_325, 450, 1.8);
lemlib::ControllerSettings lateral_controller(10, 0, 65, 0, 0, 100, 0, 0, 80);
lemlib::ControllerSettings angular_controller(4, 0, 29.5, 0, 0, 100, 0, 0, 80);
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
    bool ignoreWithX = false;
    bool last_R1 = false;
    uint32_t last_R1_time = 0;
    bool macroingLift = false;
    float avgLiftPos = 0;
    int targetLiftPos = 0;

    liftL.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftR.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftM.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    while (true) {
        uint32_t now = pros::millis();
        avgLiftPos = (liftL.get_position()+liftR.get_position()+liftM.get_position())/3;

        // cascade go up
        if (avgLiftPos < 2600 && master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            lift_move(127);

        // cascade go down
        } else if (avgLiftPos > 0 && master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            lift_move(-127);

        } else {
            if (macroingLift) {
                if (avgLiftPos < targetLiftPos) {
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
            if (!ignoreWithX && !clamp_state && avgLiftPos < 300) {
                if (ignoreFirst) {
                    ignoreFirst = false;
                } else {
                    macroingLift = true;
                    targetLiftPos = liftL.get_position()+100;
                }
            }

            last_R1_time = now; 
        }
        last_R1 = current_R1;

        pros::delay(20);

        //if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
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
			pros::lcd::print(3, "Average Lift Position: %f", (liftL.get_position() + liftR.get_position() + liftM.get_position()) / 3);
			pros::lcd::print(4, "Drivetrain Temp: %f", (left_motors.get_temperature()+right_motors.get_temperature())/2);
			pros::lcd::print(5, 	"Lift Temp: %f", (liftL.get_temperature()+liftM.get_temperature()+liftR.get_temperature())/3);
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

void goToLoaderAndGrab() {
    // 1. 降 Lift
    lift_to(-50);

    uint32_t startTime = pros::millis();
    // timeout of one second
    while (pros::millis() - startTime < 1500 && dist_front.get() > 100) {
        chassis.tank(55, 55);
        pros::delay(20);
    }
    
    // 4. 物理重置坐标 (防止后续累积误差)
    // 假设 Loader 前固定坐标，可根据实际情况微调 y 值
    chassis.tank(0, 0);
    chassis.waitUntilDone();

    pros::delay(1000);
    closeClaw();
    pros::delay(500);
    lift_to(100);
    pros::delay(100);
}

// ==========================================
// === AUTON ===
// ==========================================

void autonomous() {

    int max_dist = 130;

    chassis.setPose(0, 0, 0); 
    liftL.tare_position();
    liftR.tare_position();
    liftM.tare_position();
    
    
    left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // Step 2: Toggle to red
    chassis.tank(40, 40); pros::delay(350);
    chassis.tank(-70, -70); pros::delay(300); 
    chassis.tank(40, 40); pros::delay(400); 
    chassis.tank(-70, -70); pros::delay(350);
    chassis.tank(0, 0); 
    chassis.setPose(0, 0, chassis.getPose().theta);

    lift_to(200);

    // Step 1: Score preload 
    chassis.moveToPoint(0, 15.5, 800);
    chassis.turnToPoint(22.4, 15.5, 800);
    lift_to(200);
    chassis.moveToPoint(22.4, 15.5, 800);
    chassis.waitUntilDone();
    lift_to(-50);
    pros::delay(200);
    chassis.setPose(22.4, 15.5, chassis.getPose().theta);
    openClaw();
    pros::delay(300);


    // Step 2: Move to pin 2
    chassis.moveToPoint(0, 15.5, 1000, {.forwards = false});
    chassis.turnToPoint(22.7, 37, 800);
    chassis.waitUntilDone();
    uint32_t startTime = pros::millis();
    while (pros::millis() - startTime < 1000 && dist_front.get() > max_dist+10) {
        chassis.tank(55, 55);
        pros::delay(20);
    }
    chassis.tank(0, 0);
    chassis.waitUntilDone();
    
    //pros::delay(100);
    closeClaw(); pros::delay(200);
    chassis.moveToPoint(30, 37, 800);
    lift_to(600);

    // Step 3: Score pin 2
    chassis.turnToPoint(30, 15.5, 800);
    chassis.moveToPoint(30, 14, 800, {.maxSpeed = 50});
    chassis.waitUntilDone();
    lift_to(400);
    openClaw(); pros::delay(300);
    chassis.waitUntilDone();


    // Step 4: Move to pin 3
    chassis.moveToPoint(30, 35, 800, {.forwards = false});
    chassis.turnToPoint(51.1, 19.3, 800);
    lift_to(-50);
    chassis.waitUntilDone();
    startTime = pros::millis();
    while (pros::millis() - startTime < 1500 && dist_front.get() > max_dist) {
        chassis.tank(55, 55);
        pros::delay(20);
    }
    chassis.tank(0, 0);
    chassis.waitUntilDone();
    
    //pros::delay(100);
    closeClaw(); pros::delay(300);
    lift_to(1200);

    // Step 5: Score pin 3
    //chassis.moveToPoint(37, 11, 800);
    chassis.turnToPoint(32.5, 11, 800);
    chassis.moveToPoint(33.5, 11, 800, {.maxSpeed = 50});
    chassis.waitUntilDone();
    chassis.moveToPoint(32.5, 11, 800, {.maxSpeed = 20});
    lift_to(400);
    chassis.setPose(32.5, 11, chassis.getPose().theta);
    openClaw(); pros::delay(300);


    // Step 6: Matchload twice
    //**definitely make more methods
    for (int i = 1; i <= 2; i++) {
        chassis.moveToPoint(71, 11, 1000, {.forwards = false, .maxSpeed=60});
        chassis.turnToHeading(180, 1000);//chassis.turnToPoint(71, 0, 800);
        goToLoaderAndGrab();
        chassis.moveToPoint(71, 11, 1000, {.forwards = false, .maxSpeed=60});
        chassis.waitUntilDone();

        lift_to(1400+400*i);
        chassis.turnToPoint(29.5, 11, 800);
        chassis.moveToPoint(31.5, 11, 1000, {.maxSpeed = 50});
        chassis.waitUntilDone();
        lift_to(750+400*i);
        //chassis.setPose(29.5, 11, -90);
        openClaw(); pros::delay(300);
        chassis.waitUntilDone();
    }


    // Step 7: Matchload on other 
    for (int i = 0; i < 3; i++) {
        chassis.moveToPoint(71, 12.4, 1000, {.forwards = false, .maxSpeed=60});
        chassis.turnToHeading(180, 1000); //chassis.turnToPoint(71, 0, 800);
        goToLoaderAndGrab();
        chassis.moveToPoint(68, 12.4, 1000, {.forwards = false});

        lift_to(200+400*i);
        chassis.moveToPoint(52, 21, 800, {.forwards = false, .minSpeed=60});
        chassis.waitUntilDone();

        // may have to change path....chain movement...
        chassis.turnToPoint(52, 34, 800);
        chassis.moveToPoint(52, 34, 1000, {.maxSpeed = 50});
        chassis.waitUntilDone();
        lift_to(-50+400*i);
        //chassis.setPose(51, 34, -90);
        openClaw(); pros::delay(300);
        chassis.waitUntilDone();
    }

    // toggle
    chassis.moveToPoint(51, 16, 1000, {.forwards = false});
    chassis.moveToPose(64.6, 34.8, 0, 1000);
    chassis.moveToPoint(64, 67, 1000);
    chassis.waitUntilDone();
    chassis.turnToHeading(-90, 800);
    chassis.waitUntilDone();

    chassis.tank(-70, -70); pros::delay(300); 
    chassis.tank(40, 40); pros::delay(400); 
    chassis.tank(-70, -70); pros::delay(350);
    chassis.tank(0, 0); 


    // mid
    chassis.moveToPoint(0, 72, 2000);

}

void opcontrol() {
    pros::Task drive_thread(drive);
    pros::Task mech_thread(mechanism_control);
    pros::delay(20);
}