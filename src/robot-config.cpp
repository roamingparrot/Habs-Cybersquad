#include "vex.h"

using namespace vex;
using namespace mik;

vex::brain Brain;
vex::controller Controller;
vex::competition Competition;

bool calibrating = false;

// Flip this value if the PTO piston engages the wrong direction
const bool PTO_OUTTAKE_STATE = true;

// Max drive speed for non-PTO drivetrain motors (0-100)
const float DRIVE_SPEED_CAP = 70;

// Allows recalibration of the inertial using MINIMUN_INERTIAL_CALIBRATION_ERROR
bool force_calibrate_inertial = true;

// After inertial sensor calibration the program waits 1 second and checks 
// to see if the angle has changed more than this value. If so, it will recalibrate 
// the inertial sensor and vibrate the controller. The lower the value the less likelihood
// of a failed calibration.
static const float MINIMUN_INERTIAL_CALIBRATION_ERROR = .05;

Chassis chassis(
    // Drivetrain motors
    mik::motor_group({
		mik::motor(PORT8, false, blue_6_1, "left_front_motor"),
		mik::motor(PORT6, true, blue_6_1, "left_middle_motor"),
		mik::motor(PORT5, false, blue_6_1, "left_back_motor")
    }),
    mik::motor_group({
		mik::motor(PORT2, true, blue_6_1, "right_front_motor"),
		mik::motor(PORT4, false, blue_6_1, "right_middle_motor"),
		mik::motor(PORT1, true, blue_6_1, "right_back_motor")
    }),

    PORT12, // Inertia sensor port
    359.4,    // Inertial scale, value that reads after turning robot a full 360

    PORT20, // Forward Tracker Port
    -2,     // Forward Tracker wheel diameter in inches (negative flips direction)
    0,      // Forward Tracker center distance in inches (a positive distance corresponds to a tracker on the right side of the robot, negative is left)

    PORT9,  // Sideways tracker port
    2,       // Sideways tracker wheel diameter in inches (negative flips direction)
    0.3,     // Sideways tracker center distance in inches (positive distance is behind the center of the robot, negative is in front)

    mik::distance_reset({
		// A distance sensor that is mounted on the front of the robot and is offset by 5 inches to the right and 3.5 inches forward from the tracking center 
		mik::distance(PORT19, front_sensor, 0, 6.9),
		mik::distance(PORT16, left_sensor, -4.15, 1.9),
		mik::distance(PORT15, right_sensor, 4.15, 3.9)

    })
);

Assembly assembly(
	mik::motor_group({
		mik::motor(PORT18, true, green_18_1, "intake_motor_a"),
		mik::motor(PORT17, true, green_18_1, "intake_motor_b")
	}),
	mik::piston(PORT_E),  // matchloader
	mik::piston(PORT_A),  // goal_control
	mik::piston(PORT_G),  // descorer
	mik::piston(PORT_F),  // jumbler
	mik::piston(PORT_H, !PTO_OUTTAKE_STATE),
	&chassis.left_drive.getMotors()[2],
	&chassis.right_drive.getMotors()[2]
);

/** Allows UI to display all motor values */
void log_motors() {
    config_add_motors({
		// Add all mik motor groups in here
		chassis.left_drive,
		chassis.right_drive,
		assembly.intake_motors
    },
	{
		// Add all mik motors in here
    }
  );
}

void calibrate_inertial(void) {
	calibrating = true;
	chassis.inertial.calibrate();
  
	while (chassis.inertial.isCalibrating()) {
		vex::task::sleep(25);
	}
  
  	// Recalibrate inertial until it is within calibration threshold
  	float starting_rotation = chassis.inertial.rotation();
  	task::sleep(1000);
	if (force_calibrate_inertial && std::abs(chassis.inertial.rotation() - starting_rotation) > MINIMUN_INERTIAL_CALIBRATION_ERROR) { 
		Controller.rumble("-");
		calibrate_inertial();
  	}
  	calibrating = false;
}

static void loading_screen(bool stop) {
	static vex::task loading_bar;
	
	if (stop) {
		loading_bar.stop();
		return;
	}

	Controller.Screen.setCursor(1, 1);
	Brain.Screen.drawImageFromBuffer(mikLib_logo, 0, 0, sizeof(mikLib_logo));
	
	loading_bar = vex::task([](){
		std::string calibrate = "Calibrating";
		Brain.Screen.setFillColor(mik::loading_text_bg_color.c_str());
		Brain.Screen.setPenColor(mik::loading_text_color.c_str());
		int count = 0;
		while(1) {
			Brain.Screen.printAt(184, 220, calibrate.c_str());
			Controller.Screen.setCursor(1, 1);
			Controller.Screen.print((calibrate).c_str());
			task::sleep(200);
			calibrate.append(".");
			count++;
			if (count > 4) {
				count = 0;
				calibrate = "Calibrating";
				Brain.Screen.printAt(184, 220, (calibrate + "     ").c_str());
				Controller.Screen.setCursor(1, 1);
				Controller.Screen.print((calibrate + "     ").c_str());
			}
		}
		return 0;
	});
}

static void handle_disconnected_devices() {
	int errors = run_diagnostic(); 
	if (errors > 0) {
		Controller.rumble(".");
		Controller.Screen.setCursor(1, 1);
		Controller.Screen.print((to_string(errors) + " ERRORS DETECTED").c_str());
		Controller.Screen.setCursor(2, 1);
		Controller.Screen.print("[Config]->[Error Data]");
		task::sleep(500);
	}
}

static void reset_screens() {
	Brain.Screen.clearScreen();
	Controller.Screen.setCursor(1, 1);
	Controller.Screen.print("                                  ");
	Brain.Screen.setCursor(1,1);
	vex::task::sleep(50);
	Brain.Screen.clearScreen();
	Brain.Screen.setFillColor(vex::color::black);
	Brain.Screen.setPenWidth(1);
	Brain.Screen.setPenColor(vex::color::white);
}

void init(void) {
	// Start loading screen
	loading_screen(false);

	// Setup motors
	log_motors();

	// Calibrate inertial
	calibrate_inertial();

	// Stop loading screen
	loading_screen(true);

	// Check disconnected devices
	handle_disconnected_devices();

	// Init brain and controller screen
	reset_screens();

	// Make sure user control is enabled
	enable_user_control();
}

static bool user_control_disabled = false;

void disable_user_control(bool stop_all_motors_) {
	user_control_disabled = true;
	if (stop_all_motors_) {
		stop_all_motors(vex::brakeType::hold);
		set_brake_all_motors(vex::brakeType::coast);
	}
}

void enable_user_control(void) {
  	user_control_disabled = false;
}

bool control_disabled(void) {
  	return user_control_disabled;
}