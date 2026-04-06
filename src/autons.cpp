#include "vex.h"

using namespace vex;
using namespace mik;

void default_constants(void) {
    chassis.set_control_constants(5, 10, 1.019, 5, 10, 1.019);

    // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI).
    chassis.set_turn_constants(12, .437, .0215, 3.686, 15);
    chassis.set_drive_constants(10, 1.5, 0, 10, 0);
    chassis.set_heading_constants(6, .4, 0, 1, 0);
    chassis.set_swing_constants(12, .437, .0295, 3.486, 15);

    // Each exit condition set is in the form of (settle_error, settle_time, timeout).
    chassis.set_turn_exit_conditions(1.5, 75, 2000);
    chassis.set_drive_exit_conditions(1, 75, 3000);
    chassis.set_swing_exit_conditions(1.25, 75, 3000);
}

void odom_constants(void) {
    default_constants();
    chassis.heading_max_voltage = 10;
    chassis.drive_max_voltage = 8;
    chassis.drive_settle_error = 3;
    chassis.drive_settle_time = 90;
    chassis.turn_settle_error = 1.5;
    chassis.turn_settle_time = 90;
    chassis.boomerang_lead = .5;
    chassis.boomerang_setback = 2;
    chassis.heading_fade_distance = 8;
}

std::string template_auto(bool calibrate, auto_variation var, bool get_name) {
    /* The first variation will be this auto */
    if (var == one) {}

    /* We declare and allow a second variation of this auto; 
    You may want this if you want a different movements in the same starting configuration */
    if (var == two) { return template_auto_other_variation(calibrate, get_name); }

    if (get_name) { /* Give a desciption of your auto */ return "template auto 1 (3 objs)"; }
    if (calibrate) {
        /* Initialize robots starting position "https://path.jerryio.com/" and/or add extra movements to line up robots 
        starting position **IF MOVING DURING CALIBRATION DO BEFORE FIELD CONTROLLER PLUG IN** */
        chassis.set_coordinates(55, 23.5, 90);
    
        /* Example of turning before auto is ran */
        chassis.turn_max_voltage = 6; 
        chassis.turn_to_angle(45);

        return "";
    }
    
    /* We now run the auto */ 
    chassis.drive_distance(10);
    chassis.drive_distance(-10);

    return "";
}
std::string template_auto_other_variation(bool calibrate, bool get_name) {
    if (get_name) { return "template auto 2 (4 objs)"; }
    
    // Mirror template_auto() from the x-axis
    chassis.mirror_all_auton_y_pos();
    
    if (calibrate) {
        // Coordinates will be set to (55, -23.5) as y_pos is mirrored
        template_auto(calibrate, one, get_name);
        return "";
    }
    
    // Run auto, make sure to pass in one as var.
    template_auto(calibrate, one, get_name);

    return "";
}


std::string blue_left_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) { return "blue left winpoint"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}
std::string blue_left_sawp(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "blue left sawp"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}
std::string blue_left_elim(bool calibrate, auto_variation var, bool get_name) {   
    if (get_name) { return "blue left elim"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}
std::string blue_right_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) { return "blue right winpoint"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}
std::string blue_right_sawp(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "blue right sawp"; }

    if (calibrate) {
        chassis.set_coordinates(48.143, 16.475, 0);
        return "";
    }

    assembly.matchloader.set(true);
    assembly.jumbler.set(true);
    chassis.turn_to_point(46.628, 45.161);
    chassis.drive_to_point(46.628, 45.161);

    chassis.turn_to_point(57.5, 45.161);
    assembly.matchloader.set(false);
    assembly.jumbler.set(false);
    assembly.intake_motors.spin(fwd, 12, volt);
    wait(250,msec);
    chassis.drive_to_point(57.5, 45.161);
    chassis.turn_to_point(25.0, 45.161, {.angle_offset = 180});
    wait(600, msec);
    

    chassis.turn_to_point(25.0, 45.161, {.angle_offset = 180});
    chassis.drive_to_point(25.0, 45.161);

    assembly.jumbler.set(true);
    assembly.pto_piston.set(PTO_OUTTAKE_STATE);

    wait(100, msec);

    assembly.left_back_motor->spin(fwd, -12, volt);
    assembly.right_back_motor->spin(fwd, -12, volt);
    assembly.intake_motors.spin(fwd, 12, volt);


    /*
    wait(2000, msec);

    assembly.matchloader.set(true);
    
    assembly.matchloader.set(true);
    assembly.jumbler.set(false);
    chassis.turn_to_point(39.45, 46.3);
    chassis.drive_to_point(39.45, 46.3);
    chassis.turn_to_point(22.377, 27.546);
    chassis.drive_to_point(22.377, 27.546);
    assembly.matchloader.set(false);
    wait(1000, msec);

    chassis.turn_to_point(22.377, -20.968);
    assembly.matchloader.set(true);
    chassis.drive_to_point(22.377, -20.968);
    assembly.matchloader.set(false);
    wait(500, msec);
    chassis.turn_to_point(14.39, -14.8 ,{.angle_offset = 180});
    chassis.drive_to_point(14.39, -14.8);
    assembly.jumbler.set(true);
    assembly.goalControl.set(false);
    assembly.pto_piston.set(true);
    
    wait(1000, msec);
    
    

    chassis.turn_to_point(48.169, -47.338);
    chassis.drive_to_point(48.169, -47.338);
    assembly.jumbler.set(false);
    chassis.turn_to_point(59.416, -47.338);
    chassis.drive_to_point(59.416, -47.338);

    chassis.turn_to_point(28.416, -47.338 ,{.angle_offset = 180});
    chassis.drive_to_point(28.416, -47.338);
    assembly.jumbler.set(true);
    assembly.goalControl.set(true);
    assembly.pto_piston.set(true);
    
    wait(1000, msec);
    
    */

    


    return "";
}

std::string blue_right_elim(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) { return "blue right elim"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}

std::string red_left_winpoint(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "red left winpoint"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }
    
    return "";
}
std::string red_left_sawp(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "red left sawp"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}
std::string red_left_elim(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "red left elim"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);
        
        return "";
    }
    
    return "";
}
std::string red_right_winpoint(bool calibrate, auto_variation var, bool get_name) { 
    if (get_name) { return "red right winpoint"; }
    if (calibrate) {
        chassis.set_coordinates(-47.777, 0, 270);
        return "";
    }
        assembly.matchloader.set(true);
        // assembly.intake_motors.stop(vex::brakeType::brake);
        assembly.intake_motors.spin(fwd, 12, volt);
        chassis.drive_to_point(-30.856, 0);
        chassis.turn_to_point(-57.856, 0);
        wait(100, msec);
        chassis.turn_to_point(-104, 17);
        chassis.turn_to_point(104, 17);
        chassis.turn_to_point(-104, 17);
        chassis.turn_to_point(104, 17);
        chassis.turn_to_point(-57.856, 0);
        chassis.drive_to_point(-57.856, 0);
        chassis.turn_to_point(-62.111, 0);
        chassis.drive_to_point(-62.111, 0);
        chassis.turn_to_point(-47.777, 0);
        chassis.drive_to_point(-47.777, 0);
        chassis.reset_axis(front_sensor, left_wall, 5);
        chassis.reset_axis(left_sensor, bottom_wall, 5);
        chassis.turn_to_point(-24.036, -23.221);
        chassis.drive_to_point(-24.036, -23.221);
        chassis.turn_to_point(-10.598, -11.351);
        chassis.drive_to_point(-10.598, -11.351);
        chassis.turn_to_point(-48.001, -47.186);
        chassis.drive_to_point(-48.001, -47.186);
        chassis.turn_to_point(-62.111, -47.41);
        chassis.drive_to_point(-62.111, -47.41);
        chassis.turn_to_point(-48.001, -47.186);
        chassis.drive_to_point(-48.001, -47.186);
        chassis.turn_to_point(-24.036, -60);
        chassis.drive_to_point(-24.036, -60);
        chassis.turn_to_point(0, -60);
        chassis.drive_to_point(0, -60);
        chassis.turn_to_point(24.036, -60);
        chassis.drive_to_point(24.036, -60);
        chassis.turn_to_point(35.316, -47.41);
        chassis.drive_to_point(35.316, -47.41);
        chassis.turn_to_point(27.477, -47.41);
        chassis.drive_to_point(27.477, -47.41);
        chassis.turn_to_point(59.504, -47.634);
        chassis.drive_to_point(59.504, -47.634);
        chassis.turn_to_point(27.477, -47.41);
        chassis.drive_to_point(27.477, -47.41);
        chassis.turn_to_point(45.842, 0);
        chassis.drive_to_point(45.842, 0);
        chassis.turn_to_point(58.16, 0);
        chassis.drive_to_point(58.16, 0);
        chassis.turn_to_point(61.968, 0);
        chassis.drive_to_point(61.968, 0);
        chassis.turn_to_point(45.842, 0);
        chassis.drive_to_point(45.842, 0);
        chassis.turn_to_point(23.445, -23.445);
        chassis.drive_to_point(23.445, -23.445);
        chassis.turn_to_point(12.023, -11.575);
        chassis.drive_to_point(12.023, -11.575);
        chassis.turn_to_point(22.325, 2.087);
        chassis.drive_to_point(22.325, 2.087);
        chassis.turn_to_point(23.221, 19.557);
        chassis.drive_to_point(23.221, 19.557);
        chassis.turn_to_point(37.555, 47.105);
        chassis.drive_to_point(37.555, 47.105);
        chassis.turn_to_point(29.268, 47.105);
        chassis.drive_to_point(29.268, 47.105);
        chassis.turn_to_point(57.265, 46.657);
        chassis.drive_to_point(57.265, 46.657);
        chassis.turn_to_point(24.117, 60.096);
        chassis.drive_to_point(24.117, 60.096);
        chassis.turn_to_point(-24.26, 60.096);
        chassis.drive_to_point(-24.26, 60.096);
        chassis.turn_to_point(-44.866, 47.105);
        chassis.drive_to_point(-44.866, 47.105);
        chassis.turn_to_point(-30.755, 47.105);
        chassis.drive_to_point(-30.755, 47.105);
        chassis.turn_to_point(-59.2, 47.105);
        chassis.drive_to_point(-59.2, 47.105);
        chassis.turn_to_point(-30.755, 47.105);
        chassis.drive_to_point(-30.755, 47.105);
        chassis.turn_to_point(-62.335, 19.781);
        chassis.drive_to_point(-62.335, 19.781);
        chassis.turn_to_point(-62.335, 0.968);
        chassis.drive_to_point(-62.335, 0.968);
        chassis.turn_to_point(27.158, -27.867);
        chassis.drive_to_point(27.158, -27.867);

    return "";
}
std::string red_right_sawp(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) { return "red right sawp"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);
        
        return "";
    }

    return "";
}
std::string red_right_elim(bool calibrate, auto_variation var, bool get_name) {   
    if (get_name) { return "red right elim"; }
    if (calibrate) {
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    return "";
}

std::string skills(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) { return "skills"; }
    if (calibrate) {
        chassis.set_coordinates(-121.354, 0, 0);
        return "";
    }
        

    return "";
}