#include "vex.h"

using namespace vex;

Assembly::Assembly(
    mik::motor_group intake_motors,
    mik::piston matchloader,
    mik::piston goal_control,
    mik::piston descorer,
    mik::piston jumbler,
    mik::piston pto_piston,
    mik::motor* left_back_motor,
    mik::motor* right_back_motor
) :
    intake_motors(intake_motors),
    matchloader(matchloader),
    goal_control(goal_control),
    descorer(descorer),
    jumbler(jumbler),
    pto_piston(pto_piston),
    left_back_motor(left_back_motor),
    right_back_motor(right_back_motor)
{};

void Assembly::init() {
    intake_motors.setStopping(vex::brakeType::brake);
}

void Assembly::control() {
    pto_control();
    handleIntake();
    handleOuttake();
    handleDescorer();
}

void Assembly::handleIntake() {
    // Toggle matchloader with 700ms cooldown
    if (Controller.ButtonRight.pressing() && cooldownTimer.time(msec) > 700) {
        isDescorerUp = !isDescorerUp;
        matchloader.set(isDescorerUp);
        cooldownTimer.reset();
    }

    // R1: intake forward + jumbler off
    if (Controller.ButtonR1.pressing()) {
        intake_motors.spin(fwd, 12, volt);
        jumbler.set(false);
    } else if (Controller.ButtonLeft.pressing()) {
        intake_motors.spin(vex::reverse, 12, volt);
    } else if (Controller.ButtonUp.pressing()) {
        intake_motors.spin(vex::reverse, 12, volt);
    } else if (!Controller.ButtonL1.pressing() && !Controller.ButtonL2.pressing()) {
        // Only stop if outtake buttons aren't controlling the intake
        intake_motors.stop(vex::brakeType::brake);
    }
}

void Assembly::handleOuttake() {
    if (Controller.ButtonL1.pressing()) {
        jumbler.set(true);
        descorer.set(false);
        intake_motors.spin(fwd, 12, volt);
    } else if (Controller.ButtonL2.pressing()) {
        jumbler.set(true);
        descorer.set(true);
        intake_motors.spin(fwd, 12, volt);
    }

    if (Controller.ButtonDown.pressing()) {
        jumbler.set(false);
    }
}

void Assembly::handleDescorer() {
    if (Controller.ButtonR2.pressing() && cooldownTimerM.time(msec) > 700) {
        hammer = !hammer;
        goal_control.set(hammer);
        cooldownTimerM.reset();
    }
}

void Assembly::pto_control() {
    static const int PTO_ENGAGE_DELAY_MS = 100;

    bool outtake_pressed = Controller.ButtonL1.pressing() || Controller.ButtonL2.pressing();

    if (outtake_pressed) {
        if (!pto_in_outtake && !pto_piston_switching) {
            pto_piston.set(PTO_OUTTAKE_STATE);
            ptoEngageTimer.reset();
            pto_piston_switching = true;
        }

        if (pto_piston_switching && ptoEngageTimer.time(msec) >= PTO_ENGAGE_DELAY_MS) {
            pto_in_outtake = true;
            pto_piston_switching = false;
        }

        if (pto_in_outtake) {
            int pto_voltage = Controller.ButtonL1.pressing() ? -12 : -8;
            left_back_motor->spin(fwd, pto_voltage, volt);
            right_back_motor->spin(fwd, pto_voltage, volt);
        }
    } else {
        if (pto_piston_switching) {
            pto_piston.set(!PTO_OUTTAKE_STATE);
            pto_piston_switching = false;
        }

        if (pto_in_outtake) {
            left_back_motor->stop(vex::brakeType::coast);
            right_back_motor->stop(vex::brakeType::coast);

            bool driving = fabs(Controller.Axis3.value()) > 5
                        || fabs(Controller.Axis1.value()) > 5;
            bool still_outtaking = Controller.ButtonR1.pressing()
                                || Controller.ButtonR2.pressing();
            if (driving && !still_outtaking) {
                pto_piston.set(!PTO_OUTTAKE_STATE);
                pto_in_outtake = false;
            }
        }
    }
}
