#include "vex.h"

using namespace vex;

Assembly::Assembly(
    mik::motor_group intake_motors,
    mik::piston matchloader,
    mik::piston goalControl,
    mik::piston descorer,
    mik::piston jumbler,
    mik::piston pto_piston,
    mik::motor* left_back_motor,
    mik::motor* right_back_motor
) :
    intake_motors(intake_motors),
    matchloader(matchloader),
    goalControl(goalControl),
    descorer(descorer),
    jumbler(jumbler),
    pto_piston(pto_piston),
    left_back_motor(left_back_motor),
    right_back_motor(right_back_motor)
{};

void Assembly::init() {
    intake_motors.setVelocity(100, percent);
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
    } else if (!Controller.ButtonL1.pressing() && !Controller.ButtonL2.pressing()) {
        // Only stop if outtake buttons aren't controlling the intake
        intake_motors.stop();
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
        goalControl.set(hammer);
        cooldownTimerM.reset();
    }
}

// When PTO is engaged, back motors + intake spin for outtake
void Assembly::pto_control() {
    // PTO logic is handled in a separate session
}
