#pragma once

#include "vex.h"

using namespace vex;

class Assembly {
public:
    Assembly(
        mik::motor_group intake_motors,
        mik::piston matchloader,
        mik::piston goal_control,
        mik::piston descorer,
        mik::piston jumbler,
        mik::piston pto_piston,
        mik::motor* left_back_motor,
        mik::motor* right_back_motor
    );

    void init();
    void control();

    void handleIntake();
    void handleOuttake();
    void handleDescorer();
    void pto_control();

    bool pto_in_outtake = false;
    bool pto_piston_switching = false;
    vex::timer ptoEngageTimer;
    bool hammer = true;
    bool isDescorerUp = false;
    vex::timer cooldownTimer;
    vex::timer cooldownTimerM;

    mik::motor_group intake_motors;
    mik::piston matchloader;
    mik::piston goal_control;
    mik::piston descorer;
    mik::piston jumbler;
    mik::piston pto_piston;
    mik::motor* left_back_motor;
    mik::motor* right_back_motor;
};
