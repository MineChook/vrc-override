#include "autonomous.h"
#include "globals.h"
#include "main.h"
#include "motion/chassis.h"
#include "motion/clawPivotController.h"
#include "pros/screen.hpp"
#include "selector.h"

//drivebase length = 15.75, drivebase width = 15, half length = 7.875, half width = 7.5
void Auto1() {
    chassis.MoveToPosition(-2, 2, 0, 1);
    lift.move_relative(270, 100);
    chassis.MoveToPosition(-2, 2, 45, 1);
    chassis.MoveToPosition(2, -1, 45, 0.5);
    if (selector::auton.team == "red" || selector::auton.team == "skills") {
        while (!isInColour(optical.get_hue(), 0, 35)) {
            toggleMech();
            pros::delay(25);
        }
    }
    else if (selector::auton.team == "blue") {
        while (!isInColour(optical.get_hue(), 160, 200)) {
            toggleMech();
            pros::delay(25);
        }
    }
    chassis.GetOdometry().SetPosition(0, 0, chassis.GetOdometry().GetHeading() - 45);
    chassis.MoveToPosition(-13.25, 0, 0, 1);
    chassis.MoveToPosition(-13.25, 9, 0, 1);
    lift.move_relative(-270, 50);
    pros::delay(500);
    clamp.retract();
    chassis.MoveToPosition(-13.25, 4, 0, 0.5);
    chassis.MoveToPosition(-37, 0, 0, 2.75, 0.7);
    pros::Task taskCup {[&taskCup] {
        while (true) {
            if (clampDistance.get() <= distanceToClampCup) {
                clamp.set_value(true);
                taskCup.suspend();
            }
            pros::delay(20);
        }
    }};
    chassis.MoveToPosition(-37, 6, 0, 0.5);
    chassis.MoveToPosition(-37, 12, 0, 1.75, 0, 60);
    clamp.extend();
    lift.move_relative(450, 100);
    chassis.MoveToPosition(-20, 18.5, 90, 2.5, 0, 90);
    lift.move_relative(-360, 50);
    pros::delay(500);
    clamp.retract();
    pros::delay(250);
}

void Auto2() {
    
}

void Skills() {
    Auto1();
    chassis.MoveToPosition(-32, 18.5, 45, 2);
    lift.move_relative(-90, 100);
    pros::Task taskCup {[&taskCup] {
        while (true) {
            if (clampDistance.get() <= distanceToClampCup) {
                clamp.set_value(true);
                taskCup.suspend();
            }
            pros::delay(20);
        }
    }};
    chassis.MoveToPosition(-24.5, 28.25, 45, 1);
    chassis.MoveToPosition(-15, 38, 45, 3, 0, 32);
    lift.move_relative(720, 100);
    pros::delay(250);
    chassis.MoveToPosition(-16.5, 38, 180, 0.75);
    chassis.MoveToPosition(-12.25, 22, 180, 1);
    lift.move_relative(-360, 50);
    pros::delay(500);
    clamp.retract();
    pros::delay(250);
    chassis.MoveToPosition(-12.25, 52, 180, 2);
    lift.move_relative(-360, 50);
    chassis.MoveToPosition(-12.25, 52, 90, 2);
    for (int i = 0; i < 2; i++) {
        chassis.MoveToPosition(3, 52, 90, 1.5, 0, 80);
        clamp.extend();
        pros::delay(100);
        lift.move_relative(960 + 270 * i, 127);
        chassis.MoveToPosition(-12.25, 52, 90, 1);
        chassis.MoveToPosition(-12.25, 52, 180,0.75);
        chassis.MoveToPosition(-12.25, 22, 180, 2, 0, 64);
        lift.move_relative(-360, 80);
        pros::delay(500);
        clamp.retract();
        pros::delay(250);
        lift.move_relative(-600 - 270 * i, 127);
        chassis.MoveToPosition(-12.25, 52, 90, 4);
    }

    chassis.MoveToPosition(3, 52, 90, 1.5);
    clamp.extend();
    pros::delay(100);
    lift.move_relative(720, 70);
    chassis.MoveToPosition(-57, -3.2, -90, 4, -0.4);
    lift.move_relative(-720, 70);
    pros::delay(1000);
    clamp.retract();
    chassis.MoveToPosition(-52, -3.2, 90, 2);
}