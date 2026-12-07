#include "autonomous.h"
#include "globals.h"
#include "main.h"
#include "motion/chassis.h"
#include "motion/clawPivotController.h"
#include "pros/screen.hpp"
#include "selector.h"
#include <cstdint>

void ColourSorter() {
    if (selector::auton.team == "red" || selector::auton.team == "skills") {
        while (!isInColour(optical.get_hue(), 0, 36)) {
            toggleMech(true);
            pros::delay(25);
        }
        toggles.move(0);
    }
    else if (selector::auton.team == "blue") {
        while (!isInColour(optical.get_hue(), 110, 210)) {
            toggleMech(true);
            pros::delay(25);
        }
        toggles.move(0);
    }
}

//drivebase length = 15.75, drivebase width = 15, half length = 7.875, half width = 7.5
void Auto1() {
    chassis.MoveToPosition(-3, 5, 0,0.5);
    lift.move_relative(270, 100);
    chassis.MoveToPosition(2, -1, 45, 0.5);
    chassis.MoveToPosition(-2, -5, 45, 0.5, 0, 64);
    ColourSorter();
    chassis.GetOdometry().SetPosition(0, 0, chassis.GetOdometry().GetHeading() - 45);
    chassis.MoveToPosition(-10.25, 0, 0, 1);
    chassis.MoveToPosition(-10.25, 15, 15, 1.5);
    chassis.GetOdometry().SetPosition(chassis.GetOdometry().GetPosition().x(), chassis.GetOdometry().GetPosition().y(), 0);
    lift.move_relative(-270, 50);
    pros::delay(500);
    clamp.retract();
    chassis.MoveToPosition(-13.25, 4, 0, 0.5);
    chassis.MoveToPosition(-36.25, 0, 0, 2.75, 0.7);
    pros::Task taskCup {[&taskCup] {
        while (true) {
            if (clampDistance.get() <= distanceToClampCup) {
                clamp.set_value(true);
                taskCup.suspend();
            }
            pros::delay(20);
        }
    }};
    chassis.MoveToPosition(-35.25, 6, 0, 0.5);
    chassis.MoveToPosition(-35.25, 15, 0, 1.25, 0, 60);
    clamp.extend();
    lift.move_relative(450, 100);
    chassis.MoveToPosition(-20, 23, 90, 2, 0, 90);
    lift.move_relative(-360, 50);
    pros::delay(500);
    clamp.retract();
    pros::delay(250);
}

void Auto2() {
    //movr claw up
    lift.move_relative(180, 127);
    chassis.MoveToPosition(0, 0, 45, 2, 0, 100);
    //ColourSorter();
    chassis.MoveToPosition(1, -1, 45, 2, 0, 40);
    //MoveWhenToggled();
    chassis.MoveToPosition(0, 0, 45, 1, 0, 40);
    chassis.MoveToPosition(0, 0,270, 2, 0, 90);
    chassis.MoveToPosition(-13.5, 0, 270, 2, 0, 80);
    //drop sand score
    lift.move_relative(-180, 80);
    pros::delay(500);
    clamp.retract();
    pros::delay(1500);
    chassis.MoveToPosition(0, 0,270, 2, 0, 90);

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
        chassis.MoveToPosition(-12.25, 20, 180, 3, 0, 64);
        lift.move_relative(-360, 80);
        pros::delay(500);
        clamp.retract();
        pros::delay(250);
        lift.move_relative(-600 - 270 * i, 127);
        chassis.MoveToPosition(-12.25, 52, 90, 4);
    }
    chassis.MoveToPosition(-57, -3.2, -90, 4, -0.4);
    lift.move_relative(-720, 70);
}