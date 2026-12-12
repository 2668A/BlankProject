#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>

#include "../include/autonomous.h"
#include "motor-control.h"

// IMPORTANT: Remember to add respective function declarations to custom/include/autonomous.h
// Call these functions from custom/include/user.cpp
// Format: returnType functionName() { code }

void exampleAuton() {
  //flipMovement(0.048, 0.25, -1, 90.0, 180.0, 1.8, 0, 6);
}

void exampleAuton2() {

}


void testauto(){
  lift.setPosition(0, degrees);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  lift.setStopping(brake);

  // resetOdomCustom(0,-14);
  // moveToPoint(-18,0,1,1500);

  resetOdomCustom(0, 14);
  lift.setPosition(0,degrees);
  claw.setVelocity(100,percent);
  claw.setBrake(vex::brakeType::hold);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  roller.spinFor(forward, 720, degrees, true);
  claw.spin(forward);
  wait(300,msec);
  lift.spinFor(forward,160,degrees,false);
  driveTo(-13,2000,true);
  claw.stop();
  turnToAngle(-90,1500);
  moveToPoint(-14,0,1,2000);
  lift.spinFor(reverse,500,msec);
  claw.spin(reverse);
  driveTo(-12,2000,true);
  lift.spin(reverse);
  claw.setStopping(hold);
  claw.stop();
  turnToPoint(-24,-26,1,1500);
  lift.stop();
  moveToPoint(-14,-16,1,1500,false);
  moveToPoint(-18,-20,1,1500,false);
  claw.spin(forward);
  claw.setStopping(brake);
  moveToPoint(-24,-26,1,1000,true,3);
  lift.spinToPosition(200,degrees,false);
  turnToPoint(-24,0,1,1500);
  claw.stop();



  //flipMovement(0.048, 0.35, -1, 90.0, 180.0, 2.0, 0, 11.0, -1);
}

void closeallianceauto(){
  // close side right facing 45 left, gets close neutral pin
  
  lift.setPosition(0, degrees);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);

  //get pin
  driveTo(-8,2000,true);
  claw.stop();
  turnToAngle(90,2000,true);
  lift.spin(reverse);
  wait(500,msec);
  claw.spin(forward);
  lift.stop();
  driveTo(10,2000,true,3.5);
  claw.spin(forward);
  lift.spinFor(forward,240,degrees,false);
  wait(500,msec);
  claw.stop();

  //score pin
  turnToAngle(-30,2000,true);
  driveTo(12,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  wait(250,msec);
  lift.spinToPosition(0,degrees,false);

  //move to toggle
  driveTo(-12,1000,true);
  claw.stop();
  turnToAngle(-90,1000,true,7);
  driveTo(2,1000,false);
  claw.setStopping(hold);
  claw.spin(reverse);
  turnToAngle(-40,800,true);
  claw.stop();
  driveTo(36,2000,true);
  turnToAngle(-135,1000,true);
  driveTo(5,500,true,3);
  roller.spinFor(forward,720,degrees,true);
  driveTo(-6,800,true);


}

void closemidauto(){
  //starts close right facing 45 right, gets far neutral pin
  roller.setVelocity(100,percent);
  lift.setPosition(0, degrees);
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);


  driveTo(-8,2000,true);
  claw.stop();
  turnToAngle(-45,2000,true);
  driveTo(24,2000,true);
  turnToAngle(0,2000,true);
  claw.spin(forward);
  driveTo(12,2000,true,3.5);
  claw.stop();
  lift.spinFor(forward,240,degrees,false);
  wait(500,msec);
  turnToAngle(130,2000,true);
  driveTo(20,2000,true,6);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-8,2000,true);
  claw.stop();
  
  turnToAngle(180,2000,true);
  driveTo(8,1000,false,6);
  lift.spinToPosition(0,degrees,false);
  swing(135,1,1000,false,6);
  driveTo(20,1500,false,6);
  driveTo(5,1000,true,3);
  roller.spinFor(forward,720,degrees,true);
  driveTo(-6,800,true);
}


void closenoneauto(){
  //starts close right facing 45 left, preload + roller
  lift.setPosition(0, degrees);
  roller.setVelocity(100,percent);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);

  //get pin
  driveTo(-8,2000,true);
  claw.stop();
 
  turnToAngle(135,1000,true,7);
  // driveTo(5,1000,false,8);
  // swing(-50,1,800,false,8);
  lift.spinFor(forward,260,degrees,false);
  driveTo(12,1000,false,8);
  swing(-135,1,1000,false,8);
  turnToAngle(-135, 100);
  driveTo(3,500,true,5);
  roller.setVelocity(90, percent);
  roller.spinFor(forward,320,degrees,false);
  driveTo(12,800,true,2);
  driveTo(-6,800,true);

}


void closedoubleauto(){
  lift.setPosition(0,degrees);
  claw.setVelocity(100,percent);
  claw.setBrake(vex::brakeType::hold);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  roller.spinFor(forward, 720, degrees, true);
  claw.spin(forward);
  wait(300,msec);
  driveTo(-11,2000,true);
  claw.stop();
  lift.spinFor(forward,100,degrees,false);
  turnToAngle(-90, 2000, true);
  driveTo(15,2000,true,7);
  lift.spin(reverse);
  wait(700,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-14,2000,true);
  claw.stop();

  lift.spinToPosition(0,degrees,false);
  turnToAngle(-135, 1000);
  claw.spin(forward);
  lift.spin(reverse);
  driveTo(15, 2000, true);
  lift.stop();
  driveTo(14, 2000, true, 3);
  wait(200,msec);

  //second pin score
  lift.spinFor(forward,200,degrees,false);
  claw.stop();
  turnToAngle(-5, 1000);
  driveTo(10, 2000, true);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  

  //third pin get
  driveTo(-8, 2000, true);
  claw.stop();
  lift.spinToPosition(0,degrees,false);
  turnToAngle(-55,1000);
  claw.spin(forward);
  lift.spin(reverse);
  driveTo(15, 2000, true);
  lift.stop();
  driveTo(14, 2000, true, 3);
  wait(500,msec);
  


  //third pin score
  lift.spinFor(forward,300,degrees,false);
  claw.stop();
  turnToAngle(92, 1000);

  driveTo(11, 2000, true);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-12,2000);
  lift.spinToPosition(0,degrees,false);
  wait(1000,msec);

}


// still needs to be mirrored
void farallianceauto(){
  //starts far left side facing 45 right, gets close neutral pin
  lift.setPosition(0, degrees);
  roller.setVelocity(100,percent);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);

  //get pin
  driveTo(-8,2000,true);
  claw.stop();
  turnToAngle(-90,2000,true);
  lift.spin(reverse);
  wait(500,msec);
  claw.spin(forward);
  lift.stop();
  driveTo(10,2000,true,3.5);
  claw.spin(forward);
  lift.spinFor(forward,240,degrees,false);
  wait(500,msec);
  claw.stop();

  //score pin
  turnToAngle(30,2000,true);
  driveTo(12,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  wait(250,msec);
  lift.spinToPosition(0,degrees,false);

  //move to toggle
  driveTo(-12,1000,true);
  claw.stop();
  turnToAngle(90,1000,true,7);
  driveTo(2,1000,false);
  claw.setStopping(hold);
  claw.spin(reverse);
  turnToAngle(40,800,true);
  claw.stop();
  driveTo(36,2000,true);
  turnToAngle(135,1000,true);
  driveTo(5,500,true,3);
  roller.spinFor(forward,720,degrees,true);
  driveTo(-6,800,true);
}

void farmidauto(){
  //starts far left side facing 45 left, gets far neutral pin
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  roller.setVelocity(100,percent);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);


  driveTo(-8,2000,true);
  claw.stop();
  turnToAngle(45,2000,true);
  driveTo(24,2000,true);
  turnToAngle(0,2000,true);
  claw.spin(forward);
  driveTo(12,2000,true,2);
  claw.stop();
  lift.spinFor(forward,240,degrees,false);
  turnToAngle(-130,2000,true);
  driveTo(20,2000,true,6);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-8,2000,true);
  claw.stop();
  
  turnToAngle(-180,2000,true);
  driveTo(8,1000,false,6);
  lift.spinToPosition(0,degrees,false);
  swing(135,1,1000,false,6);
  driveTo(20,1500,false,6);
  driveTo(5,500,true,3);
  roller.spinFor(forward,720,degrees,true);
  driveTo(-6,800,true);
}

void fardoubleauto(){
  lift.setPosition(0,degrees);
  claw.setVelocity(100,percent);
  claw.setBrake(vex::brakeType::hold);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  roller.spinFor(forward, 720, degrees, true);
  claw.spin(forward);
  wait(300,msec);
  driveTo(-11,2000,true);
  claw.stop();
  lift.spinFor(forward,160,degrees,false);
  turnToAngle(90, 2000, true);
  driveTo(15,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-14,2000,true);
  claw.stop();

  lift.spinToPosition(0,degrees,false);
  turnToAngle(136, 1000);
  claw.spin(forward);
  lift.spin(reverse);
  driveTo(17, 2000, true);
  lift.stop();
  driveTo(12, 2000, true, 3);

  //second pin score
  lift.spinFor(forward,200,degrees,false);
  claw.stop();
  turnToAngle(0, 1000);
  driveTo(11, 2000, true);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  

  //third pin get
  driveTo(-8, 2000, true);
  claw.stop();
  lift.spinToPosition(0,degrees,false);
  turnToAngle(52,1000);
  claw.spin(forward);
  lift.spin(reverse);
  driveTo(15, 2000, true);
  lift.stop();
  driveTo(10, 2000, true, 3);
  


  //third pin score
  lift.spinFor(forward,300,degrees,false);
  claw.stop();
  turnToAngle(-87, 1000);
  driveTo(10, 2000, true);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  driveTo(-12,2000);
  lift.spinToPosition(0,degrees,false);
  wait(1000,msec);
}

void farnoneauto(){
  //starts close right facing 45 left, preload + roller
  lift.setPosition(0, degrees);
  roller.setVelocity(100,percent);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);

  //get pin
  driveTo(-8,2000,true);
  claw.stop();
 
  turnToAngle(135,1000,true,7);
  // driveTo(5,1000,false,8);
  // swing(-50,1,800,false,8);
  driveTo(12,1000,false,8);
  swing(-135,1,1000,false,8);
  turnToAngle(135, 100);
  driveTo(3,500,true,5);
  claw.spin(reverse);
  roller.setVelocity(90, percent);
  roller.spinFor(forward,720,degrees,false);
  driveTo(12,800,true,2);
  driveTo(-6,800,true);

}

void skillsmacro(){
  lift.setPosition(0, degrees);
  //score preload
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  lift.spinFor(forward,140,degrees);
  driveTo(11,2000,true,7);
  lift.spin(reverse);
  wait(750,msec);
  lift.stop();
  claw.spin(reverse);

  //get pin
  driveTo(-4,2000,true);
  claw.stop();
  turnToAngle(-135,2000,true);
  
}




void skillsauto(){

  closedoubleauto();

  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  roller.setVelocity(100,percent);
  claw.stop();
  lift.stop();
  roller.stop();
  lift.spinToPosition(0,degrees);
  lift.spin(reverse);
  driveTo(-2,2000);
  turnToAngle(90,2000,true);
  driveTo(-11,2000);
  lift.stop();
  lift.setPosition(0,degrees);
  turnToAngle(0,2000);
  driveTo(6,1000);
  


  int liftrot=300;

  for (int i=0; i<3; i++){
    claw.spin(forward);
    if (i==0){
      driveTo(12,1000);
    }
    else{
      driveTo(6,1000);
    }
    wait(700,msec);
    driveTo(-6,2000);
    lift.spinToPosition(160,degrees,false);
    driveTo(-3,2000);
    claw.stop();
    turnToAngle(90,2000);
    lift.spinToPosition(liftrot,degrees,false);
    driveTo(27,2000,7);
    wait(750,msec);
    lift.spin(reverse);
    wait(500,msec);
    lift.stop();
    claw.spin(reverse);
    driveTo(-7,2000);
    claw.stop();
    lift.spinToPosition(0,degrees,false);
    driveTo(-20,2000);
    turnToAngle(0,2000);
    driveTo(4,2000);

    claw.stop();

    //increment lift dist
    liftrot+=90;
  }

  claw.spin(forward);
  driveTo(6,1000);
  driveTo(-6,2000);
  lift.spinToPosition(240,degrees,false);
  turnToAngle(130,2000);
  driveTo(70,4000,7);
  lift.spin(reverse);
  wait(700,msec);
  lift.stop();


  // liftrot = 200;
  // for(int i=0; i<4; i++){
  //   claw.spin(forward);
  //   driveTo(8,2000);
  //   wait(200,msec);
  //   claw.stop();
  //   driveTo(-4,1000);
  //   lift.spinToPosition(liftrot,degrees,false);
  //   flipMovement(0.048, 0.35, -1, 90.0, 180.0, 2.0, 0, 11.0, -1);
  //   driveTo(8,1500);
  //   lift.spin(reverse);
  //   wait(500,msec);
  //   lift.stop();
  //   claw.spin(reverse);
  //   driveTo(-4,1000);
  //   flipMovement(0.048, 0.35, -1, 90.0, 180.0, 2.0, 0, 11.0, -1);
  //   //increment lift dist
  //   liftrot+=90;
  // }




}

void printcoords(){
  controller_1.Screen.setCursor(1,1);
  controller_1.Screen.clearLine(1);
  controller_1.Screen.print(x_pos);
  controller_1.Screen.print(", ");
  controller_1.Screen.print(y_pos);
}

void printangle(){
  controller_1.Screen.setCursor(1,1);
  controller_1.Screen.clearLine(1);
  controller_1.Screen.print(inertial_sensor.heading(degrees));
  controller_1.Screen.print(" deg");
}

void printodom(){
  controller_1.Screen.setCursor(1,1);
  controller_1.Screen.clearLine(1);
  controller_1.Screen.print(x_pos);
  controller_1.Screen.print(", ");
  controller_1.Screen.print(y_pos);
  controller_1.Screen.print(", ");
  controller_1.Screen.print(inertial_sensor.heading(degrees));
  controller_1.Screen.print(" deg");
}

void odomtest(){
  lift.setPosition(0, degrees);
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  roller.setVelocity(100,percent);
  lift.setStopping(brake);

  resetOdomCustom(0,-24);
  printcoords();
  wait(800,msec);
  resetOdom();
  printcoords();
  wait(800,msec);
  driveTo(12,1500,true);
  printcoords();
  wait(800,msec); 
  turnToAngle(135,1500,true);
  printangle();
  wait(800,msec);
  moveToPoint(12,-24,1,1500);
  printcoords();
  wait(1500,msec);
  
}