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
  lift.spinFor(forward, 180, degrees, false);
    //wait(500, msec);
    driveTo(31,3000, true, 10.0);
    //driveTo(1.7,3000);
    lift.spin(reverse, 10, volt);
    wait(500, msec);
    //claw.set(false);
    lift.stop();
    wait(500, msec);
    claw.spin(reverse);

    flipMovement(0.048, 0.35, -1, 90.0, 180.0, 2.0, 0, 11.0, -1);
}

void closeallianceauto(){
  lift.setPosition(0, degrees);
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
  turnToAngle(90,2000,true);
  lift.spin(reverse);
  wait(500,msec);
  claw.spin(reverse);
  lift.stop();
  driveTo(6,2000,true,2);
  claw.spin(forward);
  lift.spinFor(forward,240,degrees,false);
  wait(500,msec);

  //score pin
  turnToAngle(-20,2000,true);
  driveTo(12,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  wait(250,msec);
  lift.spinFor(forward,260,degrees,false);

  //move to toggle
  driveTo(-12,1000,true);
  claw.stop();
  //turnToAngle(-90,1000,true,7);
  //driveTo(5,1000,false,8);
  turnToAngle(-45,800,false,8);
  driveTo(29,1000,false,8);
  turnToAngle(-135,1000,false,8);
  driveTo(5,500,true,5);
  roller.spinFor(forward,290,degrees,false);
  driveTo(12,800,true,3);
  driveTo(-6,800,true);








  // 3 pin
  // driveTo(-12,2000,true);
  // claw.stop();
  // turnToAngle(6,2000,true);
  // driveTo(16,2000,true,8);
  // claw.spin(forward);
  // driveTo(12,2000,true,2);
  // claw.stop();
  // lift.setVelocity(50,percent);
  // lift.spinFor(forward,240,degrees,true);
  // wait(300,msec);
  // turnToAngle(-140,2000,true);
  // driveTo(14,2000,true,7);
  // lift.setVelocity(70,percent);
  // lift.spin(reverse);
  // wait(500,msec);
  // lift.stop();
  // claw.spin(reverse);
  // driveTo(-7,2000,true);
  // claw.stop();
  // turnToAngle(-100,2000,true);
  // swingpower(7,8,-135,3000);
  



}

void closemidauto(){
  lift.setPosition(0, degrees);
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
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
  driveTo(12,2000,true,2);
  claw.stop();
  lift.spinFor(forward,240,degrees,false);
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
  lift.spinFor(forward,260,degrees,false);
  swing(135,1,1000,false,6);
  driveTo(20,1500,true,6);
  driveTo(5,500,true,5);
  roller.spinFor(forward,280,degrees,false);
  driveTo(12,800,true,3);
  driveTo(-6,800,true);
}


void closenoneauto(){
  lift.setPosition(0, degrees);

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
  // turnToAngle(90,2000,true);
  // lift.spin(reverse);
  // wait(500,msec);
  // claw.spin(forward);
  // lift.stop();
  // driveTo(10,2000,true,2);
  // claw.stop();
  // lift.spinFor(forward,240,degrees,false);

  // //score pin
  // turnToAngle(-42,2000,true);
  // driveTo(14,2000,true,7);
  // lift.spin(reverse);
  // wait(600,msec);
  // lift.stop();
  // claw.spin(reverse);
  // wait(250,msec);
  // lift.spinFor(forward,260,degrees,false);

  // //move to toggle
  // driveTo(-12,1000,true);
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
// still needs to be mirrored
void farallianceauto(){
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
  turnToAngle(-85,2000,true);
  lift.spin(reverse);
  wait(500,msec);
  claw.spin(forward);
  lift.stop();
  driveTo(10,2000,true,2);
  claw.stop();
  lift.spinFor(forward,240,degrees,false);

  turnToAngle(36,2000,true);
  driveTo(14,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  wait(250,msec);
  lift.spinFor(forward,260,degrees,false);
  driveTo(-12,1000,true);
  claw.stop();
  turnToAngle(-90,1000,true,7);
  driveTo(5,1000,false,8);
  swing(40,1,1000,false,8);
  driveTo(24,1000,false,8);
  swing(135,1,1000,false,8);
  driveTo(5,500,true,5);
  roller.spinFor(forward,240,degrees,false);
  driveTo(12,800,true,3);
  driveTo(-6,800,true);








  // 3 pin
  // driveTo(-12,2000,true);
  // claw.stop();
  // turnToAngle(6,2000,true);
  // driveTo(16,2000,true,8);
  // claw.spin(forward);
  // driveTo(12,2000,true,2);
  // claw.stop();
  // lift.setVelocity(50,percent);
  // lift.spinFor(forward,240,degrees,true);
  // wait(300,msec);
  // turnToAngle(-140,2000,true);
  // driveTo(14,2000,true,7);
  // lift.setVelocity(70,percent);
  // lift.spin(reverse);
  // wait(500,msec);
  // lift.stop();
  // claw.spin(reverse);
  // driveTo(-7,2000,true);
  // claw.stop();
  // turnToAngle(-100,2000,true);
  // swingpower(7,8,-135,3000);
  

}

void farmidauto(){
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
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
  lift.spinFor(forward,260,degrees,false);
  swing(135,1,1000,false,6);
  driveTo(20,1500,true,6);
  driveTo(5,500,true,5);
  roller.spinFor(forward,240,degrees,false);
  driveTo(12,800,true,3);
  driveTo(-6,800,true);
}

void awpauto(){
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  claw.setVelocity(100,percent);
  lift.setVelocity(70,percent);
  lift.setStopping(brake);
  claw.spinFor(reverse,300,msec);
  //lift.spinFor(forward,140,degrees);
  driveTo(12.5,2000,true,7);
  turnToAngle(137,2000,true);
  claw.spin(forward);
  // driveTo(8,2000,true,3);
  // swing(-90, 1, 3000,true);
  driveTo(16, 2500, true, 2);
  swing(-180,1,700,true);
  wait(500, msec);
  swing(135,-1,800,true);
  lift.spinFor(forward,260,degrees,false);
  driveTo(-3.5,2000,true,7); // 4
  claw.stop();
  turnToAngle(45, 2000);
  driveTo(8,2000,true,7);

  lift.spin(reverse);
  wait(700,msec);
  lift.stop();
  claw.spin(reverse);
  wait(100, msec);
  driveTo(-5,2000,true,7);
  claw.spin(forward);
  turnToAngle(-90, 2000);
  claw.stop();
  lift.spinFor(forward,260,degrees, false);
  driveTo(10, 2000);
  turnToAngle(-180,2000);
  driveTo(3,500,true,5);
  roller.setVelocity(90, percent);
  roller.spinFor(forward,320,degrees,false);
  driveTo(12,800,true,2);
  driveTo(-6,800,true);

  // driveTo(-8,2000,true);
  // claw.stop();
  // turnToAngle(45,2000,true);
  // driveTo(24,2000,true);
  // turnToAngle(0,2000,true);
  // claw.spin(forward);
  // driveTo(12,2000,true,2);
  // claw.stop();
  // lift.spinFor(forward,240,degrees,false);
  // turnToAngle(-130,2000,true);
  // driveTo(20,2000,true,6);
  // lift.spin(reverse);
  // wait(600,msec);
  // lift.stop();
  // claw.spin(reverse);
  // driveTo(-8,2000,true);
  // claw.stop();
  
  // turnToAngle(-180,2000,true);
  // driveTo(8,1000,false,6);
  // lift.spinFor(forward,260,degrees,false);
  // swing(135,1,1000,false,6);
  // driveTo(20,1500,true,6);
  // driveTo(5,500,true,5);
  // roller.spinFor(forward,240,degrees,false);
  // driveTo(12,800,true,3);
  // driveTo(-6,800,true);
}

void awpauto2(){
  
}




void skillsauto(){

  lift.setPosition(0, degrees);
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
  turnToAngle(90,2000,true);
  lift.spin(reverse);
  wait(500,msec);
  claw.spin(reverse);
  lift.stop();
  driveTo(6,2000,true,2);
  claw.spin(forward);
  lift.spinFor(forward,240,degrees,false);
  wait(500,msec);

  //score pin
  turnToAngle(-30,2000,true);
  driveTo(14,2000,true,7);
  lift.spin(reverse);
  wait(600,msec);
  lift.stop();
  claw.spin(reverse);
  wait(250,msec);
  lift.spinFor(forward,260,degrees,false);

  //move to toggle
  driveTo(-12,1000,true);
  claw.stop();
  turnToAngle(-90,1000,true,7);
  driveTo(5,2000,true,8);
  swing(-45,1,1000,true,8);
  driveTo(24,2000,true,8);
  swing(-135,1,1000,true,8);
  driveTo(5,500,true,5);
  roller.spinFor(forward,290,degrees,false);
  driveTo(12,800,true,3);

  //drive to loader
  driveTo(-28,800,true);
  lift.spin(reverse);
  turnToAngle(135,2000,true);
  lift.stop();
  driveTo(36,2000,true);
  turnToAngle(-30,2000,true);
  driveTo(28, 2000);
  turnToAngle(-135,2000,true);
  
  int liftrot=310;

  for (int i=0; i<3; i++){
    lift.setPosition(0,degrees);
    //grab pin
    driveTo(6,2000,true,8);
    claw.spin(forward);
    driveTo(6,1000,true,2);
    wait(750,msec);
    driveTo(-4,2000,true,6);

    //score pin
    lift.spinFor(forward,liftrot,degrees,false);
    driveTo(-5,2000,true,8);
    claw.stop();
    turnToAngle(-45,2000,true);
    driveTo(28,2000,true,8);
    lift.spin(reverse);
    wait(500,msec);
    lift.stop();
    claw.spin(reverse);
    driveTo(-8,2000,true,6);
    claw.stop();
    
    //drive back to loader
    lift.spinToPosition(-10,degrees,false);
    driveTo(-18,2000,true,8);
    turnToAngle(-135,2000,true);

    //increment lift dist
    liftrot+=90;
  }

  liftrot = 200;
  for(int i=0; i<4; i++){
    //grab pin
    driveTo(10,2000,true,8);
    claw.spin(forward);
    driveTo(8,2000,true,2);
    wait(750,msec);
    claw.stop();
    driveTo(-8,2000,true,6);

    //score pin
    lift.spinFor(forward,liftrot,degrees,false);
    driveTo(-10,2000,true,8);
    turnToAngle(15,2000,true);
    driveTo(22,2000,true,8);
    lift.spin(reverse);
    wait(500,msec);
    lift.stop();
    claw.spin(reverse);
    driveTo(-8,2000,true,6);
    claw.stop();
    
    //drive back to loader
    lift.spinToPosition(0,degrees,false);
    driveTo(-14,2000,true,8);
    turnToAngle(-135,2000,true);

    //increment lift dist
    liftrot+=90;
  }




}