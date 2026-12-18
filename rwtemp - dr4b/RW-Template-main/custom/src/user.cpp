#include "vex.h"
#include "motor-control.h"
#include "../custom/include/subsystems.h"
#include "../custom/include/autonomous.h"
#include <cstdio>
#include <cstdlib>
#include <string>

// template<typename T>
// auto to_string(T to_convert) -> std::string {
//   std::ostringstream converter;
//   converter << to_convert;
//   return converter.str();
// }

// Modify autonomous, driver, or pre-auton code below
int auton_selected = 8;

void runPreAutonomous() {
    // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  
  // Calibrate inertial sensor
  inertial_sensor.calibrate();
  lift.setPosition(0, degrees);

  // Wait for the Inertial Sensor to calibrate
  // while (inertial_sensor.isCalibrating()) {
  //   wait(10, msec);
  // }
  controller_1.rumble(".");

  double current_heading = inertial_sensor.heading();
  
  // odom tracking
  resetChassis();
  if(using_horizontal_tracker && using_vertical_tracker) {
    thread odom = thread(trackXYOdomWheel);
  } else if (using_horizontal_tracker) {
    thread odom = thread(trackXOdomWheel);
  } else if (using_vertical_tracker) {
    thread odom = thread(trackYOdomWheel);
  } else {
    thread odom = thread(trackNoOdomWheel);
  }
  
}

void runAutonomous() {
  stopChassis(brake);
  resetOdom();
  
  switch(auton_selected) {
    case 1:
      testauto();
      break;
    case 2:
      closeallianceauto();
      break;  
    case 3:
      closemidauto();
      break;
    case 4:
      closedoubleauto();
      break; 
    case 5:
      farallianceauto();
      break;
    case 6:
      farmidauto();
      break;
    case 7:
      fardoubleauto();
      break;
    case 8:
      skillsmacro();
      break;
    case 9:
      skillsauto();
      break;
    case 10:
      farnoneauto();
      break;
    case 11:
      odomtest();
      break;
  }
}

// controller_1 input variables (snake_case)
int ch1, ch2, ch3, ch4;
bool l1, l2, r1, r2;
bool button_a, button_b, button_x, button_y;
bool button_up_arrow, button_down_arrow, button_left_arrow, button_right_arrow;


void autonswitch(){
  double screenx = Brain.Screen.xPosition();
  double screeny = Brain.Screen.yPosition();
  if (screenx>2 && screenx<92 && screeny>90 && screeny<160){
    auton_selected-=1;
  }
  else if (screenx>97 && screenx<187 && screeny>90 && screeny<160){
    auton_selected+=1;
  }
  screenx=0;
  screeny=0;
}


void printautos(){
  controller_1.Screen.setCursor(1,1);
  controller_1.Screen.print("Auton: %d - ",auton_selected);
  switch(auton_selected) {
    case 1:
      controller_1.Screen.print("test auto        ");
      break;
    case 2:
      controller_1.Screen.print("close alliance auto            ");
      break;  
    case 3:
      controller_1.Screen.print("close mid auto          ");
      break;
    case 4:
      controller_1.Screen.print("close double auto         ");
      break; 
    case 5:
      controller_1.Screen.print("far alliance auto             ");
      break;
    case 6:
      controller_1.Screen.print("far mid auto               ");
      break;
    case 7:
      controller_1.Screen.print("far double auto                  ");
      break;
    case 8:
      controller_1.Screen.print("skills macro                     ");
      break;
    case 9:
      controller_1.Screen.print("skills auto          ");
      break;
    case 10:
      controller_1.Screen.print("far none auto          ");
      break;
    case 11:
      controller_1.Screen.print("odom debug          ");
      break;
    default:
      controller_1.Screen.print("                     ");
      break;
  }
}



bool autonrunning = false;
bool disabledriver = false;


bool armresetting = false;

void resetarm(){
  lift.spinToPosition(0,degrees,false);
  armresetting = true;
}

void flipmacro(){
  disabledriver = true;
  flipMovement(0.048, 0.35, -1, 90.0, 180.0, 2.0, 0, 11.0, -1);
  disabledriver = false;
}

bool clawreverse = false;

void clawtoggle(){
  clawreverse = !(clawreverse);
}

void runDriver() {
  runPreAutonomous();
  resetChassis();
  std::string xposstr;
  std::string yposstr;
  stopChassis(coast);
  heading_correction = false;

  
  double drivesens = 1.0;
  double turnsens = 0.85;

  double leftcompute;
  double rightcompute;
  double xcompute;
  double ycompute;
  
  claw.setStopping(brake);
  lift.setStopping(brake);

  roller.setPosition(0,degrees);

  claw.setBrake(vex::brakeType::coast);
      
  while (true) {
    

    if(left_chassis.temperature(celsius)>60){
      controller_1.rumble("-");
    }
    if(right_chassis.temperature(celsius)>60){
      controller_1.rumble("-");
    }

     
    Brain.Screen.printAt(2, 30, "x: %.2f", x_pos);
    Brain.Screen.printAt(2, 50, "y: %.2f", y_pos);
    Brain.Screen.printAt(2, 70, "heading: %.2f", normalizeTarget(getInertialHeading()));
    // //Brain.Screen.printAt(2+90+5+90+15, 100, "Auton: %d       ", auton_selected );
    //printautos();
    
    //Brain.Screen.print(std::to_string(x_pos));
    //Brain.Screen.print(to_string(x_pos));
    // Brain.Screen.released(autonswitch);
    

    ch1 = controller_1.Axis1.value();
    ch2 = controller_1.Axis2.value();
    ch3 = controller_1.Axis3.value();
    ch4 = controller_1.Axis4.value();

    // true/false for controller button presses
    r1 = controller_1.ButtonR1.pressing();
    r2 = controller_1.ButtonR2.pressing();
    l1 = controller_1.ButtonL1.pressing(); 
    l2 = controller_1.ButtonL2.pressing(); 
    button_b = controller_1.ButtonB.pressing();
    button_a = controller_1.ButtonA.pressing();
    button_y = controller_1.ButtonY.pressing();
    button_x = controller_1.ButtonX.pressing();
    button_up_arrow = controller_1.ButtonUp.pressing();
    button_down_arrow = controller_1.ButtonDown.pressing();
    button_left_arrow = controller_1.ButtonLeft.pressing();
    button_right_arrow = controller_1.ButtonRight.pressing();

    controller_1.ButtonUp.pressed(resetarm);
    controller_1.ButtonX.pressed(flipmacro);
    
    // leftcompute = (ch3/abs(ch3)) * std::max(abs(ch3),5);
    // rightcompute = (ch2/abs(ch2)) * std::max(abs(ch2),5);

    // if (disabledriver == false){
    //   driveChassis((leftcompute)*0.125, (rightcompute)*0.125);
    // }
    
    ycompute = ch3*drivesens;
    xcompute = ch1*turnsens;

    if (disabledriver == false){
      driveChassis((ycompute+xcompute)*0.125, (ycompute-xcompute)*0.125);
    }

    
    if(button_right_arrow){
      auton_selected++;
      controller_1.rumble(".");
      printautos();
      wait(100,msec);
    }
    else if(button_left_arrow){
      auton_selected--;
      controller_1.rumble(".");
      printautos();
      wait(100,msec);
    }

    if(button_down_arrow){
      resetOdom();
    }
    else if(button_b){
      printodom();
    }
    else if(button_down_arrow && button_b){
      runAutonomous();
    }

    if (l1 && !armresetting){
      lift.spin(forward,200,rpm);
    }
    else if (l2 && !armresetting){
      lift.spin(reverse,200,rpm);
      clawreverse = false;
    }
    else if ( (l1 || l2) && armresetting){
      armresetting = false;
    }
    else if (armresetting){

    }
    else{
      lift.stop();
    }

    if(r1){
      clawreverse = false;
      claw.spin(forward,100,percent);
    }
    else if(clawreverse || abs(roller.velocity(percent))>5 ){
      claw.spin(reverse,100,percent);
    }
    else{
      claw.stop();
    }

    toggleLoop(r2, button_y, false);
    
    
  }
}

