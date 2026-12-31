//#include "subsystems.h"
#include "pid.h"
#include "vex.h"

vex::color targetColor;
double targetSpeed;


void toggleTask(){
    ToggleSensor.setLight(ledState::on);
    ToggleSensor.setLightPower(80, percent);
    while(targetColor != ToggleSensor.color()){
        //roller.spin(forward, targetSpeed, percent);
        roller.setVelocity(100,percent);
        roller.spinToPosition(roller.position(degrees)+360, degrees, true);
        wait(50,msec);
        //ToggleSensor.setLightPower(50, percent);
    }
    roller.stop();
    ToggleSensor.setLight(ledState::off);
    

}

void autoToggle(vex::color Target, double speed) {
    
    targetColor = Target;
    targetSpeed = speed;
    thread toggl = thread(toggleTask);
}

void toggleLoop(int togglestate){

    if(togglestate == 1){
      roller.spin(forward,100,percent);
    }
    else if(togglestate == 2){
      roller.spin(reverse, 100, percent);
    }
    else if(togglestate == 0){
      roller.stop();
    }
}

void clawLoop(int clawstate){
  if(clawstate == 1){
    //intaking
    claw.spin(forward,100,percent);
  }
  else if (clawstate == 2){
    //activating hold
    claw.spinToPosition(-55, degrees, false);
    clawstate = 3;
  }
  else if (clawstate == 3){
    claw.setStopping(hold);
    claw.stop();
  }
  else{
    claw.stop();
  }
}
