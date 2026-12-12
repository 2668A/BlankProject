#include <string>
#include <cmath>

// --- Global Variables (snake_case) ---
extern bool is_turning;

extern double x_pos, y_pos;
extern double correct_angle;

// --- Function Declarations (lowerCamelCase) ---
void driveChassis(double left_power, double right_power);

double getInertialHeading();
double normalizeTarget(double angle);

void turnToAngle(double turn_angle, double time_limit_msec, bool exit = true, double max_output = 12);
void driveTo(double distance_in, double time_limit_msec, bool exit = true, double max_output = 12);
void curveCircle(double result_angle_deg, double center_radius, double time_limit_msec, bool exit = true, double max_output = 12);
void swing(double swing_angle, double drive_direction, double time_limit_msec, bool exit = true, double max_output = 12);

void stopChassis(vex::brakeType type = vex::brake);
void resetChassis();
double getLeftRotationDegree();
double getRightRotationDegree();
void correctHeading();
void trackNoOdomWheel();
void trackXYOdomWheel();
void trackXOdomWheel();
void trackYOdomWheel();
void turnToPoint(double x, double y, int dir, double time_limit_msec);
void moveToPoint(double x, double y, int dir, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false);
void boomerang(double x, double y, int dir, double a, double dlead, double time_limit_msec, bool exit = true, double max_output = 12, bool overturn = false);
void flipMovement(float deltaSpeed, float startSpeedGain, int dir, float halfAng, float targetAng, float secondGain, float offsetAng, float MAXSPEED, int secondDir);
void resetOdom();
void resetOdomCustom(double x, double y);
void setPose(double x, double y, double heading);
void driveUntil(double distance, double timeout, vex::distance dsensor, bool exit = true, double maxvoltage = 12, double direction = 1.0);
void swingpower(double leftpower, double rightpower, double heading, double timeout);
void driveWhile(double motorpower, double distance, vex::distance dsensor);