#include "vex.h"
#include <stdlib.h>

using namespace vex;
#define Normal_Speed 14 //in rpm
#define Tuning_Arm 32 
#define Tuning_Broom 52
#define Range 5
#define Distance_Threshold 15

enum {
S0_Check_For_Obstacles,
S1_Sweep,
S2_Move_Forward,
S3A_RedirectRight,
S3B_RedirectLeft
} typedef State;

enum {
Arm_joint,
Broom_joint
} typedef moving_joint;

enum {
    Resetting_Position,
    Going_Up,
    Going_Down,
    Sweeping,
    Finished
} typedef phases;

enum {
    Right,
    Left
} typedef direction_Type;

vex::brain       Brain;


motor Arm = motor(PORT2, true);
motor Broom = motor(PORT1, false);
motor Left_Wheel = motor(PORT3, false);
motor Right_Wheel = motor(PORT4, true);

//sensors
sonar Sonar = sonar(Brain.ThreeWirePort.A);
pot Arm_Potentiometer = pot(Brain.ThreeWirePort.H);
pot Broom_Potentiometer = pot(Brain.ThreeWirePort.E);
limit Limit_Switch = limit(Brain.ThreeWirePort.G);
bumper Left_Bump = bumper(Brain.ThreeWirePort.F);
bumper Right_Bump = bumper(Brain.ThreeWirePort.C);


//global variables
int CurrentAngle_Arm;
int TargetAngle_Arm;
int CurrentAngle_Broom;
int TargetAngle_Broom;
double Wheel_Diameter = 4;
double Wheel_Circumference = 3.14159 * Wheel_Diameter;
bool Obstacle_Found;
int Broom_rpm;
int Arm_rpm;
double MovingTime;
phases Phase_of_movement; //used for sweep function


//establishing functions
void move_forward(int speed, int distance);
void move_backward(int speed, int distance);
void Turn(direction_Type direction); //turning right or left
void get_current_arm_angle();
void get_current_broom_angle();
void move_arm(int desired_angle, int speed);
void move_broom(int desired_angle, int speed);
void waitUntil_TargetReached(moving_joint joint); //waits until arm or broom reaches its target angle
void Sweep(int amount_of_sweeps);
void Raise_Broom();
void check_sonar();
void printAngles(phases current_phase); //prints current angles of arm and broom to brain screen
void Reset_Broom_Position();
int GetRandomNumber(int max); //returns a random integer from 0 to the given max


int main() {

    timer Timer; //variable that is equal to the elapsed time in milliseconds
    State state = S0_Check_For_Obstacles;

    while(1) {
        switch(state) {

            case S0_Check_For_Obstacles: 
            Raise_Broom();
            //raises broom out of the way so the sonar can check for obstacles
            Timer.reset(); 
            //resets elapsed time to 0
            while(Timer.time(msec) < 2000) { 
                //checks sonar for 2 seconds 
                check_sonar();
                if(Obstacle_Found == true) {
                    state = S3A_RedirectRight;
                } else if(Obstacle_Found == false) {
                    state = S1_Sweep;
                }
            }
            break;


            case S1_Sweep:
            Sweep(2);
            //sweeps 2 times
            state = S2_Move_Forward;
            break;


            case S2_Move_Forward:
            Raise_Broom();
            check_sonar();
            if(Obstacle_Found == false) {
                move_forward(20,7); 
                /*moves at 20rpm for 7 inches.
                The time taken to move 7 inches is calculated
                as the variable MovingTime*/
                Timer.reset();
                while(Timer.time(msec) < MovingTime) {
                    check_sonar(); 
                    if(Obstacle_Found == false) {
                        state = S1_Sweep;
                    } else if(Obstacle_Found == true) {
                        Left_Wheel.stop(brake);
                        Right_Wheel.stop(brake);
                        state = S0_Check_For_Obstacles;
                        break;
                    }
                    if(Left_Bump.pressing() == 1) {
                        Left_Wheel.stop(brake);
                        Right_Wheel.stop(brake);
                        state = S3A_RedirectRight;
                        break;
                    } else if(Right_Bump.pressing() == 1) {
                        Left_Wheel.stop(brake);
                        Right_Wheel.stop(brake);
                        state = S3B_RedirectLeft;
                    }
                }
                Left_Wheel.stop();
                Right_Wheel.stop();
            } else if(Obstacle_Found == true) {
                state = S0_Check_For_Obstacles;
            }
            break;

            
            case S3A_RedirectRight: 
            move_backward(20,5);
            Turn(Right);
            MovingTime = GetRandomNumber(7000); 
            //Sets MovingTime to a random time up to 7000 milliseconds (7 sec)
            Timer.reset();
            while(Timer.time(msec) < MovingTime) { 
                if(Right_Bump.pressing() == 1) { 
                    /*if the right bump sensor is pressed, the robot will stop
                     and change to the turning left state*/
                    Left_Wheel.stop(brake);
                    Right_Wheel.stop(brake);
                    state = S3B_RedirectLeft;
                    break;
                }
            }
            if(Timer.time(msec) >= MovingTime) { 
                /*if the full amount of moving time went by, 
                then nothing was bumped into, changes to 
                state 0 to check if the new path is clear*/
                Left_Wheel.stop();
                Right_Wheel.stop();
                state = S0_Check_For_Obstacles;
            }
            break;


            case S3B_RedirectLeft:
            move_backward(20,5);
            Turn(Left);
            MovingTime = GetRandomNumber(7000);
            Timer.reset();
            while(Timer.time(msec) < MovingTime) {
                if(Left_Bump.pressing() == 1) {
                    Left_Wheel.stop(brake);
                    Right_Wheel.stop(brake);
                    state = S3A_RedirectRight;
                }
            }
            if(Timer.time(msec) >= MovingTime) {
                Left_Wheel.stop();
                Right_Wheel.stop();
                state = S0_Check_For_Obstacles;
            }
            
            default:
            state = S0_Check_For_Obstacles;
            break;
        }
    }
}


//functions
void get_current_arm_angle() {
    CurrentAngle_Arm = Arm_Potentiometer.angle(degrees) - Tuning_Arm; 
    // Tuning Number adjusts the angle to be zero at a set position
}

void get_current_broom_angle() {
    CurrentAngle_Broom = Broom_Potentiometer.angle(degrees) - Tuning_Broom; 
    // Tuning Number adjusts the angle to be zero at a set position
}

void move_arm(int desired_angle, int speed) {
    TargetAngle_Arm = desired_angle;
    Arm_rpm = speed;
    get_current_arm_angle();

    if(CurrentAngle_Arm < TargetAngle_Arm) { //forward is upward in this case
        Arm.spin(fwd,speed,rpm);

    } else if(CurrentAngle_Arm > TargetAngle_Arm) {
        Arm.spin(reverse,speed,rpm);
    }
}

void move_broom(int desired_angle, int speed) {
    TargetAngle_Broom = desired_angle;
    Broom_rpm = speed;
    get_current_broom_angle();

    if(CurrentAngle_Broom < TargetAngle_Broom) { 
        Broom.spin(fwd,speed,rpm);
    } else if(CurrentAngle_Broom > TargetAngle_Broom) {
        Broom.spin(reverse,speed,rpm);
    } 
}

void printAngles(phases current_phase) { 
    //prints angles of broom and arm as well as the current phase of sweeping movement
    //mainly used for testing and not necessary for the function of the robot
            Brain.Screen.setCursor(1,1);
            Brain.Screen.clearScreen();
            Brain.Screen.print("Arm Angle: ");
            Brain.Screen.print(CurrentAngle_Arm);
            Brain.Screen.newLine();
            Brain.Screen.print("Broom Angle: ");
            Brain.Screen.print(CurrentAngle_Broom);
            Brain.Screen.newLine();
            switch(current_phase) {
                case Resetting_Position:
                Brain.Screen.newLine();
                Brain.Screen.print("Resetting Position");
                break;

                case Going_Up:
                Brain.Screen.newLine();
                Brain.Screen.print("Going Up");
                break;

                case Going_Down:
                Brain.Screen.newLine();
                Brain.Screen.print("Going Down");
                break;

                case Sweeping:
                Brain.Screen.newLine();
                Brain.Screen.print("Sweeping");
                break;

                case Finished:
                Brain.Screen.newLine();
                Brain.Screen.print("Finished!");
            }
            this_thread::sleep_for(20);
}

void waitUntil_TargetReached(moving_joint joint) { 
    //waits until the target angle is reached and then stops the arm or broom
    if(joint == Arm_joint) {
        while(1)  {

            get_current_arm_angle();
            get_current_broom_angle();
            printAngles(Phase_of_movement);

            move_arm(TargetAngle_Arm,Arm_rpm);
            if(abs(CurrentAngle_Arm - TargetAngle_Arm) <= Range) {
                Arm.stop(hold);
                break;
            }

        }
    } else if(joint == Broom_joint) {
        while(1) {
                
            get_current_arm_angle();
            get_current_broom_angle();
            printAngles(Phase_of_movement);
            
            move_broom(TargetAngle_Broom,Broom_rpm);
            if(abs(CurrentAngle_Broom - TargetAngle_Broom) <= Range) {
                Broom.stop(hold);
                break;
            }
        }
    }
} 

void Sweep(int amount_of_sweeps) {
    for(int i = 0; i < amount_of_sweeps; i++) {
        this_thread::sleep_for(200);
        get_current_arm_angle();
        get_current_broom_angle();   
                        //Movement 1, bringing broom up
        Phase_of_movement = Going_Up;
        move_arm(50,70); /*1st number is target angle, 2nd number is rpm*/
        Broom.stop(hold);
        waitUntil_TargetReached(Arm_joint);
        move_broom(90,20);
        waitUntil_TargetReached(Broom_joint); 
                        //Movement 2, bringing broom down
        Phase_of_movement = Going_Down;
        move_arm(-12,70);
        waitUntil_TargetReached(Arm_joint);
        get_current_broom_angle();
                        //Movement 3, sweeping broom into dustpan
        Phase_of_movement = Sweeping;
        move_arm(35,50);
        move_broom(-10,30);
        while(1) {
            get_current_arm_angle();
            get_current_broom_angle();
            printAngles(Phase_of_movement);
            if(Limit_Switch.pressing() == 1) {
                Arm.stop(hold);
                Broom.stop(coast);
                Reset_Broom_Position();
                break;
            }
            if(abs(CurrentAngle_Arm - TargetAngle_Arm) <= Range) {
                Arm.stop(hold);
            }
        }   
    }
    printAngles(Finished);
}

void Raise_Broom() {
    //raises broom out of the way when sonar needs to check for objects
    get_current_arm_angle();
    get_current_broom_angle();
    Broom.stop(hold);
    move_arm(50,50);
    waitUntil_TargetReached(Arm_joint);
    move_broom(90,20);
    waitUntil_TargetReached(Broom_joint);
}

void move_forward(int speed, int distance_inches) {

    double converted_speed = (Wheel_Circumference * speed) / 60000; 
    //converts rpm to inches per millisecond
    MovingTime = distance_inches / converted_speed;

    Left_Wheel.spin(fwd,speed,rpm);
    Right_Wheel.spin(fwd,speed,rpm);
    /*the wheels must travel a certain distance based on the calculated MovingTime 
    but this function doesn't stop the wheels, they are instead stopped in the 
    int main() code because the sonar sensor needs to be constantly checking for 
    obstacles as the robot moves forward. */
}

void move_backward(int speed, int distance_inches) {

    double converted_speed = (Wheel_Circumference * speed) / 60000; 
    //converts rpm to inches per millisecond
    MovingTime = distance_inches / converted_speed;

    Left_Wheel.spin(reverse,speed,rpm);
    Right_Wheel.spin(reverse,speed,rpm);
    this_thread::sleep_for(MovingTime);
    Left_Wheel.stop();
    Right_Wheel.stop();
}

void Turn(direction_Type direction) {
    if(direction == Right) {
        Left_Wheel.spin(fwd,35,rpm);
        Right_Wheel.spin(reverse,35,rpm);
    } else if(direction == Left) {
        Left_Wheel.spin(reverse,35,rpm);
        Right_Wheel.spin(fwd,35,rpm);
    }
}

void check_sonar() {

    if(Sonar.distance(inches) > Distance_Threshold) {
        Obstacle_Found = false;
    } else if(Sonar.distance(inches) <= Distance_Threshold) {
        Obstacle_Found = true;
    }

}

void Reset_Broom_Position() { 
            Phase_of_movement = Resetting_Position;
            move_arm(45,40);
            waitUntil_TargetReached(Arm_joint);
            move_broom(0,10);
            waitUntil_TargetReached(Broom_joint);
}

int GetRandomNumber(int max) { // generates a random number between 0 and the given maximum
    
    int random_number = rand() % max;
    
    return random_number;
}

