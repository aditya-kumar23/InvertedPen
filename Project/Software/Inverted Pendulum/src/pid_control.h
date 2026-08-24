#ifndef _PID_CONTROL_
#define _PID_CONTROL_
#include <PID_v1.h>

double pid_set_point, pid_input, pid_output;

PID myPID(&pid_input, &pid_output, &pid_set_point, 50, 10, 0, DIRECT); //PID::PID(double* Input, double* Output, double* Setpoint, double Kp, double Ki, double Kd, int ControllerDirection)


void pid_setup(){
    myPID.SetMode(AUTOMATIC);
    myPID.SetOutputLimits(-1000.0,1000.0);
}

double pid_control(double proportionality_constant, double set_point, double input){
    pid_set_point = set_point;
    pid_input = input;
    myPID.Compute();    
    return pid_output;
}

#endif