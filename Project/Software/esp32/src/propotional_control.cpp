#include "propotional_control.h"

propotional_control::propotional_control(){}

double propotional_control::control(double proportionality_constant, double input, double set_point)
{
    return proportionality_constant*(input - set_point);
}