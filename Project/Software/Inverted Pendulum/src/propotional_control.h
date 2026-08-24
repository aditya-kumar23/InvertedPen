#ifndef _PROPOTIONAL_CONTROL_
#define _PROPOTIONAL_CONTROL_

class propotional_control{
public:
    propotional_control();
    double control(double proportionality_constant, double input, double set_point);
};

#endif