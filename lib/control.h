#ifndef CONTROL_H
#define CONTROL_H

#include <unistd.h>

extern bool stopFlag;

void controlMain();

void ControlInit();
void ControlMain();
void ControlExit();



extern double mortor_kp;
extern double mortor_ki;
extern double mortor_kd;

#endif