//#pragma once

/* Prevents header files from being included multiple times*/
#ifndef PID_H // If header file is not defined
#define PID_H // Defines it

void drivePID(double targetInches, double kP, double kI, double kD);
void turnPID(double targetAngle, double kP, double kI, double kD);

#endif //ends define
