#ifndef INVERSEKINEMATICS_H
#define INVERSEKINEMATICS_H

#include "modelerview.h"
#include "modelerapp.h"
#include "modelerdraw.h"
#include "customdraw.h"
#include <FL/gl.h>
#include "mujocoPerson.h"
#include "modelerglobals.h"
#include <cmath>
#include <Eigen/Dense>

using Eigen::MatrixXd;
using Eigen::VectorXd;

CONST double STEPSIZE = 500;
CONST double ZEROTHRESHOLD = 1e-4;
//CONST double STEPDEGREE = 0.1;
CONST int	 MAXITERATIONS = 1000;


void inverseDynamics(VectorXd des, VectorXd source, VectorXd& jointAngle, MatrixXd jointAngleConstraints, MujocoPerson * person);
void calculateJacobian(MatrixXd& jacob, VectorXd des, VectorXd jointAngle, MatrixXd jointAngleConstraints, MujocoPerson * person);
void projectionOntoConstraints(VectorXd & jointAngle, MatrixXd jointAngleConstraints, int test);
void getIKDestinationPosition(Vector3d chestPosition, VectorXd& destination);
void getjointsAngle(VectorXd & jointsAngle);
void setJointsAngle(VectorXd jointAngle);
void eigenToGL(GLfloat* matrix, MatrixXd eigenMatrix);
void gltoEigen(GLfloat* matrix, MatrixXd& eigenMatrix);
MatrixXd eigenScaled(double xscale, double yscale, double zscale);
MatrixXd eigenTranslated(double xtrans, double ytrans, double ztrans);
MatrixXd eigenRotated(double degree, double rx, double ry, double rz);
#endif