/*
#include "modelerview.h"
#include "modelerapp.h"
#include "modelerdraw.h"
#include "customdraw.h"
#include <FL/gl.h>
#include "mujocoPerson.h"
#include "modelerglobals.h"
#include <cmath>
#include <Eigen/Dense>
*/
#include "inverseKinematics.h"

/*
Gary is lasy and does not want to bother with optimization technique.
Here implements the iterative method, which uses the inverse of Jacobian to step through
all the joint angles towards the goal. This is much better than discretizing 
the angle space into three and then searching over the grid of parameters, which CK
in class said we could be using.
For referencing see slides www.cs.cmu.edu/~15464-s13/lectures/lecture6/IK.pdf

de = J*dtheta:  des.size = (des.size X theta.size) X theta.size 
dtheta = J^{-1} * de. J^{-1} with size theta.size X des.size
But not invertible, so do a pseudo inverse in the form
(J^{T}J)^{-1}J^{T} de = dtheta
Now the pseudo inverse is of shape theta.size X des.size

Input Param:
		des: a vector containing the desired effectuator position in the world model
		source: a vector containing the current effectuator position in the world model
		jointAngle: calculation results of this function, namely the updated jointAngle position will be stored in this array
		jointAngleConstraints: a 3xjointAngle.shape matrix. with Min, Max and smallest update for each row
		person: a pointer to MujocoPerson. So the function could use the simulator to calculate jacobian numerically.
*/
void inverseDynamics(VectorXd des, VectorXd source, VectorXd & jointAngle, MatrixXd jointAngleConstraints, MujocoPerson* person) {
	
	// initialize matrix
	MatrixXd jacobian(des.size(), jointAngle.size());
	MatrixXd psInverse(jointAngle.size(), des.size());
	
	int iters = 0;
	//double distanceToLast = 1e4;

	// calculate the distance towards target and the discrete de
	double distanceToLocation = (des - source).norm();
	VectorXd deltaMovement = (des - source) / distanceToLocation;
	//VectorXd lastIterateJointAngle = jointAngle; // beware of the matrix copying here


	//&& distanceToLast > ZEROTHRESHOLD) {
	if (distanceToLocation>ZEROTHRESHOLD && iters++ < MAXITERATIONS){ 
		//printf("running the inverse kinematics \n");
		calculateJacobian(jacobian, source, jointAngle, jointAngleConstraints, person);
		psInverse = jacobian.transpose(); //This one does not work because effectuator barely moves (jacobian.transpose() * jacobian).inverse()* jacobian.transpose();

		//GLfloat temp[31*12];
		//GLfloat tempp[31 * 12];
		//eigenToGL(temp, jacobian);
		//eigenToGL(tempp, psInverse);
		jointAngle += STEPSIZE * psInverse*deltaMovement;
		projectionOntoConstraints(jointAngle, jointAngleConstraints, 0);
		
		//distanceToLast = (lastIterateJointAngle - jointAngle).norm();
		//lastIterateJointAngle = jointAngle;
	}
	
}

/* Given the user's input from XLEFTFISTPOS_INVRESE_KINEMATICS to ZRIGHTFOOTPOS_INVERSE_KINEMATICS
 calculate world model position of X, Y, Z of desired joints
 Params:
	chestPosition: a vector of X,Y,Z position of chest
	destination: the reference of a length 12-vector, where the user wants the left hand, right hand, left foot, right foot
				 to be in the world coordinate system is stored into this vector 
*/
void getIKDestinationPosition(Vector3d chestPosition, VectorXd & destination) {
	
	double armLength = VAL(SCALE) * (2 * 5 * 0.5);
	double legLength = VAL(SCALE) * (2 * 1.625 * 4 * 1.1 * 0.5);
	
	int counter;
	for (int i = XLEFTELBOWPOS_INVERSE_KINEMATICS; i <= ZRIGHTFOOTPOS_INVERSE_KINEMATICS; i++) {
		counter = i - XLEFTELBOWPOS_INVERSE_KINEMATICS;
		float val = VAL(i);
		if (i <= ZRIGHTELBOWPOS_INVERSE_KINEMATICS) {
			destination(counter) = VAL(i)*armLength + chestPosition(counter % 3);
		}
		else {
			destination(counter) = VAL(i) * legLength + chestPosition(counter % 3);
		}
		
	}
	
}
/* Numerically calculate the jacobian matrix at the current position
Loop through all Degrees of Freedom. For each one, modify by the minimal changable size and check the effectuator movement.
Input Params:
	jacob: result matrix where jacobian is stored. size #effectuator x #DOF
	source: current position of effectuator
	jointAngle: current value of the variables that we seek to change
	jointAngleConstraints: used to extract the minimum value variable can change, because of the slider
	person: pointer to mujoco person, to access the simulator
*/
void calculateJacobian(MatrixXd & jacob, VectorXd source, VectorXd jointAngle, MatrixXd jointAngleConstraints, MujocoPerson* person) {
	// calculate delta variable according the the scale
	// jacob.cols is the number of variables, jacob.rows is the number of effectuator
	
	VectorXd delta_source;
	delta_source.resize(source.size());
	VectorXd deltaJointAngle = jointAngle;
	double delta;
	for (int i = 0; i < jacob.cols(); i++) {
		delta = jointAngleConstraints(2, i);// (jointAngleConstraints(1, i) - jointAngleConstraints(0, i)) / 1000;
		//deltaJointAngle(i) = delta + jointAngle(i);
		ModelerApplication::Instance()->SetControlValue(XSHOULDERROTATE + i, delta+jointAngle(i));
		person -> simulateWorldEffectorPosFromSource(delta_source);
		for (int j = 0; j < jacob.rows(); j++) {
			//double dels = delta_source(j);
			//double sour = source(j);
			//double del = delta;
			//double gradient = (delta_source(j) - source(j)) / delta;
			jacob(j, i) = (delta_source(j)-source(j)) / delta;
		}
		ModelerApplication::Instance()->SetControlValue(XSHOULDERROTATE + i, jointAngle(i));
	}
	
}

/* joint Angle constraint is a jointAngle.size x 2 matrix, which contains the min
and the maximum of the value of joints Angles.
*/
void projectionOntoConstraints(VectorXd & jointAngle, MatrixXd jointAngleConstraints, int test) {
	
	if (test) {
		return;
	}
	for (int i = 0; i < jointAngle.size(); i++) {
		if (jointAngle(i) < jointAngleConstraints(0, i)) { jointAngle(i) = jointAngleConstraints(0, i); }
		if (jointAngle(i) > jointAngleConstraints(1, i)) { jointAngle(i) = jointAngleConstraints(1, i); }
		// modular to the smallest unit
		jointAngle(i) = jointAngle(i) - fmod(jointAngle(i), jointAngleConstraints(2, i));
	}
	
}

/*
Set the actual world joint Angle in the control slidebar
*/
void setJointsAngle(VectorXd jointAngle)
{
	for (int i = 0; i < jointAngle.size(); i++) {
		double value = jointAngle(i);
		ModelerApplication::Instance()->SetControlValue(XSHOULDERROTATE + i, jointAngle(i));
	}
}

/*
Get the actual world joint Angle from the control slidebar
*/
void getjointsAngle(VectorXd& jointAngle)
{
	for (int i = 0; i < jointAngle.size(); i++) {
		jointAngle(i) = ModelerApplication::Instance()->GetControlValue(XSHOULDERROTATE + i);
	}
}

// OPENGL matrix is column majored. Assume eigenMatrix has the same shape with glmatrix
void eigenToGL(GLfloat* matrix, MatrixXd eigenMatrix) {

	int row = eigenMatrix.rows();
	int col = eigenMatrix.cols();
	for (int i = 0; i < col; i++) {
		for (int j = 0; j < row; j++) {
			matrix[i * row + j] = eigenMatrix(j, i);
		}
	}

}
void gltoEigen(GLfloat* matrix, MatrixXd& eigenMatrix) {

	int row = eigenMatrix.rows();
	int col = eigenMatrix.cols();
	for (int i = 0; i < col; i++) {
		for (int j = 0; j < row; j++) {
			eigenMatrix(j, i) = matrix[i * row + j];
		}
	}
}

MatrixXd eigenScaled(double xscale, double yscale, double zscale) {
	MatrixXd trans(4,4);
	trans << xscale, 0, 0, 0,
		0, yscale, 0, 0,
		0, 0, zscale, 0,
		0, 0, 0, 1;
	return trans;
};
MatrixXd eigenTranslated(double xtrans, double ytrans, double ztrans) {
	MatrixXd trans(4, 4);
	trans << 1, 0, 0, xtrans,
		0, 1, 0, ytrans,
		0, 0, 1, ztrans,
		0, 0, 0, 1;
	return trans;
};
/* According to OpenGL, rx/ry/rz=1.0 indicates rotating around that axis. */
MatrixXd eigenRotated(double degree, double rx, double ry, double rz) {
	MatrixXd trans(4, 4);
	double rad = degree / 180 * M_PI;
	double cosval = cos(rad);
	double sinval = sin(rad);
	if (rx > 1 - ZEROTHRESHOLD) {
		trans << 1, 0, 0, 0,
			0, cosval, -sinval, 0,
			0, sinval, cosval, 0,
			0, 0, 0, 1;
	}
	else if (ry > 1 - ZEROTHRESHOLD) {
		trans << cosval, 0, sinval, 0,
			0, 1, 0, 0,
			-sinval, 0, cosval, 0,
			0, 0, 0, 1;
	}else {
		trans << cosval, -sinval, 0, 0,
			sinval, cosval, 0, 0,
			0, 0, 1, 0,
			0, 0, 0, 1;
	}
	return trans;
};
