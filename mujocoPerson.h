#pragma once
#include <Eigen/Dense>
#include <stack>

using Eigen::MatrixXd;
using Eigen::VectorXd;
using Eigen::Vector3d;



// To make a SampleModel, we inherit off of ModelerView
class MujocoPerson : public ModelerView
{
public:
	MujocoPerson(int x, int y, int w, int h, char* label)
		: ModelerView(x, y, w, h, label) {
		currentFrame = 0;
		
		int IK_var_num = ZRIGHTFOOTPOS_INVERSE_KINEMATICS - XLEFTELBOWPOS_INVERSE_KINEMATICS + 1;
		sourcePosition.resize(IK_var_num);
		desPosition.resize(IK_var_num);
		int IK_joints_num = XRIGHTLOWERLEGROTATE - XSHOULDERROTATE + 1;
		jointsAngle.resize(IK_joints_num);
		jointsAngleConstraint.resize(3,IK_joints_num);
		jointsAngleConstraint << -25, -10, -10, -30, -75, -45, -95, -180, -90, -160, 0, -95, 0, -90, -160, -60, 0.7, -15, -5, -5, -45, -5, -5, -70, -150, -45, 0, -70, -45, -45, 0,
			25, 10, 10, 30, 75, 45, 180, 0, 90, 0, 60, 180, 180, 90, 0, 0, 0.4, 15, 5, 5, 10, 5, 5, 180, 45, 45, 160, 180, 150, 45, 160,
			1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0.1f, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1;
		
	}

	virtual void draw();
	int currentFrame;
	const double PI = 3.1415926535897932384626433832795;
	void Lsystem(int depth, float initRadius, float initLen, int spreadAngle);
	
	Vector3d chestPosition;
	VectorXd sourcePosition;
	VectorXd desPosition;
	VectorXd jointsAngle; // 3x #angles 3 being current value, min and max.
	MatrixXd jointsAngleConstraint; // 3x #angles 3 being current value min and max.

	stack<MatrixXd> matrixStack; // every time push or pop gl matrix, do the same for my own matrix stack
	//void MujocoPerson::simulateEffectorPosFromSource(VectorXd & destinationVector); // in the eye coordinate
	void MujocoPerson::simulateWorldEffectorPosFromSource(VectorXd& destinationVector); // in the world coordinate
};