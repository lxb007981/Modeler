#include <windows.h>
#include <Fl/gl.h>
#include <gl/glu.h>

#include "camera.h"

#pragma warning(push)
#pragma warning(disable : 4244)

#ifndef M_PI
#define M_PI 3.141592653589793238462643383279502
#endif 

const float kMouseRotationSensitivity		= 1.0f/90.0f;
const float kMouseTranslationXSensitivity	= 0.03f;
const float kMouseTranslationYSensitivity	= 0.03f;
const float kMouseZoomSensitivity			= 0.08f;
const float kTwistSensitivity				= 0.03f;
void MakeDiagonal(Mat4f &m, float k)
{
	register int i,j;

	for (i=0; i<4; i++)
		for (j=0; j<4; j++)
			m[i][j] = (i==j) ? k : 0.0f;
}

void MakeHScale(Mat4f &m, const Vec3f &s)	
{
	MakeDiagonal(m,1.0f);
	m[0][0] = s[0]; m[1][1] = s[1];	m[2][2] = s[2];
}

void MakeHTrans(Mat4f &m, const Vec3f &s)
{
	MakeDiagonal(m,1.0f);
	m[0][3] = s[0]; m[1][3] = s[1]; m[2][3] = s[2];
}

void MakeHRotX(Mat4f &m, float theta)
{
	MakeDiagonal(m,1.0f);
	float cosTheta = cos(theta);
	float sinTheta = sin(theta);
	m[1][1] = cosTheta;
	m[1][2] = -sinTheta;
	m[2][1] = sinTheta;
	m[2][2] = cosTheta;
}

void MakeHRotY(Mat4f &m, float theta)
{
	MakeDiagonal(m,1.0f);
	float cosTheta = cos(theta);
	float sinTheta = sin(theta);
	m[0][0] = cosTheta;
	m[2][0] = -sinTheta;
	m[0][2] = sinTheta;
	m[2][2] = cosTheta;
}

void MakeHRotZ(Mat4f &m, float theta)
{
	MakeDiagonal(m,1.0f);
	float cosTheta = cos(theta);
	float sinTheta = sin(theta);
	m[0][0] = cosTheta;
	m[0][1] = -sinTheta;
	m[1][0] = sinTheta;
	m[1][1] = cosTheta;
}


void Camera::calculateViewingTransformParameters() 
{
	Mat4f dollyXform;
	Mat4f azimXform;
	Mat4f elevXform;
	Mat4f twistXform;
	Mat4f originXform;

	Vec3f upVector;

	MakeHTrans(dollyXform, Vec3f(0,0,mDolly));
	MakeHRotY(azimXform, mAzimuth);
	MakeHRotX(elevXform, mElevation);
	MakeDiagonal(twistXform, 1.0f);
	MakeHTrans(originXform, mLookAt);
	
	mPosition = Vec3f(0,0,0);
	// grouped for (mat4 * vec3) ops instead of (mat4 * mat4) ops
	mPosition = originXform * (azimXform * (elevXform * (dollyXform * mPosition)));
	float twist = getTwist();
	float xVecInEyeCoord = cos(twist), yVecInEyeCoord = sin(twist);
	float norm = sqrt(xVecInEyeCoord * xVecInEyeCoord + yVecInEyeCoord * yVecInEyeCoord);
	xVecInEyeCoord = xVecInEyeCoord / norm; yVecInEyeCoord = yVecInEyeCoord / norm;

	if ( fmod((double)mElevation, 2.0*M_PI) < 3*M_PI/2 && fmod((double)mElevation, 2.0*M_PI) > M_PI/2 )
		//mUpVector= Vec3f(0,-1,0);
		mUpVector = Vec3f(yVecInEyeCoord, -xVecInEyeCoord, 0);
	else
		//mUpVector= Vec3f(0,1,0);
		mUpVector = Vec3f(yVecInEyeCoord, xVecInEyeCoord, 0);

	mDirtyTransform = false;
}

Camera::Camera() 
{
	mElevation = mAzimuth = mTwist = 0.0f;
	mDolly = -20.0f;
	mElevation = 0.2f;
	mAzimuth = (float)M_PI;

	mLookAt = Vec3f( 0, 0, 0 );
	mCurrentMouseAction = kActionNone;

	calculateViewingTransformParameters();
}

void Camera::clickMouse( MouseAction_t action, int x, int y )
{
	mCurrentMouseAction = action;
	mLastMousePosition[0] = x;
	mLastMousePosition[1] = y;
}

void Camera::dragMouse( int x, int y )
{
	Vec3f mouseDelta   = Vec3f(x,y,0.0f) - mLastMousePosition;
	mLastMousePosition = Vec3f(x,y,0.0f);

	switch(mCurrentMouseAction)
	{
	case kActionTranslate:
		{
			calculateViewingTransformParameters();

			double xTrack =  -mouseDelta[0] * kMouseTranslationXSensitivity;
			double yTrack =  mouseDelta[1] * kMouseTranslationYSensitivity;

			Vec3f transXAxis = mUpVector ^ (mPosition - mLookAt);
			transXAxis /= sqrt((transXAxis*transXAxis));
			Vec3f transYAxis = (mPosition - mLookAt) ^ transXAxis;
			transYAxis /= sqrt((transYAxis*transYAxis));

			setLookAt(getLookAt() + transXAxis*xTrack + transYAxis*yTrack);
			
			break;
		}
	case kActionRotate:
		{
			float dAzimuth		=   -mouseDelta[0] * kMouseRotationSensitivity;
			float dElevation	=   mouseDelta[1] * kMouseRotationSensitivity;
			
			setAzimuth(getAzimuth() + dAzimuth);
			setElevation(getElevation() + dElevation);
			
			break;
		}
	case kActionZoom:
		{
			float dDolly = -mouseDelta[1] * kMouseZoomSensitivity;
			setDolly(getDolly() + dDolly);
			break;
		}
	case kActionTwist:
		// Implemented using Camera::adjustTwist(int dy)
		break;
	default:
		break;
	}

}
void Camera::adjustTwist(int dy) {
	mCurrentMouseAction = kActionTwist;
	float dTwist = dy * kTwistSensitivity;
	setTwist(getTwist() + dTwist);
	mCurrentMouseAction = kActionNone;
}
void Camera::releaseMouse( int x, int y )
{
	mCurrentMouseAction = kActionNone;
}


void Camera::applyViewingTransform() {
	if( mDirtyTransform )
		calculateViewingTransformParameters();

	// Place the camera at mPosition, aim the camera at
	// mLookAt, and twist the camera such that mUpVector is up
	lookAt(	mPosition[0], mPosition[1], mPosition[2],
				mLookAt[0],   mLookAt[1],   mLookAt[2],
				mUpVector[0], mUpVector[1], mUpVector[2]);
}

void Camera::lookAt(Vec3f eye, Vec3f at, Vec3f up)
{
	Vec3f forward = eye - at;
	forward.normalize();                 // make unit length
	// compute the left vector    up.cross(forward)
	Vec3f left{ up[1] * forward[2] - up[2] * forward[1], -up[0] * forward[2] + up[2] * forward[0], up[0] * forward[1] - up[1] * forward[0] }; // cross product
	left.normalize();
	// recompute the orthonormal up vector    forward.cross(left)
	Vec3f u{ forward[1] * left[2] - forward[2] * left[1], -forward[0] * left[2] + forward[2] * left[0], forward[0] * left[1] - forward[1] * left[0] };    // cross product
	double rotMat[16] = { left[0],u[0],forward[0],0,left[1],u[1],forward[1],0,left[2],u[2],forward[2],0,0,0,0,1 };
	glMultMatrixd(rotMat);
	glTranslated(-eye[0], -eye[1], -eye[2]);
}
void Camera::lookAt(GLdouble eyex,
	GLdouble eyey,
	GLdouble eyez,
	GLdouble centerx,
	GLdouble centery,
	GLdouble centerz,
	GLdouble upx,
	GLdouble upy,
	GLdouble upz)
{
	Vec3f eye{ (float)eyex,(float)eyey,(float)eyez };
	Vec3f at{ (float)centerx,(float)centery,(float)centerz };
	Vec3f up{ (float)upx,(float)upy,(float)upz };
	lookAt(eye, at, up);
}
void Camera::frameAll(float scale)
{
	int choice = (int)(scale * 10);
	switch (choice)
	{
	case 1:
		mElevation = 6.13874006;
		mAzimuth = 6.37492418;
		mDolly = -4.08000278;
		mPosition = Vec3f(-0.306897670, -0.795739949, -4.00097942);
		mLookAt = Vec3f(0.0629799366, -0.208450198, 0.0195560250);
		break;
	case 4:
		mElevation = 6.23874044;
		mAzimuth = 12.6749353;
		mDolly = -15.1199980;
		mPosition = Vec3f(-1.51373708, -1.21181870, -15.0033112);
		mLookAt = Vec3f(0.122920901, -0.540033579, 0.0128257861);
		break;
	case 8:
		mElevation = 6.23874044;
		mAzimuth = 12.6749353;
		mDolly = -30.8799858;
		mPosition = Vec3f(-3.21692634, -2.48147535, -30.6298656);
		mLookAt = Vec3f(0.125664935, -1.10947037, 0.0380019210);
		break;
	case 12:
		mElevation = 6.23874044;
		mAzimuth = 12.6749353;
		mDolly = -46.4000626;
		mPosition = Vec3f(-4.47719669, -3.62059188, -46.0689621);
		mLookAt = Vec3f(0.545358658, -1.55902624, 0.0123701598);
		break;
	default:
		break;
	}
	mDirtyTransform = true;
}

#pragma warning(pop)