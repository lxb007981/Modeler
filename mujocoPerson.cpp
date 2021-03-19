// The sample model.  You should build a file
// very similar to this for when you make your model.
#include "modelerview.h"
#include "modelerapp.h"
#include "modelerdraw.h"
#include "customdraw.h"
#include <FL/gl.h>
#include "mujocoPerson.h"
#include "modelerglobals.h"
#include <cmath>



// We need to make a creator function, mostly because of
// nasty API stuff that we'd rather stay away from.
ModelerView* createSampleModel(int x, int y, int w, int h, char* label)
{
	return new MujocoPerson(x, y, w, h, label);
}

// We are going to override (is that the right word?) the draw()
// method of ModelerView to draw out SampleModel
void MujocoPerson::draw()
{
	// This call takes care of a lot of the nasty projection 
	// matrix stuff.  Unless you want to fudge directly with the 
	// projection matrix, don't bother with this ...
	bool isAnimating = ModelerApplication::Instance()->GetAnimating();
	if (isAnimating)
	{
		currentFrame = (currentFrame + 6) % 360;
	}
	ModelerView::draw();
	glClearColor(0.8f, 0.8f, 0.8f, 0.8f);
	glClear(GL_COLOR_BUFFER_BIT);
	// put the light source
	positionLightSource(VAL(XLIGHT), VAL(YLIGHT), VAL(ZLIGHT), VAL(LIGHTINTENSITY));

	// draw the floor
	setAmbientColor(.1f, .1f, .1f);
	setDiffuseColor(COLOR_RED);
	glPushMatrix();
		glTranslated(-5, -5, -5);
		//drawBox(10, 0.01f, 10);
	glPopMatrix();

	// draw the mujoco humanoid
	setAmbientColor(.1f, .1f, .1f);
	setDiffuseColor(COLOR_BROWN);
	glPushMatrix(); // The floor transformation matrix
		// Root from the core torso T1
		glScaled(VAL(SCALE), VAL(SCALE), VAL(SCALE)); // size of the figure, enlarge
		glTranslated(VAL(XCOREPOS), VAL(YCOREPOS), VAL(ZCOREPOS)); // Core torso position
		glRotated(VAL(XCOREROTATE), 1.0, 0.0, 0.0);
		glRotated(VAL(YCOREROTATE), 0.0, 1.0, 0.0);
		glRotated(VAL(ZCOREROTATE), 0.0, 0.0, 1.0);
		
		glPushMatrix(); // L2 the core torso transformation matrix
			// start to draw T1 torso -- chest
			double chestButR = 0.5;
			double chestWidth = 3 * chestButR;
			glRotated(90.0, 0.0, 1.0, 0.0); // T1 torsor is horizontal
			glTranslated(0,0,-chestWidth/2);// middle of chest in the center
			drawCappedCylinder(chestWidth, chestButR,chestButR);
		glPopMatrix(); // recover L2 the chest transformation matrix for current matrix transformation
		
		glPushMatrix(); // store L2 the chest transformation matrix onto matrix stack
			// start to draw T2 torsor -- shoulder
			double shoulderButR = 1.1*chestButR;
			double shoulderWidth = 4 * shoulderButR;
			if (isAnimating)
			{
				ModelerApplication::Instance()->SetControlValue(XSHOULDERROTATE, 15 * sin(currentFrame * PI / 180));
			}
			glRotated(VAL(YSHOULDERROTATE), 0.0, 1.0, 0.0); // allow shoulder to rotate slightly from the chest
			glRotated(VAL(XSHOULDERROTATE), 1.0, 0.0, 0.0);
			glRotated(VAL(ZSHOULDERROTATE), 0.0, 0.0, 1.0);
			glTranslated(0, chestButR+shoulderButR+0.2, 0); // position of middle shoulder
			
			glPushMatrix(); // push L3 the middle shoulder transformation matrix onto matrix stack
				glRotated(90.0, 0.0, 1.0, 0.0); // shoulder torsor is horizontal
				glTranslated(0, 0, -shoulderWidth/2);
				drawCappedCylinder(shoulderWidth, shoulderButR, shoulderButR);
			glPopMatrix(); // recover L3 the middle shoulder transformation matrix for current matrix transformation
		
			glPushMatrix(); // store L3 the shoulder transformation matrix onto matrix stack
				// start to draw H -- head
				double headR = chestButR * 1.5;
				double neckLength = chestWidth;
				glRotated(VAL(XHEADROTATE), 1.0, 0.0, 0.0); // forward backward rotation
				glRotated(VAL(YHEADROTATE), 0.0, 1.0, 0.0); // look left look right rotation 
				glRotated(VAL(ZHEADROTATE), 0.0, 0.0, 1.0); // left right lean rotation
				glTranslated(0, neckLength, 0); // this translation is the neck
				drawSphere(headR);
				if (VAL(METABALLON))
				{
					setDiffuseColor(COLOR_BLUE);
					glPushMatrix();
						glTranslated(-1.4, -3.5, 3);
						Vec3d vertex1{ 0,0,0 };
						Vec3d vertex2{ 1.5,2.598076211353316,0 };
						Vec3d vertex3{ 3,0,0 };
						double r1 = 1, r2 = 1, r3 = 1;
						if (isAnimating)
						{
							r1 = 1.5 * abs(sin(currentFrame * PI / 180));
							r2 = 1.5 * abs(sin(currentFrame * PI / 180 + PI / 6));
							r3 = 1 * abs(sin(currentFrame * PI / 180 + PI / 3));
						}
						marchingCube instance;
						instance.drawThreeMetaBalls(vertex1, r1, vertex2, r2, vertex3, r3);
					glPopMatrix();
					setDiffuseColor(COLOR_BROWN);
				}
				glPushMatrix();
					setDiffuseColor(COLOR_GREEN);
					glRotated(-90, 1, 0, 0);
					glTranslated(0, 0, headR);
					Lsystem(VAL(LSYSTEMDEPTH), VAL(LSYSTEMINITIALRADIUS), VAL(LSYSTEMINITIALLENGTH), VAL(LSYSTEMSPEADANGLE));
					setDiffuseColor(COLOR_BROWN);
				glPopMatrix();
			glPopMatrix(); // recover the middle shoulder transformation matrix onto current matrix transformation
		
			glPushMatrix(); // store the middle shoulder transformation matrix onto matrix stack
				// start to draw left upper arm
				double upperArm = 5* chestButR;
				double upperArmR = 0.5 * chestButR;
				glTranslated(-shoulderWidth / 2 - shoulderWidth / 5 - shoulderButR, 0, 0);
				if (isAnimating)
				{
					ModelerApplication::Instance()->SetControlValue(XLEFTARMROTATE, 40 * (-1) * sin(currentFrame * PI / 180) + 90);
				}
				glRotated(VAL(XLEFTARMROTATE), 1.0, 0.0, 0.0); // forward backward rotation
				glRotated(VAL(ZLEFTARMROTATE), 0.0, 0.0, 1.0);
				glRotated(VAL(YLEFTARMROTATE), 0.0, 1.0, 0.0); 
				glTranslated(0, 0, -shoulderButR*0.5);
				drawCappedCylinder(upperArm, upperArmR, upperArmR);

				// start to draw left lower arm
				glTranslated(0, 0, upperArm+upperArmR*1.5);
				double lowerArm = upperArm;
				double lowerArmR = 0.8 * upperArmR;
				glRotated(VAL(XLEFTLOWERARMROTATE), 1.0, 0.0, 0.0); // forward backward rotation
				//glRotated(VAL(ZLEFTLOWERARMROTATE), 0.0, 0.0, 1.0);
				glRotated(VAL(YLEFTLOWERARMROTATE), 0.0, 1.0, 0.0);
				drawCappedCylinder(lowerArm, lowerArmR, lowerArmR);
				glTranslated(0, 0, lowerArm + lowerArmR * 2);
				drawSphere(lowerArmR*2); // This is supposed to be a hand, feel free to change this.
			glPopMatrix();  // recover the middle shoulder transformation matrix
		
			glPushMatrix(); // push the middle shoulder transformation matrix onto matrx stack
				// start to draw right upper arm
				glTranslated(shoulderWidth / 2 + shoulderWidth / 5 + shoulderButR, 0, 0);
				if (isAnimating)
				{
					ModelerApplication::Instance()->SetControlValue(XRIGHTARMROTATE, 30 * (-1) * sin(currentFrame * PI / 180) + 90);
				}
				glRotated(VAL(XRIGHTARMROTATE), 1.0, 0.0, 0.0); // forward backward rotation
				glRotated(VAL(ZRIGHTARMROTATE), 0.0, 0.0, 1.0);
				glRotated(VAL(YRIGHTARMROTATE), 0.0, 1.0, 0.0);
				glTranslated(0, 0, -shoulderButR * 0.5);
				drawCappedCylinder(upperArm, upperArmR, upperArmR);

				// start to draw right lower arm
				glTranslated(0, 0, upperArm + upperArmR * 1.5);
				glRotated(VAL(XRIGHTLOWERARMROTATE), 1.0, 0.0, 0.0); // forward backward rotation
				//glRotated(VAL(ZRIGHTLOWERARMROTATE), 0.0, 0.0, 1.0);
				glRotated(VAL(YRIGHTLOWERARMROTATE), 0.0, 1.0, 0.0);
				drawCappedCylinder(lowerArm, lowerArmR, lowerArmR);
				glTranslated(0, 0, lowerArm + lowerArmR * 2);
				drawSphere(lowerArmR * 2); // This is supposed to be a hand, feel free to change this.
			glPopMatrix(); // recover the middle shoulder transformation onto current matrix transformation
		glPopMatrix(); // recover the chest transformation onto current matrix transformation
		
		// start to draw belly, no push pop required
		double bellyButR = chestButR;
		double bellyWidth = chestWidth;
		if (isAnimating)
		{
			ModelerApplication::Instance()->SetControlValue(XBELLYROTATE, 50 * sin(currentFrame * PI / 180));
		}

		glRotated(VAL(YBELLYROTATE), 0.0, 1.0, 0.0); // allow belly to rotate slightly from the chest
		glRotated(VAL(XBELLYROTATE), 1.0, 0.0, 0.0);
		glRotated(VAL(ZBELLYROTATE), 0.0, 0.0, 1.0);
		glTranslated(0, -bellyButR - chestButR - VAL(BELLYLENGTH)/2, 0); // position of middle belly
		
		if (VAL(TORUSON))
		{
			glPushMatrix();
			glRotated(90, 1, 0, 0);
			loadTextureImage("my_texture.bmp");
			drawTorus(6, 0.5, 20, 30);
			unbindTexture();
			glPopMatrix();
		}

		glPushMatrix(); // push the middle belly matrix to draw hip
			glRotated(90.0, 0.0, 1.0, 0.0); // belly torsor is horizontal
			glTranslated(0, 0, -bellyWidth / 2);
			drawCappedCylinder(bellyWidth, bellyButR, bellyButR);
		glPopMatrix(); // recover middle belly

		// continue to draw Hip
		double hipButR = 1.2*chestButR;
		double hipWidth = 3 * hipButR;
		glRotated(VAL(YHIPROTATE), 0.0, 1.0, 0.0); // allow hip to rotate slightly from the chest
		glRotated(VAL(XHIPROTATE), 1.0, 0.0, 0.0);
		glRotated(VAL(ZHIPROTATE), 0.0, 0.0, 1.0);
		glTranslated(0, -bellyButR - hipButR - VAL(BELLYLENGTH)/2, 0); // position of middle belly
	
		glPushMatrix(); // push the middle hip matrix
			glRotated(90.0, 0.0, 1.0, 0.0); // belly torsor is horizontal
			glTranslated(0, 0, -hipWidth / 2);
			drawCappedCylinder(hipWidth, hipButR, hipButR);
		glPopMatrix(); // recover the middle hip matrix
		
		glPushMatrix();// store middle hip matrix onto matrix stack
			// start to draw left upper leg
			double upperLeg = 1.25 * shoulderWidth;
			double upperLegR = hipButR*0.75;
			glTranslated(-hipWidth / 2, 0, 0);
			glRotated(VAL(XLEFTLEGROTATE), 1.0, 0.0, 0.0);
			glRotated(VAL(ZLEFTLEGROTATE), 0.0, 0.0, 1.0);
			glRotated(VAL(YLEFTLEGROTATE), 0.0, 1.0, 0.0);
			//glTranslated(0, 0, -shoulderButR * 0.5);
			drawCappedCylinder(upperLeg, upperLegR, upperLegR);

			// start to draw left lower leg
			glTranslated(0, 0, upperLeg + upperLegR * 1.5);
			double lowerLeg = 1.1* upperLeg;
			double lowerLegR = 0.8 * upperLegR;
			glRotated(VAL(XLEFTLOWERLEGROTATE), 1.0, 0.0, 0.0); // forward backward rotation
			//glRotated(VAL(ZLEFTLOWERLEGROTATE), 0.0, 0.0, 1.0);
			//glRotated(VAL(YLEFTLOWERLEGROTATE), 0.0, 1.0, 0.0);
			drawCappedCylinder(lowerLeg, lowerLegR, lowerLegR);
			glTranslated(0, 0, lowerLeg + lowerLegR * 2);
			// TODO // CHANGE THIS INTO A FOOT FOR BELL (COMPLEX SHAPE)
			drawSphere(lowerLegR * 1.5); // This is supposed to be a feet.
		glPopMatrix();  // recover the middle hip transformation matrix no need to push anything anymore 

		// start to draw right upper leg
		glTranslated(hipWidth / 2, 0, 0);
		glRotated(VAL(XRIGHTLEGROTATE), 1.0, 0.0, 0.0); // forward backward rotation
		glRotated(VAL(ZRIGHTLEGROTATE), 0.0, 0.0, 1.0);
		glRotated(VAL(YRIGHTLEGROTATE), 0.0, 1.0, 0.0);
		//glTranslated(0, 0, -shoulderButR * 0.5);
		drawCappedCylinder(upperLeg, upperLegR, upperLegR);

		// start to draw left lower leg
		glTranslated(0, 0, upperLeg + upperLegR * 1.5);
		glRotated(VAL(XRIGHTLOWERLEGROTATE), 1.0, 0.0, 0.0); // forward backward rotation
		//glRotated(VAL(ZRIGHTLOWERLEGROTATE), 0.0, 0.0, 1.0);
		//glRotated(VAL(YRIGHTLOWERLEGROTATE), 0.0, 1.0, 0.0);
		drawCappedCylinder(lowerLeg, lowerLegR, lowerLegR);
		glTranslated(0, 0, lowerLeg + lowerLegR * 2);
		// TODO // CHANGE THIS INTO A FOOT FOR BELL (COMPLEX SHAPE)
		drawSphere(lowerLegR * 1.5); // This is supposed to be a feet.
	glPopMatrix(); // recover the floor transformation matrix

}

void MujocoPerson::Lsystem(int depth, float initRadius, float initLen, int spreadAngle)
{
	if (depth == 0) {
		return;
	}
	glPushMatrix();
		drawCylinder(initLen, initRadius, initRadius);
		glTranslated(0,0,initLen);
		glPushMatrix();
			glRotated(-spreadAngle, 0, 1, 0);
			Lsystem(depth-1,initRadius, initLen, spreadAngle);
		glPopMatrix();
		glPushMatrix();
			glRotated(spreadAngle, 0, 1, 0);
			Lsystem(depth-1,initRadius, initLen, spreadAngle);
		glPopMatrix();
	glPopMatrix();
}

int main()
{
	// Initialize the controls
	// Constructor is ModelerControl(name, minimumvalue, maximumvalue, 
	// stepsize, defaultvalue)
	ModelerControl controls[NUMCONTROLS];
	
	controls[XLIGHT] = ModelerControl("Light X Position", -10.0f, 10.0f, 0.3f, 0);
	controls[YLIGHT] = ModelerControl("Light Y Position", 5.0f, 15.0f, 0.3f, 5.0f);
	controls[ZLIGHT] = ModelerControl("Light Z Position", -10.0f, 10.0f, 0.3f, 0);
	controls[LIGHTINTENSITY] = ModelerControl("Light Intensity", 0.0F, 1.0f, 0.1f, 0.5f);

	controls[XCOREPOS] = ModelerControl("X Position", -5, 5, 0.1f, 0);
	controls[YCOREPOS] = ModelerControl("Y Position", 0.0, 20.0, 1.0f, 0);
	controls[ZCOREPOS] = ModelerControl("Z Position", -5, 5, 0.1f, 0);
	controls[SCALE] = ModelerControl("SCALE of Person", 0.1, 1.3, 0.4, 0.1);
	controls[XCOREROTATE] = ModelerControl("Rotate Person around X Axis", -180, 180, 1, 0);
	controls[YCOREROTATE] = ModelerControl("Rotate Person around Y Axis", -180, 180, 1, 0);
	controls[ZCOREROTATE] = ModelerControl("Rotate Person around Z Axis", -180, 180, 1, 0);
	controls[XSHOULDERROTATE] = ModelerControl("Rotate Shoulder around X Axis", -25, 25, 1, 0);
	controls[YSHOULDERROTATE] = ModelerControl("Rotate Shoulder around Y Axis", -10, 10, 1, 0);
	controls[ZSHOULDERROTATE] = ModelerControl("Rotate Shoulder around Z Axis", -10, 10, 1, 0);
	controls[XHEADROTATE] = ModelerControl("Rotate Head around X Axis", -30, 30, 1, 0);
	controls[YHEADROTATE] = ModelerControl("Rotate Head around Y Axis", -75, 75, 1, 0);
	controls[ZHEADROTATE] = ModelerControl("Rotate Head around Z Axis", -45, 45, 1, 0);
	controls[XLEFTARMROTATE] = ModelerControl("Rotate left arm around X Axis", -95, 180, 1, 85);
	controls[YLEFTARMROTATE] = ModelerControl("Rotate left arm around Y Axis", -180, 0, 1, 0);
	controls[ZLEFTARMROTATE] = ModelerControl("Rotate left arm around Z Axis", -90, 90, 1, 0);
	controls[XLEFTLOWERARMROTATE] = ModelerControl("Rotate left lower arm around X Axis", -160, 0, 1, 0);
	controls[YLEFTLOWERARMROTATE] = ModelerControl("Rotate left lower arm around Y Axis", 0, 60, 1, 0);
	//controls[ZLEFTLOWERARMROTATE] = ModelerControl("Rotate left lower arm around Z Axis", -90, 90, 1, 0);

	controls[XRIGHTARMROTATE] = ModelerControl("Rotate right arm around X Axis", -95, 180, 1, 90);
	controls[YRIGHTARMROTATE] = ModelerControl("Rotate right arm around Y Axis", 0, 180, 1, 0);
	controls[ZRIGHTARMROTATE] = ModelerControl("Rotate right arm around Z Axis", -90, 90, 1, 0);
	controls[XRIGHTLOWERARMROTATE] = ModelerControl("Rotate right lower arm around X Axis", -160, 0, 1, 0);
	controls[YRIGHTLOWERARMROTATE] = ModelerControl("Rotate right lower arm around Y Axis", -60, 0, 1, 0);
	//controls[ZRIGHTLOWERARMROTATE] = ModelerControl("Rotate right lower arm around Z Axis", -90, 90, 1, 0);

	controls[BELLYLENGTH] = ModelerControl("Belly Length", 0.7, 0.4, 0.1f, 0.7);
	controls[XBELLYROTATE] = ModelerControl("Rotate BELLY around X Axis", -70, 70, 1, 0);
	controls[YBELLYROTATE] = ModelerControl("Rotate BELLY around Y Axis", -5, 5, 1, 0);
	controls[ZBELLYROTATE] = ModelerControl("Rotate BELLY around Z Axis", -5, 5, 1, 0);
	controls[XHIPROTATE] = ModelerControl("Rotate HIP around X Axis", -45, 10, 1, 0);
	controls[YHIPROTATE] = ModelerControl("Rotate HIP around Y Axis", -5, 5, 1, 0);
	controls[ZHIPROTATE] = ModelerControl("Rotate HIP around Z Axis", -5, 5, 1, 0);

	controls[XLEFTLEGROTATE] = ModelerControl("Rotate left leg around X Axis", -70, 180, 1, 85);
	controls[YLEFTLEGROTATE] = ModelerControl("Rotate left leg around Y Axis", -150, 45, 1, 0);
	controls[ZLEFTLEGROTATE] = ModelerControl("Rotate left leg around Z Axis", -45, 45, 1, 0);
	controls[XLEFTLOWERLEGROTATE] = ModelerControl("Rotate left lower leg around X Axis", 0, 160, 1, 0);
	//controls[YLEFTLOWERLEGROTATE] = ModelerControl("Rotate left lower leg around Y Axis", 0, 160, 1, 0);
	//controls[ZLEFTLOWERLEGROTATE] = ModelerControl("Rotate left lower leg around Z Axis", -60, 60, 1, 0);

	controls[XRIGHTLEGROTATE] = ModelerControl("Rotate right leg around X Axis", -70, 180, 1, 85);
	controls[YRIGHTLEGROTATE] = ModelerControl("Rotate right leg around Y Axis", -45, 150, 1, 0);
	controls[ZRIGHTLEGROTATE] = ModelerControl("Rotate right leg around Z Axis", -45, 45, 1, 0);
	controls[XRIGHTLOWERLEGROTATE] = ModelerControl("Rotate right lower leg around X Axis", 0, 160, 1, 0);
	//controls[YRIGHTLOWERLEGROTATE] = ModelerControl("Rotate right lower leg around Y Axis", 0, 160, 1, 0);
	//controls[ZRIGHTLOWERLEGROTATE] = ModelerControl("Rotate right lower leg around Z Axis", -60, 60, 1, 0);
	controls[LSYSTEMDEPTH] = ModelerControl("L-system depth", 1, 6, 1, 1);
	controls[LSYSTEMINITIALRADIUS] = ModelerControl("L-system initial radius of cube", 0.1, 1.2, 0.1, 0.1);
	controls[LSYSTEMINITIALLENGTH] = ModelerControl("L-system initial length of cube", 0.5, 1, 0.1, 1);
	controls[LSYSTEMSPEADANGLE] = ModelerControl("L-system spread angle", 1, 89, 1, 45);
	//controls[LSYSTEMNUMSPREAD] = ModelerControl("L-system number of spreads", 2, 6, 1, 3);
	controls[METABALLON] = ModelerControl("Summon MetaBall", 0, 1, 1, 0);
	controls[TORUSON] = ModelerControl("Summon Torus", 0, 1, 1, 0);

	ModelerApplication::Instance()->Init(&createSampleModel, controls, NUMCONTROLS);
	return ModelerApplication::Instance()->Run();
}
