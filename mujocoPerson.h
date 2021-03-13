#pragma once
// To make a SampleModel, we inherit off of ModelerView
class MujocoPerson : public ModelerView
{
public:
	MujocoPerson(int x, int y, int w, int h, char* label)
		: ModelerView(x, y, w, h, label) {
		currentFrame = 0;
	}

	virtual void draw();
	int currentFrame;
	const double PI = 3.1415926535897932384626433832795;
	void Lsystem(int depth, float initRadius, float initLen, int spreadAngle);
};