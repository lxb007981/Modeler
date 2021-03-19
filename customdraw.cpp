#include "modelerdraw.h"
#include "customdraw.h"
#include <FL/gl.h>
#include <GL/glu.h>
#include <cstdio>
#include <math.h>
#include "bitmap.h"

#include "modelerglobals.h"

void positionLightSource(GLdouble xlight, GLdouble ylight, GLdouble zlight, GLdouble intensity)
{
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT1);

    GLfloat light1_diffuse[] = { 1.0*intensity, 1.0*intensity, 1.0*intensity, 1.0*intensity }; /* bright white */
    GLfloat light1_specular[] = { 1.0, 1.0, 1.0, 1.0 };

    glLightfv(GL_LIGHT1, GL_DIFFUSE, light1_diffuse);
    glLightfv(GL_LIGHT1, GL_SPECULAR, light1_specular);

    GLfloat light1_ambient[] = { 0.8, 0.8, 0.8, 1.0 }; /* soft white */
    glLightfv(GL_LIGHT1, GL_AMBIENT, light1_ambient);

    GLfloat light1_position[] = { xlight, ylight, zlight, 0 };
    glLightfv(GL_LIGHT1, GL_POSITION, light1_position);

}


// capped cylinder draw at x,y origin, elongate towards positive z
void drawCappedCylinder(double h, double r1, double r2)
{
    drawSphere(r1);
    drawCylinder(h, r1, r2);
    glTranslated(0, 0, h);
    drawSphere(r2);
    glTranslated(0, 0, -h);
}

#define textureImageWidth 64
#define textureImageHeight 64
static GLubyte textureImage[textureImageHeight][textureImageWidth][4];
static GLuint texName;

void loadTextureImage(char* iname)
{
    // try to open the image to read
    unsigned char* data;
    int				width,
        height;
    int             i, j, c;
    GLubyte* temp;
    if ((data = readBMP(iname, width, height)) == NULL)
    {
        for (i = 0; i < textureImageHeight; i++) {
            for (j = 0; j < textureImageWidth; j++) {
                c = ((((i & 0x8) == 0) ^ ((j & 0x8)) == 0)) * 255;
                textureImage[i][j][0] = (GLubyte)c;
                textureImage[i][j][1] = (GLubyte)c;
                textureImage[i][j][2] = (GLubyte)c;
                textureImage[i][j][3] = (GLubyte)255;
            }
        }
        return;
    }
    for (int i = 0; i < width; ++i)
    {
        for (int j = 0; j < height; ++j)
        {
            temp = (GLubyte*)(data + 3 * (j * width + i));
            textureImage[i][j][0] = temp[0];
            textureImage[i][j][1] = temp[1];
            textureImage[i][j][2] = temp[2];
            textureImage[i][j][3] = (GLubyte)255;
        }
    }
    delete[] data;
}

void drawTorus(double Radius, double TubeRadius, int numSegSides, int numSeg)
{
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glGenTextures(1, &texName);
    glBindTexture(GL_TEXTURE_2D, texName);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER,
        GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
        GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, textureImageWidth,
        textureImageHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE,
        textureImage);

    glEnable(GL_TEXTURE_2D);
    glTexEnvf(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL);
    glBindTexture(GL_TEXTURE_2D, texName);
    const double PI = 3.1415926535897932384626433832795;
    double sideDelta = 2.0 * PI / numSegSides;
    double ringDelta = 2.0 * PI / numSeg;
    double theta = 0;
    double cosTheta = 1.0;
    double sinTheta = 0.0;
    double theta1 = 0;
    double cosTheta1 = 0;
    double sinTheta1 = 0;
    double phi, sinPhi, cosPhi;
    double dist;
    glColor3f(1.00f, 0.0f, 0.0f);
    for (int i = 0; i < numSeg; i++)
    {
        theta1 = theta + ringDelta;
        cosTheta1 = cos(theta1);
        sinTheta1 = sin(theta1);
        glBegin(GL_QUAD_STRIP);
        phi = 0;
        for (int j = 0; j <= numSegSides; j++)
        {
            phi = phi + sideDelta;
            cosPhi = cos(phi);
            sinPhi = sin(phi);
            dist = Radius + (TubeRadius * cosPhi);
            glTexCoord2f(0.0, 0.5);
            glNormal3f(cosTheta * cosPhi, sinTheta * cosPhi, sinPhi);
            glVertex3f(cosTheta * dist, sinTheta * dist, TubeRadius * sinPhi);
            glTexCoord2f(1.0, 0.5);
            glNormal3f(cosTheta1 * cosPhi, sinTheta1 * cosPhi, sinPhi);
            glVertex3f(cosTheta1 * dist, sinTheta1 * dist, TubeRadius * sinPhi);
        }
        glEnd();
        theta = theta1;
        cosTheta = cosTheta1;
        sinTheta = sinTheta1;
    }
}
void unbindTexture() {
    glDeleteTextures(1, &texName);
}