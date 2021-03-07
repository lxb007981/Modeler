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

