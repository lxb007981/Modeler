#include "marchingCube.h"
#include "modelerdraw.h"
#include <cmath>
void marchingCube::drawTwoMetaBalls(const Vec3d &center1, double r1, const Vec3d &center2, double r2)
{
    double xMin1 = center1[0] - r1 - 2;
    double yMin1 = center1[1] - r1 - 2;
    double zMin1 = center1[2] - r1 - 2;
    double xMax1 = center1[0] + r1 + 2;
    double yMax1 = center1[1] + r1 + 2;
    double zMax1 = center1[2] + r1 + 2;
    double xMin2 = center2[0] - r2 - 2;
    double yMin2 = center2[1] - r2 - 2;
    double zMin2 = center2[2] - r2 - 2;
    double xMax2 = center2[0] + r2 + 2;
    double yMax2 = center2[1] + r2 + 2;
    double zMax2 = center2[2] + r2 + 2;
    double xMin = min(xMin1, xMin2);
    double xMax = max(xMax1, xMax2);
    double yMin = min(yMin1, yMin2);
    double yMax = max(yMax1, yMax2);
    double zMin = min(zMin1, zMin2);
    double zMax = max(zMax1, zMax2);

    makeGridsVertices(xMin, xMax, yMin, yMax, zMin, zMax);
    makeGridsIsosurface2(center1, r1, center2, r2);
    for (auto &&grid : Grids)
    {
        polygonise(grid, 1.0);
    }
}
void marchingCube::drawThreeMetaBalls(const Vec3d &center1, double r1, const Vec3d &center2, double r2, const Vec3d &center3, double r3)
{
    double xMin1 = center1[0] - r1 - 2;
    double yMin1 = center1[1] - r1 - 2;
    double zMin1 = center1[2] - r1 - 2;
    double xMax1 = center1[0] + r1 + 2;
    double yMax1 = center1[1] + r1 + 2;
    double zMax1 = center1[2] + r1 + 2;
    double xMin2 = center2[0] - r2 - 2;
    double yMin2 = center2[1] - r2 - 2;
    double zMin2 = center2[2] - r2 - 2;
    double xMax2 = center2[0] + r2 + 2;
    double yMax2 = center2[1] + r2 + 2;
    double zMax2 = center2[2] + r2 + 2;
    double xMin3 = center3[0] - r3 - 2;
    double yMin3 = center3[1] - r3 - 2;
    double zMin3 = center3[2] - r3 - 2;
    double xMax3 = center3[0] + r3 + 2;
    double yMax3 = center3[1] + r3 + 2;
    double zMax3 = center3[2] + r3 + 2;

    double xMin = min(xMin1, xMin2);
    double xMax = max(xMax1, xMax2);
    double yMin = min(yMin1, yMin2);
    double yMax = max(yMax1, yMax2);
    double zMin = min(zMin1, zMin2);
    double zMax = max(zMax1, zMax2);
    xMin = min(xMin, xMin3);
    yMin = min(yMin, yMin3);
    zMin = min(zMin, zMin3);
    xMax = max(xMax, xMax3);
    yMax = max(yMax, yMax3);
    zMax = max(zMax, zMax3);

    makeGridsVertices(xMin, xMax, yMin, yMax, zMin, zMax);
    makeGridsIsosurface3(center1, r1, center2, r2, center3, r3);
    for (auto &&grid : Grids)
    {
        polygonise(grid, 1.0);
    }
}

Vec3d marchingCube::vertexInterp(const Vec3d &vertex1, const Vec3d &vertex2, double value1, double value2, double isolevel, double eps)
{
    double mu;
    Vec3d p;

    if (abs(isolevel - value1) < eps)
        return vertex1;
    if (abs(isolevel - value2) < eps)
        return vertex2;
    if (abs(value1 - value2) < eps)
        return vertex1;
    mu = (isolevel - value1) / (value2 - value1);
    p[0] = vertex1[0] + mu * (vertex2[0] - vertex1[0]);
    p[1] = vertex1[1] + mu * (vertex2[1] - vertex1[1]);
    p[2] = vertex1[2] + mu * (vertex2[2] - vertex1[2]);

    return p;
}
Vec3d cross(const Vec3d &u, const Vec3d &v)
{
    double x = u[1] * v[2] - u[2] * v[1];
    double y = u[2] * v[0] - u[0] * v[2];
    double z = u[0] * v[1] - u[1] * v[0];
    return Vec3d{x, y, z};
}
void marchingCube::polygonise(const Grid &grid, double isolevel)
{
    Vec3d verticesList[12];

    unsigned int cubeIndex = 0;
    if (grid.values[0] < isolevel)
        cubeIndex |= 1u;
    if (grid.values[1] < isolevel)
        cubeIndex |= 2u;
    if (grid.values[2] < isolevel)
        cubeIndex |= 4u;
    if (grid.values[3] < isolevel)
        cubeIndex |= 8u;
    if (grid.values[4] < isolevel)
        cubeIndex |= 16u;
    if (grid.values[5] < isolevel)
        cubeIndex |= 32u;
    if (grid.values[6] < isolevel)
        cubeIndex |= 64u;
    if (grid.values[7] < isolevel)
        cubeIndex |= 128u;

    const double eps = 1e-5;
    if (edgeTable[cubeIndex] == 0)
        return;
    if (edgeTable[cubeIndex] & 1u)
        verticesList[0] = vertexInterp(grid.vertices[0], grid.vertices[1], grid.values[0], grid.values[1], isolevel, eps);
    if (edgeTable[cubeIndex] & 2u)
        verticesList[1] = vertexInterp(grid.vertices[1], grid.vertices[2], grid.values[1], grid.values[2], isolevel, eps);
    if (edgeTable[cubeIndex] & 4u)
        verticesList[2] = vertexInterp(grid.vertices[2], grid.vertices[3], grid.values[2], grid.values[3], isolevel, eps);
    if (edgeTable[cubeIndex] & 8u)
        verticesList[3] = vertexInterp(grid.vertices[3], grid.vertices[0], grid.values[3], grid.values[0], isolevel, eps);
    if (edgeTable[cubeIndex] & 16u)
        verticesList[4] = vertexInterp(grid.vertices[4], grid.vertices[5], grid.values[4], grid.values[5], isolevel, eps);
    if (edgeTable[cubeIndex] & 32u)
        verticesList[5] = vertexInterp(grid.vertices[5], grid.vertices[6], grid.values[5], grid.values[6], isolevel, eps);
    if (edgeTable[cubeIndex] & 64u)
        verticesList[6] = vertexInterp(grid.vertices[6], grid.vertices[7], grid.values[6], grid.values[7], isolevel, eps);
    if (edgeTable[cubeIndex] & 128u)
        verticesList[7] = vertexInterp(grid.vertices[7], grid.vertices[4], grid.values[7], grid.values[4], isolevel, eps);
    if (edgeTable[cubeIndex] & 256u)
        verticesList[8] = vertexInterp(grid.vertices[0], grid.vertices[4], grid.values[0], grid.values[4], isolevel, eps);
    if (edgeTable[cubeIndex] & 512u)
        verticesList[9] = vertexInterp(grid.vertices[1], grid.vertices[5], grid.values[1], grid.values[5], isolevel, eps);
    if (edgeTable[cubeIndex] & 1024u)
        verticesList[10] = vertexInterp(grid.vertices[2], grid.vertices[6], grid.values[2], grid.values[6], isolevel, eps);
    if (edgeTable[cubeIndex] & 2048u)
        verticesList[11] = vertexInterp(grid.vertices[3], grid.vertices[7], grid.values[3], grid.values[7], isolevel, eps);

    for (int i = 0; triTable[cubeIndex][i] != -1; i += 3)
    {

        Vec3d v1 = verticesList[triTable[cubeIndex][i]];
        Vec3d v2 = verticesList[triTable[cubeIndex][i + 1]];
        Vec3d v3 = verticesList[triTable[cubeIndex][i + 2]];

        Vec3d normal = cross(v1 - v2, v2 - v3);
        normal.normalize();
        glBegin(GL_TRIANGLES);
        glNormal3d(normal[0], normal[1], normal[2]);
        glVertex3d(v1[0], v1[1], v1[2]);
        glVertex3d(v2[0], v2[1], v2[2]);
        glVertex3d(v3[0], v3[1], v3[2]);
        glEnd();
    }
}

void marchingCube::makeGridsVertices(double xMin, double xMax, double yMin, double yMax, double zMin, double zMax)
{
    double gridSize;
    //xMin = -3; xMax = 3; yMin = -5, yMax = 5, zMin = -3, zMax =3;
    switch (ModelerDrawState::Instance()->m_quality)
    {
    case HIGH:
        gridSize = 0.1;
        break;
    case MEDIUM:
    default:
        gridSize = 0.2;
        break;
    case LOW:
        gridSize = 0.5;
        break;
    case POOR:
        gridSize = 1;
        break;
    }
    int numXMoves = (size_t)(xMax - xMin) / gridSize;
    int numYMoves = (size_t)(yMax - yMin) / gridSize;
    int numZMoves = (size_t)(zMax - zMin) / gridSize;
    size_t numGrids = numXMoves * numYMoves * numZMoves;
    Grids.clear();
    Grids.reserve(numGrids);
    double x, y, z;
    int index = 0;
    for (size_t i = 0; i < numXMoves; i++)
    {
        x = xMin + i * gridSize;
        for (size_t j = 0; j < numYMoves; j++)
        {
            y = yMin + j * gridSize;
            for (size_t k = 0; k < numZMoves; k++)
            {
                z = xMin + k * gridSize;

                Grids.push_back(Grid{
                    {Vec3d{x, y, z},
                     Vec3d{x + gridSize, y, z},
                     Vec3d{x + gridSize, y, z + gridSize},
                     Vec3d{x, y, z + gridSize},
                     Vec3d{x, y + gridSize, z},
                     Vec3d{x + gridSize, y + gridSize, z},
                     Vec3d{x + gridSize, y + gridSize, z + gridSize},
                     Vec3d{x, y + gridSize, z + gridSize}},
                    {}});
            }
        }
    }
}
double marchingCube::computeInverseDistance2(const Vec3d &center1, double r1, const Vec3d &center2, double r2, const Vec3d &vertex)
{
    return r1 * r1 * r1 / ((center1[0] - vertex[0]) * (center1[0] - vertex[0]) + (center1[1] - vertex[1]) * (center1[1] - vertex[1]) + (center1[2] - vertex[2]) * (center1[2] - vertex[2])) +
           r2 * r2 * r2 / ((center2[0] - vertex[0]) * (center2[0] - vertex[0]) + (center2[1] - vertex[1]) * (center2[1] - vertex[1]) + (center2[2] - vertex[2]) * (center2[2] - vertex[2]));
}
double marchingCube::computeInverseDistance3(const Vec3d &center1, double r1, const Vec3d &center2, double r2, const Vec3d &center3, double r3, const Vec3d &vertex)
{
    return r1 * r1 * r1 / ((center1[0] - vertex[0]) * (center1[0] - vertex[0]) + (center1[1] - vertex[1]) * (center1[1] - vertex[1]) + (center1[2] - vertex[2]) * (center1[2] - vertex[2])) +
           r2 * r2 * r2 / ((center2[0] - vertex[0]) * (center2[0] - vertex[0]) + (center2[1] - vertex[1]) * (center2[1] - vertex[1]) + (center2[2] - vertex[2]) * (center2[2] - vertex[2])) +
           r3 * r3 * r3 / ((center3[0] - vertex[0]) * (center3[0] - vertex[0]) + (center3[1] - vertex[1]) * (center3[1] - vertex[1]) + (center3[2] - vertex[2]) * (center3[2] - vertex[2]));
}

void marchingCube::makeGridsIsosurface2(const Vec3d &center1, double r1, const Vec3d &center2, double r2)
{
    for (Grid &grid : Grids)
    {
        for (size_t i = 0; i < 8; i++)
        {
            grid.values[i] = computeInverseDistance2(center1, r1, center2, r2, grid.vertices[i]);
        }
    }
}
void marchingCube::makeGridsIsosurface3(const Vec3d& center1, double r1, const Vec3d& center2, double r2, const Vec3d& center3, double r3)
{
    for (Grid &grid : Grids)
    {
        for (size_t i = 0; i < 8; i++)
        {
            grid.values[i] = computeInverseDistance3(center1, r1, center2, r2, center3, r3, grid.vertices[i]);
        }
    }
}