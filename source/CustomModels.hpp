#pragma once
//it's really stupid raylib doesn't allow to use the primitives without upload
#include "par_shapes.h"
#include "raylib.h"
#include <intrin.h>

inline Mesh SpawnMeshCube(float width, float height, float length)
{
    Mesh mesh = { 0 };

    float vertices[] = {
        -width/2, -height/2, length/2,
        width/2, -height/2, length/2,
        width/2, height/2, length/2,
        -width/2, height/2, length/2,
        -width/2, -height/2, -length/2,
        -width/2, height/2, -length/2,
        width/2, height/2, -length/2,
        width/2, -height/2, -length/2,
        -width/2, height/2, -length/2,
        -width/2, height/2, length/2,
        width/2, height/2, length/2,
        width/2, height/2, -length/2,
        -width/2, -height/2, -length/2,
        width/2, -height/2, -length/2,
        width/2, -height/2, length/2,
        -width/2, -height/2, length/2,
        width/2, -height/2, -length/2,
        width/2, height/2, -length/2,
        width/2, height/2, length/2,
        width/2, -height/2, length/2,
        -width/2, -height/2, -length/2,
        -width/2, -height/2, length/2,
        -width/2, height/2, length/2,
        -width/2, height/2, -length/2
    };

    mesh.vertices = (float *)RL_MALLOC(36*3*sizeof(float));

    int indices[6] = {0,1,2,0,2,3};

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            memcpy(
                mesh.vertices + (i*6+j)*3,
                vertices + (i*4+indices[j])*3,
                3*sizeof(float)
            );
        }
    }

    mesh.vertexCount = 36;
    mesh.triangleCount = 12;
    mesh.indices = nullptr;

    return mesh;
}
inline Mesh SpawnMeshSphere(float radius, int rings, int slices)
{
    Mesh mesh = {};

    mesh.triangleCount = rings * slices * 2;
    mesh.vertexCount = mesh.triangleCount * 3;
    mesh.vertices = (float*)RL_MALLOC(mesh.vertexCount * 3 * sizeof(float));

    float* vertices = mesh.vertices;

    for (int i = 0; i < rings; i++)
    {
        float phi0 = (float)i / rings * PI;
        float phi1 = (float)(i + 1) / rings * PI;

        float s0 = sinf(phi0) * radius;
        float s1 = sinf(phi1) * radius;
        float z0 = cosf(phi0) * radius;
        float z1 = cosf(phi1) * radius;

        float cos0 = 1.0f;
        float sin0 = 0.0f;

        for (int j = 0; j < slices; j++)
        {
            float theta = (float)(j + 1) / slices * 2.0f * PI;

            float cos1 = cosf(theta);
            float sin1 = sinf(theta);

            float ax = cos0 * s0;
            float ay = sin0 * s0;

            float bx = cos1 * s0;
            float by = sin1 * s0;

            float cx = cos0 * s1;
            float cy = sin0 * s1;

            float dx = cos1 * s1;
            float dy = sin1 * s1;

            *vertices++ = cx;
            *vertices++ = cy;
            *vertices++ = z1;

            *vertices++ = bx;
            *vertices++ = by;
            *vertices++ = z0;

            *vertices++ = ax;
            *vertices++ = ay;
            *vertices++ = z0;

            *vertices++ = cx;
            *vertices++ = cy;
            *vertices++ = z1;

            *vertices++ = dx;
            *vertices++ = dy;
            *vertices++ = z1;

            *vertices++ = bx;
            *vertices++ = by;
            *vertices++ = z0;

            cos0 = cos1;
            sin0 = sin1;
        }
    }

    return mesh;
}
// Generate hemisphere mesh (half sphere, no bottom cap)
inline Mesh SpawnMeshHemiSphere(float radius, int rings, int slices)
{
    Mesh mesh = { 0 };

    if ((rings >= 3) && (slices >= 3))
    {
        if (radius < 0.0f) radius = 0.0f;

        par_shapes_mesh *sphere = par_shapes_create_hemisphere(slices, rings);
        par_shapes_scale(sphere, radius, radius, radius);

        mesh.vertices = (float *)RL_MALLOC(sphere->ntriangles*3*3*sizeof(float));

        mesh.vertexCount = sphere->ntriangles*3;
        mesh.triangleCount = sphere->ntriangles;

        for (int k = 0; k < mesh.vertexCount; k++)
        {
            mesh.vertices[k*3] = sphere->points[sphere->triangles[k]*3];
            mesh.vertices[k*3 + 1] = sphere->points[sphere->triangles[k]*3 + 1];
            mesh.vertices[k*3 + 2] = sphere->points[sphere->triangles[k]*3 + 2];
        }

        par_shapes_free_mesh(sphere);

    }

    return mesh;
}

// Generate cylinder mesh
inline Mesh SpawnMeshCylinder(float radius, float height, int slices)
{
    Mesh mesh = { 0 };

    if (slices >= 3)
    {
        par_shapes_mesh *cylinder = par_shapes_create_cylinder(slices, 8);
        par_shapes_scale(cylinder, radius, radius, height);
        par_shapes_rotate(cylinder, -PI/2.0f, (float[]){ 1, 0, 0 });
        par_shapes_mesh *capTop = par_shapes_create_disk(radius, slices, (float[]){ 0, 0, 0 }, (float[]){ 0, 0, 1 });
        capTop->tcoords = PAR_MALLOC(float, 2*capTop->npoints);
        for (int i = 0; i < 2*capTop->npoints; i++) capTop->tcoords[i] = 0.0f;
        par_shapes_rotate(capTop, -PI/2.0f, (float[]){ 1, 0, 0 });
        par_shapes_rotate(capTop, 90*DEG2RAD, (float[]){ 0, 1, 0 });
        par_shapes_translate(capTop, 0, height, 0);

        par_shapes_mesh *capBottom = par_shapes_create_disk(radius, slices, (float[]){ 0, 0, 0 }, (float[]){ 0, 0, -1 });
        capBottom->tcoords = PAR_MALLOC(float, 2*capBottom->npoints);
        for (int i = 0; i < 2*capBottom->npoints; i++) capBottom->tcoords[i] = 0.95f;
        par_shapes_rotate(capBottom, PI/2.0f, (float[]){ 1, 0, 0 });
        par_shapes_rotate(capBottom, -90*DEG2RAD, (float[]){ 0, 1, 0 });

        par_shapes_merge_and_free(cylinder, capTop);
        par_shapes_merge_and_free(cylinder, capBottom);

        mesh.vertices = (float *)RL_MALLOC(cylinder->ntriangles*3*3*sizeof(float));

        mesh.vertexCount = cylinder->ntriangles*3;
        mesh.triangleCount = cylinder->ntriangles;

        for (int k = 0; k < mesh.vertexCount; k++)
        {
            mesh.vertices[k*3] = cylinder->points[cylinder->triangles[k]*3];
            mesh.vertices[k*3 + 1] = cylinder->points[cylinder->triangles[k]*3 + 1];
            mesh.vertices[k*3 + 2] = cylinder->points[cylinder->triangles[k]*3 + 2];
        }

        par_shapes_free_mesh(cylinder);
    }

    return mesh;
}

// Generate cone/pyramid mesh
inline Mesh SpawnMeshCone(float radius, float height, int slices)
{
    Mesh mesh = {};

    if (slices < 3)
        return mesh;

    mesh.triangleCount = slices * 2;
    mesh.vertexCount = mesh.triangleCount * 3;
    mesh.vertices = (float*)RL_MALLOC(mesh.vertexCount * 3 * sizeof(float));

    float* vertices = mesh.vertices;

    float x0 = radius;
    float z0 = 0.0f;

    for (int i = 0; i < slices; i++)
    {
        float theta = (float)(i + 1) / slices * 2.0f * PI;

        float x1 = (i == slices - 1) ? radius : cosf(theta) * radius;
        float z1 = (i == slices - 1) ? 0.0f : sinf(theta) * radius;

        *vertices++ = x0;
        *vertices++ = 0.0f;
        *vertices++ = z0;

        *vertices++ = 0.0f;
        *vertices++ = height;
        *vertices++ = 0.0f;

        *vertices++ = x1;
        *vertices++ = 0.0f;
        *vertices++ = z1;

        *vertices++ = 0.0f;
        *vertices++ = 0.0f;
        *vertices++ = 0.0f;

        *vertices++ = x0;
        *vertices++ = 0.0f;
        *vertices++ = z0;

        *vertices++ = x1;
        *vertices++ = 0.0f;
        *vertices++ = z1;

        x0 = x1;
        z0 = z1;
    }

    return mesh;
}
inline Mesh SpawnMeshTorus(float radius, float size, int radSeg, int sides)
{
    Mesh mesh = { 0 };

    if ((sides >= 3) && (radSeg >= 3))
    {
        if (radius > 1.0f) radius = 1.0f;
        else if (radius < 0.1f) radius = 0.1f;

        par_shapes_mesh *torus = par_shapes_create_torus(radSeg, sides, radius);
        par_shapes_scale(torus, size/2, size/2, size/2);

        mesh.vertices = (float *)RL_MALLOC(torus->ntriangles*3*3*sizeof(float));

        mesh.vertexCount = torus->ntriangles*3;
        mesh.triangleCount = torus->ntriangles;

        for (int k = 0; k < mesh.vertexCount; k++)
        {
            mesh.vertices[k*3] = torus->points[torus->triangles[k]*3];
            mesh.vertices[k*3 + 1] = torus->points[torus->triangles[k]*3 + 1];
            mesh.vertices[k*3 + 2] = torus->points[torus->triangles[k]*3 + 2];
        }

        par_shapes_free_mesh(torus);
    }

    return mesh;
}