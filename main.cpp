#include "raylib.h"
#include <vector>
#include <cstring>
#include <iostream>
#include <cinttypes>
#include <math.h>
#include "rlgl.h"
#include "raymath.h"
#define INDEX(x, y, z, width, height, depth) ((x) + (y) * (width) + (z) * (width) * (height))
enum PRIMITIVE_TYPE {
    SPHERE = 0,
    BOX = 1,
    CYLINDER = 2,
    CONE = 3,
    PLANE = 4,
    TORUS = 5,
    CAPSULE = 6,
    ELLIPSOID = 7,
    POLYGON = 8
};
struct Primitive {
    PRIMITIVE_TYPE shape;
    Vector3 position;
    Vector3 size;
    Vector3 axis;
    Color color;
};
enum Op { UNION, INTERSECTION, DIFFERENCE };
struct CSGNode {
    Op op;
    bool isLeaf;
    Primitive primitive;
    CSGNode* left, *right;
    Mesh mesh;
    Model model;
    bool uploadedMesh = false;
    bool parentNode = false;
    static BoundingBox GetBoundingBoxOfMesh(const Mesh& a) {
        Vector3 minA = {100000, 100000,100000};
        Vector3 maxA = {-100000,-100000,-100000};
        for (int i = 0; i < a.vertexCount; i++) {
            int x = a.vertices[i*3];
            int y = a.vertices[i*3+1];
            int z = a.vertices[i*3+2];
            if (x<minA.x) minA.x = x;
            if (y<minA.y) minA.y = y;
            if (z<minA.z) minA.z = z;
            if (x>maxA.x) maxA.x = x;
            if (y>maxA.y) maxA.y = y;
            if (z>maxA.z) maxA.z = z;
        }
        return {minA,maxA};
    }
    static Mesh DifferenceOfMeshes(const Mesh& a, const Mesh& b, float res = 10.0f) {
        BoundingBox boxA = GetBoundingBoxOfMesh(a);
        BoundingBox boxB = GetBoundingBoxOfMesh(b);
        printf("Min A x: %f Min A y: %f Min A z: %f \n",boxA.min.x,boxA.min.y,boxA.min.z);
        printf("Max A x: %f Max A y: %f Max A z: %f \n",boxA.max.x,boxA.max.y,boxA.max.z);
        printf("Min B x: %f Min B y: %f Min B z: %f \n",boxB.min.x,boxB.min.y,boxB.min.z);
        printf("Max B x: %f Max B y: %f Max B z: %f \n",boxB.max.x,boxB.max.y,boxB.max.z);


        double minX = std::min(boxA.min.x,boxB.min.x);
        double minY = std::min(boxA.min.y,boxB.min.y);
        double minZ = std::min(boxA.min.z,boxB.min.z);
        double offsetX = -minX;
        double offsetY = -minY;
        double offsetZ = -minZ;
        double maxX = std::max(boxA.max.x,boxB.max.x);
        double maxY = std::max(boxA.max.y,boxB.max.y);
        double maxZ = std::max(boxA.max.z,boxB.max.z);
        int width  = (int)std::ceil((maxX - minX) * res) + 1;
        int height = (int)std::ceil((maxY - minY) * res) + 1;
        int depth  = (int)std::ceil((maxZ - minZ) * res) + 1;
        uint8_t *voxelsA = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        uint8_t *voxelsB = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxelsA[i] = 0;
            voxelsB[i] = 0;
        }
        
        for (int i = 0; i < a.vertexCount/3; i++) {
            Vector3 pointA = {a.vertices[(i*3)*3] + offsetX, a.vertices[(i*3)*3+1] + offsetY, a.vertices[(i*3)*3+2] + offsetZ};
            Vector3 pointB = {a.vertices[(i*3+1)*3] + offsetX,a.vertices[(i*3+1)*3+1] + offsetY, a.vertices[(i*3+1)*3+2] + offsetZ};
            Vector3 pointC = {a.vertices[(i*3+2)*3] + offsetX,a.vertices[(i*3+2)*3+1] + offsetY, a.vertices[(i*3+2)*3+2] + offsetZ};
            float ab = Vector3Distance(pointA, pointB);
            float ac = Vector3Distance(pointA, pointC);
            float bc = Vector3Distance(pointB, pointC);
            int steps = std::max(1, (int)ceilf(std::max(ab, std::max(ac, bc)) * 2.0f * res));

            for (int u = 0; u <= steps; u++) {
                for (int v = 0; v <= steps - u; v++) {
                    float s = (float)u / steps;
                    float t = (float)v / steps;
                    float w = 1.0f - s - t;
                    int x = (pointA.x * w + pointB.x * s + pointC.x * t) * res;
                    int y = (pointA.y * w + pointB.y * s + pointC.y * t) * res;
                    int z = (pointA.z * w + pointB.z * s + pointC.z * t) * res;
                    if (x >= 0 && x < width &&
                        y >= 0 && y < height &&
                        z >= 0 && z < depth)
                        voxelsA[INDEX(x,y,z,width,height,depth)] = 1;
                }
            }
        }

        for (int i = 0; i < b.vertexCount/3; i++) {
            Vector3 pointA = {b.vertices[(i*3)*3] + offsetX, b.vertices[(i*3)*3+1] + offsetY, b.vertices[(i*3)*3+2] + offsetZ};
            Vector3 pointB = {b.vertices[(i*3+1)*3] + offsetX, b.vertices[(i*3+1)*3+1] + offsetY, b.vertices[(i*3+1)*3+2] + offsetZ};
            Vector3 pointC = {b.vertices[(i*3+2)*3] + offsetX, b.vertices[(i*3+2)*3+1] + offsetY, b.vertices[(i*3+2)*3+2] + offsetZ};
            float ab = Vector3Distance(pointA, pointB);
            float ac = Vector3Distance(pointA, pointC);
            float bc = Vector3Distance(pointB, pointC);
            int steps = std::max(1, (int)ceilf(std::max(ab, std::max(ac, bc)) * 2.0f * res));

            for (int u = 0; u <= steps; u++) {
                for (int v = 0; v <= steps - u; v++) {
                    float s = (float)u / steps;
                    float t = (float)v / steps;
                    float w = 1.0f - s - t;
                    int x = (pointA.x * w + pointB.x * s + pointC.x * t) * res;
                    int y = (pointA.y * w + pointB.y * s + pointC.y * t) * res;
                    int z = (pointA.z * w + pointB.z * s + pointC.z * t) * res;

                    if (x >= 0 && x < width &&
                        y >= 0 && y < height &&
                        z >= 0 && z < depth)
                        voxelsB[INDEX(x,y,z,width,height,depth)] = 2;
                }
            }
        }

        std::vector<float> vertices;
        std::vector<unsigned char> colors;

        Mesh cube = GenMeshCube(1.0f, 1.0f, 1.0f);

        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);

                    int value = voxelsA[idx] | voxelsB[idx];

                    if (value == 0) continue;

                    Color color = value == 3 ? GREEN :
                                value == 2 ? RED : BLUE;

                    const int corners[8][3] = {
                        {0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
                        {0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
                    };

                    const int faces[6][6] = {
                        {0,3,2, 0,2,1},
                        {4,5,6, 4,6,7},
                        {0,4,7, 0,7,3},
                        {1,2,6, 1,6,5},
                        {0,1,5, 0,5,4},
                        {3,7,6, 3,6,2}
                    };

                    for (int f = 0; f < 6; f++) {
                        for (int i = 0; i < 6; i++) {
                            int v = faces[f][i];
                            vertices.push_back((x + corners[v][0]) / res - offsetX);
                            vertices.push_back((y + corners[v][1]) / res - offsetY);
                            vertices.push_back((z + corners[v][2]) / res - offsetZ);

                            colors.push_back(color.r);
                            colors.push_back(color.g);
                            colors.push_back(color.b);
                            colors.push_back(color.a);
                        }
                    }
                }
            }
        }

        UnloadMesh(cube);
        MemFree(voxelsA);
        MemFree(voxelsB);

        Mesh out{};

        out.vertexCount = vertices.size() / 3;
        out.triangleCount = out.vertexCount / 3;

        if (out.vertexCount == 0) return out;

        out.vertices = (float*)MemAlloc(vertices.size() * sizeof(float));
        out.colors = (unsigned char*)MemAlloc(colors.size());

        memcpy(out.vertices, vertices.data(), vertices.size() * sizeof(float));
        memcpy(out.colors, colors.data(), colors.size());
        return out;
    }
    static Mesh IntersectMeshes(const Mesh& a, const Mesh& b) {
        Mesh out{};
        return out;
    }
    static Mesh MergeMeshes(const Mesh& a, const Mesh& b) {
        Mesh out{};
        out.vertexCount   = a.vertexCount + b.vertexCount;
        out.triangleCount = a.triangleCount + b.triangleCount;
        out.vertices = (float*)MemAlloc(out.vertexCount * 3 * sizeof(float));
        memcpy(out.vertices, a.vertices, a.vertexCount * 3 * sizeof(float));
        memcpy(out.vertices + a.vertexCount * 3, b.vertices, b.vertexCount * 3 * sizeof(float));
        out.normals = (float*)MemAlloc(out.vertexCount * 3 * sizeof(float));
        memcpy(out.normals, a.normals, a.vertexCount * 3 * sizeof(float));
        memcpy(out.normals + a.vertexCount * 3, b.normals, b.vertexCount * 3 * sizeof(float));
        out.texcoords = (float*)MemAlloc(out.vertexCount * 2 * sizeof(float));
        memcpy(out.texcoords, a.texcoords, a.vertexCount * 2 * sizeof(float));
        memcpy(out.texcoords + a.vertexCount * 2, b.texcoords, b.vertexCount * 2 * sizeof(float));
        out.colors = (uint8_t*)MemAlloc(out.vertexCount * 4 * sizeof(uint8_t));
        memcpy(out.colors, a.colors, a.vertexCount * 4 * sizeof(uint8_t));
        memcpy(out.colors + a.vertexCount * 4, b.colors, b.vertexCount * 4 * sizeof(uint8_t));
        return out;
    }
    void GenMesh() {
        if (isLeaf) {
            switch (primitive.shape) {
                case SPHERE:
                    mesh = GenMeshSphere(primitive.size.x, 32, 32);
                    break;
                case BOX:
                    mesh = GenMeshCube(primitive.size.x,
                                    primitive.size.y,
                                    primitive.size.z);
                    break;
                case CYLINDER:
                    mesh = GenMeshCylinder(primitive.size.x,
                                        primitive.size.y, 16);
                    break;
                case TORUS:
                    mesh = GenMeshTorus(primitive.size.x,
                                        primitive.size.y, 16, 32);
                    break;
                default:
                    return;
            }
            if (!mesh.colors) mesh.colors = (unsigned char*)MemAlloc(mesh.vertexCount * 4);
            for (int i = 0; i < mesh.vertexCount; i++) {
                mesh.vertices[i*3]   += primitive.position.x;
                mesh.vertices[i*3+1] += primitive.position.y;
                mesh.vertices[i*3+2] += primitive.position.z;
                mesh.colors[i*4]   = primitive.color.r;
                mesh.colors[i*4+1] = primitive.color.g;
                mesh.colors[i*4+2] = primitive.color.b;
                mesh.colors[i*4+3] = primitive.color.a;
            }
            if (mesh.vaoId != 0) {
                rlUpdateVertexBuffer(mesh.vboId[0], mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);
                if (mesh.vboId[3] != 0) {
                    rlUpdateVertexBuffer(mesh.vboId[3], mesh.colors, mesh.vertexCount * 4, 0);
                } else {
                    mesh.vboId[3] = rlLoadVertexBuffer(mesh.colors, mesh.vertexCount * 4, false);
                    rlEnableVertexArray(mesh.vaoId);
                    rlEnableVertexBuffer(mesh.vboId[3]);
                    rlSetVertexAttribute(3, 4, RL_UNSIGNED_BYTE, true, 0, 0);
                    rlEnableVertexAttribute(3);
                    rlDisableVertexBuffer();
                    rlDisableVertexArray();
                }
            }
            return;
            for (int i = 0; i < mesh.vertexCount; i++) {
                mesh.vertices[i*3]   += primitive.position.x;
                mesh.vertices[i*3+1] += primitive.position.y;
                mesh.vertices[i*3+2] += primitive.position.z;
            }
            return;
        }
        if (left)  left->GenMesh();
        if (right) right->GenMesh();
        if (left && right) {
            switch (op) {
                case UNION:
                    mesh = MergeMeshes(left->mesh, right->mesh);
                    break;
                case DIFFERENCE:
                    mesh = DifferenceOfMeshes(left->mesh, right->mesh);
                    break;
                case INTERSECTION:
                    mesh = IntersectMeshes(left->mesh, right->mesh);
                    break;
            }
        }
        else if (left)  mesh = left->mesh;
        else if (right) mesh = right->mesh;
    }
    void Upload() {
        if (uploadedMesh || mesh.vertexCount == 0)
            return;
        if (mesh.vaoId == 0)
            UploadMesh(&mesh, false);
        model = LoadModelFromMesh(mesh);
        uploadedMesh = true;
    }
    void RenderMesh() {
        if (uploadedMesh)
            DrawModel(model, {0, 0, 0}, 1.0f, WHITE);
    }
};
CSGNode* MakeLeaf(Primitive p) {
    CSGNode* n = new CSGNode{};
    n->isLeaf = true;
    n->primitive = p;
    n->left = n->right = nullptr;
    n->parentNode = false;
    return n;
}
CSGNode* MakeOp(Op op, CSGNode* a, CSGNode* b) {
    CSGNode* n = new CSGNode{};
    n->isLeaf = false;
    n->op = op;
    n->left = a;
    n->right = b;
    return n;
}
class App {
    Camera camera;
    public:
    App(int width=1280, int height=720) {
        InitWindow(width,height,"a");
        camera.position = {10,10,10};
        camera.target = {0,0,0};
        camera.up = {0,1,0};
        camera.fovy = 90;
        camera.projection = CAMERA_PERSPECTIVE;
        DisableCursor();
        rlDisableBackfaceCulling();
    }
    void Run() {
        Primitive cube{};
        cube.shape = SPHERE;
        cube.position = {0,0,0};
        cube.size = {2,2,2};
        cube.color = BLUE;
        Primitive ball{};
        ball.shape = SPHERE;
        ball.position = {0.8f,0.8f,0.8f};
        ball.size = {1.2f,1.2f,1.2f};
        ball.color = RED;
        CSGNode* root = MakeOp(DIFFERENCE, MakeLeaf(cube), MakeLeaf(ball));
        root->parentNode = true;
        root->GenMesh();
        root->Upload();
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            DrawGrid(10,1);
            root->RenderMesh();
            EndMode3D();
            EndDrawing();
        }
    }
    ~App() {
        CloseWindow();
    }
};
int main () {
    App app;
    app.Run();
}
