#include "raylib.h"
#include <vector>
#include <cstring>
#include <iostream>
#include <cinttypes>
#include <math.h>
#include "rlgl.h"
#include <queue>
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
const int directions[6][3] = {
    {0,0,-1},
    {0,0,1},
    {-1,0,0}, 
    {1,0,0},
    {0,-1,0}, 
    {0,1,0}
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
            float x = a.vertices[i*3];
            float y = a.vertices[i*3+1];
            float z = a.vertices[i*3+2];
            if (x<minA.x) minA.x = x;
            if (y<minA.y) minA.y = y;
            if (z<minA.z) minA.z = z;
            if (x>maxA.x) maxA.x = x;
            if (y>maxA.y) maxA.y = y;
            if (z>maxA.z) maxA.z = z;
        }
        return {minA,maxA};
    }
    static Mesh DifferenceOfMeshes(const Mesh& a, const Mesh& b, float res = 50.0f) {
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
        int width  = (int)std::ceil((maxX - minX) * res) + 3;
        int height = (int)std::ceil((maxY - minY) * res) + 3;
        int depth  = (int)std::ceil((maxZ - minZ) * res) + 3;
        uint8_t *voxelsA = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        uint8_t *voxelsB = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxelsA[i] = 0;
            voxelsB[i] = 0;
        }
        Vector3 middleA = {(boxA.min.x+boxA.max.x)/2+offsetX,(boxA.min.y+boxA.max.y)/2+offsetY,(boxA.min.z+boxA.max.z)/2+offsetZ};
        Vector3 middleB = {(boxB.min.x+boxB.max.x)/2+offsetX,(boxB.min.y+boxB.max.y)/2+offsetY,(boxB.min.z+boxB.max.z)/2+offsetZ};
        auto FloodFill = [&](uint8_t* voxels, uint8_t value) {
            std::queue<Vector3> q;

            auto Push = [&](int x, int y, int z) {
                if (x < 0 || x >= width ||
                    y < 0 || y >= height ||
                    z < 0 || z >= depth) return;

                int idx = INDEX(x,y,z,width,height,depth);

                if (voxels[idx] != 0) return;

                voxels[idx] = 3;
                q.push({(float)x, (float)y, (float)z});
            };

            Push(0, 0, 0);

            while (!q.empty()) {
                Vector3 p = q.front();
                q.pop();

                Push(p.x + 1, p.y, p.z);
                Push(p.x - 1, p.y, p.z);
                Push(p.x, p.y + 1, p.z);
                Push(p.x, p.y - 1, p.z);
                Push(p.x, p.y, p.z + 1);
                Push(p.x, p.y, p.z - 1);
            }

            for (int i = 0; i < width * height * depth; i++) {
                if (voxels[i] == 0) voxels[i] = value;
                else if (voxels[i] == 3) voxels[i] = 0;
            }
        };

        FloodFill(voxelsA, 1);
        FloodFill(voxelsB, 2);
        //need to do floodfil + octree creation
        //idealy first octree and in that the floodfil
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
                
        FloodFill(voxelsA, 1);
        FloodFill(voxelsB, 2);
        printf("Flood filled\n");
        std::vector<float> vertices;
        std::vector<unsigned char> colors;

        Mesh cube = GenMeshCube(1.0f, 1.0f, 1.0f);

        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);

                    int value = voxelsA[idx] | voxelsB[idx];
                    if (voxelsA[idx]==1 && voxelsB[idx]==2) continue;
                    
                    if (value == 0) continue;
                    Color color = GREEN;
                    if (voxelsA[idx]==1) color = {a.colors[0],a.colors[1],a.colors[2],a.colors[3]};
                    if (voxelsB[idx]==2) color = {b.colors[0],b.colors[1],b.colors[2],b.colors[3]};
                    
                    for (int f = 0; f < 6; f++) {
                        int nx = x + directions[f][0];
                        int ny = y + directions[f][1];
                        int nz = z + directions[f][2];

                        if (nx >= 0 && nx < width &&
                            ny >= 0 && ny < height &&
                            nz >= 0 && nz < depth) {

                            int ni = INDEX(nx,ny,nz,width,height,depth);
                            int nv = voxelsA[ni] | voxelsB[ni];

                            if (nv == 1 || nv == 2) continue;
                        }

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
    static Mesh MergeMeshes(const Mesh& a, const Mesh& b, float res = 50.0f) {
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
        int width  = (int)std::ceil((maxX - minX) * res) + 3;
        int height = (int)std::ceil((maxY - minY) * res) + 3;
        int depth  = (int)std::ceil((maxZ - minZ) * res) + 3;
        uint8_t *voxelsA = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        uint8_t *voxelsB = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxelsA[i] = 0;
            voxelsB[i] = 0;
        }
        Vector3 middleA = {(boxA.min.x+boxA.max.x)/2+offsetX,(boxA.min.y+boxA.max.y)/2+offsetY,(boxA.min.z+boxA.max.z)/2+offsetZ};
        Vector3 middleB = {(boxB.min.x+boxB.max.x)/2+offsetX,(boxB.min.y+boxB.max.y)/2+offsetY,(boxB.min.z+boxB.max.z)/2+offsetZ};
        
        //need to do floodfil + octree creation
        //idealy first octree and in that the floodfil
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
                
        printf("Flood filled\n");
        std::vector<float> vertices;
        std::vector<unsigned char> colors;

        Mesh cube = GenMeshCube(1.0f, 1.0f, 1.0f);

        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);

                    int value = voxelsA[idx] | voxelsB[idx];                    
                    if (value == 0) continue;
                    Color color = GREEN;
                    if (voxelsA[idx]==1) color = {a.colors[0],a.colors[1],a.colors[2],a.colors[3]};
                    if (voxelsB[idx]==2) color = {b.colors[0],b.colors[1],b.colors[2],b.colors[3]};

                    for (int f = 0; f < 6; f++) {
                        int nx = x + directions[f][0];
                        int ny = y + directions[f][1];
                        int nz = z + directions[f][2];

                        if (nx >= 0 && nx < width &&
                            ny >= 0 && ny < height &&
                            nz >= 0 && nz < depth) {

                            int ni = INDEX(nx,ny,nz,width,height,depth);
                            int nv = voxelsA[ni] | voxelsB[ni];

                            if (nv == 1 || nv == 2) continue;
                        }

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
    void RenderMesh(Vector3 position) {
        if (uploadedMesh)
            DrawModel(model, position, 1.0f, WHITE);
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
        rlEnableWireMode();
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
        CSGNode* root2 = MakeOp(UNION, MakeLeaf(cube), MakeLeaf(ball));
        root->parentNode = true;
        root->GenMesh();
        root->Upload();
        root2->parentNode = true;
        root2->GenMesh();
        root2->Upload();
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            DrawGrid(10,1);
            root->RenderMesh({0,0,0});
            root2->RenderMesh({0,10,0});
            EndMode3D();
            DrawFPS(0,0);
            EndDrawing();
        }
    }
    ~App() {
        CloseWindow();
    }
};
const Color colors[10] = {GRAY,BROWN,GREEN,RED,BLUE,YELLOW,DARKGREEN,BROWN};
int main () {
    InitWindow(1280,720,"Quadtree\n");

    struct Node {
        uint8_t values[4] = {};
        int x = 0;
        int y = 0;
        int level = 1;
        Node* children[4] = {};

        ~Node() {
            for (int i = 0; i < 4; i++)
                delete children[i];
        }

        void DrawNode() {
            int size = 256 / level;
            int half = size / 2;

            for (int i = 0; i < 4; i++) {
                int px = x * size + (i & 1) * half;
                int py = y * size + (i >> 1) * half;

                if (values[i] == 1)
                    children[i]->DrawNode();
                else if (values[i] >= 2) {
                    DrawRectangle(px, py, half, half, colors[values[i] - 2]);    
                    DrawRectangleLines(px, py, half, half, BLACK);
                }
            }
        }

        void AddNode(int mx, int my, uint8_t value) {
            int size = 256 / level;
            int half = size / 2;

            int i = (mx >= x * size + half)
                | ((my >= y * size + half) << 1);

            if (values[i] == value) return;

            if (half == 4) {
                values[i] = value;
                return;
            }

            if (values[i] != 1) {
                children[i] = new Node;
                children[i]->x = x * 2 + (i & 1);
                children[i]->y = y * 2 + (i >> 1);
                children[i]->level = level * 2;

                for (int j = 0; j < 4; j++)
                    children[i]->values[j] = values[i];

                values[i] = 1;
            }

            Node* child = children[i];
            child->AddNode(mx, my, value);

            uint8_t v = child->values[0];

            if (v != 1 &&
                child->values[1] == v &&
                child->values[2] == v &&
                child->values[3] == v) {

                values[i] = v;
                delete child;
                children[i] = nullptr;
            }
        }
    };
    Node nodes[1280/256][720/256+1];
    for (int i = 0; i < 1280/256; i++) {
        for (int k = 0; k < 720/256+1; k++) {
            nodes[i][k].level = 1;
            nodes[i][k].x = i;
            nodes[i][k].y = k;
            
        }
    }
    int choosen = 2;
    
    while (!WindowShouldClose()) {
        BeginDrawing();
        ClearBackground(SKYBLUE);
        if (IsKeyDown(KEY_ONE))   choosen = 2;
        if (IsKeyDown(KEY_TWO))   choosen = 3;
        if (IsKeyDown(KEY_THREE)) choosen = 4;
        if (IsKeyDown(KEY_ZERO))  choosen = 0;
        int mx = GetMouseX();
        int my = GetMouseY();
        if (IsMouseButtonDown(0) && mx >= 0 && mx < 1280 && my >= 0 && my < 720) {
            nodes[mx / 256][my / 256].AddNode(mx, my,choosen);
            printf("%d \n",choosen);
        }

        for (int i = 0; i < 1280/256; i++) {
            for (int k = 0; k < 720/256+1; k++) {
                nodes[i][k].DrawNode();
            }
        }

        EndDrawing();
    }

    //App app;
    //app.Run();
}
