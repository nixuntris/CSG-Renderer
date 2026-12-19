#include "raylib.h"
#include <vector>
#include <cstring>
#include <iostream>
#include <cinttypes>
#include <math.h>
#include "rlgl.h"
#include <queue>
#include "raymath.h"
const Color colors[10] = {GRAY,BROWN,GREEN,RED,BLUE,YELLOW,DARKGREEN,BROWN};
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
#define Push(X, Y, Z) do { \
    int px = (X), py = (Y), pz = (Z); \
    if (px < 0 || px >= width || \
        py < 0 || py >= height || \
        pz < 0 || pz >= depth) break; \
    int idx = INDEX(px, py, pz, width, height, depth); \
    if (voxels[idx] != 0) break; \
    voxels[idx] = 3; \
    q.push({(float)px, (float)py, (float)pz}); \
} while (0)

#define Distance(v1, v2) (sqrtf( \
    ((v2).x - (v1).x) * ((v2).x - (v1).x) + \
    ((v2).y - (v1).y) * ((v2).y - (v1).y) + \
    ((v2).z - (v1).z) * ((v2).z - (v1).z)))
    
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
    bool recompute = true;
    uint8_t *childVoxelsA = nullptr;
    uint8_t *childVoxelsB = nullptr;
    BoundingBox boxA; 
    BoundingBox boxB;
    int widthB;
    int heightB;
    int depthB;
    int widthA;
    int heightA;
    int depthA;
    bool alreadyMeshed = false;

    void PrecomputeMeshData(const Mesh& a, const Mesh& b, float res = 16.0f) {
        printf("Recompute AAAAAAAA\n");
        auto FloodFill = [&](uint8_t* voxels, uint8_t value, int width, int height, int depth) {
            std::queue<Vector3> q;

            Push(width-1, height-1, depth-1);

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

        FloodFill(childVoxelsA, 1, widthA, heightA, depthA);
        FloodFill(childVoxelsB, 2, widthB, heightB, depthB);
        widthA  = (int)std::ceil((boxA.max.x - boxA.min.x) * res) + 3;
        heightA = (int)std::ceil((boxA.max.y - boxA.min.y) * res) + 3;
        depthA  = (int)std::ceil((boxA.max.z - boxA.min.z) * res) + 3;
                
        double offsetXA = -boxA.min.x;
        double offsetYA = -boxA.min.y;
        double offsetZA = -boxA.min.z;
        widthB  = (int)std::ceil((boxB.max.x - boxB.min.x) * res) + 3;
        heightB = (int)std::ceil((boxB.max.y - boxB.min.y) * res) + 3;
        depthB  = (int)std::ceil((boxB.max.z - boxB.min.z) * res) + 3;
            
        double offsetXB = -boxB.min.x;
        double offsetYB = -boxB.min.y;
        double offsetZB = -boxB.min.z;
        if (alreadyMeshed) {
            MemFree(childVoxelsA);
            MemFree(childVoxelsB);

        }
            
        childVoxelsA = (uint8_t*)MemAlloc(widthA*heightA*depthA);
        childVoxelsB = (uint8_t*)MemAlloc(widthB*heightB*depthB);
            
        alreadyMeshed = true;
        memset(childVoxelsA,0,widthA*heightA*depthA);
        memset(childVoxelsB,0,widthB*heightB*depthB);
        recompute = false;
        for (int i = 0; i < a.vertexCount/3; i++) {
            Vector3 pointA = {a.vertices[(i*3)*3]   + offsetXA, a.vertices[(i*3)*3+1]  + offsetYA, a.vertices[(i*3)*3+2]   + offsetZA};
            Vector3 pointB = {a.vertices[(i*3+1)*3] + offsetXA,a.vertices[(i*3+1)*3+1] + offsetYA, a.vertices[(i*3+1)*3+2] + offsetZA};
            Vector3 pointC = {a.vertices[(i*3+2)*3] + offsetXA,a.vertices[(i*3+2)*3+1] + offsetYA, a.vertices[(i*3+2)*3+2] + offsetZA};
            float ab = Distance(pointA, pointB);
            float ac = Distance(pointA, pointC);
            float bc = Distance(pointB, pointC);
            int steps = std::max(1, (int)ceilf(std::max(ab, std::max(ac, bc)) * 2.0f * res));
            for (int u = 0; u <= steps; u++) {
                for (int v = 0; v <= steps - u; v++) {
                    float s = (float)u / steps;
                    float t = (float)v / steps;
                    float w = 1.0f - s - t;
                    int x = (pointA.x * w + pointB.x * s + pointC.x * t) * res;
                    int y = (pointA.y * w + pointB.y * s + pointC.y * t) * res;
                    int z = (pointA.z * w + pointB.z * s + pointC.z * t) * res;
                    if (x >= 0 && x < widthA && y >= 0 && y < heightA && z >= 0 && z < depthA)
                        childVoxelsA[INDEX(x,y,z,widthA,heightA,depthA)] = 1;
                }
            }
        }
        for (int i = 0; i < b.vertexCount/3; i++) {
            Vector3 pointA = {b.vertices[(i*3)*3] + offsetXB, b.vertices[(i*3)*3+1] + offsetYB, b.vertices[(i*3)*3+2] + offsetZB};
            Vector3 pointB = {b.vertices[(i*3+1)*3] + offsetXB, b.vertices[(i*3+1)*3+1] + offsetYB, b.vertices[(i*3+1)*3+2] + offsetZB};
            Vector3 pointC = {b.vertices[(i*3+2)*3] + offsetXB, b.vertices[(i*3+2)*3+1] + offsetYB, b.vertices[(i*3+2)*3+2] + offsetZB};
            float ab = Distance(pointA, pointB);
            float ac = Distance(pointA, pointC);
            float bc = Distance(pointB, pointC);
            int steps = std::max(1, (int)ceilf(std::max(ab, std::max(ac, bc)) * 2.0f * res));

            for (int u = 0; u <= steps; u++) {
                for (int v = 0; v <= steps - u; v++) {
                    float s = (float)u / steps;
                    float t = (float)v / steps;
                    float w = 1.0f - s - t;
                    int x = (pointA.x * w + pointB.x * s + pointC.x * t) * res;
                    int y = (pointA.y * w + pointB.y * s + pointC.y * t) * res;
                    int z = (pointA.z * w + pointB.z * s + pointC.z * t) * res;

                    if (x >= 0 && x < widthB && y >= 0 && y < heightB && z >= 0 && z < depthB)
                        childVoxelsB[INDEX(x,y,z,widthB,heightB,depthB)] = 2;
                }
            }
        }

        FloodFill(childVoxelsA, 1, widthA, heightA, depthA);
        FloodFill(childVoxelsB, 2, widthB, heightB, depthB);
            
    }
    Mesh DifferenceOfMeshes(const Mesh& a, const Mesh& b, float res = 16.0f) {
        boxA = GetBoundingBoxOfMesh(a); 
        boxB = GetBoundingBoxOfMesh(b); 
        
        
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
        
        if (recompute) {
            printf("Recompute\n");
            PrecomputeMeshData(a,b,res);
        }
        recompute = false;
        int dxA = (int)round((boxA.min.x - minX) * res);
        int dyA = (int)round((boxA.min.y - minY) * res);
        int dzA = (int)round((boxA.min.z - minZ) * res);

        int dxB = (int)round((boxB.min.x - minX) * res);
        int dyB = (int)round((boxB.min.y - minY) * res);
        int dzB = (int)round((boxB.min.z - minZ) * res);
        for (int z = 0; z < depthA && z + dzA < depth; z++) {
            for (int y = 0; y < heightA && y + dyA < height; y++) {
                memcpy(voxelsA + INDEX(dxA,y+dyA,z+dzA,width,height,depth),childVoxelsA + INDEX(0,y,z,widthA,heightA,depthA),std::min(widthA,width-dxA));
            }
        }

        for (int z = 0; z < depthB && z + dzB < depth; z++) {
            for (int y = 0; y < heightB && y + dyB < height; y++) {
                memcpy(voxelsB + INDEX(dxB,y+dyB,z+dzB,width,height,depth),childVoxelsB + INDEX(0,y,z,widthB,heightB,depthB),std::min(widthB,width-dxB));
            }
        }    
        printf("Flood filled\n");
        int voxelCount = 0;
        for (int z = 0; z < width*depth*height; z++) {
            if (voxelsA[z]==1 && voxelsB[z]==2) voxelCount++;
        }

        std::vector<float> vertices;
        std::vector<unsigned char> colors;
        Mesh cube = GenMeshCube(1.0f, 1.0f, 1.0f);
        vertices.reserve(voxelCount);
        colors.reserve(voxelCount);
        
        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);

                    int value = voxelsA[idx] | voxelsB[idx];
                    if (!(voxelsA[idx]==1 && voxelsB[idx]==2)) continue;
                    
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
                            if (nv == 3) continue;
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
        colors.shrink_to_fit();
        vertices.shrink_to_fit();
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
    Mesh IntersectMeshes(const Mesh& a, const Mesh& b) {
        Mesh out{};
        return out;
    }
    Mesh MergeMeshes(const Mesh& a, const Mesh& b, float res = 16.0f) {
        boxA = GetBoundingBoxOfMesh(a); 
        boxB = GetBoundingBoxOfMesh(b); 
        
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
        if (recompute) {
            PrecomputeMeshData(a,b,res);
        }
        int dxA = (int)round((boxA.min.x - minX) * res);
        int dyA = (int)round((boxA.min.y - minY) * res);
        int dzA = (int)round((boxA.min.z - minZ) * res);

        int dxB = (int)round((boxB.min.x - minX) * res);
        int dyB = (int)round((boxB.min.y - minY) * res);
        int dzB = (int)round((boxB.min.z - minZ) * res);
        for (int z = 0; z < depthA && z + dzA < depth; z++) {
            for (int y = 0; y < heightA && y + dyA < height; y++) {
                memcpy(voxelsA + INDEX(dxA,y+dyA,z+dzA,width,height,depth),childVoxelsA + INDEX(0,y,z,widthA,heightA,depthA),std::min(widthA,width-dxA));
            }
        }

        for (int z = 0; z < depthB && z + dzB < depth; z++) {
            for (int y = 0; y < heightB && y + dyB < height; y++) {
                memcpy(voxelsB + INDEX(dxB,y+dyB,z+dzB,width,height,depth),childVoxelsB + INDEX(0,y,z,widthB,heightB,depthB),std::min(widthB,width-dxB));
            }
        }
        std::vector<float> vertices;
        std::vector<unsigned char> colors;

        Mesh cube = GenMeshCube(1.0f, 1.0f, 1.0f);
        

        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    
                }
            }
        }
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
                            if (nv != 0) continue;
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
    void Clear() {
        delete left;
        delete right;
        if (uploadedMesh) {
            UnloadModel(model);
            uploadedMesh = false;
        }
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
        Primitive cube;
        cube.shape = SPHERE;
        cube.position = {0,0,0};
        cube.size = {2,2,2};
        cube.color = BLUE;
        Primitive ball;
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
        int frame = 0;
        while (!WindowShouldClose()) {
            BeginDrawing();
            rlEnableWireMode();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            DrawGrid(10,1);
            root->Clear();
            root2->Clear();
            ball.position = {0.8f,sin(float(frame)/10.0f),0.8f};
            root->left = MakeLeaf(cube);
            root->right = MakeLeaf(ball);

            root2->left = MakeLeaf(cube);
            root2->right = MakeLeaf(ball);
            root->GenMesh();
            root->Upload();
            root2->GenMesh();
            root2->Upload();
            root->RenderMesh({0,0,0});
            root2->RenderMesh({0,10,0});
            EndMode3D();
            rlDisableWireMode();
            DrawFPS(0,0);
            EndDrawing();
            frame++;
        }
    }
    ~App() {
        CloseWindow();
    }
};
int main() {
    App app;
    app.Run();
}