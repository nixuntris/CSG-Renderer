#include "raylib.h"
#include <vector>
#include <cstring>
#include <iostream>
#include <cinttypes>
#include <math.h>
#include "rlgl.h"
#include <queue>
#include "raymath.h"
#include <chrono>
#include <cstdio>
#include <intrin.h>
#define TIMER_START(name) auto name = std::chrono::steady_clock::now()
const bool outputTimers = false;
#define TIMER_END(name) if (outputTimers) printf(#name ": %.3f ms\n", \
    std::chrono::duration<double, std::milli>( \
    std::chrono::steady_clock::now() - name).count())
const Color colors[10] = {GRAY,BROWN,GREEN,RED,BLUE,YELLOW,DARKGREEN,BROWN};
#define INDEX(x, y, z, width, height, depth) ((x) + (y) * (width) + (z) * (width) * (height))
bool renderMeshes = true;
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
const int faces[6][3] = {
    {1,2,5}, // +X
    {0,4,3}, // -X
    {3,7,2}, // +Y
    {0,1,4}, // -Y
    {4,5,7}, // +Z
    {0,3,1}  // -Z
};
const int directions[6][3] = {
    {0,0,-1},
    {0,0,1},
    {-1,0,0}, 
    {1,0,0},
    {0,-1,0}, 
    {0,1,0}
};
#define PushBit(ID) do { \
    int idx = (ID); \
    uint64_t bit = 1ULL << (idx & 63); \
    int word = idx >> 6; \
    if ((occupancy[word] | visited[word]) & bit) break; \
    visited[word] |= bit; \
    q.push(idx); \
} while (0)
#define ReadBits(occupancy, id, words) ( \
    ((occupancy)[(id) >> 6] >> ((id) & 63)) | \
    ((((id) & 63) && (((id) >> 6) + 1 < (words))) ? \
    ((occupancy)[((id) >> 6) + 1] << (64 - ((id) & 63))) : 0ULL) \
)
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
    uint64_t *occupancyA;
    uint64_t *occupancyB;
    int widthB;
    int heightB;
    int depthB;
    int widthA;
    int heightA;
    int depthA;
    bool alreadyMeshed = false;
    bool alreadyGeneratedPrimitiveMesh = false;

    ~CSGNode() {
        Clear();

        MemFree(childVoxelsA);
        MemFree(childVoxelsB);
        MemFree(occupancyA);
        MemFree(occupancyB);
    }
    void PrecomputeMeshData(const Mesh& a, const Mesh& b, float res = 16.0f) {

        printf("Precompute\n");
        TIMER_START(precompute);
        auto FloodFill = [&](uint64_t* occupancy, uint8_t* voxels, uint8_t value, int width, int height, int depth) {

            int size = width * height * depth;
            int words = (size + 63) / 64;
            int slice = width * height;

            std::vector<uint64_t> visited(words, 0);
            std::queue<int> q;

            PushBit(size - 1);

            while (!q.empty()) {
                int id = q.front();
                q.pop();

                int x = id % width;
                int y = (id / width) % height;
                int z = id / slice;

                if (x + 1 < width)  PushBit(id + 1);
                if (x > 0)          PushBit(id - 1);
                if (y + 1 < height) PushBit(id + width);
                if (y > 0)          PushBit(id - width);
                if (z + 1 < depth)  PushBit(id + slice);
                if (z > 0)          PushBit(id - slice);
            }

            for (int i = 0; i < words; i++)
                occupancy[i] = ~visited[i];

            if (size & 63)
                occupancy[words - 1] &= (1ULL << (size & 63)) - 1;

            for (int i = 0; i < size; i++)
                voxels[i] = ((occupancy[i >> 6] >> (i & 63)) & 1ULL) * value;
        };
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
        
        occupancyA = (uint64_t*)MemAlloc((widthA*heightA*depthA+63)/64*sizeof(uint64_t));
        occupancyB = (uint64_t*)MemAlloc((widthB*heightB*depthB+63)/64*sizeof(uint64_t));
        childVoxelsA = (uint8_t*)MemAlloc(widthA*heightA*depthA);
        childVoxelsB = (uint8_t*)MemAlloc(widthB*heightB*depthB);

        alreadyMeshed = true;
        memset(childVoxelsA,0,widthA*heightA*depthA);
        memset(childVoxelsB,0,widthB*heightB*depthB);
        memset(occupancyA,0,(widthA*heightA*depthA+63)/64*sizeof(uint64_t));
        memset(occupancyB,0,(widthB*heightB*depthB+63)/64*sizeof(uint64_t));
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
                    if (x >= 0 && x < widthA && y >= 0 && y < heightA && z >= 0 && z < depthA) {
                        int id = INDEX(x,y,z,widthA,heightA,depthA);
                        occupancyA[id >> 6] |= 1ULL << (id & 63);
                    }
                        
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

                    if (x >= 0 && x < widthB && y >= 0 && y < heightB && z >= 0 && z < depthB) {
                        int id = INDEX(x,y,z,widthB,heightB,depthB);
                        occupancyB[id >> 6] |= 1ULL << (id & 63);

                    }
                }
            }
        }

        FloodFill(occupancyA,childVoxelsA, 1, widthA, heightA, depthA);
        FloodFill(occupancyB,childVoxelsB, 2, widthB, heightB, depthB);
        TIMER_END(precompute);
    }
    Mesh IntersectMeshes(const Mesh& a, const Mesh& b, float res = 16.0f) {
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

        uint8_t *voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxels[i] = 0;
        }

        if (recompute) {
            PrecomputeMeshData(a,b,res);
        }
        recompute = false;
        int dxA = (int)round((boxA.min.x - minX) * res);
        int dyA = (int)round((boxA.min.y - minY) * res);
        int dzA = (int)round((boxA.min.z - minZ) * res);

        int dxB = (int)round((boxB.min.x - minX) * res);
        int dyB = (int)round((boxB.min.y - minY) * res);
        int dzB = (int)round((boxB.min.z - minZ) * res);int startX = std::max(dxA, dxB);
        int startY = std::max(dyA, dyB);
        int startZ = std::max(dzA, dzB);

        int endX = std::min(width,  std::min(dxA + widthA, dxB + widthB));
        int endY = std::min(height, std::min(dyA + heightA, dyB + heightB));
        int endZ = std::min(depth,  std::min(dzA + depthA, dzB + depthB));

        int wordsA = (widthA*heightA*depthA+63)/64;
        int wordsB = (widthB*heightB*depthB+63)/64;

        int voxelCount = 0;

        for (int z = startZ; z < endZ; z++) {
            for (int y = startY; y < endY; y++) {
                for (int x = startX; x < endX; x += 64) {
                    int idA = INDEX(x-dxA,y-dyA,z-dzA,widthA,heightA,depthA);
                    int idB = INDEX(x-dxB,y-dyB,z-dzB,widthB,heightB,depthB);

                    uint64_t mask = ReadBits(occupancyA,idA,wordsA)
                                & ReadBits(occupancyB,idB,wordsB);

                    int remaining = endX - x;

                    if (remaining < 64)
                        mask &= (1ULL << remaining) - 1;

                    voxelCount += __popcnt64(mask);

                    int idx = INDEX(x,y,z,width,height,depth);

                    while (mask) {
                        unsigned long bit;
                        _BitScanForward64(&bit, mask);

                        voxels[idx + bit] = 3;

                        mask &= mask - 1;
                    }
                }
            }
        }
        TIMER_START(mesh_differential);


        Mesh out{};

        if (renderMeshes) {
            int voxelCount = 0;
            for (int z = 0; z < width*depth*height; z++) {
                voxelCount+=(voxels[z]==3);
            }

            uint8_t* faceChecks = (uint8_t*)MemAlloc(voxelCount); 
            memset(faceChecks,0,voxelCount);
            int voxelCounter = 0;
            int faceCount = 0;
            int slice = width * height;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);

                        if (voxels[idx] != 3) continue;

                        uint8_t mask =
                            ((x == width-1  || voxels[idx+1]     != 3) << 0) |
                            ((x == 0        || voxels[idx-1]     != 3) << 1) |
                            ((y == height-1 || voxels[idx+width] != 3) << 2) |
                            ((y == 0        || voxels[idx-width] != 3) << 3) |
                            ((z == depth-1  || voxels[idx+slice] != 3) << 4) |
                            ((z == 0        || voxels[idx-slice] != 3) << 5);

                        faceChecks[voxelCounter++] = mask;
                        faceCount += __popcnt(mask);
                    }
                }
            }
            out.vertexCount = faceCount*3;
            out.triangleCount = faceCount;

            if (out.vertexCount == 0) {
                MemFree(faceChecks);
                MemFree(voxels);
                return out;
            }

            out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
            out.colors = (unsigned char*)MemAlloc(out.vertexCount);
            voxelCounter = 0;
            int verticeId = 0;
            int colorId = 0;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);
                        int value = voxels[idx];
                        if (voxels[idx]!=3) continue;

                        if (value == 0) continue;
                        for (int f = 0; f < 6; f++) {
                            if (faceChecks[voxelCounter] & (1u<<f)) {
                                int v0 = faces[f][0];

                                for (int i = 0; i < 3; i++) {
                                    int v = faces[f][i];

                                    out.vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res - offsetX;
                                    out.vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res - offsetY;
                                    out.vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res - offsetZ;

                                    out.colors[colorId++] = 4;
                                }
                            }
                        }
                        voxelCounter++;
                    }
                }
            }
            MemFree(faceChecks);

            TIMER_END(mesh_differential);

        }
        MemFree(voxels);    
        return out;
    }
    Mesh DifferenceOfMeshes(const Mesh& a, const Mesh& b, float res=16.0f) {
        TIMER_START(generate_voxelized_csg);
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

        uint8_t *voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxels[i] = 0;
        }

        if (recompute) {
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
                memcpy(voxels + INDEX(dxA,y+dyA,z+dzA,width,height,depth),childVoxelsA + INDEX(0,y,z,widthA,heightA,depthA),std::min(widthA,width-dxA));
            }
        }

        for (int z = 0; z < depthB && z + dzB < depth; z++) {
            for (int y = 0; y < heightB && y + dyB < height; y++) {
                uint8_t *dst = voxels + INDEX(dxB,y+dyB,z+dzB,width,height,depth);
                uint8_t *src = childVoxelsB + INDEX(0,y,z,widthB,heightB,depthB);

                for (int x = 0; x < std::min(widthB,width-dxB); x++) dst[x] |= src[x];
            }
        }  
        
        TIMER_END(generate_voxelized_csg);
        Mesh out{};
        if (renderMeshes) {

            TIMER_START(mesh_differential);
            int voxelCount = 0;
            for (int z = 0; z < width*depth*height; z++) {
                voxelCount+=(voxels[z]==1);
            }

            uint8_t* faceChecks = (uint8_t*)MemAlloc(voxelCount); 
            memset(faceChecks,0,voxelCount);
            int voxelCounter = 0;
            int faceCount = 0;
            int slice = width * height;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);

                        if (voxels[idx] != 1) continue;

                        uint8_t mask =
                            ((x == width-1  || voxels[idx+1]     != 1) << 0) |
                            ((x == 0        || voxels[idx-1]     != 1) << 1) |
                            ((y == height-1 || voxels[idx+width] != 1) << 2) |
                            ((y == 0        || voxels[idx-width] != 1) << 3) |
                            ((z == depth-1  || voxels[idx+slice] != 1) << 4) |
                            ((z == 0        || voxels[idx-slice] != 1) << 5);

                        faceChecks[voxelCounter++] = mask;
                        faceCount += __popcnt(mask);
                    }
                }
            }

            out.vertexCount = faceCount*3;
            out.triangleCount = faceCount;

            if (out.vertexCount == 0) {
                MemFree(faceChecks);
                MemFree(voxels);
                return out;
            }

            out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
            out.colors = (unsigned char*)MemAlloc(out.vertexCount);
            voxelCounter = 0;
            int verticeId = 0;
            int colorId = 0;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);
                        int value = voxels[idx];
                        if (voxels[idx]!=1) continue;

                        if (value == 0) continue;
                        Color color = {a.colors[0],a.colors[1],a.colors[2],a.colors[3]};
                        for (int f = 0; f < 6; f++) {
                            if (faceChecks[voxelCounter] & (1u<<f)) {
                                int v0 = faces[f][0];

                                for (int i = 0; i < 3; i++) {
                                    int v = faces[f][i];

                                    out.vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res - offsetX;
                                    out.vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res - offsetY;
                                    out.vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res - offsetZ;

                                    out.colors[colorId++] = color.r;
                                }
                            }
                        }
                        voxelCounter++;
                    }
                }
            }
            MemFree(faceChecks);
            TIMER_END(mesh_differential);
        }
        MemFree(voxels);
        return out;
    }
    Mesh MergeMeshes(const Mesh& a, const Mesh& b, float res = 16.0f) {
        TIMER_START(begin_the_merge);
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
        uint8_t *voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        memset(voxels,0,width*height*depth);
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
                memcpy(voxels + INDEX(dxA,y+dyA,z+dzA,width,height,depth),childVoxelsA + INDEX(0,y,z,widthA,heightA,depthA),std::min(widthA,width-dxA));
            }
        }

        for (int z = 0; z < depthB && z + dzB < depth; z++) {
            for (int y = 0; y < heightB && y + dyB < height; y++) {
                uint8_t *dst = voxels + INDEX(dxB,y+dyB,z+dzB,width,height,depth);
                uint8_t *src = childVoxelsB + INDEX(0,y,z,widthB,heightB,depthB);

                for (int x = 0; x < std::min(widthB,width-dxB); x++) dst[x] |= src[x];
            }
        }  
        TIMER_END(begin_the_merge);
        Mesh out{};
        if (renderMeshes) {
            TIMER_START(mesh_merge);
            int voxelCount = 0;
            for (int z = 0; z < width*depth*height; z++) {
                voxelCount+=(voxels[z]!=0);
            }

            uint8_t* faceChecks = (uint8_t*)MemAlloc(voxelCount); 
            memset(faceChecks,0,voxelCount);
            int voxelCounter = 0;
            int faceCount = 0;
            int slice = width * height;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);

                        if (voxels[idx] == 0) continue;

                        uint8_t mask =
                            ((x == width-1  || voxels[idx+1]     == 0) << 0) |
                            ((x == 0        || voxels[idx-1]     == 0) << 1) |
                            ((y == height-1 || voxels[idx+width] == 0) << 2) |
                            ((y == 0        || voxels[idx-width] == 0) << 3) |
                            ((z == depth-1  || voxels[idx+slice] == 0) << 4) |
                            ((z == 0        || voxels[idx-slice] == 0) << 5);

                        faceChecks[voxelCounter++] = mask;
                        faceCount += __popcnt(mask);
                    }
                }
            }

            out.vertexCount = faceCount*3;
            out.triangleCount = faceCount;

            if (out.vertexCount == 0) {
                MemFree(faceChecks);
                MemFree(voxels);
                return out;
            }

            out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
            out.colors = (unsigned char*)MemAlloc(out.vertexCount);
            voxelCounter = 0;
            int verticeId = 0;
            int colorId = 0;
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);
                        int value = voxels[idx];

                        if (value == 0) continue;
                        Color color = {b.colors[0],b.colors[1],b.colors[2],b.colors[3]};
                        if (voxels[idx]==1) color = {a.colors[0],a.colors[1],a.colors[2],a.colors[3]};

                        for (int f = 0; f < 6; f++) {
                            if (faceChecks[voxelCounter] & (1u<<f)) {
                                int v0 = faces[f][0];

                                for (int i = 0; i < 3; i++) {
                                    int v = faces[f][i];

                                    out.vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res - offsetX;
                                    out.vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res - offsetY;
                                    out.vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res - offsetZ;

                                    out.colors[colorId++] = 2;
                                }
                            }
                        }
                        voxelCounter++;
                    }
                }
            }
            MemFree(faceChecks);
            TIMER_END(mesh_merge);
        }

        MemFree(voxels);
        return out;
    }
    void GenMesh(float res=16.0f) {
        if (isLeaf) {
            if (!alreadyGeneratedPrimitiveMesh) {
                alreadyGeneratedPrimitiveMesh = true;
                switch (primitive.shape) {
                    case SPHERE:
                        mesh = GenMeshSphere(primitive.size.x, 32, 32);
                        break;
                    case BOX:
                        mesh = GenMeshCube(primitive.size.x, primitive.size.y, primitive.size.z);
                        break;
                    case CYLINDER:
                        mesh = GenMeshCylinder(primitive.size.x, primitive.size.y, 16);
                        break;
                    case TORUS:
                        mesh = GenMeshTorus(primitive.size.x, primitive.size.y, 16, 32);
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

        }
        if (left)  left->GenMesh(res);
        if (right) right->GenMesh(res);
        if (left && right) {
            switch (op) {
                case UNION:
                    mesh = MergeMeshes(left->mesh, right->mesh,res);
                    break;
                case DIFFERENCE:
                    mesh = DifferenceOfMeshes(left->mesh, right->mesh,res);
                    break;
                case INTERSECTION:
                    mesh = IntersectMeshes(left->mesh, right->mesh,res);
                    break;
            }
        }
        else if (left)  mesh = left->mesh;
        else if (right) mesh = right->mesh;
    }
    void Upload(Shader shader) {
        if (!renderMeshes) return;
        if (uploadedMesh || mesh.vertexCount == 0)
            return;

        if (mesh.vaoId == 0) {
            uint8_t* indices = mesh.colors;
            mesh.colors = nullptr;

            UploadMesh(&mesh, false);

            rlEnableVertexArray(mesh.vaoId);

            mesh.vboId[3] = rlLoadVertexBuffer(indices, mesh.vertexCount, false);

            rlEnableVertexBuffer(mesh.vboId[3]);
            rlSetVertexAttribute(3, 1, RL_UNSIGNED_BYTE, false, 0, 0);
            rlEnableVertexAttribute(3);

            rlDisableVertexBuffer();
            rlDisableVertexArray();

            mesh.colors = indices;
        }

        model = LoadModelFromMesh(mesh);
        model.materials[0].shader = shader;
        uploadedMesh = true;
    }
    inline void RenderMesh(Vector3 position) {
        if (uploadedMesh && renderMeshes)
            DrawModel(model, position, 1.0f, WHITE);
    }
    void Clear() {
        delete left;
        delete right;
        left = right = nullptr;

        if (uploadedMesh)
            UnloadModel(model);
        else if (mesh.vertices)
            UnloadMesh(mesh);

        mesh = {};
        model = {};
        uploadedMesh = false;
        alreadyGeneratedPrimitiveMesh = false;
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
void CustomTraceLog(int msgType, const char *text, va_list args) {} //force raylib into STAYING QUIET

class App {
    Camera camera;
    public:
    Shader shader;
    App(int width=1280, int height=720) {
        InitWindow(width,height,"a");
        this->camera.position = {10,10,10};
        this->camera.target = {0,0,0};
        this->camera.up = {0,1,0};
        this->camera.fovy = 90;
        this->camera.projection = CAMERA_PERSPECTIVE;
        DisableCursor();
        SetTraceLogCallback(CustomTraceLog);
        this->shader = LoadShader("mesh.vs", "mesh.fs");
    }
    void Run() {
        Primitive center = {};
        center.shape = SPHERE;
        center.position = {0,0,0};
        center.size = {2,2,2};
        center.color = BLUE;

        Primitive ball = {};
        ball.shape = SPHERE;
        ball.size = {1.2f,1.2f,1.2f};
        ball.color = RED;

        Primitive box = {};
        box.shape = BOX;
        box.position = {0,0,0};
        box.size = {3,3,3};
        box.color = GREEN;

        Primitive cylinder = {};
        cylinder.shape = CYLINDER;
        cylinder.position = {0,-2,0};
        cylinder.size = {1,4,1};
        cylinder.color = YELLOW;

        Primitive torus = {};
        torus.shape = TORUS;
        torus.position = {0,0,0};
        torus.size = {0.4f,2.0f,0.4f};
        torus.color = PURPLE;

        CSGNode* root[16];

        for (int i = 0; i < 16; i++) {
            root[i] = MakeOp(INTERSECTION, nullptr, nullptr);
            root[i]->parentNode = true;
        }

        int frame = 0;
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);

            float t = (float)GetTime();
            int triangles = 0;

            for (int i = 0; i < 16; i++) {
                
                root[i]->Clear();

                float angle = t + i * PI * 0.5f;
                float radius = 1.8f + sinf(t * 2.0f) * 0.4f;

                ball.position = {
                    cosf(angle) * radius,
                    sinf(t * 2.0f + i * PI) * 0.8f,
                    sinf(angle) * radius
                };

                cylinder.position = {
                    cosf(angle) * 1.2f,
                    -2.0f + sinf(t) * 0.5f,
                    sinf(angle) * 1.2f
                };

                torus.position = {
                    cosf(angle) * 0.8f,
                    sinf(t * 1.5f) * 0.8f,
                    sinf(angle) * 0.8f
                };

                Vector3 position = {0,0,0};

                switch (i) {
                    case 0:
                    case 1:
                    case 2:
                    case 3:
                        root[i]->op = INTERSECTION;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(ball);
                        break;
                    case 4:
                        root[i]->op = DIFFERENCE;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(ball);
                        position = {6,0,0};
                        break;
                    case 5:
                        root[i]->op = UNION;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(ball);
                        position = {-6,0,0};
                        break;
                    case 6:
                        root[i]->op = DIFFERENCE;
                        root[i]->left = MakeLeaf(box);
                        root[i]->right = MakeLeaf(cylinder);
                        position = {0,0,6};
                        break;
                    case 7:
                        root[i]->op = INTERSECTION;
                        root[i]->left = MakeLeaf(box);
                        root[i]->right = MakeLeaf(ball);
                        position = {0,0,-6};
                        break;
                    case 8:
                        root[i]->op = UNION;
                        root[i]->left = MakeLeaf(box);
                        root[i]->right = MakeLeaf(cylinder);
                        position = {6,0,6};
                        break;
                    case 9:
                        root[i]->op = DIFFERENCE;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(cylinder);
                        position = {-6,0,6};
                        break;
                    case 10:
                        root[i]->op = INTERSECTION;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(cylinder);
                        position = {6,0,-6};
                        break;
                    case 11:
                        root[i]->op = UNION;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(torus);
                        position = {-6,0,-6};
                        break;
                    case 12:
                        root[i]->op = DIFFERENCE;
                        root[i]->left = MakeLeaf(box);
                        root[i]->right = MakeLeaf(torus);
                        position = {12,0,0};
                        break;
                    case 13:
                        root[i]->op = INTERSECTION;
                        root[i]->left = MakeLeaf(center);
                        root[i]->right = MakeLeaf(torus);
                        position = {-12,0,0};
                        break;
                    case 14:
                        root[i]->op = UNION;
                        root[i]->left = MakeLeaf(torus);
                        root[i]->right = MakeLeaf(ball);
                        position = {0,0,12};
                        break;
                    case 15:
                        root[i]->op = DIFFERENCE;
                        root[i]->left = MakeLeaf(torus);
                        root[i]->right = MakeLeaf(ball);
                        position = {0,0,-12};
                        break;
                }

                root[i]->GenMesh(16);
                root[i]->Upload(shader);

                triangles += root[i]->mesh.triangleCount;

                if (renderMeshes) root[i]->RenderMesh(position);
            }

            frame++;
            EndMode3D();
            DrawFPS(0,0);
            EndDrawing();
        }

        for (int i = 0; i < 16; i++)
            delete root[i];
    }
    ~App() {
        CloseWindow();
    }
};
int main() {
    App *app = new App;

    app->Run();
}