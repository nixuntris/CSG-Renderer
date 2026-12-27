#pragma once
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
#include "CustomModels.hpp"
#include "Chunk.hpp"

#define TIMER_START(name) auto name = std::chrono::steady_clock::now()
const bool outputTimers = true;
#define TIMER_END(name) if (outputTimers) printf(#name ": %.3f ms\n", \
    std::chrono::duration<double, std::milli>( \
    std::chrono::steady_clock::now() - name).count())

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
    Vector3 position;
    bool uploadedMesh = false;
    bool parentNode = false;
    bool recompute = true;
    uint8_t *childVoxelsA = nullptr;
    uint8_t *childVoxelsB = nullptr;
    BoundingBox boxA; 
    BoundingBox boxB;
    
    //occupancy masks

    uint64_t *occupancyA;
    uint64_t *occupancyB;
    
    int widthB;
    int heightB;
    int depthB;
    int widthA;
    int heightA;
    int depthA;
    int width; //total
    int height;
    int depth;
    bool alreadyMeshed = false;
    bool alreadyGeneratedPrimitiveMesh = false;
    uint8_t *voxels;
    ~CSGNode() {
        Clear();

        MemFree(childVoxelsA);
        MemFree(childVoxelsB);
        MemFree(occupancyA);
        MemFree(occupancyB);
    }
    void PrecomputeMeshData(const Mesh& a, const Mesh& b, World *world, float res = 16.0f) {
        //not sure if the cache is worth it performance wise tbh
        auto LoadCache = [&](CSGNode* node, uint64_t* occupancy, uint8_t* voxels, int width, int height, int depth, uint8_t value) {

            if (!node->isLeaf) return false;

            PrimitiveKey key{
                node->primitive.shape,
                node->primitive.size,
                res
            };

            auto it = world->cachedPrimitives.find(key);
            if (it == world->cachedPrimitives.end()) return false;

            const auto& cache = it->second;

            if (!cache.exists) return false;
            if (cache.width != width || cache.height != height || cache.depth != depth)
                return false;

            int size = width*height*depth;

            memcpy(occupancy, cache.occupancy.data(), ((size+63)/64)*sizeof(uint64_t));

            if (value == 1)
                memcpy(voxels, cache.voxels.data(), size);
            else
                for (int i = 0; i < size; i++)
                    voxels[i] = cache.voxels[i]*value;

            return true;
        };

        auto SaveCache = [&](CSGNode* node, uint64_t* occupancy, uint8_t* voxels, int width, int height, int depth, uint8_t value) {

            if (!node->isLeaf) return;

            PrimitiveKey key{
                node->primitive.shape,
                node->primitive.size,
                res
            };

            auto& cache = world->cachedPrimitives[key];

            int size = width*height*depth;

            cache.width = width;
            cache.height = height;
            cache.depth = depth;

            cache.occupancy.assign(occupancy, occupancy+(size+63)/64);

            if (value == 1)
                cache.voxels.assign(voxels, voxels+size);
            else {
                cache.voxels.resize(size);

                for (int i = 0; i < size; i++)
                    cache.voxels[i] = voxels[i] != 0;
            }

            cache.exists = true;
        };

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

        float offsetXA = -boxA.min.x;
        float offsetYA = -boxA.min.y;
        float offsetZA = -boxA.min.z;

        widthB  = (int)std::ceil((boxB.max.x - boxB.min.x) * res) + 3;
        heightB = (int)std::ceil((boxB.max.y - boxB.min.y) * res) + 3;
        depthB  = (int)std::ceil((boxB.max.z - boxB.min.z) * res) + 3;

        float offsetXB = -boxB.min.x;
        float offsetYB = -boxB.min.y;
        float offsetZB = -boxB.min.z;

        if (alreadyMeshed) {
            MemFree(childVoxelsA);
            MemFree(childVoxelsB);
            MemFree(occupancyA);
            MemFree(occupancyB);
        }

        int sizeA = widthA*heightA*depthA;
        int sizeB = widthB*heightB*depthB;

        occupancyA = (uint64_t*)MemAlloc((sizeA+63)/64*sizeof(uint64_t));
        occupancyB = (uint64_t*)MemAlloc((sizeB+63)/64*sizeof(uint64_t));
        childVoxelsA = (uint8_t*)MemAlloc(sizeA);
        childVoxelsB = (uint8_t*)MemAlloc(sizeB);

        alreadyMeshed = true;

        if (!LoadCache(left,occupancyA,childVoxelsA,widthA,heightA,depthA,1)) {

            memset(occupancyA,0,(sizeA+63)/64*sizeof(uint64_t));

            for (int i = 0; i < a.vertexCount/3; i++) {
                Vector3 pointA = {a.vertices[(i*3)*3]   + offsetXA, a.vertices[(i*3)*3+1]   + offsetYA, a.vertices[(i*3)*3+2]   + offsetZA};
                Vector3 pointB = {a.vertices[(i*3+1)*3] + offsetXA, a.vertices[(i*3+1)*3+1] + offsetYA, a.vertices[(i*3+1)*3+2] + offsetZA};
                Vector3 pointC = {a.vertices[(i*3+2)*3] + offsetXA, a.vertices[(i*3+2)*3+1] + offsetYA, a.vertices[(i*3+2)*3+2] + offsetZA};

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

            FloodFill(occupancyA,childVoxelsA,1,widthA,heightA,depthA);
            SaveCache(left,occupancyA,childVoxelsA,widthA,heightA,depthA,1);
        }

        if (!LoadCache(right,occupancyB,childVoxelsB,widthB,heightB,depthB,2)) {

            memset(occupancyB,0,(sizeB+63)/64*sizeof(uint64_t));

            for (int i = 0; i < b.vertexCount/3; i++) {
                Vector3 pointA = {b.vertices[(i*3)*3]   + offsetXB, b.vertices[(i*3)*3+1]   + offsetYB, b.vertices[(i*3)*3+2]   + offsetZB};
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

            FloodFill(occupancyB,childVoxelsB,2,widthB,heightB,depthB);
            SaveCache(right,occupancyB,childVoxelsB,widthB,heightB,depthB,2);
        }

        recompute = false;
    }
    inline int FaceCull(uint8_t*faceChecks, int voxelCount, uint8_t compareValue) {
        
        memset(faceChecks,0,voxelCount);
        int voxelCounter = 0;
        int faceCount = 0;
        int slice = width * height;
        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);
                    if (voxels[idx] != compareValue) continue;
                    uint8_t mask =
                        ((x == width-1  || voxels[idx+1]     != compareValue) << 0) |
                        ((x == 0        || voxels[idx-1]     != compareValue) << 1) |
                        ((y == height-1 || voxels[idx+width] != compareValue) << 2) |
                        ((y == 0        || voxels[idx-width] != compareValue) << 3) |
                        ((z == depth-1  || voxels[idx+slice] != compareValue) << 4) |
                        ((z == 0        || voxels[idx-slice] != compareValue) << 5);
                    faceChecks[voxelCounter++] = mask;
                    faceCount += __popcnt(mask);
                }
            }
        }
        return faceCount;
    }
    inline void SpawnFaces(uint8_t *faceChecks, Mesh *out, Color color, int faceCount, int offsetX, int offsetY, int offsetZ, uint8_t compareValue, float res=16.0f) {
        
        out->vertexCount = faceCount*3;
        out->triangleCount = faceCount;
        out->vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
        out->colors = (unsigned char*)MemAlloc(out->vertexCount * 4);
        int voxelCounter = 0;
        int verticeId = 0;
        int colorId = 0;
        for (int z = 0; z < depth; z++) {
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    int idx = INDEX(x,y,z,width,height,depth);
                    int value = voxels[idx];
                    if (voxels[idx]!=compareValue) continue;
                    
                    if (value == 0) continue;
                    for (int f = 0; f < 6; f++) {
                        if (faceChecks[voxelCounter] & (1u<<f)) {
                            int v0 = faces[f][0];

                            for (int i = 0; i < 3; i++) {
                                int v = faces[f][i];

                                out->vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res - offsetX;
                                out->vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res - offsetY;
                                out->vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res - offsetZ;

                                out->colors[colorId++] = color.r;
                                out->colors[colorId++] = color.g;
                                out->colors[colorId++] = color.b;
                                out->colors[colorId++] = color.a;
                            }
                        }
                    }
                    voxelCounter++;
                }
            }
        }
    }
    Mesh IntersectMeshes(const Mesh& a, const Mesh& b, World *world, bool generateMeshData=false,float res = 16.0f) {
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
        this->width  = (int)std::ceil((maxX - minX) * res) + 3;
        this->height = (int)std::ceil((maxY - minY) * res) + 3;
        this->depth  = (int)std::ceil((maxZ - minZ) * res) + 3;

        voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxels[i] = 0;
        }

        if (recompute) {
            PrecomputeMeshData(a,b,world,res);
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

        Mesh out{};

        if (generateMeshData) {
            int voxelCount = 0;
            for (int z = 0; z < width*depth*height; z++) {
                voxelCount+=(voxels[z]==3);
            }
            uint8_t* faceChecks = (uint8_t*)MemAlloc(voxelCount);
            
            int faceCount = FaceCull(faceChecks,voxelCount, 3); 
            
            SpawnFaces(faceChecks,&out,{a.colors[0],a.colors[1],a.colors[2],a.colors[3]},faceCount,offsetX,offsetY,offsetZ,3,res);

            if (out.vertexCount == 0) {
                MemFree(faceChecks);
                return out;
            }

            MemFree(faceChecks);


        }
        return out;
    }
    Mesh DifferenceOfMeshes(const Mesh& a, const Mesh& b, World *world, bool generateMeshData=false, float res=16.0f) {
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
        this->width  = (int)std::ceil((maxX - minX) * res) + 3;
        this->height = (int)std::ceil((maxY - minY) * res) + 3;
        this->depth  = (int)std::ceil((maxZ - minZ) * res) + 3;

        voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        for (int i = 0; i < int(width)*int(height)*int(depth); i++) {
            voxels[i] = 0;
        }

        if (recompute) {
            PrecomputeMeshData(a,b,world,res);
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
        Mesh out{};
        if (generateMeshData) {

            int voxelCount = 0;
            for (int z = 0; z < width*depth*height; z++) {
                voxelCount+=(voxels[z]==1);
            }

            uint8_t* faceChecks = (uint8_t*)MemAlloc(voxelCount); 
            
            int faceCount = FaceCull(faceChecks,voxelCount,1); 
            SpawnFaces(faceChecks,&out,{a.colors[0],a.colors[1],a.colors[2],a.colors[3]},faceCount,offsetX,offsetY,offsetZ, 1,res);
            if (out.vertexCount == 0) {
                MemFree(faceChecks);
                return out;
            }
            MemFree(faceChecks);
        }
        return out;
    }
    Mesh MergeMeshes(const Mesh& a, const Mesh& b, World *world, bool generateMeshData=false, float res = 16.0f) { //can't use the abstracted parts since it has very different face culling logic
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
        this->width  = (int)std::ceil((maxX - minX) * res) + 3;
        this->height = (int)std::ceil((maxY - minY) * res) + 3;
        this->depth  = (int)std::ceil((maxZ - minZ) * res) + 3;
        voxels = (uint8_t*)MemAlloc(int(width)*int(height)*int(depth));
        memset(voxels,0,width*height*depth);
        if (recompute) {
            PrecomputeMeshData(a,b,world,res);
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
        Mesh out{};
       if (parentNode && world) {
           int ox = round((position.x + minX) * res) + mwx*16;
           int oy = round((position.y + minY) * res) + mwy*16;
           int oz = round((position.z + minZ) * res) + mwz*16;
           auto GetColorIndex = [](unsigned char* c) -> uint8_t {
                for (int i = 0; i < 16; i++) {
                    if (colors[i].r == c[0] &&
                        colors[i].g == c[1] &&
                        colors[i].b == c[2])
                        return i+1;
                }
                return 3;
            };

            uint8_t colorA = GetColorIndex(a.colors);
            uint8_t colorB = GetColorIndex(b.colors);
            for (int z = 0; z < depth; z++) {
                for (int y = 0; y < height; y++) {
                   for (int x = 0; x < width; x++) {
                        int idx = INDEX(x,y,z,width,height,depth);

                        if (!voxels[idx]) continue;
                        if (!world->chunks[(ox+x)>>5][(oy+y)>>5][(oz+z)>>5].hasAllocatedData) {
                            world->chunks[(ox+x)>>5][(oy+y)>>5][(oz+z)>>5].Allocate();
                        }
                        if ((x+ox) >= mwx*32 || (y+oy) >= mwy *32 || (z+oz) >= mwz*32 ) continue;
                        world->chunks[(ox+x)>>5][(oy+y)>>5][(oz+z)>>5].voxels[((x+ox) & 31) + (((y+oy) & 31) << 5) + (((z+oz) & 31) << 10)] = voxels[idx] == 1 ? colorA : colorB;
                    }
                }  
            }
        }
        if (generateMeshData && parentNode) {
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
                return out;
            }

            out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
            out.colors = (unsigned char*)MemAlloc(out.vertexCount * 4);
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

                                    out.colors[colorId++] = color.r;
                                    out.colors[colorId++] = color.g;
                                    out.colors[colorId++] = color.b;
                                    out.colors[colorId++] = color.a;
                                }
                            }
                        }
                        voxelCounter++;
                    }
                }
            }
            MemFree(faceChecks);
        }

        return out;
    }
    void GenMesh(World*world, float res=16.0f, bool generateMeshData=false) {
        if (isLeaf) {
            if (!alreadyGeneratedPrimitiveMesh) {
                alreadyGeneratedPrimitiveMesh = true;
                switch (primitive.shape) {
                    case SPHERE:
                        mesh = SpawnMeshSphere(primitive.size.x, 32, 32);
                        break;
                    case BOX:
                        mesh = SpawnMeshCube(primitive.size.x, primitive.size.y, primitive.size.z);
                        break;
                    case CYLINDER:
                        mesh = SpawnMeshCylinder(primitive.size.x, primitive.size.y, 16);
                        break;
                    case TORUS:
                        mesh = SpawnMeshTorus(primitive.size.x, primitive.size.y, 16, 32);
                        break;
                    case CONE:
                        mesh = SpawnMeshCone(primitive.size.x, primitive.size.y, 24);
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
        if (left) left->GenMesh(world,res,generateMeshData);
        if (right) right->GenMesh(world,res,generateMeshData);
        if (left && right) {
            switch (op) {
                case UNION:
                    mesh = MergeMeshes(left->mesh, right->mesh,world,generateMeshData,res);
                    break;
                case DIFFERENCE:
                    mesh = DifferenceOfMeshes(left->mesh, right->mesh,world,generateMeshData,res);
                    break;
                case INTERSECTION:
                    mesh = IntersectMeshes(left->mesh, right->mesh,world,generateMeshData,res);
                    break;
            }
        }
        else if (left)  mesh = left->mesh;
        else if (right) mesh = right->mesh;
    }
    void Upload(Shader shader) {
        if (uploadedMesh || mesh.vertexCount == 0)
            return;

        if (mesh.vaoId == 0)
            UploadMesh(&mesh, false);

        model = LoadModelFromMesh(mesh);
        model.materials[0].shader = shader;
        uploadedMesh = true;
    }
    inline void RenderMesh(Vector3 position) {
        if (uploadedMesh)
            DrawModel(model, position, 1.0f, WHITE);
    }
    void Clear() {
        delete left;
        delete right;
        left = right = nullptr;
        
        delete voxels;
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