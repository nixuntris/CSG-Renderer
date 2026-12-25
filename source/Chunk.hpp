#pragma once
#include <cinttypes>
#include <map>
#include "CustomModels.hpp"
const int mwx = 100;
const int mwy = 32;
const int mwz = 100;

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
const Color colors[256] = {
    GRAY,
    BROWN,
    GREEN,
    RED,
    BLUE,
    YELLOW,
    DARKGREEN,
    DARKBROWN,
    WHITE,
    LIGHTGRAY,
    DARKGRAY,
    LIME,
    BEIGE,
    ORANGE,
    PURPLE,
    SKYBLUE
};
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

struct PrimitiveKey {
    PRIMITIVE_TYPE shape;
    Vector3 size;
    float resolution;

    bool operator<(const PrimitiveKey& other) const {
        return std::tie(shape, size.x, size.y, size.z, resolution) <
               std::tie(other.shape, other.size.x, other.size.y, other.size.z, other.resolution);
    }
};

struct CachedPrimitiveData {
    bool exists = false;
};
class Chunk {
    public:
    uint8_t *voxels; //each chunk is 32^3
    bool hasAllocatedData;
    Mesh mesh;
    Model model;
    uint8_t filledOut = 0;
    uint32_t occupancyMaskLeft; // X-
    uint32_t occupancyMaskRight; // X+
    uint32_t occupancyMaskBottom; // Y-
    uint32_t occupancyMaskTop; // Y+
    uint32_t occupancyMaskBack; // Z-
    uint32_t occupancyMaskFront; // Z+
    
    void Allocate() {
        if (hasAllocatedData) return;
        voxels = (uint8_t*)MemAlloc(32*32*32);
        memset(voxels,0,32*32*32);
        
        hasAllocatedData = true;
    }
    void Deallocate() {
        if (!hasAllocatedData) return;
        hasAllocatedData = false;
        free(voxels);
    }
    inline int FaceCull(uint8_t* faceChecks, uint32_t left, uint32_t right, uint32_t bottom, uint32_t top, uint32_t back, uint32_t front) {
        int faceCount = 0;

        for (int z = 0; z < 32; z++) {
            for (int y = 0; y < 32; y++) {
                for (int x = 0; x < 32; x++) {
                    int idx = x + y*32 + z*1024;

                    if (voxels[idx] == 0) {
                        faceChecks[idx] = 0;
                        continue;
                    }

                    uint8_t mask =
                        ((x == 31 ? !(right  & (1u << z)) : voxels[idx+1]    == 0) << 0) |
                        ((x == 0  ? !(left   & (1u << z)) : voxels[idx-1]    == 0) << 1) |
                        ((y == 31 ? !(top    & (1u << z)) : voxels[idx+32]   == 0) << 2) |
                        ((y == 0  ? !(bottom & (1u << z)) : voxels[idx-32]   == 0) << 3) |
                        ((z == 31 ? !(front  & (1u << y)) : voxels[idx+1024] == 0) << 4) |
                        ((z == 0  ? !(back   & (1u << y)) : voxels[idx-1024] == 0) << 5);

                    faceChecks[idx] = mask;
                    faceCount += __popcnt(mask);
                }
            }
        }

        return faceCount;
    }
    inline void SpawnFaces(uint8_t* faceChecks, int faceCount, float res=8.0f) {
        Mesh out{};
        if (faceCount == 0) return;

        out.vertexCount = faceCount*3;
        out.triangleCount = faceCount;
        out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
        out.colors = (unsigned char*)MemAlloc(out.vertexCount*4);

        int verticeId = 0;
        int colorId = 0;

        for (int z = 0; z < 32; z++) {
            for (int y = 0; y < 32; y++) {
                for (int x = 0; x < 32; x++) {
                    int idx = x + y*32 + z*1024;

                    uint8_t mask = faceChecks[idx];
                    if (!mask) continue;

                    Color color = colors[voxels[idx]-1];

                    for (int f = 0; f < 6; f++) {
                        if (mask & (1u << f)) {
                            int v0 = faces[f][0];

                            for (int i = 0; i < 3; i++) {
                                int v = faces[f][i];

                                out.vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res;
                                out.vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res;
                                out.vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res;

                                out.colors[colorId++] = color.r;
                                out.colors[colorId++] = color.g;
                                out.colors[colorId++] = color.b;
                                out.colors[colorId++] = color.a;
                            }
                        }
                    }
                }
            }
        }
        this->mesh = out;
    }
    
    void GenMesh(uint32_t left, uint32_t right, uint32_t bottom, uint32_t top, uint32_t back, uint32_t front, float res=8.0f) {
        if (!hasAllocatedData) return;
        uint8_t faceChecks[32*32*32];
        int faceCount = FaceCull(faceChecks, left, right, bottom, top, back, front);
        SpawnFaces(faceChecks,faceCount,res);
    }
    void Upload(Shader shader) {
        if (mesh.vertexCount == 0) return;

        UploadMesh(&mesh, false);
        model = LoadModelFromMesh(mesh);
        model.materials[0].shader = shader;
    }
    void CheckFillOut() {
        filledOut = 0;

        occupancyMaskLeft = 0;
        occupancyMaskRight = 0;
        occupancyMaskBottom = 0;
        occupancyMaskTop = 0;
        occupancyMaskBack = 0;
        occupancyMaskFront = 0;

        if (!hasAllocatedData) return;

        uint8_t firstvoxel = voxels[0];
        bool uniform = true;

        for (int i = 1; i < 32*32*32; i++) {
            if (voxels[i] != firstvoxel) {
                uniform = false;
                break;
            }
        }

        if (uniform) {
            filledOut = firstvoxel;

            if (filledOut != 0) {
                occupancyMaskLeft = UINT32_MAX;
                occupancyMaskRight = UINT32_MAX;
                occupancyMaskBottom = UINT32_MAX;
                occupancyMaskTop = UINT32_MAX;
                occupancyMaskBack = UINT32_MAX;
                occupancyMaskFront = UINT32_MAX;
            }

            return;
        }

        for (int i = 0; i < 32; i++) {
            bool left = true;
            bool right = true;
            bool bottom = true;
            bool top = true;
            bool back = true;
            bool front = true;

            for (int j = 0; j < 32; j++) {
                left   &= voxels[0  + j*32 + i*1024] != 0;
                right  &= voxels[31 + j*32 + i*1024] != 0;
                bottom &= voxels[j + 0*32  + i*1024] != 0;
                top    &= voxels[j + 31*32 + i*1024] != 0;
                back   &= voxels[j + i*32 + 0*1024]  != 0;
                front  &= voxels[j + i*32 + 31*1024] != 0;
            }

            occupancyMaskLeft   |= uint32_t(left)   << i;
            occupancyMaskRight  |= uint32_t(right)  << i;
            occupancyMaskBottom |= uint32_t(bottom) << i;
            occupancyMaskTop    |= uint32_t(top)    << i;
            occupancyMaskBack   |= uint32_t(back)   << i;
            occupancyMaskFront  |= uint32_t(front)  << i;
        }
    }
};


class World {
    public:
    std::map<PrimitiveKey, CachedPrimitiveData> cachedPrimitives;
    Chunk chunks[mwx][mwy][mwz];
    void Init() {
        for (int x = 0; x < mwx; x++) {
            for (int y = 0; y < mwy; y++) {
                for (int z = 0; z < mwz; z++) {
                    chunks[x][y][z].hasAllocatedData = false;
                }
            }
        }
    }
    inline void SetVoxel(int x, int y, int z, uint8_t value) { //these are actually quite slow, because they are called like thousands of times, idk any better solution so the compiler hard codes them?
        if (x >= mwx*32 || y >= mwy*32 || z >= mwz*32 || x<0 || y<0 || z<0) return;
        Chunk& chunk = chunks[x >> 5][y >> 5][z >> 5];

        chunk.Allocate();

        chunk.voxels[(x & 31) + ((y & 31) << 5) + ((z & 31) << 10)] = value;
    }
    inline uint8_t GetVoxel(int x, int y, int z) {
        if (x >= mwx*32 || y >= mwy*32 || z >= mwz*32 || x < 0 || y < 0 || z < 0) return 0;

        Chunk& chunk = chunks[x >> 5][y >> 5][z >> 5];

        if (!chunk.hasAllocatedData) return 0;

        return chunk.voxels[(x & 31) + ((y & 31) << 5) + ((z & 31) << 10)];
    }

};