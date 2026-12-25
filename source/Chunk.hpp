#pragma once
#include <cinttypes>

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
class Chunk {
    public:
    uint8_t *voxels; //each chunk is 32^3
    bool hasAllocatedData;
    Mesh mesh;
    Model model;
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
    inline int FaceCull(uint8_t* faceChecks) {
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
                        ((x == 31 || voxels[idx+1]    == 0) << 0) |
                        ((x == 0  || voxels[idx-1]    == 0) << 1) |
                        ((y == 31 || voxels[idx+32]   == 0) << 2) |
                        ((y == 0  || voxels[idx-32]   == 0) << 3) |
                        ((z == 31 || voxels[idx+1024] == 0) << 4) |
                        ((z == 0  || voxels[idx-1024] == 0) << 5);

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
    
    void GenMesh(float res=8.0f) {
        if (!hasAllocatedData) return;

        uint8_t faceChecks[32*32*32];

        int faceCount = FaceCull(faceChecks);
        SpawnFaces(faceChecks,faceCount,res);
    }
    void Upload(Shader shader) {
        if (mesh.vertexCount == 0) return;

        UploadMesh(&mesh, false);
        model = LoadModelFromMesh(mesh);
        model.materials[0].shader = shader;
    }
};

class World {
    public:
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
    inline void SetVoxel(int x, int y, int z, uint8_t value) {
        if (x >= mwx*32 || y >= mwy*32 || z >= mwz*32 || x<0 || y<0 || z<0) return;
        Chunk& chunk = chunks[x >> 5][y >> 5][z >> 5];

        chunk.Allocate();

        chunk.voxels[(x & 31) + ((y & 31) << 5) + ((z & 31) << 10)] = value;
    }

};