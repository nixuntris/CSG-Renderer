#pragma once
#include <cinttypes>
#include <map>
#include "CustomModels.hpp"
#include <random>
#include <array>
const int mwx = 100;
const int mwy = 32;
const int mwz = 100;

const inline static uint64_t NextU64(uint64_t& s)
{
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
}
const inline static int GetRandomValueStreamlined(int min, int max)
{
    thread_local std::mt19937 engine{ std::random_device{}() };
    std::uniform_int_distribution<int> dist(min, max);
    return dist(engine);
}
const inline static int GetRandomValueStreamlinedFast(int min, int max)
{
    thread_local uint64_t s = 0x9E3779B97F4A7C15ULL;
    uint64_t range = (uint64_t)(max - min) + 1;
    uint64_t r = NextU64(s);
    return min + (int)(r % range);
}
#define INDEX(x, y, z, width, height, depth) ((x) + (y) * (width) + (z) * (width) * (height))
inline constexpr int corners[8][3] = {
    {0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
    {0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
};
inline constexpr int faces[6][3] = {
    {1,2,5}, // +X
    {0,4,3}, // -X
    {3,7,2}, // +Y
    {0,1,4}, // -Y
    {4,5,7}, // +Z
    {0,3,1}  // -Z
};
inline constexpr int directions[6][3] = {
    {0,0,-1},
    {0,0,1},
    {-1,0,0}, 
    {1,0,0},
    {0,-1,0}, 
    {0,1,0}
};
inline constexpr Color colors[256] = {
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

    std::vector<uint64_t> occupancy;
    std::vector<uint8_t> voxels;

    int width;
    int height;
    int depth;
};
class Chunk {
    public:
    int storedMesh = 0; //0 means none, 1 - 32^3, 2 - 16^3, 3 - 16^3 yk how it goes, wondering how i should go for higher lods, will it become an important enough issue when I am still working on this experiment?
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
    bool uploaded = false;
    uint32_t *totalOccupancy;
    uint8_t *brickOccupancy; //4 times smaller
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
    inline int FaceCull(uint8_t* faceChecks, uint8_t *pushedInData, uint8_t *ambientOcclusion, uint32_t left, uint32_t right, uint32_t bottom, uint32_t top, uint32_t back, uint32_t front) {
        int faceCount = 0;

        for (int z = 0; z < 32/storedMesh; z++) {
            for (int y = 0; y < 32/storedMesh; y++) {
                for (int x = 0; x < 32/storedMesh; x++) {
                    int idx = x + y*(32/storedMesh) + z*((32/storedMesh)*(32/storedMesh));

                    if (pushedInData[idx] == 0) {
                        faceChecks[idx] = 0;
                        continue;
                    }
                    uint8_t ao = 0;

                    uint8_t mask =
                        ((x == (32/storedMesh-1) ? !(right  & (1u << z)) : pushedInData[idx+1]    == 0) << 0) |
                        ((x == 0  ? !(left   & (1u << z)) : pushedInData[idx-1]    == 0) << 1) |
                        ((y == (32/storedMesh-1) ? !(top    & (1u << z)) : pushedInData[idx+(32/storedMesh)]   == 0) << 2) |
                        ((y == 0  ? !(bottom & (1u << z)) : pushedInData[idx-(32/storedMesh)]   == 0) << 3) |
                        ((z == (32/storedMesh-1) ? !(front  & (1u << y)) : pushedInData[idx+((32/storedMesh)*(32/storedMesh))] == 0) << 4) |
                        ((z == 0  ? !(back   & (1u << y)) : pushedInData[idx-((32/storedMesh)*(32/storedMesh))] == 0) << 5);
                        if (mask) {
                        if (y > 0) {
                            ao |= ((x < ((32/storedMesh)-1) && pushedInData[idx+1-(32/storedMesh)]    != 0) << 0);
                            ao |= ((x > 0  && pushedInData[idx-1-(32/storedMesh)]    != 0) << 1);
                            ao |= ((z < ((32/storedMesh)-1) && pushedInData[idx+(32/storedMesh)*(32/storedMesh)-(32/storedMesh)] != 0) << 4);
                            ao |= ((z > 0  && pushedInData[idx-(32/storedMesh)*(32/storedMesh)-(32/storedMesh)] != 0) << 5);
                        }

                        if ((mask & 4) && y < (32/storedMesh)-1) {
                            ao |= ((
                                (x < ((32/storedMesh)-1) && pushedInData[idx+(32/storedMesh)+1]    != 0) ||
                                (x > 0  && pushedInData[idx+(32/storedMesh)-1]    != 0) ||
                                (z < ((32/storedMesh)-1) && pushedInData[idx+(32/storedMesh)+(32/storedMesh)*(32/storedMesh)] != 0) ||
                                (z > 0  && pushedInData[idx+(32/storedMesh)-(32/storedMesh)*(32/storedMesh)] != 0)
                            ) << 2);
                        }

                        if ((mask & 8) && y > 0) {
                            ao |= ((
                                (x < ((32/storedMesh)-1) && pushedInData[idx-(32/storedMesh)+1]    != 0) ||
                                (x > 0  && pushedInData[idx-(32/storedMesh)-1]    != 0) ||
                                (z < ((32/storedMesh)-1) && pushedInData[idx-(32/storedMesh)+(32/storedMesh)*(32/storedMesh)] != 0) ||
                                (z > 0  && pushedInData[idx-(32/storedMesh)-(32/storedMesh)*(32/storedMesh)] != 0)
                            ) << 3);
                        }
                    }

                    ambientOcclusion[idx] = ao;
                    faceChecks[idx] = mask;
                    faceCount += __popcnt(mask);
                }
            }
        }

        return faceCount;
    }
    inline void SpawnFaces(uint8_t* faceChecks, uint8_t *pushedInData, uint8_t *ambientOcclusion, int faceCount, float res=8.0f) {
        Mesh out{};
        if (faceCount == 0) return;

        out.vertexCount = faceCount*3;
        out.triangleCount = faceCount;
        out.vertices = (float*)MemAlloc(faceCount*9*sizeof(float));
        out.colors = (unsigned char*)MemAlloc(out.vertexCount);

        int verticeId = 0;
        int colorId = 0;

        for (int z = 0; z < 32/storedMesh; z++) {
            for (int y = 0; y < 32/storedMesh; y++) {
                for (int x = 0; x < 32/storedMesh; x++) {
                    int idx = x + y*(32/storedMesh) + z*((32/storedMesh)*(32/storedMesh));
                    uint8_t ao = ambientOcclusion[idx];
                    uint8_t mask = faceChecks[idx];
                    if (!mask) continue;

                    for (int f = 0; f < 6; f++) {
                        if (mask & (1u << f)) {
                            int v0 = faces[f][0];
                            
                            for (int i = 0; i < 3; i++) {
                                int v = faces[f][i];

                                out.vertices[verticeId++] = (x + 2*corners[v][0] - corners[v0][0]) / res;
                                out.vertices[verticeId++] = (y + 2*corners[v][1] - corners[v0][1]) / res;
                                out.vertices[verticeId++] = (z + 2*corners[v][2] - corners[v0][2]) / res;
                                out.colors[colorId++] = (pushedInData[idx]+1)*2 + ((ao >> f)&1u);
                                
                            }
                        }
                    }
                }
            }
        }
        this->mesh = out;
    }
    
    void GenMesh(uint32_t left, uint32_t right, uint32_t bottom, uint32_t top, uint32_t back, uint32_t front, float res=8.0f, int lod = 1) {
        if (!hasAllocatedData) return;
        storedMesh = lod;
        uint8_t faceChecks[32*32*32];
        uint8_t ambientOcclusion[32*32*32];
        uint8_t *temporaryLod = (uint8_t*)MemAlloc((32/lod)*(32/lod)*(32/lod));
        memset(temporaryLod,0,(32/lod)*(32/lod)*(32/lod));
        for (int lodX = 0; lodX < 32/lod; lodX++) {
            for (int lodY = 0; lodY < 32/lod; lodY++) {
                for (int lodZ = 0; lodZ < 32/lod; lodZ++) {
                    bool run = true;
                    uint8_t type = 0;
                    for (int subBrickX = 0; subBrickX < lod && run; subBrickX++) {
                        for (int subBrickY = 0; subBrickY < lod && run; subBrickY++) {
                            for (int subBrickZ = 0; subBrickZ < lod && run; subBrickZ++) {
                                int totalX = lodX*lod+subBrickX;
                                int totalY = lodY*lod+subBrickY;
                                int totalZ = lodZ*lod+subBrickZ;
                                int id = INDEX(totalX,totalY,totalZ,32,32,32);
                                if (voxels[id]!=0) {
                                    type = voxels[id];
                                    run = false;
                                    break;
                                }
                            }       
                        }   
                    }
                    if (!run) temporaryLod[INDEX(lodX,lodY,lodZ,32/lod,32/lod,32/lod)] = type;
                }
            }
        }
        if (lod==1) {
            int faceCount = FaceCull(faceChecks,voxels, ambientOcclusion, left, right, bottom, top, back, front);
            SpawnFaces(faceChecks,voxels, ambientOcclusion, faceCount,res);
        
        }
        else {
            int faceCount = FaceCull(faceChecks,temporaryLod, ambientOcclusion, left, right, bottom, top, back, front);
            SpawnFaces(faceChecks,temporaryLod, ambientOcclusion, faceCount,res);
        }
        MemFree(temporaryLod);
    }
    void Unload() {
        if (!uploaded) return;

        UnloadModel(model);
        model = {};
        mesh = {};
        uploaded = false;
    }

    void Upload(Shader shader) {
        if (uploaded || mesh.vertexCount == 0) return;

        uint8_t* indices = mesh.colors;
        mesh.colors = nullptr;

        UploadMesh(&mesh, false);

        mesh.colors = indices;

        rlEnableVertexArray(mesh.vaoId);

        mesh.vboId[3] = rlLoadVertexBuffer(indices, mesh.vertexCount, false);

        rlSetVertexAttribute(3, 1, RL_UNSIGNED_BYTE, false, 0, 0);
        rlEnableVertexAttribute(3);

        rlDisableVertexArray();
        rlDisableVertexBuffer();

        model = LoadModelFromMesh(mesh);
        model.materials[0].shader = shader;
        uploaded = true;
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
        totalOccupancy = (uint32_t*)MemAlloc(32*32*sizeof(uint32_t));
        memset(totalOccupancy,0,32*32*sizeof(uint32_t));
        for (int x = 0; x < 32; x++) {
            for (int z = 0; z < 32; z++) {
                for (int y = 0; y < 32; y++) {
                    int i = INDEX(x,y,z,32,32,32);
                    if (voxels[i]!=0) totalOccupancy[i/32] |= 1 << (i%32);

                }
            }
        }
        brickOccupancy = (uint8_t*)MemAlloc(8);
        memset(brickOccupancy, 0, 8);

        for (int z = 0; z < 32; z++) {
            for (int y = 0; y < 32; y++) {
                for (int x = 0; x < 32; x++) {
                    if (!voxels[INDEX(x,y,z,32,32,32)]) continue;

                    int brick = INDEX(x >> 3,y >> 3,z >> 3,4,4,4);
                    brickOccupancy[brick >> 3] |= 1u << (brick & 7);
                }
            }
        }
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
class HashMap { //a hashmap specifically made for the light samples
private:
    inline static constexpr int64_t CalculateKey(int x, int y, int z) {
        return int64_t(x)
             + int64_t(y) * (mwx * 32)
             + int64_t(z) * (mwx * 32) * (mwy * 32);
    }

    inline size_t CalculateHash(int64_t key) const {
        uint64_t h = uint64_t(key);
        h ^= h >> 30;
        h *= 0xbf58476d1ce4e5b9ULL;
        h ^= h >> 27;
        h *= 0x94d049bb133111ebULL;
        h ^= h >> 31;
        return h % heapStoredData;
    }

    inline size_t FindIndex(int64_t key) const {
        size_t index = CalculateHash(key);

        for (size_t i = 0; i < heapStoredData; i++) {
            if (keyValueHolder[index] == key ||
                keyValueHolder[index] == -1)
                return index;

            index++;
            if (index == heapStoredData) index = 0;
        }

        return heapStoredData;
    }
    void Grow() {
        size_t oldSize = heapStoredData;
        float* oldDataR = dataHolderR;
        float* oldDataG = dataHolderG;
        float* oldDataB = dataHolderB;
        int64_t* oldKeys = keyValueHolder;
        float* oldSamples = sampleDataHolder;

        Init(oldSize * 2);

        for (size_t i = 0; i < oldSize; i++) {
            if (oldKeys[i] == -1) continue;

            size_t index = FindIndex(oldKeys[i]);

            keyValueHolder[index] = oldKeys[i];
            dataHolderR[index] = oldDataR[i];
            dataHolderG[index] = oldDataG[i];
            dataHolderB[index] = oldDataB[i];
            sampleDataHolder[index] = oldSamples[i];
            storedCount++;
        }
        MemFree(oldSamples);
        MemFree(oldDataR);
        MemFree(oldDataG);
        MemFree(oldDataB);
        MemFree(oldKeys);
    }

public:
    float* dataHolderR;
    float* dataHolderG;
    float* dataHolderB;
    float* sampleDataHolder;
    int64_t* keyValueHolder;

    size_t heapStoredData = 0;
    size_t storedCount = 0;
    
    void Init(size_t heapSize = 1920 * 1080) {
        heapStoredData = heapSize < 4 ? 4 : heapSize;
        storedCount = 0;
        dataHolderR = (float*)MemAlloc(heapStoredData*sizeof(float));
        dataHolderG = (float*)MemAlloc(heapStoredData*sizeof(float));
        dataHolderB = (float*)MemAlloc(heapStoredData*sizeof(float));
        sampleDataHolder = (float*)MemAlloc(heapStoredData*sizeof(float));
        memset(dataHolderR,0,heapStoredData*sizeof(float));
        memset(dataHolderG,0,heapStoredData*sizeof(float));
        memset(dataHolderB,0,heapStoredData*sizeof(float));
        memset(sampleDataHolder,0,heapStoredData*sizeof(float));
        keyValueHolder = (int64_t*)MemAlloc(heapStoredData*sizeof(int64_t));
        memset(keyValueHolder,-1,heapStoredData*sizeof(int64_t));
    }
    inline static std::array<int,3> DecodeKey(int64_t key) {
        std::array<int,3> decodedKey = {
            key % (mwx*32),
            (key / (mwx*32))%(mwy*32),
            key / ((mwx * 32) * (mwy * 32)),
        };
        return decodedKey;
    }
    inline int64_t* GetKeyValues() {
        int keyCount = 0;
        for (int i = 0; i < heapStoredData; i++) {
            if (keyValueHolder[i]!=-1) {
                keyCount++;
            }
        }
        int64_t* keyList = (int64_t*)MemAlloc((keyCount+1)*sizeof(int64_t));
        memset(keyList,0,keyCount*sizeof(int64_t));
        keyList[0] = keyCount;
        int keyPushId = 1;
        for (int i = 0; i < heapStoredData; i++) {
            if (keyValueHolder[i]!=-1) {
                keyList[keyPushId++] = keyValueHolder[i];
            }
        }
        return keyList;
    }
    inline void SetValueRGB(int x, int y, int z, std::array<float,3> rgb) {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index != heapStoredData &&
            keyValueHolder[index] == key) {
            dataHolderR[index] = rgb[0];
            dataHolderG[index] = rgb[1];
            dataHolderB[index] = rgb[2];
            return;
        }

        if (storedCount >= heapStoredData * 3 / 4) {
            Grow();
            index = FindIndex(key);
        }

        keyValueHolder[index] = key;
        dataHolderR[index] = rgb[0];
        dataHolderG[index] = rgb[1];
        dataHolderB[index] = rgb[2];
        storedCount++;
    }
    inline void SetValueR(int x, int y, int z, float r) {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index != heapStoredData &&
            keyValueHolder[index] == key) {
            dataHolderR[index] = r;
            return;
        }

        if (storedCount >= heapStoredData * 3 / 4) {
            Grow();
            index = FindIndex(key);
        }

        keyValueHolder[index] = key;
        dataHolderR[index] = r;
        storedCount++;
    }
    inline void SetValueG(int x, int y, int z, float g) {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index != heapStoredData &&
            keyValueHolder[index] == key) {
            dataHolderG[index] = g;
            return;
        }

        if (storedCount >= heapStoredData * 3 / 4) {
            Grow();
            index = FindIndex(key);
        }

        keyValueHolder[index] = key;
        dataHolderG[index] = g;
        storedCount++;
    }
    inline void SetValueB(int x, int y, int z, float b) {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index != heapStoredData &&
            keyValueHolder[index] == key) {
            dataHolderB[index] = b;
            return;
        }

        if (storedCount >= heapStoredData * 3 / 4) {
            Grow();
            index = FindIndex(key);
        }

        keyValueHolder[index] = key;
        dataHolderB[index] = b;
        storedCount++;
    }
    inline void SetSample(int x, int y, int z, float sample) {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index != heapStoredData &&
            keyValueHolder[index] == key) {
            sampleDataHolder[index] = sample;
            return;
        }

        if (storedCount >= heapStoredData * 3 / 4) {
            Grow();
            index = FindIndex(key);
        }

        keyValueHolder[index] = key;
        sampleDataHolder[index] = sample;
        storedCount++;
    }

    inline std::array<float,3> GetValue(int x, int y, int z) const {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index == heapStoredData ||
            keyValueHolder[index] == -1)
            return std::array<float,3>{1.0f,1.0f,1.0f};

        return std::array<float,3>{dataHolderR[index],dataHolderG[index],dataHolderB[index]};
    }


    inline float GetSamples(int x, int y, int z) const {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        if (index == heapStoredData ||
            keyValueHolder[index] == -1)
            return 0.0f;

        return sampleDataHolder[index];
    }

    inline bool FindValue(int x, int y, int z) const {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        return index != heapStoredData &&
               keyValueHolder[index] == key;
    }

    inline bool FindSample(int x, int y, int z) const {
        int64_t key = CalculateKey(x, y, z);
        size_t index = FindIndex(key);

        return index != heapStoredData &&
               sampleDataHolder[index] == key;
    }

    void CollectMemory() {
        if (storedCount >= heapStoredData * 3 / 4)
            Grow();
    }
};

class World {
    public:
    std::map<PrimitiveKey, CachedPrimitiveData> cachedPrimitives;
    Chunk chunks[mwx][mwy][mwz];
    std::vector<Vector3> chunksWithMesh;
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