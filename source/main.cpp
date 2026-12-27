#include "CSGNode.hpp"
#include "Chunk.hpp"
#include <vector>
void CustomTraceLog(int msgType, const char *text, va_list args) {} //force raylib into STAYING QUIET
class App {
    Camera camera;
    public:
    Shader shader;
    bool viewRenderWires = false;
    bool stopTime = false;
    float t;
    int maxGeneratedChunksInFrame = 8;
    World world;
    App(int width=1920, int height=1080) {
        InitWindow(width,height,"a");
        this->camera.position = {10,10,10};
        this->camera.target = {0,0,0};
        this->camera.up = {0,1,0};
        this->camera.fovy = 90;
        this->camera.projection = CAMERA_PERSPECTIVE;
        DisableCursor();
        SetTraceLogCallback(CustomTraceLog);
        this->shader = LoadShader("shaders/mesh.vs","shaders/mesh.fs");
        world.Init();
    }
    void Run() {
        TIMER_START(world_gen);
        constexpr int worldSize = 24;
        constexpr int count = worldSize * worldSize;
        constexpr float spacing = 3.0f;

        CSGNode* root[count];

        camera.position = {22,18,22};
        camera.target = {0,2,0};

        SetRandomSeed(12345);
        int counted = 0;

        for (int z = 0; z < worldSize; z++) {
            for (int x = 0; x < worldSize; x++) {
                
                float wx = (x - 5.5f) * spacing;
                float wz = (z - 5.5f) * spacing;

                float valley = fabsf(wx + sinf(wz * 0.2f) * 4.0f);
                float mountain = fminf(1.0f, fmaxf(0.0f, (valley - 3.0f) / 10.0f));

                mountain = mountain * mountain * (3.0f - 2.0f * mountain);
                
                float noise =
                    sinf(wx * 0.31f + wz * 0.17f) * 0.5f +
                    cosf(wz * 0.43f - wx * 0.21f) * 0.3f +
                    sinf(wx * 0.81f + wz * 0.72f) * 0.2f;

                float height = 0.3f + mountain * (14.0f + noise * 6.0f);
                float radius = 2.5f + mountain * (3.5f + noise * 1.5f);
                Primitive field = {};
                field.shape = BOX;
                field.position = {0,-1,0};
                field.size = {spacing,2,spacing};

                field.color = {
                    (unsigned char)GetRandomValue(65,90),
                    (unsigned char)GetRandomValue(135,165),
                    (unsigned char)GetRandomValue(35,60),
                    255
                };

                Primitive hill = {};
                hill.shape = CONE;
                hill.size = {radius,radius,radius};
                if (height > 3.5f) {
                    Primitive base = {};
                    base.shape = SPHERE;
                    base.size = {radius,radius,radius};
                    base.position = {0,0,0};
                    base.color = GRAY;

                    Primitive peak = {};
                    peak.position = {0,radius * 0.5f,0};

                    if (height > 6.0f) {
                        peak.shape = CONE;
                        peak.size = {
                            radius * 0.85f,
                            height - radius * 0.5f,
                            radius * 0.85f
                        };
                        peak.color = WHITE;
                    }
                    else {
                        peak.shape = SPHERE;
                        peak.size = {
                            radius * 0.75f,
                            radius * 0.75f,
                            radius * 0.75f
                        };
                        peak.color = GRAY;
                    }

                    root[counted] = MakeOp(UNION, MakeLeaf(base), MakeLeaf(peak));
                }
                else {
                    Primitive surface = {};
                    surface.shape = BOX;
                    surface.position = {0,0,0};
                    surface.size = {spacing,0.5f,spacing};
                    surface.color = field.color;

                    root[counted] = MakeOp(UNION, MakeLeaf(field), MakeLeaf(surface));
                }

                root[counted]->parentNode = true;
                root[counted]->position = {wx,0,wz};

                counted++;

            }
        }
        TIMER_END(world_gen);
        TIMER_START(blit_csg_into_world);
        for (int i = 0; i < counted; i++) {
            root[i]->GenMesh(&world,8,false);
        }
        TIMER_END(blit_csg_into_world);
        TIMER_START(erosion);

        const int size = 448;
        const int iterations = 64;
        const int talus = 2;
        int offsetX = mwx*16 - size/2;
        int offsetZ = mwz*16 - size/2;
        int heightMap[size*size];
        memset(heightMap,-1,size*size*sizeof(int));
        for (int z = 0; z < size; z++) {
            for (int x = 0; x < size; x++) {
                for (int y = mwy*32-1; y >= 0; y--) {
                                
                    Chunk& chunk = world.chunks[(x+offsetX) >> 5][y >> 5][(z+offsetZ) >> 5];

                    if (!chunk.hasAllocatedData) continue;
                    
                    if (chunk.voxels[((offsetX+x) & 31) + ((y & 31) << 5) + (((offsetZ+z) & 31) << 10)]) {
                        heightMap[x+z*size] = y;
                        break;
                    }
                }
            }
        }
        const int dx[8] = {1,-1,0,0,1,-1,1,-1};
        const int dz[8] = {0,0,1,-1,1,1,-1,-1};
        for (int iteration = 0; iteration < iterations; iteration++) {
            bool changed = false;
            for (int iz = 1; iz < size-1; iz++) {
                for (int ix = 1; ix < size-1; ix++) {
                    int x = (iteration & 1) ? size-1-ix : ix;
                    int z = (iteration & 2) ? size-1-iz : iz;
                    int idx = x + z*size;
                    int height = heightMap[idx];
                    if (height <= 0) continue;
                    int lowest = height;
                    int targetX = x;
                    int targetZ = z;
                    for (int j = 0; j < 8; j++) {
                        int i = (j + iteration) & 7;
                        int nx = x + dx[i];
                        int nz = z + dz[i];
                        int h = heightMap[nx+nz*size];
                        if (h >= 0 && h < lowest) {
                            lowest = h;
                            targetX = nx;
                            targetZ = nz;
                        }
                    }
                    int difference = height - lowest;
                    if (difference <= talus) continue;
                    int transfer = std::min(2,(difference-talus+1)/2);
                    int targetIdx = targetX + targetZ*size;
                    for (int i = 0; i < transfer; i++) {
                        int sy = heightMap[idx];
                        int ty = heightMap[targetIdx]+1;
                                        
                        Chunk& chunk = world.chunks[(x+offsetX) >> 5][(sy) >> 5][(z+offsetZ) >> 5];
                        uint8_t material; 
                        if (!chunk.hasAllocatedData) material = 0;
                        else material = chunk.voxels[((x+offsetX) & 31) + ((sy & 31) << 5) + (((z+offsetZ) & 31) << 10)];
                        if (!material) break;
                        chunk.voxels[((x+offsetX) & 31) + ((sy & 31) << 5) + (((z+offsetZ) & 31) << 10)] = 0;
                        chunk.voxels[((targetX+offsetX) & 31) + ((ty & 31) << 5) + (((targetZ+offsetZ) & 31) << 10)] = material;
                        
                        heightMap[idx]--;
                        heightMap[targetIdx]++;
                        while (heightMap[idx] >= 0) {
                            Chunk &chunk = world.chunks[(x+offsetX)>>5][(heightMap[idx])>>5][(z+offsetZ)>>5];
                            if (!chunk.hasAllocatedData) break;
                            if (chunk.voxels[((x+offsetX)&31+((heightMap[idx])&31)<<5 + ((z+offsetZ)&31)<<10)]==0) break;
                            heightMap[idx]--;
                        }
                        changed = true;
                        if (heightMap[idx] <= heightMap[targetIdx]+talus)
                            break;
                    }
                }
            }
            if (!changed) break;
        }
        TIMER_END(erosion);
        
        std::vector<Vector3> chunksWithMesh;
        TIMER_START(check_filled_out);
        for (int x = 0; x < mwx; x++) {
            for (int y = 15; y < mwy; y++) {
                for (int z = 0; z < mwz; z++) {
                    if (world.chunks[x][y][z].hasAllocatedData) {
                        world.chunks[x][y][z].CheckFillOut();
                        
                        chunksWithMesh.push_back({(float)x,(float)y,(float)z});
                    }
                }
            }
        }
        TIMER_END(check_filled_out);
        int keyCount = 0;
        for (const auto& entry : world.cachedPrimitives) {
            keyCount++;
        }
        printf("Primitives generated: %d \n", keyCount);
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);

            UpdateCamera(&camera,CAMERA_FREE);
            std::vector<Vector3> chunkGenerationIds;
            chunkGenerationIds.reserve(maxGeneratedChunksInFrame);
            if (viewRenderWires) rlEnableWireMode();
            BeginMode3D(camera);
            Frustum frustum = GetFrustum(MatrixMultiply(
                rlGetMatrixModelview(), rlGetMatrixProjection()
            ));
            for (auto t : chunksWithMesh) {
                int x = t.x;
                int y = t.y;
                int z = t.z;
                Vector3 position = {
                    (t.x - mwx*0.5f)*4.0f,
                    (t.y - mwy*0.5f)*4.0f,
                    (t.z - mwz*0.5f)*4.0f
                };
                float dist = Vector3Distance(position,camera.position);
                int lodLevel = 1;
                if (dist>60) lodLevel = 4;
                if (dist>40) lodLevel = 2;
                if (world.chunks[x][y][z].storedMesh==lodLevel) {
                    if (world.chunks[x][y][z].uploaded) DrawModel(world.chunks[x][y][z].model, position, lodLevel, WHITE);
                }
                else {
                    chunkGenerationIds.push_back(t);
                }
            }
            chunkGenerationIds.shrink_to_fit();
            if (chunkGenerationIds.size()!=0) {
                //unload and upload are cheap eitherway, so idgaf about reporting them, it's like 8 chunks
                for (auto t : chunkGenerationIds) {
                    world.chunks[(int)t.x][(int)t.y][(int)t.z].Unload();    
                }

                TIMER_START(meshing);
                for (auto t : chunkGenerationIds) {
                    int x = t.x;
                    int y = t.y;
                    int z = t.z;
                    
                    Vector3 position = {
                        (t.x - mwx*0.5f)*4.0f,
                        (t.y - mwy*0.5f)*4.0f,
                        (t.z - mwz*0.5f)*4.0f
                    };
                    float dist = Vector3Distance(position,camera.position);
                    int lodLevel = 1;
                    if (dist>60) lodLevel = 4;
                    if (dist>40) lodLevel = 2;
    
                    world.chunks[x][y][z].GenMesh(
                        x > 0     ? world.chunks[x-1][y][z].occupancyMaskRight  : 0,
                        x < mwx-1 ? world.chunks[x+1][y][z].occupancyMaskLeft   : 0,
                        y > 0     ? world.chunks[x][y-1][z].occupancyMaskTop    : 0,
                        y < mwy-1 ? world.chunks[x][y+1][z].occupancyMaskBottom : 0,
                        z > 0     ? world.chunks[x][y][z-1].occupancyMaskFront  : 0,
                        z < mwz-1 ? world.chunks[x][y][z+1].occupancyMaskBack   : 0,
                        8.0f,
                        lodLevel
                    );
                }
                TIMER_END(meshing);
                for (auto t : chunkGenerationIds) {
                    world.chunks[(int)t.x][(int)t.y][(int)t.z].Upload(shader);    
                }
            }
            if (viewRenderWires) rlDisableWireMode();
            EndMode3D();

            if (IsKeyPressed(KEY_F))
                viewRenderWires = !viewRenderWires;

            DrawFPS(0,0);
            EndDrawing();
        }

        for (int i = 0; i < count; i++)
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