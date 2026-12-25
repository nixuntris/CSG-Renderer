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
        this->shader = LoadShader("mesh.vs","mesh.fs");
        world.Init();
    }
    void Run() {
        TIMER_START(world_gen);
        constexpr int worldSize = 12;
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
        for (int i = 0; i < counted; i++) {
            root[i]->GenMesh(&world,8,false);
        }
        for (int i = 0; i < counted; i++) {
            root[i]->Upload(shader);
        }
        std::vector<Vector3> chunksWithMesh;
        for (int x = 0; x < mwx; x++) {
            for (int y = 0; y < mwy; y++) {
                for (int z = 0; z < mwz; z++) {
                    if (world.chunks[x][y][z].hasAllocatedData) {
                        //must mesh
                        chunksWithMesh.push_back({(float)x,(float)y,(float)z});
                        world.chunks[x][y][z].GenMesh();
                    }
                }
            }
        }
        
        for (auto t : chunksWithMesh) {
            world.chunks[(int)t.x][(int)t.y][(int)t.z].Upload(shader);    
        }
        TIMER_END(world_gen);
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);

            UpdateCamera(&camera,CAMERA_FREE);

            if (viewRenderWires) rlEnableWireMode();
            BeginMode3D(camera);
                
            for (auto t : chunksWithMesh) {
                            
                Vector3 position = {
                    (t.x - mwx*0.5f)*4.0f,
                    (t.y - mwy*0.5f)*4.0f,
                    (t.z - mwz*0.5f)*4.0f
                };

                DrawModel(world.chunks[(int)t.x][(int)t.y][(int)t.z].model, position, 1.0f, WHITE);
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