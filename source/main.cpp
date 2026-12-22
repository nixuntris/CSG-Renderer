#include "CSGNode.hpp"
#include <thread>
void CustomTraceLog(int msgType, const char *text, va_list args) {} //force raylib into STAYING QUIET
class App {
    Camera camera;
    public:
    Shader shader;
    bool viewRenderWires = false;
    bool stopTime = false;
    float t;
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
        
    }
    void Run() {

        CSGNode* root[16];

        for (int i = 0; i < 16; i++) {
            root[i] = MakeOp(INTERSECTION, nullptr, nullptr);
            root[i]->parentNode = true;
        }
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            if (viewRenderWires) rlEnableWireMode();
            BeginMode3D(camera);
            if (!stopTime) {
                t = (float)GetTime();
                for (int i = 0; i < 16; i++) {
                    root[i]->Clear();
                }
            }
            
            if (!stopTime) {
                for (int i = 0; i < 16; i++) {
                            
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
                            root[i]->position = {6,0,0};
                            break;
                        case 5:
                            root[i]->op = UNION;
                            root[i]->left = MakeLeaf(center);
                            root[i]->right = MakeLeaf(ball);
                            root[i]->position = {-6,0,0};
                            break;
                        case 6:
                            root[i]->op = DIFFERENCE;
                            root[i]->left = MakeLeaf(box);
                            root[i]->right = MakeLeaf(cylinder);
                            root[i]->position = {0,0,6};
                            break;
                        case 7:
                            root[i]->op = INTERSECTION;
                            root[i]->left = MakeLeaf(box);
                            root[i]->right = MakeLeaf(ball);
                            root[i]->position = {0,0,-6};
                            break;
                        case 8:
                            root[i]->op = UNION;
                            root[i]->left = MakeLeaf(box);
                            root[i]->right = MakeLeaf(cylinder);
                            root[i]->position = {6,0,6};
                            break;
                        case 9:
                            root[i]->op = DIFFERENCE;
                            root[i]->left = MakeLeaf(center);
                            root[i]->right = MakeLeaf(cylinder);
                            root[i]->position = {-6,0,6};
                            break;
                        case 10:
                            root[i]->op = INTERSECTION;
                            root[i]->left = MakeLeaf(center);
                            root[i]->right = MakeLeaf(cylinder);
                            root[i]->position = {6,0,-6};
                            break;
                        case 11:
                            root[i]->op = UNION;
                            root[i]->left = MakeLeaf(center);
                            root[i]->right = MakeLeaf(torus);
                            root[i]->position = {-6,0,-6};
                            break;
                        case 12:
                            root[i]->op = DIFFERENCE;
                            root[i]->left = MakeLeaf(box);
                            root[i]->right = MakeLeaf(torus);
                            root[i]->position = {12,0,0};
                            break;
                        case 13:
                            root[i]->op = INTERSECTION;
                            root[i]->left = MakeLeaf(center);
                            root[i]->right = MakeLeaf(torus);
                            root[i]->position = {-12,0,0};
                            break;
                        case 14:
                            root[i]->op = UNION;
                            root[i]->left = MakeLeaf(torus);
                            root[i]->right = MakeLeaf(ball);
                            root[i]->position = {0,0,12};
                            break;
                        case 15:
                            root[i]->op = DIFFERENCE;
                            root[i]->left = MakeLeaf(torus);
                            root[i]->right = MakeLeaf(ball);
                            root[i]->position = {0,0,-12};
                            break;
                    }
                    root[i]->GenMesh(16,true);
                }
            }
            for (int i = 0; i < 16; i++) {
                if (!stopTime) root[i]->Upload(shader);
                root[i]->RenderMesh(root[i]->position);
                
            }
            if (viewRenderWires) rlDisableWireMode();
            EndMode3D();
            if (IsKeyPressed(KEY_F)) {
                viewRenderWires = !viewRenderWires;
                if (!viewRenderWires) {
                    rlDisableWireMode();
                }
            }
            
            if (IsKeyPressed(KEY_G)) {
                stopTime = !stopTime;
            }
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