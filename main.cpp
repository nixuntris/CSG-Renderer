#include "raylib.h"
#include <vector>
enum PRIMITIVE_TYPE {
    SPHERE,
    BOX,
    CYLINDER,
    CONE,
    PLANE,
    TORUS,
    CAPSULE,
    ELLIPSOID,
    POLYGON
};
struct Primitive {
    PRIMITIVE_TYPE shape;
    Vector3 position;
    Vector3 size;
    Vector3 axis;  
};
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
    }
    void Run() {
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            DrawGrid(10,1);
            EndMode3D();
            EndDrawing();
        }
    }
    ~App() {
        CloseWindow();
    }
};

int main () {
    App app;
    app.Run();
}