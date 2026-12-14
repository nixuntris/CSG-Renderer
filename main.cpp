#include "raylib.h"
#include <vector>
#include <iostream>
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
struct Primitive {
    PRIMITIVE_TYPE shape;
    Vector3 position;
    Vector3 size;
    Vector3 axis;  
};
//Union - Add
//Interesection - Overlap
//Difference - Delete
enum Op { UNION, INTERSECTION, DIFFERENCE };
struct CSGNode {
    Op op;
    bool isLeaf;
    Primitive primitive;
    CSGNode* left, *right; 
    Mesh mesh;
    Model model;
    bool uploadedMesh = false;
    void GenMesh() {
        switch (primitive.shape) {
                
            case SPHERE:
                mesh = GenMeshSphere(primitive.size.x,16,16);
            break;
            case BOX: 
                mesh = GenMeshCube(primitive.size.x,primitive.size.y,primitive.size.z);
            break;
            case CYLINDER: 
                mesh = GenMeshCylinder(primitive.size.x,primitive.size.y,primitive.size.y);
            break;
            //currently unused
            case CONE: 
            
            break;
            case PLANE: 
            
            break;
            case TORUS: 
            
            break;
            case CAPSULE: 
            
            break;
            case ELLIPSOID: 
            
            break;
            case POLYGON: 
            
            break;
        }
    }
    void RenderMesh() {
        if (!uploadedMesh) return;
        DrawModel(model,{0,0,0},1,RED);
    }
};
CSGNode* MakeLeaf(Primitive p) {
    CSGNode* n = new CSGNode{};
    n->isLeaf = true;
    n->primitive = p;
    n->left = n->right = nullptr;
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
        
    }
    void Run() {
        Primitive cube{}; 
        cube.shape = BOX;    
        cube.position = {0,0,0}; 
        cube.size = {2,2,2};
        Primitive ball{}; 
        ball.shape = SPHERE; 
        ball.position = {0.8f,0.8f,0.8f}; 
        ball.size = {1.2f,1.2f,1.2f};

        CSGNode* root = MakeOp(UNION, MakeLeaf(cube), MakeLeaf(ball));
        root->GenMesh();
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            root->RenderMesh();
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