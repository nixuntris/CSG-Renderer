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
    bool containsChildren = true;
    Mesh mesh;
    Model model;
    bool uploadedMesh = false;
    void GenMesh() {
        if (!isLeaf) {
            if (left)  left->GenMesh();
            if (right) right->GenMesh();
            return;
        }
        primitive.shape = SPHERE;
        switch (primitive.shape) {
            case SPHERE:
                printf("Sphere\n");
                mesh = GenMeshSphere(primitive.size.x, 16, 16);
                break;
            case BOX:
                printf("Box\n");
                mesh = GenMeshCube(primitive.size.x, primitive.size.y, primitive.size.z);
                break;
            case CYLINDER:
                printf("Cylinder\n");
                mesh = GenMeshCylinder(primitive.size.x, primitive.size.y, 16);
                break;
            case TORUS:
                mesh = GenMeshTorus(primitive.size.x,primitive.size.y,10,10);
                printf("Torus\n");
            default:
                printf("Default\n");
                return;
        }
        
        model = LoadModelFromMesh(mesh);
    }
    void RenderMesh() {
        DrawModel(model,{0,10,0},1,RED);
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
        cube.shape = SPHERE;    
        cube.position = {0,0,0}; 
        cube.size = {2,2,2};
        Primitive ball{}; 
        ball.shape = SPHERE; 
        ball.position = {0.8f,0.8f,0.8f}; 
        ball.size = {1.2f,1.2f,1.2f};

        Primitive torus{}; 
        ball.shape = TORUS; 
        ball.position = {0.8f,1.8f,0.8f}; 
        ball.size = {1.2f,1.2f,1.2f};

        CSGNode* root = MakeOp(UNION, MakeLeaf(cube), MakeLeaf(ball));
        CSGNode *rootlevel2 = MakeOp(UNION,MakeLeaf(torus),MakeLeaf(torus));
        root->left = rootlevel2;

        root->GenMesh();
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);
            UpdateCamera(&camera,CAMERA_FREE);
            BeginMode3D(camera);
            DrawGrid(10,1);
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