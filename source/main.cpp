#include "CSGNode.hpp"
#include "Chunk.hpp"
#include <vector>
#include <cassert>
#include <atomic>
#include <thread>
void CustomTraceLog(int msgType, const char *text, va_list args) {} //force raylib into STAYING QUIET
bool raytraceOrRaster = true;
inline void ImageDrawPixelInlined(Image *dst, int x, int y, Color color)
{
    ((unsigned char *)dst->data)[(y*dst->width + x)*3] = color.r;
    ((unsigned char *)dst->data)[(y*dst->width + x)*3 + 1] = color.g;
    ((unsigned char *)dst->data)[(y*dst->width + x)*3 + 2] = color.b;
}

inline void DrawTextureFast(Texture2D texture) {
    rlSetTexture(texture.id);
    rlBegin(RL_QUADS);

    rlColor4ub(255,255,255,255);

    rlTexCoord2f(0,0);
    rlVertex2f(0,0);

    rlTexCoord2f(0,1);
    rlVertex2f(0,720);

    rlTexCoord2f(1,1);
    rlVertex2f(1280,720);

    rlTexCoord2f(1,0);
    rlVertex2f(1280,0);

    rlEnd();
    rlSetTexture(0);
}
const float renderScale = 1;
const int width = 1280;
const int height = 720;
float focalLength = height * 0.5f / tanf(90 * DEG2RAD * 0.5f);
struct Voxel {
    float lightValue;
    bool activated=false;
};
class RaytraceRenderer {
    public:
    Image image;
    Vector3 reprojectionPixels[1280*720];
    uint8_t reprojectionPixelsType[1280*720];
    Texture texture;
    int frame;
    Vector3 directions[1280*720];
    Vector3 invDirections[1280*720];
    bool reprojected[1280*720];
    Camera oldCamera;
    HashMap voxelLightHashMap;
    void Init() {
        image = GenImageColor(1280,720,WHITE);
        ImageFormat(&image,PIXELFORMAT_UNCOMPRESSED_R8G8B8);
        texture = LoadTextureFromImage(image);
        frame = 0;
        voxelLightHashMap.Init();
    }
    inline static constexpr float StepsToChunkEnd(Vector3 pos, Vector3 dir, int size) {
        int mask = ~(size - 1);

        float tx = (((int)floorf(pos.x) & mask) + (dir.x > 0 ? size : 0) - pos.x) / dir.x;
        float ty = (((int)floorf(pos.y) & mask) + (dir.y > 0 ? size : 0) - pos.y) / dir.y;
        float tz = (((int)floorf(pos.z) & mask) + (dir.z > 0 ? size : 0) - pos.z) / dir.z;

        return fminf(tx, fminf(ty, tz)) + 0.001f;
    }
    void HorizontalReprojection(Camera camera, float amount, Vector3 forward) {
        TIMER_START(reproject);

        memset(reprojected, false, 1280*720);

        const float offset = amount * focalLength;

        const Vector3 origin = {
            camera.position.x + (mwx << 4),
            camera.position.y + (mwy << 4),
            camera.position.z + (mwz << 4)
        };

        int start, end, step;
        if (amount > 0) {
            start = 0;
            end = width * renderScale;
            step = 1;
        } else {
            start = width * renderScale - 1;
            end = -1;
            step = -1;
        }

        for (int y = 0; y < height*renderScale; y++) {
            for (int x = start; x != end; x += step) {
                if ((x+y+frame-1)%2 == 0) continue;

                int src = y * image.width + x;

                Vector3 hit = reprojectionPixels[src];
                if (hit.x == -1) continue;

                uint8_t type = reprojectionPixelsType[src];
                reprojectionPixels[src] = {-1,-1,-1};

                if (type == 0) continue;

                float depth =
                    (hit.x - origin.x) * forward.x +
                    (hit.y - origin.y) * forward.y +
                    (hit.z - origin.z) * forward.z;

                if (depth <= 0) continue;

                int offsetX = (int)floorf(x - offset / depth + 0.5f);
                if ((unsigned)offsetX >= (unsigned)width*renderScale) continue;

                int dst = y * image.width + offsetX;

                if (reprojected[dst]) continue;
                    float r = 1;
                    float g = 1;
                    float b = 1;
                    
                    float sample = 1;
                    int id = INDEX(floor(hit.x),floor(hit.y),floor(hit.z),mwx*32,mwy*32,mwz*32);
                    
                    if (voxelLightHashMap.FindValue(hit.x,hit.y,hit.z)) {
                        std::array<float,3> lightValues = voxelLightHashMap.GetValue(hit.x,hit.y,hit.z);
                        r = lightValues[0];
                        g = lightValues[1];
                        b = lightValues[2];
                        
                        sample = voxelLightHashMap.GetSamples(hit.x,hit.y,hit.z);
                        
                    }
                    else  {
                        voxelLightHashMap.SetValueR((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueG((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueB((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                    }
                    ((unsigned char *)image.data)[dst*3] = colors[type].r*(r/sample);
                    ((unsigned char *)image.data)[dst*3 + 1] = colors[type].g*(g/sample);
                    ((unsigned char *)image.data)[dst*3 + 2] = colors[type].b*(b/sample);
                reprojected[dst] = true;
                reprojectionPixels[dst] = hit;
                reprojectionPixelsType[dst] = type;
            }
        }

        TIMER_END(reproject);
    }
    void VerticalReprojection(Camera camera, float amount, Vector3 forward) {
        TIMER_START(reproject);

        memset(reprojected, false, 1280*720);

        const float offset = amount * focalLength;

        const Vector3 origin = {
            camera.position.x + (mwx << 4),
            camera.position.y + (mwy << 4),
            camera.position.z + (mwz << 4)
        };

        int start, end, step;
        if (amount > 0) {
            start = 0;
            end = height * renderScale;
            step = 1;
        } else {
            start = height * renderScale - 1;
            end = -1;
            step = -1;
        }

        for (int x = 0; x < width * renderScale; x++) {
            for (int y = start; y != end; y += step) {
                if ((x + y + frame - 1) % 2 == 0) continue;

                int src = y * image.width + x;

                Vector3 hit = reprojectionPixels[src];
                if (hit.x == -1) continue;

                uint8_t type = reprojectionPixelsType[src];
                reprojectionPixels[src] = {-1, -1, -1};

                if (type == 0) continue;

                float depth =
                    (hit.x - origin.x) * forward.x +
                    (hit.y - origin.y) * forward.y +
                    (hit.z - origin.z) * forward.z;

                if (depth <= 0) continue;

                int offsetY = (int)floorf(y - offset / depth + 0.5f);
                if ((unsigned)offsetY >= (unsigned)height * renderScale) continue;

                int dst = offsetY * image.width + x;

                if (reprojected[dst]) continue;
                    float r = 1;
                    float g = 1;
                    float b = 1;
                    float sample = 1;
                    if (voxelLightHashMap.FindValue(hit.x,hit.y,hit.z)) {
                        std::array<float,3> lightValues = voxelLightHashMap.GetValue(hit.x,hit.y,hit.z);
                        r = lightValues[0];
                        g = lightValues[1];
                        b = lightValues[2];
                        
                        sample = voxelLightHashMap.GetSamples(hit.x,hit.y,hit.z);
                    }
                    else  {
                        voxelLightHashMap.SetValueR((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueG((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueB((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                    }
                    ((unsigned char *)image.data)[dst*3] = colors[type].r*(r/sample);
                    ((unsigned char *)image.data)[dst*3 + 1] = colors[type].g*(g/sample);
                    ((unsigned char *)image.data)[dst*3 + 2] = colors[type].b*(b/sample);
                reprojected[dst] = true;
                reprojectionPixels[dst] = hit;
                reprojectionPixelsType[dst] = type;
            }
        }

        TIMER_END(reproject);
    }
    void DiagonalReprojection(Camera camera, Vector3 forward, Vector3 right, Vector3 up) {

    }
    void GeneralReprojection(Camera camera, Vector3 forward, Vector3 right, Vector3 up) { //worth to call when combining because it will be fasterish and correct
         
        TIMER_START(reproject);
        memset(reprojected,false,1280*720);
        for (int y = 0; y < height*renderScale; y++) {
            for (int x = 0; x < width*renderScale; x++) {
                int src = y*image.width + x;
                if ((src+frame-1)%2==0) continue;
                if (reprojected[src] || reprojectionPixels[src].x == -1) continue;
                Vector3 hit = reprojectionPixels[src];
                uint8_t type = reprojectionPixelsType[src];
                reprojectionPixels[src] = {-1,-1,-1};

                if (hit.x != -1 && type != 0) {
                    Vector3 delta = {
                        hit.x - (camera.position.x + (mwx << 4)),
                        hit.y - (camera.position.y + (mwy << 4)),
                        hit.z - (camera.position.z + (mwz << 4))
                    };

                    float depth = (delta.x*forward.x + delta.y*forward.y + delta.z*forward.z);
                    if (depth <= 0) continue;
                    float invDepth = focalLength / depth;
                    Vector2 newPosition = {
                        width  * 0.5f + (delta.x*right.x + delta.y*right.y + delta.z*right.z) * invDepth,
                        height * 0.5f - (delta.x*up.x + delta.y*up.y + delta.z*up.z)    * invDepth
                    };

                    float nx = floor(newPosition.x);
                    float ny = floor(newPosition.y);
                    if (!(nx>=0 && nx<width*renderScale && ny>=0 && ny<height*renderScale)) continue;
                    int dst = int(ny)*image.width + int(nx);
                    if (reprojected[dst]) continue;
                    float r = 1;
                    float g = 1;
                    float b = 1;
                    float sample = 1;
                    if (voxelLightHashMap.FindValue(hit.x,hit.y,hit.z)) {
                        std::array<float,3> lightValues = voxelLightHashMap.GetValue(hit.x,hit.y,hit.z);
                        r = lightValues[0];
                        g = lightValues[1];
                        b = lightValues[2];
                        sample = voxelLightHashMap.GetSamples(hit.x,hit.y,hit.z);
                    }
                    else {
                        voxelLightHashMap.SetValueR((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueG((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                        voxelLightHashMap.SetValueB((int)hit.x,(int)hit.y,(int)hit.z,0.0f);
                    }
                    ((unsigned char *)image.data)[dst*3] = colors[type].r*(r/sample);
                    ((unsigned char *)image.data)[dst*3 + 1] = colors[type].g*(g/sample);
                    ((unsigned char *)image.data)[dst*3 + 2] = colors[type].b*(b/sample);
                    reprojected[dst] = true;
                    reprojectionPixels[dst] = hit;
                    reprojectionPixelsType[dst] = type;
                }
            }
        }
        TIMER_END(reproject);
    }
    void CalculateDirections(Vector3 forward, Vector3 right, Vector3 up) {
        TIMER_START(direction_calculation);
        for (int y = 0; y < height*renderScale; y++) {
            for (int x = 0; x < width*renderScale; x++) {
                if ((frame+x+y)%2==0) continue;
                if (reprojected[y*image.width + x]) continue;
               
                float px = x - width/2;
                float py = height/2 - y;
                
                Vector3 direction = {
                    forward.x + right.x * px + up.x * py,
                    forward.y + right.y * px + up.y * py,
                    forward.z + right.z * px + up.z * py
                };

                float invLen = 1.0f / sqrtf(
                    direction.x * direction.x +
                    direction.y * direction.y +
                    direction.z * direction.z
                );

                direction.x *= invLen;
                direction.y *= invLen;
                direction.z *= invLen;
                Vector3 invDirection = {
                    1 / direction.x,
                    1 / direction.y,
                    1 / direction.z
                };
                directions[y*image.width+x] = direction;
                invDirections[y*image.width+x] = invDirection;
                
            }
        }
        TIMER_END(direction_calculation);
    }
    void RenderRays(Camera camera, World *world) {
            
        TIMER_START(ray_traversal);
        for (int x = 0; x < width*renderScale; x++) {
            for (int y = 0; y < height*renderScale; y++) {
                if ((frame+x+y)%2==0) continue;
                if (reprojected[y*image.width + x]) continue;
                Vector3 direction = directions[y*image.width+x];
                Vector3 invDirection = invDirections[y*image.width+x];
                
                reprojectionPixelsType[y*image.width+x] = 0;
                reprojectionPixels[y*image.width + x] = {-1,-1,-1};
                
                ((unsigned char *)image.data)[(y*image.width + x)*3] = 255;
                ((unsigned char *)image.data)[(y*image.width + x)*3 + 1] = 255;
                ((unsigned char *)image.data)[(y*image.width + x)*3 + 2] = 255;
                
                Vector3 beginPos = {
                    camera.position.x + float(int(mwx) << 4),
                    camera.position.y + float(int(mwy) << 4),
                    camera.position.z + float(int(mwz) << 4)
                };
                bool directionCheckX = direction.x > 0;
                bool directionCheckY = direction.y > 0;
                bool directionCheckZ = direction.z > 0;
                int offsetXChunk = (directionCheckX > 0) << 5;
                int offsetYChunk = (directionCheckY > 0) << 5;
                int offsetZChunk = (directionCheckZ > 0) << 5;
                int offsetXBrick = (directionCheckX > 0) << 3;
                int offsetYBrick = (directionCheckY > 0) << 3;
                int offsetZBrick = (directionCheckZ > 0) << 3;
                float distanceTravelled = 0;
                while (distanceTravelled<400) {
                    distanceTravelled++;
                    
                    beginPos.x += direction.x;
                    beginPos.y += direction.y;
                    beginPos.z += direction.z;
                    int wX = beginPos.x;
                    int wY = beginPos.y;
                    int wZ = beginPos.z;
                    
                    uint8_t voxel = 0;
                                
                    if (wX >= mwx*32 || wY >= mwy*32 || wZ >= mwz*32 || wX < 0 || wY < 0 || wZ < 0) break;

                    Chunk& chunk = world->chunks[wX >> 5][wY >> 5][wZ >> 5];
                    
                    if (!chunk.hasAllocatedData) {
                                        
                        float tx = ((wX & ~31) + offsetXChunk - beginPos.x) * invDirection.x;
                        float ty = ((wY & ~31) + offsetYChunk - beginPos.y) * invDirection.y;
                        float tz = ((wZ & ~31) + offsetZChunk - beginPos.z) * invDirection.z;
                        float stepsToSkip = std::min(tx, std::min(ty, tz)) + 0.001f;
                        distanceTravelled+=stepsToSkip;
                            
                        beginPos.x += direction.x*stepsToSkip;
                        beginPos.y += direction.y*stepsToSkip;
                        beginPos.z += direction.z*stepsToSkip;
                        continue;
                    }
                    int brickId = INDEX((wX & 31) >> 3,(wY & 31) >> 3,(wZ & 31) >> 3,4,4,4);
                    if (!(chunk.brickOccupancy[brickId >> 3] & (1u << (brickId & 7)))) {
                                                                
                        float tx = ((wX & ~7) + offsetXBrick - beginPos.x) * invDirection.x;
                        float ty = ((wY & ~7) + offsetYBrick - beginPos.y) * invDirection.y;
                        float tz = ((wZ & ~7) + offsetZBrick - beginPos.z) * invDirection.z;

                        float stepsToSkip = std::min(tx, std::min(ty, tz)) + 0.001f;
                        distanceTravelled += stepsToSkip;

                        beginPos.x += direction.x * stepsToSkip;
                        beginPos.y += direction.y * stepsToSkip;
                        beginPos.z += direction.z * stepsToSkip;
                        continue;
                    }
                    int voxelId = (wX & 31) + ((wY & 31) << 5) + ((wZ & 31) << 10);
                    voxel = (chunk.totalOccupancy[voxelId>>5] >> (voxelId%32))&1;
                    if (voxel!=0) {
                        uint8_t vox = chunk.voxels[voxelId];
                        Color color = colors[vox];
                        float r = 1;
                        float g = 1;
                        float b = 1;
                        
                        float samples = 1;
                        if (voxelLightHashMap.FindValue(wX,wY,wZ)) {
                            std::array<float,3> lightValues = voxelLightHashMap.GetValue(wX,wY,wZ);
                            r = lightValues[0];
                            g = lightValues[1];
                            b = lightValues[2];
                            samples = voxelLightHashMap.GetSamples(wX,wY,wZ);
                        }
                        else {
                            voxelLightHashMap.SetValueR(wX,wY,wZ,0.0f);
                            voxelLightHashMap.SetValueG(wX,wY,wZ,0.0f);
                            voxelLightHashMap.SetValueB(wX,wY,wZ,0.0f);
                        }
                        ((unsigned char *)image.data)[(y*image.width + x)*3] = color.r*(r/samples);
                        ((unsigned char *)image.data)[(y*image.width + x)*3 + 1] = color.g*(g/samples);
                        ((unsigned char *)image.data)[(y*image.width + x)*3 + 2] = color.b*(b/samples);
                        reprojectionPixels[y*image.width + x] = beginPos;
                        reprojectionPixelsType[y*image.width+x] = vox;
                        
                        

                        break;
                    }
                }
            }
        }

        TIMER_END(ray_traversal);
    }
    void CalculateSecondaryRays(World *world) {
        TIMER_START(secondary_rays);
        int64_t* values = voxelLightHashMap.GetKeyValues();
        for (int i = 1; i < values[0]; i++) {
            std::array<int,3> decodedKey = voxelLightHashMap.DecodeKey(values[i]);
            int x = decodedKey[0];
            int y = decodedKey[1];
            int z = decodedKey[2];
            float sampleCount = voxelLightHashMap.GetSamples(x,y,z);
            if (sampleCount>255) continue; //left 255 as max samples because it usually just levels off here
            //it might be fine with an even lower budget but IDK
            
            std::array<float,3> lightValues = voxelLightHashMap.GetValue(x,y,z);
            float r = lightValues[0];
            float g = lightValues[1];
            float b = lightValues[2];

            Vector3 raycastPos = {(float)x,(float)y,(float)z};
            Vector3 sunDirectionOffset = {float(GetRandomValue(-100,100))/1000.0f,float(GetRandomValue(-100,100))/1000.0f,float(GetRandomValue(-100,100))/1000.0f};
            Vector3 baseSunDirection = Vector3Normalize({0.6,0.8,-0.4});
            Vector3 rayDirection = Vector3Normalize(Vector3Add(baseSunDirection,sunDirectionOffset));
            Vector3 invRayDirection = {
                1/rayDirection.x,
                1/rayDirection.y,
                1/rayDirection.z
                
            };
            raycastPos.x += rayDirection.x;
            raycastPos.y += rayDirection.y;
            raycastPos.z += rayDirection.z;
            sampleCount++;
            bool hit = false;
            float t = 0;
            Vector3 throughput = {1,1,1};
            float stepX = (rayDirection.x > 0 ? 32 : 0);
            float stepY = (rayDirection.y > 0 ? 32 : 0);
            float stepZ = (rayDirection.z > 0 ? 32 : 0);
            float secondaryRayStepResolution = 1.5; 
            //I think between 1-1.5 should be indistinguishable from 1 for lighting, eitherway primary rays still need work xd 
            //I am not sure whether these comments are worth leaving? Does it really make the code more readable? 
            //Makes me think they are pointless if I am gonna make such documents about architecture and the code itself is decently readable, but eh, Idunno
            int leftBounces = 3;
            while (t<256) {
                raycastPos.x += rayDirection.x*secondaryRayStepResolution;
                raycastPos.y += rayDirection.y*secondaryRayStepResolution;
                raycastPos.z += rayDirection.z*secondaryRayStepResolution;
                t += std::min(rayDirection.x,std::min(rayDirection.z,rayDirection.y))*secondaryRayStepResolution;

                if (raycastPos.y<0 && raycastPos.y>mwy*32  && raycastPos.x<0 && raycastPos.x>mwx*32 && raycastPos.z<0 && raycastPos.z>mwz*32) break;
                int chunkX = raycastPos.x/32;
                int chunkY = raycastPos.y/32;
                int chunkZ = raycastPos.z/32;
                if (world->chunks[chunkX][chunkY][chunkZ].hasAllocatedData) {
                    uint8_t voxel = world->GetVoxel(raycastPos.x,raycastPos.y,raycastPos.z);
                    if (voxel!=0) {
                        Color color = colors[voxel];
                        throughput.x *= color.r / 255.0f;
                        throughput.y *= color.g / 255.0f;
                        throughput.z *= color.b / 255.0f;
                        leftBounces--;
                        if (leftBounces<=0) break;
                    }
                }
                else {

                    float tx = (((int)floorf(raycastPos.x) & ~31) + stepX - raycastPos.x) * invRayDirection.x;
                    float ty = (((int)floorf(raycastPos.y) & ~31) + stepY - raycastPos.y) * invRayDirection.y;
                    float tz = (((int)floorf(raycastPos.z) & ~31) + stepZ - raycastPos.z) * invRayDirection.z;

                    float stepSkip = fminf(tx, fminf(ty, tz)) + 0.001f;
                
                    t+=stepSkip*secondaryRayStepResolution;
                    raycastPos.x += rayDirection.x*stepSkip*secondaryRayStepResolution;
                    raycastPos.y += rayDirection.y*stepSkip*secondaryRayStepResolution;
                    raycastPos.z += rayDirection.z*stepSkip*secondaryRayStepResolution;
                        
                }

            }
            if (!hit) {
                r+=throughput.x;
                g+=throughput.y;
                b+=throughput.z;
            }
            voxelLightHashMap.SetValueRGB(x,y,z,{r,g,b});
            voxelLightHashMap.SetSample(x,y,z,sampleCount);
        }
        MemFree(values);
        TIMER_END(secondary_rays);
    }
    void Render(Camera camera, World *world) {
        TIMER_START(misc_calc);
        Vector3 forward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
        Vector3 right = Vector3Normalize(Vector3CrossProduct(forward, camera.up));
        Vector3 up = Vector3CrossProduct(right, forward);

        float scale = tanf(camera.fovy * DEG2RAD * 0.5f);
        float pixelStep = 2.0f * scale / 720.0f;
        Vector3 movement = Vector3Subtract(camera.position, oldCamera.position);

        Vector3 oldDirection = Vector3Subtract(oldCamera.target, oldCamera.position);
        Vector3 newDirection = Vector3Subtract(camera.target, camera.position);

        constexpr float epsilon = 0.00001f;

        bool rotated = Vector3DistanceSqr(oldDirection, newDirection) > epsilon*epsilon ||
                    Vector3DistanceSqr(camera.up, oldCamera.up) > epsilon*epsilon;

        float dx = Vector3DotProduct(movement, right);
        float dy = Vector3DotProduct(movement, up);
        float dz = Vector3DotProduct(movement, forward);

        bool cameraMoved = rotated || Vector3LengthSqr(movement) > epsilon*epsilon;

        bool horizontalOnly = !rotated && fabsf(dy) < epsilon && fabsf(dz) < epsilon;

        bool verticalOnly   = !rotated && fabsf(dx) < epsilon && fabsf(dz) < epsilon;

        frame++;
        TIMER_END(misc_calc);
       
        if (cameraMoved)
            GeneralReprojection(camera, forward, right, up);
        right = Vector3Scale(right, pixelStep);
        up = Vector3Scale(up, pixelStep);
        if (cameraMoved) {
            CalculateDirections(forward,right,up);
            RenderRays(camera,world);
        }
        CalculateSecondaryRays(world);
        rlUpdateTexture(texture.id, 0, 0, texture.width, texture.height, texture.format, image.data);
        DrawTexturePro(
            texture,
            {0, 0, width * renderScale, height * renderScale},
            {0, 0, (float)width, (float)height},
            {0, 0},
            0.0f,
            WHITE
        );
        SetTextureFilter(texture, TEXTURE_FILTER_BILINEAR);
        oldCamera = camera;

    }
};

class App {
    Camera camera;
    public:
    Shader shader;
    bool viewRenderWires = false;
    float t;
    int maxGeneratedChunksInFrame = 8;
    World world;
    RaytraceRenderer renderer;
    App(int width=1280, int height=720) {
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
        renderer.Init();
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
                if (mountain >= 1.0f && ((x + z) & 1))
                    continue;
                Primitive field = {};
                field.shape = BOX;
                field.position = {0,-1,0};
                field.size = {spacing,2,spacing};
                field.index = 2;
                if (height > 3.5f) {
                    Primitive base = {};
                    base.shape = SPHERE;
                    base.size = {radius,radius,radius};
                    base.position = {0,0,0};
                    base.index = 1;

                    Primitive peak = {};
                    peak.position = {0,radius * 0.5f,0};

                    if (height > 6.0f) {
                        peak.shape = CONE;
                        peak.size = {
                            radius * 0.85f,
                            height - radius * 0.5f,
                            radius * 0.85f
                        };
                        peak.index = 9;
                    }
                    else {
                        peak.shape = SPHERE;
                        peak.size = {
                            radius * 0.75f,
                            radius * 0.75f,
                            radius * 0.75f
                        };
                        peak.index = 1;
                    }

                    root[counted] = MakeOp(UNION, MakeLeaf(base), MakeLeaf(peak));
                }
                else {
                    Primitive surface = {};
                    surface.shape = BOX;
                    surface.position = {0,0,0};
                    surface.size = {spacing,0.5f,spacing};
                    surface.index = field.index;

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
                        int sx = x + offsetX, sz = z + offsetZ;
                        int tx = targetX + offsetX, tz = targetZ + offsetZ;
                        Chunk& src = world.chunks[sx >> 5][sy >> 5][sz >> 5];
                        Chunk& dst = world.chunks[tx >> 5][ty >> 5][tz >> 5];
                        if (!src.hasAllocatedData || !dst.hasAllocatedData) break;
                        
                        auto& from = src.voxels[(sx & 31) + ((sy & 31) << 5) + ((sz & 31) << 10)];
                        auto& to = dst.voxels[(tx & 31) + ((ty & 31) << 5) + ((tz & 31) << 10)];
                        if (!from || to) break;

                        to = from;
                        from = 0;
                        heightMap[targetIdx] = ty;
                        while (--sy >= 0) {
                            Chunk& below = world.chunks[sx >> 5][sy >> 5][sz >> 5];
                            

                            if (below.hasAllocatedData && below.voxels[(sx & 31) + ((sy & 31) << 5) + ((sz & 31) << 10)]) break;
                        }
                        heightMap[idx] = sy;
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
        while (!WindowShouldClose()) {
            BeginDrawing();
            ClearBackground(SKYBLUE);

            UpdateCamera(&camera,CAMERA_FREE);
            std::vector<Vector3> chunkGenerationIds;
            chunkGenerationIds.reserve(maxGeneratedChunksInFrame);
            if (raytraceOrRaster) {
                BeginMode3D(camera);
                if (viewRenderWires) rlEnableWireMode();
                for (auto t : chunksWithMesh) {
                    int x = t.x;
                    int y = t.y;
                    int z = t.z;
                    Vector3 position = {
                        (t.x - mwx*0.5f)*32.0f,
                        (t.y - mwy*0.5f)*32.0f,
                        (t.z - mwz*0.5f)*32.0f
                    };
                    float dist = Vector3Distance(position,camera.position);
                    int lodLevel = 1;
                    if (dist>60*8) lodLevel = 4;
                    if (dist>40*8) lodLevel = 2;
                    if (world.chunks[x][y][z].storedMesh==lodLevel) {
                        if (world.chunks[x][y][z].uploaded) DrawModel(world.chunks[x][y][z].model, {position.x,position.y,position.z}, lodLevel*8, WHITE);
                    }
                    else {
                        if (chunkGenerationIds.size()<maxGeneratedChunksInFrame) chunkGenerationIds.push_back(t);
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
                            (t.x - mwx*0.5f)*32.0f,
                            (t.y - mwy*0.5f)*32.0f,
                            (t.z - mwz*0.5f)*32.0f
                        };
                        float dist = Vector3Distance(position,camera.position);
                        int lodLevel = 1;
                        if (dist>60*8) lodLevel = 4;
                        if (dist>40*8) lodLevel = 2;
        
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
            }
            else {
                renderer.Render(camera,&world);
            }
            if (IsKeyPressed(KEY_C)) {
                raytraceOrRaster = !raytraceOrRaster;
            }
            if (IsKeyPressed(KEY_F))
                viewRenderWires = !viewRenderWires;
            DrawFPS(0,0);
            EndDrawing();
        }

        for (int i = 0; i < counted; i++)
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