#pragma once
bool raytraceOrRaster = true;

#include "Chunk.hpp"
#include "CSGNode.hpp"
#include <thread>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <vector>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <cstdint>
#include <stdexcept>
#include <exception>

class ThreadPool {
private:
    struct Task {
        int x;
        int width;
    };

    std::vector<std::thread> workers;
    std::vector<Task> tasks;

    std::atomic<size_t> nextTask{0};

    std::mutex mutex;
    std::condition_variable wakeWorkers;
    std::condition_variable workFinished;

    uint64_t generation = 0;
    int finishedWorkers = 0;
    int maxWorkerCount;

    bool stopping = false;
    bool dispatched = false;
    bool started = false;

    std::exception_ptr workerException;

    void ThreadLoop() {
        uint64_t lastGeneration = 0;

        while (true) {
            {
                std::unique_lock<std::mutex> lock(mutex);

                wakeWorkers.wait(lock, [&] {
                    return stopping || generation != lastGeneration;
                });

                if (stopping)
                    return;

                lastGeneration = generation;
            }

            while (true) {
                size_t id = nextTask.fetch_add(
                    1, std::memory_order_relaxed
                );

                if (id >= tasks.size())
                    break;

                const Task& task = tasks[id];

                try {
                    Worker(task.x, task.width);
                }
                catch (...) {
                    std::lock_guard<std::mutex> lock(mutex);

                    if (!workerException)
                        workerException = std::current_exception();
                }
            }

            {
                std::lock_guard<std::mutex> lock(mutex);

                finishedWorkers++;

                if (finishedWorkers == maxWorkerCount)
                    workFinished.notify_one();
            }
        }
    }

protected:
    virtual void Worker(int x, int width) = 0;

public:
    explicit ThreadPool(int maxWorkerCount = 32)
        : maxWorkerCount(maxWorkerCount)
    {
        if (maxWorkerCount <= 0)
            throw std::invalid_argument("Invalid worker count");

        workers.reserve(maxWorkerCount);
        tasks.reserve(256);
    }

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    virtual ~ThreadPool() {
        Stop();
    }

    void Start() {
        if (started)
            return;

        stopping = false;
        generation = 0;

        try {
            for (int i = 0; i < maxWorkerCount; i++) {
                workers.emplace_back(
                    &ThreadPool::ThreadLoop, this
                );
            }
        }
        catch (...) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                stopping = true;
            }

            wakeWorkers.notify_all();

            for (auto& worker : workers)
                worker.join();

            workers.clear();
            throw;
        }

        started = true;
    }

    void AddWork(int x, int width) {
        if (dispatched)
            throw std::logic_error("Batch already dispatched");

        tasks.push_back({x, width});
    }

    void Dispatch() {
        if (!started)
            throw std::logic_error("Thread pool not started");

        if (dispatched)
            throw std::logic_error("Previous batch unfinished");

        if (tasks.empty())
            return;

        {
            std::lock_guard<std::mutex> lock(mutex);

            nextTask.store(0, std::memory_order_relaxed);
            finishedWorkers = 0;
            workerException = nullptr;
            dispatched = true;

            generation++;
        }

        wakeWorkers.notify_all();
    }

    void CheckMerges() {
        if (!dispatched)
            return;

        std::unique_lock<std::mutex> lock(mutex);

        workFinished.wait(lock, [&] {
            return finishedWorkers == maxWorkerCount;
        });

        tasks.clear();
        dispatched = false;

        auto exception = workerException;
        workerException = nullptr;

        lock.unlock();

        if (exception)
            std::rethrow_exception(exception);
    }

    void Stop() {
        if (!started)
            return;

        {
            std::unique_lock<std::mutex> lock(mutex);

            if (dispatched) {
                workFinished.wait(lock, [&] {
                    return finishedWorkers == maxWorkerCount;
                });
            }

            stopping = true;
            dispatched = false;
        }

        wakeWorkers.notify_all();

        for (auto& worker : workers) {
            if (worker.joinable())
                worker.join();
        }

        workers.clear();
        tasks.clear();
        started = false;
    }
};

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
        
    class RaytraceThreadPool : public ThreadPool {
    public:
        RaytraceRenderer* renderer;
        World* world = nullptr;
        Camera camera{};

        RaytraceThreadPool(RaytraceRenderer* renderer, int count = 32)
            : ThreadPool(count), renderer(renderer)
        {
        }

        ~RaytraceThreadPool() override {
            Stop();
        }

        void Worker(int x, int width) override {
            renderer->RenderRays(camera, world, x, width);
        }
    };

    RaytraceThreadPool rayPool{this, 32};
    void Init() {
        image = GenImageColor(1280,720,WHITE);
        ImageFormat(&image,PIXELFORMAT_UNCOMPRESSED_R8G8B8);
        texture = LoadTextureFromImage(image);
        frame = 0;
        voxelLightHashMap.Init();
        rayPool.Start();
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
    void RasterizeRays(Camera camera, World *world) {
        TIMER_START(ray_raster);
        ImageClearBackground(&image,WHITE);
        TIMER_END(ray_raster);
    }
    void RenderRays(Camera camera, World *world, int startX, int rangeWidth) {
            
        TIMER_START(ray_traversal);
            
        int endX = std::min(startX + rangeWidth, image.width);

        for (int y = 0; y < image.height; y++) {
            for (int x = startX; x < endX; x++) {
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
                    
                    uint8_t voxel = world->chunks[chunkX][chunkY][chunkZ].voxels[INDEX(int(raycastPos.x)%32,int(raycastPos.y)%32,int(raycastPos.z)%32,32,32,32)];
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
       
        if (cameraMoved && !raytraceOrRaster)
            GeneralReprojection(camera, forward, right, up);
        right = Vector3Scale(right, pixelStep);
        up = Vector3Scale(up, pixelStep);
        if (cameraMoved) {
            if (!raytraceOrRaster) {
                CalculateDirections(forward,right,up);
                rayPool.camera = camera;
                rayPool.world = world;

                constexpr int stripWidth = 8;

                for (int x = 0; x < image.width; x += stripWidth) {
                    rayPool.AddWork(x, stripWidth);
                }

                rayPool.Dispatch();
                rayPool.CheckMerges();
            }
            else {
                RasterizeRays(camera,world);
            }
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
