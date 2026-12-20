# CSG Renderer
This project is an implementation of a CSG renderer (Constructive Solid Geometry).
It uses raylib under the hood, and is meant as a test on it's usage before it's implemented into my voxel engine.
The demo scene dynamically changes.
It does the boolean operations on the CPU and meshes them using binary face culling.

# Compiling From Source
The project uses the base setup example of raylib. Linked to where it's installed by the raylib installer. It's only targeted to windows. If you don't have it downloaded, here's a link: https://raysan5.itch.io/raylib Using Visual Studio Code: Open it in the editor Install the C/C++ extension if not already installed Press F5 to build and run Select C++ (GDB/LLDB) when prompted

# Future Plans
Add face merging
More complex test scenes
Occupancy mask generation
Acceleration structure for floodfill

