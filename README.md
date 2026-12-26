# GAMES101: Introduction to Computer Graphics

My C++ solutions to the assignments of [GAMES101](https://games-cn.org/intro-graphics/), a free graphics course, from a first rotation matrix to a path tracer. The code keeps my original Chinese notes on the pitfalls I ran into.

[中文说明](#中文说明)

| Path tracing (a7) | Whitted-style ray tracing (a5) |
|:---:|:---:|
| <img src="images/a7-path-tracing.png" width="360" alt="Cornell box rendered with path tracing"> | <img src="images/a5-whitted-ray-tracing.png" width="400" alt="Glass and diffuse spheres above a checkerboard"> |
| **BVH-accelerated ray tracing (a6)** | **Texture shading (a3)** |
| <img src="images/a6-bvh-bunny.png" width="400" alt="Stanford bunny rendered with a BVH"> | <img src="images/a3-texture.png" width="300" alt="Textured cow model"> |

## Assignments

| | Topic | What I implemented | Status |
|---|---|---|:---:|
| [a0](a0) | Transformations | Rotating and translating a 2D point in homogeneous coordinates | Done |
| [a1](a1) | Rotation and projection | Model matrix (rotation about z) and perspective projection matrix | Done |
| [a2](a2) | Triangles and z-buffering | Triangle rasterization with a depth buffer and 2×2 coverage sampling for softer edges | Done |
| [a3](a3/code) | Pipeline and shading | Attribute interpolation; Blinn-Phong, texture, bump and displacement shaders | Done |
| [a4](a4) | Bézier curves | De Casteljau's algorithm | Done |
| [a5](a5) | Whitted-style ray tracing | Primary ray generation and Möller–Trumbore ray–triangle intersection | Done |
| [a6](a6) | Acceleration structures | BVH traversal ([code_BVH](a6/code_BVH)), plus a surface area heuristic build ([code_SAH](a6/code_SAH)) | Done |
| [a7](a7) | Path tracing | Direct light sampling and indirect bounces with Russian roulette | Done |
| [a8](a8) | Mass–spring rope | Rope construction only; the Euler and Verlet simulation steps are not implemented | Partial |

The surrounding framework code and models come from the course.

### Shaders in a3

| Normal | Blinn-Phong | Texture | Bump | Displacement |
|:---:|:---:|:---:|:---:|:---:|
| <img src="images/a3-normal.png" width="150" alt="Normal shader"> | <img src="images/a3-phong.png" width="150" alt="Blinn-Phong shader"> | <img src="images/a3-texture.png" width="150" alt="Texture shader"> | <img src="images/a3-bump.png" width="150" alt="Bump shader"> | <img src="images/a3-displacement.png" width="150" alt="Displacement shader"> |

## Build and run

Each assignment is a separate CMake project.

| Assignments | Dependencies |
|---|---|
| a0 | Eigen |
| a1, a2, a3 | Eigen, OpenCV |
| a4 | OpenCV |
| a5, a6, a7 | None beyond a C++17 compiler |
| a8 | OpenGL, FreeType |

For example, to run the path tracer:

```bash
cd a7
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make
./RayTracing
```

Run the programs from inside `build`, because model paths are relative to it. The ray tracers write their result to `binary.ppm`.

In a3, pass an output file and a shader name (`normal`, `phong`, `texture`, `bump` or `displacement`):

```bash
./Rasterizer output.png texture
```

The a7 image above averages six 400×400 renders at 30 samples per pixel, 180 samples in total. The defaults are 200×200 (in `main.cpp`) and 30 samples (in `Renderer.cpp`), which is faster but noisier.

## 中文说明

这里是我做 [GAMES101](https://games-cn.org/intro-graphics/) 作业的代码，注释里记录了当时踩过的坑。a8 只完成了绳子的构建，模拟部分没有做完。

详细讲解见博客：[Games101 作业详解](https://blog.csdn.net/qq_41765657/article/details/122537958?spm=1001.2014.3001.5501)。博客的访问量远超我的预期，谢谢大家的信任。

**请独立完成作业。** 代码里可能有错误，实在卡住时再拿来参考或对照。

## Note for students

Please complete the assignments on your own. This code may contain mistakes, so use it only as a reference or to check your work when you are stuck. The [blog post](https://blog.csdn.net/qq_41765657/article/details/122537958?spm=1001.2014.3001.5501) (in Chinese) walks through each assignment in detail.

Many thanks to the GAMES101 team for making the course freely available.
