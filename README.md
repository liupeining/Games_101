# GAMES101: Introduction to Computer Graphics

My C++ solutions to the assignments of [GAMES101](https://games-cn.org/intro-graphics/), a free graphics course, from a first rotation matrix to a path tracer. The comments record the pitfalls I ran into.

| Path tracing (a7) | Whitted-style ray tracing (a5) |
|:---:|:---:|
| <img src="images/a7-path-tracing.png" width="360" alt="Cornell box rendered with path tracing"> | <img src="images/a5-whitted-ray-tracing.png" width="400" alt="Glass and diffuse spheres above a checkerboard"> |
| **BVH-accelerated ray tracing (a6)** | **Texture shading (a3)** |
| <img src="images/a6-bvh-bunny.png" width="400" alt="Stanford bunny rendered with a BVH"> | <img src="images/a3-texture.png" width="300" alt="Textured cow model"> |

## Two ways to draw a scene

Rasterization asks which pixels each triangle covers. Ray tracing asks what each pixel can see.

| **Rasterization (a1–a3)** | **Ray tracing (a5–a7)** |
|:---:|:---:|
| <img src="images/guide/rasterization-pipeline.gif" width="400" alt="Animation: vertices, MVP transform, screen triangle, depth test and shading"> | <img src="images/guide/ray-tracing.gif" width="400" alt="Animation: a ray is cast, reflected, tested for shadow, and returns a color to its pixel"> |

The [visual guide](#visual-guide) below explains the individual steps.

## Assignments

| | Topic | What I implemented | Status |
|---|---|---|:---:|
| [a0](a0) | Transformations | Rotating and translating a 2D point in homogeneous coordinates | Done |
| [a1](a1) | Rotation and projection | Model matrix (rotation about z) and perspective projection matrix | Done |
| [a2](a2) | Triangles and z-buffering | Triangle rasterization with a depth buffer and 4× MSAA | Done |
| [a3](a3/code) | Pipeline and shading | Perspective-correct interpolation, 4× MSAA; Blinn-Phong, texture, bump and displacement shaders | Done |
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

## Visual guide

### Transformations and projection (a0, a1)

| **Why the order of transforms matters** | **Why distant objects look smaller** |
|:---:|:---:|
| <img src="images/guide/transform-order.gif" width="400" alt="Animation: rotating then translating a point gives a different result from translating then rotating"> | <img src="images/guide/perspective-projection.gif" width="400" alt="Animation: the view frustum is squeezed into a box, which shrinks the far pole"> |

### Rasterization (a2)

| **Which pixels does a triangle cover?** | **Is a point inside the triangle?** |
|:---:|:---:|
| <img src="images/guide/pixel-coverage.gif" width="400" alt="Animation: each pixel center in the bounding box is tested against the triangle"> | <img src="images/guide/point-in-triangle.gif" width="400" alt="Animation: a point is inside when it lies on the left of all three edges"> |

| **Which triangle is in front?** | **Smoother edges with MSAA** |
|:---:|:---:|
| <img src="images/guide/depth-buffer.gif" width="400" alt="Animation: a depth buffer keeps the closest triangle for every pixel"> | <img src="images/guide/msaa.gif" width="400" alt="Animation: four samples per pixel give partial coverage along the edge"> |

### Shading and acceleration (a3, a6)

| **Blinn-Phong shading** | **Skipping work with a BVH** |
|:---:|:---:|
| <img src="images/guide/blinn-phong.gif" width="400" alt="Animation: diffuse, specular and ambient light change as the light moves"> | <img src="images/guide/bvh.gif" width="400" alt="Animation: bounding boxes reduce 12 triangle tests to 3"> |

### Ray tracing and path tracing (a5, a7)

| **What happens when a ray hits glass** | **From one random path to a stable pixel** |
|:---:|:---:|
| <img src="images/guide/reflection-refraction.gif" width="400" alt="Animation: a ray hits glass, splits into a reflected and a refracted ray, and the two colors are mixed by the Fresnel ratio"> | <img src="images/guide/path-tracing.gif" width="400" alt="Animation: averaging many random light paths converges to the correct brightness"> |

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

## Note for students

Please complete the assignments on your own. This code may contain mistakes, so use it only as a reference or to check your work when you are stuck. The [blog post](https://blog.csdn.net/qq_41765657/article/details/122537958?spm=1001.2014.3001.5501) (in Chinese) walks through each assignment in detail.

Many thanks to the GAMES101 team for making the course freely available.
