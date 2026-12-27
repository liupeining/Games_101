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
| <img src="images/guide/rasterization-pipeline.gif" width="390" alt="Animation: vertices, MVP transform, screen triangle, depth test and shading"> | <img src="images/guide/ray-tracing.gif" width="390" alt="Animation: a ray is cast, reflected, tested for shadow, and returns a color to its pixel"> |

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

I made these animations while relearning [GAMES101](https://games-cn.org/intro-graphics/), and I hope they help you too. Feel free to use them in your own notes or slides. If you do, links to both this repo and the [official course site](https://games-cn.org/intro-graphics/) would be lovely. 😊

The guide follows the course in order. The first half (a0 to a3) pushes triangles toward the screen. The second half (a5 to a7) starts from a pixel and looks back into the scene.

### Transformations and projection (a0, a1)

**How do 3D points end up on a flat screen?** Homogeneous coordinates add one extra number, *w*, to every point. With it, translation becomes a matrix too, so a whole chain of moves collapses into a single matrix. Order still matters, because each step acts on the result of the one before.

Perspective uses the same extra number. The projection matrix puts depth into *w*, and dividing by *w* is what makes distant things small. Keep it in mind, because it comes back in a3.

| **Why the order of transforms matters** | **Why distant objects look smaller** |
|:---:|:---:|
| <img src="images/guide/transform-order.gif" width="390" alt="Animation: rotating then translating a point gives a different result from translating then rotating"> | <img src="images/guide/perspective-projection.gif" width="390" alt="Animation: the view frustum is squeezed into a box, which shrinks the far pole"> |

### Rasterization (a2)

**Which pixels belong to which triangle?** A triangle is now three points on a grid of pixels. Each pixel asks two questions: am I inside this triangle, and is it the closest one so far?

| **Which pixels does a triangle cover?** | **Is a point inside the triangle?** |
|:---:|:---:|
| <img src="images/guide/pixel-coverage.gif" width="390" alt="Animation: each pixel center in the bounding box is tested against the triangle"> | <img src="images/guide/point-in-triangle.gif" width="390" alt="Animation: a point is inside when it lies on the left of all three edges"> |

The depth buffer answers the second question separately for every pixel. Triangles never need sorting, and even ones that cut through each other come out right. MSAA asks the first question four times per pixel, which turns a hard yes or no into a fraction and softens the edges.

| **Which triangle is in front?** | **Smoother edges with MSAA** |
|:---:|:---:|
| <img src="images/guide/depth-buffer.gif" width="390" alt="Animation: a depth buffer keeps the closest triangle for every pixel"> | <img src="images/guide/msaa.gif" width="390" alt="Animation: four samples per pixel give partial coverage along the edge"> |

### Shading and textures (a3)

**What color should a covered pixel be?** Blinn-Phong is a cheap approximation rather than real physics, but it looks convincing. How often you run it matters just as much: a highlight that falls between vertices is lost unless every pixel is shaded.

| **Blinn-Phong shading** | **Flat, Gouraud and Phong shading** |
|:---:|:---:|
| <img src="images/guide/blinn-phong.gif" width="390" alt="Animation: diffuse, specular and ambient light change as the light moves"> | <img src="images/guide/shading-frequency.gif" width="390" alt="Animation: flat, Gouraud and Phong shading compute color once per face, per vertex and per pixel"> |

The next two animations share one lesson: what is true before a transform may not be true after it. Equal steps on screen are not equal steps in 3D, which is where *w* returns. And normals do not stretch the way surfaces do.

| **Why interpolation needs perspective correction** | **Why normals need a different matrix** |
|:---:|:---:|
| <img src="images/guide/perspective-correction.gif" width="390" alt="Animation: the midpoint on screen is not the midpoint in 3D, so weights are corrected by depth"> | <img src="images/guide/normal-transform.gif" width="390" alt="Animation: under a stretch, normals stay perpendicular only with the inverse transpose matrix"> |

Textures are a sampling problem. With too few texels, blend the neighbors. With too many texels per pixel, average them in advance.

| **When a texture is too small or too large** |
|:---:|
| <img src="images/guide/texture-filtering.gif" width="390" alt="Animation: bilinear interpolation smooths an enlarged texture, and mipmaps remove noise in the distance"> |

### Whitted-style ray tracing (a5)

**What if we start from the pixel instead?** Rasterization handles one triangle at a time, so it does not know what else is in the scene, and shadows and reflections need extra tricks. In ray tracing they all come from one repeated step: find the nearest hit, then decide where to look next.

The price is a huge number of intersection tests, and a new sensitivity to tiny rounding errors.

| **What happens when a ray hits glass** | **Why shadow rays start slightly off the surface** |
|:---:|:---:|
| <img src="images/guide/reflection-refraction.gif" width="390" alt="Animation: a ray hits glass, splits into a reflected and a refracted ray, and the two colors are mixed by the Fresnel ratio"> | <img src="images/guide/shadow-ray-offset.gif" width="390" alt="Animation: a hit point stored inside the surface shadows itself until it is moved along the normal"> |

### Acceleration structures (a6)

**How do we avoid most of those tests?** The fastest test is the one you never run. A scene may hold millions of triangles, but a ray passes near only a few of them. Missing one box rules out everything inside it.

You can divide the space (KD-tree) or the objects (BVH). KD-tree cells never overlap, while a BVH is easier to build and update. My a6 uses a BVH.

| **Skipping work with a BVH** | **KD-tree vs. BVH** |
|:---:|:---:|
| <img src="images/guide/bvh.gif" width="390" alt="Animation: bounding boxes reduce 12 triangle tests to 3"> | <img src="images/guide/kd-tree-vs-bvh.gif" width="390" alt="Animation: a KD-tree splits space and may list a triangle twice; a BVH splits objects and its boxes may overlap"> |

### Path tracing (a7)

**Where does the soft, indirect light come from?** Whitted-style rays stop at diffuse surfaces, so they miss light that bounces from wall to wall. Path tracing follows those bounces at random. One path is only a noisy guess, but the average of many is right. Halving the noise takes four times as many paths.

The other two animations share one idea: you can change how you sample, as long as you reweight the result. Light sampling cuts the noise, Russian roulette ends the paths, and the weights keep the average correct.

| **From one random path to a stable pixel** | **Why sampling the light needs cosθ′ / r²** |
|:---:|:---:|
| <img src="images/guide/path-tracing.gif" width="390" alt="Animation: averaging many random light paths converges to the correct brightness"> | <img src="images/guide/light-sampling.gif" width="390" alt="Animation: sampling points on the light instead of random directions, weighted by cosine over squared distance"> |

| **Why Russian roulette divides by P** |
|:---:|
| <img src="images/guide/russian-roulette.gif" width="390" alt="Animation: dividing the surviving rays by their survival probability keeps the average brightness correct"> |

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
