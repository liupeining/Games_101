#include <algorithm>
#include <cassert>
#include "SAH.hpp"

// for timing
SAHAccel::SAHAccel(std::vector<Object*> p, int maxPrimsInNode, SplitMethod splitMethod)
    : maxPrimsInNode(std::min(255, maxPrimsInNode)), splitMethod(splitMethod),
      primitives(std::move(p))
{
    time_t start, stop;
    time(&start);
    if (primitives.empty())
        return;

    root = recursiveBuild(primitives);

    time(&stop);
    double diff = difftime(stop, start);
    int hrs = (int)diff / 3600;
    int mins = ((int)diff / 60) - (hrs * 60);
    int secs = (int)diff - (hrs * 3600) - (mins * 60);

    printf(
        "\rSAH Generation complete: \nTime Taken: %i hrs, %i mins, %i secs\n\n",
        hrs, mins, secs);
}

SAHBuildNode* SAHAccel::recursiveBuild(std::vector<Object*> objects)
{
    SAHBuildNode* node = new SAHBuildNode();
    // Compute bounds of all primitives in SAH node
    Bounds3 bounds;
    for (int i = 0; i < objects.size(); ++i)
        bounds = Union(bounds, objects[i]->getBounds());
    // Only one object left: make this node a leaf with no children
    if (objects.size() == 1) {
        // Create leaf _SAHBuildNode_
        node->bounds = objects[0]->getBounds();
        node->object = objects[0];
        node->left = nullptr;
        node->right = nullptr;
        return node;
    }
    // Two objects left: put one triangle in each child
    else if (objects.size() == 2) {
        node->left = recursiveBuild(std::vector{objects[0]});
        node->right = recursiveBuild(std::vector{objects[1]});
        node->bounds = Union(node->left->bounds, node->right->bounds);
        return node;
    }
    else {
        // SAH parameters:
        float Sn = bounds.SurfaceArea(); // Sn: use the triangles' full bounds, since centroids alone underestimate the area
        int B = 10; //B usually < 32;
        int minCostCoor = 0;
        size_t minCostSplit = objects.size() / 2; // Best split: the axis and the number of objects on the left. Defaults to half, so neither side is empty
        float minCost = std::numeric_limits<float>::infinity(); // minimum cost
        // Try splitting along each of the three axes
        for (int i = 0; i < 3; i++)     
        {   // Sort the triangles by position along the chosen axis
            switch (i) {
            case 0:  // sort along x
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().x < f2->getBounds().Centroid().x;});
                break;
            case 1:  // sort along y
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().y < f2->getBounds().Centroid().y;});
                break;
            case 2:  // sort along z
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().z < f2->getBounds().Centroid().z;});
                break;
            }
            for(int j = 1; j < B; j++)
            {
                size_t split = objects.size() * j / B;
                if (split == 0) // With fewer than B triangles, the left side can be empty
                    continue;
                auto beginning = objects.begin();
                auto middling = objects.begin() + split;
                auto ending = objects.end();
                auto leftshapes = std::vector<Object*>(beginning, middling);
                auto rightshapes = std::vector<Object*>(middling, ending);
                // Compute the left and right bounds:
                Bounds3 leftBounds, rightBounds;
                for (int k = 0; k < leftshapes.size(); ++k)
                    leftBounds = Union(leftBounds, leftshapes[k]->getBounds());
                for (int k = 0; k < rightshapes.size(); ++k)
                    rightBounds = Union(rightBounds, rightshapes[k]->getBounds());
                float SA = leftBounds.SurfaceArea(); //SA
                float SB = rightBounds.SurfaceArea(); //SB
                float cost = 1 + (leftshapes.size() * SA + rightshapes.size() * SB) / Sn; // compute the cost
                if(cost < minCost) // if the cost is lower, record this split
                {
                    minCost = cost;
                    minCostSplit = split;
                    minCostCoor = i;
                }
            }
        }
        switch (minCostCoor) {
            case 0:  // sort along x
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().x < f2->getBounds().Centroid().x;});
                break;
            case 1:  // sort along y
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().y < f2->getBounds().Centroid().y;});
                break;
            case 2:  // sort along z
                std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {return f1->getBounds().Centroid().z < f2->getBounds().Centroid().z;});
                break;
        }
        auto beginning = objects.begin();
        auto middling = objects.begin() + minCostSplit;
        auto ending = objects.end();
        auto leftshapes = std::vector<Object*>(beginning, middling);
        auto rightshapes = std::vector<Object*>(middling, ending);
        assert(objects.size() == (leftshapes.size() + rightshapes.size()));
        node->left = recursiveBuild(leftshapes);
        node->right = recursiveBuild(rightshapes);
        node->bounds = Union(node->left->bounds, node->right->bounds);
    }
    return node;
}

Intersection SAHAccel::Intersect(const Ray& ray) const
{
    Intersection isect;
    if (!root)
        return isect;
    isect = SAHAccel::getIntersection(root, ray);
    return isect;
}

Intersection SAHAccel::getIntersection(SAHBuildNode* node, const Ray& ray) const
{
    Intersection inter;
    // invdir = 1 / D; used in Bounds3.hpp.
    Vector3f invdir(1 / ray.direction.x, 1 / ray.direction.y, 1 / ray.direction.z);
    // 1 if the ray direction is negative along that axis; used in Bounds3.hpp.
    std::array<int, 3> dirIsNeg;
    dirIsNeg[0] = ray.direction.x < 0;
    dirIsNeg[1] = ray.direction.y < 0;
    dirIsNeg[2] = ray.direction.z < 0;
    
    // No intersection
    if(!node -> bounds.IntersectP(ray, invdir, dirIsNeg))
        return inter;
    // The box is hit and this is a leaf: intersect the triangle
    if(node -> left == nullptr && node -> right == nullptr)
        return node -> object -> getIntersection(ray);
    // Interior node: test both children and return the closer hit
    Intersection hit1 = getIntersection(node -> left,  ray);
    Intersection hit2 = getIntersection(node -> right, ray);
    return hit1.distance < hit2.distance ? hit1 : hit2;
}