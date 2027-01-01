// Axis-aligned rays through the vertices and edges of a regular grid: there the
// origin of the ray is exactly on a face of the bounding boxes of the facets.

#include <geogram/basic/common.h>
#include <geogram/basic/logger.h>
#include <geogram/mesh/mesh.h>
#include <geogram/mesh/mesh_AABB.h>
#include <geogram/mesh/mesh_repair.h>

#include <algorithm>
#include <iostream>

namespace {
    using namespace GEO;

    // Number of squares along each edge of the cube.
    constexpr index_t N = 4;

    // Point with coordinate x along axis, and u,v along the two other axes.
    vec3 point(index_t axis, double x, double u, double v) {
        vec3 p;
        p[axis] = x;
        p[(axis+1)%3] = u;
        p[(axis+2)%3] = v;
        return p;
    }

    // Surface of the cube [0,N]^3, two triangles per unit square.
    void build_cube(Mesh& M) {
        for(index_t axis = 0; axis < 3; ++axis) {
            for(index_t side = 0; side < 2; ++side) {
                double x = double(side * N);
                for(index_t i = 0; i < N; ++i) {
                    for(index_t j = 0; j < N; ++j) {
                        double u = double(i), v = double(j);
                        index_t a = M.vertices.create_vertex(
                            point(axis, x, u, v));
                        index_t b = M.vertices.create_vertex(
                            point(axis, x, u+1.0, v));
                        index_t c = M.vertices.create_vertex(
                            point(axis, x, u+1.0, v+1.0));
                        index_t d = M.vertices.create_vertex(
                            point(axis, x, u, v+1.0));
                        M.facets.create_triangle(a, b, c);
                        M.facets.create_triangle(a, c, d);
                    }
                }
            }
        }
        mesh_repair(M);
    }

    // The ray starts at distance 1 from the cube, hence it enters it at t=1 and
    // leaves it at t=N+1.
    bool check_ray(const MeshFacetsAABB& AABB, const vec3& O, const vec3& D) {
        MeshFacetsAABB::Intersection I;
        double ray_min = Numeric::max_float64(), ray_max = -ray_min;
        double line_min = ray_min, line_max = ray_max;
        AABB.ray_all_intersections(
            Ray(O,D), [&](const MeshFacetsAABB::Intersection& J) {
                ray_min = std::min(ray_min, J.t);
                ray_max = std::max(ray_max, J.t);
            }
        );
        AABB.line_all_intersections(
            O, D, [&](const MeshFacetsAABB::Intersection& J) {
                line_min = std::min(line_min, J.t);
                line_max = std::max(line_max, J.t);
            }
        );
        return AABB.ray_intersection(Ray(O,D)) &&
            AABB.segment_intersection(O, O + 2.0*D) &&
            AABB.ray_nearest_intersection(Ray(O,D), I) && I.t == 1.0 &&
            ray_min == 1.0 && ray_max == double(N+1) &&
            line_min == 1.0 && line_max == double(N+1);
    }
}

int main() {
    GEO::initialize();
    Logger::instance()->set_quiet(true);

    Mesh M;
    build_cube(M);
    MeshFacetsAABB AABB(M);

    index_t runs = 0;
    index_t failures = 0;
    for(index_t axis = 0; axis < 3; ++axis) {
        for(double dir : {-1.0, 1.0}) {
            double start = (dir > 0.0) ? -1.0 : double(N+1);
            // Step 0.5: vertices, edges and centers of the squares
            for(index_t i = 0; i <= 2*N; ++i) {
                for(index_t j = 0; j <= 2*N; ++j) {
                    vec3 O = point(axis, start, 0.5*double(i), 0.5*double(j));
                    vec3 D = point(axis, dir, 0.0, 0.0);
                    ++runs;
                    if(!check_ray(AABB, O, D)) {
                        ++failures;
                        std::cout << "FAIL ray from " << O
                                  << " direction " << D << std::endl;
                    }
                }
            }
        }
    }

    std::cout << (failures == 0 ? "PASS " : "FAIL ")
              << runs - failures << " of " << runs << " rays" << std::endl;
    return failures == 0 ? 0 : 1;
}
