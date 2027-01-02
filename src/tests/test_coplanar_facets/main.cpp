#include <geogram/basic/common.h>
#include <geogram/basic/logger.h>
#include <geogram/basic/process.h>
#include <geogram/mesh/mesh.h>
#include <geogram/mesh/mesh_surface_intersection.h>
#include <geogram/numerics/exact_geometry.h>

#include <algorithm>
#include <cmath>
#include <iostream>

// Facets that overlap in the same plane are triangulated independently. They
// need to be triangulated in the same way where they overlap, else the radial
// sort fails. This only holds if the constrained Delaunay triangulation does
// not depend on the order of insertion, which in turn needs the "heights" used
// by the incircle predicate to
//  - depend on the position of the point only,
//  - be precise enough, so that no vertex is "hidden" by its neighbors.

namespace {
    using namespace GEO;

    int failures = 0;
    int runs = 0;

    void expect(const char* what, bool ok) {
        ++runs;
        if(!ok) {
            ++failures;
            std::cout << "FAIL " << what << std::endl;
        }
    }

    typedef double Triangle[3][2];

    // Four triangles that overlap in the plane z=0, with intersections that
    // are close to each other (but much farther apart than what a double can
    // distinguish).
    const Triangle triangles[4] = {
        {{0.0, -16384.0}, {-16384.0, 0.0}, {12800.140625, 0.09375}},
        {{-16384.0, 0.09375}, {12800.140625, 0.09375}, {-16384.0, 0.0}},
        {{12800.125, 0.0}, {0.0, -16384.0}, {12800.125, 0.25}},
        {{12800.125, 0.25}, {0.0, 0.0}, {12800.125, 0.0}}
    };

    // Intersects the triangles in the given order.
    // Returns false if it did not work.
    bool intersect(const index_t* order, index_t& nb_facets, double& area) {
        Mesh M;
        M.vertices.set_dimension(3);
        for(index_t i=0; i<4; ++i) {
            index_t v[3];
            for(index_t lv=0; lv<3; ++lv) {
                const double* p = triangles[order[i]][lv];
                v[lv] = M.vertices.create_vertex(vec3(p[0],p[1],0.0).data());
            }
            M.facets.create_triangle(v[0], v[1], v[2]);
        }
        try {
            MeshSurfaceIntersection I(M);
            I.set_verbose(false);
            I.intersect();
        } catch(...) {
            return false;
        }
        nb_facets = M.facets.nb();
        area = 0.0;
        for(index_t f: M.facets) {
            vec3 p1 = M.facets.point(f,0);
            vec3 p2 = M.facets.point(f,1);
            vec3 p3 = M.facets.point(f,2);
            area += 0.5 * ::fabs(cross(p2-p1, p3-p1).z);
        }
        return true;
    }

    void test_overlapping_facets() {
        // Each region of the plane is in the result twice (both sides).
        const double expected_area = 2.0 * 239079713.017978519;
        index_t order[4] = {0, 1, 2, 3};
        index_t nb_facets_ref = NO_INDEX;
        do {
            index_t nb_facets = 0;
            double area = 0.0;
            if(!intersect(order, nb_facets, area)) {
                expect("intersection of coplanar facets", false);
                continue;
            }
            if(nb_facets_ref == NO_INDEX) {
                nb_facets_ref = nb_facets;
            }
            expect("same number of facets", nb_facets == nb_facets_ref);
            expect(
                "facets do not overlap",
                ::fabs(area - expected_area) <= 1e-9 * expected_area
            );
        } while(std::next_permutation(order, order+4));
    }

    // The same point, with different homogeneous coordinates, needs to have
    // the same height.
    void test_squared_length() {
        for(int i=0; i<10000; ++i) {
            expansion_nt x(Numeric::random_float64() - 0.5);
            expansion_nt y(Numeric::random_float64() - 0.5);
            expansion_nt w(Numeric::random_float64() + 0.5);
            expansion_nt s(Numeric::random_float64() + 0.5);
            s = s * s * Numeric::random_float64() + 0.1;
            expect(
                "same height",
                PCK::squared_length_2d(x, y, w).compare(
                    PCK::squared_length_2d(s*x, s*y, s*w)
                ) == ZERO
            );
        }
        // 1 + 2^-53 is the midpoint of two doubles, the exact value
        // is obtained with two terms.
        expansion_nt one(1.0);
        expansion_nt x(expansion_nt::SUM, 1.0, std::ldexp(1.0,-53));
        expect(
            "exact height",
            PCK::squared_length_2d(x, expansion_nt(0.0), one).compare(x*x)
            == ZERO
        );
    }
}

int main() {
    GEO::initialize();
    Logger::instance()->set_quiet(true);
    GEO::set_assert_mode(GEO::ASSERT_THROW);
    // Exceptions cannot leave a thread
    Process::enable_multithreading(false);

    test_squared_length();
    test_overlapping_facets();

    std::cout << (failures == 0 ? "PASS " : "FAIL ")
              << runs - failures << " of " << runs << " checks" << std::endl;
    return failures == 0 ? 0 : 1;
}
