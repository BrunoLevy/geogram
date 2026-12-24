#include <geogram/basic/common.h>
#include <geogram/basic/command_line.h>
#include <geogram/basic/command_line_args.h>
#include <geogram/basic/file_system.h>
#include <geogram/basic/logger.h>
#include <geogram/mesh/mesh.h>
#include <geogram/mesh/mesh_io.h>

#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

// Saves a small tetrahedron that is far away from the origin (as in a file
// with geographic coordinates) in the ASCII file formats, loads it back and
// checks that the coordinates of the vertices did not change.

namespace {
    using namespace GEO;

    const double points[4][3] = {
        { 431234.56789012345, 4581234.1234567891, 312.34567890123456 },
        { 431235.56789012345, 4581234.1234567891, 312.34567890123456 },
        { 431234.56789012345, 4581235.1234567891, 312.34567890123456 },
        { 431234.56789012345, 4581234.1234567891, 313.34567890123456 }
    };

    void build(Mesh& M, bool with_facets, bool with_cells) {
        M.clear();
        M.vertices.set_dimension(3);
        for(index_t v = 0; v < 4; ++v) {
            M.vertices.create_vertex(points[v]);
        }
        if(with_facets) {
            M.facets.create_triangle(0, 2, 1);
            M.facets.create_triangle(0, 1, 3);
            M.facets.create_triangle(0, 3, 2);
            M.facets.create_triangle(1, 2, 3);
            M.facets.connect();
        }
        if(with_cells) {
            M.cells.create_tet(0, 1, 2, 3);
            M.cells.connect();
        }
    }

    // The vertices, sorted because the STL loader can change their order.
    std::vector<vec3> sorted_vertices(const Mesh& M) {
        std::vector<vec3> result;
        for(index_t v: M.vertices) {
            result.push_back(vec3(M.vertices.point_ptr(v)));
        }
        std::sort(
            result.begin(), result.end(),
            [](const vec3& p, const vec3& q) {
                return std::lexicographical_compare(
                    p.data(), p.data() + 3, q.data(), q.data() + 3
                );
            }
        );
        return result;
    }

    bool test(const std::string& extension, bool with_facets, bool with_cells) {
        const std::string filename = "ascii_precision." + extension;
        MeshIOFlags flags;
        if(with_cells) {
            flags.set_element(MESH_CELLS);
        }
        Mesh M1;
        build(M1, with_facets, with_cells);
        Mesh M2;
        bool OK =
            mesh_save(M1, filename, flags) && mesh_load(filename, M2, flags);
        FileSystem::delete_file(filename);
        if(OK) {
            std::vector<vec3> V1 = sorted_vertices(M1);
            std::vector<vec3> V2 = sorted_vertices(M2);
            OK = (V1.size() == V2.size());
            for(size_t v = 0; OK && v < V1.size(); ++v) {
                OK = (V1[v].x == V2[v].x) &&
                     (V1[v].y == V2[v].y) &&
                     (V1[v].z == V2[v].z);
            }
        }
        std::cout << extension << ": " << (OK ? "OK" : "FAILED") << std::endl;
        return OK;
    }
}

int main() {
    GEO::initialize(GEO::GEOGRAM_INSTALL_ALL);
    int nb_failed = 0;
    try {
        CmdLine::import_arg_group("standard");
        CmdLine::set_arg("sys:ascii", true); // for STL
        nb_failed += !test("obj", true, false);
        nb_failed += !test("off", true, false);
        nb_failed += !test("stl", true, false);
        nb_failed += !test("xyz", false, false);
        nb_failed += !test("pts", false, false);
        nb_failed += !test("tet", false, true);
    } catch(const std::exception& e) {
        std::cerr << "Received an exception: " << e.what() << std::endl;
        return 1;
    }
    std::cout << nb_failed << " format(s) failed" << std::endl;
    return nb_failed == 0 ? 0 : 1;
}
