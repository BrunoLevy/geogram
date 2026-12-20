/*
 *  Copyright (c) 2000-2022 Inria
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice,
 *  this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *  this list of conditions and the following disclaimer in the documentation
 *  and/or other materials provided with the distribution.
 *  * Neither the name of the ALICE Project-Team nor the names of its
 *  contributors may be used to endorse or promote products derived from this
 *  software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  Contact: Bruno Levy
 *
 *     https://www.inria.fr/fr/bruno-levy
 *
 *     Inria,
 *     Domaine de Voluceau,
 *     78150 Le Chesnay - Rocquencourt
 *     FRANCE
 *
 */

#ifndef MOLECULE_H
#define MOLECULE_H

#include <geogram/basic/geometry.h>
#include <geogram/basic/range.h>
#include <geogram/basic/stopwatch.h>
#include <geogram_gfx/basic/common.h>
#include <geogram_gfx/GLUP/GLUP.h>
#include <geogram_gfx/mesh/mesh_gfx.h>
#include <geogram_gfx/GLUP/GLUP_buffer_object.h>
#include "power_diagram.h"

namespace GEO {

    class Hyperboloid;

    /**
     * \brief A molecule that can be rendered as union of spheres or
     *  molecular skin surface.
     */
    class Molecule {
    public:

	enum DrawMode {DRAW_ATOMS, DRAW_MSS, DRAW_MESH};

	enum AtomColoring {
	    ATOM_COLORING_CONSTANT, ATOM_COLORING_ATOM,
	    ATOM_COLORING_CHAIN, ATOM_COLORING_PATCH
	};

	enum MixedCellType {
	    CELL_TYPE_S0=0, CELL_TYPE_H1=1, CELL_TYPE_H2=2, CELL_TYPE_S3=3
	};
	static constexpr index_t CELL_TYPE_NB = 4;

	/** \brief Maximum number of threads used to construct the cells */
	static constexpr index_t MAX_THREADS = 32;

	/** \brief Minimum job size used to construct the cells */
	static constexpr index_t MIN_JOB_SIZE = 1024;

	struct MeshingParameters {
	    bool debug = false; // set to true to save all steps
	    index_t subdivide_steps=0;
	    enum PostProcessing {
		NONE, REFINE, REMESH
	    } post_processing = REMESH;
	    struct {
		index_t nb_vertices=0;
		index_t normals_steps=0;
		double anisotropy = 0.01;
	    } remesh;
	};

	Molecule();
	~Molecule();

	/**
	 * \brief Loads a molecule from a file in PDB format
	 * \param[in] filename the name of a PDB file
	 */
	bool load(const std::string& filename);

	bool save(const std::string& filename);

	void initialize_demo();

	/**
	 * \brief Gets the number of atoms in this molecule
	 */
	index_t nb_atoms() const { return nb_atoms_; }

	/**
	 * \brief Gets the bounding box of the molecule
	 * \return the smallest box that encloses all the centers of the atoms.
	 *  does not take the radii of the atoms into account.
	 */
	Box3d bbox() const;

	/**
	 * \brief Draws the molecule
	 */
	void draw();

	/**
	 * \brief Needs to be called each time the molecule, atom size or
	 *  shrink factor is changed
	 * \param[in] full needs to be set if atom positions or atom number
	 *  changed.
	 */
	void update(bool full = false);

	/** \brief one of ATOM_COLORING_CONSTANT, ..._ATOM, ..._CHAIN */
	AtomColoring& atom_coloring()  { return atom_coloring_; }

	/** \brief global scaling applied to atom radii */
	double&       atom_size()      { return atom_size_; }

	/** \brief in ]0,1[ (bounds excluded) */
	double&       shrink_factor()  { return shrink_factor_; }

	/** \brief the color for ATOM_COLORING_CONSTANT */
	vec3f&        constant_color() { return constant_color_; }

	bool&         draw_mesh()  { return draw_mesh_; }
	vec3f&        mesh_color() { return mesh_color_; }
	int&          mesh_width() { return mesh_width_; }

	/** \brief draw the molecular skin surface */
	DrawMode&     draw_mode()  { return draw_mode_; }

	/** \brief displays some statistics when updaring */
	bool&         verbose()        { return verbose_; }

	bool& show_imposters() { return show_imposters_; }
	bool& full_imposters() { return full_imposters_; }
	bool& discard_empty_cells() { return discard_empty_cells_; }

	/**
	 * \brief toggle display mixed complex cells by type
	 * \param[in] type one of 0,1,2,3
	 */
	bool& visible(index_t type) {
	    geo_debug_assert(type < 4);
	    return cells_[type].visible();
	}

	index_t nb_drawn_quadrics() const { return nb_quadrics_; }

	/**
	 * \brief Converts the Molecular Skin Surface into a Mesh
	 * \details Uses the parameters in meshing_parameters()
	 */
	void generate_mesh();

	/**************************************************************/

	MeshingParameters& meshing_parameters() {
	    return meshing_parameters_;
	}

	/**************************************************************/

    protected:

	bool load_geogram(const std::string& filename);

	bool load_CIF(const std::string& filename);

	index_range atoms() const {
	    return index_range(0, nb_atoms());
	}


	/**
	 * \brief Tests whether a vertex is an atom or an additional point
	 * \param[in] v a global vertex index
	 * \retval true if \v corresponds to an atom of the molecule
	 * \retval false if \v is the vertex at infinity (or an additional vertex
	 *  add to close the cells, but we don't do that anymore).
	 */
	bool is_atom(index_t v) const {
	    return v < nb_atoms_;
	}

	/**
	 * \brief Copies the cells from the power diagram to the
	 *   MixedComplexCells arrays (that represents all the cells
	 *   in compressed row storage format).
	 */
	void update_cells();

	/**
	 * \brief identifier for a vertex of the mixed complex
	 * \details first index is a primal vertex, second index is a tet
	 */
	typedef std::pair<index_t, index_t> mixed_vertex_id;

	vec3 mixed_vertex(mixed_vertex_id V) const {
	    geo_debug_assert(V.first != NO_INDEX);
	    geo_debug_assert(diagram_->tet_is_finite(V.second));
	    return mix(atom_pos_[V.first], tet_dual_[V.second], shrink_factor_);
	}

	/***********************************************************************/

    public:
	/**
	 * \brief A familly of cells of the mixed complex.
	 * \details Stores all the polygons in compressed row storage.
	 */

	class MixedComplexCells {
	public:
	    explicit MixedComplexCells(Molecule& mol): molecule_(mol) {
		clear(); // positions the two sentries.
	    }

	    void clear();
	    void append(const MixedComplexCells& rhs);

	    /*************************************************/

	    /**
	     * \brief Starts creating a sphere cell
	     * \param[in] center , radius center and radius of the sphere
	     * \details The imposters is generated from the center and
	     *  radius of the sphere. Another version of this function,
	     *  uses the center and radius of the imposter.
	     */
	    void begin_S_cell(vec3 center, double radius) {
		cell_eqn_1_.emplace_back(vec3f(center),float(radius));
	    }

	    /**
	     * \brief Starts creating a sphere cell
	     * \param[in] center , radius center and radius of the sphere
	     * \param[in] imp_center , imp_radius center and radius of the
	     *   imposter.
	     * \details This version of begin_S_cell() takes a different
	     *   center and radius for the imposter. It is interesting to do
	     *   so for S3 cells (shrunk tetrahedra), and use a sphere that
	     *   covers the tetrahedron instead of the actual sphere that
	     *   can be quite large.
	     */
	    void begin_S_cell(
		vec3 center, double radius,
		vec3 imp_center, double imp_radius
	    ) {
		cell_eqn_1_.emplace_back(vec3f(center),float(radius));
		cell_imposter_1_.emplace_back(
		    vec3f(imp_center),float(imp_radius)
		);
	    }

	    /**
	     * \brief Starts creating a hyperboloid cell
	     * \param[in] center , axis , R2 parameters of the hyperboloid
	     * \param[in] impos1 , Rimpos1 , impos2 , Rimpos2 a cone imposter
	     *  that covers the cell
	     */
	    void begin_H_cell(
		vec3 center, vec3 axis, double R2,
		vec3 impos1, double Rimpos1, vec3 impos2, double Rimpos2
	    ) {
		cell_eqn_1_.emplace_back(vec3f(center), float(R2));
		cell_eqn_2_.emplace_back(vec3f(axis), 0.0f);
		cell_imposter_1_.emplace_back(vec3f(impos1),float(Rimpos1));
		cell_imposter_2_.emplace_back(vec3f(impos2),float(Rimpos2));
	    }

	    /**
	     * \brief Starts creating a hyperboloid cell
	     * \param[in] H representation of the hyperboloid
	     *  (internal class in molecule.cpp)
	     */
	    void begin_H_cell(const Hyperboloid& H);

	    /**
	     * \brief Starts creating a hyperboloid cell
	     * \param[in] H representation of the hyperboloid
	     *  (internal class in molecule.cpp)
	     * \param[in] c , r alternative center and radius for imposter,
	     *  used if \p r is smaller than radius computed from \p H
	     */
	    void begin_H_cell(const Hyperboloid& H, const vec3& c, double r);

	    void end_cell() {
		index_t total_nb_cell_facets = cell_facet_plane_.size();
		cell_facet_ptr_.push_back(total_nb_cell_facets);
	    }

	    void add_facet_plane(vec4 P, bool flipped = false) {
		if(flipped) {
		    P = -P;
		}
		cell_facet_plane_.emplace_back(P);
	    }


	    /**
	     * \brief Copies all the facet planes from the previous cell
	     *  into the current cell
	     * \details needs to be called between begin_XX_cell() and end_cell()
	     */
	    void copy_facet_planes();

	    /*************************************************/

	    typedef index_as_iterator iterator;
	    typedef index_as_iterator const_iterator;

	    index_t nb_cells() const     { return cell_eqn_1_.size(); }
	    index_as_iterator begin() const    { return 0;          }
	    index_as_iterator end()   const    { return nb_cells(); }

	    auto cell_facets(index_t c) const {
		geo_debug_assert(c < nb_cells());
		return index_range(cell_facet_ptr_[c], cell_facet_ptr_[c+1]);
	    }

	    auto cell_planes(index_t c) const {
		geo_debug_assert(c < nb_cells());
		return transform_range(
		    index_range(cell_facet_ptr_[c], cell_facet_ptr_[c+1]),
		    [this](index_t p) -> vec4f {
			return cell_facet_plane_[p];
		    }
		);
	    }

	    std::pair<vec4f, vec4f> cell_eqn(index_t c) const {
		geo_debug_assert(c < nb_cells());
		if(cell_eqn_2_.size() != 0) {
		    return {cell_eqn_1_[c], cell_eqn_2_[c]};
		} else {
		    return {cell_eqn_1_[c], vec4f(0.0f, 0.0f, 0.0f, 0.0f)};
		}
	    }

	    /*************************************************/

	    // Note: a GLint, not a GLuint (because glUniform1ui(location, val)
	    // does not seem to work to set a texture unit, that seems to be
	    // expected to be a *signed* integer (no idea why).
	    static constexpr GLint FACET_PTR_UNIT       = 4;
	    static constexpr GLint FACET_PLANE_UNIT     = 5;
	    static constexpr GLint CELL_EQN_1_UNIT      = 6;
	    static constexpr GLint CELL_EQN_2_UNIT      = 7;
	    static constexpr GLint CELL_IMPOSTER_1_UNIT = 8;
	    static constexpr GLint CELL_IMPOSTER_2_UNIT = 9;

	    void bind_buffers() const;

	    vec3 color() const {
		if(molecule_.atom_coloring() == ATOM_COLORING_CONSTANT) {
		    vec3f c = molecule_.constant_color();
		    return vec3(double(c.x), double(c.y), double(c.z));
		}
		return color_;
	    }

	    void set_color(const vec3& c)    { color_ = c; }
	    void set_program(GLuint program) { program_ = program; }
	    bool& visible() { return visible_; }
	    const bool& visible() const { return visible_; }

	    void draw() const;

	    /*************************************************/

	    /**
	     * \brief Adds a shrunk power facet to the current cell
	     * \details used by Molecule::update_XX_cells()
	     * \param[in] h0 the halfedge around which the power facet winds
	     * \param[in] flipped if set, turns the other way around \p h0
	     */
	    void add_shrunk_power_facet(index_t h0, bool flipped = false);

	    /**
	     * \brief Adds a quad facet to the current cell
	     * \details used by Molecule::update_XX_cells().
	     *  The quad facet is defined by all combinations of the
	     *  two vertices of \p h and the two tetrahedra \p h is adjacent to
	     * \param[in] h the halfedge that defines the quad facet
	     * \param[in] flipped if set, turns the other way round
	     */
	    void add_quad_facet(index_t h, bool flipped = false);

	    /**
	     * \brief Adds a shrunk tetrahedron facet to the current cell
	     * \details used by Molecule::update_XX_cells().
	     * \param[in] t the tetrahedron
	     * \param[in] lf the local facet index, in {0,1,2,3}
	     * \param[in] flipped if set, turns the other way round
	     */
	    void add_shrunk_tet_facet(
		index_t t, index_t lf, bool flipped=false
	    );

	    /*************************************************/

	protected:
	    const PowerDiagram& diagram() const {
		return *(molecule_.diagram_);
	    }

	    /**
	     * \brief Binds a buffer object to the specified unit
	     * \details If the buffer object \p bo is uninitialized,
	     *  create it with the specified vector \p V. Note that if \p bo is
	     *  initialized then \p V is ignored. One needs to call bo.reset()
	     *  before in order to load new values of \p V.
	     *  \param[in] bo the GLUP::BufferObject to be bound
	     *  \param[in] V the vector of values to initialize \p bo the first
	     *   time it is called or each time \p bo is uninitialized
	     *  \param unit one of 0,1,2,...N. Note: it is different
	     *   from GL_TEXTURE0, GL_TEXTURE1, ... GL_TEXTUREN.
	     */
	    template <class T> static void bind_buffer(
		GLUP::BufferObject& bo, const vector<T>& V, GLuint unit
	    ) {
		GLUP::BufferObject::active_binding_point(unit);
		if(!bo.initialized()) {
		    bo.create_or_update(V);
		}
		bo.bind();
		GLUP::BufferObject::active_binding_point(0);
	    }

	private:
	    Molecule& molecule_;

	    // Compressed row storage
	    vector<index_t> cell_facet_ptr_;
	    vector<vec4f>   cell_facet_plane_;

	    /**
	     * \brief Quadric equation
	     * \details Sent through GLUP tex_coord and normal vertex attributes.
	     * - sphere:      {cx,cy,cz,R},  {unused, unused, unused, cell_id}
	     * - hyperboloid: {fx,fy,fz,R2}, {axisx,  axisy,  axisz,  cell_id}
	     */
	    vector<vec4f> cell_eqn_1_;
	    vector<vec4f> cell_eqn_2_;

	    // center and radii of capsule extremities for H patches
	    vector<vec4f> cell_imposter_1_;
	    vector<vec4f> cell_imposter_2_;

	    /**
	     * \brief For each cell, clipping planes in compressed row storage
	     */
	    mutable GLUP::BufferObject cell_facet_ptr_bo_;
	    mutable GLUP::BufferObject cell_facet_plane_bo_;

	    mutable GLUP::BufferObject cell_eqn_1_bo_;
	    mutable GLUP::BufferObject cell_eqn_2_bo_;

	    mutable GLUP::BufferObject cell_imposter_1_bo_;
	    mutable GLUP::BufferObject cell_imposter_2_bo_;

	    vec3 color_ = {1.0, 1.0, 1.0};
	    GLuint program_ = 0;
	    bool visible_ = true;
	};

	const MixedComplexCells& cells(index_t type) const {
	    return cells_[type];
	}

    protected:
	/** \brief symbolic constant for MixedCells::add_XXX() */
	static constexpr bool FLIPPED = true;

	/**
	 * \brief When called the first time, creates the shaders used to
	 *  render S0, H1, H2 and S3 patches.
	 * \details Shaders sources are in molecule_shaders.h
	 */
	void create_shaders_if_needed();

	double atom_radius(index_t v) const {
	    return atom_size_*atom_radius_from_type(atom_type_[v]);
	}

	vec3 atom_color(index_t v) const {
	    return atom_color_from_type(atom_type_[v]);
	}

	static double atom_radius_from_type(char c);
	static vec3 atom_color_from_type(char c);

	/**
	 * \brief Adds S0 cells reached from a sequence of vertices
	 *  of the triangulation to a MixedComplexCells array.
	 * \note S0 and H1 cells are reached from a sequence of vertices,
	 *  wherease H2 and S3 cells are reached from a sequence of tetrahedra
	 * \param[in] b , e a sequence of vertices (e is one position past last)
	 * \param[in,out] cells where to append the cells, can be one of cells_[]
	 *  or one of cells_build_[][] when called in parallel
	 */
	void update_S0_cells(index_t b, index_t e, MixedComplexCells& cells);

	/**
	 * \brief Adds H1 cells reached from a sequence of vertices
	 *  of the triangulation to a MixedComplexCells array.
	 * \note S0 and H1 cells are reached from a sequence of vertices,
	 *  wherease H2 and S3 cells are reached from a sequence of tetrahedra
	 * \param[in] b , e a sequence of vertices (e is one position past last)
	 * \param[in,out] cells where to append the cells, can be one of cells_[]
	 *  or one of cells_build_[][] when called in parallel
	 */
	void update_H1_cells(index_t b, index_t e, MixedComplexCells& cells);

	/**
	 * \brief Adds H2 cells reached from a sequence of tetrahedra
	 *  of the triangulation to a MixedComplexCells array.
	 * \note S0 and H1 cells are reached from a sequence of vertices,
	 *  wherease H2 and S3 cells are reached from a sequence of tetrahedra
	 * \param[in] b , e a sequence of tets (e is one position past last)
	 * \param[in,out] cells where to append the cells, can be one of cells_[]
	 *  or one of cells_build_[][] when called in parallel
	 */
	void update_H2_cells(index_t b, index_t e, MixedComplexCells& cells);

	/**
	 * \brief Adds H2 cells reached from a sequence of tetrahedra
	 *  of the triangulation to a MixedComplexCells array.
	 * \note S0 and H1 cells are reached from a sequence of vertices,
	 *  wherease H2 and S3 cells are reached from a sequence of tetrahedra
	 * \param[in] b , e a sequence of tets (e is one position past last)
	 * \param[in,out] cells where to append the cells, can be one of cells_[]
	 *  or one of cells_build_[][] when called in parallel
	 */
	void update_S3_cells(index_t b, index_t e, MixedComplexCells& cells);

    protected:
	/**
	 * \brief Updates cells in parallel
	 * \details Internally calls \p build_cells in parallel on pre-allocated
	 *  per-thread buffers (cells_build_) and merges the result.
	 *  Important note: for S0 and H1, b and e are vertices indices, and n
	 *   is the total number of vertices. For H2 and S3, b and e are
	 *   tetrahedra indices and n is the total number of tetrahedra.
	 * \param[in] cell_type one of CELL_TYPE_S0, _H1, _H2, _S3
	 * \param[in] n total number of starting mesh elements
	 * \param[in] build_cells a pointer to a function that builds the cells,
	 *   one of update_S0_cells, H1, H2, S3
	 */
	void update_cells_parallel(
	    index_t cell_type, index_t n,
	    void (GEO::Molecule::*build_cells)(
		unsigned int, unsigned int, MixedComplexCells&
	    )
	) {
	    Stopwatch W(String::format("cells_%u",cell_type),verbose_);
	    cells_[cell_type].clear();
	    index_t nb_threads = Process::maximum_concurrent_threads();
	    nb_threads = std::min(nb_threads, MAX_THREADS);
	    if(verbose_) {
		Logger::out(String::format("cells_%u",cell_type))
		    << "nb threads=" << nb_threads << std::endl;
	    }
	    if(nb_threads > 1 && n >= 2*MIN_JOB_SIZE) {
		index_t job_size = std::max(n / nb_threads, MIN_JOB_SIZE);
		index_t nb_jobs = n / job_size;
		// build cells in parallel in independent buffers
		// on the first call they are allocated, then memory is
		// reused
		parallel_for(0, nb_jobs, [&](index_t j) {
		    cells_build_[cell_type][j].clear();
		    index_t b = j*job_size;
		    index_t e = (j == nb_jobs-1) ? n : b+job_size;
		    (this->*build_cells)(b, e, cells_build_[cell_type][j]);
		});
		// gather all per-thread buffers into cell array
		for(const MixedComplexCells& mcc: cells_build_[cell_type]) {
		    cells_[cell_type].append(mcc);
		}
	    } else {
		// go sequential if multithreading deactivated or molecule
		// is too small
		(this->*build_cells)(0, n, cells_[cell_type]);
	    }
	}

    private:
	index_t nb_atoms_;
	vector<vec3> atom_pos_;
	vector<char> atom_type_;
	vector<index_t> atom_chain_;

	double shrink_factor_ = 0.5;
	vector<double> atom_weight_;
	vector<vec3> tet_dual_; // the radical point dual to each tet
	SmartPointer<PowerDiagram> diagram_;
	mutable index_t nb_quadrics_; // number of drawn quadrics

	Mesh mesh_;
	MeshGfx mesh_gfx_;
	MeshingParameters meshing_parameters_;

	vec3f constant_color_ = {1.0f, 1.0f, 1.0f};
	AtomColoring atom_coloring_ = ATOM_COLORING_CHAIN;
	double atom_size_ = 1.0;

	vec3f mesh_color_ = {0.0f, 0.0f, 0.0f};
	int  mesh_width_ = 1;
	bool draw_mesh_ = false;

	DrawMode draw_mode_ = DRAW_MSS;
	bool verbose_ = false;

	bool show_imposters_ = false;
	bool full_imposters_ = false; // generate fullscreen quad for each impo
	bool discard_empty_cells_ = true;

	GLuint S_program_ = 0;
	GLuint H_program_ = 0;
	GLuint empty_VAO_ = 0;

	MixedComplexCells cells_[CELL_TYPE_NB];       // S0,H1,H2 and S3 cells
	std::vector<MixedComplexCells> cells_build_[CELL_TYPE_NB]; // parallel

	// a nice colormap for chain complexes
	static constexpr double c2 = 0.5;
	static constexpr double c3 = 1.0;
	static constexpr index_t nb_colormap_entries = 6;
	static constexpr double colormap[nb_colormap_entries][3] = {
	    {c2, c2, c3},
	    {c3, c2, c2},
	    {c2, c3, c2},
	    {c3, c2, c3},
	    {c2, c3, c3},
	    {c3, c3, c2}
	};

    public:
	bool split_dual_sheeted_ = true;
    };
}

#endif
