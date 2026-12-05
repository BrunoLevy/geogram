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

#include "molecule.h"
#include <geogram/mesh/mesh.h>
#include <geogram/mesh/mesh_io.h>
#include <geogram/mesh/mesh_remesh.h>
#include <geogram/mesh/mesh_geometry.h>
#include <geogram/basic/stopwatch.h>
#include <geogram/basic/debug_stream.h>
#include <geogram/basic/geometry_nd.h>
#include <geogram/basic/file_system.h>
#include <geogram/basic/line_stream.h>
#include <geogram_gfx/basic/GLSL.h>
#include "molecule_shaders.h"
#include "molecule_step.h"
#include "skin_surface_mesh.h"

// TODO:
//  - S0: OK
//  - H1: OK (try to use two imposters for 2-sheeted patches)
//  - H2: tighter imposters
//  - S3: tighter imposters if possible: (shrunk tets, we can probably restrain)
//
//   Note: in my notation, I use R2 = |pi-c|^2-wi (used to that in power diag)
//         rather than the opposite used in the articles
//   wi = Ri^2/s
//   t1 = -1/(1-s)   t2 = 1/s
//
//   H1 cells equation:
//   ------------------
// 	 c  = radical_point(i,j)
//       R2 = |pi - c|^2 - wi
//          = |pj - c|^2 - wj
//   t1*X^2 + t2*(Y^2+Z^2) + R2 = 0
//
//   H2 cells equation:
//   ------------------
// 	 c = radical_point(i,j,k)
//       R2 = |pi - c|^2 - wi
//          = |pj - c|^2 - wj
//          = |pk - c|^2 - wi
//   t2*X^2 + t1*(Y^2+Z^2) + R2 = 0
//
//   S3 cells equation:
//   ------------------
//      c  = radical_point(i,j,k,l)
//      R2 = (|pi - c|^2 - wi)*(1-s)
//         = ...
//         = (|pl - c|^2 - wl)*(1-s)

namespace GEO {

    /**************************************************************************/

    /**
     * \brief A hyperboloid
     * \details Equation is alpha U^2 + beta (V^2+W^2) + R2 = 0
     */
    class Hyperboloid {
    public:

	Hyperboloid() {
	}

	Hyperboloid(
	    const vec3& center, const vec3& axis,
	    double alpha, double beta, double R2,
	    double u1, double u2
	) :
	    center_(center), axis_(axis),
	    alpha_(alpha), beta_(beta), R2_(R2),
	    u1_(u1), u2_(u2) {
	}

	/**
	 * \brief Gets the squared radius of the hyperboloid in
	 *  function of coordinate along axis
	 * \param[in] u coordinate from center along axis
	 * \return squared distance to axis
	 * \details can be negative if it is a two-sheeted hyperboloid
	 */
	double r2(double u) const {
	    return -(alpha_*u*u+R2_)/beta_;
	}

	/**
	 * \brief Gets the minimum and maximum value of r2 over
	 *  the interval [u1,u2]
	 */
	std::pair<double,double> r2_min_max() const {
	    double r2_1 = r2(u1_);
	    double r2_2 = r2(u2_);
	    double r2_min = std::min(r2_1,r2_2);
	    double r2_max = std::max(r2_1,r2_2);
	    if(u1_*u2_ < 0) {
		double r2_0 = -R2_/beta_;
		r2_min = std::min(r2_min,r2_0);
		r2_max = std::max(r2_max,r2_0);
	    }
	    return {r2_min, r2_max};
	}

	/**
	 * \brief Gets the maximum radius over the interval [u1,u2]
	 */
	double r_max() const {
	    auto [r12, r22] = r2_min_max();
	    double r2 = std::max(r12,r22);
	    r2 = std::max(r2,0.0);
	    return ::sqrt(r2);
	}

	/**
	 * \brief Gets the gap between the two sheets of a dual-sheeted
	 *  hyperboloid
	 * \return Gets the interval [ugap1,ugap2] over which r2() returns
	 *  a negative number. If the hyperboloid is single-sheeted returns
	 *  [1,-1].
	 */
	std::pair<double,double> u_gap() const {
	    double u_empty_sq = -R2_/alpha_;
	    if(u_empty_sq < 0) {
		return std::make_pair(1.0,-1.0); // empty intervalw
	    }
	    double u_empty = ::sqrt(u_empty_sq);

	    if(
		(-u_empty < u1_ && u_empty < u1_) ||
		(-u_empty > u2_ && u_empty > u2_)
	    ) {
		return {1.0,-1.0}; // empty intervalw
	    }
	    return {std::max(u1_, -u_empty), std::min(u2_,u_empty)};
	}

	/**
	 * \brief Tests whether two sheets are spanned by [u1,u2]
	 */
	bool two_sheeted() const {
	    auto [ugap1, ugap2] = u_gap();
	    return (ugap2 > ugap1);
	}

	bool empty() const {
	    if(u2_ < u1_) {
		return true;
	    }
	    auto [r1, r2] = r2_min_max();
	    return (r1 < 0.0 && r2 < 0.0);
	}

	bool split_sheets(Hyperboloid& other_sheet) {
	    auto [ugap1, ugap2] = u_gap();
	    if(ugap1 > ugap2) {
		return false;
	    }

	    /*
	    std::cerr << "[" << u1_ << " " << ugap1 << " "
		      << ugap2 << " " << u2_ << "]" << std::endl;
	    */

	    // double u1 = u1_;
	    double u2 = u2_;
	    if(ugap1 > u1_) {
		u2_ = ugap1;
		if(ugap2 < u2) {
		    other_sheet = *this;
		    other_sheet.u1_ = ugap2;
		    other_sheet.u2_ = u2;
		    return true;
		}
		return false;
	    } else {
		u1_ = ugap2;
		return false;
	    }
	}

    public:
	// Where U is coordinate from center along axis
	vec3   center_;
	vec3   axis_;
	// Equation is alpha U^2 + beta (V^2+W^2) + R2 = 0
	double alpha_;
	double beta_;
	double R2_;
	// Bounds
	double u1_;
	double u2_;
    };

    /**************************************************************************/

    Molecule::Molecule() : cells_{
	    MixedComplexCells(*this), MixedComplexCells(*this),
	    MixedComplexCells(*this), MixedComplexCells(*this)
    } {
	cells_[CELL_TYPE_S0].set_color({0.0, 1.0, 0.0});
	cells_[CELL_TYPE_H1].set_color({1.0, 1.0, 0.0});
	cells_[CELL_TYPE_H2].set_color({1.0, 0.0, 1.0});
	cells_[CELL_TYPE_S3].set_color({1.0, 0.0, 0.0});
	for(index_t c=0; c<4; ++c) {
	    cells_build_[c].resize(MAX_THREADS, MixedComplexCells(*this));
	}

	// Create an interesting shape to have something to see
	// when no command line argument is specified.
	atom_pos_.push_back({ 0.0,  0.0,  0.0});
	atom_pos_.push_back({ 1.0,  0.0,  0.0});
	atom_pos_.push_back({ 0.0,  1.0,  0.0});
	atom_pos_.push_back({ 0.0,  0.0,  1.0});
	atom_pos_.push_back({ 0.0,  1.0,  1.0});
	atom_pos_.push_back({ 1.0,  0.0,  1.0});
	atom_pos_.push_back({ 1.0,  1.0,  0.0});
	atom_pos_.push_back({ 1.0,  1.0,  1.0});
	atom_pos_.push_back({-0.5,  0.5,  0.5});
	atom_pos_.push_back({ 0.5, -0.5,  0.5});
	atom_pos_.push_back({ 0.5,  0.5, -0.5});
	atom_pos_.push_back({ 1.5,  0.5,  0.5});
	atom_pos_.push_back({ 0.5,  1.5,  0.5});
	atom_pos_.push_back({ 0.5,  0.5,  1.5});

	nb_atoms_ = atom_pos_.size();
	atom_type_.assign(nb_atoms_,'H');
	atom_chain_.assign(nb_atoms_,0);

	update(true);
    }

    Molecule::~Molecule() {
	if(S_program_ != 0) {
	    glDeleteProgram(S_program_);
	}
	if(H_program_ != 0) {
	    glDeleteProgram(H_program_);
	}
	if(empty_VAO_ != 0) {
	    glDeleteVertexArrays(1,&empty_VAO_);
	}
    }

    bool Molecule::load(const std::string& filename) {
	if(FileSystem::extension(filename) == "cif") {
	    return load_CIF(filename);
	}
	return load_geogram(filename);
    }

    bool Molecule::save(const std::string& filename) {
	if(
	    FileSystem::extension(filename) == "stp" ||
	    FileSystem::extension(filename) == "step"
	) {
	    double threshold = 1e-5;
	    return MSS_Claude::save_molecule_STEP(*this, filename, threshold);
	}

	// At this point we suppose it is a mesh file format,
	// so we mesh the MSS and save the mesh.
	if(mesh_.vertices.nb() == 0) {
	    generate_mesh();
	}
	return mesh_save(mesh_, filename);
    }

    bool Molecule::load_geogram(const std::string& filename) {
	Mesh M;
	if(!mesh_load(filename, M)) {
	    return false;
	}
	nb_atoms_ = M.vertices.nb();
	atom_pos_.resize(nb_atoms_);
	atom_type_.resize(nb_atoms_);
	atom_chain_.resize(nb_atoms_);
	Attribute<char> atom_type_attr;
	atom_type_attr.bind_if_is_defined(M.vertices.attributes(), "atom_type") ;
	Attribute<char> atom_chain_attr;
	atom_chain_attr.bind_if_is_defined(M.vertices.attributes(), "chain_id") ;
	for(index_t v: M.vertices) {
	    atom_pos_[v] = M.vertices.point(v);
	    atom_type_[v] = atom_type_attr.is_bound() ? atom_type_attr[v] : 'C' ;
	    atom_chain_[v] =
		atom_chain_attr.is_bound() ? index_t(atom_chain_attr[v]) : 0 ;
	}
	update(true);
	return true;
    }

    bool Molecule::load_CIF(const std::string& filename) {
	LineInput in(filename);
	if(!in.OK()) {
	    Logger::err("CIF") << "Could not open " << filename << std::endl;
	    return false;
	}
	atom_pos_.resize(0);
	atom_type_.resize(0);
	atom_chain_.resize(0);
	Logger::out("CIF") << "Loading " << filename << std::endl;
	while(in.get_line()) {
	    in.get_fields();
	    if(!strcmp(in.field(0),"ATOM")) {
		char type = in.field(2)[0];
		unsigned int chain = in.field_as_uint(7);
		double x = in.field_as_double(10);
		double y = in.field_as_double(11);
		double z = in.field_as_double(12);
		atom_pos_.emplace_back(x,y,z);
		atom_type_.push_back(type);
		atom_chain_.push_back(chain);
	    }
	}
	nb_atoms_ = atom_pos_.size();
	update(true);
	return true;
    }

    Box3d Molecule::bbox() const {
	Box3d B;
	B.clear();
	for(index_t v: atoms()) {
	    B.add(atom_pos_[v]);
	}
	return B;
    }

    void Molecule::update(bool full) {
	atom_weight_.resize(nb_atoms());
	atom_pos_.resize(nb_atoms());
	for(index_t v=0; v<nb_atoms(); ++v) {
	    double r = atom_radius(v);
	    atom_weight_[v] = (r*r)/shrink_factor_;
	}
	{
	    Stopwatch W("delaunay",verbose_);
	    if(full) {
		diagram_ = new PowerDiagram();
		diagram_->set_vertices(nb_atoms(), atom_pos_[0].data());
	    }
	    diagram_->set_weights(atom_weight_.data());
	    diagram_->compute();
	    if(verbose_) {
		Logger::out("delaunay") << diagram_->nb_tets()
					<< " tetrahedra"
					<< std::endl;
	    }
	}
	{
	    Stopwatch W("skel",verbose_);
	    diagram_->compute_skeleton(nb_atoms_);
	}
	{
	    tet_dual_.resize(diagram_->nb_tets());
	    parallel_for(
		0, diagram_->nb_tets(), [this](index_t t) {
		    if(diagram_->tet_is_finite(t)) {
			tet_dual_[t] = diagram_->radical_point(
			    diagram_->tet_vertex(t,0),
			    diagram_->tet_vertex(t,1),
			    diagram_->tet_vertex(t,2),
			    diagram_->tet_vertex(t,3)
			);
		    }
		}
	    );
	}
	if(verbose_) {
	    Logger::out("delaunay") << diagram_->nb_tets() << " tetrahedra"
				    << std::endl;
	}
	{
	    Stopwatch W("cells",verbose_);
	    update_cells();
	}
	mesh_.clear();
#ifndef GEO_OS_EMSCRIPTEN
	mesh_gfx_.set_mesh(&mesh_);
#endif
	if(draw_mode_ == DRAW_MESH) {
	    draw_mode_ = DRAW_MSS;
	}
    }

    void Molecule::update_cells() {
	// 5FDV: sequential 0.6s -> parallel 0.16s

	// S0 cells are reached from the *vertices* of the triangluation
	update_cells_parallel(
	    CELL_TYPE_S0, nb_atoms(), &Molecule::update_S0_cells
	);

	// H1 cells are reached from the *vertices* of the triangluation
	update_cells_parallel(
	    CELL_TYPE_H1, nb_atoms(), &Molecule::update_H1_cells
	);

	// H1 cells are reached from the *tetrahedra* of the triangluation
	update_cells_parallel(
	    CELL_TYPE_H2, diagram_->nb_tets(), &Molecule::update_H2_cells
	);

	// S3 cells are reached from the *tetrahedra* of the triangluation
	update_cells_parallel(
	    CELL_TYPE_S3, diagram_->nb_tets(), &Molecule::update_S3_cells
	);

    }

    void Molecule::update_S0_cells(
	index_t b, index_t e, MixedComplexCells& cells
    ) {
	for(index_t v=b; v<e; ++v) {
	    auto incident_edges = diagram_->incident_edges(v);
	    // skip empty power cell
	    if(incident_edges.end() == incident_edges.begin()) {
		continue;
	    }
	    vec3 c = atom_pos_[v];
	    double R = atom_radius(v);
	    cells.begin_S_cell(c,R);
	    for(index_t h0: incident_edges) {
		cells.add_shrunk_power_facet(h0);
	    }
	    cells.end_cell();
	}
    }

    /*************************************************/
    /*** Utilities to manipulate H cell equations  ***/
    /*************************************************/

    // Given the quadric equation (zero at center and U along axis):
    //    alpha U^2 + beta (V^2+W^2) + R2 = 0
    // This function computes the min and max radius r^2(U) along the U axis
    //   defined by: V^2+W^2 = r^2(U)
    // r^2(U) is given by (when it exists, that is, r^2(U) > 0):
    //    r^2(U) = - (alpha U^2 + R2) / beta
    inline std::pair<double,double> Hcell_radius(
	double alpha, double beta, double R2,
	double u1, double u2
    ) {
	double r2_1 = -(alpha*u1*u1+R2)/beta;
	double r2_2 = -(alpha*u2*u2+R2)/beta;
	double r2_min = std::min(r2_1,r2_2);
	double r2_max = std::max(r2_1,r2_2);
	if(u1*u2 < 0) {
	    double r2_0 = -R2/beta;
	    r2_min = std::min(r2_min,r2_0);
	    r2_max = std::max(r2_max,r2_0);
	}
	return {r2_min, r2_max};
    }

    // Given the quadric equation (zero at center and U along axis):
    //    alpha U^2 + beta (V^2+W^2) + R2 = 0
    //    with alpha and beta of different signs (hyperboloid)
    // Given the interval [u1,u2] for U,
    // tests whether the interval spans a single sheet or two sheets
    bool Hcell_is_two_sheeted(
	double alpha, double beta, double R2,
	double u1, double u2
    ) {
	geo_argused(beta);
	double u = -R2/alpha;
	if(u < 0.0) {
	    return false;
	}
	u = ::sqrt(u);
	if(u < u1 || u > u2) {
	    u = -u;
	}
	return (u >= u1 && u <= u2);
    }


    // Given the quadric equation (zero at center and U along axis):
    //    alpha U^2 + beta (V^2+W^2) + R2 = 0
    // this function restricts an interval [u1,u2] along the U direction
    // If the quadric is a dual-sheeted hyperboloid, the interval is replaced
    // with:
    // - [u,u2] if u1 is in the empty space (r2(u1)<0)
    // - [u1,u] if u2 is in the empty space (r2(u2)<0)
    // where u is defined by r2(u)=0
    // r2max: radius of the imposter (needs to be centered on the quadric's axis)

    inline void Hcell_restrict(
	double alpha, double beta, double R2, double r2_max,
	double& u1, double& u2
    ) {
	double r2_1 = -(alpha*u1*u1+R2)/beta;
	double r2_2 = -(alpha*u2*u2+R2)/beta;

	geo_assert(u2 >= u1);
	// cell should bnot be completely empty
	geo_assert(r2_1 >= 0.0 || r2_2 >= 0.0);

	double u = -R2/alpha;

	// if u > 0, it is a 2-sheeted hyperboloid, and we try
	// nibbling the empty space (between the two sheets) if
	// [u1,u2] straddles it
	if(u > 0) {
	    u = ::sqrt(u);
	    if(u < u1 || u > u2) {
		u = -u;
	    }
	    if(u >= u1 && u <= u2) {
		if(r2_1 < 0 && r2_2 >= 0) {
		    u1 = u;
		    r2_1 = 0.0;
		} else if(r2_1 >= 0 && r2_2 < 0) {
		    u2 = u;
		    r2_2 = 0.0;
		}
	    }
	}

	if(r2_1 > r2_max || r2_2 > r2_max) {
	    // cell completely inside quadric
	    if(r2_1 > r2_max && r2_2 > r2_max && u1*u2 > 0) {
		u1 = 0.0;
		u2 = 0.0;
		return;
	    }

	    return; // code below is wrong! H2 cells have missing parts
	    /*
	    double u = -(beta * r2_max + R2) / alpha;
	    double uu1 = std::min(-u,u);
	    double uu2 = std::max(-u,u);
	    if(r2_1 > r2_max && uu1 >= u1 && uu1 <= u2) {
		u1 = uu1;
		r2_1 = r2_max;
	    }
	    if(r2_2 > r2_max && uu2 >= u1 && uu2 <= u2) {
		u2 = uu2;
		r2_2 = r2_max;
	    }
	    */
	}
    }

    /**********************************************************************/

    // H1 cells are polygonal prisms aligned with the edges of the
    // triangulation. They are obtained as follows:
    // for each atom v1
    //    for each edge incident to v1 in the diagram pointing to
    //    another atom v2 and such that v1 > v2:
    //       for each halfedge around edge (v1,v2)
    //           generate a quad facet
    //    generate the two polygonal caps
    //
    //   H1 cells equation
    //   -----------------
    //   reminder: wi = Ri^2/s  t1 = -1/(1-s)   t2 = 1/s
    //
    // 	 c  = radical_point(i,j)
    //       R2 = |pi - c|^2 - wi
    //          = |pj - c|^2 - wj
    //   t1*X^2 + t2*(Y^2+Z^2) + R2 = 0

    void Molecule::update_H1_cells(
	index_t b, index_t e, MixedComplexCells& cells
    ) {
	for(index_t v1 = b; v1 < e; ++v1) {
	    for(index_t h0: diagram_->incident_edges(v1)) {
		if(h0 == NO_INDEX) {
		    break;
		}
		index_t v2 = diagram_->halfedge_v(h0,1);
		if(!is_atom(v2) || v1 > v2) {
		    continue;
		}

		vec3 c = diagram_->radical_point(v1,v2);
		vec3 p1 = atom_pos_[v1];
		vec3 p2 = atom_pos_[v2];
		vec3 axis = normalize(p2 - p1);
		p1 = mix(p1,c,shrink_factor_);
		p2 = mix(p2,c,shrink_factor_);

		double R2 = distance2(c, diagram_->vertex(v1)) -
		    diagram_->weight(v1);

		const double t1 = -1.0/(1.0-shrink_factor_);
		const double t2 =  1.0/shrink_factor_;
		double u1 = dot(p1-c,axis);
		double u2 = dot(p2-c,axis);

		Hyperboloid H(c, axis, t1, t2, R2, u1, u2);
		if(discard_empty_cells_ && H.empty()) {
		    continue;
		}

		Hyperboloid H_sheet_2;
		bool two_sheets = false;
		if(split_dual_sheeted_) {
		    two_sheets = H.split_sheets(H_sheet_2);
		}

		cells.begin_H_cell(H);

		// generate the two polygonal caps
		index_t h = h0;
		cells.add_shrunk_power_facet(h, FLIPPED);
		h = diagram_->halfedge_flip(h);
		cells.add_shrunk_power_facet(h, FLIPPED);

		// generate the quad facets
		h = h0;
		do {
		    index_t tt1 = diagram_->halfedge_t(h);
		    index_t lf = diagram_->halfedge_lf(h);
		    index_t tt2 = diagram_->tet_adjacent(tt1,lf);
		    if(
			diagram_->tet_is_finite(tt1) ||
			diagram_->tet_is_finite(tt2)
		    ) {
			cells.add_quad_facet(h);
		    }
		    h = diagram_->next_halfedge_around_edge(h,v1,v2);
		} while(h != h0);

		cells.end_cell();

		if(two_sheets) {
		    cells.begin_H_cell(H_sheet_2);
		    cells.copy_facet_planes();
		    cells.end_cell();
		}
	    }
	}
    }

    /**************************************************************************/


    // H2 cells are triangular prisms extruded from tetrahedra facets.
    // Their two triangular and three quadrangular facets are explicitly
    // constructed.
    //
    //   H2 cells equation:
    //   ------------------
    // 	 c = radical_point(i,j,k)
    //       R2 = |pi - c|^2 - wi
    //          = |pj - c|^2 - wj
    //          = |pk - c|^2 - wi
    //   t2*X^2 + t1*(Y^2+Z^2) + R2 = 0

    void Molecule::update_H2_cells(
	index_t b, index_t e, MixedComplexCells& cells
    ) {
	for(index_t tet1 = b; tet1 < e; ++tet1) {
	    for(index_t lf1=0; lf1<4; ++lf1) {
		index_t tet2 = diagram_->tet_adjacent(tet1, lf1);
		if(tet2 < tet1) {
		    continue;
		}
		index_t lf2 = diagram_->find_tet_adjacent(tet2,tet1);
		bool tet1_is_real = is_atom(diagram_->tet_vertex(tet1,lf1));
		bool tet2_is_real = is_atom(diagram_->tet_vertex(tet2,lf2));
		if(!tet1_is_real && !tet2_is_real) {
		    continue;
		}

		index_t lv[3] = {
		    PowerDiagram::tet_facet_lv(lf1,0),
		    PowerDiagram::tet_facet_lv(lf1,1),
		    PowerDiagram::tet_facet_lv(lf1,2)
		};

		index_t v[3] = {
		    diagram_->tet_vertex(tet1,lv[0]),
		    diagram_->tet_vertex(tet1,lv[1]),
		    diagram_->tet_vertex(tet1,lv[2])
		};

		if(!is_atom(v[0]) || !is_atom(v[1]) || !is_atom(v[2])) {
		    continue;
		}

		vec3 p[3];
		double atom_rmax=0.0;
		for(index_t tlv=0; tlv<3; ++tlv) {
		    p[tlv] = atom_pos_[v[tlv]];
		    atom_rmax = std::max(atom_rmax, atom_radius(v[tlv]));
		}

		vec3 axis = normalize(cross(p[1]-p[0],p[2]-p[0]));
		vec3 c = diagram_->radical_point(v[0],v[1],v[2]);
		double R2 =
		    distance2(c,diagram_->vertex(v[0])) - diagram_->weight(v[0]);

		p[0] = mix(p[0], c, shrink_factor_);
		p[1] = mix(p[1], c, shrink_factor_);
		p[2] = mix(p[2], c, shrink_factor_);

		double u1 = -atom_rmax;
		double u2 = atom_rmax;

		// "nibble" [u1,u2] if there is matter in the direction of tet1
		// (negative direction along axis)
		if(tet1_is_real) {
		    double u = dot(mixed_vertex({v[0],tet1})-c,axis);
		    if(u < 0) {
			u1 = std::max(u1,u);
		    }
		}

		// "nibble" [u1,u2] if there is matter in the direction of tet2
		// (positive direction along axis)
		if(tet2_is_real) {
		    double u = dot(mixed_vertex({v[0],tet2})-c,axis);
		    if(u > 0) {
			u2 = std::min(u2,u);
		    }
		}

		double imposter_r2 = 0.0;
		for(index_t lv2=0; lv2<3; ++lv2) {
		    double r2 = length2((p[lv2]-c));
		    imposter_r2 = std::max(imposter_r2,r2);
		}
		const double t1 = -1.0/(1.0-shrink_factor_);
		const double t2 =  1.0/shrink_factor_;
		auto [rmin2, rmax2] = Hcell_radius(t2,t1,R2,u1,u2);
		if(discard_empty_cells_ && rmin2 < 0.0 && rmax2 < 0.0) {
		    continue;
		}
		if(discard_empty_cells_ && rmin2 > imposter_r2) {
		    continue;
		}

		// If we have a 2-sheeted hyperboloid, and if one of u1,u2 is
		// in the gap, we can nibble the [u1,u2] interval (remove the
		// gap)
		if(discard_empty_cells_) {
		    Hcell_restrict(t2,t1,R2,imposter_r2,u1,u2);
		    if(u1 == 0.0 && u2 == 0.0) {
			continue;
		    }
		}

		// if(single_sheet_only_ &&
		//   Hcell_is_two_sheeted(t1,t2,R2,u1,u2)) {
		//    continue;
		//}

		vec3 g1 = c + u1*axis;
		vec3 g2 = c + u2*axis;

		// Try to gain a bit by using cylinder around triangle
		vec3 ct = (1.0/3.0)*(p[0]+p[1]+p[2]);
		double rt2 = std::max(
		    std::max(length2(ct-p[0]),length2(ct-p[1])),
		    length2(ct-p[2])
		);
		if(rt2 < imposter_r2) {
		    imposter_r2 = rt2;
		    g1 = ct + u1*axis;
		    g2 = ct + u2*axis;
		}
		// End of "try to gain a little bit"
		// We should probably try "two sheets" optim.
		// We could generate *two primitives* instead of one !
		// We can nearly have a generic mecanism for that !

		double imposter_r = ::sqrt(imposter_r2);


		cells.begin_H_cell(c, axis, R2, g1, imposter_r, g2, imposter_r);

		index_t h1 =
		    diagram_->make_halfedge_from_t_lv_lv(tet1, lv[0], lv[1]);
		index_t h2 =
		    diagram_->make_halfedge_from_t_lv_lv(tet1, lv[1], lv[2]);
		index_t h3 =
		    diagram_->make_halfedge_from_t_lv_lv(tet1, lv[2], lv[0]);

		cells.add_quad_facet(h1,FLIPPED);
		cells.add_quad_facet(h2,FLIPPED);
		cells.add_quad_facet(h3,FLIPPED);

		if(tet1_is_real) {
		    cells.add_shrunk_tet_facet(tet1,lf1,FLIPPED);
		}
		if(tet2_is_real) {
		    cells.add_shrunk_tet_facet(tet2,lf2,FLIPPED);
		}
		cells.end_cell();
	    }
	}
    }

    /***********************************************************************/

    // S3 cells are shrunk tetrahedra.
    // Their four triangular facets are explicitly constructed.
    //   S3 cells equation:
    //   ------------------
    //      c  = radical_point(i,j,k,l)
    //      R2 = (|pi - c|^2 - wi)*(1-s)
    //         = ...
    //         = (|pl - c|^2 - wl)*(1-s)

    void Molecule::update_S3_cells(
	index_t b, index_t e, MixedComplexCells& cells
    ) {
	for(index_t t = b; t<e; ++t) {
	    index_t v[4] = {
		diagram_->tet_vertex(t,0),
		diagram_->tet_vertex(t,1),
		diagram_->tet_vertex(t,2),
		diagram_->tet_vertex(t,3)
	    };

	    if(
		!is_atom(v[0]) || !is_atom(v[1]) ||
		!is_atom(v[2]) || !is_atom(v[3])
	    ) {
		continue;
	    }

	    vec3 c = tet_dual_[t];
	    vec3 p0 = diagram_->vertex(v[0]);
	    double R2 = (
		distance2(c,p0) - diagram_->weight(v[0])
	    ) * (1.0 - shrink_factor_);

	    // If sphere is imaginary (negative radius) then tet is solid
	    bool carries_surface = (R2 > 0.0);

	    if(!carries_surface) {
		continue;
	    }

	    vec3 p[4] = {
		mixed_vertex({v[0],t}), mixed_vertex({v[1],t}),
		mixed_vertex({v[2],t}), mixed_vertex({v[3],t})
	    };

	    // If tet is entirely contained in sphere then tet is empty
	    carries_surface = false;
	    for(index_t i=0; i<4; ++i) {
		carries_surface = carries_surface || (distance2(c,p[i]) > R2);
	    }

	    if(discard_empty_cells_ && !carries_surface) {
		continue;
	    }

	    // Center of imposter
	    vec3 imp_c = 0.25*(p[0]+p[1]+p[2]+p[3]);

	    // If tet is completely outside sphere then tet is solid
	    carries_surface = false;
	    for(index_t lf=0; lf<4; ++lf) {
		vec3 p1 = p[diagram_->tet_facet_lv(lf,0)];
		vec3 p2 = p[diagram_->tet_facet_lv(lf,1)];
		vec3 p3 = p[diagram_->tet_facet_lv(lf,2)];
		double d2 = Geom::point_triangle_squared_distance(
		    imp_c, p1, p2, p3
		);
		if(d2 < R2) {
		    carries_surface = true;
		    break;
		}
	    }

	    if(discard_empty_cells_ && !carries_surface) {
		continue;
	    }

	    double R = ::sqrt(R2);

	    // radius of imposter
	    double imp_R2 = 0.0;
	    for(index_t i=0; i<4; ++i) {
		imp_R2 = std::max(imp_R2, length2(p[i]-imp_c));
	    }
	    double imp_R = ::sqrt(imp_R2);

	    cells.begin_S_cell(c,R,imp_c,imp_R);

	    cells.add_shrunk_tet_facet(t,0);
	    cells.add_shrunk_tet_facet(t,1);
	    cells.add_shrunk_tet_facet(t,2);
	    cells.add_shrunk_tet_facet(t,3);

	    cells.end_cell();
	}
    }

    /************************************************************************/

    void Molecule::draw() {
	if(nb_atoms() == 0) {
	    return;
	}

	// GLUP140 profile not supported yet in Emscripten
	#ifndef GEO_OS_EMSCRIPTEN
	if(draw_mode_ == DRAW_MESH) {
	    mesh_gfx_.draw_surface();
	    return;
	}
	#endif

	create_shaders_if_needed();

	// All the rest of this function is for drawing
	// the molecular skin surface
	nb_quadrics_ = 0;

	glCullFace(GL_BACK);
	glEnable(GL_CULL_FACE);
	if(draw_mesh_) {
	    glupEnable(GLUP_DRAW_MESH);
	    glupSetMeshWidth(mesh_width_);
	    glupSetColor4fv(GLUP_MESH_COLOR, mesh_color_.data());
	}

	float t1 = float(-1.0/(1.0 - shrink_factor_));
	float t2 = float(1.0 / shrink_factor_);

	GLSL::set_program_uniform_by_name(
	    S_program_, "full_imposters", full_imposters_
	);

	GLSL::set_program_uniform_by_name(
	    H_program_, "full_imposters", full_imposters_
	);

	bool clip=glupIsEnabled(GLUP_CLIPPING) || glupIsEnabled(GLUP_DRAW_MESH);
	clip = clip && (draw_mode_ == DRAW_MSS);

	GLSL::set_program_uniform_by_name(S_program_, "replace_imposter", false);
	GLSL::set_program_uniform_by_name(
	    S_program_, "max_clip_planes", clip ? 1024 : 0
	);
	cells_[CELL_TYPE_S0].draw();

	if(draw_mode_ == DRAW_MSS) {
	    GLSL::set_program_uniform_by_name(
		H_program_, "max_clip_planes", clip ? 1024 : 2
	    );
	    GLSL::set_program_uniform_by_name(H_program_,"cAxisPerp", t1, t2);
	    cells_[CELL_TYPE_H1].draw();

	    GLSL::set_program_uniform_by_name(H_program_,"max_clip_planes",1024);
	    GLSL::set_program_uniform_by_name(H_program_,"cAxisPerp", t2, t1);
	    cells_[CELL_TYPE_H2].draw();

	    GLSL::set_program_uniform_by_name(
		S_program_, "replace_imposter", true
	    );
	    GLSL::set_program_uniform_by_name(S_program_,"max_clip_planes",1024);
	    GLSL::set_program_uniform_by_name(S_program_,"clip_cells", true);
	    cells_[CELL_TYPE_S3].draw();
	}

	glDisable(GL_CULL_FACE);
	glupDisable(GLUP_DRAW_MESH);
    }

    /************************************************************************/

    void Molecule::generate_mesh() {
	Stopwatch W("Meshing");
	SkinSurfaceMesher mesher(
	    *diagram_,
	    atom_pos_[0].data(),
	    atom_weight_.data(),
	    nb_atoms(),
	    shrink_factor_
	);
	Mesh coarse;
	Mesh fine;
	Mesh quality;
	mesher.compute(coarse);

	const MeshingParameters& params = meshing_parameters_;

	if(params.subdivide_steps == 1) {
	    fine.copy(coarse);
	} else {
	    index_t subdivide_steps = params.subdivide_steps;
	    if(subdivide_steps == 0) {
		if(nb_atoms() > 100000) {
		    subdivide_steps = 1;
		} else if(nb_atoms() > 10000) {
		    subdivide_steps = 2;
		} else {
		    subdivide_steps = 3;
		}
	    }
	    // there is room for improvement in this Claude-generated
	    // function that is slow
	    // (uses a std::ordered_map to keep track of per-edge
	    // subdivided vertices)
	    mesher.subdivide(fine,subdivide_steps);
	}

	switch(params.post_processing) {
	case Molecule::MeshingParameters::NONE: {
	    mesh_.copy(fine);
	} break;
	case Molecule::MeshingParameters::REFINE: {
	    // alternative Delaunay-refinement based method as in article
	    mesher.refine(quality);
	    index_t bad = mesher.check_isotopy();
	    Logger::out("Mesher") << bad << " bad elements" << std::endl;
	    mesh_.copy(quality);
	} break;
	case Molecule::MeshingParameters::REMESH: {
	    // here we could use normals to actual surface
	    compute_normals(fine);
	    if(params.remesh.normals_steps != 0) {
		simple_Laplacian_smooth(
		    fine,params.remesh.normals_steps,true
		);
	    }
	    set_anisotropy(fine, params.remesh.anisotropy);
	    index_t nb_vertices = params.remesh.nb_vertices;
	    if(nb_vertices == 0) {
		nb_vertices = fine.vertices.nb()/10;
	    }
	    remesh_smooth(fine, quality, nb_vertices);
	    mesh_.copy(quality);
	} break;
	}
	Logger::out("Mesher") << "done." << std::endl;
#ifndef GEO_OS_EMSCRIPTEN
	mesh_gfx_.set_mesh(&mesh_);
#endif
    }

    /************************************************************************/

    void Molecule::create_shaders_if_needed() {
	static bool first_time = true;
	if(first_time) {
	    register_geomol_shader_utilities();
	    first_time=false;
	}
	if(S_program_ == 0) {
	    Logger::out("geomol") << "Compiling S program" << std::endl;
	    S_program_ = glupCompileProgram(spheres_source);
	    cells_[CELL_TYPE_S0].set_program(S_program_);
	    cells_[CELL_TYPE_S3].set_program(S_program_);
	}
	if(H_program_ == 0) {
	    Logger::out("geomol") << "Compiling H program" << std::endl;
	    H_program_ = glupCompileProgram(hyperboloids_source);
	    cells_[CELL_TYPE_H1].set_program(H_program_);
	    cells_[CELL_TYPE_H2].set_program(H_program_);
	}
	if(empty_VAO_ == 0) {
	    Logger::out("geomol") << "Creating empty VAO" << std::endl;
	    glGenVertexArrays(1, &empty_VAO_);
	}
    }

    /************************************************************************/

    double Molecule::atom_radius_from_type(char c) {
	double result = 1.7;
	switch(c) {
	case 'C':
	    result = 1.7;
	    break;
	case 'O':
	    result = 1.52;
	    break;
	case 'H':
	    result = 1.2;
	    break;
	case 'N':
	    result = 1.55;
	    break;
	case 'S':
	    result = 1.8;
	    break;
	case 'P':
	    result = 1.8;
	    break;
	default:
	    result = 1.7;
	    break;
	}
	return result;
    }

    vec3 Molecule::atom_color_from_type(char c) {
	vec3 result{0.5, 0.5, 0.5};
	switch(c) {
	case 'C':
	    result = {0.1, 0.1, 0.1};
	    break;
	case 'H':
	    result = {0.9, 0.9, 0.9};
	    break;
	case 'O':
	    result = {1.0, 0.0, 0.0};
	    break;
	case 'N':
	    result = {0.0, 0.0, 1.0};
	    break;
	case 'S':
	    result = {1.0, 1.0, 1.0};
	    break;
	default:
	    result = {0.5, 0.5, 0.5};
	}
	return result;
    }

    /************************************************************************/

    void Molecule::MixedComplexCells::clear() {
	cell_facet_ptr_.resize(0);
	cell_facet_ptr_.push_back(0);
	cell_facet_plane_.resize(0);
	cell_eqn_1_.resize(0);
	cell_eqn_2_.resize(0);
	cell_imposter_1_.resize(0);
	cell_imposter_2_.resize(0);
	cell_facet_ptr_bo_.reset();
	cell_facet_plane_bo_.reset();
	cell_eqn_1_bo_.reset();
	cell_eqn_2_bo_.reset();
	cell_imposter_1_bo_.reset();
	cell_imposter_2_bo_.reset();
    }

    void Molecule::MixedComplexCells::append(const MixedComplexCells& rhs) {
	index_t offset = *cell_facet_ptr_.rbegin();
	cell_facet_ptr_.pop_back();
	for(index_t ptr: rhs.cell_facet_ptr_) {
	    cell_facet_ptr_.push_back(ptr + offset);
	}
	cell_facet_plane_.insert(
	    cell_facet_plane_.end(),
	    rhs.cell_facet_plane_.begin(), rhs.cell_facet_plane_.end()
	);
	cell_eqn_1_.insert(
	    cell_eqn_1_.end(),
	    rhs.cell_eqn_1_.begin(), rhs.cell_eqn_1_.end()
	);
	cell_eqn_2_.insert(
	    cell_eqn_2_.end(),
	    rhs.cell_eqn_2_.begin(), rhs.cell_eqn_2_.end()
	);
	cell_imposter_1_.insert(
	    cell_imposter_1_.end(),
	    rhs.cell_imposter_1_.begin(), rhs.cell_imposter_1_.end()
	);
	cell_imposter_2_.insert(
	    cell_imposter_2_.end(),
	    rhs.cell_imposter_2_.begin(), rhs.cell_imposter_2_.end()
	);
    }

    void Molecule::MixedComplexCells::bind_buffers() const {
	bool eqn1 = (cell_eqn_1_.size() != 0);
	bool eqn2 = (cell_eqn_2_.size() != 0);
	bool imposters1 = (cell_imposter_1_.size() != 0);
	bool imposters2 = (cell_imposter_2_.size() != 0);

	bind_buffer(cell_facet_ptr_bo_, cell_facet_ptr_, FACET_PTR_UNIT);
	bind_buffer(cell_facet_plane_bo_, cell_facet_plane_, FACET_PLANE_UNIT);

	if(eqn1) {
	    bind_buffer(cell_eqn_1_bo_, cell_eqn_1_, CELL_EQN_1_UNIT);
	}
	if(eqn2) {
	    bind_buffer(cell_eqn_2_bo_, cell_eqn_2_, CELL_EQN_2_UNIT);
	}
	if(imposters1) {
	    bind_buffer(
		cell_imposter_1_bo_, cell_imposter_1_, CELL_IMPOSTER_1_UNIT
	    );
	}
	if(imposters2) {
	    bind_buffer(
		cell_imposter_2_bo_, cell_imposter_2_, CELL_IMPOSTER_2_UNIT
	    );
	}
	GLUP::BufferObject::set_program_buffer_unit_by_name(
	    program_, "facet_ptr_BO", FACET_PTR_UNIT
	);
	GLUP::BufferObject::set_program_buffer_unit_by_name(
	    program_, "facet_plane_BO", FACET_PLANE_UNIT
	);
	if(eqn1) {
	    GLUP::BufferObject::set_program_buffer_unit_by_name(
		program_, "cell_eqn_1_BO", CELL_EQN_1_UNIT
	    );
	}
	if(eqn2) {
	    GLUP::BufferObject::set_program_buffer_unit_by_name(
		program_, "cell_eqn_2_BO", CELL_EQN_2_UNIT
	    );
	}
	if(imposters1) {
	    GLUP::BufferObject::set_program_buffer_unit_by_name(
		program_, "cell_imposter_1_BO", CELL_IMPOSTER_1_UNIT
	    );
	}
	if(imposters2) {
	    GLUP::BufferObject::set_program_buffer_unit_by_name(
		program_, "cell_imposter_2_BO", CELL_IMPOSTER_2_UNIT
	    );
	}
    }

    void Molecule::MixedComplexCells::draw() const {
	if(!visible_ || nb_cells() == 0) {
	    return;
	}

	glupDisable(GLUP_VERTEX_COLORS);
	glupSetColor3dv(GLUP_FRONT_AND_BACK_COLOR, color().data());
	bind_buffers();
	GLSL::set_program_uniform_by_name(
	    program_, "show_imposters", molecule_.show_imposters()
	);
	glupUpdateUniformState();
	glUseProgram(program_);
	glBindVertexArray(molecule_.empty_VAO_);
	glDrawArrays(GL_TRIANGLES, 0, 6*GLsizei(nb_cells()));
	glBindVertexArray(0);
	glUseProgram(0);
	molecule_.nb_quadrics_ += nb_cells();
    }

    void Molecule::MixedComplexCells::begin_H_cell(const Hyperboloid& H) {
	double r = H.r_max();
	begin_H_cell(
	    H.center_, H.axis_, H.R2_,
	    H.center_+H.u1_*H.axis_, r,
	    H.center_+H.u2_*H.axis_, r
	);
    }

    void Molecule::MixedComplexCells::copy_facet_planes() {
	index_t c = nb_cells()-2;
	for(const vec4f& P: cell_planes(c)) {
	    cell_facet_plane_.push_back(vec4f(P));
	}
    }

    void Molecule::MixedComplexCells::add_shrunk_power_facet(
	index_t h0, bool flipped
    ) {
	index_t v1 = diagram().halfedge_v(h0,0);
	index_t v2 = diagram().halfedge_v(h0,1);
	index_t t = NO_INDEX;
	index_t h = h0;
	do {
	    index_t ht = diagram().halfedge_t(h);
	    if(!diagram().tet_is_infinite(ht)) {
		t = ht;
		break;
	    }
	    h = diagram().next_halfedge_around_edge(h, v1, v2);
	} while(h != h0);
	geo_debug_assert(t != NO_INDEX);
	vec3 p = molecule_.mixed_vertex({v1,t});
	vec3 N = normalize(diagram().vertex(v2) - diagram().vertex(v1));
	add_facet_plane(vec4(N,-dot(N,p)), flipped);
    }

    void Molecule::MixedComplexCells::add_quad_facet(index_t h, bool flipped) {
	index_t lf1 = diagram().halfedge_lf(h);
	index_t v1 = diagram().halfedge_v(h,0);
	index_t v2 = diagram().halfedge_v(h,1);
	index_t t1 = diagram().halfedge_t(h);
	index_t t2 = diagram().tet_adjacent(t1,lf1);
	index_t w1 = diagram().tet_facet_vertex(t1,lf1,0);
	index_t w2 = diagram().tet_facet_vertex(t1,lf1,1);
	index_t w3 = diagram().tet_facet_vertex(t1,lf1,2);
	vec3 Nt1 = cross(
	    diagram().vertex(w2)-diagram().vertex(w1),
	    diagram().vertex(w3)-diagram().vertex(w1)
	);
	vec3 N = cross(
	    Nt1, diagram().vertex(v2)-diagram().vertex(v1)
	);
	N = normalize(N);
	geo_debug_assert(
	    diagram().tet_is_finite(t1) ||
	    diagram().tet_is_finite(t2)
	);
	vec3 p =
	    diagram().tet_is_finite(t1)     ?
	    molecule_.mixed_vertex({v1,t1}) :
	    molecule_.mixed_vertex({v1,t2}) ;
	add_facet_plane(vec4(N,-dot(N,p)), flipped);
    }

    inline vec4 triangle_plane(vec3 p1, vec3 p2, vec3 p3) {
	vec3 N = normalize(cross(p2-p1, p3-p1));
	return vec4(N, -dot(N,p1));
    }

    void Molecule::MixedComplexCells::add_shrunk_tet_facet(
	index_t t, index_t lf, bool flipped
    ) {
	index_t v1 = diagram().tet_facet_vertex(t, lf, 0);
	index_t v2 = diagram().tet_facet_vertex(t, lf, 1);
	index_t v3 = diagram().tet_facet_vertex(t, lf, 2);
	vec4 P = triangle_plane(
	    molecule_.mixed_vertex({v1,t}),
	    molecule_.mixed_vertex({v2,t}),
	    molecule_.mixed_vertex({v3,t})
	);
	add_facet_plane(P, flipped);
    }

/**************************************************************/

}
