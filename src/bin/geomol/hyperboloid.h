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

#ifndef HYPERBOLOID_H
#define HYPERBOLOID_H

#include <geogram/basic/geometry.h>

namespace GEO {


    /**
     * \brief A hyperboloid
     * \details Equation is alpha U^2 + beta (V^2+W^2) + R2 = 0
     */
    class Hyperboloid {
    public:

	Hyperboloid(
	    const vec3& center,
	    const vec3& axis,
	    double alpha,
	    double beta,
	    double R2,
	    double u1,
	    double u2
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
}

#endif
