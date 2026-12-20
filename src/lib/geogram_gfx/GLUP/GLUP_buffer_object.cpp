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

#include <geogram_gfx/GLUP/GLUP_buffer_object.h>
#include <geogram_gfx/basic/GLSL.h>
#include <geogram/basic/command_line.h>

// We got switch case with calls to function that have
// [[noreturn]] attribute or not depending on supported
// OpenGL buffer types. This generates warnings for
// unreachable break statements.
#ifdef GEO_COMPILER_CLANG
#  if __has_warning("-Wunreachable-code-break")
#  pragma clang diagnostic ignored "-Wunreachable-code-break"
#  endif
#endif

namespace GLUP {

    bool  BufferObject::class_initialized_ = false;
    bool  BufferObject::GLSL_sources_registered_ = false;
    GLint BufferObject::max_TBO_size_ = 0;
    GLint BufferObject::max_texture_size_ = 0;
    BufferObject::Type BufferObject::default_type_ = UNINITIALIZED;
    GLuint BufferObject::active_binding_point_ = 0;

    /**************** reset() ****************************/

    void BufferObject::reset() {
	switch(type_) {
	case UNINITIALIZED:
	    break;
	case TEXTURE_2D:
	    reset_TEXTURE_2D();
	    break;
	case TBO:
	    reset_TBO();
	    break;
	case SSBO:
	    reset_SSBO();
	    break;
	}
	type_ = UNINITIALIZED;
    }


    void BufferObject::reset_TEXTURE_2D() {
	if(texture_ != 0) {
	    glDeleteTextures(1, &texture_);
	    texture_ = 0;
	}
	width_ = 0;
	height_ = 0;
    }

    void BufferObject::reset_TBO() {
#ifdef GEO_TBO_SUPPORTED
	if(texture_ != 0) {
	    glDeleteTextures(1, &texture_);
	    texture_ = 0;
	}
	if(BO_ != 0) {
	    glDeleteBuffers(1,&BO_);
	    BO_ = 0;
	}
#else
	geo_assert_not_reached;
#endif
    }

    void BufferObject::reset_SSBO() {
#ifdef GEO_SSBO_SUPPORTED
	if(BO_ != 0) {
	    glDeleteBuffers(1,&BO_);
	    BO_ = 0;
	}
#else
	geo_assert_not_reached;
#endif
    }

    /**************** active_binding_point() ****************************/

    void BufferObject::active_binding_point(GLuint bpoint) {
	active_binding_point_ = bpoint;
	switch(default_type()) {
	case UNINITIALIZED:
	    geo_assert_not_reached;
	    break;
	case TEXTURE_2D:
	    active_binding_point_TEXTURE_2D(bpoint);
	    break;
	case TBO:
	    active_binding_point_TBO(bpoint);
	    break;
	case SSBO:
	    active_binding_point_SSBO(bpoint);
	    break;
	}
    }

    void BufferObject::active_binding_point_TEXTURE_2D(GLuint bpoint) {
	glActiveTexture(GL_TEXTURE0 + bpoint);
    }

    void BufferObject::active_binding_point_TBO(GLuint bpoint) {
#ifdef GEO_TBO_SUPPORTED
	glActiveTexture(GL_TEXTURE0 + bpoint);
#else
	geo_argused(bpoint);
	geo_assert_not_reached;
#endif
    }

    void BufferObject::active_binding_point_SSBO(GLuint bpoint) {
	geo_argused(bpoint);
	// Does nothing, bpoint is memorized as active_binding_point_,
	// then bind() does the job.
#ifndef GEO_SSBO_SUPPORTED
	geo_assert_not_reached;
#endif
    }

    /**************** bind() ****************************/

    void BufferObject::bind(GLuint bpoint) {
	if(bpoint != 0) {
	    active_binding_point(bpoint);
	} else {
	    bpoint = active_binding_point_;
	}
	switch(type_) {
	case UNINITIALIZED:
	    geo_assert_not_reached;
	    break;
	case TEXTURE_2D:
	    bind_TEXTURE_2D(bpoint);
	    break;
	case TBO:
	    bind_TBO(bpoint);
	    break;
	case SSBO:
	    bind_SSBO(bpoint);
	    break;
	}
    }

    void BufferObject::bind_TEXTURE_2D(GLuint bpoint) {
	geo_debug_assert(texture_ != 0);
	geo_argused(bpoint);
	glBindTexture(GL_TEXTURE_2D, texture_);
    }

    void BufferObject::bind_TBO(GLuint bpoint) {
	geo_argused(bpoint);
#ifdef GEO_TBO_SUPPORTED
	geo_debug_assert(BO_ != 0 && texture_ != 0);
	glBindTexture(GL_TEXTURE_BUFFER, texture_);
#else
	geo_assert_not_reached;
#endif
    }

    void BufferObject::bind_SSBO(GLuint bpoint) {
#ifdef GEO_SSBO_SUPPORTED
	glBindBufferBase(GL_SHADER_STORAGE_BUFFER,bpoint,BO_);
#else
	geo_argused(bpoint);
	geo_assert_not_reached;
#endif
    }

    /**************************************************************************/

    void BufferObject::initialize_class() {
	if(class_initialized_) {
	    return;
	}

	class_initialized_ = true;

#ifdef GEO_TBO_SUPPORTED
	glGetIntegerv(GL_MAX_TEXTURE_BUFFER_SIZE, &max_TBO_size_);
	GEO::Logger::out("GLUP") << "Max TBO size: " << max_TBO_size_
				 << " pixels" << std::endl;
#endif
	glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture_size_);
	GEO::Logger::out("GLUP") << "Max texture size: "
				 << max_texture_size_
				 << " pixels" << std::endl;


	std::string default_type_str = CmdLine::get_arg("gfx:buffers");
	if(default_type_str == "default") {
	    default_type_ = UNINITIALIZED;
	} else if(default_type_str == "TEXTURE_2D") {
	    default_type_ = TEXTURE_2D;
	} else if(default_type_str == "TBO") {
	    default_type_ = TBO;
	} else if(default_type_str == "SSBO") {
	    default_type_ = SSBO;
	} else {
	    Logger::err("GLUP") << "Invalid buffers type:" << default_type_str
				<< std::endl;
	    exit(-1);
	}

	#ifndef GEO_SSBO_SUPPORTED
	if(default_type_ == SSBO) {
	    Logger::err("GLUP") << "SSBO unsupported, switching to TBO"
				<< std::endl;
	    default_type_ = TBO;
	}
	#endif

	#ifndef GEO_TBO_SUPPORTED
	if(default_type_ == TBO) {
	    Logger::err("GLUP") << "TBO unsupported, switching to TEXTURE_2D"
				<< std::endl;
	    default_type_ = TEXTURE_2D;
	}
	#endif

	if(default_type_ == UNINITIALIZED) {
	    default_type_ = TEXTURE_2D;
#ifdef GEO_TBO_SUPPORTED
	    default_type_ = TBO;
#endif
#ifdef GEO_SSBO_SUPPORTED
	    default_type_ = SSBO;
#endif
	}

	switch(default_type_) {
	case UNINITIALIZED:
	    geo_assert_not_reached;
	    break;
	case TEXTURE_2D:
	    default_type_str = "TEXTURE_2D";
	    break;
	case TBO:
	    default_type_str = "TBO";
	    break;
	case SSBO:
	    default_type_str = "SSBO";
	    break;
	}
	Logger::out("GLUP") << "Buffers: using " << default_type_str
			    << std::endl;
    }

    BufferObject::Type BufferObject::default_type() {
	return default_type_;
    }

    void BufferObject::set_program_buffer_binding_point_by_name(
	GLuint program, const char* name, GLuint bpoint
    ) {
	switch(default_type()) {
	case UNINITIALIZED:
	    geo_assert_not_reached;
	    break;
	case TEXTURE_2D:
	case TBO:
	    // Note: needs to be a GLint, doew not work with GLuint (why?)
	    GLSL::set_program_uniform_by_name(program, name, GLint(bpoint));
	    break;
	case SSBO: {
#ifdef GEO_SSBO_SUPPORTED
	    GLuint block_index = glGetProgramResourceIndex(
		program, GL_SHADER_STORAGE_BLOCK, name
	    );
	    if(block_index == GLuint(-1)) {
		Logger::err("GLUP") << name << ": no such SSBO block"
				    << std::endl;
		return;
	    }
	    glShaderStorageBlockBinding(program, block_index, bpoint);
#else
	    geo_assert_not_reached;
#endif
	} break;
	}
    }

    /***************************************************************************/

    void BufferObject::register_GLSL_sources() {
	if(GLSL_sources_registered_) {
	    return;
	}
	GLSL_sources_registered_ = true;

	if(default_type() == TEXTURE_2D) {
	    GEO::GLSL::register_GLSL_include_file("GLUP/sampler_buffer_types.h",
            R"(
            #define glup_Buffer  sampler2D
            #define glup_iBuffer isampler2D
            #define glup_uBuffer usampler2D
            )"
	    );
	} else if(default_type() == TBO) {
	    GEO::GLSL::register_GLSL_include_file("GLUP/sampler_buffer_types.h",
            R"(
            #define glup_Buffer  samplerBuffer
            #define glup_iBuffer isamplerBuffer
            #define glup_uBuffer usamplerBuffer
            )"
	    );
	};

	if(default_type() == TEXTURE_2D || default_type() == TBO) {
	    GEO::GLSL::register_GLSL_include_file("GLUP/sampler_buffer_unpack.h",
            R"(
            #define glup_float_Buffer glup_Buffer
            #define glup_int_Buffer   glup_iBuffer
            #define glup_uint_Buffer  glup_uBuffer
            #define glup_vec2_Buffer  glup_Buffer
            #define glup_ivec2_Buffer glup_iBuffer
            #define glup_uvec2_Buffer glup_uBuffer
            #define glup_vec3_Buffer  glup_Buffer
            #define glup_ivec3_Buffer glup_iBuffer
            #define glup_uvec3_Buffer glup_uBuffer
            #define glup_vec4_Buffer  glup_Buffer
            #define glup_ivec4_Buffer glup_iBuffer
            #define glup_uvec4_Buffer glup_uBuffer

            float glup_unpack_float(in vec4 v) { return v.x;   }
            vec2  glup_unpack_vec2(in vec4 v)  { return v.xy;  }
            vec3  glup_unpack_vec3(in vec4 v)  { return v.xyz; }
            vec4  glup_unpack_vec4(in vec4 v)  { return v;     }

            int   glup_unpack_int(in ivec4 v)    { return v.x;   }
            ivec2 glup_unpack_ivec2(in ivec4 v)  { return v.xy;  }
            ivec3 glup_unpack_ivec3(in ivec4 v)  { return v.xyz; }
            ivec4 glup_unpack_ivec4(in ivec4 v)  { return v;     }

            uint  glup_unpack_uint(in uvec4 v)   { return v.x;   }
            uvec2 glup_unpack_uvec2(in uvec4 v)  { return v.xy;  }
            uvec3 glup_unpack_uvec3(in uvec4 v)  { return v.xyz; }
            uvec4 glup_unpack_uvec4(in uvec4 v)  { return v;     }

            )"
	    );
	};


	if(default_type() == TEXTURE_2D) {
	    GEO::GLSL::register_GLSL_include_file("GLUP/sampler_buffer_fetch.h",
            R"(
            //import <GLUP/sampler_buffer_types.h>

            vec4 glup_fetch(in glup_Buffer B, in int idx) {
               int W = textureSize(B,0).x;
               return texelFetch(B, ivec2(idx%W,idx/W),0);
            }

            ivec4 glup_fetch(in glup_iBuffer B, in int idx) {
               int W = textureSize(B,0).x;
               return texelFetch(B, ivec2(idx%W,idx/W),0);
            }

            uvec4 glup_fetch(in glup_uBuffer B, in int idx) {
               int W = textureSize(B,0).x;
               return texelFetch(B, ivec2(idx%W,idx/W),0);
            }
            )"
            );
	} else if(default_type() == TBO) {
	  GEO::GLSL::register_GLSL_include_file("GLUP/sampler_buffer_fetch.h",
          R"(
          //import <GLUP/sampler_buffer_types.h>

          vec4 glup_fetch(in samplerBuffer B, in int idx) {
             return texelFetch(B,idx);
          }

          ivec4 glup_fetch(in isamplerBuffer B, in int idx) {
             return texelFetch(B,idx);
          }

          uvec4 glup_fetch(in usamplerBuffer B, in int idx) {
             return texelFetch(B,idx);
          }
          )"
          );
	}

	if(default_type() == TEXTURE_2D || default_type() == TBO) {
	  GEO::GLSL::register_GLSL_include_file("GLUP/buffers.h",
          R"(
          //import <GLUP/sampler_buffer_types.h>
          //import <GLUP/sampler_buffer_fetch.h>
          //import <GLUP/sampler_buffer_unpack.h>
          #define GLUP_DECLARE_BUFFER(T,name) \
             uniform glup_##T##_Buffer name##_BO; \
             T name(int idx) {return glup_unpack_##T(glup_fetch(name##_BO,idx));}
          )"
	  );
	} else if(default_type() == SSBO) {
	    GEO::GLSL::register_GLSL_include_file("GLUP/buffers.h",
            R"(
            // #define GLUP_SSBO
            #define GLUP_DECLARE_BUFFER(T,X) \
              layout(std430) readonly buffer X##_BO { T X##_d[]; }; \
              T X(int idx) { return X##_d[idx]; }
            )"
	    );

	}


    }

    /***************************************************************************/

}
