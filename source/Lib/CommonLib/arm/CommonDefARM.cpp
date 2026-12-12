/* -----------------------------------------------------------------------------
The copyright in this software is being made available under the Clear BSD
License, included below. No patent rights, trademark rights and/or
other Intellectual Property Rights other than the copyrights concerning
the Software are granted under this license.

The Clear BSD License

Copyright (c) 2019-2026, Fraunhofer-Gesellschaft zur Förderung der angewandten Forschung e.V. & The VVenC Authors.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted (subject to the limitations in the disclaimer below) provided that
the following conditions are met:

     * Redistributions of source code must retain the above copyright notice,
     this list of conditions and the following disclaimer.

     * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in the
     documentation and/or other materials provided with the distribution.

     * Neither the name of the copyright holder nor the names of its
     contributors may be used to endorse or promote products derived from this
     software without specific prior written permission.

NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY
THIS LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.


------------------------------------------------------------------------------------------- */

/** \file     CommonDefARM.cpp
 */

#include "CommonDefARM.h"

#if defined( __APPLE__ )
#include <sys/sysctl.h>
#endif

#if defined( _WIN32 )
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#if TARGET_SIMD_ARM_I8MM
#if defined( __linux__ ) || HAVE_ELF_AUX_INFO
#include <sys/auxv.h>  // getauxval / elf_aux_info
#endif
#endif

namespace vvenc
{
#if ENABLE_SIMD_OPT && defined(TARGET_SIMD_ARM)
using namespace arm_simd;

const static std::vector<std::pair<ARM_VEXT, std::string>> vext_names{
  { UNDEFINED, ""       },
  { SCALAR,    "SCALAR" },
  { NEON,      "NEON"   },
#if TARGET_SIMD_ARM_I8MM
  { I8MM,      "I8MM"   },
#endif
#if TARGET_SIMD_ARM_SVE
  { SVE,       "SVE"    },
#endif
#if TARGET_SIMD_ARM_SVE2
  { SVE2,      "SVE2"   },
#endif
};

const std::string& arm_vext_to_string( ARM_VEXT vext )
{
  for( auto& it : vext_names )
  {
    if( it.first == vext )
    {
      return it.second;
    }
  }
  THROW( "Invalid SIMD extension value " << vext );
}

ARM_VEXT string_to_arm_vext( const std::string& ext_name )
{
  if( ext_name.empty() )
  {
    return UNDEFINED;
  }

  for( auto& it : vext_names )
  {
    if( it.second == ext_name )
    {
      return it.first;
    }
  }

  THROW( "Invalid SIMD Mode string: \"" << ext_name << "\"" );
}

#if defined( __linux__ ) || HAVE_ELF_AUX_INFO

// Define hwcap values ourselves: building with an old auxv header where these
// hwcap values are not defined should not prevent features from being enabled.
#define AARCH64_HWCAP_SVE ( 1 << 22 )
#define AARCH64_HWCAP2_SVE2 ( 1 << 1 )
#define AARCH64_HWCAP2_I8MM ( 1 << 13 )

static ARM_VEXT _get_arm_extensions()
{
  // We assume Neon is always supported for relevant Arm processors.
  ARM_VEXT ext = NEON;

#if TARGET_SIMD_ARM_SVE
#if HAVE_ELF_AUX_INFO
  unsigned long hwcap;
  if ( elf_aux_info( AT_HWCAP, &hwcap, sizeof(hwcap) ) != 0 )
    hwcap = 0;
#else
  unsigned long hwcap = getauxval( AT_HWCAP );
#endif
#endif
#if TARGET_SIMD_ARM_I8MM
#if HAVE_ELF_AUX_INFO
  unsigned long hwcap2;
  if ( elf_aux_info( AT_HWCAP2, &hwcap2, sizeof(hwcap2) ) != 0 )
    hwcap2 = 0;
#else
  unsigned long hwcap2 = getauxval( AT_HWCAP2 );
#endif
#endif

#if TARGET_SIMD_ARM_I8MM
  if( hwcap2 & AARCH64_HWCAP2_I8MM )
  {
    ext = I8MM;
#if TARGET_SIMD_ARM_SVE
    if( hwcap & AARCH64_HWCAP_SVE )
    {
      ext = SVE;
#if TARGET_SIMD_ARM_SVE2
      if( hwcap2 & AARCH64_HWCAP2_SVE2 )
      {
        ext = SVE2;
      }
#endif
    }
#endif
  }
#endif

  return ext;
}

#elif defined( __APPLE__ )

static ARM_VEXT _get_arm_extensions()
{
  // We assume Neon is always supported for relevant Apple Silicon processors.
  // The SVE and SVE2 features are not available at time of writing.
#if TARGET_SIMD_ARM_I8MM
  int i8mm = 0;
  size_t len = sizeof( i8mm );
  if( sysctlbyname( "hw.optional.arm.FEAT_I8MM", &i8mm, &len, nullptr, 0 ) == 0 && i8mm != 0 )
  {
    return I8MM;
  }
#endif
  return NEON;
}

#elif defined( _WIN32 )

static ARM_VEXT _get_arm_extensions()
{
  // We assume Neon is always supported for relevant Arm processors.
  ARM_VEXT ext = NEON;

#if TARGET_SIMD_ARM_I8MM && defined( PF_ARM_V82_I8MM_INSTRUCTIONS_AVAILABLE )
  if( IsProcessorFeaturePresent( PF_ARM_V82_I8MM_INSTRUCTIONS_AVAILABLE ) )
  {
    ext = I8MM;
  }
#endif

#if TARGET_SIMD_ARM_SVE && defined( PF_ARM_SVE_INSTRUCTIONS_AVAILABLE )
  if( ext >= I8MM && IsProcessorFeaturePresent( PF_ARM_SVE_INSTRUCTIONS_AVAILABLE ) )
  {
    ext = SVE;
  }
#endif

#if TARGET_SIMD_ARM_SVE2 && defined( PF_ARM_SVE2_INSTRUCTIONS_AVAILABLE )
  if( ext >= SVE && IsProcessorFeaturePresent( PF_ARM_SVE2_INSTRUCTIONS_AVAILABLE ) )
  {
    ext = SVE2;
  }
#endif

  return ext;
}

#else

static ARM_VEXT _get_arm_extensions()
{
  // We assume Neon is always supported for relevant Arm processors.
  return NEON;
}

#endif

ARM_VEXT read_arm_extension_flags( ARM_VEXT request )
{
  static ARM_VEXT max_supported = _get_arm_extensions();
  static ARM_VEXT ext_flags     = max_supported;

  if( request != UNDEFINED )
  {
    if( request > max_supported )
    {
      THROW( "requested SIMD level (" << request << ") not supported by current CPU (max " << max_supported << ")." );
    }
    ext_flags = request;
  }

  return ext_flags;
};

const std::string& read_arm_extension_name()
{
  return arm_vext_to_string( read_arm_extension_flags() );
}
#endif

}   // namespace
