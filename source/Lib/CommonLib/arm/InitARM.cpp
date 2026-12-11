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

/*
 * \ingroup CommonLib
 * \file    InitARM.cpp
 * \brief   Initialize encoder SIMD functions.
 */

#include "CommonDefARM.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/InterpolationFilter.h"
#include "CommonLib/TrQuant.h"
#include "CommonLib/RdCost.h"
#include "CommonLib/Buffer.h"
#include "CommonLib/TrQuant_EMT.h"
#include "CommonLib/IntraPrediction.h"
#include "CommonLib/LoopFilter.h"
#include "CommonLib/Picture.h"
#include "CommonLib/MCTF.h"
#include "CommonLib/AffineGradientSearch.h"
#include "CommonLib/AdaptiveLoopFilter.h"
#include "CommonLib/SampleAdaptiveOffset.h"
#include "EncoderLib/BvSearchOps.h"
#include "EncoderLib/EncAdaptiveLoopFilter.h"
#include "EncoderLib/SEIFilmGrainAnalyzer.h"
#include "EncoderLib/CuTree.h"

namespace vvenc
{

#ifdef TARGET_SIMD_ARM

#if ENABLE_SIMD_OPT_ALF
void AdaptiveLoopFilter::initAdaptiveLoopFilterARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initAdaptiveLoopFilterARM<NEON>();
  }
}

void EncAdaptiveLoopFilter::initEncAdaptiveLoopFilterARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initEncAdaptiveLoopFilterARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initEncAdaptiveLoopFilterARM<SVE>();
  }
#endif
}
#endif

#if ENABLE_SIMD_OPT_AFFINE_ME
void AffineGradientSearch::initAffineGradientSearchARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initAffineGradientSearchARM<NEON>();
  }
}
#endif

#if ENABLE_SIMD_OPT
void BvSearchOps::initBvSearchOpsARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initBvSearchOpsARM<NEON>();
  }
}
#endif

#if ENABLE_SIMD_OPT_QUANT
void DepQuant::initDepQuantARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initDepQuantARM<NEON>();
  }
}

void Quant::initQuantARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initQuantARM<NEON>();
  }
}
#endif // ENABLE_SIMD_OPT_QUANT

#if ENABLE_SIMD_OPT_MCIF
void InterpolationFilter::initInterpolationFilterARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initInterpolationFilterARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initInterpolationFilterARM<SVE>();
  }
#endif
}
#endif

#if ENABLE_SIMD_OPT_BUFFER
void PelBufferOps::initPelBufOpsARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initPelBufOpsARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initPelBufOpsARM<SVE>();
  }
#endif // TARGET_SIMD_ARM_SVE
}
#endif

#if ENABLE_SIMD_OPT_DIST
void RdCost::initRdCostARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initRdCostARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initRdCostARM<SVE>();
  }
#endif // TARGET_SIMD_ARM_SVE
#if TARGET_SIMD_ARM_SVE2
  if( vext >= SVE2 )
  {
    _initRdCostARM<SVE2>();
  }
#endif // TARGET_SIMD_ARM_SVE2
}
#endif

#if ENABLE_SIMD_OPT_FGA
void FGAnalyzer::initFGAnalyzerARM( FgaRowKernels& k )
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initFGAnalyzerARM<NEON>( k );
  }
}
#endif // ENABLE_SIMD_OPT_FGA

#if ENABLE_SIMD_OPT_MCTF
void MotionSearch::initMotionSearch_ARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initMotionSearch_ARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initMotionSearch_ARM<SVE>();
  }
#endif // TARGET_SIMD_ARM_SVE
}

void MCTF::initMCTF_ARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initMCTF_ARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initMCTF_ARM<SVE>();
  }
#endif // TARGET_SIMD_ARM_SVE
}
#endif // ENABLE_SIMD_OPT_MCTF

#if ENABLE_SIMD_OPT_SAO
void SampleAdaptiveOffset::initSampleAdaptiveOffsetARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initSampleAdaptiveOffsetARM<NEON>();
  }
}
#endif

#if ENABLE_SIMD_TRAFO
void TCoeffOps::initTCoeffOpsARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initTCoeffOpsARM<NEON>();
  }
#if TARGET_SIMD_ARM_I8MM
  if( vext >= I8MM )
  {
    _initTCoeffOpsARM<I8MM>();
  }
#endif  // TARGET_SIMD_ARM_I8MM
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initTCoeffOpsARM<SVE>();
  }
#endif  // TARGET_SIMD_ARM_SVE
}

void TrQuant::initTrQuantARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initTrQuantARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE
  if( vext >= SVE )
  {
    _initTrQuantARM<SVE>();
  }
#endif  // TARGET_SIMD_ARM_SVE
}
#endif  // ENABLE_SIMD_TRAFO

#if ENABLE_SIMD_OPT_BDOF
void InterPredInterpolation::initInterPredictionARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initInterPredictionARM<NEON>();
  }
#if TARGET_SIMD_ARM_SVE && ENABLE_SIMD_OPT_MCIF
  if( vext >= SVE )
  {
    _initInterPredictionARM<SVE>();
  }
#endif
}
#endif

#if ENABLE_SIMD_OPT_INTRAPRED
void IntraPrediction::initIntraPredictionARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initIntraPredictionARM<NEON>();
  }
}
#endif

#if ENABLE_SIMD_DBLF
void LoopFilter::initLoopFilterARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initLoopFilterARM<NEON>();
  }
}
#endif  // ENABLE_SIMD_DBLF

#if ENABLE_SIMD_OPT
void CuTree::initCuTreeARM()
{
  auto vext = read_arm_extension_flags();
  if( vext >= NEON )
  {
    _initCuTreeARM<NEON>();
  }
}
#endif

#endif  // TARGET_SIMD_ARM

}   // namespace
