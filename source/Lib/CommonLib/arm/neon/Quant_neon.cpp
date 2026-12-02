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
/**
 * \file Quant_neon.cpp
 * \brief Neon implementation of quantization functions for Arm.
 */
// ====================================================================================================================
// Includes
// ====================================================================================================================

#include <arm_neon.h>

#include "CommonDefARM.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/Quant.h"
#include "CommonLib/arm/mem_neon.h"
#include "CommonLib/arm/neon/sum_neon.h"

//! \ingroup CommonLib
//! \{

#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT_QUANT

namespace vvenc
{

// Mirrors needRdoqCore (Quant.cpp): a reduction over the coefficient
// buffer that returns true as soon as any coefficient survives
// quantization. Real call sites always pass a numCoeff that is a
// multiple of four (efArea = width * min(height,32), both powers of
// two), so the bulk of the buffer is handled 8 coefficients at a time
// with a 4-wide remainder step.
//
// The scalar test is ( abs(iLevel)*quantCoeff + offset ) >> shift != 0.
// That sum is non-negative in the real call domain (coeff clipped to
// +-2^15, quantCoeff and offset always positive), so it's non-zero iff
// abs(iLevel)*quantCoeff >= (1<<shift) - offset =: rem, and since
// quantCoeff is always a positive constant (g_quantScales), that's
// abs(iLevel) >= ceil(rem/quantCoeff) =: levelThresh, i.e.
//   iLevel >= levelThresh || iLevel <= -levelThresh.
// levelThresh fits comfortably in int32 for the real shift range
// [13,29] (max ~34800). The ceil via (rem+quantCoeff-1)/quantCoeff is
// only proven correct here for rem>=0, which always holds in the real
// domain.
//
// This does one scalar division per call, then two vector compares per
// chunk. Comparing iLevel*quantCoeff against +-rem directly avoids the
// division at the cost of a per-element multiply instead; not used here
// because it is slower for the numCoeff values real call sites pass.
static bool needRdoqNeon( const TCoeff* pCoeff, size_t numCoeff, int quantCoeff, int64_t offset, int shift )
{
  CHECKD( numCoeff % 4 != 0, "numCoeff must be a multiple of four" );

  const int64_t  rem         = ( ( int64_t )1 << shift ) - offset;
  const int32_t  levelThresh = ( int32_t )( ( rem + quantCoeff - 1 ) / quantCoeff );

  const int32x4_t vposThresh = vdupq_n_s32( levelThresh );
  const int32x4_t vnegThresh = vdupq_n_s32( -levelThresh );

  auto survivors = [&]( int32x4_t c ) -> uint32x4_t {
    return vorrq_u32( vcgeq_s32( c, vposThresh ), vcleq_s32( c, vnegThresh ) );
  };

  size_t i = 0;
  for( ; i + 8 <= numCoeff; i += 8 )
  {
    const uint32x4_t s0 = survivors( vld1q_s32( pCoeff + i ) );
    const uint32x4_t s1 = survivors( vld1q_s32( pCoeff + i + 4 ) );

    if( any_lane_set_u32x4( vorrq_u32( s0, s1 ) ) )
      return true;
  }
  if( i < numCoeff )
  {
    const uint32x4_t s0 = survivors( vld1q_s32( pCoeff + i ) );
    if( any_lane_set_u32x4( s0 ) )
      return true;
  }
  return false;
}

// Mirrors DeQuantCore (Quant.cpp). Per coefficient:
//   q  = clip(piQCoef[x], -inputMaximum-1, inputMaximum)
//   v  = rightShift > 0 ? (q*scale + (1 << (rightShift-1))) >> rightShift
//                        :  q*scale * (1 << -rightShift)
//   piCoef[x] = clip(v, -transformMaximum-1, transformMaximum)
//
// vrshlq_s32 with a per-lane shift count of -rightShift reproduces both
// branches exactly: for rightShift>0 (negative count) SRSHL adds the same
// rounding half-unit before an arithmetic right shift; for rightShift<=0
// (non-negative count) it's a plain left shift, numerically the same as
// the scalar's unrounded multiplication by `1 << -rightShift`. TCoeffSig is
// int16, TCoeff/Intermediate_Int are int32, so a single widening multiply
// (vmull_n_s16) into 32-bit lanes replaces DeQuantCore's Intermediate_Int
// arithmetic; no 64-bit lanes are needed. Overflow check for the real
// (bitDepth, QP, shape) domain of this
// codebase: the most negative rightShift this encoder's parameter formulas
// can produce is -10, reached by an SBT-halved 2x2 chroma sub-block (e.g.
// an 8x4 -- or 4x8 -- inter CU in 4:2:0 has 4x2 -- or 2x4 -- chroma, and a
// single vertical- or horizontal-half SBT split halves that once more to
// 2x2; SBT cannot recurse into a second split of an already-SBT-split TU,
// so this is the only way to reach it) at QP_per's maximum (10 at 8-bit, 12
// at 10-bit). At that shift inputMaximum -- derived at the call site as
// (1 << (min(16, 25+rightShift) - 1)) - 1 -- is itself only 16383, not
// 32767, and clip(q, -inputMaximum-1, inputMaximum) admits the asymmetric
// minimum -16384, so |q*scale| <= 16384*102 < 2^21, and the largest left
// shift (10) keeps the shifted product under 2^31 - 1. inputMaximum only
// reaches its ordinary 32767 for rightShift >= -9, where the same argument
// (|q| <= 32768) holds a fortiori.
//
// Real call sites (Quant::dequant's !enableScalingLists path) always pass
// a width (maxX+1) that is 1 (degenerate ISP), 2 (e.g. 2x4/4x2/2x2 chroma),
// 4, or a multiple of 8 (ordinary transform sizes up to 64) -- never 3, 5,
// 6, or 7. Each width uses an exactly-sized tight load/store (no over-read
// or over-write).
//
// Each width gets its own top-level, non-overlapping loop (rather than a
// width check re-evaluated on every row inside one shared loop), and input
// clipping is applied once per load at whatever vector width that load
// already has the data in -- 4 lanes for width 1/2/4, 8 lanes for width>=8
// -- instead of being repeated separately on the low and high halves of an
// 8-lane load. width==1 additionally batches four rows (when available)
// into a single 4-lane vector, since piCoef's row stride is exactly one
// TCoeff there, so four scalar rows can share one multiply/shift/store
// instead of doing all three per row.
static void dequantNeon( const int maxX, const int maxY, const int scale, const TCoeffSig* const piQCoef,
                          const size_t piQCfStride, TCoeff* const piCoef, const int rightShift,
                          const int inputMaximum, const TCoeff transformMaximum )
{
  const int width = maxX + 1;
  CHECKD( !( width == 1 || width == 2 || width == 4 || ( width >= 8 && ( width & 7 ) == 0 ) ),
          "width must be 1, 2, 4, or a multiple of eight" );

  const int16x4_t vInputMax  = vdup_n_s16( ( int16_t )inputMaximum );
  const int16x4_t vInputMin  = vdup_n_s16( ( int16_t )( -inputMaximum - 1 ) );
  const int16x8_t vInputMaxQ = vdupq_n_s16( ( int16_t )inputMaximum );
  const int16x8_t vInputMinQ = vdupq_n_s16( ( int16_t )( -inputMaximum - 1 ) );
  const int32x4_t vShift     = vdupq_n_s32( -rightShift );
  const int32x4_t vTMax      = vdupq_n_s32( transformMaximum );
  const int32x4_t vTMin      = vdupq_n_s32( -transformMaximum - 1 );

  // Multiply/round-shift/output-clip only; callers input-clip q themselves,
  // once, before calling this.
  auto scaleShiftClip = [&]( int16x4_t q ) -> int32x4_t {
    int32x4_t v = vmull_n_s16( q, ( int16_t )scale );
    v           = vrshlq_s32( v, vShift );
    return vmaxq_s32( vminq_s32( v, vTMax ), vTMin );
  };

  if( width == 1 )
  {
    int y = 0;
    for( ; y + 4 <= maxY + 1; y += 4 )
    {
      int16x4_t q = vdup_n_s16( 0 );
      q = vld1_lane_s16( piQCoef + ( size_t )( y + 0 ) * piQCfStride, q, 0 );
      q = vld1_lane_s16( piQCoef + ( size_t )( y + 1 ) * piQCfStride, q, 1 );
      q = vld1_lane_s16( piQCoef + ( size_t )( y + 2 ) * piQCfStride, q, 2 );
      q = vld1_lane_s16( piQCoef + ( size_t )( y + 3 ) * piQCfStride, q, 3 );
      q = vmax_s16( vmin_s16( q, vInputMax ), vInputMin );
      vst1q_s32( piCoef + y, scaleShiftClip( q ) );
    }
    for( ; y <= maxY; y++ )
    {
      int16x4_t q = vld1_lane_s16( piQCoef + ( size_t )y * piQCfStride, vdup_n_s16( 0 ), 0 );
      q           = vmax_s16( vmin_s16( q, vInputMax ), vInputMin );
      vst1q_lane_s32( piCoef + y, scaleShiftClip( q ), 0 );
    }
    return;
  }

  if( width == 2 )
  {
    for( int y = 0; y <= maxY; y++ )
    {
      int16x4_t q = vmax_s16( vmin_s16( load_s16x2( piQCoef + y * piQCfStride ), vInputMax ), vInputMin );
      vst1_s32( piCoef + y * width, vget_low_s32( scaleShiftClip( q ) ) );
    }
    return;
  }

  if( width == 4 )
  {
    for( int y = 0; y <= maxY; y++ )
    {
      int16x4_t q = vmax_s16( vmin_s16( vld1_s16( piQCoef + y * piQCfStride ), vInputMax ), vInputMin );
      vst1q_s32( piCoef + y * width, scaleShiftClip( q ) );
    }
    return;
  }

  for( int y = 0; y <= maxY; y++ )
  {
    const TCoeffSig* src = piQCoef + y * piQCfStride;
    TCoeff*          dst = piCoef + y * width;

    for( int x = 0; x < width; x += 8 )
    {
      int16x8_t s = vld1q_s16( src + x );
      s           = vmaxq_s16( vminq_s16( s, vInputMaxQ ), vInputMinQ );
      vst1q_s32( dst + x, scaleShiftClip( vget_low_s16( s ) ) );
      vst1q_s32( dst + x + 4, scaleShiftClip( vget_high_s16( s ) ) );
    }
  }
}

// Quantize four coefficients from one row of a complete 4x4 coding group.
// quantNeon handles the last-nonzero scan and threshold skipping, and uses
// the scalar path for other group shapes or a partial final group.
//
// For each coefficient c, matching QuantCore:
//   p = abs(c) * defaultQuantisationCoefficient
//   t = p + iAdd; q = t >> iQBits
//   deltaU = ((t & ((int64_t(1) << iQBits) - 1)) - iAdd) >> qBits8
// Accumulate q before restoring the sign and clipping the output.
//
// Reinterpreting vabsq_s32 as unsigned gives vmull_u32 the magnitude bit
// pattern, including 0x80000000 for INT_MIN. This also matches the x86
// unsigned multiply; scalar abs(INT_MIN) is undefined, but that input is
// outside the encoder's coefficient domain. The low/high products retain
// coefficient order when narrowed and combined.
//
// Products and rounded sums fit signed 64-bit lanes. vshlq_s64 performs the
// arithmetic right shifts required by QuantCore. For deltaU, its low 32
// bits also match a logical right shift as long as qBits8 <= 32 (i.e.
// iQBits <= 40): the sign-fill bits then lie entirely above the retained
// bits, and real iQBits values stay far below that.
//
// SignHiding is a template parameter so the per-call choice is made outside
// the coefficient-group loops and deltaU work is omitted when sign hiding
// is disabled.
template<bool SignHiding>
static inline void quantCG4x4Neon( const CCoeffBuf& piCoef, CoeffSigBuf& piQCoef, TCoeff* deltaU, int uiBlockPos,
                                    const uint32x4_t vQuantCoeff, const int64x2_t vAdd, const int64x2_t vQMask,
                                    const int64x2_t vNegQBits, const int64x2_t vNegQBits8, const int32x4_t vMin,
                                    const int32x4_t vMax, int32x4_t& vAbsSum )
{
  const int32x4_t  vLevel = vld1q_s32( &piCoef.buf[uiBlockPos] );
  const uint32x4_t vSign  = vreinterpretq_u32_s32( vshrq_n_s32( vLevel, 31 ) );
  const uint32x4_t vAbs   = vreinterpretq_u32_s32( vabsq_s32( vLevel ) );

  const uint64x2_t p0u = vmull_u32( vget_low_u32( vAbs ), vget_low_u32( vQuantCoeff ) );
  const uint64x2_t p1u = vmull_u32( vget_high_u32( vAbs ), vget_high_u32( vQuantCoeff ) );
  const int64x2_t  p0  = vreinterpretq_s64_u64( p0u );
  const int64x2_t  p1  = vreinterpretq_s64_u64( p1u );

  const int64x2_t t0 = vaddq_s64( p0, vAdd );
  const int64x2_t t1 = vaddq_s64( p1, vAdd );
  const int64x2_t q0 = vshlq_s64( t0, vNegQBits );
  const int64x2_t q1 = vshlq_s64( t1, vNegQBits );

  if( SignHiding )
  {
    const int64x2_t du0 = vshlq_s64( vsubq_s64( vandq_s64( t0, vQMask ), vAdd ), vNegQBits8 );
    const int64x2_t du1 = vshlq_s64( vsubq_s64( vandq_s64( t1, vQMask ), vAdd ), vNegQBits8 );
    vst1q_s32( &deltaU[uiBlockPos], vcombine_s32( vmovn_s64( du0 ), vmovn_s64( du1 ) ) );
  }

  const int32x4_t qMag = vcombine_s32( vmovn_s64( q0 ), vmovn_s64( q1 ) );
  vAbsSum             = vaddq_s32( vAbsSum, qMag );

  const int32x4_t signedQ = vsubq_s32( veorq_s32( qMag, vreinterpretq_s32_u32( vSign ) ), vreinterpretq_s32_u32( vSign ) );
  const int32x4_t clipped = vminq_s32( vMax, vmaxq_s32( vMin, signedQ ) );
  vst1_s16( &piQCoef.buf[uiBlockPos], vqmovn_s32( clipped ) );
}

static void quantNeon( const TransformUnit tu, const ComponentID compID, const CCoeffBuf& piCoef,
                        CoeffSigBuf piQCoef, TCoeff& uiAbsSum, int& lastScanPos, TCoeff* deltaU,
                        const int defaultQuantisationCoefficient, const int iQBits, const int64_t iAdd,
                        const TCoeff entropyCodingMinimum, const TCoeff entropyCodingMaximum, const bool signHiding,
                        const TCoeff m_thrVal )
{
  CoeffCodingContext cctx( tu, compID, signHiding );

  const CompArea& rect    = tu.blocks[compID];
  const uint32_t  uiWidth  = rect.width;
  const uint32_t  uiHeight = rect.height;

  const uint32_t log2CGSize = cctx.log2CGSize();
  uiAbsSum                   = 0;
  const int iCGSize          = 1 << log2CGSize;

  const uint32_t lfnstIdx = tu.cu->lfnstIdx;
  const int      iCGNum =
      lfnstIdx > 0 ? 1
                   : std::min<int>( JVET_C0024_ZERO_OUT_TH, uiWidth ) * std::min<int>( JVET_C0024_ZERO_OUT_TH, uiHeight ) >>
                         cctx.log2CGSize();
  int iScanPos = ( iCGNum << log2CGSize ) - 1;

  if( lfnstIdx > 0 && ( ( uiWidth == 4 && uiHeight == 4 ) || ( uiWidth == 8 && uiHeight == 8 ) ) )
    iScanPos = 7;

  // Find first non-zero coeff (scalar, identical to QuantCore/QuantCoreSIMD).
  for( ; iScanPos > 0; iScanPos-- )
  {
    const uint32_t uiBlkPos = cctx.blockPos( iScanPos );
    if( piCoef.buf[uiBlkPos] )
      break;
  }

  TCoeff thres = 0, useThres = 0;
  if( iQBits )
    thres = TCoeff( ( int64_t( m_thrVal ) << ( iQBits - 1 ) ) );
  else
    thres = TCoeff( ( int64_t( m_thrVal >> 1 ) << iQBits ) );
  useThres = thres / ( defaultQuantisationCoefficient << 2 );

  const bool is4x4sbb = log2CGSize == 4 && cctx.log2CGWidth() == 2;

  int subSetId = iScanPos >> log2CGSize;
  if( is4x4sbb && iScanPos >= 16 )
  {
    const int32x4_t vThres = vdupq_n_s32( useThres );
    for( ; subSetId >= 1; subSetId-- )
    {
      const int      iScanPosinCG = iScanPos & ( iCGSize - 1 );
      const int      firstTestPos = iScanPos - iScanPosinCG;
      uint32_t       uiBlkPos     = cctx.blockPos( firstTestPos );

      uint32x4_t anyOver = vcgtq_s32( vabsq_s32( vld1q_s32( &piCoef.buf[uiBlkPos] ) ), vThres );
      uiBlkPos += uiWidth;
      anyOver = vorrq_u32( anyOver, vcgtq_s32( vabsq_s32( vld1q_s32( &piCoef.buf[uiBlkPos] ) ), vThres ) );
      uiBlkPos += uiWidth;
      anyOver = vorrq_u32( anyOver, vcgtq_s32( vabsq_s32( vld1q_s32( &piCoef.buf[uiBlkPos] ) ), vThres ) );
      uiBlkPos += uiWidth;
      anyOver = vorrq_u32( anyOver, vcgtq_s32( vabsq_s32( vld1q_s32( &piCoef.buf[uiBlkPos] ) ), vThres ) );

      if( any_lane_set_u32x4( anyOver ) )
        break;

      iScanPos -= iScanPosinCG + 1;
    }
  }

  const int qBits8 = iQBits - 8;
  piQCoef.memset( 0 );
  lastScanPos = iScanPos;

  if( is4x4sbb && ( iScanPos & 15 ) == 15 )
  {
    const uint32x4_t vQuantCoeff = vreinterpretq_u32_s32( vdupq_n_s32( defaultQuantisationCoefficient ) );
    const int64x2_t vAdd        = vdupq_n_s64( iAdd );
    const int64x2_t vQMask      = vdupq_n_s64( ( int64_t( 1 ) << iQBits ) - 1 );
    const int64x2_t vNegQBits   = vdupq_n_s64( -(int64_t)iQBits );
    const int64x2_t vNegQBits8  = vdupq_n_s64( -(int64_t)qBits8 );
    const int32x4_t vMin        = vdupq_n_s32( entropyCodingMinimum );
    const int32x4_t vMax        = vdupq_n_s32( entropyCodingMaximum );
    int32x4_t       vAbsSum     = vdupq_n_s32( 0 );

    if( signHiding )
    {
      for( subSetId = iScanPos >> log2CGSize; subSetId >= 0; subSetId-- )
      {
        int uiBlockPos = cctx.blockPos( subSetId << log2CGSize );
        for( int line = 0; line < 4; line++, uiBlockPos += uiWidth )
        {
          quantCG4x4Neon<true>( piCoef, piQCoef, deltaU, uiBlockPos, vQuantCoeff, vAdd, vQMask, vNegQBits,
                                vNegQBits8, vMin, vMax, vAbsSum );
        }
      }
    }
    else
    {
      for( subSetId = iScanPos >> log2CGSize; subSetId >= 0; subSetId-- )
      {
        int uiBlockPos = cctx.blockPos( subSetId << log2CGSize );
        for( int line = 0; line < 4; line++, uiBlockPos += uiWidth )
        {
          quantCG4x4Neon<false>( piCoef, piQCoef, deltaU, uiBlockPos, vQuantCoeff, vAdd, vQMask, vNegQBits,
                                 vNegQBits8, vMin, vMax, vAbsSum );
        }
      }
    }

    uiAbsSum += horizontal_add_s32x4( vAbsSum );
  }
  else
  {
    for( int currPos = 0; currPos <= iScanPos; currPos++ )
    {
      const int    uiBlockPos = cctx.blockPos( currPos );
      const TCoeff iLevel     = piCoef.buf[uiBlockPos];
      const TCoeff iSign      = ( iLevel < 0 ? -1 : 1 );

      const int64_t tmpLevel            = (int64_t)abs( iLevel ) * defaultQuantisationCoefficient;
      const TCoeff  quantisedMagnitude  = TCoeff( ( tmpLevel + iAdd ) >> iQBits );
      if( signHiding )
      {
        deltaU[uiBlockPos] = (TCoeff)( ( tmpLevel - ( (int64_t)quantisedMagnitude << iQBits ) ) >> qBits8 );
      }
      uiAbsSum += quantisedMagnitude;
      const TCoeff quantisedCoefficient = quantisedMagnitude * iSign;
      piQCoef.buf[uiBlockPos]           = Clip3<TCoeff>( entropyCodingMinimum, entropyCodingMaximum, quantisedCoefficient );
    }
  }
}

// BDPCM residuals (Quant::xFwdResDPCM / xInvResDPCMVer) for blocks a multiple of 4 wide; other widths go to the C
// versions. The forward residual is a 16-bit wrap-around subtraction, the vertical inverse a 16-bit saturating addition,
// as in the C versions.
static void fwdResDPCMNeon( TCoeffSig* coef, const ptrdiff_t stride, const int width, const int height, const bool vertical )
{
  if( width & 3 )
  {
    Quant::fwdResDPCMCore( coef, stride, width, height, vertical );
    return;
  }

  if( !vertical && width == 4 )
  {
    // two rows per vector: shifting each 64-bit row left by one coefficient gives its left neighbours, with a zero
    // shifted in for the first coefficient, which stays
    int y = 0;
    for( ; y + 2 <= height; y += 2, coef += 2 * stride )
    {
      const int16x4_t row0 = vld1_s16( coef );
      const int16x4_t row1 = vld1_s16( coef + stride );
      const int16x8_t cur  = vcombine_s16( row0, row1 );
      const int16x8_t left = vreinterpretq_s16_u64( vshlq_n_u64( vreinterpretq_u64_s16( cur ), 16 ) );
      const int16x8_t diff = vsubq_s16( cur, left );
      vst1_s16( coef, vget_low_s16( diff ) );
      vst1_s16( coef + stride, vget_high_s16( diff ) );
    }
    if( y < height )
    {
      const int16x4_t cur  = vld1_s16( coef );
      const int16x4_t left = vreinterpret_s16_u64( vshl_n_u64( vreinterpret_u64_s16( cur ), 16 ) );
      vst1_s16( coef, vsub_s16( cur, left ) );
    }
  }
  else if( !vertical )
  {
    // per column strip, right to left, so that the coefficients left of a strip are still the originals when it reads
    // them; the first coefficient of a row has no left neighbour and stays (the first strip shifts a zero in)
    int x = width;
    if( width & 4 )
    {
      x -= 4;
      for( int y = 0; y < height; y++ )
      {
        TCoeffSig* const p    = coef + y * stride + x;
        const int16x4_t  cur  = vld1_s16( p );
        const int16x4_t  left = vld1_s16( p - 1 );
        vst1_s16( p, vsub_s16( cur, left ) );
      }
    }
    for( x -= 8; x > 0; x -= 8 )
    {
      for( int y = 0; y < height; y++ )
      {
        TCoeffSig* const p    = coef + y * stride + x;
        const int16x8_t  cur  = vld1q_s16( p );
        const int16x8_t  left = vld1q_s16( p - 1 );
        vst1q_s16( p, vsubq_s16( cur, left ) );
      }
    }
    for( int y = 0; y < height; y++ )
    {
      TCoeffSig* const p    = coef + y * stride;
      const int16x8_t  cur  = vld1q_s16( p );
      const int16x8_t  left = vextq_s16( vdupq_n_s16( 0 ), cur, 7 );
      vst1q_s16( p, vsubq_s16( cur, left ) );
    }
  }
  else
  {
    // per column strip, top down: each row minus the original row above it
    int x = 0;
    for( ; x + 8 <= width; x += 8 )
    {
      int16x8_t up = vld1q_s16( coef + x );
      for( int y = 1; y < height; y++ )
      {
        const int16x8_t cur = vld1q_s16( coef + y * stride + x );
        vst1q_s16( coef + y * stride + x, vsubq_s16( cur, up ) );
        up = cur;
      }
    }
    if( x < width )
    {
      int16x4_t up = vld1_s16( coef + x );
      for( int y = 1; y < height; y++ )
      {
        const int16x4_t cur = vld1_s16( coef + y * stride + x );
        vst1_s16( coef + y * stride + x, vsub_s16( cur, up ) );
        up = cur;
      }
    }
  }
}

static void invResDPCMVerNeon( const TCoeffSig* coef, const ptrdiff_t coefStride, TCoeffSig* dst, const ptrdiff_t dstStride, const int width, const int height )
{
  if( width & 3 )
  {
    Quant::invResDPCMVerCore( coef, coefStride, dst, dstStride, width, height );
    return;
  }

  // per column strip, top down: the running sum of the rows
  int x = 0;
  for( ; x + 8 <= width; x += 8 )
  {
    int16x8_t sum = vld1q_s16( coef + x );
    vst1q_s16( dst + x, sum );
    for( int y = 1; y < height; y++ )
    {
      const int16x8_t c = vld1q_s16( coef + y * coefStride + x );
      sum = vqaddq_s16( sum, c );
      vst1q_s16( dst + y * dstStride + x, sum );
    }
  }
  if( x < width )
  {
    int16x4_t sum = vld1_s16( coef + x );
    vst1_s16( dst + x, sum );
    for( int y = 1; y < height; y++ )
    {
      const int16x4_t c = vld1_s16( coef + y * coefStride + x );
      sum = vqadd_s16( sum, c );
      vst1_s16( dst + y * dstStride + x, sum );
    }
  }
}

// Quant::xFindFirstPos (moved from DepQuant) with the control flow of the x86 kernel: whole 4x4 subblocks from the last one backwards until one holds
// a coefficient above the threshold, then coefficient by coefficient. A subblock's test is one compare of the largest
// absolute value of its four rows; vabsq_s32 wraps INT32_MIN like _mm_abs_epi32 and the signed max keeps it the
// smallest, so the test is true exactly when x86's is.
static void findFirstPosNeon( int& firstTestPos, const TCoeff* tCoeff, const ScanElement* scan, int width, int log2SbbWidth, int log2SbbHeight,
                              int defaultTh, bool zeroOutForThres, int zeroOutWidth, int zeroOutHeight )
{
  if( firstTestPos >= 16 && log2SbbWidth == 2 && log2SbbHeight == 2 )
  {
    CHECKD( ( firstTestPos & 15 ) != 15, "xFindFirstPos with 4x4 sub-blocks must start at a sub-block's last position" );
    const int       sbbSize = 16;
    const ptrdiff_t stride  = width;

    // move to the start of the current subblock
    firstTestPos -= sbbSize - 1;

    for( ; firstTestPos >= 0; firstTestPos -= sbbSize )
    {
      const ScanElement& sbbStart = scan[firstTestPos];
      if( zeroOutForThres && ( sbbStart.x >= zeroOutWidth || sbbStart.y >= zeroOutHeight ) )
      {
        continue;
      }

      // the subblock is dense: 4 rows of 4 in raster order
      const TCoeff*   row  = &tCoeff[sbbStart.idx];
      const int32x4_t row0 = vld1q_s32( row );
      const int32x4_t row1 = vld1q_s32( row + stride );
      const int32x4_t row2 = vld1q_s32( row + 2 * stride );
      const int32x4_t row3 = vld1q_s32( row + 3 * stride );

      const int32x4_t max01  = vmaxq_s32( vabsq_s32( row0 ), vabsq_s32( row1 ) );
      const int32x4_t max23  = vmaxq_s32( vabsq_s32( row2 ), vabsq_s32( row3 ) );
      const int32x4_t maxAbs = vmaxq_s32( max01, max23 );
      if( horizontal_max_s32x4( maxAbs ) > defaultTh )
      {
        break;
      }
    }

    if( firstTestPos >= 0 )
    {
      // a coefficient was found: back to the end of its subblock for the coefficient-wise search
      firstTestPos += sbbSize - 1;
    }
  }

  for( ; firstTestPos >= 0; firstTestPos-- )
  {
    const ScanElement& pos = scan[firstTestPos];
    if( zeroOutForThres && ( pos.x >= zeroOutWidth || pos.y >= zeroOutHeight ) )
    {
      continue;
    }
    if( abs( tCoeff[pos.idx] ) > defaultTh )
    {
      break;
    }
  }
}

// Quant::xAllZeroLevels4x4: |c| * quantScale against zeroLimit for the 16 coefficients
static bool allZeroLevels4x4Neon( const TCoeff* src, ptrdiff_t stride, int quantScale, int zeroLimit )
{
  const int32x4_t qs  = vdupq_n_s32( quantScale );
  int32x4_t       mx  = vdupq_n_s32( 0 );
  for( int r = 0; r < 4; r++, src += stride )
  {
    mx = vmaxq_s32( mx, vmulq_s32( vabsq_s32( vld1q_s32( src ) ), qs ) );
  }
  return horizontal_max_s32x4( mx ) < zeroLimit;
}

// ---------------------------------------------------------------------------------------------------------------------
// Scaling lists and the tunes grain and film (Quant.h: xDeQuantScaled, xQuantScaled, xNeedRdoqScaled, xQuantNearest,
// xLastLevelScanPos, xRaisableLevels). Four coefficients at a time: the blocks have 4, 8, 16 ... coefficients, and the
// regions whose rows have gaps are 4, 8, 16 or 32 wide. The products |coef| x scale are formed in 64 bits, as in the
// C code; the scales are positive and the sums ( |coef| x scale + add ) not negative, so they are unsigned.
// ---------------------------------------------------------------------------------------------------------------------

// Quant::xDeQuantScaled: the levels clipped to the input range in 16 bits; the products fit 32 bits (a scale fits 15
// bits). vrshlq_s32 by -rightShift is the C code's ( product + add ) >> rightShift for rightShift > 0 and its
// product << -rightShift otherwise.
static void deQuantScaledNeon( const TCoeffSig* level, const int* dequantCoef, TCoeff* coef, int numCoeff, int rightShift,
                               int inputMaximum, TCoeff transformMaximum )
{
  CHECKD( numCoeff % 4 != 0, "blocks have 4, 8, 16 ... coefficients" );
  const int16x4_t inMin  = vdup_n_s16( int16_t( -inputMaximum - 1 ) );
  const int16x4_t inMax  = vdup_n_s16( int16_t( inputMaximum ) );
  const int32x4_t shift  = vdupq_n_s32( -rightShift );
  const int32x4_t outMin = vdupq_n_s32( -transformMaximum - 1 );
  const int32x4_t outMax = vdupq_n_s32( transformMaximum );
  for( int n = 0; n < numCoeff; n += 4 )
  {
    const int16x4_t lev   = vld1_s16( &level[n] );
    const int32x4_t scale = vld1q_s32( &dequantCoef[n] );

    const int16x4_t clipped = vmin_s16( vmax_s16( lev, inMin ), inMax );
    const int32x4_t scaled  = vrshlq_s32( vmulq_s32( vmovl_s16( clipped ), scale ), shift );
    vst1q_s32( &coef[n], vminq_s32( vmaxq_s32( scaled, outMin ), outMax ) );
  }
}

// The magnitudes ( |coef| x scale + add ) >> shift of 4 coefficients, each the low 32 bits of the 64-bit value as the
// C code's TCoeff; sumLo and sumHi keep the 64-bit sums |coef| x scale + add.
static inline uint32x4_t quantMagnitudes4Neon( const int32x4_t coef, const uint32x4_t scale, const uint64x2_t add,
                                                const int64x2_t negShift, uint64x2_t& sumLo, uint64x2_t& sumHi )
{
  const uint32x4_t absCoef = vreinterpretq_u32_s32( vabsq_s32( coef ) );
  sumLo = vmlal_u32( add, vget_low_u32( absCoef ), vget_low_u32( scale ) );
  sumHi = vmlal_u32( add, vget_high_u32( absCoef ), vget_high_u32( scale ) );
  const uint64x2_t magLo = vshlq_u64( sumLo, negShift );
  const uint64x2_t magHi = vshlq_u64( sumHi, negShift );
  return vuzpq_u32( vreinterpretq_u32_u64( magLo ), vreinterpretq_u32_u64( magHi ) ).val[0];
}

// The signed levels: -magnitude where coef < 0, ( magnitude ^ -1 ) + 1
static inline int32x4_t withSignOf_s32( const uint32x4_t magnitude, const int32x4_t coef )
{
  const int32x4_t negative = vshrq_n_s32( coef, 31 );
  return vsubq_s32( veorq_s32( vreinterpretq_s32_u32( magnitude ), negative ), negative );
}

// Quant::xNeedRdoqScaled: the first 4 coefficients with a level end the search, mostly the first ones (the low
// frequencies come first).
static bool needRdoqScaledNeon( const TCoeff* coef, const int* quantCoef, int numCoeff, int64_t add, int qBits )
{
  CHECKD( numCoeff % 4 != 0, "blocks have 4, 8, 16 ... coefficients" );
  const uint64x2_t vadd     = vdupq_n_u64( uint64_t( add ) );
  const int64x2_t  negShift = vdupq_n_s64( -qBits );
  for( int n = 0; n < numCoeff; n += 4 )
  {
    const int32x4_t  c = vld1q_s32( &coef[n] );
    const uint32x4_t q = vld1q_u32( ( const uint32_t* ) &quantCoef[n] );

    uint64x2_t sumLo, sumHi;
    if( any_lane_set_u32x4( quantMagnitudes4Neon( c, q, vadd, negShift, sumLo, sumHi ) ) )
    {
      return true;
    }
  }
  return false;
}

// Quant::xQuantScaled. With sum = scaled + add, the C code's remainder scaled - ( magnitude << qBits ) is
// ( sum mod 2^qBits ) - add. For qBits <= 30 and add <= 2^31 it lies in [ -2^31, 2^30 ), so it is exact in 32 bits from
// the low halves of the sums; shifted down by qBits - 8 it fits 10 bits. The levels get coef's sign and are narrowed
// to 16 bits with saturation, which is the clip to the entropy coding range [ -32768, 32767 ].
static TCoeff quantScaledNeon( const TCoeff* coef, const int* quantCoef, ptrdiff_t stride, int width, int height, int qBits,
                               int64_t add, TCoeff entropyCodingMaximum, TCoeffSig* level, TCoeff* deltaU )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( entropyCodingMaximum != 32767, "the entropy coding range is that of 16 bits (maxLog2TrDynamicRange 15)" );
  CHECKD( qBits > 30 || add > ( int64_t( 1 ) << 31 ), "the remainders are computed in 32 bits" );
  const uint64x2_t vadd     = vdupq_n_u64( uint64_t( add ) );
  const int64x2_t  negShift = vdupq_n_s64( -qBits );
  const uint32x4_t add32    = vdupq_n_u32( uint32_t( add ) );
  const uint32x4_t remMask  = vdupq_n_u32( ( uint32_t( 1 ) << qBits ) - 1 );
  const int32x4_t  remShift = vdupq_n_s32( 8 - qBits );
  uint32x4_t       absSum   = vdupq_n_u32( 0 );
  for( int y = 0; y < height; y++, coef += stride, quantCoef += stride, level += stride, deltaU += stride )
  {
    for( int x = 0; x < width; x += 4 )
    {
      const int32x4_t  c = vld1q_s32( &coef[x] );
      const uint32x4_t q = vld1q_u32( ( const uint32_t* ) &quantCoef[x] );

      uint64x2_t       sumLo, sumHi;
      const uint32x4_t mag = quantMagnitudes4Neon( c, q, vadd, negShift, sumLo, sumHi );
      absSum = vaddq_u32( absSum, mag );

      const uint32x4_t sum32 = vuzpq_u32( vreinterpretq_u32_u64( sumLo ), vreinterpretq_u32_u64( sumHi ) ).val[0];
      const int32x4_t  rem   = vreinterpretq_s32_u32( vsubq_u32( vandq_u32( sum32, remMask ), add32 ) );
      vst1q_s32( &deltaU[x], vshlq_s32( rem, remShift ) );
      vst1_s16( &level[x], vqmovn_s32( withSignOf_s32( mag, c ) ) );
    }
  }
  return TCoeff( horizontal_add_u32x4( absSum ) );
}

// Quant::xQuantNearest: the magnitudes (they fit 31 bits before the clip, Quant.h) clipped to maxLevel; the signed
// levels fit 16 bits (maxLevel <= 32767). perPosScale: a scale per coefficient (quantCoef) or the flat one.
template<bool perPosScale>
static TCoeff quantNearestRowsNeon( const TCoeff* coef, const int* quantCoef, int scale, ptrdiff_t stride, int width, int height,
                                    int shift, TCoeff maxLevel, TCoeffSig* level )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( maxLevel > 32767, "levels fit 16 bits" );
  const uint64x2_t vadd     = vdupq_n_u64( uint64_t( 1 ) << ( shift - 1 ) );
  const int64x2_t  negShift = vdupq_n_s64( -shift );
  const uint32x4_t vscale   = vdupq_n_u32( uint32_t( scale ) );
  const uint32x4_t vmax     = vdupq_n_u32( uint32_t( maxLevel ) );
  uint32x4_t       absSum   = vdupq_n_u32( 0 );
  for( int y = 0; y < height; y++, coef += stride, level += stride )
  {
    const uint32_t* rowScale = perPosScale ? ( const uint32_t* ) quantCoef + y * stride : nullptr;
    for( int x = 0; x < width; x += 4 )
    {
      const int32x4_t  c = vld1q_s32( &coef[x] );
      const uint32x4_t q = perPosScale ? vld1q_u32( &rowScale[x] ) : vscale;

      uint64x2_t       sumLo, sumHi;
      const uint32x4_t mag = vminq_u32( quantMagnitudes4Neon( c, q, vadd, negShift, sumLo, sumHi ), vmax );
      absSum = vaddq_u32( absSum, mag );
      vst1_s16( &level[x], vmovn_s32( withSignOf_s32( mag, c ) ) );
    }
  }
  return TCoeff( horizontal_add_u32x4( absSum ) );
}

static TCoeff quantNearestNeon( const TCoeff* coef, const int* quantCoef, int scale, ptrdiff_t stride, int width, int height,
                                int shift, TCoeff maxLevel, TCoeffSig* level )
{
  const auto quantRows = quantCoef ? quantNearestRowsNeon<true> : quantNearestRowsNeon<false>;
  return quantRows( coef, quantCoef, scale, stride, width, height, shift, maxLevel, level );
}

// Quant::xLastLevelScanPos. Within a 4x4 sub-block the scan is the diagonal one; g_sbbRasterToScanPos1 gives each raster
// position its scan position + 1. The largest of these over the levels that are not 0 is the sub-block's last level + 1,
// or 0 when all are 0. Like the C code's backward search, it returns at the first sub-block (from the end) with a level.
static const uint8_t g_sbbRasterToScanPos1[16] = { 1, 3, 6, 10, 2, 5, 9, 13, 4, 8, 12, 15, 7, 11, 14, 16 };

static int lastLevelScanPosNeon( const TCoeffSig* level, int width, const ScanElement* scan, int numScanPos, int log2SbbWidth,
                                 int log2SbbHeight )
{
  if( log2SbbWidth != 2 || log2SbbHeight != 2 )
  {
    return Quant::lastLevelScanPosCore( level, width, scan, numScanPos, log2SbbWidth, log2SbbHeight );
  }
  CHECKD( numScanPos % 16 != 0, "whole 4x4 sub-blocks" );
  const uint8x16_t scanPos1 = vld1q_u8( g_sbbRasterToScanPos1 );
  for( int sbbStart = numScanPos - 16; sbbStart >= 0; sbbStart -= 16 )
  {
    int16x8_t rows[2];
    load_s16x4x4( level + scan[sbbStart].idx, width, rows );

    const uint16x8_t nz01    = vtstq_s16( rows[0], rows[0] );
    const uint16x8_t nz23    = vtstq_s16( rows[1], rows[1] );
    const uint8x16_t nonZero = vuzpq_u8( vreinterpretq_u8_u16( nz01 ), vreinterpretq_u8_u16( nz23 ) ).val[0];
    const int        last1   = horizontal_max_u8x16( vandq_u8( nonZero, scanPos1 ) );
    if( last1 )
    {
      return sbbStart + last1 - 1;
    }
  }
  return -1;
}

// Quant::xRaisableLevels. lead = scaled - ( |level| << shift ) in 64 bits (vmlsl by 1 << shift, shift < 32); for an
// integer lead, low <= 16 lead <= high is lowLead <= lead <= highLead with lowLead = ceil( low / 16 ) and
// highLead = floor( high / 16 ), tested as the unsigned lead - lowLead <= highLead - lowLead (a lead below lowLead wraps
// to a large value).
template<bool perPosScale>
static void raisableLevelsRowsNeon( const TCoeff* coef, const int* quantCoef, int scale, const TCoeffSig* level, ptrdiff_t stride,
                                    int width, int height, int shift, int threshold16, TCoeffSig* mask )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( threshold16 <= 0 || threshold16 >= 16, "0 < threshold16 < 16" );
  CHECKD( shift < 0 || shift > 31, "1 << shift fits 32 bits" );
  const int64_t    lowLead  = ( ( int64_t( threshold16 ) << shift ) + 15 ) >> 4;
  const int64_t    highLead = ( int64_t( 32 - threshold16 ) << shift ) >> 4;
  const uint64x2_t vlow     = vdupq_n_u64( uint64_t( lowLead ) );
  const uint64x2_t vspan    = vdupq_n_u64( uint64_t( highLead - lowLead ) );
  const uint32x2_t step     = vdup_n_u32( uint32_t( 1 ) << shift );
  const uint32x4_t vscale   = vdupq_n_u32( uint32_t( scale ) );
  for( int y = 0; y < height; y++, coef += stride, level += stride, mask += stride )
  {
    const uint32_t* rowScale = perPosScale ? ( const uint32_t* ) quantCoef + y * stride : nullptr;
    for( int x = 0; x < width; x += 4 )
    {
      const int32x4_t  c   = vld1q_s32( &coef[x] );
      const uint32x4_t q   = perPosScale ? vld1q_u32( &rowScale[x] ) : vscale;
      const int16x4_t  lev = vld1_s16( &level[x] );

      const uint32x4_t absCoef  = vreinterpretq_u32_s32( vabsq_s32( c ) );
      const uint32x4_t absLevel = vmovl_u16( vreinterpret_u16_s16( vabs_s16( lev ) ) );
      const uint64x2_t scaledLo = vmull_u32( vget_low_u32( absCoef ), vget_low_u32( q ) );
      const uint64x2_t scaledHi = vmull_u32( vget_high_u32( absCoef ), vget_high_u32( q ) );
      const uint64x2_t leadLo   = vmlsl_u32( scaledLo, vget_low_u32( absLevel ), step );
      const uint64x2_t leadHi   = vmlsl_u32( scaledHi, vget_high_u32( absLevel ), step );
      const uint64x2_t inLo     = vvenc_vcleq_u64( vsubq_u64( leadLo, vlow ), vspan );
      const uint64x2_t inHi     = vvenc_vcleq_u64( vsubq_u64( leadHi, vlow ), vspan );
      const uint16x4_t inRange  = vmovn_u32( vuzpq_u32( vreinterpretq_u32_u64( inLo ), vreinterpretq_u32_u64( inHi ) ).val[0] );
      vst1_s16( &mask[x], vreinterpret_s16_u16( vand_u16( inRange, vtst_s16( lev, lev ) ) ) );
    }
  }
}

static void raisableLevelsNeon( const TCoeff* coef, const int* quantCoef, int scale, const TCoeffSig* level, ptrdiff_t stride,
                                int width, int height, int shift, int threshold16, TCoeffSig* mask )
{
  const auto raisableRows = quantCoef ? raisableLevelsRowsNeon<true> : raisableLevelsRowsNeon<false>;
  raisableRows( coef, quantCoef, scale, level, stride, width, height, shift, threshold16, mask );
}

template<>
void Quant::_initQuantARM<NEON>()
{
  xNeedRdoq = needRdoqNeon;
  xFindFirstPos     = findFirstPosNeon;
  xAllZeroLevels4x4 = allZeroLevels4x4Neon;
  xDeQuant  = dequantNeon;
  xQuant    = quantNeon;

  xFwdResDPCM    = fwdResDPCMNeon;
  xInvResDPCMVer = invResDPCMVerNeon;

  xDeQuantScaled  = deQuantScaledNeon;
  xQuantScaled    = quantScaledNeon;
  xNeedRdoqScaled = needRdoqScaledNeon;

  xQuantNearest     = quantNearestNeon;
  xLastLevelScanPos = lastLevelScanPosNeon;
  xRaisableLevels   = raisableLevelsNeon;
}

}  // namespace vvenc

#endif  // TARGET_SIMD_ARM && ENABLE_SIMD_OPT_QUANT

//! \}
