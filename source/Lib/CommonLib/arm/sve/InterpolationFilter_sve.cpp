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
 * \file InterpolationFilter_sve.cpp
 * \brief SVE implementation of InterpolationFilter for AArch64.
 */
//  ====================================================================================================================
//  Includes
//  ====================================================================================================================

#include "CommonLib/CommonDef.h"
#include "CommonLib/InterpolationFilter.h"

//! \ingroup CommonLib
//! \{

#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT_MCIF

#include "../CommonDefARM.h"
#include "../InterpolationFilter_neon.h"
#include "../InterPred_neon.h"
#include "../mem_neon.h"
#include "../neon/transpose_neon.h"
#include "neon_sve_bridge.h"

namespace vvenc
{

// The horizontal stages below accumulate with SDOT in 64-bit lanes. SDOT is destructive (its destination is the
// accumulator), so the first SDOT of every chain starts from a copy of a loop-invariant initial value; the filter
// offset is folded into that value instead of being added to the 32-bit sums afterwards. Where an output is the sum
// of two lanes, each lane starts from half the offset; where an output lies in one lane, from the whole offset.
//
// The offset is even in every case of the formula that simdFilterHor_sve and the scalar filter derive it with
// (headRoom = IF_INTERNAL_PREC - bd, IF_INTERNAL_OFFS = 1 << 13):
//   first pass ( isFirst, !isLast ):  -IF_INTERNAL_OFFS << ( IF_FILTER_PREC - headRoom )
//   second pass without clip:         0
//   single pass with clip ( isFirst, isLast ):  1 << ( IF_FILTER_PREC - 1 )
//   second pass with clip ( !isFirst, isLast ):  1 << ( IF_FILTER_PREC + headRoom - 1 ) + ( IF_INTERNAL_OFFS << IF_FILTER_PREC ),
//     with headRoom >= 2 (CHECKD above, as in every kernel)
// so the halves below are exact.

// The horizontal stage of the 8-tap filters for 4 outputs as four vector-SDOT chains, one per output, whose two lanes
// hold the products of taps 0..3 and of taps 4..7: each chain starts from half the offset and its lanes are added
// pairwise. Returns the shifted 32-bit sums.
static inline int32x4_t filter_horiz_4x1_N8_sve( Pel const* src, int16x8_t ch, int64x2_t vinit, int32x4_t invshift1st )
{
  int16x8_t vsrc0 = vld1q_s16( src + 0 );
  int16x8_t vsrc1 = vld1q_s16( src + 1 );
  int16x8_t vsrc2 = vld1q_s16( src + 2 );
  int16x8_t vsrc3 = vld1q_s16( src + 3 );

  int64x2_t vsum0 = vvenc_sdotq_s16( vinit, vsrc0, ch );
  int64x2_t vsum1 = vvenc_sdotq_s16( vinit, vsrc1, ch );
  int64x2_t vsum2 = vvenc_sdotq_s16( vinit, vsrc2, ch );
  int64x2_t vsum3 = vvenc_sdotq_s16( vinit, vsrc3, ch );

  int64x2_t vsum01 = vpaddq_s64( vsum0, vsum1 );
  int64x2_t vsum23 = vpaddq_s64( vsum2, vsum3 );

  int32x4_t vsum = vcombine_s32( vmovn_s64( vsum01 ), vmovn_s64( vsum23 ) );
  vsum = vshlq_s32( vsum, invshift1st );

  return vsum;
}

// The horizontal stage of the 8-tap filters for 8 outputs as four indexed-SDOT chains of two SDOTs each: chain k
// (k = 0 .. 3) multiplies the samples src[k .. k + 3] by taps 0..3, then src[k + 4 .. k + 7] by taps 4..7, which puts
// output k in lane 0 and output k + 4 in lane 1, each a whole output in one lane, so the chain starts from the whole
// offset. The lanes of the four chains are then gathered. Returns the shifted 32-bit sums of outputs 0..3 and 4..7.
static inline int32x4x2_t filter_horiz_8x1_N8_sve( Pel const* src, int16x8_t ch, int64x2_t vinit, int32x4_t invshift1st )
{
  const int16x8_t vsrc0 = vld1q_s16( src + 0 );
  const int16x8_t vsrc1 = vld1q_s16( src + 1 );
  const int16x8_t vsrc2 = vld1q_s16( src + 2 );
  const int16x8_t vsrc3 = vld1q_s16( src + 3 );
  const int16x8_t vsrc4 = vld1q_s16( src + 4 );
  const int16x8_t vsrc5 = vld1q_s16( src + 5 );
  const int16x8_t vsrc6 = vld1q_s16( src + 6 );
  const int16x8_t vsrc7 = vld1q_s16( src + 7 );

  int64x2_t vacc0 = vvenc_sdotq_lane_s16<0>( vinit, vsrc0, ch );
  int64x2_t vacc1 = vvenc_sdotq_lane_s16<0>( vinit, vsrc1, ch );
  int64x2_t vacc2 = vvenc_sdotq_lane_s16<0>( vinit, vsrc2, ch );
  int64x2_t vacc3 = vvenc_sdotq_lane_s16<0>( vinit, vsrc3, ch );
  vacc0 = vvenc_sdotq_lane_s16<1>( vacc0, vsrc4, ch );
  vacc1 = vvenc_sdotq_lane_s16<1>( vacc1, vsrc5, ch );
  vacc2 = vvenc_sdotq_lane_s16<1>( vacc2, vsrc6, ch );
  vacc3 = vvenc_sdotq_lane_s16<1>( vacc3, vsrc7, ch );

  // Even and odd 32-bit lanes: outputs 0 .. 3 and 4 .. 7.
  const int32x4_t vout0415 = vcombine_s32( vmovn_s64( vacc0 ), vmovn_s64( vacc1 ) );
  const int32x4_t vout2637 = vcombine_s32( vmovn_s64( vacc2 ), vmovn_s64( vacc3 ) );

  int32x4x2_t vsum;
  vsum.val[0] = vuzp1q_s32( vout0415, vout2637 );
  vsum.val[1] = vuzp2q_s32( vout0415, vout2637 );

  vsum.val[0] = vshlq_s32( vsum.val[0], invshift1st );
  vsum.val[1] = vshlq_s32( vsum.val[1], invshift1st );

  return vsum;
}

static inline int16x8_t narrow_first_pass_sve( int32x4x2_t vsum )
{
  return vcombine_s16( vqmovn_s32( vsum.val[0] ), vqmovn_s32( vsum.val[1] ) );
}

template<bool isLast>
static ALWAYS_INLINE void simdFilter4x4_N6_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst,
                                                int dstStride, int width, int height, TFilterCoeff const* coeffH,
                                                TFilterCoeff const* coeffV )
{
  CHECKD( width != 4, "Width must be 4" );
  CHECKD( height != 4, "Height must be 4" );
  CHECKD( IF_INTERNAL_PREC - clpRng.bd < 2, "Bit depth headroom must be at least 2" );

  OFFSET( src, srcStride, -3, -2 );

  const int headRoom = IF_INTERNAL_PREC - clpRng.bd;
  const int shift1st = IF_FILTER_PREC - headRoom;
  const int shift2nd = IF_FILTER_PREC + headRoom;

  const int offset1st = -IF_INTERNAL_OFFS * ( 1 << shift1st );
  int offset2nd;
  if( isLast )
  {
    offset2nd = ( 1 << ( shift2nd - 1 ) ) + ( IF_INTERNAL_OFFS << IF_FILTER_PREC );
  }
  else
  {
    offset2nd = 0;
  }
  const int32x4_t voffset2 = vdupq_n_s32( offset2nd );
  const int16x4_t vibdimax = vdup_n_s16( clpRng.max() );

  int16x8_t ch = vld1q_s16( coeffH );
  int16x8_t cv = vld1q_s16( coeffV );

  int32x4_t invshift1st = vdupq_n_s32( -shift1st );
  int32x4_t invshift2nd = vdupq_n_s32( -shift2nd );

  // Every output is the sum of two lanes, so each lane starts from half the offset.
  CHECKD( offset1st % 2 != 0, "The offset must be even" );
  const int64x2_t vinit1 = vdupq_n_s64( offset1st / 2 );

  int16x4_t vsrcv[9];
  vsrcv[0] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[1] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[2] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[3] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[4] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[5] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[6] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[7] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[8] = vqmovn_s32( filter_horiz_4x1_N8_sve( src, ch, vinit1, invshift1st ) );

  int32x4_t vsum0 = filter_vert_4x1_N6_neon( vsrcv + 0, cv, voffset2 );
  int32x4_t vsum1 = filter_vert_4x1_N6_neon( vsrcv + 1, cv, voffset2 );
  int32x4_t vsum2 = filter_vert_4x1_N6_neon( vsrcv + 2, cv, voffset2 );
  int32x4_t vsum3 = filter_vert_4x1_N6_neon( vsrcv + 3, cv, voffset2 );

  int16x4_t d0, d1, d2, d3;
  if( isLast ) // clip
  {
    uint16x4_t usum0 = vqmovun_s32( vshlq_s32( vsum0, invshift2nd ) );
    uint16x4_t usum1 = vqmovun_s32( vshlq_s32( vsum1, invshift2nd ) );
    uint16x4_t usum2 = vqmovun_s32( vshlq_s32( vsum2, invshift2nd ) );
    uint16x4_t usum3 = vqmovun_s32( vshlq_s32( vsum3, invshift2nd ) );

    d0 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum0 ) );
    d1 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum1 ) );
    d2 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum2 ) );
    d3 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum3 ) );
  }
  else
  {
    d0 = vqshrn_n_s32( vsum0, IF_FILTER_PREC );
    d1 = vqshrn_n_s32( vsum1, IF_FILTER_PREC );
    d2 = vqshrn_n_s32( vsum2, IF_FILTER_PREC );
    d3 = vqshrn_n_s32( vsum3, IF_FILTER_PREC );
  }

  vst1_s16( dst, d0 );
  dst += dstStride;
  vst1_s16( dst, d1 );
  dst += dstStride;
  vst1_s16( dst, d2 );
  dst += dstStride;
  vst1_s16( dst, d3 );
  dst += dstStride;
}

template<bool isLast>
void simdFilter8xH_N8_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                           int height, TFilterCoeff const* coeffH, TFilterCoeff const* coeffV )
{
  CHECKD( width != 8, "Width must be 8" );
  CHECKD( height < 4, "Height must be >= 4" );
  CHECKD( height % 4 != 0, "Height must be a multiple of 4" );
  CHECKD( IF_INTERNAL_PREC - clpRng.bd < 2, "Bit depth headroom must be at least 2" );

  OFFSET( src, srcStride, -3, -3 );

  const int headRoom = IF_INTERNAL_PREC - clpRng.bd;
  const int shift1st = IF_FILTER_PREC - headRoom;
  const int shift2nd = IF_FILTER_PREC + headRoom;

  const int offset1st = -IF_INTERNAL_OFFS * ( 1 << shift1st );
  int offset2nd;
  if( isLast )
  {
    offset2nd = ( 1 << ( shift2nd - 1 ) ) + ( IF_INTERNAL_OFFS << IF_FILTER_PREC );
  }
  else
  {
    offset2nd = 0;
  }
  const int32x4_t voffset2 = vdupq_n_s32( offset2nd );
  const int16x8_t vibdimax = vdupq_n_s16( clpRng.max() );

  int16x8_t ch = vld1q_s16( coeffH );
  int16x8_t cv = vld1q_s16( coeffV );

  int32x4_t invshift1st = vdupq_n_s32( -shift1st );
  int32x4_t invshift2nd = vdupq_n_s32( -shift2nd );

  const int64x2_t vinit1 = vdupq_n_s64( offset1st );

  int16x8_t vsrcv[11];
  vsrcv[0] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[1] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[2] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[3] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[4] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[5] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;
  vsrcv[6] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
  src += srcStride;

  do
  {
    vsrcv[7] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
    src += srcStride;
    vsrcv[8] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
    src += srcStride;
    vsrcv[9] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
    src += srcStride;
    vsrcv[10] = narrow_first_pass_sve( filter_horiz_8x1_N8_sve( src, ch, vinit1, invshift1st ) );
    src += srcStride;

    int32x4x2_t vsum0 = filter_vert_8x1_N8_neon( vsrcv + 0, cv, voffset2 );
    int32x4x2_t vsum1 = filter_vert_8x1_N8_neon( vsrcv + 1, cv, voffset2 );
    int32x4x2_t vsum2 = filter_vert_8x1_N8_neon( vsrcv + 2, cv, voffset2 );
    int32x4x2_t vsum3 = filter_vert_8x1_N8_neon( vsrcv + 3, cv, voffset2 );

    int16x8_t d0, d1, d2, d3;
    if( isLast ) // clip
    {
      int32x4_t vsum00 = vshlq_s32( vsum0.val[0], invshift2nd );
      int32x4_t vsum01 = vshlq_s32( vsum0.val[1], invshift2nd );
      int32x4_t vsum10 = vshlq_s32( vsum1.val[0], invshift2nd );
      int32x4_t vsum11 = vshlq_s32( vsum1.val[1], invshift2nd );
      int32x4_t vsum20 = vshlq_s32( vsum2.val[0], invshift2nd );
      int32x4_t vsum21 = vshlq_s32( vsum2.val[1], invshift2nd );
      int32x4_t vsum30 = vshlq_s32( vsum3.val[0], invshift2nd );
      int32x4_t vsum31 = vshlq_s32( vsum3.val[1], invshift2nd );

      uint16x8_t usum0 = vcombine_u16( vqmovun_s32( vsum00 ), vqmovun_s32( vsum01 ) );
      uint16x8_t usum1 = vcombine_u16( vqmovun_s32( vsum10 ), vqmovun_s32( vsum11 ) );
      uint16x8_t usum2 = vcombine_u16( vqmovun_s32( vsum20 ), vqmovun_s32( vsum21 ) );
      uint16x8_t usum3 = vcombine_u16( vqmovun_s32( vsum30 ), vqmovun_s32( vsum31 ) );

      d0 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum0 ) );
      d1 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum1 ) );
      d2 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum2 ) );
      d3 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum3 ) );
    }
    else
    {
      int16x4_t t00 = vqshrn_n_s32( vsum0.val[0], IF_FILTER_PREC );
      int16x4_t t01 = vqshrn_n_s32( vsum0.val[1], IF_FILTER_PREC );
      d0 = vcombine_s16( t00, t01 );

      int16x4_t t10 = vqshrn_n_s32( vsum1.val[0], IF_FILTER_PREC );
      int16x4_t t11 = vqshrn_n_s32( vsum1.val[1], IF_FILTER_PREC );
      d1 = vcombine_s16( t10, t11 );

      int16x4_t t20 = vqshrn_n_s32( vsum2.val[0], IF_FILTER_PREC );
      int16x4_t t21 = vqshrn_n_s32( vsum2.val[1], IF_FILTER_PREC );
      d2 = vcombine_s16( t20, t21 );

      int16x4_t t30 = vqshrn_n_s32( vsum3.val[0], IF_FILTER_PREC );
      int16x4_t t31 = vqshrn_n_s32( vsum3.val[1], IF_FILTER_PREC );
      d3 = vcombine_s16( t30, t31 );
    }

    vst1q_s16( dst, d0 );
    dst += dstStride;
    vst1q_s16( dst, d1 );
    dst += dstStride;
    vst1q_s16( dst, d2 );
    dst += dstStride;
    vst1q_s16( dst, d3 );
    dst += dstStride;

    vsrcv[0] = vsrcv[4];
    vsrcv[1] = vsrcv[5];
    vsrcv[2] = vsrcv[6];
    vsrcv[3] = vsrcv[7];
    vsrcv[4] = vsrcv[8];
    vsrcv[5] = vsrcv[9];
    vsrcv[6] = vsrcv[10];

    height -= 4;
  } while( height != 0 );
}

// The 16-wide filter as two 8-wide strips: each output depends only on its own column's taps, so the strips give the
// same samples.
template<bool isLast>
void simdFilter16xH_N8_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                            int height, TFilterCoeff const* coeffH, TFilterCoeff const* coeffV )
{
  CHECKD( width != 16, "Width must be 16" );

  simdFilter8xH_N8_sve<isLast>( clpRng, src, srcStride, dst, dstStride, 8, height, coeffH, coeffV );
  simdFilter8xH_N8_sve<isLast>( clpRng, src + 8, srcStride, dst + 8, dstStride, 8, height, coeffH, coeffV );
}

// The horizontal stage of the 4-tap filters for 4 outputs as two vector-SDOT chains with the taps duplicated in the
// coefficient operand: lane 0 of a chain holds all four products of one output, lane 1 those of the output four samples
// on, so each chain starts from the whole offset.
static inline int16x4_t filter_horiz_4x1_N4_sve( Pel const* src, int16x4_t ch, int64x2_t vinit, int32x4_t invshift1st )
{
  int16x4_t vsrca0 = vld1_s16( src + 0 );
  int16x4_t vsrca1 = vld1_s16( src + 1 );
  int16x4_t vsrca2 = vld1_s16( src + 2 );
  int16x4_t vsrca3 = vld1_s16( src + 3 );

  int64x2_t vsum01 = vvenc_sdotq_s16( vinit, vcombine_s16( vsrca0, vsrca1 ), vcombine_s16( ch, ch ) );
  int64x2_t vsum23 = vvenc_sdotq_s16( vinit, vcombine_s16( vsrca2, vsrca3 ), vcombine_s16( ch, ch ) );

  int32x4_t vsum = vcombine_s32( vmovn_s64( vsum01 ), vmovn_s64( vsum23 ) );
  vsum = vshlq_s32( vsum, invshift1st );

  return vqmovn_s32( vsum );
}

static inline int16x8_t filter_horiz_8x1_N4_sve( Pel const* src, int16x4_t ch, int64x2_t vinit, int32x4_t invshift1st )
{
  int16x4_t lo = filter_horiz_4x1_N4_sve( src + 0, ch, vinit, invshift1st );
  int16x4_t hi = filter_horiz_4x1_N4_sve( src + 4, ch, vinit, invshift1st );
  return vcombine_s16( lo, hi );
}

template<bool isLast>
void simdFilter4x4_N4_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                           int height, TFilterCoeff const* coeffH, TFilterCoeff const* coeffV )
{
  CHECKD( width != 4, "Width must be 4" );
  CHECKD( height != 4, "Height must be 4" );
  CHECKD( IF_INTERNAL_PREC - clpRng.bd < 2, "Bit depth headroom must be at least 2" );

  OFFSET( src, srcStride, -1, -1 );

  const int headRoom = IF_INTERNAL_PREC - clpRng.bd;
  const int shift1st = IF_FILTER_PREC - headRoom;
  const int shift2nd = IF_FILTER_PREC + headRoom;

  const int offset1st = -IF_INTERNAL_OFFS * ( 1 << shift1st );
  int offset2nd;
  if( isLast )
  {
    offset2nd = ( 1 << ( shift2nd - 1 ) ) + ( IF_INTERNAL_OFFS << IF_FILTER_PREC );
  }
  else
  {
    offset2nd = 0;
  }
  const int64x2_t vinit1 = vdupq_n_s64( offset1st );
  const int32x4_t voffset2 = vdupq_n_s32( offset2nd );
  const int16x4_t vibdimax = vdup_n_s16( clpRng.max() );

  int16x4_t ch = vld1_s16( coeffH );
  int16x4_t cv = vld1_s16( coeffV );

  int32x4_t invshift1st = vdupq_n_s32( -shift1st );
  int32x4_t invshift2nd = vdupq_n_s32( -shift2nd );

  int16x4_t vsrcv[7];
  vsrcv[0] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[1] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[2] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[3] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[4] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[5] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[6] = filter_horiz_4x1_N4_sve( src, ch, vinit1, invshift1st );

  int32x4_t vsum0 = filter_vert_4x1_N4_neon( vsrcv + 0, cv, voffset2 );
  int32x4_t vsum1 = filter_vert_4x1_N4_neon( vsrcv + 1, cv, voffset2 );
  int32x4_t vsum2 = filter_vert_4x1_N4_neon( vsrcv + 2, cv, voffset2 );
  int32x4_t vsum3 = filter_vert_4x1_N4_neon( vsrcv + 3, cv, voffset2 );

  int16x4_t d0, d1, d2, d3;
  if( isLast ) // clip
  {
    uint16x4_t usum0 = vqmovun_s32( vshlq_s32( vsum0, invshift2nd ) );
    uint16x4_t usum1 = vqmovun_s32( vshlq_s32( vsum1, invshift2nd ) );
    uint16x4_t usum2 = vqmovun_s32( vshlq_s32( vsum2, invshift2nd ) );
    uint16x4_t usum3 = vqmovun_s32( vshlq_s32( vsum3, invshift2nd ) );

    d0 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum0 ) );
    d1 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum1 ) );
    d2 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum2 ) );
    d3 = vmin_s16( vibdimax, vreinterpret_s16_u16( usum3 ) );
  }
  else
  {
    d0 = vqshrn_n_s32( vsum0, IF_FILTER_PREC );
    d1 = vqshrn_n_s32( vsum1, IF_FILTER_PREC );
    d2 = vqshrn_n_s32( vsum2, IF_FILTER_PREC );
    d3 = vqshrn_n_s32( vsum3, IF_FILTER_PREC );
  }

  vst1_s16( dst, d0 );
  dst += dstStride;
  vst1_s16( dst, d1 );
  dst += dstStride;
  vst1_s16( dst, d2 );
  dst += dstStride;
  vst1_s16( dst, d3 );
  dst += dstStride;
}

template<bool isLast>
void simdFilter8xH_N4_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                           int height, TFilterCoeff const* coeffH, TFilterCoeff const* coeffV )
{
  CHECKD( width != 8, "Width must be 8" );
  CHECKD( height < 2, "Height must be >= 2" );
  CHECKD( height % 4 != 0 && height != 2, "Height must be a multiple of 4" );
  CHECKD( IF_INTERNAL_PREC - clpRng.bd < 2, "Bit depth headroom must be at least 2" );

  OFFSET( src, srcStride, -1, -1 );

  const int headRoom = IF_INTERNAL_PREC - clpRng.bd;
  const int shift1st = IF_FILTER_PREC - headRoom;
  const int shift2nd = IF_FILTER_PREC + headRoom;

  const int offset1st = -IF_INTERNAL_OFFS * ( 1 << shift1st );
  int offset2nd;
  if( isLast )
  {
    offset2nd = ( 1 << ( shift2nd - 1 ) ) + ( IF_INTERNAL_OFFS << IF_FILTER_PREC );
  }
  else
  {
    offset2nd = 0;
  }
  const int64x2_t vinit1 = vdupq_n_s64( offset1st );
  const int32x4_t voffset2 = vdupq_n_s32( offset2nd );
  const int16x8_t vibdimax = vdupq_n_s16( clpRng.max() );

  int16x4_t ch = vld1_s16( coeffH );
  int16x4_t cv = vld1_s16( coeffV );

  int32x4_t invshift1st = vdupq_n_s32( -shift1st );
  int32x4_t invshift2nd = vdupq_n_s32( -shift2nd );

  int16x8_t vsrcv[7];
  vsrcv[0] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[1] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;
  vsrcv[2] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
  src += srcStride;

  if( height >= 4 )
  {
    do
    {
      vsrcv[3] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
      src += srcStride;
      vsrcv[4] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
      src += srcStride;
      vsrcv[5] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
      src += srcStride;
      vsrcv[6] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
      src += srcStride;

      int32x4x2_t vsum0 = filter_vert_8x1_N4_neon( vsrcv + 0, cv, voffset2 );
      int32x4x2_t vsum1 = filter_vert_8x1_N4_neon( vsrcv + 1, cv, voffset2 );
      int32x4x2_t vsum2 = filter_vert_8x1_N4_neon( vsrcv + 2, cv, voffset2 );
      int32x4x2_t vsum3 = filter_vert_8x1_N4_neon( vsrcv + 3, cv, voffset2 );

      int16x8_t d0, d1, d2, d3;
      if( isLast ) // clip
      {
        int32x4_t vsum00 = vshlq_s32( vsum0.val[0], invshift2nd );
        int32x4_t vsum01 = vshlq_s32( vsum0.val[1], invshift2nd );
        int32x4_t vsum10 = vshlq_s32( vsum1.val[0], invshift2nd );
        int32x4_t vsum11 = vshlq_s32( vsum1.val[1], invshift2nd );
        int32x4_t vsum20 = vshlq_s32( vsum2.val[0], invshift2nd );
        int32x4_t vsum21 = vshlq_s32( vsum2.val[1], invshift2nd );
        int32x4_t vsum30 = vshlq_s32( vsum3.val[0], invshift2nd );
        int32x4_t vsum31 = vshlq_s32( vsum3.val[1], invshift2nd );

        uint16x8_t usum0 = vcombine_u16( vqmovun_s32( vsum00 ), vqmovun_s32( vsum01 ) );
        uint16x8_t usum1 = vcombine_u16( vqmovun_s32( vsum10 ), vqmovun_s32( vsum11 ) );
        uint16x8_t usum2 = vcombine_u16( vqmovun_s32( vsum20 ), vqmovun_s32( vsum21 ) );
        uint16x8_t usum3 = vcombine_u16( vqmovun_s32( vsum30 ), vqmovun_s32( vsum31 ) );

        d0 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum0 ) );
        d1 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum1 ) );
        d2 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum2 ) );
        d3 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum3 ) );
      }
      else
      {
        int16x4_t t00 = vqshrn_n_s32( vsum0.val[0], IF_FILTER_PREC );
        int16x4_t t01 = vqshrn_n_s32( vsum0.val[1], IF_FILTER_PREC );
        d0 = vcombine_s16( t00, t01 );

        int16x4_t t10 = vqshrn_n_s32( vsum1.val[0], IF_FILTER_PREC );
        int16x4_t t11 = vqshrn_n_s32( vsum1.val[1], IF_FILTER_PREC );
        d1 = vcombine_s16( t10, t11 );

        int16x4_t t20 = vqshrn_n_s32( vsum2.val[0], IF_FILTER_PREC );
        int16x4_t t21 = vqshrn_n_s32( vsum2.val[1], IF_FILTER_PREC );
        d2 = vcombine_s16( t20, t21 );

        int16x4_t t30 = vqshrn_n_s32( vsum3.val[0], IF_FILTER_PREC );
        int16x4_t t31 = vqshrn_n_s32( vsum3.val[1], IF_FILTER_PREC );
        d3 = vcombine_s16( t30, t31 );
      }

      vst1q_s16( dst, d0 );
      dst += dstStride;
      vst1q_s16( dst, d1 );
      dst += dstStride;
      vst1q_s16( dst, d2 );
      dst += dstStride;
      vst1q_s16( dst, d3 );
      dst += dstStride;

      vsrcv[0] = vsrcv[4];
      vsrcv[1] = vsrcv[5];
      vsrcv[2] = vsrcv[6];

      height -= 4;
    } while( height != 0 );
  }
  else // height == 2
  {
    vsrcv[3] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );
    src += srcStride;
    vsrcv[4] = filter_horiz_8x1_N4_sve( src, ch, vinit1, invshift1st );

    int32x4x2_t vsum0 = filter_vert_8x1_N4_neon( vsrcv + 0, cv, voffset2 );
    int32x4x2_t vsum1 = filter_vert_8x1_N4_neon( vsrcv + 1, cv, voffset2 );

    int16x8_t d0, d1;
    if( isLast ) // clip
    {
      int32x4_t vsum00 = vshlq_s32( vsum0.val[0], invshift2nd );
      int32x4_t vsum01 = vshlq_s32( vsum0.val[1], invshift2nd );
      int32x4_t vsum10 = vshlq_s32( vsum1.val[0], invshift2nd );
      int32x4_t vsum11 = vshlq_s32( vsum1.val[1], invshift2nd );

      uint16x8_t usum0 = vcombine_u16( vqmovun_s32( vsum00 ), vqmovun_s32( vsum01 ) );
      uint16x8_t usum1 = vcombine_u16( vqmovun_s32( vsum10 ), vqmovun_s32( vsum11 ) );

      d0 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum0 ) );
      d1 = vminq_s16( vibdimax, vreinterpretq_s16_u16( usum1 ) );
    }
    else
    {
      int16x4_t t00 = vqshrn_n_s32( vsum0.val[0], IF_FILTER_PREC );
      int16x4_t t01 = vqshrn_n_s32( vsum0.val[1], IF_FILTER_PREC );
      d0 = vcombine_s16( t00, t01 );

      int16x4_t t10 = vqshrn_n_s32( vsum1.val[0], IF_FILTER_PREC );
      int16x4_t t11 = vqshrn_n_s32( vsum1.val[1], IF_FILTER_PREC );
      d1 = vcombine_s16( t10, t11 );
    }

    vst1q_s16( dst, d0 );
    dst += dstStride;
    vst1q_s16( dst, d1 );
  }
}

// The 16-wide chroma filter as two 8-wide strips, as for luma above: each output depends only on its own column's taps.
template<bool isLast>
void simdFilter16xH_N4_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                            int height, TFilterCoeff const* coeffH, TFilterCoeff const* coeffV )
{
  CHECKD( width != 16, "Width must be 16" );

  simdFilter8xH_N4_sve<isLast>( clpRng, src, srcStride, dst, dstStride, 8, height, coeffH, coeffV );
  simdFilter8xH_N4_sve<isLast>( clpRng, src + 8, srcStride, dst + 8, dstStride, 8, height, coeffH, coeffV );
}

template<bool isLast>
void simdInterpolateHor_N8_sve( const int16_t* src, int srcStride, int16_t* dst, int dstStride, int width, int height,
                                int shift, int offset, const ClpRng& clpRng, int16_t const* coeff )
{
  CHECKD( width % 4 != 0, "Width must be a multiple of 4!" );

  const int16x8_t vibdimax = vdupq_n_s16( clpRng.max() );
  const int32x4_t invshift = vdupq_n_s32( -shift );

  const int16x8_t vcoeff = vld1q_s16( coeff );
  // The 8-wide stage puts every output in one lane of a chain, the 4-wide one splits it over two lanes.
  const int64x2_t vinit8 = vdupq_n_s64( offset );
  CHECKD( offset % 2 != 0, "The offset must be even" );
  const int64x2_t vinit4 = vdupq_n_s64( offset / 2 );

  do
  {
    int col = 0;
    for( ; col + 8 <= width; col += 8 )
    {
      int32x4x2_t vsum = filter_horiz_8x1_N8_sve( &src[col], vcoeff, vinit8, invshift );

      vst1q_s16( &dst[col], pack_sum_s32_to_s16x8<isLast>( vsum.val[0], vsum.val[1], vibdimax ) );
    }
    if( col != width ) // Last four samples.
    {
      int32x4_t vsum = filter_horiz_4x1_N8_sve( &src[col], vcoeff, vinit4, invshift );

      vst1_s16( &dst[col], pack_sum_s32_to_s16x4<isLast>( vsum, vget_low_s16( vibdimax ) ) );
    }

    src += srcStride;
    dst += dstStride;
  } while( --height != 0 );
}

template<bool isLast>
void simdInterpolateHor_N4_sve( const int16_t* src, int srcStride, int16_t* dst, int dstStride, int width, int height,
                                int shift, int offset, const ClpRng& clpRng, int16_t const* coeff )
{
  CHECKD( width % 4 != 0, "Width must be a multiple of 4!" );

  const int16x8_t vibdimax = vdupq_n_s16( clpRng.max() );
  const int32x4_t invshift = vdupq_n_s32( -shift );

  const int16x8_t vcoeffx2 = vreinterpretq_s16_u64( vld1q_dup_u64( ( const uint64_t* )coeff ) );
  const int64x2_t vinit = vdupq_n_s64( offset );

  do
  {
    int col = 0;
    for( ; col + 8 <= width; col += 8 )
    {
      int16x8_t vsrc04 = vld1q_s16( &src[col + 0] );
      int16x8_t vsrc15 = vld1q_s16( &src[col + 1] );
      int16x8_t vsrc26 = vld1q_s16( &src[col + 2] );
      int16x8_t vsrc37 = vld1q_s16( &src[col + 3] );

      int64x2_t vsum04 = vvenc_sdotq_s16( vinit, vsrc04, vcoeffx2 );
      int64x2_t vsum15 = vvenc_sdotq_s16( vinit, vsrc15, vcoeffx2 );
      int64x2_t vsum26 = vvenc_sdotq_s16( vinit, vsrc26, vcoeffx2 );
      int64x2_t vsum37 = vvenc_sdotq_s16( vinit, vsrc37, vcoeffx2 );

      int32x4_t vsum0426 = vcombine_s32( vmovn_s64( vsum04 ), vmovn_s64( vsum26 ) );
      int32x4_t vsum1537 = vcombine_s32( vmovn_s64( vsum15 ), vmovn_s64( vsum37 ) );

      int32x4_t vsuma = vtrn1q_s32( vsum0426, vsum1537 );
      int32x4_t vsumb = vtrn2q_s32( vsum0426, vsum1537 );

      vsuma = vshlq_s32( vsuma, invshift );
      vsumb = vshlq_s32( vsumb, invshift );

      int16x8_t vsum = pack_sum_s32_to_s16x8<isLast>( vsuma, vsumb, vibdimax );

      vst1q_s16( &dst[col], vsum );
    }
    if( col != width ) // Last four samples.
    {
      int16x4_t vsrc0 = vld1_s16( &src[col + 0] );
      int16x4_t vsrc1 = vld1_s16( &src[col + 1] );
      int16x4_t vsrc2 = vld1_s16( &src[col + 2] );
      int16x4_t vsrc3 = vld1_s16( &src[col + 3] );

      int16x8_t vsrc01 = vcombine_s16( vsrc0, vsrc1 );
      int16x8_t vsrc23 = vcombine_s16( vsrc2, vsrc3 );
      int64x2_t vsum01 = vvenc_sdotq_s16( vinit, vsrc01, vcoeffx2 );
      int64x2_t vsum23 = vvenc_sdotq_s16( vinit, vsrc23, vcoeffx2 );

      int32x4_t vsuma = vcombine_s32( vmovn_s64( vsum01 ), vmovn_s64( vsum23 ) );
      vsuma = vshlq_s32( vsuma, invshift );

      int16x4_t vsum = pack_sum_s32_to_s16x4<isLast>( vsuma, vget_low_s16( vibdimax ) );

      vst1_s16( &dst[col], vsum );
    }

    src += srcStride;
    dst += dstStride;
  } while( --height != 0 );
}

template<bool isLast>
void simdInterpolateHorM2_N4_sve( const int16_t* src, int srcStride, int16_t* dst, int dstStride, int width, int height,
                                  int shift, int offset, const ClpRng& clpRng, int16_t const* coeff )
{
  CHECKD( width != 2, "Width must be two!" );

  const int16x4_t vibdimax = vdup_n_s16( clpRng.max() );
  const int32x4_t invshift = vdupq_n_s32( -shift );

  const int16x8_t vcoeffx2 = vreinterpretq_s16_u64( vld1q_dup_u64( ( const uint64_t* )coeff ) );
  const int64x2_t vinit = vdupq_n_s64( offset );

  int row = 0;
  for( ; row + 2 <= height; row += 2 )
  {
    int16x4_t vsrc0 = vld1_s16( &src[0] );
    int16x4_t vsrc1 = vld1_s16( &src[1] );
    int16x4_t vsrc2 = vld1_s16( &src[srcStride + 0] );
    int16x4_t vsrc3 = vld1_s16( &src[srcStride + 1] );

    int16x8_t vsrc01 = vcombine_s16( vsrc0, vsrc1 );
    int16x8_t vsrc23 = vcombine_s16( vsrc2, vsrc3 );
    int64x2_t vsum01 = vvenc_sdotq_s16( vinit, vsrc01, vcoeffx2 );
    int64x2_t vsum23 = vvenc_sdotq_s16( vinit, vsrc23, vcoeffx2 );

    int32x4_t vsuma = vcombine_s32( vmovn_s64( vsum01 ), vmovn_s64( vsum23 ) );
    vsuma = vshlq_s32( vsuma, invshift );

    int16x4_t vsum = pack_sum_s32_to_s16x4<isLast>( vsuma, vibdimax );

    store_s16x2x2( &dst[0], vsum, dstStride );

    src += 2 * srcStride;
    dst += 2 * dstStride;
  }
  if( row != height )
  {
    int16x4_t vsrc0 = vld1_s16( &src[0] );
    int16x4_t vsrc1 = vld1_s16( &src[1] );

    int16x8_t vsrc01 = vcombine_s16( vsrc0, vsrc1 );
    int64x2_t vsum01 = vvenc_sdotq_s16( vinit, vsrc01, vcoeffx2 );

    int32x4_t vsuma = vcombine_s32( vmovn_s64( vsum01 ), vdup_n_s32( 0 ) );
    vsuma = vshlq_s32( vsuma, invshift );

    int16x4_t vsum = pack_sum_s32_to_s16x4<isLast>( vsuma, vibdimax );

    store_s16x2( &dst[0], vsum );
  }
}

template<int N, bool isFirst, bool isLast>
void simdFilterHor_sve( const ClpRng& clpRng, Pel const* src, int srcStride, Pel* dst, int dstStride, int width,
                        int height, TFilterCoeff const* coeff )
{
  static_assert( N == 4 || N == 6 || N == 8, "Supported taps: 4/6/8" );
  CHECKD( height < 1, "Height must be >= 1!" );
  CHECKD( width < 1, "Width must be >= 1!" );
  CHECKD( clpRng.bd > 10, "VVenC does not support bitdepths larger than 10!" );
  CHECKD( IF_INTERNAL_PREC - clpRng.bd < 2, "Bit depth headroom must be at least 2" );

  const int16_t* c = coeff;

  const int cStride = 1; // Horizontal mode.
  src -= ( N / 2 - 1 ) * cStride;

  int offset;
  int headRoom = IF_INTERNAL_PREC - clpRng.bd;
  int shift = IF_FILTER_PREC;

  // Set shift and offset for N != 2 case.
  if( isLast )
  {
    shift += isFirst ? 0 : headRoom;
    offset = 1 << ( shift - 1 );
    offset += isFirst ? 0 : IF_INTERNAL_OFFS << IF_FILTER_PREC;
  }
  else
  {
    shift -= isFirst ? headRoom : 0;
    offset = isFirst ? -IF_INTERNAL_OFFS * ( 1 << shift ) : 0;
  }

  if( N == 6 )
  {
    CHECKD( width % 4 != 0 && width != 1, "N6 width must be 1 or multiple of 4! width=" << width );
    CHECKD( coeff[0] != 0 || coeff[7] != 0, "0th and 7th coeff must be zero for 6-tap!" );

    if( width % 4 == 0 )
    {
      src -= 1; // Use 8-tap filter, but offset src by -1 since coeff[0] is always zero.
      simdInterpolateHor_N8_sve<isLast>( src, srcStride, dst, dstStride, width, height, shift, offset, clpRng, c );
    }
    else // width == 1
    {
      c = coeff + 1;
      goto scalar_hor_m1;
    }

    return;
  }

  if( N == 8 )
  {
    CHECKD( width % 4 != 0 && width != 1, "N8 width must be 1 or multiple of 4! width=" << width );

    if( width % 4 == 0 )
    {
      simdInterpolateHor_N8_sve<isLast>( src, srcStride, dst, dstStride, width, height, shift, offset, clpRng, c );
    }
    else // width == 1
    {
      goto scalar_hor_m1;
    }

    return;
  }

  if( N == 4 )
  {
    CHECKD( width % 4 != 0 && width != 2 && width != 1, "N4 width must be 1 or 2 or multiple of 4! width=" << width );

    if( width % 4 == 0 )
    {
      simdInterpolateHor_N4_sve<isLast>( src, srcStride, dst, dstStride, width, height, shift, offset, clpRng, c );
    }
    else if( width == 2 )
    {
      simdInterpolateHorM2_N4_sve<isLast>( src, srcStride, dst, dstStride, width, height, shift, offset, clpRng, c );
    }
    else // width == 1
    {
      goto scalar_hor_m1;
    }

    return;
  }

scalar_hor_m1: // Use scalar code for width == 1.
  CHECKD( width != 1, "Width must be 1!" );
  do
  {
    int sum = src[0] * c[0];
    sum    += src[1] * c[1];
    sum    += src[2] * c[2];
    sum    += src[3] * c[3];
    if( N >= 6 )
    {
      sum += src[4] * c[4];
      sum += src[5] * c[5];
    }
    if( N == 8 )
    {
      sum += src[6] * c[6];
      sum += src[7] * c[7];
    }

    Pel val = ( sum + offset ) >> shift;
    if( isLast )
    {
      val = ClipPel( val, clpRng );
    }
    dst[0] = val;

    src += srcStride;
    dst += dstStride;
  } while( --height != 0 );
}

template<>
void InterpolationFilter::_initInterpolationFilterARM<SVE>()
{
  m_filter4x4[0][0] = simdFilter4x4_N6_sve<false>;
  m_filter4x4[0][1] = simdFilter4x4_N6_sve<true>;
  m_filter4x4[1][0] = simdFilter4x4_N4_sve<false>;
  m_filter4x4[1][1] = simdFilter4x4_N4_sve<true>;

  m_filter8xH[0][0] = simdFilter8xH_N8_sve<false>;
  m_filter8xH[0][1] = simdFilter8xH_N8_sve<true>;
  m_filter8xH[1][0] = simdFilter8xH_N4_sve<false>;
  m_filter8xH[1][1] = simdFilter8xH_N4_sve<true>;

  m_filter16xH[0][0] = simdFilter16xH_N8_sve<false>;
  m_filter16xH[0][1] = simdFilter16xH_N8_sve<true>;
  m_filter16xH[1][0] = simdFilter16xH_N4_sve<false>;
  m_filter16xH[1][1] = simdFilter16xH_N4_sve<true>;

  // SVE is only beneficial for the horizontal filtering of the 4-tap, 6-tap, and 8-tap filters.
  m_filterHor[0][0][0] = simdFilterHor_sve<8, false, false>;
  m_filterHor[0][0][1] = simdFilterHor_sve<8, false, true>;
  m_filterHor[0][1][0] = simdFilterHor_sve<8, true, false>;
  m_filterHor[0][1][1] = simdFilterHor_sve<8, true, true>;

  m_filterHor[1][0][0] = simdFilterHor_sve<4, false, false>;
  m_filterHor[1][0][1] = simdFilterHor_sve<4, false, true>;
  m_filterHor[1][1][0] = simdFilterHor_sve<4, true, false>;
  m_filterHor[1][1][1] = simdFilterHor_sve<4, true, true>;

  m_filterHor[3][0][0] = simdFilterHor_sve<6, false, false>;
  m_filterHor[3][0][1] = simdFilterHor_sve<6, false, true>;
  m_filterHor[3][1][0] = simdFilterHor_sve<6, true, false>;
  m_filterHor[3][1][1] = simdFilterHor_sve<6, true, true>;
}

#if ENABLE_SIMD_OPT_BDOF
// The affine luma CU kernels with the SVE 4x4 filter, which SVE machines run for their sub-blocks: initialised here,
// where simdFilter4x4_N6_sve is defined, so that it inlines into them. Runs after the NEON init, which sets the
// other inter prediction pointers.
template<>
void InterPredInterpolation::_initInterPredictionARM<SVE>()
{
  xFpAffineLumaCU[0][0] = affineLumaCU_arm<false, simdFilter4x4_N6_sve<true>>;
  xFpAffineLumaCU[0][1] = affineLumaCU_arm<true, simdFilter4x4_N6_sve<false>>;
  xFpAffineLumaCU[1][0] = affineLumaCUProf_arm<false, simdFilter4x4_N6_sve<false>>;
  xFpAffineLumaCU[1][1] = affineLumaCUProf_arm<true, simdFilter4x4_N6_sve<false>>;
}
#endif // ENABLE_SIMD_OPT_BDOF

} // namespace vvenc
#endif
//! \}
