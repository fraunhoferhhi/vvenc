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
 * \file IntraPred_neon.cpp
 * \brief Neon implementation of IntraPrediction for Arm.
 */
//  ====================================================================================================================
//  Includes
//  ====================================================================================================================

#include "../CommonDefARM.h"
#include "CommonLib/InterpolationFilter.h"
#include "CommonLib/IntraPrediction.h"
#include "CommonLib/Rom.h"
#include "CommonLib/Unit.h"

#if ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_ARM )

#include <arm_neon.h>

#include "transpose_neon.h"

namespace vvenc
{

// The 4-tap filters of IntraPredAngleLuma_neon on 8 (or 4) outputs, from the 4 vectors p0..p3 of reference samples
// starting 0..3 samples after the first output's integer position.
// Cubic (the chroma filter of the fraction, rounded, clipped to [0, max]): the accumulate of taps 0 and 3 is at most
// (-6 + -4) * 10-bit, so int16_t; that of taps 1 and 2 (46 + 28) * 10-bit, so int32_t.
static inline int16x8_t intraCubic8_neon( const int16x8_t p0, const int16x8_t p1, const int16x8_t p2, const int16x8_t p3,
                                          const int16x4_t filter, const uint16x8_t vmax )
{
  int16x8_t sum = vmulq_lane_s16( p0, filter, 0 );
  sum = vmlaq_lane_s16( sum, p3, filter, 3 );
  int32x4_t sum_lo = vmull_lane_s16( vget_low_s16( p1 ), filter, 1 );
  sum_lo = vmlal_lane_s16( sum_lo, vget_low_s16( p2 ), filter, 2 );
  sum_lo = vaddw_s16( sum_lo, vget_low_s16( sum ) );
  int32x4_t sum_hi = vmull_lane_s16( vget_high_s16( p1 ), filter, 1 );
  sum_hi = vmlal_lane_s16( sum_hi, vget_high_s16( p2 ), filter, 2 );
  sum_hi = vaddw_s16( sum_hi, vget_high_s16( sum ) );

  // Only cubic filter has negative coefficients and requires clipping.
  const uint16x4_t d_lo = vqrshrun_n_s32( sum_lo, 6 );
  const uint16x4_t d_hi = vqrshrun_n_s32( sum_hi, 6 );
  return vreinterpretq_s16_u16( vminq_u16( vcombine_u16( d_lo, d_hi ), vmax ) );
}

// The cubic filter of 4 outputs, rounded and clipped at 0. The caller clips at the maximum, so that two such results
// can be clipped in one vector.
static inline uint16x4_t intraCubic4_neon( const int16x4_t p0, const int16x4_t p1, const int16x4_t p2, const int16x4_t p3,
                                           const int16x4_t filter )
{
  // Max accumulate is (46 + 28) * 10-bit which will not fit into int16_t so use int32_t.
  int32x4_t sum = vmull_lane_s16( p0, filter, 0 );
  sum = vmlal_lane_s16( sum, p1, filter, 1 );
  sum = vmlal_lane_s16( sum, p2, filter, 2 );
  sum = vmlal_lane_s16( sum, p3, filter, 3 );
  return vqrshrun_n_s32( sum, 6 );
}

// Smoothing (taps 16 - f / 2, 32 - f / 2, 16 + f / 2, f / 2, which add up to 64): the accumulate is at most unsigned
// 10-bit << 6, so uint16_t, and needs no clip.
static inline uint16x4_t intraSmoothingFilter_neon( const int deltaFract )
{
  static const int16_t base[4] = { 16, 32, 16, 0 };
  static const int16_t sign[4] = { -1, -1, 1, 1 };
  return vreinterpret_u16_s16( vmla_n_s16( vld1_s16( base ), vld1_s16( sign ), int16_t( deltaFract >> 1 ) ) );
}

static inline int16x8_t intraSmooth8_neon( const int16x8_t p0, const int16x8_t p1, const int16x8_t p2, const int16x8_t p3,
                                           const uint16x4_t filter )
{
  uint16x8_t sum = vmulq_lane_u16( vreinterpretq_u16_s16( p0 ), filter, 0 );
  sum = vmlaq_lane_u16( sum, vreinterpretq_u16_s16( p1 ), filter, 1 );
  sum = vmlaq_lane_u16( sum, vreinterpretq_u16_s16( p2 ), filter, 2 );
  sum = vmlaq_lane_u16( sum, vreinterpretq_u16_s16( p3 ), filter, 3 );
  return vreinterpretq_s16_u16( vrshrq_n_u16( sum, 6 ) );
}

static inline int16x4_t intraSmooth4_neon( const int16x4_t p0, const int16x4_t p1, const int16x4_t p2, const int16x4_t p3,
                                           const uint16x4_t filter )
{
  uint16x4_t sum = vmul_lane_u16( vreinterpret_u16_s16( p0 ), filter, 0 );
  sum = vmla_lane_u16( sum, vreinterpret_u16_s16( p1 ), filter, 1 );
  sum = vmla_lane_u16( sum, vreinterpret_u16_s16( p2 ), filter, 2 );
  sum = vmla_lane_u16( sum, vreinterpret_u16_s16( p3 ), filter, 3 );
  return vreinterpret_s16_u16( vrshr_n_u16( sum, 6 ) );
}

void IntraPredAngleLuma_neon( Pel* pDstBuf, const ptrdiff_t dstStride, Pel* refMain, int width, int height,
                              int deltaPos, int intraPredAngle, const TFilterCoeff* /* ff_unused */,
                              const bool useCubicFilter, const ClpRng& clpRng )
{
  CHECK( height < 1, "Invalid height. Must be >= 1" );
  CHECK( width < 4, "Invalid width. Must be >= 4" );
  CHECK( ( width & 7 ) && ( width != 4 ), "Invalid width. Must be 4 or a multiple of 8" );
  CHECK( clpRng.bd > 10, "Invalid bit-depth. Must be <= 10" );

  if( useCubicFilter )
  {
    const uint16x8_t vmax = vdupq_n_u16( clpRng.max() );
    do
    {
      const int deltaInt = deltaPos >> 5;
      const int deltaFract = deltaPos & ( 32 - 1 );

      // Chroma Filter max value is 64.
      const int16x4_t filter = vld1_s16( InterpolationFilter::getChromaFilterTable( deltaFract ) );

      const Pel* pRef = refMain + deltaInt;
      for( int w = 0; w <= width - 8; w += 8 )
      {
        const int16x8_t p0 = vld1q_s16( pRef + 0 );
        const int16x8_t p1 = vld1q_s16( pRef + 1 );
        const int16x8_t p2 = vld1q_s16( pRef + 2 );
        const int16x8_t p3 = vld1q_s16( pRef + 3 );
        vst1q_s16( pDstBuf + w, intraCubic8_neon( p0, p1, p2, p3, filter, vmax ) );
        pRef += 8;
      }
      if( width == 4 )
      {
        const int16x4_t p0 = vld1_s16( pRef + 0 );
        const int16x4_t p1 = vld1_s16( pRef + 1 );
        const int16x4_t p2 = vld1_s16( pRef + 2 );
        const int16x4_t p3 = vld1_s16( pRef + 3 );
        const uint16x4_t d = intraCubic4_neon( p0, p1, p2, p3, filter );
        vst1_s16( pDstBuf, vreinterpret_s16_u16( vmin_u16( d, vget_low_u16( vmax ) ) ) );
      }

      pDstBuf += dstStride;
      deltaPos += intraPredAngle;
    } while( --height != 0 );
  }
  else // ( !useCubicFilter )
  {
    do
    {
      const int deltaInt = deltaPos >> 5;
      const int deltaFract = deltaPos & ( 32 - 1 );

      const uint16x4_t filter = intraSmoothingFilter_neon( deltaFract );

      const Pel* pRef = refMain + deltaInt;
      for( int w = 0; w <= width - 8; w += 8 )
      {
        const int16x8_t p0 = vld1q_s16( pRef + 0 );
        const int16x8_t p1 = vld1q_s16( pRef + 1 );
        const int16x8_t p2 = vld1q_s16( pRef + 2 );
        const int16x8_t p3 = vld1q_s16( pRef + 3 );
        vst1q_s16( pDstBuf + w, intraSmooth8_neon( p0, p1, p2, p3, filter ) );
        pRef += 8;
      }
      if( width == 4 )
      {
        const int16x4_t p0 = vld1_s16( pRef + 0 );
        const int16x4_t p1 = vld1_s16( pRef + 1 );
        const int16x4_t p2 = vld1_s16( pRef + 2 );
        const int16x4_t p3 = vld1_s16( pRef + 3 );
        vst1_s16( pDstBuf, intraSmooth4_neon( p0, p1, p2, p3, filter ) );
      }

      pDstBuf += dstStride;
      deltaPos += intraPredAngle;
    } while( --height != 0 );
  }
}

// IntraAnglePDPC's blend of one row in the block's own orientation: pred + ( ( wL * ( left - pred ) + 32 ) >> 6 ) with
// weight = wL << 9, as vqrdmulh( d, wL << 9 ) = ( 2 * d * wL * 512 + 2^15 ) >> 16 = ( d * wL + 32 ) >> 6 exactly
// (|d| < 2^11 and wL <= 32: no saturation). Weight 0 keeps the row.
static inline int16x8_t intraPdpcRow_neon( const int16x8_t pred, const Pel* left, const int16_t weight )
{
  return vaddq_s16( pred, vqrdmulhq_n_s16( vsubq_s16( vld1q_s16( left ), pred ), weight ) );
}

// Horizontal luma modes predicted in the block's own orientation (the contract of IntraPredAngleLumaHor_SIMD,
// IntraPredX86.h): IntraPredAngleLuma_neon and IntraAnglePDPC of the transposed block, transposed, without the
// temporary block. Block column x is row x of the transposed block: its integer position i_x and fraction from
// deltaPos = angle * ( x + 1 + mri ) and its filter are constant down the column, and its outputs in rows y .. y + 7
// read the consecutive samples refMain[i_x + y + k .. i_x + y + k + 7], k = 0..3. So per tile of 8 columns and 8 rows
// (4 for blocks of height 4) each column is filtered as one vector with IntraPredAngleLuma_neon's arithmetic, and a
// transpose in registers gives the rows. With PDPC (positive angles, reference line 0) rows y < n = min( 3 << scale,
// height ) then get the blend with their left samples refSide[x + off( y )], consecutive in x. Reads: the samples the
// C code reads, no others. width a multiple of 8, height 4 or a multiple of 8, at most 10 bits.
template<bool cubic, bool pdpc>
static void intraPredAngleLumaHor_neon( Pel* dst, const ptrdiff_t dstStride, const Pel* refMain, const Pel* refSide,
                                        const int width, const int height, const int intraPredAngle,
                                        const int multiRefIdx, const int scale, const int invAngle, const ClpRng& clpRng )
{
  const uint16x8_t vmax = vdupq_n_u16( clpRng.max() );

  // PDPC: rows y < n with their left sample offset (+ 1) and weight << 9; the other rows of the tiles that have such
  // rows get weight 0 and row n - 1's offset (a valid address)
  int     n = 0;
  int     off[16];
  int16_t wgt[16];
  if( pdpc )
  {
    n = std::min( 3 << scale, height );
    for( int y = 0; y < 16; y++ )
    {
      off[y] = ( ( ( std::min( y, n - 1 ) + 1 ) * invAngle + 256 ) >> 9 ) + 1;
      wgt[y] = y < n ? int16_t( ( 32 >> ( 2 * y >> scale ) ) << 9 ) : 0;
    }
  }

  for( int x0 = 0; x0 < width; x0 += 8, dst += 8 )
  {
    const Pel* ref[8];
    int16x4_t  filter[8];
    for( int j = 0; j < 8; j++ )
    {
      const int deltaPos = intraPredAngle * ( x0 + j + 1 + multiRefIdx );
      ref[j]    = refMain + ( deltaPos >> 5 );
      filter[j] = cubic ? vld1_s16( InterpolationFilter::getChromaFilterTable( deltaPos & 31 ) )
                        : vreinterpret_s16_u16( intraSmoothingFilter_neon( deltaPos & 31 ) );
    }

    if( height == 4 )
    {
      int16x4_t cols[8];
      for( int j = 0; j < 8; j++ )
      {
        const Pel*      r  = ref[j];
        const int16x4_t f  = filter[j];
        const int16x4_t p0 = vld1_s16( r );
        const int16x4_t p1 = vld1_s16( r + 1 );
        const int16x4_t p2 = vld1_s16( r + 2 );
        const int16x4_t p3 = vld1_s16( r + 3 );
        cols[j] = cubic ? vreinterpret_s16_u16( intraCubic4_neon( p0, p1, p2, p3, f ) )
                        : intraSmooth4_neon( p0, p1, p2, p3, vreinterpret_u16_s16( f ) );
      }
      // columns j and j + 4 side by side, the cubic filter's results clipped at the maximum in one vector
      int16x8_t pairs[4];
      for( int j = 0; j < 4; j++ )
      {
        pairs[j] = vcombine_s16( cols[j], cols[j + 4] );
        if( cubic )
        {
          pairs[j] = vreinterpretq_s16_u16( vminq_u16( vreinterpretq_u16_s16( pairs[j] ), vmax ) );
        }
      }
      // t[0], t[1]: rows 0-1 and 2-3 of columns 0-3; t[2], t[3]: the same of columns 4-7
      int16x8_t t[4];
      transpose_concat_8x4_s16( pairs[0], pairs[1], pairs[2], pairs[3], t[0], t[1], t[2], t[3] );
      const int16x8x2_t rows01 = vvenc_vtrnq_s64_to_s16( t[0], t[2] );
      const int16x8x2_t rows23 = vvenc_vtrnq_s64_to_s16( t[1], t[3] );
      const int16x8_t   rows[4] = { rows01.val[0], rows01.val[1], rows23.val[0], rows23.val[1] };
      for( int y = 0; y < 4; y++ )
      {
        int16x8_t row = rows[y];
        if( pdpc )
        {
          row = intraPdpcRow_neon( row, refSide + x0 + off[y], wgt[y] );
        }
        vst1q_s16( dst + y * dstStride, row );
      }
      continue;
    }

    for( int y0 = 0; y0 < height; y0 += 8 )
    {
      int16x8_t v[8];
      for( int j = 0; j < 8; j++ )
      {
        const Pel*      r  = ref[j] + y0;
        const int16x4_t f  = filter[j];
        const int16x8_t p0 = vld1q_s16( r );
        const int16x8_t p1 = vld1q_s16( r + 1 );
        const int16x8_t p2 = vld1q_s16( r + 2 );
        const int16x8_t p3 = vld1q_s16( r + 3 );
        v[j] = cubic ? intraCubic8_neon( p0, p1, p2, p3, f, vmax )
                     : intraSmooth8_neon( p0, p1, p2, p3, vreinterpret_u16_s16( f ) );
      }
      transpose_8x8_s16( v );   // v[y]: row y0 + y of the 8 columns

      if( pdpc && y0 < n )
      {
        for( int y = 0; y < 8; y++ )
        {
          v[y] = intraPdpcRow_neon( v[y], refSide + x0 + off[y0 + y], wgt[y0 + y] );
        }
      }
      for( int y = 0; y < 8; y++ )
      {
        vst1q_s16( dst + ( y0 + y ) * dstStride, v[y] );
      }
    }
  }
}

static void IntraPredAngleLumaHor_neon( Pel* dst, const ptrdiff_t dstStride, const Pel* refMain, const Pel* refSide,
                                        const int width, const int height, const int intraPredAngle,
                                        const int multiRefIdx, const int scale, const int invAngle,
                                        const bool useCubicFilter, const bool applyPDPC, const ClpRng& clpRng )
{
  CHECKD( width < 8 || ( width & 7 ) != 0 || ( height != 4 && ( height & 7 ) != 0 ), "block size not supported" );
  CHECKD( clpRng.bd > 10, "Only bit-depths of up to 10 bits supported!" );

  if( useCubicFilter )
  {
    if( applyPDPC ) intraPredAngleLumaHor_neon<true, true >( dst, dstStride, refMain, refSide, width, height, intraPredAngle, multiRefIdx, scale, invAngle, clpRng );
    else            intraPredAngleLumaHor_neon<true, false>( dst, dstStride, refMain, refSide, width, height, intraPredAngle, multiRefIdx, scale, invAngle, clpRng );
  }
  else
  {
    if( applyPDPC ) intraPredAngleLumaHor_neon<false, true >( dst, dstStride, refMain, refSide, width, height, intraPredAngle, multiRefIdx, scale, invAngle, clpRng );
    else            intraPredAngleLumaHor_neon<false, false>( dst, dstStride, refMain, refSide, width, height, intraPredAngle, multiRefIdx, scale, invAngle, clpRng );
  }
}

// Planar, as xPredIntraPlanar_Core with its running sums written out: every sample is
//   ( ( W - 1 - x ) * H * L[y] + ( x + 1 ) * H * TR + ( H - 1 - y ) * W * T[x] + ( y + 1 ) * W * BL + W * H )
//   >> ( 1 + log2W + log2H ),
// with T / L the above / left reference samples, TR = T[W] and BL = L[H]. For 4 columns at a time, the row-0 sum
// without the L term and the last term (R) and its change per row, W * ( BL - T[x] ), are set up once; each row is R
// plus the weight ( W - 1 - x ) * H <= 63 * 64 times L[y], and R steps to the next row. W * H is half of
// 1 << ( 1 + log2W + log2H ), so a rounding shift adds it. The integer sums are C's and stay below 2^31; the result is a
// weighted mean of the samples, so it fits Pel. Widths 1 and 2 (chroma) as in C.
static void xPredIntraPlanar_neon( PelBuf& pDst, const CPelBuf& pSrc )
{
  const int  width  = pDst.width;
  const int  height = pDst.height;
  const int  log2W  = floorLog2( width );
  const int  log2H  = floorLog2( height );
  const Pel* top    = pSrc.buf + 1;                 // T[x] = pSrc.at( x + 1, 0 )
  const Pel* left   = pSrc.buf + pSrc.stride + 1;   // L[y] = pSrc.at( y + 1, 1 )
  const int  tr     = top[width];
  const int  bl     = left[height];
  Pel*       pred   = pDst.buf;

  if( width < 4 )
  {
    for( int y = 0; y < height; y++, pred += pDst.stride )
    {
      for( int x = 0; x < width; x++ )
      {
        const int sum = ( ( width - 1 - x ) * left[y] + ( x + 1 ) * tr ) * height
                        + ( ( height - 1 - y ) * top[x] + ( y + 1 ) * bl ) * width + width * height;
        pred[x] = Pel( sum >> ( 1 + log2W + log2H ) );
      }
    }
    return;
  }

  const int32_t   colInit[4] = { 1, 2, 3, 4 };
  const int32x4_t col0       = vld1q_s32( colInit );
  const int32x4_t shift      = vdupq_n_s32( -( 1 + log2W + log2H ) );
  // a group of 4 columns, down the whole block; its row sum and step stay in registers
  for( int x = 0; x < width; x += 4 )
  {
    const int16x4_t t16        = vld1_s16( top + x );
    const int32x4_t t          = vmovl_s16( t16 );
    const int32x4_t col        = vaddq_s32( col0, vdupq_n_s32( x ) );   // x + 1
    // row 0 without the left term: ( x + 1 ) * H * TR + ( H - 1 ) * W * T[x] + W * BL
    int32x4_t       rowSum     = vmlaq_n_s32( vdupq_n_s32( width * bl ), col, height * tr );
    rowSum                     = vmlaq_n_s32( rowSum, t, ( height - 1 ) * width );
    const int32x4_t rowStep    = vmulq_n_s32( vsubq_s32( vdupq_n_s32( bl ), t ), width );
    const int16x4_t leftWeight = vmovn_s32( vmulq_n_s32( vsubq_s32( vdupq_n_s32( width ), col ), height ) );
    Pel*            dst        = pred + x;
    for( int y = 0; y < height; y++, dst += pDst.stride )
    {
      const int32x4_t sum = vmlal_n_s16( rowSum, leftWeight, left[y] );
      vst1_s16( dst, vmovn_s32( vrshlq_s32( sum, shift ) ) );
      rowSum = vaddq_s32( rowSum, rowStep );
    }
  }
}

// IntraAnglePDPC's blend of 8 samples: pred + vqrdmulh( left - pred, wL << 9 ) = pred + ( ( left - pred ) * wL + 32 ) >> 6
// exactly, as in intraPdpcRow_neon (weights at most 2^14: no saturation); weight 0 keeps the sample
static inline int16x8_t pdpcBlend_neon( const int16x8_t pred, const int16x8_t left, const int16x8_t weight )
{
  return vaddq_s16( pred, vqrdmulhq_s16( vsubq_s16( left, pred ), weight ) );
}

// IntraAnglePDPC (vertical angular modes): for x < n = min( 3 << scale, width ),
//   pred[y][x] += ( wL( x ) * ( refSide[y + off( x ) + 1] - pred[y][x] ) + 32 ) >> 6,
// off( x ) = ( ( x + 1 ) * invAngle + 256 ) >> 9, wL( x ) = 32 >> ( 2 * x >> scale ). Column x's left samples are
// consecutive down the block, so per 8 rows each column's samples are one load and a transpose gives each row's left
// samples. Lanes from n on have weight 0 and load column n - 1's samples. Reads: the samples C reads, and for height
// 4 the 4 after them, inside the extended reference rows (IntraPrediction::ExtRefRows) like the x86 kernel's loads.
// width >= 4, height 4 or a multiple of 8.
static void IntraAnglePDPC_neon( Pel* pDsty, const int dstStride, Pel* refSide, const int width, const int height,
                                 int scale, int invAngle )
{
  // wL << 9 of columns 0 .. 15 at each scale (0 from column 3 << scale on)
  static const int16_t weights[3][16] = {
    { 32 << 9,  8 << 9,  2 << 9,       0,      0,      0,      0,      0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 32 << 9, 16 << 9,  8 << 9,  4 << 9, 2 << 9, 1 << 9,      0,      0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 32 << 9, 32 << 9, 16 << 9, 16 << 9, 8 << 9, 8 << 9, 4 << 9, 4 << 9, 2 << 9, 2 << 9, 1 << 9, 1 << 9, 0, 0, 0, 0 } };
  CHECKD( width < 4 || ( height != 4 && height % 8 != 0 ), "unexpected PDPC block size" );

  const int n          = std::min( 3 << scale, width );
  const int tileHeight = std::min( height, 8 );
  // columns 0 .. 7, and 8 .. 11 for n = 12
  for( int x0 = 0; x0 < n; x0 += 8 )
  {
    const int  count = std::min( n - x0, 8 );
    const Pel* left[8];
    for( int i = 0; i < 8; i++ )
    {
      left[i] = refSide + 1 + ( ( ( x0 + std::min( i, count - 1 ) + 1 ) * invAngle + 256 ) >> 9 );
    }
    const int16x8_t weight = vld1q_s16( &weights[scale][x0] );

    for( int y = 0; y < height; y += tileHeight )
    {
      // l[i] = column x0 + i's left samples of rows y .. y + 7, then after the transpose l[r] = row y + r's
      int16x8_t l[8];
      for( int i = 0; i < 8; i++ )
      {
        l[i] = vld1q_s16( left[i] + y );
      }
      transpose_8x8_s16( l );

      Pel* dst = pDsty + y * dstStride + x0;
      for( int r = 0; r < tileHeight; r++, dst += dstStride )
      {
        if( width == 4 )
        {
          const int16x4_t pred = vld1_s16( dst );
          vst1_s16( dst, vget_low_s16( pdpcBlend_neon( vcombine_s16( pred, pred ), l[r], weight ) ) );
        }
        else
        {
          const int16x8_t pred = vld1q_s16( dst );
          vst1q_s16( dst, pdpcBlend_neon( pred, l[r], weight ) );
        }
      }
    }
  }
}

void IntraPredSampleFilter_Core( PelBuf& dstBuf, const CPelBuf& pSrc );

// IntraPredSampleFilter's blend of 8 samples: val + ( ( wL * ( left - val ) + wT * ( top - val ) + 32 ) >> 6 ), the
// products (up to 32 * 4095 in magnitude) summed in 32 bits and narrowed with the rounding shift
static inline int16x8_t pdpcSampleFilter_neon( const int16x8_t val, const int16x8_t left, const int16x8_t top,
                                               const int16x8_t wL, const int16_t wT )
{
  const int16x8_t leftDiff = vsubq_s16( left, val );
  const int16x8_t topDiff  = vsubq_s16( top, val );
  int32x4_t       sumLo    = vmull_s16( vget_low_s16( leftDiff ), vget_low_s16( wL ) );
  int32x4_t       sumHi    = vmull_s16( vget_high_s16( leftDiff ), vget_high_s16( wL ) );
  sumLo                    = vmlal_n_s16( sumLo, vget_low_s16( topDiff ), wT );
  sumHi                    = vmlal_n_s16( sumHi, vget_high_s16( topDiff ), wT );
  return vaddq_s16( val, vcombine_s16( vrshrn_n_s32( sumLo, 6 ), vrshrn_n_s32( sumHi, 6 ) ) );
}

// PDPC of planar and DC predictions (IntraPredSampleFilter_Core): wL( x ) = 32 >> ( 2 * x >> scale ) and
// wT( y ) = 32 >> ( 2 * y >> scale ) are 0 from 3 << scale on, which is at most 12 as blocks are at most 64x64. So the
// first 16 columns take both terms and the others only the top one, in the first 3 << scale rows; the rows below
// change only in the first 16 columns, by the left term. A single term is vqrdmulh( diff, w << 9 ) =
// ( diff * w + 32 ) >> 6 exactly (w << 9 is at most 2^14: no saturation). Width 2 (chroma) as in C.
static void IntraPredSampleFilter_neon( PelBuf& dstBuf, const CPelBuf& srcBuf )
{
  const int width  = dstBuf.width;
  const int height = dstBuf.height;
  if( width < 4 )
  {
    IntraPredSampleFilter_Core( dstBuf, srcBuf );
    return;
  }

  const int scale = ( floorLog2( width * height ) - 2 ) >> 2;
  CHECKD( scale > 2, "PDPC: scale > 2" );
  // wL( x ) for x < 16, also wT( y ) for y < 16
  static const int16_t weightTab[3][16] = { { 32, 8, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                                            { 32, 16, 8, 4, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                                            { 32, 32, 16, 16, 8, 8, 4, 4, 2, 2, 1, 1, 0, 0, 0, 0 } };
  const int16_t* weight  = weightTab[scale];
  const Pel*     top     = srcBuf.buf + 1;                   // srcBuf.at( x + 1, 0 )
  const Pel*     left    = srcBuf.buf + srcBuf.stride + 1;   // srcBuf.at( y + 1, 1 )
  const int      stride  = dstBuf.stride;
  const int      topRows = std::min( height, 3 << scale );
  const int      leftEnd = std::min( width, 16 );

  if( width == 4 )
  {
    // 4 samples loaded as one 64-bit lane, duplicated into both halves
    const int16x8_t wL   = vreinterpretq_s16_u64( vld1q_dup_u64( ( const uint64_t* ) weight ) );
    const int16x8_t topV = vreinterpretq_s16_u64( vld1q_dup_u64( ( const uint64_t* ) top ) );
    for( int y = 0; y < topRows; y++ )
    {
      Pel*            row   = dstBuf.buf + y * stride;
      const int16x8_t val   = vreinterpretq_s16_u64( vld1q_dup_u64( ( const uint64_t* ) row ) );
      const int16x8_t leftV = vld1q_dup_s16( left + y );
      vst1_s16( row, vget_low_s16( pdpcSampleFilter_neon( val, leftV, topV, wL, weight[y] ) ) );
    }
    const int16x4_t wLRounding = vshl_n_s16( vget_low_s16( wL ), 9 );
    for( int y = topRows; y < height; y++ )
    {
      Pel*            row   = dstBuf.buf + y * stride;
      const int16x4_t val   = vld1_s16( row );
      const int16x4_t leftV = vld1_dup_s16( left + y );
      vst1_s16( row, vadd_s16( val, vqrdmulh_s16( vsub_s16( leftV, val ), wLRounding ) ) );
    }
    return;
  }

  const int16x8_t wL0 = vld1q_s16( weight );
  const int16x8_t wL1 = vld1q_s16( weight + 8 );
  for( int y = 0; y < topRows; y++ )
  {
    Pel*            row   = dstBuf.buf + y * stride;
    const int16x8_t leftV = vld1q_dup_s16( left + y );
    for( int x = 0; x < leftEnd; x += 8 )
    {
      const int16x8_t val  = vld1q_s16( row + x );
      const int16x8_t topV = vld1q_s16( top + x );
      vst1q_s16( row + x, pdpcSampleFilter_neon( val, leftV, topV, x ? wL1 : wL0, weight[y] ) );
    }
    // only the top term
    const int16_t wTRounding = static_cast<int16_t>( weight[y] << 9 );
    for( int x = leftEnd; x < width; x += 8 )
    {
      const int16x8_t val  = vld1q_s16( row + x );
      const int16x8_t topV = vld1q_s16( top + x );
      vst1q_s16( row + x, vaddq_s16( val, vqrdmulhq_n_s16( vsubq_s16( topV, val ), wTRounding ) ) );
    }
  }
  // only the left term
  const int16x8_t wL0Rounding = vshlq_n_s16( wL0, 9 );
  const int16x8_t wL1Rounding = vshlq_n_s16( wL1, 9 );
  for( int y = topRows; y < height; y++ )
  {
    Pel*            row   = dstBuf.buf + y * stride;
    const int16x8_t leftV = vld1q_dup_s16( left + y );
    for( int x = 0; x < leftEnd; x += 8 )
    {
      const int16x8_t val = vld1q_s16( row + x );
      vst1q_s16( row + x, vaddq_s16( val, vqrdmulhq_s16( vsubq_s16( leftV, val ), x ? wL1Rounding : wL0Rounding ) ) );
    }
  }
}

void IntraPredAngleChroma_Core( Pel* pDstBuf, const ptrdiff_t dstStride, int16_t* pBorder, int width, int height,
                                int deltaPos, int intraPredAngle );
void IntraHorVerPDPC_Core( Pel* pDsty, const int dstStride, Pel* refSide, const int width, const int height, int scale,
                           const Pel* refMain, const ClpRng& clpRng );

// IntraHorVerPDPC (pure horizontal and vertical modes): every row is refMain[1 .. width], for x < 3 << scale (at
// most 12) as ClipPel( pred + ( ( wL( x ) * d + 32 ) >> 6 ) ), d = left - topLeft, wL( x ) = 32 >> ( 2 * x >> scale ).
// d is one value per row, so the blend is vqrdmulh( wL << 9, d ) = ( wL * d + 32 ) >> 6 exactly (wL << 9 <= 2^14: no
// saturation). The first 8 columns, 16 at scale 2, take the blend, the others are copies of refMain. Widths 1 and 2
// as in C.
static void IntraHorVerPDPC_neon( Pel* pDsty, const int dstStride, Pel* refSide, const int width, const int height,
                                  int scale, const Pel* refMain, const ClpRng& clpRng )
{
  if( width < 4 )
  {
    IntraHorVerPDPC_Core( pDsty, dstStride, refSide, width, height, scale, refMain, clpRng );
    return;
  }

  CHECKD( scale > 2, "PDPC: scale > 2" );
  static const int16_t weightTab[3][16] = { { 32, 8, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                                            { 32, 16, 8, 4, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
                                            { 32, 32, 16, 16, 8, 8, 4, 4, 2, 2, 1, 1, 0, 0, 0, 0 } };
  const int16x8_t wL0     = vshlq_n_s16( vld1q_s16( weightTab[scale] ), 9 );
  const int16x8_t wL1     = vshlq_n_s16( vld1q_s16( weightTab[scale] + 8 ), 9 );
  const int16x8_t minVal  = vdupq_n_s16( clpRng.min() );
  const int16x8_t maxVal  = vdupq_n_s16( clpRng.max() );
  const Pel       topLeft = refMain[0];

  if( width == 4 )
  {
    const int16x4_t ref4 = vld1_s16( refMain + 1 );
    for( int y = 0; y < height; y++, pDsty += dstStride )
    {
      const int16x4_t term = vqrdmulh_n_s16( vget_low_s16( wL0 ), static_cast<int16_t>( refSide[1 + y] - topLeft ) );
      const int16x4_t pred = vadd_s16( ref4, term );
      vst1_s16( pDsty, vmin_s16( vget_low_s16( maxVal ), vmax_s16( vget_low_s16( minVal ), pred ) ) );
    }
    return;
  }

  // the first 8 or 16 columns, blended per row; the rest, copied
  const int blendEnd = scale == 2 && width >= 16 ? 16 : 8;
  for( int y = 0; y < height; y++, pDsty += dstStride )
  {
    const int16_t d = static_cast<int16_t>( refSide[1 + y] - topLeft );
    for( int x = 0; x < blendEnd; x += 8 )
    {
      const int16x8_t ref  = vld1q_s16( refMain + 1 + x );
      const int16x8_t term = vqrdmulhq_n_s16( x ? wL1 : wL0, d );
      vst1q_s16( pDsty + x, vminq_s16( maxVal, vmaxq_s16( minVal, vaddq_s16( ref, term ) ) ) );
    }
    for( int x = blendEnd; x < width; x += 8 )
    {
      vst1q_s16( pDsty + x, vld1q_s16( refMain + 1 + x ) );
    }
  }
}

// CCLM downsampling of the luma samples for 4:2:0, as LMLumaDownsample420_Core: per chroma sample
// ( a[2i - 1] + 2 a[2i] + a[2i + 1] + b[2i - 1] + 2 b[2i] + b[2i + 1] + 4 ) >> 3 of the two luma rows a and b. The sum
// of 4 outputs in 32 bit, where it is exact for any 16-bit samples; vrshrn adds the rounding and narrows.
static inline int16x4_t lmDownsample4_neon( const int16x4_t aLeft, const int16x4_t aCentre, const int16x4_t aRight,
                                            const int16x4_t bLeft, const int16x4_t bCentre, const int16x4_t bRight )
{
  int32x4_t sum = vaddl_s16( aLeft, aRight );
  sum           = vaddw_s16( sum, bLeft );
  sum           = vaddw_s16( sum, bRight );
  sum           = vmlaq_n_s32( sum, vaddl_s16( aCentre, bCentre ), 2 );
  return vrshrn_n_s32( sum, 3 );
}

// vld2 from 2i - 1 splits a row into a[2i - 1] (val[0]) and a[2i] (val[1]); the right neighbours a[2i + 1] are val[0]
// moved down one lane, and the last lane's a[2i + 1], one sample past the pairs vld2 read, comes from a duplicating
// load; the 4-wide step takes them from a second vld2 from 2i. Without a left neighbour a[-1] and b[-1] stand for a[0]
// and b[0]: the vectors read the samples left of the block all the same (as x86 does), and the first output of each row
// is computed again.
static void LMLumaDownsample420_neon( const Pel* src, const ptrdiff_t srcStride, Pel* dst, const ptrdiff_t dstStride,
                                      const int width, const int height, const bool leftAvailable )
{
  for( int y = 0; y < height; y++, src += 2 * srcStride, dst += dstStride )
  {
    const Pel* a = src;
    const Pel* b = src + srcStride;
    int        x = 0;
    for( ; x + 8 <= width; x += 8 )
    {
      const int16x8x2_t aLeftCentre = vld2q_s16( a + 2 * x - 1 );
      const int16x8x2_t bLeftCentre = vld2q_s16( b + 2 * x - 1 );
      const int16x8_t   aNext       = vld1q_dup_s16( a + 2 * x + 15 );
      const int16x8_t   bNext       = vld1q_dup_s16( b + 2 * x + 15 );
      const int16x8_t   aRight      = vextq_s16( aLeftCentre.val[0], aNext, 1 );
      const int16x8_t   bRight      = vextq_s16( bLeftCentre.val[0], bNext, 1 );

      const int16x4_t low  = lmDownsample4_neon( vget_low_s16( aLeftCentre.val[0] ), vget_low_s16( aLeftCentre.val[1] ),
                                                 vget_low_s16( aRight ), vget_low_s16( bLeftCentre.val[0] ),
                                                 vget_low_s16( bLeftCentre.val[1] ), vget_low_s16( bRight ) );
      const int16x4_t high = lmDownsample4_neon( vget_high_s16( aLeftCentre.val[0] ), vget_high_s16( aLeftCentre.val[1] ),
                                                 vget_high_s16( aRight ), vget_high_s16( bLeftCentre.val[0] ),
                                                 vget_high_s16( bLeftCentre.val[1] ), vget_high_s16( bRight ) );
      vst1q_s16( dst + x, vcombine_s16( low, high ) );
    }
    if( x + 4 <= width )
    {
      const int16x4x2_t aLeftCentre  = vld2_s16( a + 2 * x - 1 );
      const int16x4x2_t aCentreRight = vld2_s16( a + 2 * x );
      const int16x4x2_t bLeftCentre  = vld2_s16( b + 2 * x - 1 );
      const int16x4x2_t bCentreRight = vld2_s16( b + 2 * x );
      vst1_s16( dst + x, lmDownsample4_neon( aLeftCentre.val[0], aLeftCentre.val[1], aCentreRight.val[1],
                                             bLeftCentre.val[0], bLeftCentre.val[1], bCentreRight.val[1] ) );
      x += 4;
    }
    for( ; x < width; x++ )
    {
      dst[x] = ( 2 * a[2 * x] + a[2 * x + 1] + a[2 * x - 1] + 2 * b[2 * x] + b[2 * x + 1] + b[2 * x - 1] + 4 ) >> 3;
    }
    if( !leftAvailable )
    {
      dst[0] = ( 3 * a[0] + a[1] + 3 * b[0] + b[1] + 4 ) >> 3;
    }
  }
}

static inline int16x4_t lmDownsampleCollocated4_neon( int16x4_t center, int16x4_t left, int16x4_t right,
                                                      int16x4_t above, int16x4_t below )
{
  int32x4_t sum = vshll_n_s16( center, 2 );
  sum = vaddw_s16( sum, left );
  sum = vaddw_s16( sum, right );
  sum = vaddw_s16( sum, above );
  sum = vaddw_s16( sum, below );
  return vrshrn_n_s32( sum, 3 );
}

// The upper row is supplied separately for the first output row, including at CTU boundaries under IFP.
static void LMLumaDownsampleCollocated420_neon( const Pel* src, ptrdiff_t srcStride, const Pel* firstAbove, Pel* dst,
                                                ptrdiff_t dstStride, int width, int height, bool leftAvailable )
{
  for( int y = 0; y < height; ++y )
  {
    const Pel* center = src + 2 * y * srcStride;
    const Pel* above = y == 0 ? firstAbove : center - srcStride;
    const Pel* below = center + srcStride;
    Pel* out = dst + y * dstStride;
    int x = 0;
    for( ; x + 8 <= width; x += 8 )
    {
      const int col = 2 * x;
      const int leftCol = ( x || leftAvailable ) ? col - 1 : col;
      const int16x8x2_t row = vld2q_s16( center + col );
      const int16x8_t left = vextq_s16( vld1q_dup_s16( center + leftCol ), row.val[1], 7 );
      const int16x8_t top = vld2q_s16( above + col ).val[0];
      const int16x8_t bottom = vld2q_s16( below + col ).val[0];
      const int16x4_t low =
          lmDownsampleCollocated4_neon( vget_low_s16( row.val[0] ), vget_low_s16( left ), vget_low_s16( row.val[1] ),
                                        vget_low_s16( top ), vget_low_s16( bottom ) );
      const int16x4_t high =
          lmDownsampleCollocated4_neon( vget_high_s16( row.val[0] ), vget_high_s16( left ), vget_high_s16( row.val[1] ),
                                        vget_high_s16( top ), vget_high_s16( bottom ) );
      vst1q_s16( out + x, vcombine_s16( low, high ) );
    }
    if( x + 4 <= width )
    {
      const int col = 2 * x;
      const int leftCol = ( x || leftAvailable ) ? col - 1 : col;
      const int16x4x2_t row = vld2_s16( center + col );
      const int16x4_t left = vext_s16( vld1_dup_s16( center + leftCol ), row.val[1], 3 );
      const int16x4_t top = vld2_s16( above + col ).val[0];
      const int16x4_t bottom = vld2_s16( below + col ).val[0];
      vst1_s16( out + x, lmDownsampleCollocated4_neon( row.val[0], left, row.val[1], top, bottom ) );
      x += 4;
    }
    for( ; x < width; ++x )
    {
      const int col = 2 * x;
      const int left = ( x || leftAvailable ) ? col - 1 : col;
      const int sum = 4 * center[col] + center[left] + center[col + 1] + above[col] + below[col];
      out[x] = ( sum + 4 ) >> 3;
    }
  }
}

// [1 2 1] smoothing of 8 reference samples from src[0] on: ( a + 2b + c + 2 ) >> 2 = vrhadd( vhadd( a, c ), b ). With
// a + c = 2k + r (r = 0 or 1) both are floor( ( k + b + 1 ) / 2 ), exact for any int16.
static inline int16x8_t filterRefSamples8_neon( const Pel* src )
{
  const int16x8_t a = vld1q_s16( src - 1 );
  const int16x8_t b = vld1q_s16( src );
  const int16x8_t c = vld1q_s16( src + 1 );
  return vrhaddq_s16( vhaddq_s16( a, c ), b );
}

// IntraFilterRefSamples_Core: dst[1 .. length-1], 8 at a time; a length not covered by whole vectors ends with one that
// overlaps the one before (recomputed from src, so the same values)
static void IntraFilterRefSamples_neon( const Pel* src, Pel* dst, const int length )
{
  if( length < 9 )
  {
    for( int i = 1; i < length; i++ )
    {
      dst[i] = ( src[i - 1] + 2 * src[i] + src[i + 1] + 2 ) >> 2;
    }
    return;
  }
  int i = 1;
  for( ; i + 8 <= length; i += 8 )
  {
    vst1q_s16( dst + i, filterRefSamples8_neon( src + i ) );
  }
  if( i < length )
  {
    vst1q_s16( dst + length - 8, filterRefSamples8_neon( src + length - 8 ) );
  }
}

// IntraPredAngleChroma_Core: each row interpolates the two border samples around its position,
// ( ( 32 - f ) * a + f * b + 16 ) >> 5 = a + ( ( ( b - a ) * f + 16 ) >> 5 ) (32 * a leaves the floor unchanged), and
// vqrdmulh( b - a, f << 10 ) = ( 2 * ( b - a ) * f * 2^10 + 2^15 ) >> 16 is that same ( ( b - a ) * f + 16 ) >> 5. Exact
// whenever b - a fits in int16 (samples of up to 15 bits): the result is then at most 31/32 of it, never saturated.
// Each width W gets a row loop with a fixed trip count, so the compiler unrolls it.
template<int W>
static inline void intraPredAngleChromaRows_neon( Pel* pDst, const ptrdiff_t dstStride, const Pel* pBorder, int height,
                                                  int deltaPos, int intraPredAngle )
{
  for( int y = 0; y < height; y++, pDst += dstStride, deltaPos += intraPredAngle )
  {
    const int16_t c   = int16_t( ( deltaPos & 31 ) << 10 );
    const Pel*    ref = pBorder + ( deltaPos >> 5 ) + 1;
    for( int x = 0; x < W; x += 8 )
    {
      const int16x8_t a = vld1q_s16( ref + x );
      const int16x8_t b = vld1q_s16( ref + x + 1 );
      vst1q_s16( pDst + x, vaddq_s16( a, vqrdmulhq_n_s16( vsubq_s16( b, a ), c ) ) );
    }
  }
}

// Width 4 takes one 64-bit vector per row; width 2 (and any other) the C core.
static void IntraPredAngleChroma_neon( Pel* pDst, const ptrdiff_t dstStride, Pel* pBorder, int width, int height,
                                       int deltaPos, int intraPredAngle )
{
  switch( width )
  {
  case 4:
    for( int y = 0; y < height; y++, pDst += dstStride, deltaPos += intraPredAngle )
    {
      const int16_t   c   = int16_t( ( deltaPos & 31 ) << 10 );
      const Pel*      ref = pBorder + ( deltaPos >> 5 ) + 1;
      const int16x4_t a   = vld1_s16( ref );
      const int16x4_t b   = vld1_s16( ref + 1 );
      vst1_s16( pDst, vadd_s16( a, vqrdmulh_n_s16( vsub_s16( b, a ), c ) ) );
    }
    break;
  case 8:
    intraPredAngleChromaRows_neon<8>( pDst, dstStride, pBorder, height, deltaPos, intraPredAngle );
    break;
  case 16:
    intraPredAngleChromaRows_neon<16>( pDst, dstStride, pBorder, height, deltaPos, intraPredAngle );
    break;
  case 32:
    intraPredAngleChromaRows_neon<32>( pDst, dstStride, pBorder, height, deltaPos, intraPredAngle );
    break;
  case 64:
    intraPredAngleChromaRows_neon<64>( pDst, dstStride, pBorder, height, deltaPos, intraPredAngle );
    break;
  default:
    IntraPredAngleChroma_Core( pDst, dstStride, pBorder, width, height, deltaPos, intraPredAngle );
  }
}

template<>
void IntraPrediction::_initIntraPredictionARM<NEON>()
{
  IntraPredAngleLuma    = IntraPredAngleLuma_neon;
  IntraPredAngleLumaHor = IntraPredAngleLumaHor_neon;
  xPredIntraPlanar      = xPredIntraPlanar_neon;
  IntraAnglePDPC        = IntraAnglePDPC_neon;
  IntraPredSampleFilter = IntraPredSampleFilter_neon;
  IntraHorVerPDPC       = IntraHorVerPDPC_neon;
  LMLumaDownsample420   = LMLumaDownsample420_neon;
  LMLumaDownsampleCollocated420 = LMLumaDownsampleCollocated420_neon;
  IntraPredAngleChroma  = IntraPredAngleChroma_neon;
  IntraFilterRefSamples = IntraFilterRefSamples_neon;
}

} // namespace vvenc

#endif // ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_ARM )
