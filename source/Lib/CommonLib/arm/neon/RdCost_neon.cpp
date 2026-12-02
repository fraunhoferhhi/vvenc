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

/** \file     RdCost_neon.cpp
    \brief    RD cost computation class, Neon version
*/

#include <cstdlib>
#include <limits>

#include "CommonDefARM.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/RdCost.h"
#include "RdCost_neon.h"
#include "mem_neon.h"
#include "permute_neon.h"
#include "reverse_neon.h"
#include "sum_neon.h"
#include "transpose_neon.h"

namespace vvenc
{

#if ENABLE_SIMD_OPT_DIST && defined( TARGET_SIMD_ARM )

// The residuals passed to the Hadamard kernels have up to 12 bits: bi-prediction motion estimation compares against
// 2 * org - pred, which is not clipped (-1023..2046 at 10 bits). Each butterfly stage adds a bit, so 16-bit lanes hold
// four stages, and the absolute values of a fifth as 16-bit unsigned values; further stages need 32-bit lanes.

// Widening add and subtract of the high halves, in one instruction on AArch64 (GCC does not always fold vget_high_s16
// into vaddl_s16 there).
static inline int32x4_t vvenc_vaddl_high_s16( const int16x8_t a, const int16x8_t b )
{
#if REAL_TARGET_AARCH64
  return vaddl_high_s16( a, b );
#else
  return vaddl_s16( vget_high_s16( a ), vget_high_s16( b ) );
#endif
}

static inline int32x4_t vvenc_vsubl_high_s16( const int16x8_t a, const int16x8_t b )
{
#if REAL_TARGET_AARCH64
  return vsubl_high_s16( a, b );
#else
  return vsubl_s16( vget_high_s16( a ), vget_high_s16( b ) );
#endif
}

// Applies the 8-point Hadamard butterflies within each of the four vectors row0..row3 and returns, in four lanes, half
// the sum of the absolute values of the 32 results. The butterflies need up to 18 bits, so they run on 32-bit lanes,
// after a transpose that puts the four rows in the lanes and the columns in separate vectors.
static inline int32x4_t hadamard8x4RowsHalfAbs( const int16x8_t row0, const int16x8_t row1, const int16x8_t row2,
                                                const int16x8_t row3 )
{
  // col[j] = [ row0[j] row1[j] row2[j] row3[j] | row0[j+4] row1[j+4] row2[j+4] row3[j+4] ], for j = 0..3.
  const int16x8x2_t t01  = vtrnq_s16( row0, row1 );
  const int16x8x2_t t23  = vtrnq_s16( row2, row3 );
  const int32x4x2_t c02  = vtrnq_s32( vreinterpretq_s32_s16( t01.val[0] ), vreinterpretq_s32_s16( t23.val[0] ) );
  const int32x4x2_t c13  = vtrnq_s32( vreinterpretq_s32_s16( t01.val[1] ), vreinterpretq_s32_s16( t23.val[1] ) );
  const int16x8_t   col0 = vreinterpretq_s16_s32( c02.val[0] );
  const int16x8_t   col1 = vreinterpretq_s16_s32( c13.val[0] );
  const int16x8_t   col2 = vreinterpretq_s16_s32( c02.val[1] );
  const int16x8_t   col3 = vreinterpretq_s16_s32( c13.val[1] );

  // Columns 1 apart, widened to 32 bits. The Lo results cover columns 0..3, the Hi results columns 4..7.
  const int32x4_t sum01Lo = vaddl_s16( vget_low_s16( col0 ), vget_low_s16( col1 ) );
  const int32x4_t sum01Hi = vvenc_vaddl_high_s16( col0, col1 );
  const int32x4_t dif01Lo = vsubl_s16( vget_low_s16( col0 ), vget_low_s16( col1 ) );
  const int32x4_t dif01Hi = vvenc_vsubl_high_s16( col0, col1 );
  const int32x4_t sum23Lo = vaddl_s16( vget_low_s16( col2 ), vget_low_s16( col3 ) );
  const int32x4_t sum23Hi = vvenc_vaddl_high_s16( col2, col3 );
  const int32x4_t dif23Lo = vsubl_s16( vget_low_s16( col2 ), vget_low_s16( col3 ) );
  const int32x4_t dif23Hi = vvenc_vsubl_high_s16( col2, col3 );

  // Columns 2 apart, as absolute values.
  const int32x4_t absLo0 = vabsq_s32( vaddq_s32( sum01Lo, sum23Lo ) );
  const int32x4_t absLo1 = vabdq_s32( sum01Lo, sum23Lo );
  const int32x4_t absLo2 = vabsq_s32( vaddq_s32( dif01Lo, dif23Lo ) );
  const int32x4_t absLo3 = vabdq_s32( dif01Lo, dif23Lo );
  const int32x4_t absHi0 = vabsq_s32( vaddq_s32( sum01Hi, sum23Hi ) );
  const int32x4_t absHi1 = vabdq_s32( sum01Hi, sum23Hi );
  const int32x4_t absHi2 = vabsq_s32( vaddq_s32( dif01Hi, dif23Hi ) );
  const int32x4_t absHi3 = vabdq_s32( dif01Hi, dif23Hi );

  // Columns 4 apart, the last butterfly: |x+y|+|x-y| = 2*max(|x|,|y|); the caller applies the "*2".
  const int32x4_t max01 = vaddq_s32( vmaxq_s32( absLo0, absHi0 ), vmaxq_s32( absLo1, absHi1 ) );
  const int32x4_t max23 = vaddq_s32( vmaxq_s32( absLo2, absHi2 ), vmaxq_s32( absLo3, absHi3 ) );
  return vaddq_s32( max01, max23 );
}

Distortion xCalcHAD16x16_fast_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                                    const ptrdiff_t iStrideCur )
{
  int16x8_t m1[8], m2[8];
  int32x4_t m3[8];

  for( int i = 0; i < 8; i++ )
  {
    int16x8_t r0 = vld1q_s16( piOrg );
    int16x8_t r1 = vld1q_s16( piCur );
    int16x8_t r2 = vld1q_s16( piOrg + iStrideOrg );
    int16x8_t r3 = vld1q_s16( piCur + iStrideCur );

    r0 = vaddq_s16( r0, r2 );
    r1 = vaddq_s16( r1, r3 );

    r2 = vld1q_s16( piOrg + 8 );
    r3 = vld1q_s16( piCur + 8 );

    int16x8_t r4 = vld1q_s16( piOrg + iStrideOrg + 8 );
    int16x8_t r5 = vld1q_s16( piCur + iStrideCur + 8 );

    r2 = vaddq_s16( r2, r4 );
    r3 = vaddq_s16( r3, r5 );

    r0 = pairwise_add_s16x8( r0, r2 );
    r1 = pairwise_add_s16x8( r1, r3 );

    r0 = vrshrq_n_s16( r0, 2 );
    r1 = vrshrq_n_s16( r1, 2 );

    m2[i] = vsubq_s16( r0, r1 ); // 12-bit

    piCur += iStrideCur * 2;
    piOrg += iStrideOrg * 2;
  }

  // Vertical.
  m1[0] = vaddq_s16( m2[0], m2[4] );
  m1[1] = vaddq_s16( m2[1], m2[5] );
  m1[2] = vaddq_s16( m2[2], m2[6] );
  m1[3] = vaddq_s16( m2[3], m2[7] );
  m1[4] = vsubq_s16( m2[0], m2[4] );
  m1[5] = vsubq_s16( m2[1], m2[5] );
  m1[6] = vsubq_s16( m2[2], m2[6] );
  m1[7] = vsubq_s16( m2[3], m2[7] ); // 13-bit

  m2[0] = vaddq_s16( m1[0], m1[2] );
  m2[1] = vaddq_s16( m1[1], m1[3] );
  m2[2] = vsubq_s16( m1[0], m1[2] );
  m2[3] = vsubq_s16( m1[1], m1[3] );
  m2[4] = vaddq_s16( m1[4], m1[6] );
  m2[5] = vaddq_s16( m1[5], m1[7] );
  m2[6] = vsubq_s16( m1[4], m1[6] );
  m2[7] = vsubq_s16( m1[5], m1[7] ); // 14-bit

  m1[0] = vaddq_s16( m2[0], m2[1] );
  m1[1] = vsubq_s16( m2[0], m2[1] );
  m1[2] = vaddq_s16( m2[2], m2[3] );
  m1[3] = vsubq_s16( m2[2], m2[3] );
  m1[4] = vaddq_s16( m2[4], m2[5] );
  m1[5] = vsubq_s16( m2[4], m2[5] );
  m1[6] = vaddq_s16( m2[6], m2[7] );
  m1[7] = vsubq_s16( m2[6], m2[7] ); // 15-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x8( m1[0] ) );

  // Partial transpose to do the first horizontal step.
  m2[0] = vtrnq_s16( m1[0], m1[1] ).val[0];
  m2[1] = vtrnq_s16( m1[0], m1[1] ).val[1];
  m2[2] = vtrnq_s16( m1[2], m1[3] ).val[0];
  m2[3] = vtrnq_s16( m1[2], m1[3] ).val[1];
  m2[4] = vtrnq_s16( m1[4], m1[5] ).val[0];
  m2[5] = vtrnq_s16( m1[4], m1[5] ).val[1];
  m2[6] = vtrnq_s16( m1[6], m1[7] ).val[0];
  m2[7] = vtrnq_s16( m1[6], m1[7] ).val[1];

  // First horizontal butterfly.
  m3[0] = vreinterpretq_s32_s16( vaddq_s16( m2[0], m2[1] ) );
  m3[1] = vreinterpretq_s32_s16( vsubq_s16( m2[0], m2[1] ) );
  m3[2] = vreinterpretq_s32_s16( vaddq_s16( m2[2], m2[3] ) );
  m3[3] = vreinterpretq_s32_s16( vsubq_s16( m2[2], m2[3] ) );
  m3[4] = vreinterpretq_s32_s16( vaddq_s16( m2[4], m2[5] ) );
  m3[5] = vreinterpretq_s32_s16( vsubq_s16( m2[4], m2[5] ) );
  m3[6] = vreinterpretq_s32_s16( vaddq_s16( m2[6], m2[7] ) );
  m3[7] = vreinterpretq_s32_s16( vsubq_s16( m2[6], m2[7] ) ); // 16-bit

  m1[0] = vreinterpretq_s16_s32( vzipq_s32( m3[0], m3[1] ).val[0] );
  m1[1] = vreinterpretq_s16_s32( vzipq_s32( m3[0], m3[1] ).val[1] );
  m1[2] = vreinterpretq_s16_s32( vzipq_s32( m3[2], m3[3] ).val[0] );
  m1[3] = vreinterpretq_s16_s32( vzipq_s32( m3[2], m3[3] ).val[1] );
  m1[4] = vreinterpretq_s16_s32( vzipq_s32( m3[4], m3[5] ).val[0] );
  m1[5] = vreinterpretq_s16_s32( vzipq_s32( m3[4], m3[5] ).val[1] );
  m1[6] = vreinterpretq_s16_s32( vzipq_s32( m3[6], m3[7] ).val[0] );
  m1[7] = vreinterpretq_s16_s32( vzipq_s32( m3[6], m3[7] ).val[1] );

  // Second horizontal butterfly. Its results need 17 bits, but only their absolute values are used, and these fit in
  // 16 unsigned bits: vabdq_s16 returns |x - y| exactly when read as unsigned, and |x + y| as |x - (-y)|.
  m2[0] = vabdq_s16( m1[0], vnegq_s16( m1[1] ) );
  m2[1] = vabdq_s16( m1[0], m1[1] );
  m2[2] = vabdq_s16( m1[2], vnegq_s16( m1[3] ) );
  m2[3] = vabdq_s16( m1[2], m1[3] );
  m2[4] = vabdq_s16( m1[4], vnegq_s16( m1[5] ) );
  m2[5] = vabdq_s16( m1[4], m1[5] );
  m2[6] = vabdq_s16( m1[6], vnegq_s16( m1[7] ) );
  m2[7] = vabdq_s16( m1[6], m1[7] ); // 16-bit unsigned

  const uint16x8_t r0 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[0], m2[1] ).val[0] );
  const uint16x8_t r1 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[0], m2[1] ).val[1] );
  const uint16x8_t r2 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[2], m2[3] ).val[0] );
  const uint16x8_t r3 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[2], m2[3] ).val[1] );
  const uint16x8_t r4 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[4], m2[5] ).val[0] );
  const uint16x8_t r5 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[4], m2[5] ).val[1] );
  const uint16x8_t r6 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[6], m2[7] ).val[0] );
  const uint16x8_t r7 = vreinterpretq_u16_s16( vvenc_vtrnq_s64_to_s16( m2[6], m2[7] ).val[1] );

  // The last butterfly uses |x+y|+|x-y| = 2*max(|x|,|y|); we delay the "*2".
  const uint16x8_t max0 = vmaxq_u16( r0, r1 );
  const uint16x8_t max1 = vmaxq_u16( r2, r3 );
  const uint16x8_t max2 = vmaxq_u16( r4, r5 );
  const uint16x8_t max3 = vmaxq_u16( r6, r7 );

  const uint32x4_t sum = horizontal_add_long_4d_u16x8( max0, max1, max2, max3 );

  uint32_t sad = horizontal_add_u32x4( sum );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.
  sad -= absDC;
  sad += absDC >> 2;
  sad = ( sad + 2 ) >> 2;

  return sad << 2;
}

static ALWAYS_INLINE Distortion calcHAD8x8FromDiff_neon( int16x8_t* m2 )
{
  int16x8_t m1[8];
  // Vertical Hadamard.
  m1[0] = vaddq_s16( m2[0], m2[4] );
  m1[1] = vaddq_s16( m2[1], m2[5] );
  m1[2] = vaddq_s16( m2[2], m2[6] );
  m1[3] = vaddq_s16( m2[3], m2[7] );
  m1[4] = vsubq_s16( m2[0], m2[4] );
  m1[5] = vsubq_s16( m2[1], m2[5] );
  m1[6] = vsubq_s16( m2[2], m2[6] );
  m1[7] = vsubq_s16( m2[3], m2[7] ); // 13-bit

  m2[0] = vaddq_s16( m1[0], m1[2] );
  m2[1] = vaddq_s16( m1[1], m1[3] );
  m2[2] = vsubq_s16( m1[0], m1[2] );
  m2[3] = vsubq_s16( m1[1], m1[3] );
  m2[4] = vaddq_s16( m1[4], m1[6] );
  m2[5] = vaddq_s16( m1[5], m1[7] );
  m2[6] = vsubq_s16( m1[4], m1[6] );
  m2[7] = vsubq_s16( m1[5], m1[7] ); // 14-bit

  m1[0] = vaddq_s16( m2[0], m2[1] );
  m1[1] = vsubq_s16( m2[0], m2[1] );
  m1[2] = vaddq_s16( m2[2], m2[3] );
  m1[3] = vsubq_s16( m2[2], m2[3] );
  m1[4] = vaddq_s16( m2[4], m2[5] );
  m1[5] = vsubq_s16( m2[4], m2[5] );
  m1[6] = vaddq_s16( m2[6], m2[7] );
  m1[7] = vsubq_s16( m2[6], m2[7] ); // 15-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x8( m1[0] ) );

  // Keep each vertical result's columns together within its half of the vector so the final butterfly
  // pairs land in adjacent lanes for pairwise_max_u16x8.
  const int16x8x2_t u0 = vuzpq_s16( m1[0], m1[1] );
  const int16x8x2_t u1 = vuzpq_s16( m1[2], m1[3] );
  const int16x8x2_t u2 = vuzpq_s16( m1[4], m1[5] );
  const int16x8x2_t u3 = vuzpq_s16( m1[6], m1[7] );
  m2[0] = u0.val[0];
  m2[1] = u0.val[1];
  m2[2] = u1.val[0];
  m2[3] = u1.val[1];
  m2[4] = u2.val[0];
  m2[5] = u2.val[1];
  m2[6] = u3.val[0];
  m2[7] = u3.val[1];

  // First horizontal butterfly.
  int32x4_t m3[8];
  m3[0] = vreinterpretq_s32_s16( vaddq_s16( m2[0], m2[1] ) );
  m3[1] = vreinterpretq_s32_s16( vsubq_s16( m2[0], m2[1] ) );
  m3[2] = vreinterpretq_s32_s16( vaddq_s16( m2[2], m2[3] ) );
  m3[3] = vreinterpretq_s32_s16( vsubq_s16( m2[2], m2[3] ) );
  m3[4] = vreinterpretq_s32_s16( vaddq_s16( m2[4], m2[5] ) );
  m3[5] = vreinterpretq_s32_s16( vsubq_s16( m2[4], m2[5] ) );
  m3[6] = vreinterpretq_s32_s16( vaddq_s16( m2[6], m2[7] ) );
  m3[7] = vreinterpretq_s32_s16( vsubq_s16( m2[6], m2[7] ) ); // 16-bit

  // The next butterfly combines matching column pairs across the two vectors.
  const int32x4x2_t h0 = vuzpq_s32( m3[0], m3[1] );
  const int32x4x2_t h1 = vuzpq_s32( m3[2], m3[3] );
  const int32x4x2_t h2 = vuzpq_s32( m3[4], m3[5] );
  const int32x4x2_t h3 = vuzpq_s32( m3[6], m3[7] );
  m1[0] = vreinterpretq_s16_s32( h0.val[0] );
  m1[1] = vreinterpretq_s16_s32( h0.val[1] );
  m1[2] = vreinterpretq_s16_s32( h1.val[0] );
  m1[3] = vreinterpretq_s16_s32( h1.val[1] );
  m1[4] = vreinterpretq_s16_s32( h2.val[0] );
  m1[5] = vreinterpretq_s16_s32( h2.val[1] );
  m1[6] = vreinterpretq_s16_s32( h3.val[0] );
  m1[7] = vreinterpretq_s16_s32( h3.val[1] );

  // Second horizontal butterfly. Its results need 17 bits, but only their absolute values are used, and these fit in
  // 16 unsigned bits: vabdq_s16 returns |x - y| exactly when read as unsigned, and |x + y| as |x - (-y)|.
  m2[0] = vabdq_s16( m1[0], vnegq_s16( m1[1] ) );
  m2[1] = vabdq_s16( m1[0], m1[1] );
  m2[2] = vabdq_s16( m1[2], vnegq_s16( m1[3] ) );
  m2[3] = vabdq_s16( m1[2], m1[3] );
  m2[4] = vabdq_s16( m1[4], vnegq_s16( m1[5] ) );
  m2[5] = vabdq_s16( m1[4], m1[5] );
  m2[6] = vabdq_s16( m1[6], vnegq_s16( m1[7] ) );
  m2[7] = vabdq_s16( m1[6], m1[7] ); // 16-bit unsigned

  // The last butterfly uses |x+y|+|x-y| = 2*max(|x|,|y|); we delay the "*2".
  const uint16x8_t max0 = pairwise_max_u16x8( vreinterpretq_u16_s16( m2[0] ), vreinterpretq_u16_s16( m2[1] ) );
  const uint16x8_t max1 = pairwise_max_u16x8( vreinterpretq_u16_s16( m2[2] ), vreinterpretq_u16_s16( m2[3] ) );
  const uint16x8_t max2 = pairwise_max_u16x8( vreinterpretq_u16_s16( m2[4] ), vreinterpretq_u16_s16( m2[5] ) );
  const uint16x8_t max3 = pairwise_max_u16x8( vreinterpretq_u16_s16( m2[6] ), vreinterpretq_u16_s16( m2[7] ) );

  const uint32x4_t sum = horizontal_add_long_4d_u16x8( max0, max1, max2, max3 );

  uint32_t sad = horizontal_add_u32x4( sum );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.
  sad -= absDC;
  sad += absDC >> 2;
  sad = ( sad + 2 ) >> 2;

  return sad;
}

Distortion xCalcHAD8x8_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                             const ptrdiff_t iStrideCur )
{
  int16x8_t diff[8];
  for( int row = 0; row < 8; ++row )
  {
    const int16x8_t original = vld1q_s16( piOrg + row * iStrideOrg );
    const int16x8_t current  = vld1q_s16( piCur + row * iStrideCur );
    diff[row] = vsubq_s16( original, current );
  }
  return calcHAD8x8FromDiff_neon( diff );
}

template<int width>
static inline Distortion calcSquareHADPaired_neon( const Pel* org, const Pel* cur, ptrdiff_t orgStride,
                                                   ptrdiff_t curStride )
{
  Distortion sum = 0;
  for( int y = 0; y < width; y += 8 )
  {
    for( int x = 0; x < width; x += 16 )
    {
      int16x8_t left[8];
      int16x8_t right[8];
      for( int row = 0; row < 8; ++row )
      {
        const Pel* orgRow = org + ( y + row ) * orgStride + x;
        const Pel* curRow = cur + ( y + row ) * curStride + x;
        left[row]  = vsubq_s16( vld1q_s16( orgRow ), vld1q_s16( curRow ) );
        right[row] = vsubq_s16( vld1q_s16( orgRow + 8 ), vld1q_s16( curRow + 8 ) );
      }
      // Each 8x8 tile keeps its own DC scaling and final rounding.
      sum += calcHAD8x8FromDiff_neon( left );
      sum += calcHAD8x8FromDiff_neon( right );
    }
  }
  return sum;
}

Distortion xCalcHAD16x8_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                              const ptrdiff_t iStrideCur )
{
  int16x8_t diff_s16[16];
  for( int k = 0; k < 8; k++ )
  {
    int16x8_t r0_lo = vld1q_s16( piOrg + k * iStrideOrg );
    int16x8_t r0_hi = vld1q_s16( piOrg + k * iStrideOrg + 8 );
    int16x8_t r1_lo = vld1q_s16( piCur + k * iStrideCur );
    int16x8_t r1_hi = vld1q_s16( piCur + k * iStrideCur + 8 );

    diff_s16[2 * k + 0] = vsubq_s16( r0_lo, r1_lo );
    diff_s16[2 * k + 1] = vsubq_s16( r0_hi, r1_hi ); // 12-bit
  }

  int16x8_t m1[16], m2[16];

  // Vertical.
  m2[0] = vaddq_s16( diff_s16[0], diff_s16[8] );
  m2[1] = vaddq_s16( diff_s16[1], diff_s16[9] );
  m2[2] = vaddq_s16( diff_s16[2], diff_s16[10] );
  m2[3] = vaddq_s16( diff_s16[3], diff_s16[11] );
  m2[4] = vaddq_s16( diff_s16[4], diff_s16[12] );
  m2[5] = vaddq_s16( diff_s16[5], diff_s16[13] );
  m2[6] = vaddq_s16( diff_s16[6], diff_s16[14] );
  m2[7] = vaddq_s16( diff_s16[7], diff_s16[15] );
  m2[8] = vsubq_s16( diff_s16[0], diff_s16[8] );
  m2[9] = vsubq_s16( diff_s16[1], diff_s16[9] );
  m2[10] = vsubq_s16( diff_s16[2], diff_s16[10] );
  m2[11] = vsubq_s16( diff_s16[3], diff_s16[11] );
  m2[12] = vsubq_s16( diff_s16[4], diff_s16[12] );
  m2[13] = vsubq_s16( diff_s16[5], diff_s16[13] );
  m2[14] = vsubq_s16( diff_s16[6], diff_s16[14] );
  m2[15] = vsubq_s16( diff_s16[7], diff_s16[15] ); // 13-bit

  m1[0] = vaddq_s16( m2[0], m2[4] );
  m1[1] = vaddq_s16( m2[1], m2[5] );
  m1[2] = vaddq_s16( m2[2], m2[6] );
  m1[3] = vaddq_s16( m2[3], m2[7] );
  m1[4] = vsubq_s16( m2[0], m2[4] );
  m1[5] = vsubq_s16( m2[1], m2[5] );
  m1[6] = vsubq_s16( m2[2], m2[6] );
  m1[7] = vsubq_s16( m2[3], m2[7] );
  m1[8] = vaddq_s16( m2[8], m2[12] );
  m1[9] = vaddq_s16( m2[9], m2[13] );
  m1[10] = vaddq_s16( m2[10], m2[14] );
  m1[11] = vaddq_s16( m2[11], m2[15] );
  m1[12] = vsubq_s16( m2[8], m2[12] );
  m1[13] = vsubq_s16( m2[9], m2[13] );
  m1[14] = vsubq_s16( m2[10], m2[14] );
  m1[15] = vsubq_s16( m2[11], m2[15] ); // 14-bit

  m2[0] = vaddq_s16( m1[0], m1[2] );
  m2[1] = vaddq_s16( m1[1], m1[3] );
  m2[2] = vsubq_s16( m1[0], m1[2] );
  m2[3] = vsubq_s16( m1[1], m1[3] );
  m2[4] = vaddq_s16( m1[4], m1[6] );
  m2[5] = vaddq_s16( m1[5], m1[7] );
  m2[6] = vsubq_s16( m1[4], m1[6] );
  m2[7] = vsubq_s16( m1[5], m1[7] );
  m2[8] = vaddq_s16( m1[8], m1[10] );
  m2[9] = vaddq_s16( m1[9], m1[11] );
  m2[12] = vsubq_s16( m1[8], m1[10] );
  m2[13] = vsubq_s16( m1[9], m1[11] );
  m2[10] = vaddq_s16( m1[12], m1[14] );
  m2[11] = vaddq_s16( m1[13], m1[15] );
  m2[14] = vsubq_s16( m1[12], m1[14] );
  m2[15] = vsubq_s16( m1[13], m1[15] ); // 15-bit

  // Horizontal.
  m1[0] = vaddq_s16( m2[0], m2[1] );
  m1[1] = vaddq_s16( m2[2], m2[3] );
  m1[2] = vaddq_s16( m2[4], m2[5] );
  m1[3] = vaddq_s16( m2[6], m2[7] );
  m1[4] = vaddq_s16( m2[8], m2[9] );
  m1[5] = vaddq_s16( m2[10], m2[11] );
  m1[6] = vaddq_s16( m2[12], m2[13] );
  m1[7] = vaddq_s16( m2[14], m2[15] );
  m1[8] = vsubq_s16( m2[0], m2[1] );
  m1[9] = vsubq_s16( m2[2], m2[3] );
  m1[10] = vsubq_s16( m2[4], m2[5] );
  m1[11] = vsubq_s16( m2[6], m2[7] );
  m1[12] = vsubq_s16( m2[8], m2[9] );
  m1[13] = vsubq_s16( m2[10], m2[11] );
  m1[14] = vsubq_s16( m2[12], m2[13] );
  m1[15] = vsubq_s16( m2[14], m2[15] ); // 16-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x8( m1[0] ) );

  // The remaining horizontal butterflies, within each vector, four vectors at a time.
  int32x4_t sum = hadamard8x4RowsHalfAbs( m1[0], m1[1], m1[2], m1[3] );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[4], m1[5], m1[6], m1[7] ) );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[8], m1[9], m1[10], m1[11] ) );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[12], m1[13], m1[14], m1[15] ) );

  uint32_t sad = ( uint32_t )horizontal_add_s32x4( sum );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.
  sad -= absDC;
  sad += absDC >> 2;
  sad = xScaleHAD( sad, HAD_SCALE_16x8_MULT );

  return sad;
}

Distortion xCalcHAD8x16_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                              const ptrdiff_t iStrideCur )
{
  int16x8_t diff_s16[16];
  for( int k = 0; k < 16; k++ )
  {
    int16x8_t org = vld1q_s16( piOrg );
    int16x8_t cur = vld1q_s16( piCur );

    diff_s16[k] = vsubq_s16( org, cur ); // 12-bit

    piOrg += iStrideOrg;
    piCur += iStrideCur;
  }

  int16x8_t m1[16], m2[16];

  // Vertical.
  m2[0] = vaddq_s16( diff_s16[0], diff_s16[8] );
  m2[1] = vaddq_s16( diff_s16[1], diff_s16[9] );
  m2[2] = vaddq_s16( diff_s16[2], diff_s16[10] );
  m2[3] = vaddq_s16( diff_s16[3], diff_s16[11] );
  m2[4] = vaddq_s16( diff_s16[4], diff_s16[12] );
  m2[5] = vaddq_s16( diff_s16[5], diff_s16[13] );
  m2[6] = vaddq_s16( diff_s16[6], diff_s16[14] );
  m2[7] = vaddq_s16( diff_s16[7], diff_s16[15] );
  m2[8] = vsubq_s16( diff_s16[0], diff_s16[8] );
  m2[9] = vsubq_s16( diff_s16[1], diff_s16[9] );
  m2[10] = vsubq_s16( diff_s16[2], diff_s16[10] );
  m2[11] = vsubq_s16( diff_s16[3], diff_s16[11] );
  m2[12] = vsubq_s16( diff_s16[4], diff_s16[12] );
  m2[13] = vsubq_s16( diff_s16[5], diff_s16[13] );
  m2[14] = vsubq_s16( diff_s16[6], diff_s16[14] );
  m2[15] = vsubq_s16( diff_s16[7], diff_s16[15] ); // 13-bit

  m1[0] = vaddq_s16( m2[0], m2[4] );
  m1[1] = vaddq_s16( m2[1], m2[5] );
  m1[2] = vaddq_s16( m2[2], m2[6] );
  m1[3] = vaddq_s16( m2[3], m2[7] );
  m1[4] = vsubq_s16( m2[0], m2[4] );
  m1[5] = vsubq_s16( m2[1], m2[5] );
  m1[6] = vsubq_s16( m2[2], m2[6] );
  m1[7] = vsubq_s16( m2[3], m2[7] );
  m1[8] = vaddq_s16( m2[8], m2[12] );
  m1[9] = vaddq_s16( m2[9], m2[13] );
  m1[10] = vaddq_s16( m2[10], m2[14] );
  m1[11] = vaddq_s16( m2[11], m2[15] );
  m1[12] = vsubq_s16( m2[8], m2[12] );
  m1[13] = vsubq_s16( m2[9], m2[13] );
  m1[14] = vsubq_s16( m2[10], m2[14] );
  m1[15] = vsubq_s16( m2[11], m2[15] ); // 14-bit

  m2[0] = vaddq_s16( m1[0], m1[2] );
  m2[1] = vaddq_s16( m1[1], m1[3] );
  m2[2] = vsubq_s16( m1[0], m1[2] );
  m2[3] = vsubq_s16( m1[1], m1[3] );
  m2[4] = vaddq_s16( m1[4], m1[6] );
  m2[5] = vaddq_s16( m1[5], m1[7] );
  m2[6] = vsubq_s16( m1[4], m1[6] );
  m2[7] = vsubq_s16( m1[5], m1[7] );
  m2[8] = vaddq_s16( m1[8], m1[10] );
  m2[9] = vaddq_s16( m1[9], m1[11] );
  m2[10] = vsubq_s16( m1[8], m1[10] );
  m2[11] = vsubq_s16( m1[9], m1[11] );
  m2[12] = vaddq_s16( m1[12], m1[14] );
  m2[13] = vaddq_s16( m1[13], m1[15] );
  m2[14] = vsubq_s16( m1[12], m1[14] );
  m2[15] = vsubq_s16( m1[13], m1[15] ); // 15-bit

  m1[0] = vaddq_s16( m2[0], m2[1] );
  m1[1] = vsubq_s16( m2[0], m2[1] );
  m1[2] = vaddq_s16( m2[2], m2[3] );
  m1[3] = vsubq_s16( m2[2], m2[3] );
  m1[4] = vaddq_s16( m2[4], m2[5] );
  m1[5] = vsubq_s16( m2[4], m2[5] );
  m1[6] = vaddq_s16( m2[6], m2[7] );
  m1[7] = vsubq_s16( m2[6], m2[7] );
  m1[8] = vaddq_s16( m2[8], m2[9] );
  m1[9] = vsubq_s16( m2[8], m2[9] );
  m1[10] = vaddq_s16( m2[10], m2[11] );
  m1[11] = vsubq_s16( m2[10], m2[11] );
  m1[12] = vaddq_s16( m2[12], m2[13] );
  m1[13] = vsubq_s16( m2[12], m2[13] );
  m1[14] = vaddq_s16( m2[14], m2[15] );
  m1[15] = vsubq_s16( m2[14], m2[15] ); // 16-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x8( m1[0] ) );

  // Horizontal, four vectors at a time.
  int32x4_t sum = hadamard8x4RowsHalfAbs( m1[0], m1[1], m1[2], m1[3] );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[4], m1[5], m1[6], m1[7] ) );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[8], m1[9], m1[10], m1[11] ) );
  sum = vaddq_s32( sum, hadamard8x4RowsHalfAbs( m1[12], m1[13], m1[14], m1[15] ) );

  uint32_t sad = ( uint32_t )horizontal_add_s32x4( sum );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.
  sad -= absDC;
  sad += absDC >> 2;
  sad = xScaleHAD( sad, HAD_SCALE_16x8_MULT );

  return sad;
}

Distortion xCalcHAD8x4_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                             const ptrdiff_t iStrideCur )
{
  int16x8_t diff[4];

  for( int k = 0; k < 4; k++ )
  {
    int16x8_t org = vld1q_s16( piOrg );
    int16x8_t cur = vld1q_s16( piCur );

    diff[k] = vsubq_s16( org, cur ); // 11-bit

    piOrg += iStrideOrg;
    piCur += iStrideCur;
  }

  int16x8_t m0[4], m1[4];
  int32x4_t m2[8];

  // Vertical.
  m0[0] = vaddq_s16( diff[0], diff[2] );
  m0[1] = vaddq_s16( diff[1], diff[3] );
  m0[2] = vsubq_s16( diff[0], diff[2] );
  m0[3] = vsubq_s16( diff[1], diff[3] ); // 12-bit

  m1[0] = vaddq_s16( m0[0], m0[1] );
  m1[1] = vsubq_s16( m0[0], m0[1] );
  m1[2] = vaddq_s16( m0[2], m0[3] );
  m1[3] = vsubq_s16( m0[2], m0[3] ); // 13-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x8( m1[0] ) );

  // Partial transpose to do the first horizontal step.
  m0[0] = vtrnq_s16( m1[0], m1[1] ).val[0];
  m0[1] = vtrnq_s16( m1[0], m1[1] ).val[1];
  m0[2] = vtrnq_s16( m1[2], m1[3] ).val[0];
  m0[3] = vtrnq_s16( m1[2], m1[3] ).val[1];

  // First horizontal butterfly.
  m2[0] = vreinterpretq_s32_s16( vaddq_s16( m0[0], m0[1] ) );
  m2[1] = vreinterpretq_s32_s16( vsubq_s16( m0[0], m0[1] ) );
  m2[2] = vreinterpretq_s32_s16( vaddq_s16( m0[2], m0[3] ) );
  m2[3] = vreinterpretq_s32_s16( vsubq_s16( m0[2], m0[3] ) ); // 14-bit

  m1[0] = vreinterpretq_s16_s32( vzipq_s32( m2[0], m2[1] ).val[0] );
  m1[1] = vreinterpretq_s16_s32( vzipq_s32( m2[0], m2[1] ).val[1] );
  m1[2] = vreinterpretq_s16_s32( vzipq_s32( m2[2], m2[3] ).val[0] );
  m1[3] = vreinterpretq_s16_s32( vzipq_s32( m2[2], m2[3] ).val[1] );

  m0[0] = vabsq_s16( vaddq_s16( m1[0], m1[1] ) );
  m0[1] = vabdq_s16( m1[0], m1[1] );
  m0[2] = vabsq_s16( vaddq_s16( m1[2], m1[3] ) );
  m0[3] = vabdq_s16( m1[2], m1[3] ); // 15-bit

  // The last butterfly uses |x+y|+|x-y| = 2*max(|x|,|y|); we delay the "*2".
  m1[0] = vvenc_vtrnq_s64_to_s16( m0[0], m0[1] ).val[0];
  m1[1] = vvenc_vtrnq_s64_to_s16( m0[0], m0[1] ).val[1];
  m1[2] = vvenc_vtrnq_s64_to_s16( m0[2], m0[3] ).val[0];
  m1[3] = vvenc_vtrnq_s64_to_s16( m0[2], m0[3] ).val[1];

  const uint16x8_t max0 = vreinterpretq_u16_s16( vmaxq_s16( m1[0], m1[1] ) );
  const uint16x8_t max1 = vreinterpretq_u16_s16( vmaxq_s16( m1[2], m1[3] ) );

  uint32_t sad = ( uint32_t )horizontal_add_long_u16x8( vaddq_u16( max0, max1 ) );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.
  sad -= absDC;
  sad += absDC >> 2;
  sad = xScaleHAD( sad, HAD_SCALE_8x4_MULT );

  return sad;
}

Distortion xCalcHAD4x8_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                             const ptrdiff_t iStrideCur )
{
  int16x4_t diff[8];

  for( int k = 0; k < 8; k++ )
  {
    int16x4_t org = vld1_s16( piOrg );
    int16x4_t cur = vld1_s16( piCur );

    diff[k] = vsub_s16( org, cur ); // 11-bit

    piOrg += iStrideOrg;
    piCur += iStrideCur;
  }

  int16x8_t m1[8], m2[8];
  int32x4_t m3[4];

  // Vertical.
  m1[0] = vcombine_s16( vadd_s16( diff[0], diff[1] ), vsub_s16( diff[0], diff[1] ) );
  m1[1] = vcombine_s16( vadd_s16( diff[2], diff[3] ), vsub_s16( diff[2], diff[3] ) );
  m1[2] = vcombine_s16( vadd_s16( diff[4], diff[5] ), vsub_s16( diff[4], diff[5] ) );
  m1[3] = vcombine_s16( vadd_s16( diff[6], diff[7] ), vsub_s16( diff[6], diff[7] ) ); // 12-bit

  m2[0] = vaddq_s16( m1[0], m1[1] );
  m2[1] = vsubq_s16( m1[0], m1[1] );
  m2[2] = vaddq_s16( m1[2], m1[3] );
  m2[3] = vsubq_s16( m1[2], m1[3] ); // 13-bit

  const uint32_t absDC = std::abs( horizontal_add_long_s16x4( vget_low_s16( vaddq_s16( m2[0], m2[2] ) ) ) );

  m3[0] = vreinterpretq_s32_s16( vaddq_s16( m2[0], m2[2] ) );
  m3[1] = vreinterpretq_s32_s16( vaddq_s16( m2[1], m2[3] ) );
  m3[2] = vreinterpretq_s32_s16( vsubq_s16( m2[0], m2[2] ) );
  m3[3] = vreinterpretq_s32_s16( vsubq_s16( m2[1], m2[3] ) ); // 14-bit

  // Horizontal.
  m2[0] = vreinterpretq_s16_s32( vuzpq_s32( m3[0], m3[1] ).val[0] );
  m2[1] = vreinterpretq_s16_s32( vuzpq_s32( m3[0], m3[1] ).val[1] );
  m2[2] = vreinterpretq_s16_s32( vuzpq_s32( m3[2], m3[3] ).val[0] );
  m2[3] = vreinterpretq_s16_s32( vuzpq_s32( m3[2], m3[3] ).val[1] );

  m1[0] = vabsq_s16( vaddq_s16( m2[0], m2[1] ) );
  m1[1] = vabsq_s16( vaddq_s16( m2[2], m2[3] ) );
  m1[2] = vabdq_s16( m2[0], m2[1] );
  m1[3] = vabdq_s16( m2[2], m2[3] ); // 15-bit

  m2[0] = vtrnq_s16( m1[0], m1[1] ).val[0];
  m2[1] = vtrnq_s16( m1[0], m1[1] ).val[1];
  m2[2] = vtrnq_s16( m1[2], m1[3] ).val[0];
  m2[3] = vtrnq_s16( m1[2], m1[3] ).val[1];

  const uint16x8_t max0 = vreinterpretq_u16_s16( vmaxq_s16( m2[0], m2[1] ) );
  const uint16x8_t max1 = vreinterpretq_u16_s16( vmaxq_s16( m2[2], m2[3] ) );

  uint32_t sad = ( uint32_t )horizontal_add_long_u16x8( vaddq_u16( max0, max1 ) );
  sad <<= 1; // Apply the deferred doubling from the last butterfly.

  sad -= absDC;
  sad += absDC >> 2;
  sad = xScaleHAD( sad, HAD_SCALE_8x4_MULT );

  return sad;
}

static const uint8_t k4x4PermuteTbl[] = { 6, 7, 4, 5, 22, 23, 20, 21, 14, 15, 12, 13, 30, 31, 28, 29 };

Distortion xCalcHAD4x4_neon( const Pel* piOrg, const Pel* piCur, const ptrdiff_t iStrideOrg,
                             const ptrdiff_t iStrideCur )
{
  const int16x4_t r0 = vld1_s16( piOrg + 0 * iStrideOrg );
  const int16x4_t r1 = vld1_s16( piOrg + 1 * iStrideOrg );
  const int16x4_t r2 = vld1_s16( piOrg + 2 * iStrideOrg );
  const int16x4_t r3 = vld1_s16( piOrg + 3 * iStrideOrg );

  const int16x4_t c0 = vld1_s16( piCur + 0 * iStrideCur );
  const int16x4_t c1 = vld1_s16( piCur + 1 * iStrideCur );
  const int16x4_t c2 = vld1_s16( piCur + 2 * iStrideCur );
  const int16x4_t c3 = vld1_s16( piCur + 3 * iStrideCur );

  const int16x4_t diff0 = vsub_s16( r0, c0 );
  const int16x4_t diff1 = vsub_s16( r1, c1 );
  const int16x4_t diff2 = vsub_s16( r2, c2 );
  const int16x4_t diff3 = vsub_s16( r3, c3 );

  int16x8_t m1[2], m2[2];

  // Vertical.
  m2[0] = vcombine_s16( vadd_s16( diff0, diff3 ), vadd_s16( diff1, diff2 ) ); // 11-bit
  m2[1] = vcombine_s16( vsub_s16( diff0, diff3 ), vsub_s16( diff1, diff2 ) );

  m1[0] = vvenc_vtrnq_s64_to_s16( m2[0], m2[1] ).val[0];
  m1[1] = vvenc_vtrnq_s64_to_s16( m2[0], m2[1] ).val[1];

  m2[0] = vaddq_s16( m1[0], m1[1] );
  m2[1] = vsubq_s16( m1[0], m1[1] ); // 13-bit

  const int absDC = std::abs( horizontal_add_long_s16x4( vget_low_s16( m2[0] ) ) );

  const uint8x16_t idx0 = vld1q_u8( k4x4PermuteTbl );
  uint8x16x2_t tbl;
  tbl.val[0] = vreinterpretq_u8_s16( m2[0] );
  tbl.val[1] = vreinterpretq_u8_s16( m2[1] );

  m1[0] = vreinterpretq_s16_s32( vtrnq_s32( vreinterpretq_s32_s16( m2[0] ), vreinterpretq_s32_s16( m2[1] ) ).val[0] );
  m1[1] = vreinterpretq_s16_u8( vvenc_vqtbl2q_u8( tbl, idx0 ) );

  // The last butterfly uses |x+y|+|x-y| = 2*max(|x|,|y|); we delay the "*2".
  m2[0] = vabsq_s16( vaddq_s16( m1[0], m1[1] ) );
  m2[1] = vabdq_s16( m1[0], m1[1] ); // 14-bit

  m1[0] = vtrnq_s16( m2[0], m2[1] ).val[0];
  m1[1] = vtrnq_s16( m2[0], m2[1] ).val[1];

  int16x8_t max = vmaxq_s16( m1[0], m1[1] );

  int sad = horizontal_add_long_s16x8( max );
  sad <<= 1;
  sad -= absDC;
  sad += absDC >> 2;
  sad = ( sad + 1 ) >> 1;

  return sad;
}

// With fastHad, square blocks of 32x32 and larger use the subsampled 16x16 transform, like RdCost::xGetHADs<true>.
// With stop (DF_HAD_STOP*), the sum so far is returned after a row of tiles once it exceeds
// maximumDistortionForEarlyExit, like RdCost::xGetHADs<fastHad, true>. The tiling does not change with stop, so a
// sum that does not stop equals the non-stop result.
template<bool fastHad, bool stop = false>
Distortion xGetHADs_generic_neon( const DistParam& rcDtParam )
{
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  int iRows = rcDtParam.org.height;
  const int iCols = rcDtParam.org.width;
  const ptrdiff_t iStrideCur = rcDtParam.cur.stride;
  const ptrdiff_t iStrideOrg = rcDtParam.org.stride;

  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );

  Distortion uiSum = 0;

  if( iCols > iRows && iCols % 16 == 0 && iRows % 8 == 0 )
  {
    do
    {
      for( int x = 0; x < iCols; x += 16 )
      {
        uiSum += xCalcHAD16x8_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else if( iCols < iRows && iRows % 16 == 0 && iCols % 8 == 0 )
  {
    do
    {
      for( int x = 0; x < iCols; x += 8 )
      {
        uiSum += xCalcHAD8x16_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 16 * iStrideOrg;
      piCur += 16 * iStrideCur;
      iRows -= 16;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else if( iCols > iRows && iCols % 8 == 0 && iRows % 4 == 0 )
  {
    for( int x = 0; x < iCols; x += 8 )
    {
      uiSum += xCalcHAD8x4_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
    }
  }
  else if( iCols < iRows && ( iRows % 8 ) == 0 && ( iCols % 4 ) == 0 )
  {
    do
    {
      uiSum += xCalcHAD4x8_neon( piOrg, piCur, iStrideOrg, iStrideCur );

      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else if( fastHad && iCols % 32 == 0 && iRows == iCols )
  {
    do
    {
      for( int x = 0; x < iCols; x += 16 )
      {
        uiSum += xCalcHAD16x16_fast_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 16 * iStrideOrg;
      piCur += 16 * iStrideCur;
      iRows -= 16;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else if( iCols % 8 == 0 && iRows == iCols )
  {
    do
    {
      for( int x = 0; x < iCols; x += 8 )
      {
        uiSum += xCalcHAD8x8_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else if( iRows % 4 == 0 && iCols % 4 == 0 )
  {
    do
    {
      for( int x = 0; x < iCols; x += 4 )
      {
        uiSum += xCalcHAD4x4_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 4 * iStrideOrg;
      piCur += 4 * iStrideCur;
      iRows -= 4;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }
  else
  {
    do
    {
      for( int x = 0; x < iCols; x += 2 )
      {
        uiSum += RdCost::xCalcHADs2x2( &piOrg[x], &piCur[x], ( int )iStrideOrg, ( int )iStrideCur );
      }
      piOrg += 2 * iStrideOrg;
      piCur += 2 * iStrideCur;
      iRows -= 2;
      if( stop && RdCost::xHadStops( uiSum, rcDtParam ) )
      {
        break;
      }
    } while( iRows != 0 );
  }

  return uiSum;
}

template<int width>
Distortion xGetHADs_neon( const DistParam& rcDtParam )
{
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  int iRows = rcDtParam.org.height;
  const int iCols = width;
  const ptrdiff_t iStrideCur = rcDtParam.cur.stride;
  const ptrdiff_t iStrideOrg = rcDtParam.org.stride;

  CHECKD( iRows < 2 || iRows > 128 || iCols < 2 || iCols > 128 || iRows % 2 != 0 || iCols % 2 != 0,
          "Invalid row or column count!" );
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );

  Distortion uiSum = 0;

  if( iCols > iRows && ( iCols % 16 ) == 0 && ( iRows % 8 ) == 0 )
  {
    do
    {
      for( int x = 0; x < iCols; x += 16 )
      {
        uiSum += xCalcHAD16x8_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
    } while( iRows != 0 );
  }
  else if( iCols < iRows && ( iRows % 16 ) == 0 && ( iCols % 8 ) == 0 )
  {
    do
    {
      for( int x = 0; x < iCols; x += 8 )
      {
        uiSum += xCalcHAD8x16_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 16 * iStrideOrg;
      piCur += 16 * iStrideCur;
      iRows -= 16;
    } while( iRows != 0 );
  }
  else if( iCols > iRows && ( iCols % 8 ) == 0 && ( iRows % 4 ) == 0 )
  {
    for( int x = 0; x < iCols; x += 8 )
    {
      uiSum += xCalcHAD8x4_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
    }
  }
  else if( iCols < iRows && ( iRows % 8 ) == 0 && ( iCols % 4 ) == 0 )
  {
    do
    {
      uiSum += xCalcHAD4x8_neon( piOrg, piCur, iStrideOrg, iStrideCur );

      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
    } while( iRows != 0 );
  }
  else if( ( ( iCols % 8 ) == 0 ) && ( iRows == iCols ) )
  {
    if( width == 32 || width == 64 )
    {
      return calcSquareHADPaired_neon<width>( piOrg, piCur, iStrideOrg, iStrideCur );
    }
    do
    {
      for( int x = 0; x < iCols; x += 8 )
      {
        uiSum += xCalcHAD8x8_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 8 * iStrideOrg;
      piCur += 8 * iStrideCur;
      iRows -= 8;
    } while( iRows != 0 );
  }
  else if( ( iRows % 4 == 0 ) && ( iCols % 4 == 0 ) )
  {
    do
    {
      for( int x = 0; x < iCols; x += 4 )
      {
        uiSum += xCalcHAD4x4_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 4 * iStrideOrg;
      piCur += 4 * iStrideCur;
      iRows -= 4;
    } while( iRows != 0 );
  }
  else
  {
    do
    {
      for( int x = 0; x < iCols; x += 2 )
      {
        uiSum += RdCost::xCalcHADs2x2( &piOrg[x], &piCur[x], ( int )iStrideOrg, ( int )iStrideCur );
      }
      piOrg += 2 * iStrideOrg;
      piCur += 2 * iStrideCur;
      iRows -= 2;
    } while( iRows != 0 );
  }

  return uiSum;
}

template<int width>
Distortion xGetHADs_fast_neon( const DistParam& rcDtParam )
{
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  int iRows = rcDtParam.org.height;
  int iCols = width;
  const ptrdiff_t iStrideCur = rcDtParam.cur.stride;
  const ptrdiff_t iStrideOrg = rcDtParam.org.stride;

  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );
  CHECKD( iRows < 2 || iRows > 128 || iCols < 2 || iCols > 128 || iRows % 2 != 0 || iCols % 2 != 0,
          "Invalid row or column count!" );

  Distortion uiSum = 0;
  if( ( ( iCols % 32 ) == 0 ) && ( iRows == iCols ) )
  {
    do
    {
      for( int x = 0; x < iCols; x += 16 )
      {
        uiSum += xCalcHAD16x16_fast_neon( &piOrg[x], &piCur[x], iStrideOrg, iStrideCur );
      }
      piOrg += 16 * iStrideOrg;
      piCur += 16 * iStrideCur;
      iRows -= 16;
    } while( iRows != 0 );
  }
  else
  {
    return xGetHADs_neon<width>( rcDtParam );
  }

  return uiSum;
}

// DMVR's SADs of an 8xN block at the five horizontal offsets -2 .. 2 (as xGetSADX5_16xN_neon_impl for 16 wide): cost[k]
// pairs org + k with cur - k, so the loads cover org[0 .. 11] and cur[-4 .. 7] of each row, as the SSE kernel's. Every
// other row (subShift 1): at most 8 rows of differences below 2^10 at 10 bits, so the 16-bit sums cannot overflow.
template<bool isCalCentrePos>
void xGetSADX5_8xN_neon_impl( const DistParam& rcDtParam, Distortion* cost )
{
  const Pel*      piOrg      = rcDtParam.org.buf;
  const Pel*      piCur      = rcDtParam.cur.buf - 4;
  int             height     = rcDtParam.org.height;
  constexpr int   iSubShift  = 1;
  constexpr int   iSubStep   = 1 << iSubShift;
  const ptrdiff_t iStrideCur = rcDtParam.cur.stride * iSubStep;
  const ptrdiff_t iStrideOrg = rcDtParam.org.stride * iSubStep;

  CHECKD( rcDtParam.subShift != 1, "Only SubShift = 1 is supported!" );
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );
  CHECKD( height <= 0 || height > 16, "Height must be 1 to 16!" );

  int16x8_t sum0 = vdupq_n_s16( 0 );
  int16x8_t sum1 = vdupq_n_s16( 0 );
  int16x8_t sum2 = vdupq_n_s16( 0 );
  int16x8_t sum3 = vdupq_n_s16( 0 );
  int16x8_t sum4 = vdupq_n_s16( 0 );

  do
  {
    sum0 = vabaq_s16( sum0, vld1q_s16( piOrg + 0 ), vld1q_s16( piCur + 4 ) );
    sum1 = vabaq_s16( sum1, vld1q_s16( piOrg + 1 ), vld1q_s16( piCur + 3 ) );
    if( isCalCentrePos )
    {
      sum2 = vabaq_s16( sum2, vld1q_s16( piOrg + 2 ), vld1q_s16( piCur + 2 ) );
    }
    sum3 = vabaq_s16( sum3, vld1q_s16( piOrg + 3 ), vld1q_s16( piCur + 1 ) );
    sum4 = vabaq_s16( sum4, vld1q_s16( piOrg + 4 ), vld1q_s16( piCur + 0 ) );

    piOrg += iStrideOrg;
    piCur += iStrideCur;
    height -= iSubStep;
  } while( height > 0 );

  const int32x4_t sum = horizontal_add_long_4d_s16x8( sum0, sum1, sum3, sum4 );

  cost[0] = vgetq_lane_s32( sum, 0 );
  cost[1] = vgetq_lane_s32( sum, 1 );
  if( isCalCentrePos )
  {
    cost[2] = horizontal_add_long_s16x8( sum2 );
  }
  cost[3] = vgetq_lane_s32( sum, 2 );
  cost[4] = vgetq_lane_s32( sum, 3 );
}

void xGetSADX5_8xN_neon( const DistParam& rcDtParam, Distortion* cost, bool isCalCentrePos )
{
  if( rcDtParam.bitDepth > 10 )
  {
    RdCost::xGetSAD8X5( rcDtParam, cost, isCalCentrePos );
    return;
  }

  if( isCalCentrePos )
  {
    xGetSADX5_8xN_neon_impl<true>( rcDtParam, cost );
  }
  else
  {
    xGetSADX5_8xN_neon_impl<false>( rcDtParam, cost );
  }
}

template<bool isCalCentrePos>
void xGetSADX5_16xN_neon_impl( const DistParam& rcDtParam, Distortion* cost )
{
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf - 4;
  int height = rcDtParam.org.height;
  constexpr int iSubShift = 1;
  constexpr int iSubStep = 1 << iSubShift;
  const ptrdiff_t iStrideCur = rcDtParam.cur.stride * iSubStep;
  const ptrdiff_t iStrideOrg = rcDtParam.org.stride * iSubStep;

  CHECKD( rcDtParam.subShift != 1, "Only SubShift = 1 is supported!" );
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );
  CHECKD( height <= 0, "Height cannot be <= 0!" );

  int16x8_t sum0 = vdupq_n_s16( 0 );
  int16x8_t sum1 = vdupq_n_s16( 0 );
  int16x8_t sum2 = vdupq_n_s16( 0 );
  int16x8_t sum3 = vdupq_n_s16( 0 );
  int16x8_t sum4 = vdupq_n_s16( 0 );

  do
  {
    int16x8_t org0 = vld1q_s16( piOrg + 0 );
    int16x8_t org1 = vld1q_s16( piOrg + 1 );
    int16x8_t org3 = vld1q_s16( piOrg + 3 );
    int16x8_t org4 = vld1q_s16( piOrg + 4 );

    int16x8_t org8 = vld1q_s16( piOrg + 8 );
    int16x8_t org9 = vld1q_s16( piOrg + 9 );
    int16x8_t org11 = vld1q_s16( piOrg + 11 );
    int16x8_t org12 = vld1q_s16( piOrg + 12 );

    int16x8_t cur0 = vld1q_s16( piCur + 0 );
    int16x8_t cur1 = vld1q_s16( piCur + 1 );
    int16x8_t cur3 = vld1q_s16( piCur + 3 );
    int16x8_t cur4 = vld1q_s16( piCur + 4 );

    int16x8_t cur8 = vld1q_s16( piCur + 8 );
    int16x8_t cur9 = vld1q_s16( piCur + 9 );
    int16x8_t cur11 = vld1q_s16( piCur + 11 );
    int16x8_t cur12 = vld1q_s16( piCur + 12 );

    sum0 = vabaq_s16( sum0, org0, cur4 );
    sum0 = vabaq_s16( sum0, org8, cur12 );

    sum1 = vabaq_s16( sum1, org1, cur3 );
    sum1 = vabaq_s16( sum1, org9, cur11 );

    if( isCalCentrePos )
    {
      int16x8_t org2 = vld1q_s16( piOrg + 2 );
      int16x8_t cur2 = vld1q_s16( piCur + 2 );

      int16x8_t org10 = vld1q_s16( piOrg + 10 );
      int16x8_t cur10 = vld1q_s16( piCur + 10 );

      sum2 = vabaq_s16( sum2, org2, cur2 );
      sum2 = vabaq_s16( sum2, org10, cur10 );
    }
    sum3 = vabaq_s16( sum3, org3, cur1 );
    sum3 = vabaq_s16( sum3, org11, cur9 );

    sum4 = vabaq_s16( sum4, org4, cur0 );
    sum4 = vabaq_s16( sum4, org12, cur8 );

    piOrg += iStrideOrg;
    piCur += iStrideCur;
    height -= iSubStep;
  } while( height != 0 );

  int32x4_t sum = horizontal_add_long_4d_s16x8( sum0, sum1, sum3, sum4 );

  cost[0] = vgetq_lane_s32( sum, 0 );
  cost[1] = vgetq_lane_s32( sum, 1 );
  if( isCalCentrePos )
  {
    cost[2] = horizontal_add_long_s16x8( sum2 );
  }
  cost[3] = vgetq_lane_s32( sum, 2 );
  cost[4] = vgetq_lane_s32( sum, 3 );
}

void xGetSADX5_16xN_neon( const DistParam& rcDtParam, Distortion* cost, bool isCalCentrePos )
{
  if( rcDtParam.bitDepth > 10 )
  {
    RdCost::xGetSAD16X5( rcDtParam, cost, isCalCentrePos );
    return;
  }

  if( isCalCentrePos )
  {
    xGetSADX5_16xN_neon_impl<true>( rcDtParam, cost );
  }
  else
  {
    xGetSADX5_16xN_neon_impl<false>( rcDtParam, cost );
  }
}

static inline Distortion xGetSAD_generic_neon( const DistParam& rcDtParam, const int iCols )
{
  if( iCols < 4 )
  {
    return RdCost::xGetSAD( rcDtParam );
  }

  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  int iRows = rcDtParam.org.height;
  const int iSubShift = rcDtParam.subShift;
  const int iSubStep = 1 << iSubShift;
  const int iStrideCur = rcDtParam.cur.stride * iSubStep;
  const int iStrideOrg = rcDtParam.org.stride * iSubStep;

  // These checks ensure that height_limit is well-defined and non-zero.
  // The project enforces block dimensions <= 128 and power-of-two sizes,
  // which guarantees that delayed widening is safe under the supported
  // bit-depth constraints.
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );
  CHECKD( iRows > 128 || iCols > 128, "Exceeded MAX_CU_SIZE equal to 128!" );
  CHECKD( ( iCols & ( iCols - 1 ) ) != 0, "Width can only be power of two!" );
  CHECKD( ( iRows & ( iRows - 1 ) ) != 0, "Height can only be power of two!" );

  Distortion uiSum = 0;
  if( ( iCols & 31 ) == 0 )
  {
    // Four u16 accumulators, one per 8 columns of a 32-column step. Each lane takes iCols / 32 differences per row, so
    // widening every 32 * 32 / iCols rows keeps it at 32 differences, which fit 16 bits: |org - cur| <= 2047 at up to
    // 10 bits, and 32 * 2047 < 65536. The rows are a power of two, so the chunks divide them exactly.
    uint32x4_t sum_u32_lo = vdupq_n_u32( 0 );
    uint32x4_t sum_u32_hi = vdupq_n_u32( 0 );

    int       sampled_rows = iRows / iSubStep;
    const int height_limit = std::min( 32 * 32 / iCols, sampled_rows );
    do
    {
      uint16x8_t sum_u16_0 = vdupq_n_u16( 0 );
      uint16x8_t sum_u16_1 = vdupq_n_u16( 0 );
      uint16x8_t sum_u16_2 = vdupq_n_u16( 0 );
      uint16x8_t sum_u16_3 = vdupq_n_u16( 0 );

      int row = 0;
      do
      {
        int col = 0;
        do
        {
          const int16x8_t org_0 = vld1q_s16( piOrg + col + 0 );
          const int16x8_t org_1 = vld1q_s16( piOrg + col + 8 );
          const int16x8_t org_2 = vld1q_s16( piOrg + col + 16 );
          const int16x8_t org_3 = vld1q_s16( piOrg + col + 24 );
          const int16x8_t cur_0 = vld1q_s16( piCur + col + 0 );
          const int16x8_t cur_1 = vld1q_s16( piCur + col + 8 );
          const int16x8_t cur_2 = vld1q_s16( piCur + col + 16 );
          const int16x8_t cur_3 = vld1q_s16( piCur + col + 24 );

          sum_u16_0 = vvenc_vabaq_s16( sum_u16_0, org_0, cur_0 );
          sum_u16_1 = vvenc_vabaq_s16( sum_u16_1, org_1, cur_1 );
          sum_u16_2 = vvenc_vabaq_s16( sum_u16_2, org_2, cur_2 );
          sum_u16_3 = vvenc_vabaq_s16( sum_u16_3, org_3, cur_3 );

          col += 32;
        } while( col != iCols );

        piOrg += iStrideOrg;
        piCur += iStrideCur;
      } while( ++row != height_limit );

      sum_u32_lo = vpadalq_u16( sum_u32_lo, sum_u16_0 );
      sum_u32_hi = vpadalq_u16( sum_u32_hi, sum_u16_1 );
      sum_u32_lo = vpadalq_u16( sum_u32_lo, sum_u16_2 );
      sum_u32_hi = vpadalq_u16( sum_u32_hi, sum_u16_3 );

      sampled_rows -= height_limit;
    } while( sampled_rows != 0 );

    uiSum = horizontal_add_u32x4( vaddq_u32( sum_u32_lo, sum_u32_hi ) );
  }
  else if( ( iCols & 15 ) == 0 )
  {
    uint32x4_t sum_u32_lo = vdupq_n_u32( 0 );
    uint32x4_t sum_u32_hi = vdupq_n_u32( 0 );

    int sampled_rows = iRows / iSubStep;
    // 32 guaranteed safe accumulation in u16 lanes; derived from bitDepth <= 10.
    const int height_limit = std::min( 32 * 16 / iCols, sampled_rows );
    if( height_limit > 4 )
    {
      // Partial chunk processing with height_limit for safe delayed widening.
      do
      {
        // u16 accumulators for delayed widening.
        uint16x8_t sum_u16_lo = vdupq_n_u16( 0 );
        uint16x8_t sum_u16_hi = vdupq_n_u16( 0 );

        int row = 0;
        do
        {
          int col = 0;
          do
          {
            const int16x8_t org_lo = vld1q_s16( piOrg + col + 0 );
            const int16x8_t org_hi = vld1q_s16( piOrg + col + 8 );
            const int16x8_t cur_lo = vld1q_s16( piCur + col + 0 );
            const int16x8_t cur_hi = vld1q_s16( piCur + col + 8 );

            sum_u16_lo = vvenc_vabaq_s16( sum_u16_lo, org_lo, cur_lo );
            sum_u16_hi = vvenc_vabaq_s16( sum_u16_hi, org_hi, cur_hi );

            col += 16;
          } while( col != iCols );

          piOrg += iStrideOrg;
          piCur += iStrideCur;
        } while( ++row != height_limit );

        // Delayed pairwise widen (u16 -> u32) and accumulate into 32-bit lanes.
        sum_u32_lo = vpadalq_u16( sum_u32_lo, sum_u16_lo );
        sum_u32_hi = vpadalq_u16( sum_u32_hi, sum_u16_hi );

        sampled_rows -= height_limit;
      } while( sampled_rows != 0 );
    }
    else
    {
      // Immediate widening/fallback path.
      do
      {
        int col = 0;
        do
        {
          const int16x8_t org_lo = vld1q_s16( piOrg + col + 0 );
          const int16x8_t org_hi = vld1q_s16( piOrg + col + 8 );
          const int16x8_t cur_lo = vld1q_s16( piCur + col + 0 );
          const int16x8_t cur_hi = vld1q_s16( piCur + col + 8 );

          const uint16x8_t abs_lo = vreinterpretq_u16_s16( vabdq_s16( org_lo, cur_lo ) );
          const uint16x8_t abs_hi = vreinterpretq_u16_s16( vabdq_s16( org_hi, cur_hi ) );
          sum_u32_lo = vpadalq_u16( sum_u32_lo, abs_lo );
          sum_u32_hi = vpadalq_u16( sum_u32_hi, abs_hi );

          col += 16;
        } while( col != iCols );

        piOrg += iStrideOrg;
        piCur += iStrideCur;
        iRows -= iSubStep;
      } while( iRows != 0 );
    }

    uiSum = horizontal_add_u32x4( vaddq_u32( sum_u32_lo, sum_u32_hi ) );
  }
  else if( iCols == 8 )
  {
    uint32x4_t sum_u32 = vdupq_n_u32( 0 );
    // Width is a power of two (8 here), allowing safe delayed widening
    // for (height / subStep) <= 32 without u16 overflow.
    if( iRows / iSubStep <= 32 )
    {
      uint16x8_t sum_u16 = vdupq_n_u16( 0 );
      do
      {
        const int16x8_t org = vld1q_s16( piOrg );
        const int16x8_t cur = vld1q_s16( piCur );

        const uint16x8_t abs = vreinterpretq_u16_s16( vabdq_s16( org, cur ) );
        sum_u16 = vaddq_u16( sum_u16, abs );

        piOrg += iStrideOrg;
        piCur += iStrideCur;
        iRows -= iSubStep;
      } while( iRows != 0 );

      sum_u32 = vpadalq_u16( sum_u32, sum_u16 );
    }
    else
    {
      do
      {
        const int16x8_t org = vld1q_s16( piOrg );
        const int16x8_t cur = vld1q_s16( piCur );

        const uint16x8_t abs = vreinterpretq_u16_s16( vabdq_s16( org, cur ) );
        sum_u32 = vpadalq_u16( sum_u32, abs );

        piOrg += iStrideOrg;
        piCur += iStrideCur;
        iRows -= iSubStep;
      } while( iRows != 0 );
    }

    uiSum = horizontal_add_u32x4( sum_u32 );
  }
  else
  {
    // Delayed widening is unnecessary in this path since there is no complex
    // accumulation pattern.
    CHECKD( iCols != 4, "iCols Must be equal to 4, got: " << iCols );
    uint32x4_t sum_u32 = vdupq_n_u32( 0 );
    do
    {
      const int16x4_t org = vld1_s16( piOrg );
      const int16x4_t cur = vld1_s16( piCur );

      const uint16x4_t abs = vreinterpret_u16_s16( vabd_s16( org, cur ) );
      sum_u32 = vaddw_u16( sum_u32, abs );

      piOrg += iStrideOrg;
      piCur += iStrideCur;
      iRows -= iSubStep;
    } while( iRows != 0 );

    uiSum = horizontal_add_u32x4( sum_u32 );
  }

  uiSum <<= iSubShift;
  return uiSum >> DISTORTION_PRECISION_ADJUSTMENT( rcDtParam.bitDepth );
}

// Keep the fused tile loop out of the fallback function used by rectangular blocks.
static NO_INLINE Distortion calcSquareHAD2SADs_neon( const DistParam& params, int width )
{
  const Pel* org = params.org.buf;
  const Pel* cur = params.cur.buf;
  const ptrdiff_t orgStride = params.org.stride;
  const ptrdiff_t curStride = params.cur.stride;
  Distortion had = 0;
  uint32x4_t sadSum = vdupq_n_u32( 0 );
  for( int y = 0; y < width; y += 8 )
  {
    for( int x = 0; x < width; x += 8 )
    {
      int16x8_t diff[8];
      for( int row = 0; row < 8; ++row )
      {
        const int16x8_t original = vld1q_s16( org + row * orgStride + x );
        const int16x8_t current  = vld1q_s16( cur + row * curStride + x );
        const int16x8_t residual = vsubq_s16( original, current );
        diff[row] = residual;
        sadSum    = vpadalq_u16( sadSum, vreinterpretq_u16_s16( vabsq_s16( residual ) ) );
      }
      had += calcHAD8x8FromDiff_neon( diff );
    }
    org += 8 * orgStride;
    cur += 8 * curStride;
  }
  const Distortion sad = horizontal_add_u32x4( sadSum ) >> DISTORTION_PRECISION_ADJUSTMENT( params.bitDepth );
  return std::min( had, 2 * sad );
}

Distortion xGetHAD2SADs_neon( const DistParam& rcDtParam )
{
  const unsigned width = rcDtParam.org.width;
  if( width == rcDtParam.org.height && width >= 8 && width <= MAX_CU_SIZE && ( width & ( width - 1 ) ) == 0 &&
      rcDtParam.bitDepth >= 8 && rcDtParam.bitDepth <= 10 && rcDtParam.subShift == 0 && !rcDtParam.applyWeight &&
      rcDtParam.maximumDistortionForEarlyExit == MAX_DISTORTION )
  {
    return calcSquareHAD2SADs_neon( rcDtParam, width );
  }

  Distortion distHad = xGetHADs_generic_neon<false>( rcDtParam );
  Distortion distSad = xGetSAD_generic_neon( rcDtParam, rcDtParam.org.width );

  return std::min( distHad, 2 * distSad );
}

template<int iWidth>
Distortion xGetSAD_NxN_neon( const DistParam& rcDtParam )
{
  return xGetSAD_generic_neon( rcDtParam, iWidth );
}

// DF_SSE2 with the arithmetic of xGetSSE_NxN_SIMD<2> at SSE4.1 (what Arm builds ran through SIMDe): four rows per
// vector, the differences in 16 bits, their squares summed in 32 bits (wrapping), the rows left over summed in scalar
// code, and the 32-bit sum, as an int, added to them before the shift.
static Distortion xGetSSE2_neon( const DistParam& rcDtParam )
{
  const Pel*      org       = rcDtParam.org.buf;
  const Pel*      cur       = rcDtParam.cur.buf;
  const int       rows      = rcDtParam.org.height;
  const ptrdiff_t orgStride = rcDtParam.org.stride;
  const ptrdiff_t curStride = rcDtParam.cur.stride;
  const uint32_t  shift     = DISTORTION_PRECISION_ADJUSTMENT( rcDtParam.bitDepth ) << 1;

  // the squares into 32-bit lanes, rows 0 and 1 of each four into acc0, rows 2 and 3 into acc1 (two independent
  // chains): only the sum of all lanes mod 2^32 is used, which neither this split nor _mm_madd_epi16's pairing changes
  int32x4_t acc0 = vdupq_n_s32( 0 );
  int32x4_t acc1 = vdupq_n_s32( 0 );
  int       y    = 0;
  for( ; y + 4 <= rows; y += 4, org += 4 * orgStride, cur += 4 * curStride )
  {
    const int16x8_t diff = vsubq_s16( load_s16x2x4( org, orgStride ), load_s16x2x4( cur, curStride ) );
    acc0 = vmlal_s16( acc0, vget_low_s16( diff ), vget_low_s16( diff ) );
    acc1 = vmlal_s16( acc1, vget_high_s16( diff ), vget_high_s16( diff ) );
  }
  const int32x4_t acc = vaddq_s32( acc0, acc1 );

  Distortion sum = 0;
  for( ; y < rows; y++, org += orgStride, cur += curStride )
  {
    const int diff0 = org[0] - cur[0];
    const int diff1 = org[1] - cur[1];
    sum += diff0 * diff0 + diff1 * diff1;
  }
  const int lanes = int( horizontal_add_u32x4( vreinterpretq_u32_s32( acc ) ) );
  return ( sum + lanes ) >> shift;
}

// DF_SAD2 as xGetSAD2_SIMD: the absolute differences of four rows per vector, summed over all rows (no early exit,
// like the other SIMD SADs), subShift rows apart; the rows left over in scalar code.
static Distortion xGetSAD2_neon( const DistParam& rcDtParam )
{
  CHECKD( rcDtParam.org.width != 2, "Invalid width" );
  CHECKD( rcDtParam.applyWeight, "Weighted SAD is not supported" );

  const Pel*      org       = rcDtParam.org.buf;
  const Pel*      cur       = rcDtParam.cur.buf;
  const int       subShift  = rcDtParam.subShift;
  const ptrdiff_t orgStride = rcDtParam.org.stride << subShift;
  const ptrdiff_t curStride = rcDtParam.cur.stride << subShift;
  const int       rows      = rcDtParam.org.height >> subShift;

  CHECKD( rows > 128, "Exceeded MAX_CU_SIZE equal to 128!" );
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );

  // 16-bit lanes: each takes one row's difference per four rows, at most 32 of them, below 2048 at up to 10 bits (the
  // motion search also compares 2 * org - pred, -1023 .. 2046, with predictions), and 32 * 2047 < 65536
  uint16x8_t acc = vdupq_n_u16( 0 );
  int        y   = 0;
  for( ; y + 4 <= rows; y += 4, org += 4 * orgStride, cur += 4 * curStride )
  {
    acc = vvenc_vabaq_s16( acc, load_s16x2x4( org, orgStride ), load_s16x2x4( cur, curStride ) );
  }
  Distortion sum = horizontal_add_long_u16x8( acc );
  for( ; y < rows; y++, org += orgStride, cur += curStride )
  {
    sum += abs( org[0] - cur[0] ) + abs( org[1] - cur[1] );
  }

  sum <<= subShift;
  return sum >> DISTORTION_PRECISION_ADJUSTMENT( rcDtParam.bitDepth );
}

Distortion xGetSAD_neon( const DistParam& rcDtParam )
{
  return xGetSAD_generic_neon( rcDtParam, rcDtParam.org.width );
}

static inline void xStoreFourSads_neon( const uint32x4_t* sum32, const DistParam& rcDtParam, Distortion* sads )
{
  uint32_t values[4];
  vst1q_u32( values, horizontal_add_4d_u32x4( sum32[0], sum32[1], sum32[2], sum32[3] ) );
  for( int k = 0; k < 4; k++ )
  {
    sads[k] = ( Distortion( values[k] ) << rcDtParam.subShift ) >> DISTORTION_PRECISION_ADJUSTMENT( rcDtParam.bitDepth );
  }
}

// Adds the absolute differences of the 8 original samples at org + offset against the same 8 samples of each of the
// four references to that reference's 16-bit sums.
static inline void addFourSads8_neon( const Pel* org, const Pel* const* ref, const int offset, uint16x8_t* sum16 )
{
  const int16x8_t orgChunk = vld1q_s16( org + offset );
  const int16x8_t ref0     = vld1q_s16( ref[0] + offset );
  const int16x8_t ref1     = vld1q_s16( ref[1] + offset );
  const int16x8_t ref2     = vld1q_s16( ref[2] + offset );
  const int16x8_t ref3     = vld1q_s16( ref[3] + offset );

  sum16[0] = vvenc_vabaq_s16( sum16[0], orgChunk, ref0 );
  sum16[1] = vvenc_vabaq_s16( sum16[1], orgChunk, ref1 );
  sum16[2] = vvenc_vabaq_s16( sum16[2], orgChunk, ref2 );
  sum16[3] = vvenc_vabaq_s16( sum16[3], orgChunk, ref3 );
}

// Widens the four 16-bit sums into the four 32-bit sums and clears them.
static inline void widenFourSads_neon( uint16x8_t* sum16, uint32x4_t* sum32 )
{
  sum32[0] = vpadalq_u16( sum32[0], sum16[0] );
  sum32[1] = vpadalq_u16( sum32[1], sum16[1] );
  sum32[2] = vpadalq_u16( sum32[2], sum16[2] );
  sum32[3] = vpadalq_u16( sum32[3], sum16[3] );
  sum16[0] = vdupq_n_u16( 0 );
  sum16[1] = vdupq_n_u16( 0 );
  sum16[2] = vdupq_n_u16( 0 );
  sum16[3] = vdupq_n_u16( 0 );
}

// The SADs of one original block against four reference positions, the NEON versions of xGetFourSads(8)_AVX2 (see
// RdCostX86.h). Four DF_SAD calls would load each original row four times and sum across the vector four times; here
// both happen once. Each result equals xGetSAD_generic_neon's for that position.
// An absolute difference is at most 2046 (10-bit samples, and the doubled original minus the other prediction in
// bi-prediction search), so 32 of them fit in a 16-bit lane before it is widened to 32 bits, the same bound as
// xGetSAD_generic_neon's.

// Width 8: one 16-bit sum per position, one absolute difference per lane and row: widened every 32 rows.
static void xGetFourSads8_neon( const DistParam& rcDtParam, const Pel* const* refs, Distortion* sads )
{
  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );

  const Pel* org       = rcDtParam.org.buf;
  const Pel* ref[4]    = { refs[0], refs[1], refs[2], refs[3] };
  const int  rows      = rcDtParam.org.height;
  const int  rowStep   = 1 << rcDtParam.subShift;
  const int  orgStride = rcDtParam.org.stride * rowStep;
  const int  refStride = rcDtParam.cur.stride * rowStep;

  uint32x4_t sum32[4] = { vdupq_n_u32( 0 ), vdupq_n_u32( 0 ), vdupq_n_u32( 0 ), vdupq_n_u32( 0 ) };
  uint16x8_t sum16[4] = { vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ) };
  int rowsUntilWidening = 32;
  for( int y = 0; y < rows; y += rowStep )
  {
    addFourSads8_neon( org, ref, 0, sum16 );

    org += orgStride;
    ref[0] += refStride;
    ref[1] += refStride;
    ref[2] += refStride;
    ref[3] += refStride;

    if( --rowsUntilWidening == 0 )
    {
      widenFourSads_neon( sum16, sum32 );
      rowsUntilWidening = 32;
    }
  }
  widenFourSads_neon( sum16, sum32 );
  xStoreFourSads_neon( sum32, rcDtParam, sads );
}

// Widths 16 to 128: per position one 16-bit sum takes the even 8-sample chunks of each row and one the odd ones, so
// each lane gets width / 16 absolute differences per row: widened every 32 / ( width / 16 ) rows. From width 64 on it
// stops early like the AVX2 kernel, checking every 8 rows, once all four sums are above maximumDistortionForEarlyExit:
// the callers only compare the results with that threshold.
template<int iWidth>
static void xGetFourSads_neon( const DistParam& rcDtParam, const Pel* const* refs, Distortion* sads )
{
  static_assert( iWidth >= 16 && iWidth <= 128 && ( iWidth & ( iWidth - 1 ) ) == 0, "widths 16 to 128" );
  constexpr int rowsPerWidening = 32 / ( iWidth / 16 );
  constexpr int rowsPerCheck    = 8;

  CHECKD( rcDtParam.bitDepth > 10, "Only bit-depths of up to 10 bits supported!" );

  const Pel* org       = rcDtParam.org.buf;
  const Pel* ref[4]    = { refs[0], refs[1], refs[2], refs[3] };
  const int  rows      = rcDtParam.org.height;
  const int  rowStep   = 1 << rcDtParam.subShift;
  const int  orgStride = rcDtParam.org.stride * rowStep;
  const int  refStride = rcDtParam.cur.stride * rowStep;

  uint32x4_t sum32[4]     = { vdupq_n_u32( 0 ), vdupq_n_u32( 0 ), vdupq_n_u32( 0 ), vdupq_n_u32( 0 ) };
  uint16x8_t sumEven16[4] = { vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ) };
  uint16x8_t sumOdd16[4]  = { vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ), vdupq_n_u16( 0 ) };
  int rowsUntilWidening = rowsPerWidening;
  int rowsUntilCheck    = rowsPerCheck;
  for( int y = 0; y < rows; y += rowStep )
  {
    for( int x = 0; x < iWidth; x += 16 )
    {
      addFourSads8_neon( org, ref, x, sumEven16 );
      addFourSads8_neon( org, ref, x + 8, sumOdd16 );
    }

    org += orgStride;
    ref[0] += refStride;
    ref[1] += refStride;
    ref[2] += refStride;
    ref[3] += refStride;

    if( --rowsUntilWidening == 0 )
    {
      widenFourSads_neon( sumEven16, sum32 );
      widenFourSads_neon( sumOdd16, sum32 );
      rowsUntilWidening = rowsPerWidening;
    }

    if( iWidth >= 64 && --rowsUntilCheck == 0 && y + rowStep < rows )
    {
      rowsUntilCheck = rowsPerCheck;
      xStoreFourSads_neon( sum32, rcDtParam, sads );
      if( std::min( std::min( sads[0], sads[1] ), std::min( sads[2], sads[3] ) ) > rcDtParam.maximumDistortionForEarlyExit )
      {
        return;   // all four lose whatever the remaining rows add, and the caller only compares
      }
    }
  }
  widenFourSads_neon( sumEven16, sum32 );
  widenFourSads_neon( sumOdd16, sum32 );
  xStoreFourSads_neon( sum32, rcDtParam, sads );
}

template<int Width>
static void xGetFourSadsH8_neon( const DistParam& param, const Pel* firstRef, Distortion* sads )
{
  static_assert( Width == 16 || Width == 32, "Supported SAD widths are 16 and 32" );
  // Bi-prediction differences can be 2046. Each 16-bit lane adds at most 16 * 2 of them.
  uint16x8_t sum_lo0 = vdupq_n_u16( 0 );
  uint16x8_t sum_lo1 = vdupq_n_u16( 0 );
  uint16x8_t sum_lo2 = vdupq_n_u16( 0 );
  uint16x8_t sum_lo3 = vdupq_n_u16( 0 );
  uint16x8_t sum_hi0 = vdupq_n_u16( 0 );
  uint16x8_t sum_hi1 = vdupq_n_u16( 0 );
  uint16x8_t sum_hi2 = vdupq_n_u16( 0 );
  uint16x8_t sum_hi3 = vdupq_n_u16( 0 );

  for( int y = 0; y < Width; y += 2 )
  {
    const Pel* org = param.org.buf + y * param.org.stride;
    const Pel* ref = firstRef + y * param.cur.stride;
    const int16x8_t ref0 = vld1q_s16( ref );
    const int16x8_t ref1 = vld1q_s16( ref + 8 );
    const int16x8_t ref2 = vld1q_s16( ref + 16 );
    const int16x8_t ref3 = vld1q_s16( ref + 24 );
    const int16x8_t org0 = vld1q_s16( org );
    sum_lo0 = vvenc_vabaq_s16( sum_lo0, org0, ref0 );
    sum_lo1 = vvenc_vabaq_s16( sum_lo1, org0, ref1 );
    sum_lo2 = vvenc_vabaq_s16( sum_lo2, org0, ref2 );
    sum_lo3 = vvenc_vabaq_s16( sum_lo3, org0, ref3 );
    const int16x8_t ref4 = vld1q_s16( ref + 32 );
    const int16x8_t org1 = vld1q_s16( org + 8 );
    sum_lo0 = vvenc_vabaq_s16( sum_lo0, org1, ref1 );
    sum_lo1 = vvenc_vabaq_s16( sum_lo1, org1, ref2 );
    sum_lo2 = vvenc_vabaq_s16( sum_lo2, org1, ref3 );
    sum_lo3 = vvenc_vabaq_s16( sum_lo3, org1, ref4 );

    if( Width == 32 )
    {
      const int16x8_t ref5 = vld1q_s16( ref + 40 );
      const int16x8_t org2 = vld1q_s16( org + 16 );
      sum_hi0 = vvenc_vabaq_s16( sum_hi0, org2, ref2 );
      sum_hi1 = vvenc_vabaq_s16( sum_hi1, org2, ref3 );
      sum_hi2 = vvenc_vabaq_s16( sum_hi2, org2, ref4 );
      sum_hi3 = vvenc_vabaq_s16( sum_hi3, org2, ref5 );
      const int16x8_t ref6 = vld1q_s16( ref + 48 );
      const int16x8_t org3 = vld1q_s16( org + 24 );
      sum_hi0 = vvenc_vabaq_s16( sum_hi0, org3, ref3 );
      sum_hi1 = vvenc_vabaq_s16( sum_hi1, org3, ref4 );
      sum_hi2 = vvenc_vabaq_s16( sum_hi2, org3, ref5 );
      sum_hi3 = vvenc_vabaq_s16( sum_hi3, org3, ref6 );
    }
  }

  const uint32x4_t total = Width == 32
    ? horizontal_add_4d_u32x4( vpadalq_u16( vpaddlq_u16( sum_lo0 ), sum_hi0 ),
                               vpadalq_u16( vpaddlq_u16( sum_lo1 ), sum_hi1 ),
                               vpadalq_u16( vpaddlq_u16( sum_lo2 ), sum_hi2 ),
                               vpadalq_u16( vpaddlq_u16( sum_lo3 ), sum_hi3 ) )
    : horizontal_add_long_4d_u16x8( sum_lo0, sum_lo1, sum_lo2, sum_lo3 );

  vst1q_u64( sads + 0, vshll_n_u32( vget_low_u32( total ),  1 - DISTORTION_PRECISION_ADJUSTMENT( 10 ) ) );
  vst1q_u64( sads + 2, vshll_n_u32( vget_high_u32( total ), 1 - DISTORTION_PRECISION_ADJUSTMENT( 10 ) ) );
}

template<int Width>
static void xGetFourSadsDispatch_neon( const DistParam& param, const Pel* const* refs, Distortion* sads )
{
  if( refs[1] == refs[0] + 8 && refs[2] == refs[1] + 8 && refs[3] == refs[2] + 8 &&
      param.org.height == Width && param.subShift == 1 && param.bitDepth == 10 )
  {
    xGetFourSadsH8_neon<Width>( param, refs[0], sads );
  }
  else
  {
    xGetFourSads_neon<Width>( param, refs, sads );
  }
}

static inline void calcWeightedMSE8( int16x8_t org, int16x8_t curr, int32x4_t fixedPTweight0, int32x4_t fixedPTweight1,
                                     int64x2_t* acc0, int64x2_t* acc1 )
{
  int32x4_t diff_lo = vabdl_s16( vget_low_s16( org ), vget_low_s16( curr ) );
  int32x4_t diff_hi = vabdl_s16( vget_high_s16( org ), vget_high_s16( curr ) );
  // ( a * ( b * b ) ) >> 16 rewritten as ( ( a * b ) * ( b << 15 ) ) >> 31
  int32x4_t s0 = vmulq_s32( fixedPTweight0, diff_lo );
  int32x4_t s1 = vmulq_s32( fixedPTweight1, diff_hi );
  s0 = vqrdmulhq_s32( s0, vshlq_n_s32( diff_lo, 15 ) );
  s1 = vqrdmulhq_s32( s1, vshlq_n_s32( diff_hi, 15 ) );
  *acc0 = vpadalq_s32( *acc0, s0 );
  *acc1 = vpadalq_s32( *acc1, s1 );
}

static inline void calcWeightedMSE4( int16x4_t org, int16x4_t curr, int32x4_t fixedPTweight, int64x2_t* acc )
{
  int32x4_t diff = vabdl_s16( org, curr );
  // ( a * ( b * b ) ) >> 16 rewritten as ( ( a * b ) * ( b << 15 ) ) >> 31
  int32x4_t s = vmulq_s32( fixedPTweight, diff );
  s = vqrdmulhq_s32( s, vshlq_n_s32( diff, 15 ) );
  *acc = vpadalq_s32( *acc, s );
}

template<int csx>
Distortion lumaWeightedSSE_neon( const DistParam& rcDtParam, ChromaFormat chmFmt, const uint32_t* lumaWeights )
{
  int iRows = rcDtParam.org.height;
  int iCols = rcDtParam.org.width;
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  const int iStrideCur = rcDtParam.cur.stride;
  const int iStrideOrg = rcDtParam.org.stride;
  const Pel* piOrgLuma = rcDtParam.orgLuma->buf;
  const int iStrideOrgLuma = rcDtParam.orgLuma->stride;
  const ComponentID compId = rcDtParam.compID;

  CHECK( ( iCols & ( iCols - 1 ) ) != 0, "Width can only be power of two!" );

  const size_t cShiftY = getComponentScaleY( compId, chmFmt );
  Distortion uiSum = 0;

  if( iCols % 8 == 0 )
  {
    int64x2_t acc0 = vdupq_n_s64( 0 );
    int64x2_t acc1 = vdupq_n_s64( 0 );
    do
    {
      do
      {
        int16x8_t org = vld1q_s16( piOrg );  // 14 bit
        int16x8_t curr = vld1q_s16( piCur ); // 14 bit
        const uint32_t lweights[8] = { lumaWeights[piOrgLuma[0]],        lumaWeights[piOrgLuma[1 << csx]],
                                       lumaWeights[piOrgLuma[2 << csx]], lumaWeights[piOrgLuma[3 << csx]],
                                       lumaWeights[piOrgLuma[4 << csx]], lumaWeights[piOrgLuma[5 << csx]],
                                       lumaWeights[piOrgLuma[6 << csx]], lumaWeights[piOrgLuma[7 << csx]] };
        int32x4_t fixedPTweight0 = vreinterpretq_s32_u32( vld1q_u32( lweights + 0 ) ); // 17 bit
        int32x4_t fixedPTweight1 = vreinterpretq_s32_u32( vld1q_u32( lweights + 4 ) );

        calcWeightedMSE8( org, curr, fixedPTweight0, fixedPTweight1, &acc0, &acc1 );

        piOrg += 8;
        piCur += 8;
        piOrgLuma += 8 << csx;
        iCols -= 8;
      } while( iCols != 0 );

      iCols = rcDtParam.org.width;
      piOrg += iStrideOrg - iCols;
      piCur += iStrideCur - iCols;
      piOrgLuma += ( iStrideOrgLuma << cShiftY ) - ( iCols << csx );
    } while( --iRows != 0 );

    acc0 = vaddq_s64( acc0, acc1 );
    uiSum = ( Distortion )horizontal_add_s64x2( acc0 );
  }
  else if( iCols == 4 )
  {
    int64x2_t acc = vdupq_n_s64( 0 );
    do
    {
      int16x4_t org = vld1_s16( piOrg );  // 14 bit
      int16x4_t curr = vld1_s16( piCur ); // 14 bit
      const uint32_t lweights[4] = { lumaWeights[piOrgLuma[0]], lumaWeights[piOrgLuma[1 << csx]],
                                     lumaWeights[piOrgLuma[2 << csx]], lumaWeights[piOrgLuma[3 << csx]] };
      int32x4_t fixedPTweight = vreinterpretq_s32_u32( vld1q_u32( lweights ) ); // 17 bit

      calcWeightedMSE4( org, curr, fixedPTweight, &acc );

      piOrg += iStrideOrg;
      piCur += iStrideCur;
      piOrgLuma += iStrideOrgLuma << cShiftY;
    } while( --iRows != 0 );

    uiSum = ( Distortion )horizontal_add_s64x2( acc );
  }
  else if( iCols == 2 )
  {
    CHECK( iRows % 2, "Height must be a multiple of two" );
    int64x2_t acc = vdupq_n_s64( 0 );
    do
    {
      int16_t orgData[4] = { piOrg[0], piOrg[1], piOrg[iStrideOrg], piOrg[iStrideOrg + 1] };
      int16_t currData[4] = { piCur[0], piCur[1], piCur[iStrideCur], piCur[iStrideCur + 1] };
      int16x4_t org = vld1_s16( orgData );   // 14 bit
      int16x4_t curr = vld1_s16( currData ); // 14 bit
      const uint32_t lweights[4] = { lumaWeights[piOrgLuma[0]], lumaWeights[piOrgLuma[1 << csx]],
                                     lumaWeights[piOrgLuma[iStrideOrgLuma << cShiftY]],
                                     lumaWeights[piOrgLuma[( iStrideOrgLuma << cShiftY ) + ( 1 << csx )]] };
      int32x4_t fixedPTweight = vreinterpretq_s32_u32( vld1q_u32( lweights ) ); // 17 bit

      calcWeightedMSE4( org, curr, fixedPTweight, &acc );

      piOrg += iStrideOrg << 1;
      piCur += iStrideCur << 1;
      piOrgLuma += ( iStrideOrgLuma << ( cShiftY + 1 ) );
      iRows -= 2;
    } while( iRows != 0 );

    uiSum = ( Distortion )horizontal_add_s64x2( acc );
  }
  else if( iCols == 1 )
  {
    do
    {
      const int32_t iTemp = piOrg[0] - piCur[0];
      const uint32_t lweight = lumaWeights[piOrgLuma[0]];
      uiSum += ( ( int64_t )lweight * ( iTemp * iTemp ) + ( 1 << 15 ) ) >> 16;

      piOrg += iStrideOrg;
      piCur += iStrideCur;
      piOrgLuma += iStrideOrgLuma << cShiftY;
    } while( --iRows != 0 );
  }

  return uiSum;
}

// IBC block vector bits (RdCost::getBitsMultiplePredsIBC) for a line of vectors ( x0 + i * xStep, y ), four per vector.
// The bits of a vector difference component d = a - b are 2 * floorLog2( u ) + 1 with u = d > 0 ? 2 * d : 1 - 2 * d
// (getIComponentBitsIBC), that is u = 2 * |d| + ( d <= 0 ). u >= 1, so floorLog2( u ) = 31 - clz( u ): the bits are
// 63 - 2 * clz( u ).
static inline int32x4_t bvComponentClz_neon( const int32x4_t a, const int32x4_t b, const int32x4_t absDiff )
{
  // the mask of a <= b is -1 where it holds: subtracting it adds the 1 of d <= 0
  const int32x4_t u = vsubq_s32( vaddq_s32( absDiff, absDiff ), vreinterpretq_s32_u32( vcleq_s32( a, b ) ) );
  return vclzq_s32( u );
}

// The vertical difference is the same for every vector of the line. Per predictor: its absolute value, and its bits
// plus the 63 of the horizontal component's bits, so that a vector's bits are bits[p] - 2 * clz( u ) of its horizontal
// difference.
struct BvVerticalPart_neon
{
  int32x4_t absDiff[2];
  int32x4_t bits[2];

  // the bits with the first predictor where its sum of absolute differences is smaller, else with the second, for the
  // horizontal differences x - pred0 and x - pred1
  int32x4_t selectBits( const int32x4_t x, const int32x4_t pred0, const int32x4_t pred1 ) const
  {
    const int32x4_t absH0 = vabdq_s32( x, pred0 );
    const int32x4_t absH1 = vabdq_s32( x, pred1 );
    const int32x4_t bits0 = vmlsq_n_s32( bits[0], bvComponentClz_neon( x, pred0, absH0 ), 2 );
    const int32x4_t bits1 = vmlsq_n_s32( bits[1], bvComponentClz_neon( x, pred1, absH1 ), 2 );
    return vbslq_s32( vcltq_s32( vaddq_s32( absH0, absDiff[0] ), vaddq_s32( absH1, absDiff[1] ) ), bits0, bits1 );
  }
};

// Both vertical parts, in vector and in sample precision, from the four differences { vert 0, vert 1, sample 0,
// sample 1 } in one pass, each then broadcast
static void bvVerticalParts_neon( const int32x4_t diffs, BvVerticalPart_neon& vert,
                                  BvVerticalPart_neon& vertSamplePrec )
{
  const int32x4_t absDiff = vabsq_s32( diffs );
  // 63 - 2 * clz( u ) of the vertical component, plus the horizontal component's 63
  const int32x4_t bits = vmlsq_n_s32( vdupq_n_s32( 126 ), bvComponentClz_neon( diffs, vdupq_n_s32( 0 ), absDiff ), 2 );

  vert.absDiff[0]           = vdupq_lane_s32( vget_low_s32( absDiff ), 0 );
  vert.absDiff[1]           = vdupq_lane_s32( vget_low_s32( absDiff ), 1 );
  vertSamplePrec.absDiff[0] = vdupq_lane_s32( vget_high_s32( absDiff ), 0 );
  vertSamplePrec.absDiff[1] = vdupq_lane_s32( vget_high_s32( absDiff ), 1 );
  vert.bits[0]              = vdupq_lane_s32( vget_low_s32( bits ), 0 );
  vert.bits[1]              = vdupq_lane_s32( vget_low_s32( bits ), 1 );
  vertSamplePrec.bits[0]    = vdupq_lane_s32( vget_high_s32( bits ), 0 );
  vertSamplePrec.bits[1]    = vdupq_lane_s32( vget_high_s32( bits ), 1 );
}

static void bvBitsLine_neon( const Mv* predictors, const int x0, const int xStep, const int count, const int y,
                             const bool useIMV, unsigned* bits )
{
  // with useIMV, vectors of whole samples ( x and y multiples of 4 ) may also be coded in sample precision
  const bool          samplePrecRow = useIMV && ( y & 3 ) == 0;
  const int32_t       vertDiffs[4]  = { y - predictors[0].ver, y - predictors[1].ver,
                                        ( y >> 2 ) - ( ( predictors[0].ver + 2 ) >> 2 ),
                                        ( y >> 2 ) - ( ( predictors[1].ver + 2 ) >> 2 ) };
  BvVerticalPart_neon vert, vertSamplePrec;
  bvVerticalParts_neon( vld1q_s32( vertDiffs ), vert, vertSamplePrec );
  const int32x4_t predH0       = vdupq_n_s32( predictors[0].hor );
  const int32x4_t predH1       = vdupq_n_s32( predictors[1].hor );
  const int32x4_t predH0Sample = vdupq_n_s32( ( predictors[0].hor + 2 ) >> 2 );
  const int32x4_t predH1Sample = vdupq_n_s32( ( predictors[1].hor + 2 ) >> 2 );

  static const int32_t lanes[4] = { 0, 1, 2, 3 };
  int32x4_t            xs         = vmlaq_n_s32( vdupq_n_s32( x0 ), vld1q_s32( lanes ), xStep );
  const int32x4_t      step       = vdupq_n_s32( 4 * xStep );
  // the step is a multiple of 4: x & 3 stays the same on every step and x >> 2 grows by xStep
  const uint32x4_t     wholeX     = vceqq_s32( vandq_s32( xs, vdupq_n_s32( 3 ) ), vdupq_n_s32( 0 ) );
  int32x4_t            xSample    = vshrq_n_s32( xs, 2 );
  const int32x4_t      stepSample = vdupq_n_s32( xStep );

  for( int i = 0; i < count; i += 4, xs = vaddq_s32( xs, step ), xSample = vaddq_s32( xSample, stepSample ) )
  {
    uint32x4_t result = vreinterpretq_u32_s32( vert.selectBits( xs, predH0, predH1 ) );
    if( samplePrecRow )
    {
      const uint32x4_t sampleBits =
        vreinterpretq_u32_s32( vertSamplePrec.selectBits( xSample, predH0Sample, predH1Sample ) );
      result = vbslq_u32( wholeX, vminq_u32( result, sampleBits ), result );
    }

    if( i + 4 <= count )
    {
      vst1q_u32( &bits[i], result );
    }
    else
    {
      unsigned last[4];
      vst1q_u32( last, result );
      for( int k = 0; k < count - i; k++ )
      {
        bits[i + k] = last[k];
      }
    }
  }
}

Distortion fixWeightedSSE_neon( const DistParam& rcDtParam, uint32_t fixedPTweight )
{
  int iRows = rcDtParam.org.height;
  int iCols = rcDtParam.org.width;
  const Pel* piOrg = rcDtParam.org.buf;
  const Pel* piCur = rcDtParam.cur.buf;
  const int iStrideCur = rcDtParam.cur.stride;
  const int iStrideOrg = rcDtParam.org.stride;
  Distortion uiSum = 0;

  CHECK( ( iCols & ( iCols - 1 ) ) != 0, "Width can only be power of two!" );

  if( iCols % 8 == 0 )
  {
    int64x2_t acc0 = vdupq_n_s64( 0 );
    int64x2_t acc1 = vdupq_n_s64( 0 );
    int32x4_t fxpWeight = vdupq_n_s32( fixedPTweight ); // 17 bit
    do
    {
      do
      {
        int16x8_t org = vld1q_s16( piOrg );  // 14 bit
        int16x8_t curr = vld1q_s16( piCur ); // 14 bit

        calcWeightedMSE8( org, curr, fxpWeight, fxpWeight, &acc0, &acc1 );

        piOrg += 8;
        piCur += 8;
        iCols -= 8;
      } while( iCols != 0 );

      iCols = rcDtParam.org.width;
      piOrg += iStrideOrg - iCols;
      piCur += iStrideCur - iCols;
    } while( --iRows != 0 );

    acc0 = vaddq_s64( acc0, acc1 );
    uiSum = ( Distortion )horizontal_add_s64x2( acc0 );
  }
  else if( iCols == 4 )
  {
    int64x2_t acc = vdupq_n_s64( 0 );
    int32x4_t fxpWeight = vdupq_n_s32( fixedPTweight ); // 17 bit
    do
    {
      int16x4_t org = vld1_s16( piOrg );  // 14 bit
      int16x4_t curr = vld1_s16( piCur ); // 14 bit

      calcWeightedMSE4( org, curr, fxpWeight, &acc );

      piOrg += iStrideOrg;
      piCur += iStrideCur;
    } while( --iRows != 0 );

    uiSum = ( Distortion )horizontal_add_s64x2( acc );
  }
  else if( iCols == 2 )
  {
    CHECK( iRows % 2, "Height must be a multiple of two" );
    int64x2_t acc = vdupq_n_s64( 0 );
    int32x4_t fxpWeight = vdupq_n_s32( fixedPTweight ); // 17 bit
    do
    {
      int16_t orgData[4] = { piOrg[0], piOrg[1], piOrg[iStrideOrg], piOrg[iStrideOrg + 1] };
      int16_t currData[4] = { piCur[0], piCur[1], piCur[iStrideCur], piCur[iStrideCur + 1] };
      int16x4_t org = vld1_s16( orgData );   // 14 bit
      int16x4_t curr = vld1_s16( currData ); // 14 bit

      calcWeightedMSE4( org, curr, fxpWeight, &acc );

      piOrg += iStrideOrg << 1;
      piCur += iStrideCur << 1;
      iRows -= 2;
    } while( iRows != 0 );

    uiSum = ( Distortion )horizontal_add_s64x2( acc );
  }
  else if( iCols == 1 )
  {
    do
    {
      const int32_t iTemp = piOrg[0] - piCur[0];
      uiSum += ( ( int64_t )fixedPTweight * ( iTemp * iTemp ) + ( 1 << 15 ) ) >> 16;

      piOrg += iStrideOrg;
      piCur += iStrideCur;
    } while( --iRows != 0 );
  }

  return uiSum;
}

// The squared differences of one vector of 8: the products of its low half into lo, of its high half into hi.
static inline void sseAccumulate8_neon( const Pel* org, const Pel* cur, int32x4_t& lo, int32x4_t& hi )
{
  const int16x8_t o    = vld1q_s16( org );
  const int16x8_t c    = vld1q_s16( cur );
  const int16x8_t diff = vsubq_s16( o, c );
  lo = vmlal_s16( lo, vget_low_s16( diff ), vget_low_s16( diff ) );
  hi = vmlal_s16( hi, vget_high_s16( diff ), vget_high_s16( diff ) );
}

// DF_SSE4 .. DF_SSE128 with the arithmetic of xGetSSE_NxN_SIMD at SSE4.1 (what Arm builds ran through SIMDe): the
// difference in 16 bits, then for W >= 8 four 32-bit lanes that wrap, lane k the sum of the pairs of squares of
// columns 8 c + 2 k and 8 c + 2 k + 1, added as unsigned 64-bit values; for W = 4 one 32-bit sum, returned as an int.
// The squares go into up to 8 independent accumulators (the multiply-add chains are latency bound); since addition mod
// 2^32 does not depend on the order, adding them at the end gives each SIMDe lane, so the result is the same for any
// input.
template<int iWidth>
Distortion xGetSSE_NxN_neon( const DistParam& rcDtParam )
{
  const Pel*     org       = rcDtParam.org.buf;
  const Pel*     cur       = rcDtParam.cur.buf;
  const int      rows      = rcDtParam.org.height;
  const int      orgStride = rcDtParam.org.stride;
  const int      curStride = rcDtParam.cur.stride;
  const uint32_t shift     = DISTORTION_PRECISION_ADJUSTMENT( rcDtParam.bitDepth ) << 1;

  if( iWidth == 4 )
  {
    // two rows per vector
    int32x4_t acc0 = vdupq_n_s32( 0 );
    int32x4_t acc1 = vdupq_n_s32( 0 );
    int       y    = 0;
    for( ; y + 2 <= rows; y += 2, org += 2 * orgStride, cur += 2 * curStride )
    {
      const int16x4_t o0   = vld1_s16( org );
      const int16x4_t o1   = vld1_s16( org + orgStride );
      const int16x4_t c0   = vld1_s16( cur );
      const int16x4_t c1   = vld1_s16( cur + curStride );
      const int16x8_t diff = vsubq_s16( vcombine_s16( o0, o1 ), vcombine_s16( c0, c1 ) );
      acc0 = vmlal_s16( acc0, vget_low_s16( diff ), vget_low_s16( diff ) );
      acc1 = vmlal_s16( acc1, vget_high_s16( diff ), vget_high_s16( diff ) );
    }
    if( y < rows )
    {
      const int16x4_t o    = vld1_s16( org );
      const int16x4_t c    = vld1_s16( cur );
      const int16x4_t diff = vsub_s16( o, c );
      acc0 = vmlal_s16( acc0, diff, diff );
    }
    const int sum = int( horizontal_add_u32x4( vreinterpretq_u32_s32( vaddq_s32( acc0, acc1 ) ) ) );
    return Distortion( sum >> shift );
  }

  int32x4_t lo[4], hi[4];
  for( int k = 0; k < 4; k++ )
  {
    lo[k] = vdupq_n_s32( 0 );
    hi[k] = vdupq_n_s32( 0 );
  }

  if( iWidth == 8 || iWidth == 16 )
  {
    // two rows per step: 4 (W 8) or 8 (W 16) chains
    int y = 0;
    for( ; y + 2 <= rows; y += 2, org += 2 * orgStride, cur += 2 * curStride )
    {
      sseAccumulate8_neon( org, cur, lo[0], hi[0] );
      sseAccumulate8_neon( org + orgStride, cur + curStride, lo[1], hi[1] );
      if( iWidth == 16 )
      {
        sseAccumulate8_neon( org + 8, cur + 8, lo[2], hi[2] );
        sseAccumulate8_neon( org + orgStride + 8, cur + curStride + 8, lo[3], hi[3] );
      }
    }
    if( y < rows )
    {
      sseAccumulate8_neon( org, cur, lo[0], hi[0] );
      if( iWidth == 16 )
      {
        sseAccumulate8_neon( org + 8, cur + 8, lo[2], hi[2] );
      }
    }
  }
  else
  {
    // one row per step, the vectors of 8 in turn on 4 pairs of chains
    for( int y = 0; y < rows; y++, org += orgStride, cur += curStride )
    {
      for( int x = 0; x < iWidth; x += 32 )
      {
        sseAccumulate8_neon( org + x + 0, cur + x + 0, lo[0], hi[0] );
        sseAccumulate8_neon( org + x + 8, cur + x + 8, lo[1], hi[1] );
        sseAccumulate8_neon( org + x + 16, cur + x + 16, lo[2], hi[2] );
        sseAccumulate8_neon( org + x + 24, cur + x + 24, lo[3], hi[3] );
      }
    }
  }

  const int32x4_t loSum = vaddq_s32( vaddq_s32( lo[0], lo[1] ), vaddq_s32( lo[2], lo[3] ) );
  const int32x4_t hiSum = vaddq_s32( vaddq_s32( hi[0], hi[1] ), vaddq_s32( hi[2], hi[3] ) );
  // the SIMDe lanes (each wraps on its own): 0 and 1 from the low halves, 2 and 3 from the high halves
  const int32x4_t lanes = pairwise_add_s32x4( loSum, hiSum );
  return Distortion( horizontal_add_long_u32x4( vreinterpretq_u32_s32( lanes ) ) ) >> shift;
}

// ---------------------------------------------------------------------------------------------------------------------
// The tunes' AC bias (RdCost::m_acEnergyGap, m_acTileEnergies): the AC energies of 8x8 and 4x4 tiles, as acEnergy8x8
// and acEnergy4x4 in RdCost.cpp.
// The 8x8 transform has no rounding, so its passes may run in either order. The 4x4 transform halves the first stage of
// each pass, rounding down (vhadd / vhsub, as the C code's >> 1), so its vertical pass comes first, as in the C code.
// The last stage of either is never computed: | a + b | + | a - b | = 2 max( | a |, | b | ).
// Ranges: the source, and a reconstruction given without a residual (a prediction or a clipped reconstruction), are
// 10-bit samples in [0, 1023]: five stages of an 8x8 tile stay within 32 x 1023, in 16 bits. A reconstruction plus a
// residual is not clipped, and the residual may use the whole 16-bit range, so it runs on 32-bit values.
// ---------------------------------------------------------------------------------------------------------------------

// the first two butterfly stages between eight vectors (k and k + 4, then k and k + 2), the sums at the lower index
static inline void butterflyStages12_s16( const int16x8_t* v, int16x8_t* b )
{
  const int16x8_t a0 = vaddq_s16( v[0], v[4] );
  const int16x8_t a1 = vaddq_s16( v[1], v[5] );
  const int16x8_t a2 = vaddq_s16( v[2], v[6] );
  const int16x8_t a3 = vaddq_s16( v[3], v[7] );
  const int16x8_t a4 = vsubq_s16( v[0], v[4] );
  const int16x8_t a5 = vsubq_s16( v[1], v[5] );
  const int16x8_t a6 = vsubq_s16( v[2], v[6] );
  const int16x8_t a7 = vsubq_s16( v[3], v[7] );

  b[0] = vaddq_s16( a0, a2 );
  b[1] = vaddq_s16( a1, a3 );
  b[2] = vsubq_s16( a0, a2 );
  b[3] = vsubq_s16( a1, a3 );
  b[4] = vaddq_s16( a4, a6 );
  b[5] = vaddq_s16( a5, a7 );
  b[6] = vsubq_s16( a4, a6 );
  b[7] = vsubq_s16( a5, a7 );
}

// the three butterfly stages between eight vectors (k and k + 4, k and k + 2, k and k + 1), in place
static inline void butterflies8_s32( int32x4_t* v )
{
  const int32x4_t a0 = vaddq_s32( v[0], v[4] );
  const int32x4_t a1 = vaddq_s32( v[1], v[5] );
  const int32x4_t a2 = vaddq_s32( v[2], v[6] );
  const int32x4_t a3 = vaddq_s32( v[3], v[7] );
  const int32x4_t a4 = vsubq_s32( v[0], v[4] );
  const int32x4_t a5 = vsubq_s32( v[1], v[5] );
  const int32x4_t a6 = vsubq_s32( v[2], v[6] );
  const int32x4_t a7 = vsubq_s32( v[3], v[7] );

  const int32x4_t b0 = vaddq_s32( a0, a2 );
  const int32x4_t b1 = vaddq_s32( a1, a3 );
  const int32x4_t b2 = vsubq_s32( a0, a2 );
  const int32x4_t b3 = vsubq_s32( a1, a3 );
  const int32x4_t b4 = vaddq_s32( a4, a6 );
  const int32x4_t b5 = vaddq_s32( a5, a7 );
  const int32x4_t b6 = vsubq_s32( a4, a6 );
  const int32x4_t b7 = vsubq_s32( a5, a7 );

  v[0] = vaddq_s32( b0, b1 );
  v[1] = vsubq_s32( b0, b1 );
  v[2] = vaddq_s32( b2, b3 );
  v[3] = vsubq_s32( b2, b3 );
  v[4] = vaddq_s32( b4, b5 );
  v[5] = vsubq_s32( b4, b5 );
  v[6] = vaddq_s32( b6, b7 );
  v[7] = vsubq_s32( b6, b7 );
}

// the AC energy (acEnergy8x8) of an 8x8 tile of 10-bit samples, on 16-bit values
static inline int acEnergy8x8Samples_neon( const Pel* src, const ptrdiff_t stride )
{
  int16x8_t r[8];
  for( int y = 0; y < 8; y++ )
  {
    r[y] = vld1q_s16( src + y * stride );
  }

  // the vertical pass: afterwards r[0] holds the column sums
  int16x8_t b[8];
  butterflyStages12_s16( r, b );
  r[0] = vaddq_s16( b[0], b[1] );
  r[1] = vsubq_s16( b[0], b[1] );
  r[2] = vaddq_s16( b[2], b[3] );
  r[3] = vsubq_s16( b[2], b[3] );
  r[4] = vaddq_s16( b[4], b[5] );
  r[5] = vsubq_s16( b[4], b[5] );
  r[6] = vaddq_s16( b[6], b[7] );
  r[7] = vsubq_s16( b[6], b[7] );
  const int dc = horizontal_add_long_s16x8( r[0] );

  // the horizontal pass on the columns, one per vector: columns c and c + 4, c and c + 2, then the last stage, columns
  // c and c + 1, as the max of their magnitudes (within 32 x 1023)
  transpose_8x8_s16( r );
  butterflyStages12_s16( r, b );
  const int16x8_t max01 = vmaxq_s16( vabsq_s16( b[0] ), vabsq_s16( b[1] ) );
  const int16x8_t max23 = vmaxq_s16( vabsq_s16( b[2] ), vabsq_s16( b[3] ) );
  const int16x8_t max45 = vmaxq_s16( vabsq_s16( b[4] ), vabsq_s16( b[5] ) );
  const int16x8_t max67 = vmaxq_s16( vabsq_s16( b[6] ), vabsq_s16( b[7] ) );
  // two maxima (each at most 32 x 1023) add up within 16 unsigned bits
  const uint16x8_t sum0123 = vaddq_u16( vreinterpretq_u16_s16( max01 ), vreinterpretq_u16_s16( max23 ) );
  const uint16x8_t sum4567 = vaddq_u16( vreinterpretq_u16_s16( max45 ), vreinterpretq_u16_s16( max67 ) );
  const uint32x4_t acc     = vpadalq_u16( vpaddlq_u16( sum0123 ), sum4567 );

  const int satd = 2 * int( horizontal_add_u32x4( acc ) );
  return ( ( satd + 2 ) >> 2 ) - ( ( dc + 2 ) >> 2 );
}

// the max of the magnitudes of each pair of a row's last-stage inputs, for the row of an 8x8 tile in lo (columns 0-3)
// and hi (columns 4-7) after the vertical pass: columns c and c + 4 are the two vectors, columns c and c + 2 the
// 64-bit halves, and columns c and c + 1, neighbours, the pairs of the last stage
static inline int32x4_t rowMaxAbs8_s32( const int32x4_t lo, const int32x4_t hi )
{
  const int32x4_t sums  = vaddq_s32( lo, hi );
  const int32x4_t difs  = vsubq_s32( lo, hi );
  const int32x4_t evens = vcombine_s32( vget_low_s32( sums ), vget_low_s32( difs ) );
  const int32x4_t odds  = vcombine_s32( vget_high_s32( sums ), vget_high_s32( difs ) );
  const int32x4_t x     = vaddq_s32( evens, odds );
  const int32x4_t z     = vsubq_s32( evens, odds );
  return pairwise_max_s32x4( vabsq_s32( x ), vabsq_s32( z ) );
}

// the AC energy (acEnergy8x8) of the 8x8 tile a + b, b an unclipped residual, on 32-bit values
static inline int acEnergy8x8WithResi_neon( const Pel* a, const ptrdiff_t aStride, const Pel* b, const ptrdiff_t bStride )
{
  int32x4_t lo[8], hi[8];
  for( int y = 0; y < 8; y++ )
  {
    const int16x8_t rowA = vld1q_s16( a + y * aStride );
    const int16x8_t rowB = vld1q_s16( b + y * bStride );
    lo[y] = vaddl_s16( vget_low_s16( rowA ), vget_low_s16( rowB ) );
    hi[y] = vvenc_vaddl_high_s16( rowA, rowB );
  }

  // the vertical pass: afterwards lo[0] and hi[0] hold the column sums
  butterflies8_s32( lo );
  butterflies8_s32( hi );
  const int dc = horizontal_add_s32x4( vaddq_s32( lo[0], hi[0] ) );

  int32x4_t acc0 = rowMaxAbs8_s32( lo[0], hi[0] );
  int32x4_t acc1 = rowMaxAbs8_s32( lo[1], hi[1] );
  acc0 = vaddq_s32( acc0, rowMaxAbs8_s32( lo[2], hi[2] ) );
  acc1 = vaddq_s32( acc1, rowMaxAbs8_s32( lo[3], hi[3] ) );
  acc0 = vaddq_s32( acc0, rowMaxAbs8_s32( lo[4], hi[4] ) );
  acc1 = vaddq_s32( acc1, rowMaxAbs8_s32( lo[5], hi[5] ) );
  acc0 = vaddq_s32( acc0, rowMaxAbs8_s32( lo[6], hi[6] ) );
  acc1 = vaddq_s32( acc1, rowMaxAbs8_s32( lo[7], hi[7] ) );

  const int satd = 2 * horizontal_add_s32x4( vaddq_s32( acc0, acc1 ) );
  return ( ( satd + 2 ) >> 2 ) - ( ( dc + 2 ) >> 2 );
}

// the AC energy (acEnergy4x4) of a 4x4 tile of 10-bit samples, on 16-bit values
static inline int acEnergy4x4Samples_neon( const Pel* src, const ptrdiff_t stride )
{
  const int16x4_t row0 = vld1_s16( src );
  const int16x4_t row1 = vld1_s16( src + stride );
  const int16x4_t row2 = vld1_s16( src + 2 * stride );
  const int16x4_t row3 = vld1_s16( src + 3 * stride );

  // the vertical pass: rows 0 and 1, 2 and 3, halved; then rows 0 and 2, 1 and 3, into v0 = coefficient rows 0 and 1,
  // v1 = coefficient rows 2 and 3
  const int16x8_t rows02 = vcombine_s16( row0, row2 );
  const int16x8_t rows13 = vcombine_s16( row1, row3 );
  const int16x8_t h02    = vhaddq_s16( rows02, rows13 );
  const int16x8_t h13    = vhsubq_s16( rows02, rows13 );
  const int16x8_t h01    = vcombine_s16( vget_low_s16( h02 ), vget_low_s16( h13 ) );
  const int16x8_t h23    = vcombine_s16( vget_high_s16( h02 ), vget_high_s16( h13 ) );
  const int16x8_t v0     = vaddq_s16( h01, h23 );
  const int16x8_t v1     = vsubq_s16( h01, h23 );

  // the horizontal pass within each coefficient row: columns 0 and 1, 2 and 3 (the even and odd lanes), halved, giving
  // per row the first-stage outputs b0 b2 in g02 and b1 b3 in g13; then the last stage, b0 with b2 and b1 with b3, as
  // the max of the magnitudes of the neighbouring lanes
  const int16x8x2_t evenOdd = vuzpq_s16( v0, v1 );
  const int16x8_t   g02     = vhaddq_s16( evenOdd.val[0], evenOdd.val[1] );
  const int16x8_t   g13     = vhsubq_s16( evenOdd.val[0], evenOdd.val[1] );
  const int16x8_t   maxs    = pairwise_max_s16x8( vabsq_s16( g02 ), vabsq_s16( g13 ) );
  const int         satd    = 2 * horizontal_add_long_s16x8( maxs );
  // the DC: the last stage's b0 + b2 of coefficient row 0
  const int         dc      = vgetq_lane_s16( g02, 0 ) + vgetq_lane_s16( g02, 1 );
  return ( satd << 1 ) - dc;
}

// the AC energy (acEnergy4x4) of the 4x4 tile a + b, b an unclipped residual, on 32-bit values
static inline int acEnergy4x4WithResi_neon( const Pel* a, const ptrdiff_t aStride, const Pel* b, const ptrdiff_t bStride )
{
  int16x8_t ra[2];
  int16x8_t rb[2];
  load_s16x4x4( a, aStride, ra );
  load_s16x4x4( b, bStride, rb );
  const int32x4_t row0 = vaddl_s16( vget_low_s16( ra[0] ), vget_low_s16( rb[0] ) );
  const int32x4_t row1 = vvenc_vaddl_high_s16( ra[0], rb[0] );
  const int32x4_t row2 = vaddl_s16( vget_low_s16( ra[1] ), vget_low_s16( rb[1] ) );
  const int32x4_t row3 = vvenc_vaddl_high_s16( ra[1], rb[1] );

  // the vertical pass: rows 0 and 1, 2 and 3, halved; then rows 0 and 2, 1 and 3
  const int32x4_t h0 = vhaddq_s32( row0, row1 );
  const int32x4_t h1 = vhsubq_s32( row0, row1 );
  const int32x4_t h2 = vhaddq_s32( row2, row3 );
  const int32x4_t h3 = vhsubq_s32( row2, row3 );
  const int32x4_t c0 = vaddq_s32( h0, h2 );
  const int32x4_t c1 = vaddq_s32( h1, h3 );
  const int32x4_t c2 = vsubq_s32( h0, h2 );
  const int32x4_t c3 = vsubq_s32( h1, h3 );

  // the horizontal pass within each row, as in acEnergy4x4Samples_neon: the even and odd lanes of two rows, halved
  // sums and differences, then the max of the magnitudes of neighbouring lanes
  const int32x4x2_t evenOdd01 = vuzpq_s32( c0, c1 );
  const int32x4x2_t evenOdd23 = vuzpq_s32( c2, c3 );
  const int32x4_t   g02Rows01 = vhaddq_s32( evenOdd01.val[0], evenOdd01.val[1] );
  const int32x4_t   g13Rows01 = vhsubq_s32( evenOdd01.val[0], evenOdd01.val[1] );
  const int32x4_t   g02Rows23 = vhaddq_s32( evenOdd23.val[0], evenOdd23.val[1] );
  const int32x4_t   g13Rows23 = vhsubq_s32( evenOdd23.val[0], evenOdd23.val[1] );
  const int32x4_t   maxRows01 = pairwise_max_s32x4( vabsq_s32( g02Rows01 ), vabsq_s32( g13Rows01 ) );
  const int32x4_t   maxRows23 = pairwise_max_s32x4( vabsq_s32( g02Rows23 ), vabsq_s32( g13Rows23 ) );
  const int         satd      = 2 * horizontal_add_s32x4( vaddq_s32( maxRows01, maxRows23 ) );
  const int         dc        = vgetq_lane_s32( g02Rows01, 0 ) + vgetq_lane_s32( g02Rows01, 1 );
  return ( satd << 1 ) - dc;
}

template<int N, bool withResi>
static int64_t acEnergyGapTiles_neon( const int32_t* orgEnergies, const ptrdiff_t orgEnergyStride, const int orgEnergyStep,
                                      const Pel* rec, const ptrdiff_t recStride, const Pel* resi, const ptrdiff_t resiStride,
                                      const int width, const int height )
{
  int64_t energyGap = 0;
  for( int y = 0; y + N <= height; y += N, orgEnergies += orgEnergyStride )
  {
    for( int x = 0, i = 0; x + N <= width; x += N, i += orgEnergyStep )
    {
      const Pel* tile = rec + y * recStride + x;
      int        recEnergy;
      if( withResi )
      {
        const Pel* tileResi = resi + y * resiStride + x;
        recEnergy = N == 8 ? acEnergy8x8WithResi_neon( tile, recStride, tileResi, resiStride )
                           : acEnergy4x4WithResi_neon( tile, recStride, tileResi, resiStride );
      }
      else
      {
        recEnergy = N == 8 ? acEnergy8x8Samples_neon( tile, recStride ) : acEnergy4x4Samples_neon( tile, recStride );
      }
      energyGap += std::abs( orgEnergies[i] - recEnergy );
    }
  }
  return energyGap;
}

static int64_t acEnergyGap_neon( const int32_t* orgEnergies, ptrdiff_t orgEnergyStride, int orgEnergyStep, const Pel* rec,
                                 ptrdiff_t recStride, const Pel* resi, ptrdiff_t resiStride, int width, int height )
{
  const bool tile8    = width >= 8 && height >= 8;
  const auto gapTiles = tile8 ? ( resi ? acEnergyGapTiles_neon<8, true> : acEnergyGapTiles_neon<8, false> )
                              : ( resi ? acEnergyGapTiles_neon<4, true> : acEnergyGapTiles_neon<4, false> );
  return gapTiles( orgEnergies, orgEnergyStride, orgEnergyStep, rec, recStride, resi, resiStride, width, height );
}

static void acTileEnergies_neon( const Pel* src, ptrdiff_t stride, int tile, int step, int numTiles, int32_t* energies )
{
  if( tile == 8 )
  {
    for( int i = 0; i < numTiles; i++ )
    {
      energies[i] = acEnergy8x8Samples_neon( src + i * step, stride );
    }
  }
  else
  {
    for( int i = 0; i < numTiles; i++ )
    {
      energies[i] = acEnergy4x4Samples_neon( src + i * step, stride );
    }
  }
}

template<>
void RdCost::_initRdCostARM<NEON>()
{
  m_afpDistortFuncX5[0] = xGetSADX5_8xN_neon;
  m_afpDistortFuncX5[1] = xGetSADX5_16xN_neon;

  m_afpDistortFunc[0][DF_HAD_2SAD ] = xGetHAD2SADs_neon;
  m_bvBitsLineIBC = bvBitsLine_neon;

  m_afpDistortFunc[0][DF_HAD] = xGetHADs_generic_neon<false>;
  m_afpDistortFunc[0][DF_HAD2] = xGetHADs_neon<2>;
  m_afpDistortFunc[0][DF_HAD4] = xGetHADs_neon<4>;
  m_afpDistortFunc[0][DF_HAD8] = xGetHADs_neon<8>;
  m_afpDistortFunc[0][DF_HAD16] = xGetHADs_neon<16>;
  m_afpDistortFunc[0][DF_HAD32] = xGetHADs_neon<32>;
  m_afpDistortFunc[0][DF_HAD64] = xGetHADs_neon<64>;
  m_afpDistortFunc[0][DF_HAD128] = xGetHADs_neon<128>;

  m_afpDistortFunc[0][DF_HAD_fast] = xGetHADs_generic_neon<true>;
  m_afpDistortFunc[0][DF_HAD2_fast] = xGetHADs_neon<2>;
  m_afpDistortFunc[0][DF_HAD4_fast] = xGetHADs_neon<4>;
  m_afpDistortFunc[0][DF_HAD8_fast] = xGetHADs_neon<8>;
  m_afpDistortFunc[0][DF_HAD16_fast] = xGetHADs_neon<16>;
  m_afpDistortFunc[0][DF_HAD32_fast] = xGetHADs_fast_neon<32>;
  m_afpDistortFunc[0][DF_HAD64_fast] = xGetHADs_fast_neon<64>;
  m_afpDistortFunc[0][DF_HAD128_fast] = xGetHADs_fast_neon<128>;

  m_afpDistortFunc[0][DF_HAD_STOP] = xGetHADs_generic_neon<false, true>;
  m_afpDistortFunc[0][DF_HAD_STOP_fast] = xGetHADs_generic_neon<true, true>;

  m_afpDistortFunc[0][DF_SAD] = xGetSAD_neon;
  m_afpDistortFunc[0][DF_SAD2] = xGetSAD2_neon;
  m_afpDistortFunc[0][DF_SSE2] = xGetSSE2_neon;
  m_afpDistortFunc[0][DF_SAD4] = xGetSAD_NxN_neon<4>;
  m_afpDistortFunc[0][DF_SAD8] = xGetSAD_NxN_neon<8>;
  m_afpDistortFunc[0][DF_SAD16] = xGetSAD_NxN_neon<16>;
  m_afpDistortFunc[0][DF_SAD32] = xGetSAD_NxN_neon<32>;
  m_afpDistortFunc[0][DF_SAD64] = xGetSAD_NxN_neon<64>;
  m_afpDistortFunc[0][DF_SAD128] = xGetSAD_NxN_neon<128>;

  m_afpSadFourPositions[3] = xGetFourSads8_neon;
  m_afpSadFourPositions[4] = xGetFourSadsDispatch_neon<16>;
  m_afpSadFourPositions[5] = xGetFourSadsDispatch_neon<32>;
  m_afpSadFourPositions[6] = xGetFourSads_neon<64>;
  m_afpSadFourPositions[7] = xGetFourSads_neon<128>;

  m_fxdWtdPredPtr = fixWeightedSSE_neon;

  m_afpDistortFunc[0][DF_SSE4] = xGetSSE_NxN_neon<4>;
  m_afpDistortFunc[0][DF_SSE8] = xGetSSE_NxN_neon<8>;
  m_afpDistortFunc[0][DF_SSE16] = xGetSSE_NxN_neon<16>;
  m_afpDistortFunc[0][DF_SSE32] = xGetSSE_NxN_neon<32>;
  m_afpDistortFunc[0][DF_SSE64] = xGetSSE_NxN_neon<64>;
  m_afpDistortFunc[0][DF_SSE128] = xGetSSE_NxN_neon<128>;

  m_acEnergyGap    = acEnergyGap_neon;
  m_acTileEnergies = acTileEnergies_neon;
}

#endif  // defined( TARGET_SIMD_ARM )

}   // namespace vvenc
