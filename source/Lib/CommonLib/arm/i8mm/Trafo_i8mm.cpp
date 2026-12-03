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
#include "../Trafo_i8mm.h"

#if TARGET_SIMD_ARM_I8MM && ENABLE_SIMD_TRAFO

#include "CommonLib/Rom.h"

#include <arm_neon.h>

namespace vvenc
{
namespace
{

struct PackedWeights
{
  int8_t lanes[8][2][16];

  explicit PackedWeights( const TMatrixCoeff* matrix )
  {
    // Each matrix multiply uses two output frequencies and eight input samples.
    // All coefficients of the 16-point forward matrices fit in signed bytes.
    for( int pair = 0; pair < 8; ++pair )
    {
      for( int half = 0; half < 2; ++half )
      {
        for( int row = 0; row < 2; ++row )
        {
          for( int lane = 0; lane < 8; ++lane )
          {
            lanes[pair][half][row * 8 + lane] =
                static_cast<int8_t>( matrix[( 2 * pair + row ) * 16 + half * 8 + lane] );
          }
        }
      }
    }
  }
};

struct InputPair
{
  uint8x16_t low;
  int8x16_t high;
};

InputPair packRows( const Pel* first, const Pel* second )
{
  const int16x8_t a = vld1q_s16( first );
  const int16x8_t b = vld1q_s16( second );
  return { vuzp1q_u8( vreinterpretq_u8_s16( a ), vreinterpretq_u8_s16( b ) ),
           vuzp2q_s8( vreinterpretq_s8_s16( a ), vreinterpretq_s8_s16( b ) ) };
}

uint8x16_t signedByteMismatch( const InputPair& pair )
{
  const int8x16_t sign = vshrq_n_s8( vreinterpretq_s8_u8( pair.low ), 7 );
  return vreinterpretq_u8_s8( veorq_s8( pair.high, sign ) );
}

template <bool narrow>
int32x4_t projectPair( const InputPair ( &input )[2], const int8x16_t weight0, const int8x16_t weight1 )
{
  if( narrow )
  {
    const int32x4_t low = vmmlaq_s32( vdupq_n_s32( 0 ), vreinterpretq_s8_u8( input[0].low ), weight0 );
    return vmmlaq_s32( low, vreinterpretq_s8_u8( input[1].low ), weight1 );
  }

  // A signed sample is its unsigned low byte plus 256 times its signed high byte.
  int32x4_t low = vusmmlaq_s32( vdupq_n_s32( 0 ), input[0].low, weight0 );
  low = vusmmlaq_s32( low, input[1].low, weight1 );
  int32x4_t high = vmmlaq_s32( vdupq_n_s32( 0 ), input[0].high, weight0 );
  high = vmmlaq_s32( high, input[1].high, weight1 );
  return vaddq_s32( low, vshlq_n_s32( high, 8 ) );
}

template <bool narrow>
void projectBlock( const PackedWeights& weights, const InputPair ( &input )[2][2], TCoeff* dst, int line, int cutoff,
                   const int32x4_t shifts )
{
  for( int frequency = 0; frequency < cutoff; frequency += 2 )
  {
    const int8x16_t weight0 = vld1q_s8( weights.lanes[frequency / 2][0] );
    const int8x16_t weight1 = vld1q_s8( weights.lanes[frequency / 2][1] );
    const int32x4_t a = vrshlq_s32( projectPair<narrow>( input[0], weight0, weight1 ), shifts );
    const int32x4_t b = vrshlq_s32( projectPair<narrow>( input[1], weight0, weight1 ), shifts );
    vst1q_s32( dst + frequency * line, vuzp1q_s32( a, b ) );
    vst1q_s32( dst + ( frequency + 1 ) * line, vuzp2q_s32( a, b ) );
  }
}

void forward16( const PackedWeights& weights, const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
                int cutoff )
{
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 4 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    const Pel* row2 = row1 + stride;
    const Pel* row3 = row2 + stride;

    // Group four input rows as two I8MM row pairs, each split at sample eight.
    const InputPair input[2][2] = { { packRows( row0, row1 ), packRows( row0 + 8, row1 + 8 ) },
                                    { packRows( row2, row3 ), packRows( row2 + 8, row3 + 8 ) } };
    const uint8x16_t mismatch01 = vorrq_u8( signedByteMismatch( input[0][0] ), signedByteMismatch( input[0][1] ) );
    const uint8x16_t mismatch23 = vorrq_u8( signedByteMismatch( input[1][0] ), signedByteMismatch( input[1][1] ) );
    if( vmaxvq_u8( vorrq_u8( mismatch01, mismatch23 ) ) == 0 )
    {
      projectBlock<true>( weights, input, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectBlock<false>( weights, input, dst + i, line, cutoff, shifts );
    }
  }
}

} // namespace

template <int trType>
void fastFwdPel16_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static_assert( trType == DCT2 || trType == DST7 || trType == DCT8, "Unsupported 16-point transform" );
  // Initialize each matrix on its first call after the hardware capability check.
  static const PackedWeights weights( trType == DCT2   ? g_trCoreDCT2P16[TRANSFORM_FORWARD][0]
                                      : trType == DST7 ? g_trCoreDST7P16[TRANSFORM_FORWARD][0]
                                                       : g_trCoreDCT8P16[TRANSFORM_FORWARD][0] );
  forward16( weights, src, stride, dst, shift, line, cutoff );
}

template void fastFwdPel16_i8mm<DCT2>( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff );
template void fastFwdPel16_i8mm<DST7>( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff );
template void fastFwdPel16_i8mm<DCT8>( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff );

} // namespace vvenc

#endif
