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

template <int N> struct PackedWeights
{
  int8_t lanes[N / 2][N / 8][16];

  explicit PackedWeights( const TMatrixCoeff* matrix )
  {
    // Each matrix multiply uses two output frequencies and eight input samples.
    // The coefficients of the selected forward matrices fit in signed bytes.
    for( int pair = 0; pair < N / 2; ++pair )
    {
      for( int chunk = 0; chunk < N / 8; ++chunk )
      {
        for( int row = 0; row < 2; ++row )
        {
          for( int lane = 0; lane < 8; ++lane )
          {
            lanes[pair][chunk][row * 8 + lane] =
                static_cast<int8_t>( matrix[( 2 * pair + row ) * N + chunk * 8 + lane] );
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
void projectBlock( const PackedWeights<32>& weights, const InputPair ( &input )[2][4], TCoeff* dst, int line,
                   int cutoff, const int32x4_t shifts )
{
  for( int frequency = 0; frequency < cutoff; frequency += 2 )
  {
    int32x4_t low01 = vdupq_n_s32( 0 );
    int32x4_t low23 = vdupq_n_s32( 0 );
    int32x4_t high01 = vdupq_n_s32( 0 );
    int32x4_t high23 = vdupq_n_s32( 0 );
    for( int chunk = 0; chunk < 4; ++chunk )
    {
      const int8x16_t weight = vld1q_s8( weights.lanes[frequency / 2][chunk] );
      if( narrow )
      {
        low01 = vmmlaq_s32( low01, vreinterpretq_s8_u8( input[0][chunk].low ), weight );
        low23 = vmmlaq_s32( low23, vreinterpretq_s8_u8( input[1][chunk].low ), weight );
      }
      else
      {
        low01 = vusmmlaq_s32( low01, input[0][chunk].low, weight );
        low23 = vusmmlaq_s32( low23, input[1][chunk].low, weight );
        high01 = vmmlaq_s32( high01, input[0][chunk].high, weight );
        high23 = vmmlaq_s32( high23, input[1][chunk].high, weight );
      }
    }
    const int32x4_t sum01 = narrow ? low01 : vaddq_s32( low01, vshlq_n_s32( high01, 8 ) );
    const int32x4_t sum23 = narrow ? low23 : vaddq_s32( low23, vshlq_n_s32( high23, 8 ) );
    const int32x4_t a = vrshlq_s32( sum01, shifts );
    const int32x4_t b = vrshlq_s32( sum23, shifts );
    vst1q_s32( dst + frequency * line, vuzp1q_s32( a, b ) );
    vst1q_s32( dst + ( frequency + 1 ) * line, vuzp2q_s32( a, b ) );
  }
}

void forward32( const PackedWeights<32>& weights, const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
                int cutoff )
{
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 4 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    const Pel* row2 = row1 + stride;
    const Pel* row3 = row2 + stride;

    InputPair input[2][4];
    uint8x16_t mismatch01 = vdupq_n_u8( 0 );
    uint8x16_t mismatch23 = vdupq_n_u8( 0 );
    for( int chunk = 0; chunk < 4; ++chunk )
    {
      const int offset = chunk * 8;
      input[0][chunk] = packRows( row0 + offset, row1 + offset );
      input[1][chunk] = packRows( row2 + offset, row3 + offset );
      mismatch01 = vorrq_u8( mismatch01, signedByteMismatch( input[0][chunk] ) );
      mismatch23 = vorrq_u8( mismatch23, signedByteMismatch( input[1][chunk] ) );
    }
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

constexpr int dct2Size = 32;
constexpr int dct2ChunkSize = 8;

struct Dct2PackedWeights
{
  int8_t odd[8][2][16];
  int8_t evenEven[4][1][16];
  int8_t evenOdd[4][1][16];

  template <int pairs, int chunks>
  static void pack( int8_t ( &out )[pairs][chunks][16], const TMatrixCoeff* matrix, int first, int pairStride,
                    int rowStride )
  {
    for( int i = 0; i < pairs; ++i )
    {
      for( int chunk = 0; chunk < chunks; ++chunk )
      {
        for( int r = 0; r < 2; ++r )
        {
          const int frequency = first + i * pairStride + r * rowStride;
          for( int lane = 0; lane < dct2ChunkSize; ++lane )
          {
            const int index = frequency * dct2Size + chunk * dct2ChunkSize + lane;
            out[i][chunk][r * dct2ChunkSize + lane] = static_cast<int8_t>( matrix[index] );
          }
        }
      }
    }
  }

  explicit Dct2PackedWeights( const TMatrixCoeff* matrix )
  {
    // DCT-II splits by odd frequencies first, then by frequency modulo four.
    pack( odd, matrix, 1, 4, 2 );
    pack( evenEven, matrix, 0, 8, 4 );
    pack( evenOdd, matrix, 2, 8, 4 );
  }
};

struct FoldedPair
{
  int16x8_t even0;
  int16x8_t even1;
  int16x8_t odd0;
  int16x8_t odd1;
};

int16x8_t reverseSamples( const int16x8_t samples )
{
  const int16x8_t swapped = vrev64q_s16( samples );
  return vextq_s16( swapped, swapped, 4 );
}

uint16x8_t foldBound( const int16x8_t left, const int16x8_t right )
{
  // The unsigned lanes also represent abs(-32768). A saturated sum still fails the signed bound.
  const uint16x8_t a = vreinterpretq_u16_s16( vabsq_s16( left ) );
  const uint16x8_t b = vreinterpretq_u16_s16( vabsq_s16( right ) );
  return vqaddq_u16( a, b );
}

FoldedPair foldRows( const Pel* row0, const Pel* row1, int offset, uint16x8_t& maximum )
{
  const int mirror = dct2Size - dct2ChunkSize - offset;
  const int16x8_t left0 = vld1q_s16( row0 + offset );
  const int16x8_t left1 = vld1q_s16( row1 + offset );
  const int16x8_t right0 = reverseSamples( vld1q_s16( row0 + mirror ) );
  const int16x8_t right1 = reverseSamples( vld1q_s16( row1 + mirror ) );
  maximum = vmaxq_u16( maximum, vmaxq_u16( foldBound( left0, right0 ), foldBound( left1, right1 ) ) );
  return { vaddq_s16( left0, right0 ), vaddq_s16( left1, right1 ), vsubq_s16( left0, right0 ),
           vsubq_s16( left1, right1 ) };
}

template <bool narrow> InputPair packRows( const int16x8_t row0, const int16x8_t row1 )
{
  const uint8x16_t bytes0 = vreinterpretq_u8_s16( row0 );
  const uint8x16_t bytes1 = vreinterpretq_u8_s16( row1 );
  const uint8x16_t low = vuzp1q_u8( bytes0, bytes1 );
  if( narrow )
  {
    return { low, vdupq_n_s8( 0 ) };
  }
  const int8x16_t high = vreinterpretq_s8_u8( vuzp2q_u8( bytes0, bytes1 ) );
  return { low, high };
}

template <bool narrow, int chunks>
int32x4_t dotPair( const InputPair ( &input )[chunks], const int8_t ( &matrix )[chunks][16], const int32x4_t shifts )
{
  int32x4_t low = vdupq_n_s32( 0 );
  int32x4_t high = vdupq_n_s32( 0 );
  for( int chunk = 0; chunk < chunks; ++chunk )
  {
    const int8x16_t weight = vld1q_s8( matrix[chunk] );
    if( narrow )
    {
      low = vmmlaq_s32( low, vreinterpretq_s8_u8( input[chunk].low ), weight );
    }
    else
    {
      low = vusmmlaq_s32( low, input[chunk].low, weight );
      high = vmmlaq_s32( high, input[chunk].high, weight );
    }
  }
  const int32x4_t sum = narrow ? low : vaddq_s32( low, vshlq_n_s32( high, 8 ) );
  return vrshlq_s32( sum, shifts );
}

void storePair( const int32x4_t result, TCoeff* dst, int line, int frequency, int gap, int cutoff )
{
  const int32x2_t low = vget_low_s32( result );
  const int32x2_t high = vget_high_s32( result );
  vst1_s32( dst + frequency * line, vuzp1_s32( low, high ) );
  if( frequency + gap < cutoff )
  {
    vst1_s32( dst + ( frequency + gap ) * line, vuzp2_s32( low, high ) );
  }
}

template <bool narrow>
void projectBlock( const Dct2PackedWeights& weights, const FoldedPair& first, const FoldedPair& second,
                   const int16x8_t mirror0, const int16x8_t mirror1, TCoeff* dst, int line, int cutoff,
                   const int32x4_t shifts )
{
  const InputPair odd[] = { packRows<narrow>( first.odd0, first.odd1 ), packRows<narrow>( second.odd0, second.odd1 ) };
  const InputPair evenEven[] = {
      packRows<narrow>( vaddq_s16( first.even0, mirror0 ), vaddq_s16( first.even1, mirror1 ) ),
  };
  const InputPair evenOdd[] = {
      packRows<narrow>( vsubq_s16( first.even0, mirror0 ), vsubq_s16( first.even1, mirror1 ) ),
  };
  for( int frequency = 0; frequency < cutoff; frequency += 4 )
  {
    const int32x4_t result = dotPair<narrow>( odd, weights.odd[frequency / 4], shifts );
    storePair( result, dst, line, frequency + 1, 2, cutoff );
  }
  for( int frequency = 0; frequency < cutoff; frequency += 8 )
  {
    const int32x4_t ee = dotPair<narrow>( evenEven, weights.evenEven[frequency / 8], shifts );
    const int32x4_t eo = dotPair<narrow>( evenOdd, weights.evenOdd[frequency / 8], shifts );
    storePair( ee, dst, line, frequency, 4, cutoff );
    storePair( eo, dst, line, frequency + 2, 4, cutoff );
  }
}

bool forwardDct2_32( const Dct2PackedWeights& weights, const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift,
                     int line, int cutoff )
{
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 2 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    uint16x8_t maximum = vdupq_n_u16( 0 );
    const FoldedPair first = foldRows( row0, row1, 0, maximum );
    const FoldedPair second = foldRows( row0, row1, dct2ChunkSize, maximum );
    const int16x8_t mirror0 = reverseSamples( second.even0 );
    const int16x8_t mirror1 = reverseSamples( second.even1 );
    const uint16x8_t limit0 = foldBound( first.even0, mirror0 );
    const uint16x8_t limit1 = foldBound( first.even1, mirror1 );
    // First-fold bounds reject any wrapped pair. The second-fold bounds guard the even branches.
    const unsigned bound = vmaxvq_u16( vmaxq_u16( maximum, vmaxq_u16( limit0, limit1 ) ) );
    if( bound > 32767 )
    {
      return false;
    }
    if( bound <= 127 )
    {
      projectBlock<true>( weights, first, second, mirror0, mirror1, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectBlock<false>( weights, first, second, mirror0, mirror1, dst + i, line, cutoff, shifts );
    }
  }
  return true;
}

} // namespace

template <int trType>
void fastFwdPel32_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static_assert( trType == DST7 || trType == DCT8, "Unsupported 32-point transform" );
  static const PackedWeights<32> weights( trType == DST7 ? g_trCoreDST7P32[TRANSFORM_FORWARD][0]
                                                         : g_trCoreDCT8P32[TRANSFORM_FORWARD][0] );
  forward32( weights, src, stride, dst, shift, line, cutoff );
}

bool tryFastFwdPel32Dct2_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static const Dct2PackedWeights weights( g_trCoreDCT2P32[TRANSFORM_FORWARD][0] );
  return forwardDct2_32( weights, src, stride, dst, shift, line, cutoff );
}

template void fastFwdPel32_i8mm<DST7>( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff );
template void fastFwdPel32_i8mm<DCT8>( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff );

} // namespace vvenc

#endif
