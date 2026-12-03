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

constexpr int transformSize = 64;
constexpr int retainedFrequencies = 32;
constexpr int chunkSize = 8;
constexpr int chunkCount = transformSize / 2 / chunkSize;

struct PackedWeights
{
  int8_t values[retainedFrequencies / 4][2][chunkCount][2 * chunkSize];

  explicit PackedWeights( const TMatrixCoeff* matrix )
  {
    // Pair two frequencies whose DCT-II rows have the same symmetry. The coefficients are at most 91.
    for( int group = 0; group < retainedFrequencies / 4; ++group )
    {
      for( int parity = 0; parity < 2; ++parity )
      {
        for( int chunk = 0; chunk < chunkCount; ++chunk )
        {
          for( int row = 0; row < 2; ++row )
          {
            const int frequency = 4 * group + parity + 2 * row;
            for( int lane = 0; lane < chunkSize; ++lane )
            {
              const int index = frequency * transformSize + chunk * chunkSize + lane;
              values[group][parity][chunk][row * chunkSize + lane] = static_cast<int8_t>( matrix[index] );
            }
          }
        }
      }
    }
  }
};

struct FoldedRows
{
  int16x8_t first;
  int16x8_t second;
};

struct InputPair
{
  uint8x16_t low;
  int8x16_t high;
};

int16x8_t reverseSamples( const int16x8_t samples )
{
  const int16x8_t swapped = vrev64q_s16( samples );
  return vextq_s16( swapped, swapped, 4 );
}

uint16x8_t foldBound( const int16x8_t left, const int16x8_t right )
{
  // Interpreting abs(-32768) as unsigned retains its magnitude. Saturation stays above both limits.
  const uint16x8_t a = vreinterpretq_u16_s16( vabsq_s16( left ) );
  const uint16x8_t b = vreinterpretq_u16_s16( vabsq_s16( right ) );
  return vqaddq_u16( a, b );
}

template <bool narrow> InputPair packFolded( const FoldedRows& rows )
{
  const uint8x16_t first = vreinterpretq_u8_s16( rows.first );
  const uint8x16_t second = vreinterpretq_u8_s16( rows.second );
  const uint8x16_t low = vuzp1q_u8( first, second );
  if( narrow )
  {
    return { low, vdupq_n_s8( 0 ) };
  }
  const int8x16_t high = vreinterpretq_s8_u8( vuzp2q_u8( first, second ) );
  return { low, high };
}

template <bool narrow>
void projectFolded( const PackedWeights& weights, const FoldedRows ( &even )[chunkCount],
                    const FoldedRows ( &odd )[chunkCount], TCoeff* dst, int line, int cutoff, const int32x4_t shifts )
{
  InputPair evenInput[chunkCount];
  InputPair oddInput[chunkCount];
  for( int chunk = 0; chunk < chunkCount; ++chunk )
  {
    evenInput[chunk] = packFolded<narrow>( even[chunk] );
    oddInput[chunk] = packFolded<narrow>( odd[chunk] );
  }
  for( int frequency = 0; frequency < cutoff; frequency += 4 )
  {
    int32x4_t evenLow = vdupq_n_s32( 0 );
    int32x4_t oddLow = vdupq_n_s32( 0 );
    int32x4_t evenHigh = vdupq_n_s32( 0 );
    int32x4_t oddHigh = vdupq_n_s32( 0 );
    for( int chunk = 0; chunk < chunkCount; ++chunk )
    {
      const int8x16_t evenWeight = vld1q_s8( weights.values[frequency / 4][0][chunk] );
      const int8x16_t oddWeight = vld1q_s8( weights.values[frequency / 4][1][chunk] );
      if( narrow )
      {
        evenLow = vmmlaq_s32( evenLow, vreinterpretq_s8_u8( evenInput[chunk].low ), evenWeight );
        oddLow = vmmlaq_s32( oddLow, vreinterpretq_s8_u8( oddInput[chunk].low ), oddWeight );
      }
      else
      {
        evenLow = vusmmlaq_s32( evenLow, evenInput[chunk].low, evenWeight );
        oddLow = vusmmlaq_s32( oddLow, oddInput[chunk].low, oddWeight );
        evenHigh = vmmlaq_s32( evenHigh, evenInput[chunk].high, evenWeight );
        oddHigh = vmmlaq_s32( oddHigh, oddInput[chunk].high, oddWeight );
      }
    }
    const int32x4_t evenSum = narrow ? evenLow : vaddq_s32( evenLow, vshlq_n_s32( evenHigh, 8 ) );
    const int32x4_t oddSum = narrow ? oddLow : vaddq_s32( oddLow, vshlq_n_s32( oddHigh, 8 ) );
    const int32x4_t evenResult = vrshlq_s32( evenSum, shifts );
    const int32x4_t oddResult = vrshlq_s32( oddSum, shifts );
    const int32x4_t first = vuzp1q_s32( evenResult, oddResult );
    const int32x4_t second = vuzp2q_s32( evenResult, oddResult );
    vst1_s32( dst + frequency * line, vget_low_s32( first ) );
    vst1_s32( dst + ( frequency + 1 ) * line, vget_high_s32( first ) );
    vst1_s32( dst + ( frequency + 2 ) * line, vget_low_s32( second ) );
    vst1_s32( dst + ( frequency + 3 ) * line, vget_high_s32( second ) );
  }
}

} // namespace

bool tryFastFwdPelDCT2_64_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static const PackedWeights weights( g_trCoreDCT2P64[TRANSFORM_FORWARD][0] );
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 2 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    FoldedRows even[chunkCount];
    FoldedRows odd[chunkCount];
    uint16x8_t maximum = vdupq_n_u16( 0 );
    for( int chunk = 0; chunk < chunkCount; ++chunk )
    {
      const int first = chunk * chunkSize;
      const int last = transformSize - chunkSize - first;
      const int16x8_t left0 = vld1q_s16( row0 + first );
      const int16x8_t right0 = reverseSamples( vld1q_s16( row0 + last ) );
      const int16x8_t left1 = vld1q_s16( row1 + first );
      const int16x8_t right1 = reverseSamples( vld1q_s16( row1 + last ) );
      maximum = vmaxq_u16( maximum, foldBound( left0, right0 ) );
      maximum = vmaxq_u16( maximum, foldBound( left1, right1 ) );
      even[chunk] = { vaddq_s16( left0, right0 ), vaddq_s16( left1, right1 ) };
      odd[chunk] = { vsubq_s16( left0, right0 ), vsubq_s16( left1, right1 ) };
    }
    const unsigned bound = vmaxvq_u16( maximum );
    if( bound > 32767 )
    {
      // The NEON caller overwrites all retained outputs, including any earlier I8MM stores.
      return false;
    }
    if( bound <= 127 )
    {
      projectFolded<true>( weights, even, odd, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectFolded<false>( weights, even, odd, dst + i, line, cutoff, shifts );
    }
  }
  return true;
}

} // namespace vvenc

#endif
