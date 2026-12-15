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
 * \file Trafo_i8mm.cpp
 * \brief I8MM implementation of forward Pel transforms for AArch64.
 */

#include "CommonLib/CommonDef.h"

#if TARGET_SIMD_ARM_I8MM && ENABLE_SIMD_TRAFO

#include "CommonLib/Rom.h"
#include "CommonLib/TrQuant_EMT.h"
#include "../Trafo_neon.h"
#include "../neon/reverse_neon.h"
#include "../neon/sum_neon.h"

#include <arm_neon.h>

namespace vvenc
{
namespace
{

template<int N>
struct PackedWeights
{
  int8x16_t weights[N / 2][N / 8];

  explicit PackedWeights( const TMatrixCoeff* matrix )
  {
    // Each matrix multiply uses two output frequencies and eight input samples.
    // All coefficients of the selected forward matrices fit in signed bytes.
    for( int pair = 0; pair < N / 2; ++pair )
    {
      const TMatrixCoeff* row0 = matrix + ( 2 * pair ) * N;
      const TMatrixCoeff* row1 = row0 + N;
      for( int chunk = 0; chunk < N / 8; ++chunk )
      {
        weights[pair][chunk] =
            vcombine_s8( vmovn_s16( vld1q_s16( row0 + chunk * 8 ) ), vmovn_s16( vld1q_s16( row1 + chunk * 8 ) ) );
      }
    }
  }
};

struct InputPair
{
  uint8x16_t low;
  int8x16_t high;
};

static inline InputPair packRows( const Pel* first, const Pel* second )
{
  const int16x8_t a = vld1q_s16( first );
  const int16x8_t b = vld1q_s16( second );
  return { vuzp1q_u8( vreinterpretq_u8_s16( a ), vreinterpretq_u8_s16( b ) ),
           vuzp2q_s8( vreinterpretq_s8_s16( a ), vreinterpretq_s8_s16( b ) ) };
}

static inline uint8x16_t signedByteMismatch( const InputPair& pair )
{
  const uint8x16_t sign = vcltzq_s8( vreinterpretq_s8_u8( pair.low ) );
  return veorq_u8( vreinterpretq_u8_s8( pair.high ), sign );
}

static inline uint16x8_t foldBound( const int16x8_t left, const int16x8_t right )
{
  // Interpreting abs(-32768) as unsigned retains its magnitude. Saturation stays above both limits.
  const uint16x8_t a = vreinterpretq_u16_s16( vabsq_s16( left ) );
  const uint16x8_t b = vreinterpretq_u16_s16( vabsq_s16( right ) );
  return vqaddq_u16( a, b );
}

template<bool Narrow>
static inline InputPair packFoldedRows( const int16x8_t row0, const int16x8_t row1 )
{
  const uint8x16_t bytes0 = vreinterpretq_u8_s16( row0 );
  const uint8x16_t bytes1 = vreinterpretq_u8_s16( row1 );
  const uint8x16_t low = vuzp1q_u8( bytes0, bytes1 );
  if( Narrow )
  {
    return { low, vdupq_n_s8( 0 ) };
  }
  const int8x16_t high = vreinterpretq_s8_u8( vuzp2q_u8( bytes0, bytes1 ) );
  return { low, high };
}

// ---------------------------------------------------------------------------
// 16-point forward transforms (DCT-II, DST-VII, DCT-VIII)
// ---------------------------------------------------------------------------

template<bool Narrow>
static inline int32x4_t projectPair16( const InputPair ( &input )[2], const int8x16_t weight0, const int8x16_t weight1 )
{
  if( Narrow )
  {
    const int32x4_t low = vmmlaq_s32( vdupq_n_s32( 0 ), vreinterpretq_s8_u8( input[0].low ), weight0 );
    return vmmlaq_s32( low, vreinterpretq_s8_u8( input[1].low ), weight1 );
  }

  // A signed sample is its unsigned low byte plus 256 times its signed high byte.
  int32x4_t low  = vusmmlaq_s32( vdupq_n_s32( 0 ), input[0].low, weight0 );
  int32x4_t high = vmmlaq_s32( vdupq_n_s32( 0 ), input[0].high, weight0 );
  low  = vusmmlaq_s32( low, input[1].low, weight1 );
  high = vmmlaq_s32( high, input[1].high, weight1 );
  return vaddq_s32( low, vshlq_n_s32( high, 8 ) );
}

template<bool Narrow>
static void projectBlock16( const PackedWeights<16>& weights, const InputPair ( &input )[2][2], TCoeff* dst, int line,
                     int cutoff, const int32x4_t shifts )
{
  for( int frequency = 0; frequency < cutoff; frequency += 2 )
  {
    const int8x16_t weight0 = weights.weights[frequency / 2][0];
    const int8x16_t weight1 = weights.weights[frequency / 2][1];
    const int32x4_t a = vrshlq_s32( projectPair16<Narrow>( input[0], weight0, weight1 ), shifts );
    const int32x4_t b = vrshlq_s32( projectPair16<Narrow>( input[1], weight0, weight1 ), shifts );
    vst1q_s32( dst + ( frequency + 0 ) * line, vuzp1q_s32( a, b ) );
    vst1q_s32( dst + ( frequency + 1 ) * line, vuzp2q_s32( a, b ) );
  }
}

static void forward16( const PackedWeights<16>& weights, const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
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
    if( !any_lane_set_u8x16( vorrq_u8( mismatch01, mismatch23 ) ) )
    {
      projectBlock16<true>( weights, input, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectBlock16<false>( weights, input, dst + i, line, cutoff, shifts );
    }
  }
}

template<int TrType>
static void fastFwdPel16_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static_assert( TrType == DCT2 || TrType == DST7 || TrType == DCT8, "Unsupported 16-point transform" );
  static const PackedWeights<16> weights( TrType == DCT2   ? g_trCoreDCT2P16[TRANSFORM_FORWARD][0]
                                          : TrType == DST7 ? g_trCoreDST7P16[TRANSFORM_FORWARD][0]
                                                           : g_trCoreDCT8P16[TRANSFORM_FORWARD][0] );
  forward16( weights, src, stride, dst, shift, line, cutoff );
}

// ---------------------------------------------------------------------------
// 32-point forward transforms (DST-VII, DCT-VIII, and folded DCT-II)
// ---------------------------------------------------------------------------

template<bool Narrow>
static void projectBlock32( const PackedWeights<32>& weights, const InputPair ( &input )[2][4], TCoeff* dst, int line,
                     int cutoff, const int32x4_t shifts )
{
  for( int frequency = 0; frequency < cutoff; frequency += 2 )
  {
    int32x4_t low01  = vdupq_n_s32( 0 );
    int32x4_t low23  = vdupq_n_s32( 0 );
    int32x4_t high01 = vdupq_n_s32( 0 );
    int32x4_t high23 = vdupq_n_s32( 0 );
    for( int chunk = 0; chunk < 4; ++chunk )
    {
      const int8x16_t weight = weights.weights[frequency / 2][chunk];
      if( Narrow )
      {
        low01 = vmmlaq_s32( low01, vreinterpretq_s8_u8( input[0][chunk].low ), weight );
        low23 = vmmlaq_s32( low23, vreinterpretq_s8_u8( input[1][chunk].low ), weight );
      }
      else
      {
        low01  = vusmmlaq_s32( low01, input[0][chunk].low, weight );
        low23  = vusmmlaq_s32( low23, input[1][chunk].low, weight );
        high01 = vmmlaq_s32( high01, input[0][chunk].high, weight );
        high23 = vmmlaq_s32( high23, input[1][chunk].high, weight );
      }
    }
    const int32x4_t sum01 = Narrow ? low01 : vaddq_s32( low01, vshlq_n_s32( high01, 8 ) );
    const int32x4_t sum23 = Narrow ? low23 : vaddq_s32( low23, vshlq_n_s32( high23, 8 ) );
    const int32x4_t a = vrshlq_s32( sum01, shifts );
    const int32x4_t b = vrshlq_s32( sum23, shifts );
    vst1q_s32( dst + ( frequency + 0 ) * line, vuzp1q_s32( a, b ) );
    vst1q_s32( dst + ( frequency + 1 ) * line, vuzp2q_s32( a, b ) );
  }
}

static void forward32( const PackedWeights<32>& weights, const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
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
    if( !any_lane_set_u8x16( vorrq_u8( mismatch01, mismatch23 ) ) )
    {
      projectBlock32<true>( weights, input, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectBlock32<false>( weights, input, dst + i, line, cutoff, shifts );
    }
  }
}

template<int TrType>
static void fastFwdPel32_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static_assert( TrType == DST7 || TrType == DCT8, "Unsupported 32-point transform" );
  static const PackedWeights<32> weights( TrType == DST7 ? g_trCoreDST7P32[TRANSFORM_FORWARD][0]
                                                         : g_trCoreDCT8P32[TRANSFORM_FORWARD][0] );
  forward32( weights, src, stride, dst, shift, line, cutoff );
}

constexpr int dct2_32Size = 32;
constexpr int dct2_32ChunkSize = 8;

struct Dct2_32PackedWeights
{
  int8x16_t odd[8][2];
  int8x16_t evenEven[4][1];
  int8x16_t evenOdd[4][1];

  template<int Pairs, int Chunks>
  static void pack( int8x16_t ( &out )[Pairs][Chunks], const TMatrixCoeff* matrix, int first, int pairStride,
                    int rowStride )
  {
    for( int i = 0; i < Pairs; ++i )
    {
      const TMatrixCoeff* row0 = matrix + ( first + i * pairStride ) * dct2_32Size;
      const TMatrixCoeff* row1 = row0 + rowStride * dct2_32Size;
      for( int chunk = 0; chunk < Chunks; ++chunk )
      {
        out[i][chunk] = vcombine_s8( vmovn_s16( vld1q_s16( row0 + chunk * dct2_32ChunkSize ) ),
                                     vmovn_s16( vld1q_s16( row1 + chunk * dct2_32ChunkSize ) ) );
      }
    }
  }

  explicit Dct2_32PackedWeights( const TMatrixCoeff* matrix )
  {
    // DCT-II splits by odd frequencies first, then by frequency modulo four.
    pack( odd, matrix, 1, 4, 2 );
    pack( evenEven, matrix, 0, 8, 4 );
    pack( evenOdd, matrix, 2, 8, 4 );
  }
};

struct FoldedPair32
{
  int16x8_t even0;
  int16x8_t even1;
  int16x8_t odd0;
  int16x8_t odd1;
};

static inline FoldedPair32 foldRows32( const Pel* row0, const Pel* row1, int offset, uint16x8_t& maximum )
{
  const int mirror = dct2_32Size - dct2_32ChunkSize - offset;
  const int16x8_t left0  = vld1q_s16( row0 + offset );
  const int16x8_t left1  = vld1q_s16( row1 + offset );
  const int16x8_t right0 = reverse_vector_s16x8( vld1q_s16( row0 + mirror ) );
  const int16x8_t right1 = reverse_vector_s16x8( vld1q_s16( row1 + mirror ) );
  maximum = vmaxq_u16( maximum, vmaxq_u16( foldBound( left0, right0 ), foldBound( left1, right1 ) ) );
  return { vaddq_s16( left0, right0 ), vaddq_s16( left1, right1 ), vsubq_s16( left0, right0 ),
           vsubq_s16( left1, right1 ) };
}

template<bool Narrow, int Chunks>
static inline int32x4_t dotPair32( const InputPair ( &input )[Chunks], const int8x16_t ( &matrix )[Chunks], const int32x4_t shifts )
{
  int32x4_t low  = vdupq_n_s32( 0 );
  int32x4_t high = vdupq_n_s32( 0 );
  for( int chunk = 0; chunk < Chunks; ++chunk )
  {
    const int8x16_t weight = matrix[chunk];
    if( Narrow )
    {
      low = vmmlaq_s32( low, vreinterpretq_s8_u8( input[chunk].low ), weight );
    }
    else
    {
      low  = vusmmlaq_s32( low, input[chunk].low, weight );
      high = vmmlaq_s32( high, input[chunk].high, weight );
    }
  }
  const int32x4_t sum = Narrow ? low : vaddq_s32( low, vshlq_n_s32( high, 8 ) );
  return vrshlq_s32( sum, shifts );
}

static inline void storePair32( const int32x4_t result, TCoeff* dst, int line, int frequency, int gap, int cutoff )
{
  const int32x2_t low  = vget_low_s32( result );
  const int32x2_t high = vget_high_s32( result );
  vst1_s32( dst + ( frequency + 0 ) * line, vuzp1_s32( low, high ) );
  if( frequency + gap < cutoff )
  {
    vst1_s32( dst + ( frequency + gap ) * line, vuzp2_s32( low, high ) );
  }
}

template<bool Narrow>
static void projectDct2_32( const Dct2_32PackedWeights& weights, const FoldedPair32& first, const FoldedPair32& second,
                     const int16x8_t mirror0, const int16x8_t mirror1, TCoeff* dst, int line, int cutoff,
                     const int32x4_t shifts )
{
  const InputPair odd[] = { packFoldedRows<Narrow>( first.odd0, first.odd1 ),
                            packFoldedRows<Narrow>( second.odd0, second.odd1 ) };
  const InputPair evenEven[] = {
      packFoldedRows<Narrow>( vaddq_s16( first.even0, mirror0 ), vaddq_s16( first.even1, mirror1 ) ),
  };
  const InputPair evenOdd[] = {
      packFoldedRows<Narrow>( vsubq_s16( first.even0, mirror0 ), vsubq_s16( first.even1, mirror1 ) ),
  };
  for( int frequency = 0; frequency < cutoff; frequency += 4 )
  {
    const int32x4_t result = dotPair32<Narrow>( odd, weights.odd[frequency / 4], shifts );
    storePair32( result, dst, line, frequency + 1, 2, cutoff );
  }
  for( int frequency = 0; frequency < cutoff; frequency += 8 )
  {
    const int32x4_t ee = dotPair32<Narrow>( evenEven, weights.evenEven[frequency / 8], shifts );
    const int32x4_t eo = dotPair32<Narrow>( evenOdd, weights.evenOdd[frequency / 8], shifts );
    storePair32( ee, dst, line, frequency + 0, 4, cutoff );
    storePair32( eo, dst, line, frequency + 2, 4, cutoff );
  }
}

static bool tryFastFwdPel32Dct2_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static const Dct2_32PackedWeights weights( g_trCoreDCT2P32[TRANSFORM_FORWARD][0] );
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 2 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    uint16x8_t maximum = vdupq_n_u16( 0 );
    const FoldedPair32 first  = foldRows32( row0, row1, 0, maximum );
    const FoldedPair32 second = foldRows32( row0, row1, dct2_32ChunkSize, maximum );
    const int16x8_t mirror0 = reverse_vector_s16x8( second.even0 );
    const int16x8_t mirror1 = reverse_vector_s16x8( second.even1 );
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
      projectDct2_32<true>( weights, first, second, mirror0, mirror1, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectDct2_32<false>( weights, first, second, mirror0, mirror1, dst + i, line, cutoff, shifts );
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// 64-point forward DCT-II
// ---------------------------------------------------------------------------

constexpr int dct2_64Size = 64;
constexpr int dct2_64Retained = 32;
constexpr int dct2_64ChunkSize = 8;
constexpr int dct2_64ChunkCount = dct2_64Size / 2 / dct2_64ChunkSize;

struct Dct2_64PackedWeights
{
  int8x16_t weights[dct2_64Retained / 4][2][dct2_64ChunkCount];

  explicit Dct2_64PackedWeights( const TMatrixCoeff* matrix )
  {
    // Pair two frequencies whose DCT-II rows have the same symmetry. The coefficients are at most 91.
    for( int group = 0; group < dct2_64Retained / 4; ++group )
    {
      for( int parity = 0; parity < 2; ++parity )
      {
        const TMatrixCoeff* row0 = matrix + ( 4 * group + parity ) * dct2_64Size;
        const TMatrixCoeff* row1 = row0 + 2 * dct2_64Size;
        for( int chunk = 0; chunk < dct2_64ChunkCount; ++chunk )
        {
          weights[group][parity][chunk] = vcombine_s8( vmovn_s16( vld1q_s16( row0 + chunk * dct2_64ChunkSize ) ),
                                                       vmovn_s16( vld1q_s16( row1 + chunk * dct2_64ChunkSize ) ) );
        }
      }
    }
  }
};

struct FoldedRows64
{
  int16x8_t first;
  int16x8_t second;
};

template<bool Narrow>
static void projectFolded64( const Dct2_64PackedWeights& weights, const FoldedRows64 ( &even )[dct2_64ChunkCount],
                      const FoldedRows64 ( &odd )[dct2_64ChunkCount], TCoeff* dst, int line, int cutoff,
                      const int32x4_t shifts )
{
  InputPair evenInput[dct2_64ChunkCount];
  InputPair oddInput[dct2_64ChunkCount];
  for( int chunk = 0; chunk < dct2_64ChunkCount; ++chunk )
  {
    evenInput[chunk] = packFoldedRows<Narrow>( even[chunk].first, even[chunk].second );
    oddInput[chunk]  = packFoldedRows<Narrow>( odd[chunk].first, odd[chunk].second );
  }
  for( int frequency = 0; frequency < cutoff; frequency += 4 )
  {
    int32x4_t evenLow  = vdupq_n_s32( 0 );
    int32x4_t oddLow   = vdupq_n_s32( 0 );
    int32x4_t evenHigh = vdupq_n_s32( 0 );
    int32x4_t oddHigh  = vdupq_n_s32( 0 );
    for( int chunk = 0; chunk < dct2_64ChunkCount; ++chunk )
    {
      const int8x16_t evenWeight = weights.weights[frequency / 4][0][chunk];
      const int8x16_t oddWeight  = weights.weights[frequency / 4][1][chunk];
      if( Narrow )
      {
        evenLow = vmmlaq_s32( evenLow, vreinterpretq_s8_u8( evenInput[chunk].low ), evenWeight );
        oddLow  = vmmlaq_s32( oddLow, vreinterpretq_s8_u8( oddInput[chunk].low ), oddWeight );
      }
      else
      {
        evenLow  = vusmmlaq_s32( evenLow, evenInput[chunk].low, evenWeight );
        oddLow   = vusmmlaq_s32( oddLow, oddInput[chunk].low, oddWeight );
        evenHigh = vmmlaq_s32( evenHigh, evenInput[chunk].high, evenWeight );
        oddHigh  = vmmlaq_s32( oddHigh, oddInput[chunk].high, oddWeight );
      }
    }
    const int32x4_t evenSum    = Narrow ? evenLow : vaddq_s32( evenLow, vshlq_n_s32( evenHigh, 8 ) );
    const int32x4_t oddSum     = Narrow ? oddLow : vaddq_s32( oddLow, vshlq_n_s32( oddHigh, 8 ) );
    const int32x4_t evenResult = vrshlq_s32( evenSum, shifts );
    const int32x4_t oddResult  = vrshlq_s32( oddSum, shifts );
    const int32x4_t first  = vuzp1q_s32( evenResult, oddResult );
    const int32x4_t second = vuzp2q_s32( evenResult, oddResult );
    vst1_s32( dst + ( frequency + 0 ) * line, vget_low_s32( first ) );
    vst1_s32( dst + ( frequency + 1 ) * line, vget_high_s32( first ) );
    vst1_s32( dst + ( frequency + 2 ) * line, vget_low_s32( second ) );
    vst1_s32( dst + ( frequency + 3 ) * line, vget_high_s32( second ) );
  }
}

static bool tryFastFwdPelDCT2_64_i8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int cutoff )
{
  static const Dct2_64PackedWeights weights( g_trCoreDCT2P64[TRANSFORM_FORWARD][0] );
  const int32x4_t shifts = vdupq_n_s32( -shift );
  for( int i = 0; i < line; i += 2 )
  {
    const Pel* row0 = src + i * stride;
    const Pel* row1 = row0 + stride;
    FoldedRows64 even[dct2_64ChunkCount];
    FoldedRows64 odd[dct2_64ChunkCount];
    uint16x8_t maximum = vdupq_n_u16( 0 );
    for( int chunk = 0; chunk < dct2_64ChunkCount; ++chunk )
    {
      const int first = chunk * dct2_64ChunkSize;
      const int last  = dct2_64Size - dct2_64ChunkSize - first;
      const int16x8_t left0  = vld1q_s16( row0 + first );
      const int16x8_t right0 = reverse_vector_s16x8( vld1q_s16( row0 + last ) );
      const int16x8_t left1  = vld1q_s16( row1 + first );
      const int16x8_t right1 = reverse_vector_s16x8( vld1q_s16( row1 + last ) );
      maximum = vmaxq_u16( maximum, foldBound( left0, right0 ) );
      maximum = vmaxq_u16( maximum, foldBound( left1, right1 ) );
      even[chunk] = { vaddq_s16( left0, right0 ), vaddq_s16( left1, right1 ) };
      odd[chunk]  = { vsubq_s16( left0, right0 ), vsubq_s16( left1, right1 ) };
    }
    const unsigned bound = vmaxvq_u16( maximum );
    if( bound > 32767 )
    {
      // The NEON fallback overwrites all retained outputs, including any earlier I8MM stores.
      return false;
    }
    if( bound <= 127 )
    {
      projectFolded64<true>( weights, even, odd, dst + i, line, cutoff, shifts );
    }
    else
    {
      projectFolded64<false>( weights, even, odd, dst + i, line, cutoff, shifts );
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Dispatch entry points with NEON fallbacks
// ---------------------------------------------------------------------------

template<int TrType>
static void fastFwdPel16WithI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int iSkipLine2 )
{
  const int cutoff = 16 - iSkipLine2;
  if( line >= 4 && line % 4 == 0 && cutoff >= 4 && cutoff <= 16 && cutoff % 4 == 0 && shift > 0 && shift <= 31 )
  {
    fastFwdPel16_i8mm<TrType>( src, stride, dst, shift, line, cutoff );
  }
  else if( TrType == DCT2 )
  {
    fastFwdPelDCT2_neon<16>( src, stride, dst, shift, line, iSkipLine2 );
  }
  else
  {
    fastFwdPelMatMul_neon<TrType, 16>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

template<int TrType>
static void fastFwdPel32WithI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int iSkipLine2 )
{
  const int cutoff = 32 - iSkipLine2;
  if( line >= 4 && line % 4 == 0 && cutoff >= 4 && cutoff <= 32 && cutoff % 4 == 0 && shift > 0 && shift <= 31 )
  {
    fastFwdPel32_i8mm<TrType>( src, stride, dst, shift, line, cutoff );
  }
  else
  {
    fastFwdPelMatMul_neon<TrType, 32>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

static NO_INLINE void fastFwdPel32Dct2TryI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
                                        int iSkipLine2 )
{
  if( !tryFastFwdPel32Dct2_i8mm( src, stride, dst, shift, line, 32 - iSkipLine2 ) )
  {
    fastFwdPelDCT2_neon<32>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

static void fastFwdPel32Dct2WithI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int iSkipLine2 )
{
  if( line < 4 )
  {
    fastFwdPelDCT2_neon<32>( src, stride, dst, shift, line, iSkipLine2 );
    return;
  }
  const int cutoff = 32 - iSkipLine2;
  if( line % 2 == 0 && cutoff >= 4 && cutoff <= 32 && cutoff % 4 == 0 && shift > 0 && shift <= 31 )
  {
    fastFwdPel32Dct2TryI8mm( src, stride, dst, shift, line, iSkipLine2 );
  }
  else
  {
    fastFwdPelDCT2_neon<32>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

static NO_INLINE void fastFwdPel64Dct2TryI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line,
                                        int iSkipLine2 )
{
  if( !tryFastFwdPelDCT2_64_i8mm( src, stride, dst, shift, line, 64 - iSkipLine2 ) )
  {
    fastFwdPelDCT2_neon<64>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

static void fastFwdPelDCT2_64WithI8mm( const Pel* src, ptrdiff_t stride, TCoeff* dst, int shift, int line, int iSkipLine2 )
{
  if( line < 4 )
  {
    fastFwdPelDCT2_neon<64>( src, stride, dst, shift, line, iSkipLine2 );
    return;
  }
  const int cutoff = 64 - iSkipLine2;
  if( line % 4 == 0 && ( cutoff == 4 || cutoff == 8 || cutoff == 16 || cutoff == 32 ) && shift > 0 && shift <= 31 )
  {
    fastFwdPel64Dct2TryI8mm( src, stride, dst, shift, line, iSkipLine2 );
  }
  else
  {
    fastFwdPelDCT2_neon<64>( src, stride, dst, shift, line, iSkipLine2 );
  }
}

} // namespace

template<>
void TCoeffOps::_initTCoeffOpsARM<I8MM>()
{
  fastFwdPel[ DCT2 ][ 3 ] = fastFwdPel16WithI8mm<DCT2>;
  fastFwdPel[ DST7 ][ 3 ] = fastFwdPel16WithI8mm<DST7>;
  fastFwdPel[ DCT8 ][ 3 ] = fastFwdPel16WithI8mm<DCT8>;
  fastFwdPel[ DCT2 ][ 4 ] = fastFwdPel32Dct2WithI8mm;
  fastFwdPel[ DST7 ][ 4 ] = fastFwdPel32WithI8mm<DST7>;
  fastFwdPel[ DCT8 ][ 4 ] = fastFwdPel32WithI8mm<DCT8>;
  fastFwdPel[ DCT2 ][ 5 ] = fastFwdPelDCT2_64WithI8mm;
}

} // namespace vvenc

#endif
