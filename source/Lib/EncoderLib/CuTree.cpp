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


/** \file     CuTree.cpp
    \brief    look-ahead stage for CU-tree adaptive quantization

    Implements the temporal dependency model (TPL) of
    J. Han, P. Wilkins, Y. Xu, J. Bankoski, "A quantitative approach to the temporal dependency in video coding",
    arXiv:2108.11586, 2021 (https://arxiv.org/abs/2108.11586). The equation numbers in the comments refer to it.
*/

// Portions of this file are ported from SVT-AV1-HDR (https://github.com/juliobbv-p/SVT-AV1-HDR, as carried in
// https://github.com/Uranite/svt-av1-tritium at 6ae295f8) and SVT-AV1-Essential
// (https://github.com/nekotrix/SVT-AV1-Essential at 9f7ebdc); the comments name the source file and lines of each
// part. The notices of those files:
//   rc_crf_cqp.c: Copyright(c) 2026 Meta Platforms, Inc. and affiliates.
//   src_ops_process.c: Copyright(c) 2019 Intel Corporation
// subject to the terms of the BSD 2 Clause License and the Alliance for Open Media Patent License 1.0
// (https://www.aomedia.org/license/software-license, https://www.aomedia.org/license/patent-license):
//   Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
//   following conditions are met:
//   1. Redistributions of source code must retain the above copyright notice, this list of conditions and the
//      following disclaimer.
//   2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
//      following disclaimer in the documentation and/or other materials provided with the distribution.
//   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
//   INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
//   DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
//   SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
//   SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
//   WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
//   USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//   rc_process.c: Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   initial_rc_process.c: Copyright(c) 2019 Intel Corporation
// subject to the terms of the BSD 3-Clause Clear License (https://www.aomedia.org/license; the conditions and
// disclaimer of this file's licence above) and the Alliance for Open Media Patent License 1.0
// (https://www.aomedia.org/license/patent-license).

#include "CuTree.h"
#include "GOPCfg.h"
#include "EncSlice.h"
#include "RateCtrl.h"
#include "CommonLib/Picture.h"
#include "Utilities/NoMallocThreadPool.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <vector>

//! \ingroup EncoderLib
//! \{

namespace vvenc {

static constexpr int MAX_BLK_SIZE = tplBlkSide( NUM_TPL_BLK_SIZES - 1 );   // largest analysis block, half resolution
static constexpr int MV_PREC      = 16;                    // motion vectors are in 1/16 sample, as in MCTF
// Resolutions of the motion search: half, quarter and eighth, with CuTreePicStrength down to 1/32. The search starts at
// the coarsest one with +-8 samples around zero, i.e. +-64 full-resolution samples with 3 levels and +-256 with 5. The
// key pictures are up to a GOP apart: motion out of reach makes them look unused, and their boost comes out too small.
static constexpr int MIN_LEVELS   = 3;
static constexpr int MAX_LEVELS   = 5;
static constexpr int NO_REF       = MAX_INT;
// Border of the half-resolution pictures. Motion search and prediction clamp reads that go beyond it.
static constexpr int LOWRES_PAD   = 32;
// CuTreePicStrength's picture offsets, see getPicQpOffset. MAX_LOG2_PIC_DEP caps log2( 1 + alpha ); the key pictures
// that most of the look-ahead copies from reach about 7. The dead zone and the knee were measured with strength 2.
static constexpr double MAX_LOG2_PIC_DEP        = 8.0;
static constexpr double INTER_PIC_DEP_DEAD_ZONE = 0.4;
static constexpr double INTRA_PIC_DEP_KNEE      = 4.4;
// CuTreePicStrength's noise floor: a picture MCTF does not filter is coded no finer than where the quantiser step is
// this many sigmas of the noise MCTF removes from the temporal-layer-2 pictures (the RMS of the filter's change, not the
// true noise; it grows with the filter strength). Below it the bits of grainy pictures explode for little gain: the
// knee was measured at 7.0-8.9 steps per sigma on film grain and sensor noise (old_town, meridian), while textured,
// clean or animated content lies above 10 at the same QPs (crowd, csgo, pedestrian, sintel) and is not touched.
static constexpr double NOISE_FLOOR_STEPS = 9.0;
// A change of content: the difference to the previous picture is this many times the difference before it. On the full
// size luma of the test clips: 4.4 to 36 at I pictures on a cut, at most 2.9 at the others. Below the floor (in 8-bit
// sample units) the previous difference counts as the floor: a static picture has next to none.
static constexpr double CONTENT_CHANGE_RATIO = 3.0;
static constexpr double CONTENT_CHANGE_FLOOR = 0.25;

enum CuTreePred : uint8_t
{
  CTP_INTRA = 0,
  CTP_L0    = 1,
  CTP_L1    = 2,
  CTP_BI    = 3
};

// Analysis data of one picture. Distortions are squared errors of full-resolution samples.
struct CuTree::Frame
{
  int                   poc       = 0;
  int                   codingNum = 0;
  int                   qp        = 0;       // the picture's QP from the temporal-layer cascade
  bool                  isIntra   = false;
  bool                  isIrap    = false;   // an IRAP picture (CRA or IDR), see xMarkRandomAccess
  bool                  isIdr     = false;   // an IDR picture, which removes every picture coded before it
  bool                  analysed  = false;
  bool                  hasImages = true;    // lowRes and recon are kept while other pictures can reference them
  int                   refPoc[2] = { NO_REF, NO_REF };
  int                   picQpOffset = 0;     // BIM 2's picture-level QP offset, see xSetPicQpOffsets
  double                diffToPrev = 0.0;    // mean absolute difference to the previous picture, in 8-bit sample units
  bool                  contentChange = false; // see CONTENT_CHANGE_RATIO
  PelStorage            lowRes[MAX_LEVELS];
  PelStorage            recon;               // half-resolution reconstruction at the picture's QP
  Array2D<MotionVector> mvs[2];              // half-resolution motion towards refPoc[0] and refPoc[1]
  std::vector<uint8_t>  predMode;
  std::vector<float>    distRec;             // distortion of the coded block, predicted from reconstructed references
  std::vector<float>    distSrc[2];          // the same with reference l replaced by its original
  std::vector<float>    deltaDist[2];        // extra distortion and rate caused by the coding error of reference l
  std::vector<float>    deltaRate[2];
  std::vector<double>   propDist;            // distortion and rate that later pictures owe to each block
  std::vector<double>   propRate;
};

// ====================================================================================================================
// Block helpers
// ====================================================================================================================

// The encoder's own (SIMD) Hadamard SATD of the difference between two analysis blocks.
struct BlockSatd
{
  FpDistFunc func;
  int        bitDepth;
  int        size;

  int operator()( const Pel* org, ptrdiff_t orgStride, const Pel* pred, ptrdiff_t predStride ) const
  {
    const DistParam dp( org, ( int ) orgStride, pred, ( int ) predStride, size, size, func, bitDepth, 0, COMP_Y );
    return ( int ) func( dp );
  }
};

template<int N>
void tplPredBlockCore( const Pel* src, ptrdiff_t srcStride, int fx, int fy, Pel* dst )
{
  for( int j = 0; j < N; j++ )
  {
    const Pel* row0 = src + j * srcStride;
    const Pel* row1 = row0 + srcStride;
    for( int i = 0; i < N; i++ )
    {
      const int top    = row0[i] * ( MV_PREC - fx ) + row0[i + 1] * fx;
      const int bottom = row1[i] * ( MV_PREC - fx ) + row1[i + 1] * fx;
      dst[j * N + i] = Pel( ( top * ( MV_PREC - fy ) + bottom * fy + 128 ) >> 8 );
    }
  }
}

template void tplPredBlockCore<8> ( const Pel* src, ptrdiff_t srcStride, int fx, int fy, Pel* dst );
template void tplPredBlockCore<16>( const Pel* src, ptrdiff_t srcStride, int fx, int fy, Pel* dst );

template<int BPU>
void tplUnitSumsCore( const double* propDist, const double* propRate, const float* distRec, ptrdiff_t stride,
                      int numUnits, double* propDistSum, double* propRateSum, double* distSum )
{
  for( int u = 0; u < numUnits; u++ )
  {
    double sumPropDist = 0.0, sumPropRate = 0.0, sumDist = 0.0;
    for( int y = 0; y < BPU; y++ )
    {
      for( int x = 0; x < BPU; x++ )
      {
        const ptrdiff_t idx = y * stride + u * BPU + x;
        sumPropDist += propDist[idx];
        sumPropRate += propRate[idx];
        sumDist     += distRec[idx];
      }
    }
    propDistSum[u] = sumPropDist;
    propRateSum[u] = sumPropRate;
    distSum[u]     = sumDist;
  }
}

template void tplUnitSumsCore<2>( const double*, const double*, const float*, ptrdiff_t, int, double*, double*, double* );
template void tplUnitSumsCore<4>( const double*, const double*, const float*, ptrdiff_t, int, double*, double*, double* );

// Whether the ( n + 1 )^2 reference samples of an n x n block at integer position ( x0, y0 ) lie inside the padded
// reference.
static bool insidePadded( const CPelBuf& ref, int x0, int y0, int n )
{
  return x0 >= -LOWRES_PAD && x0 + n <= ( int ) ref.width + LOWRES_PAD - 1 && y0 >= -LOWRES_PAD && y0 + n <= ( int ) ref.height + LOWRES_PAD - 1;
}

// Bilinear prediction of the n x n block at (x, y) displaced by mv (1/16 sample). Positions outside the padded
// reference repeat its edge, as the motion search does.
static void predictBlock( TplPredBlockFn predBlock, int n, const CPelBuf& ref, int x, int y, const MotionVector& mv, Pel* dst )
{
  const int fx = mv.x & ( MV_PREC - 1 );
  const int fy = mv.y & ( MV_PREC - 1 );
  const int x0 = x + ( mv.x >> 4 );
  const int y0 = y + ( mv.y >> 4 );
  const int minX = -LOWRES_PAD, maxX = ( int ) ref.width  + LOWRES_PAD - 1;
  const int minY = -LOWRES_PAD, maxY = ( int ) ref.height + LOWRES_PAD - 1;

  if( insidePadded( ref, x0, y0, n ) )
  {
    predBlock( ref.buf + y0 * ref.stride + x0, ref.stride, fx, fy, dst );
    return;
  }

  for( int j = 0; j < n; j++ )
  {
    const Pel* row0 = ref.buf + Clip3( minY, maxY, y0 + j     ) * ref.stride;
    const Pel* row1 = ref.buf + Clip3( minY, maxY, y0 + j + 1 ) * ref.stride;
    for( int i = 0; i < n; i++ )
    {
      const int c0 = Clip3( minX, maxX, x0 + i );
      const int c1 = Clip3( minX, maxX, x0 + i + 1 );
      const int top    = row0[c0] * ( MV_PREC - fx ) + row0[c1] * fx;
      const int bottom = row1[c0] * ( MV_PREC - fx ) + row1[c1] * fx;
      dst[j * n + i] = Pel( ( top * ( MV_PREC - fy ) + bottom * fy + 128 ) >> 8 );
    }
  }
}

// The best of DC, vertical, horizontal and planar prediction of an N x N block from the neighbouring source samples,
// by SATD. The size is a template parameter so that the loops over the block keep a constant trip count.
template<int N>
static void predictIntra( const CPelBuf& pic, int x, int y, int bitDepth, const BlockSatd& satd, Pel* bestPred )
{
  static constexpr int n = N, log2n = N == 16 ? 4 : 3;
  const Pel* org     = pic.buf + y * pic.stride + x;
  const bool hasTop  = y > 0;
  const bool hasLeft = x > 0;
  Pel top[n], left[n];
  Pel pred[n * n];

  int sum = 0;
  for( int i = 0; i < n; i++ )
  {
    top[i]  = hasTop  ? org[i - pic.stride]     : 0;
    left[i] = hasLeft ? org[i * pic.stride - 1] : 0;
    sum    += ( hasTop ? top[i] : 0 ) + ( hasLeft ? left[i] : 0 );
  }
  const int num = ( hasTop ? n : 0 ) + ( hasLeft ? n : 0 );

  int best = MAX_INT;
  auto keepBest = [&]()
  {
    const int cost = satd( org, pic.stride, pred, n );
    if( cost < best )
    {
      best = cost;
      std::copy_n( pred, n * n, bestPred );
    }
  };

  const Pel dc = num ? Pel( ( sum + ( num >> 1 ) ) / num ) : Pel( 1 << ( bitDepth - 1 ) );
  std::fill_n( pred, n * n, dc );
  keepBest();

  if( hasTop )
  {
    for( int j = 0; j < n; j++ ) std::copy_n( top, n, pred + j * n );
    keepBest();
  }
  if( hasLeft )
  {
    for( int j = 0; j < n; j++ ) std::fill_n( pred + j * n, n, left[j] );
    keepBest();
  }
  if( hasTop && hasLeft )
  {
    for( int j = 0; j < n; j++ )
    {
      for( int i = 0; i < n; i++ )
      {
        const int hor = ( n - 1 - i ) * left[j] + ( i + 1 ) * top[n - 1];
        const int ver = ( n - 1 - j ) * top[i]  + ( j + 1 ) * left[n - 1];
        pred[j * n + i] = Pel( ( hor + ver + n ) >> ( log2n + 1 ) );
      }
    }
    keepBest();
  }
}

// 8-point Hadamard butterflies on v[0], v[s], ..., v[7 s].
static void hadamard8( int32_t* v, int s )
{
  const int32_t a0 = v[0] + v[4 * s], a1 = v[s] + v[5 * s], a2 = v[2 * s] + v[6 * s], a3 = v[3 * s] + v[7 * s];
  const int32_t a4 = v[0] - v[4 * s], a5 = v[s] - v[5 * s], a6 = v[2 * s] - v[6 * s], a7 = v[3 * s] - v[7 * s];
  const int32_t b0 = a0 + a2, b1 = a1 + a3, b2 = a0 - a2, b3 = a1 - a3;
  const int32_t b4 = a4 + a6, b5 = a5 + a7, b6 = a4 - a6, b7 = a5 - a7;
  v[0] = b0 + b1; v[s] = b0 - b1; v[2 * s] = b2 + b3; v[3 * s] = b2 - b3;
  v[4 * s] = b4 + b5; v[5 * s] = b4 - b5; v[6 * s] = b6 + b7; v[7 * s] = b6 - b7;
}

// 16-point Hadamard butterflies: one stage across the two halves, then the 8-point transform of each half.
static void hadamard16( int32_t* v, int s )
{
  for( int i = 0; i < 8; i++ )
  {
    const int32_t a = v[i * s], b = v[( i + 8 ) * s];
    v[i * s]       = a + b;
    v[( i + 8 ) * s] = a - b;
  }
  hadamard8( v, s );
  hadamard8( v + 8 * s, s );
}

// The Hadamard butterflies of one row or column of an N x N analysis block.
template<int N>
static void hadamardBlk( int32_t* v, int s )
{
  if( N == 16 ) hadamard16( v, s );
  else          hadamard8 ( v, s );
}

// The scalar block coder. Integer Hadamard butterflies are exact in any order, so the SIMD versions give the
// same numbers.
template<int N>
void tplCodeBlockCore( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride,
                       const TplQuant& quant, int maxVal, int64_t& dist, int& bits )
{
  static constexpr int LOG2N = N == 16 ? 4 : 3;
  int32_t c[N * N];
  for( int y = 0; y < N; y++ )
  {
    for( int x = 0; x < N; x++ )
    {
      c[y * N + x] = org[y * orgStride + x] - pred[y * N + x];
    }
  }
  for( int y = 0; y < N; y++ ) hadamardBlk<N>( c + y * N, 1 );
  for( int x = 0; x < N; x++ ) hadamardBlk<N>( c + x, N );

  dist = 0;
  bits = 0;
  for( int i = 0; i < N * N; i++ )
  {
    const int32_t absCoeff = abs( c[i] );
    const int32_t level    = ( absCoeff * quant.scale + quant.round ) >> 16;
    const int32_t absDeq   = ( level * quant.deqStep + 8 ) >> 4;
    const int64_t err      = absCoeff - absDeq;
    dist += err * err;
    bits += level > 0 ? 2 * floorLog2( level ) + 3 : 0;
    c[i]  = c[i] < 0 ? -absDeq : absDeq;
  }

  if( recon )
  {
    // the unnormalised transform applied twice scales by N^2
    for( int y = 0; y < N; y++ ) hadamardBlk<N>( c + y * N, 1 );
    for( int x = 0; x < N; x++ ) hadamardBlk<N>( c + x, N );
    for( int y = 0; y < N; y++ )
    {
      for( int x = 0; x < N; x++ )
      {
        const int32_t res = ( c[y * N + x] + ( 1 << ( 2 * LOG2N - 1 ) ) ) >> ( 2 * LOG2N );
        recon[y * reconStride + x] = Pel( Clip3( 0, maxVal, pred[y * N + x] + res ) );
      }
    }
  }
}

template void tplCodeBlockCore<8> ( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride,
                                    const TplQuant& quant, int maxVal, int64_t& dist, int& bits );
template void tplCodeBlockCore<16>( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride,
                                    const TplQuant& quant, int maxVal, int64_t& dist, int& bits );

// Codes a half-resolution residual block the way TPL does with a Walsh-Hadamard transform. Distortion and rate are
// scaled to the full-resolution block it stands for, twice as wide and high: its low frequencies have twice the
// coefficient amplitude, so the step is halved and the squared error counts four times.
struct BlockCoder
{
  TplCodeBlockFn codeBlock;
  int            size;
  TplQuant       quant;

  // step of the orthonormal half-resolution coefficients, dead-zone rounding offset below one half
  BlockCoder( TplCodeBlockFn fn, int n, double step, double deadZone ) : codeBlock( fn ), size( n )
  {
    const double unnormStep = step * n;
    quant.scale   = int32_t( std::lround( 65536.0 / unnormStep ) );
    quant.round   = int32_t( std::lround( 65536.0 * deadZone ) );
    quant.deqStep = int32_t( std::lround( 16.0 * unnormStep ) );
  }

  struct Result
  {
    double dist;      // squared error, full-resolution scale
    double rate;      // estimated bits
  };

  Result code( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride, int maxVal ) const
  {
    int64_t dist = 0;
    int     bits = 0;
    codeBlock( org, orgStride, pred, recon, reconStride, quant, maxVal, dist, bits );
    // unnormalised domain: size^2 times the sample error; full resolution: 4 times the half-resolution error
    return { double( dist ) / ( size * size / 4 ), double( bits ) };
  }
};

// Quantization step and Lagrange multiplier of a QP, in sample units of the internal bit depth.
static double qpToStep( int qp, int bitDepth )
{
  return std::pow( 2.0, ( qp - 4 ) / 6.0 ) * double( 1 << ( bitDepth - 8 ) );
}

static double qpToLambda( int qp, int bitDepth )
{
  return 0.57 * std::pow( 2.0, ( qp - 12 ) / 3.0 ) * double( 1 << ( 2 * ( bitDepth - 8 ) ) );
}

// The rate a block passes on for its own propagated rate R_prop: log2( 2^(2 R_prop) / ( r * 2^(2 R_prop) + 1 - r ) ),
// r = D_src / D_rec in [0, 1]. From R_prop = 512 bits on, 2^(2 R_prop) overflows to infinity and the expression
// becomes NaN (inf / inf, or 0 * inf for r = 0). The same value is -log2( r + ( 1 - r ) * 2^(-2 R_prop) ), in which
// 2^(-2 R_prop) <= 2^-1024 is far below double precision (a positive r is at least 1/64 / D_rec), so it is
// -log2( r ), or 2 R_prop for r = 0.
static double propagatedRate( double propRate, double growth, double srcRatio )
{
  if( std::isfinite( growth ) )
  {
    return std::log2( growth / ( srcRatio * growth + 1.0 - srcRatio ) );
  }
  return srcRatio > 0.0 ? -std::log2( srcRatio ) : 2.0 * propRate;
}

// ====================================================================================================================
// Stage
// ====================================================================================================================

CuTree::CuTree()
  : m_codeBlock    { tplCodeBlockCore<8>, tplCodeBlockCore<16> }
  , m_predBlock    { tplPredBlockCore<8>, tplPredBlockCore<16> }
  , m_predError    { nullptr, nullptr }
  , m_unitSums     { tplUnitSumsCore<4>, tplUnitSumsCore<2> }
  , m_encCfg       ( nullptr )
  , m_rateCtrl     ( nullptr )
  , m_threadPool   ( nullptr )
  , m_motionSearch ( true )
  , m_hadFunc      ( nullptr )
  , m_lookAheadPics( 0 )
  , m_blkSizeIdx   ( TPL_BLK_8 )
  , m_blkSize      ( 8 )
  , m_blkWidth     ( 0 )
  , m_blkHeight    ( 0 )
  , m_numLevels    ( MIN_LEVELS )
  , m_qpBDOffset   ( 0 )
  , m_analysisQP   ( 0 )
  , m_lambdaLeaf   ( 0.0 )
  , m_noiseVar     ( -1.0 )
{
}

CuTree::~CuTree()
{
}

int CuTree::getNumLookAheadPics( const VVEncCfg& encCfg )
{
  // the key picture of a GOP is referenced by the whole next GOP
  return encCfg.m_GOPSize;
}

void CuTree::init( const VVEncCfg& encCfg, const RateCtrl* rateCtrl, NoMallocThreadPool* threadPool )
{
  m_encCfg        = &encCfg;
  m_rateCtrl      = rateCtrl;
  m_threadPool    = threadPool;
  m_lookAheadPics = getNumLookAheadPics( encCfg );
  // the configured size is that of the full-resolution block, 16 or 32
  m_blkSizeIdx    = encCfg.m_cuTreeBlockSize == 32 ? TPL_BLK_16 : TPL_BLK_8;
  m_blkSize       = tplBlkSide( m_blkSizeIdx );
  m_blkWidth      = ( encCfg.m_PadSourceWidth  / 2 ) / m_blkSize;
  m_blkHeight     = ( encCfg.m_PadSourceHeight / 2 ) / m_blkSize;
  m_numLevels     = MIN_LEVELS;
  if( encCfg.m_cuTreePicScale > 0.0 )
  {
    // more levels as long as the next one holds a block; level l has 1/2^( l + 1 ) of the full resolution
    const int minSide = std::min( encCfg.m_PadSourceWidth, encCfg.m_PadSourceHeight );
    while( m_numLevels < MAX_LEVELS && ( minSide >> ( m_numLevels + 1 ) ) >= m_blkSize )
    {
      m_numLevels++;
    }
  }
  m_qpBDOffset    = 6 * ( encCfg.m_internalBitDepth[CH_L] - 8 );
  m_motionSearch.initSearch( encCfg, threadPool );
#if defined( TARGET_SIMD_X86 ) && ENABLE_SIMD_OPT
  initCuTree_X86();
#endif
#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT
  initCuTreeARM();
#endif
  m_rdCost.create();
  // the Hadamard SATD of the block size; setDistParam picks it by the block width
  const CPelBuf blk( nullptr, m_blkSize, m_blkSize );
  m_hadFunc       = m_rdCost.setDistParam( blk, blk, encCfg.m_internalBitDepth[CH_L], DF_HAD ).distFunc;

  xSetAnalysisQP( encCfg.m_QP );
}

// Sets the QP the analysis codes at: each picture at the QP the QP cascade gives it for this QP (xAnalyse).
void CuTree::xSetAnalysisQP( int qp )
{
  const VVEncCfg& encCfg = *m_encCfg;
  m_analysisQP = qp;

  // TPL weighs rate with the Lagrange multiplier of the unreferenced pictures in the QP cascade, the top temporal layer.
  // The analysis keeps the cascade's QPs (of the coding QP) also with CuTreePicStrength, which codes these pictures at
  // the coding QP; its strength is tuned for this operating point.
  m_lambdaLeaf = qpToLambda( getUnreferencedPicQP( encCfg, m_analysisQP ), encCfg.m_internalBitDepth[CH_L] );
}

// The rows of one xForEachRow call, shared by the stage thread and the helper tasks. A helper that starts after
// the call has returned still holds them and finds no row left.
struct CuTreeRows
{
  std::atomic<int>                  next{ 0 };
  int                               done    = 0;   // rows finished, guarded by mutex
  int                               numRows = 0;
  const std::function<void( int )>* fn      = nullptr;
  std::mutex                        mutex;
  std::condition_variable           allDone;

  void work()
  {
    for( int row = next++; row < numRows; row = next++ )
    {
      ( *fn )( row );
      std::lock_guard<std::mutex> lock( mutex );
      if( ++done == numRows )
      {
        allDone.notify_one();
      }
    }
  }

  void waitAllDone()
  {
    std::unique_lock<std::mutex> lock( mutex );
    allDone.wait( lock, [this] { return done == numRows; } );
  }
};

// Runs fn( row ) for rows 0 .. numRows - 1. The stage thread works through the rows itself and workers of the
// thread pool join in when they are free. Waiting for row tasks instead stalled the stage thread, and with it the
// stages before the encoder, behind the encoder's queued CTU tasks. Rows write disjoint data, so the result does
// not depend on which thread runs which row.
void CuTree::xForEachRow( int numRows, const std::function<void( int )>& fn ) const
{
  auto rows     = std::make_shared<CuTreeRows>();
  rows->numRows = numRows;
  rows->fn      = &fn;

  const int numHelpers = m_threadPool ? std::min( m_threadPool->numThreads(), numRows - 1 ) : 0;
  for( int i = 0; i < numHelpers; i++ )
  {
    m_threadPool->addBarrierTask( []( int, void* param )
    {
      std::unique_ptr<std::shared_ptr<CuTreeRows>> held( static_cast<std::shared_ptr<CuTreeRows>*>( param ) );
      ( *held )->work();
      return true;
    }, new std::shared_ptr<CuTreeRows>( rows ) );
  }
  rows->work();
  pollStartStage();
  rows->waitAllDone(); // for the rows helpers took and still run
}

// Halves the luma resolution with 2x2 averages and pads the result.
void CuTree::xDownsample( const PelStorage& src, PelStorage& dst ) const
{
  const CPelBuf in      = src.Y();
  const int width       = in.width / 2;
  const int height      = in.height / 2;
  const int rowsPerTask = 16;
  dst.create( CHROMA_400, Area( 0, 0, width, height ), 0, LOWRES_PAD );
  const PelBuf out      = dst.Y();

  xForEachRow( ( height + rowsPerTask - 1 ) / rowsPerTask, [&]( int task )
  {
    const int y = task * rowsPerTask;
    g_pelBufOP.downsample2x2( in.buf + 2 * y * in.stride, in.stride, out.buf + y * out.stride, out.stride, width,
                              std::min( rowsPerTask, height - y ) );
  } );
  dst.extendBorderPel( LOWRES_PAD, LOWRES_PAD );
}

void CuTree::initPicture( Picture* pic )
{
  std::unique_ptr<Frame> frame( new Frame );
  frame->poc       = pic->poc;
  frame->codingNum = pic->gopEntry->m_codingNum;

  // With CuTreePicStrength the analysis reads what the encoder codes: MCTF's filtered picture where MCTF filtered it.
  // On grain and sensor noise the originals make later pictures look poorly predicted from the key pictures, so the
  // dependency of the keys, and with it their boost, came out too small. SVT-AV1-HDR's TPL reads its
  // temporally filtered pictures as well (src_ops_process.c 571, 597).
  const bool filtered = ( m_encCfg->m_cuTreePicScale > 0.0 || m_encCfg->useTplQps() ) && pic->getFilteredOrigBuffer().valid();
  xDownsample( filtered ? pic->getFilteredOrigBuffer() : pic->getOrigBuffer(), frame->lowRes[0] );
  for( int level = 1; level < m_numLevels; level++ )
  {
    xDownsample( frame->lowRes[level - 1], frame->lowRes[level] );
  }

  if( m_encCfg->m_cuTreePicScale > 0.0 && ! m_frames.empty() && m_frames.rbegin()->first == pic->poc - 1 && m_frames.rbegin()->second->hasImages )
  {
    const Frame& prev = *m_frames.rbegin()->second;
    frame->diffToPrev    = xMeanAbsDiff( frame->lowRes[1], prev.lowRes[1] );
    frame->contentChange = frame->diffToPrev > CONTENT_CHANGE_RATIO * std::max( prev.diffToPrev, CONTENT_CHANGE_FLOOR );
  }
  m_frames[pic->poc] = std::move( frame );
}

double CuTree::xMeanAbsDiff( const PelStorage& a, const PelStorage& b ) const
{
  const CPelBuf picA = a.Y();
  const CPelBuf picB = b.Y();
  int64_t sum = 0;
  for( int y = 0; y < int( picA.height ); y++ )
  {
    const Pel* rowA = picA.bufAt( 0, y );
    const Pel* rowB = picB.bufAt( 0, y );
    for( int x = 0; x < int( picA.width ); x++ )
    {
      sum += std::abs( rowA[x] - rowB[x] );
    }
  }
  const double scaleTo8Bit = 1.0 / double( 1 << ( m_encCfg->m_internalBitDepth[CH_L] - 8 ) );
  return scaleTo8Bit * double( sum ) / double( picA.width * picA.height );
}

void CuTree::processPictures( const PicList& picList, AccessUnitList& auList, PicList& doneList, PicList& freeList )
{
  int batchEndPoc = 0;
  if( picList.empty() || ! xIsBatchReady( picList, batchEndPoc ) )
  {
    return;
  }

  xMarkRandomAccess( picList );

  // Every picture is coded from reconstructed references, so the references go first: analyse in coding order.
  const bool flush = picList.back()->isFlush;

  // CuTreePicStrength with look-ahead rate control: the coding QP is a guess made before the first picture (on static
  // content 10 QP above the QPs then coded), and the picture offsets depend on the analysis QP, so the analysis follows
  // the rate control's base QP. That comes from the pre-analysis encoder's statistics, and this stage runs before
  // that encoder: it asks for the pictures up to two GOPs before the batch, which that encoder has coded whenever a
  // batch is ready (it lags by less than two GOPs: it starts a picture per call while it holds more than a GOP, and
  // a batch needs as many calls as it has pictures), so the result does not depend on timing. Not at flush, where
  // the batches follow without it coding. Pictures analysed with an earlier batch's look-ahead keep its QP.
  if( m_encCfg->m_cuTreePicScale > 0.0 && m_encCfg->m_LookAhead && m_encCfg->m_RCTargetBitrate > 0 && ! flush )
  {
    const int baseQP = m_rateCtrl->getLookAheadBaseQP( picList.front()->poc - 2 * m_encCfg->m_GOPSize );
    if( baseQP >= 0 )
    {
      // the base QP is a configured QP, the analysis runs at the coding QP for it
      xSetAnalysisQP( getCodingQP( *m_encCfg, baseQP ) );
    }
  }
  std::vector<Picture*> codingOrder( picList.begin(), picList.end() );
  std::sort( codingOrder.begin(), codingOrder.end(), []( const Picture* a, const Picture* b ) { return a->gopEntry->m_codingNum < b->gopEntry->m_codingNum; } );
  for( auto pic : codingOrder )
  {
    Frame* frame = xFindFrame( pic->poc );
    if( frame->analysed )
    {
      continue;
    }
    pollStartStage();
    xAnalyse( *frame, pic, flush );

    // In a hierarchical GOP the top temporal layer is never referenced, its pictures are not needed any more.
    if( frame->analysed && m_encCfg->m_maxTLayer > 0 && pic->gopEntry->m_temporalId >= m_encCfg->m_maxTLayer )
    {
      for( auto& level : frame->lowRes ) level.destroy();
      frame->recon.destroy();
      frame->hasImages = false;
    }
  }

  xPropagate( picList.front()->poc );
  xSetPicQpOffsets( codingOrder, batchEndPoc );

  // the noise estimate of the batch's MCTF-filtered temporal-layer-2 pictures for the noise floor (the previous
  // batch's if it has none); the batch is processed sequentially, so the value does not depend on the threads
  double noiseSum = 0.0;
  int    noiseNum = 0;
  for( auto pic : picList )
  {
    if( pic->poc <= batchEndPoc && pic->m_picShared->m_mctfNoiseVar >= 0.0 )
    {
      noiseSum += pic->m_picShared->m_mctfNoiseVar;
      noiseNum += 1;
    }
  }
  if( noiseNum > 0 )
  {
    m_noiseVar = noiseSum / noiseNum;
  }

  for( auto pic : picList )
  {
    if( pic->poc > batchEndPoc )
    {
      break;
    }
    xSetQpOffsets( *xFindFrame( pic->poc ), pic );
    doneList.push_back( pic );
    freeList.push_back( pic );
  }

  // Keep the pictures from the batch's last one on, which the next GOP references, and every picture a cached
  // later picture references. Pictures not analysed yet take their first usable reference from the batch's last
  // picture on (an IDR or IRAP that removes a list entry removes the deeper, older entries too, and after an IDR
  // dropped as coded later, the next entries lie within the GOP).
  int oldestPocNeeded = batchEndPoc;
  for( auto itr = m_frames.upper_bound( batchEndPoc ); itr != m_frames.end(); itr++ )
  {
    for( int refPoc : itr->second->refPoc )
    {
      if( refPoc != NO_REF ) oldestPocNeeded = std::min( oldestPocNeeded, refPoc );
    }
  }
  const auto eraseEnd = m_frames.lower_bound( oldestPocNeeded );
  for( auto itr = m_frames.begin(); itr != eraseEnd; itr++ )
  {
    // the random access points coded last stay known after their analysis data is gone (xGetRefContext); IRAP
    // pictures are coded in POC order
    const Frame& frame = *itr->second;
    if( frame.isIrap ) m_lastErasedIrap = { frame.poc, frame.codingNum };
    if( frame.isIdr  ) m_lastErasedIdr  = { frame.poc, frame.codingNum };
  }
  m_frames.erase( m_frames.begin(), eraseEnd );
}

// Marks the IRAP and IDR pictures as EncGOP::xGetNalUnitType will code them (GOPCfg::isCodedAsIdr). A start-of-intra
// picture is an IRAP. Re-read on every call: at the end of the sequence fixStartOfLastGop can make a picture the start
// of an intra period.
void CuTree::xMarkRandomAccess( const PicList& picList )
{
  const bool cra = m_encCfg->m_DecodingRefreshType == VVENC_DRT_CRA
                || m_encCfg->m_DecodingRefreshType == VVENC_DRT_CRA_CRE;
  for( auto pic : picList )
  {
    Frame& frame = *xFindFrame( pic->poc );
    frame.isIrap = pic->gopEntry->m_isStartOfIntra || ( m_encCfg->m_poc0idr && pic->poc == 0 );
  }
  bool idrAbove0 = m_lastErasedIdr.poc > 0;
  for( auto& entry : m_frames )
  {
    Frame& frame = *entry.second;
    frame.isIdr  = GOPCfg::isCodedAsIdr( frame.isIrap, frame.poc, cra, m_encCfg->m_poc0idr, idrAbove0 );
  }
}

// The IDR and IRAP pictures that decide which references the picture can use (see refState).
void CuTree::xGetRefContext( const Frame& cur, bool flush, RefContext& ctx ) const
{
  ctx.poc       = cur.poc;
  ctx.codingNum = cur.codingNum;
  ctx.lastPoc   = m_frames.rbegin()->first;
  ctx.flush     = flush;
  // the erased pictures have lower POCs than every cached one and were coded before every picture still to analyse
  ctx.idr       = m_lastErasedIdr;
  ctx.irap      = m_lastErasedIrap;
  for( auto& entry : m_frames )
  {
    const Frame& f = *entry.second;
    if( f.codingNum >= cur.codingNum )
    {
      continue;
    }
    if( f.isIdr && f.codingNum > ctx.idr.codingNum )
    {
      ctx.idr = { f.poc, f.codingNum };
    }
    if( f.isIrap && f.poc < cur.poc && f.codingNum > ctx.irap.codingNum )
    {
      ctx.irap = { f.poc, f.codingNum };
    }
  }
}

// Whether a reference picture can be used by a picture, following how the encoder builds its reference lists
// (Slice::createExplicitReferencePictureSetFromReference after the reference marking of
// Slice::setDecodingRefreshMarking): a picture that does not exist (POC below 0, or past the end of the sequence) or is
// coded after the picture is missing; an IDR removes every picture coded before it; and once a picture follows an IRAP
// (CRA or IDR) in POC order, the pictures before that IRAP are removed too. refCodingNum is -1 for a picture no longer
// cached. Long-term references and DRAP, which vvenc does not use, are not considered.
CuTree::RefState CuTree::refState( int refPoc, int refCodingNum, const RefContext& ctx )
{
  if( refPoc < 0 )
  {
    return RefState::MISSING;
  }
  if( refPoc > ctx.lastPoc )
  {
    return ctx.flush ? RefState::MISSING : RefState::NOT_ARRIVED;
  }
  if( refCodingNum >= 0 )
  {
    if( refCodingNum > ctx.codingNum || refCodingNum < ctx.idr.codingNum )
    {
      return RefState::MISSING;
    }
  }
  else if( refPoc < ctx.idr.poc )
  {
    // no longer cached: below the IDR it was coded before it (the RADL pictures of an IDR are all analysed in the
    // IDR's batch, before any of them can be erased)
    return RefState::MISSING;
  }
  if( refPoc < ctx.irap.poc )
  {
    return RefState::MISSING;
  }
  return RefState::AVAILABLE;
}

// The first entry of each reference list as the encoder builds it from the GOP entry: the first usable entry of the
// list, an empty L0 taking the first usable L1 entry and an empty L1 the first usable L0 entry; L1 only for B slices.
// codingNumOf gives a picture's coding number, -1 if it is no longer cached. Returns false if an entry has not arrived
// yet, so the picture has to be analysed later. refPoc[1] is NO_REF where L1 would only repeat L0 (uni-prediction).
bool CuTree::selectRefs( const GOPEntry& gopEntry, const RefContext& ctx, const std::function<int( int )>& codingNumOf,
                         int refPoc[2] )
{
  const bool usesL1 = gopEntry.m_sliceType == 'B' && gopEntry.m_numRefPicsActive[1] > 0;
  int first[2] = { NO_REF, NO_REF };
  for( int l = 0; l < 2; l++ )
  {
    if( l == 1 && ! usesL1 && first[0] != NO_REF )
    {
      break; // L1 is needed only by B slices, or to fill an empty L0
    }
    for( int k = 0; k < gopEntry.m_numRefPics[l]; k++ )
    {
      const int poc = ctx.poc - gopEntry.m_deltaRefPics[l][k];
      const RefState state = refState( poc, codingNumOf( poc ), ctx );
      if( state == RefState::NOT_ARRIVED )
      {
        return false;
      }
      if( state == RefState::AVAILABLE )
      {
        first[l] = poc;
        break;
      }
    }
  }
  refPoc[0] = first[0] != NO_REF ? first[0] : first[1];
  refPoc[1] = ! usesL1 ? NO_REF : first[1] != NO_REF ? first[1] : first[0];
  if( refPoc[1] == refPoc[0] )
  {
    refPoc[1] = NO_REF;
  }
  return true;
}

// A batch is the pictures of the GOP that comes next. It is ready when that GOP and the look-ahead after it
// have arrived, or when the encoder is flushed.
bool CuTree::xIsBatchReady( const PicList& picList, int& batchEndPoc ) const
{
  const int  gopNum = picList.front()->gopEntry->m_gopNum;
  const bool flush  = picList.back()->isFlush;
  bool gopComplete  = false;

  batchEndPoc = picList.front()->poc;
  for( auto pic : picList )
  {
    if( pic->gopEntry->m_gopNum != gopNum )
    {
      gopComplete = true;
      break;
    }
    batchEndPoc = pic->poc;
  }

  return flush || ( gopComplete && picList.back()->poc >= batchEndPoc + m_lookAheadPics );
}

CuTree::Frame* CuTree::xFindFrame( int poc ) const
{
  auto itr = m_frames.find( poc );
  return itr == m_frames.end() ? nullptr : itr->second.get();
}

// Codes every block of the picture as TPL does: picks intra, L0, L1 or bi-prediction by rate-distortion cost with
// the original references, then codes the chosen mode with the reconstructed references and keeps the
// reconstruction for the pictures that reference this one (Han et al., Eqs. 6 to 11).
void CuTree::xAnalyse( Frame& frame, Picture* pic, bool flush )
{
  const GOPEntry& gopEntry = *pic->gopEntry;
  const int bitDepth       = m_encCfg->m_internalBitDepth[CH_L];
  const int maxVal         = ( 1 << bitDepth ) - 1;
  const int numBlocks      = m_blkWidth * m_blkHeight;

  frame.isIntra   = gopEntry.m_sliceType == 'I';
  frame.qp        = Clip3( -m_qpBDOffset, MAX_QP, getCascadeQP( *m_encCfg, gopEntry, frame.isIntra, m_analysisQP, m_qpBDOffset ) );

  // the first reference picture of each list as the encoder will use it, which must be reconstructed already
  Frame* refs[2] = { nullptr, nullptr };
  if( ! frame.isIntra )
  {
    RefContext ctx;
    xGetRefContext( frame, flush, ctx );
    auto codingNumOf = [this]( int poc ) { const Frame* f = xFindFrame( poc ); return f ? f->codingNum : -1; };
    int refPoc[2];
    if( ! selectRefs( gopEntry, ctx, codingNumOf, refPoc ) )
    {
      return; // a reference has not arrived yet, analyse the picture later
    }
    for( int l = 0; l < 2; l++ )
    {
      if( refPoc[l] == NO_REF )
      {
        continue;
      }
      refs[l] = xFindFrame( refPoc[l] );
      CHECK( ! refs[l], "CU tree: the analysis data of a usable reference picture is gone" );
      if( ! refs[l]->hasImages )
      {
        refs[l] = nullptr; // not expected: only unreferenced pictures drop their images
      }
      else if( ! refs[l]->analysed )
      {
        return; // the reference is not reconstructed yet
      }
    }
    for( int l = 0; l < 2; l++ )
    {
      frame.refPoc[l] = refs[l] ? refPoc[l] : NO_REF;
    }
  }
  for( int l = 0; l < 2; l++ )
  {
    if( refs[l] )
    {
      xEstimateMotion( frame, *refs[l], frame.mvs[l] );
    }
  }

  // samples outside the block grid keep their source values
  const CPelBuf org = frame.lowRes[0].Y();
  frame.recon.create( CHROMA_400, Area( 0, 0, org.width, org.height ), 0, LOWRES_PAD );
  frame.recon.Y().copyFrom( org );
  frame.predMode.assign( numBlocks, CTP_INTRA );
  frame.distRec.assign( numBlocks, 0.f );
  for( int l = 0; l < 2; l++ )
  {
    frame.distSrc  [l].assign( numBlocks, 0.f );
    frame.deltaDist[l].assign( numBlocks, 0.f );
    frame.deltaRate[l].assign( numBlocks, 0.f );
  }

  const int            n         = m_blkSize;
  const TplPredBlockFn predBlock = m_predBlock[m_blkSizeIdx];
  const BlockSatd      satd      = { m_hadFunc, bitDepth, n };
  const double         step      = qpToStep( frame.qp, bitDepth ) / 2;
  const double         lambda    = qpToLambda( frame.qp, bitDepth );
  // rounding offsets of HM's quantizer without RDOQ
  const BlockCoder     intraCoder( m_codeBlock[m_blkSizeIdx], n, step, 1.0 / 3 );
  const BlockCoder     interCoder( m_codeBlock[m_blkSizeIdx], n, step, 1.0 / 6 );
  const PelBuf         recon     = frame.recon.Y();

  xForEachRow( m_blkHeight, [&]( int by )
  {
    Pel predSrc[2][MAX_BLK_SIZE * MAX_BLK_SIZE], predRec[2][MAX_BLK_SIZE * MAX_BLK_SIZE];
    Pel pred[MAX_BLK_SIZE * MAX_BLK_SIZE], predIntra[MAX_BLK_SIZE * MAX_BLK_SIZE];

    for( int bx = 0; bx < m_blkWidth; bx++ )
    {
      const int  idx    = by * m_blkWidth + bx;
      const int  x      = bx * n, y = by * n;
      const Pel* orgBlk = org.buf + y * org.stride + x;
      Pel*       recBlk = recon.buf + y * recon.stride + x;
      auto cost = [&]( const BlockCoder::Result& r ) { return r.dist + lambda * r.rate; };

      if( n == 16 ) predictIntra<16>( org, x, y, bitDepth, satd, predIntra );
      else          predictIntra<8> ( org, x, y, bitDepth, satd, predIntra );
      const BlockCoder::Result intra = intraCoder.code( orgBlk, org.stride, predIntra, nullptr, 0, maxVal );

      // mode decision with the original references
      int    bestMode = CTP_INTRA;
      double bestCost = cost( intra );
      BlockCoder::Result src[2] = {};
      for( int l = 0; l < 2; l++ )
      {
        if( ! refs[l] ) continue;
        predictBlock( predBlock, n, refs[l]->lowRes[0].Y(), x, y, frame.mvs[l].get( bx, by ), predSrc[l] );
        src[l] = interCoder.code( orgBlk, org.stride, predSrc[l], nullptr, 0, maxVal );
        if( cost( src[l] ) < bestCost )
        {
          bestCost = cost( src[l] );
          bestMode = l == 0 ? CTP_L0 : CTP_L1;
        }
      }
      if( refs[0] && refs[1] )
      {
        for( int i = 0; i < n * n; i++ ) pred[i] = Pel( ( predSrc[0][i] + predSrc[1][i] + 1 ) >> 1 );
        const BlockCoder::Result srcBi = interCoder.code( orgBlk, org.stride, pred, nullptr, 0, maxVal );
        if( cost( srcBi ) < bestCost )
        {
          bestCost = cost( srcBi );
          bestMode = CTP_BI;
        }
      }
      frame.predMode[idx] = uint8_t( bestMode );

      if( bestMode == CTP_INTRA )
      {
        // intra cuts the dependency
        frame.distRec[idx] = float( intraCoder.code( orgBlk, org.stride, predIntra, recBlk, recon.stride, maxVal ).dist );
        continue;
      }

      // code the chosen mode from the reconstructed references
      for( int l = 0; l < 2; l++ )
      {
        if( refs[l] ) predictBlock( predBlock, n, refs[l]->recon.Y(), x, y, frame.mvs[l].get( bx, by ), predRec[l] );
      }
      if( bestMode != CTP_BI )
      {
        const int l = bestMode == CTP_L0 ? 0 : 1;
        const BlockCoder::Result rec = interCoder.code( orgBlk, org.stride, predRec[l], recBlk, recon.stride, maxVal );
        frame.distRec  [idx]    = float( rec.dist );
        frame.distSrc  [l][idx] = float( std::min( src[l].dist, rec.dist ) );
        frame.deltaDist[l][idx] = float( std::max( 0.0, rec.dist - src[l].dist ) );
        frame.deltaRate[l][idx] = float( std::max( 0.0, rec.rate - src[l].rate ) );
        continue;
      }

      // bi-prediction: the dependency on each reference is measured by keeping the other one reconstructed
      for( int i = 0; i < n * n; i++ ) pred[i] = Pel( ( predRec[0][i] + predRec[1][i] + 1 ) >> 1 );
      const BlockCoder::Result rec = interCoder.code( orgBlk, org.stride, pred, recBlk, recon.stride, maxVal );
      frame.distRec[idx] = float( rec.dist );
      for( int l = 0; l < 2; l++ )
      {
        const Pel* other = predRec[1 - l];
        for( int i = 0; i < n * n; i++ ) pred[i] = Pel( ( predSrc[l][i] + other[i] + 1 ) >> 1 );
        const BlockCoder::Result mixed = interCoder.code( orgBlk, org.stride, pred, nullptr, 0, maxVal );
        frame.distSrc  [l][idx] = float( std::min( mixed.dist, rec.dist ) );
        frame.deltaDist[l][idx] = float( std::max( 0.0, rec.dist - mixed.dist ) );
        frame.deltaRate[l][idx] = float( std::max( 0.0, rec.rate - mixed.rate ) );
      }
    }
  } );

  frame.recon.extendBorderPel( LOWRES_PAD, LOWRES_PAD );
  frame.propDist.assign( numBlocks, 0.0 );
  frame.propRate.assign( numBlocks, 0.0 );
  frame.analysed = true;
}

// Hierarchical motion search: MCTF's integer search of 2N x 2N blocks at the coarsest resolution, refined by
// xSearchInteger at the finer ones, then the N x N analysis blocks to quarter sample by xSearchFractional. MCTF's search
// also runs at eighth resolution when that is not the coarsest: small objects vanish at 1/16 and 1/32.
void CuTree::xEstimateMotion( const Frame& cur, const Frame& ref, Array2D<MotionVector>& mvs ) const
{
  const int searchSize = 2 * m_blkSize;
  Array2D<MotionVector> integerMvs[MAX_LEVELS];

  for( int level = m_numLevels - 1; level >= 0; level-- )
  {
    const CPelBuf picLevel = cur.lowRes[level].Y();
    integerMvs[level].allocate( picLevel.width / searchSize + 1, picLevel.height / searchSize + 1 );
    if( level == m_numLevels - 1 )
    {
      m_motionSearch.motionEstimationLuma( integerMvs[level], cur.lowRes[level], ref.lowRes[level], LOWRES_PAD, searchSize, nullptr, 2 );
    }
    else if( level == MIN_LEVELS - 1 )
    {
      Array2D<MotionVector> zeroCentred( integerMvs[level].w(), integerMvs[level].h() );
      m_motionSearch.motionEstimationLuma( zeroCentred, cur.lowRes[level], ref.lowRes[level], LOWRES_PAD, searchSize, nullptr, 2 );
      xSearchInteger( cur.lowRes[level], ref.lowRes[level], integerMvs[level + 1], &zeroCentred, integerMvs[level] );
    }
    else
    {
      xSearchInteger( cur.lowRes[level], ref.lowRes[level], integerMvs[level + 1], nullptr, integerMvs[level] );
    }
  }

  const CPelBuf pic = cur.lowRes[0].Y();
  mvs.allocate( pic.width / m_blkSize + 1, pic.height / m_blkSize + 1 );
  xSearchFractional( cur, ref, integerMvs[0], mvs );
}

// The positions one block's motion search has checked. Checking a position again cannot change the result: its error
// is the same, and only a smaller error replaces the best. Neighbouring blocks often share a vector, and the
// refinement steps come back to positions checked before, so the searches skip them.
class CheckedPositions
{
public:
  // Records the position; false when it was checked before.
  bool add( int x, int y )
  {
    for( int i = 0; i < m_num; i++ )
    {
      if( m_x[i] == x && m_y[i] == y )
      {
        return false;
      }
    }
    if( m_num < CAPACITY ) // more positions than any search checks, see xSearchInteger
    {
      m_x[m_num]   = x;
      m_y[m_num++] = y;
    }
    return true;
  }

private:
  static constexpr int CAPACITY = 48;
  int m_x[CAPACITY], m_y[CAPACITY];
  int m_num = 0;
};

// Integer motion of the 2N x 2N blocks of a level from the coarser level: the best of the parent's and its
// neighbours' vectors (doubled), zero and, if given, the vector of the same level's search around zero, refined by a
// small diamond search; at most 2 + 9 + 8 * 4 positions.
void CuTree::xSearchInteger( const PelStorage& curPic, const PelStorage& refPic, const Array2D<MotionVector>& coarse, const Array2D<MotionVector>* zeroCentred, Array2D<MotionVector>& mvs ) const
{
  const int     bs     = 2 * m_blkSize;
  const CPelBuf org    = curPic.Y();
  const CPelBuf refBuf = refPic.Y();
  if( org.height < m_blkSize || org.width < m_blkSize )
  {
    return;
  }
  const int     rows   = ( org.height - m_blkSize ) / bs + 1;
  const int     cols   = ( org.width  - m_blkSize ) / bs + 1;

  xForEachRow( rows, [&]( int by )
  {
    for( int bx = 0; bx < cols; bx++ )
    {
      const int  x  = bx * bs, y = by * bs;
      const int  bw = std::min<int>( bs, org.width  - x ) & ~7;
      const int  bh = std::min<int>( bs, org.height - y ) & ~7;
      const Pel* orgBlk = org.buf + y * org.stride + x;
      // keep the displaced block inside the padded reference
      const int  minX = -LOWRES_PAD - x, maxX = int( refBuf.width )  + LOWRES_PAD - bw - x;
      const int  minY = -LOWRES_PAD - y, maxY = int( refBuf.height ) + LOWRES_PAD - bh - y;
      MotionVector     best;
      CheckedPositions checked;
      auto check = [&]( int dx, int dy )
      {
        dx = Clip3( minX, maxX, dx );
        dy = Clip3( minY, maxY, dy );
        if( ! checked.add( dx, dy ) )
        {
          return;
        }
        const Pel* refBlk = refBuf.buf + ( y + dy ) * refBuf.stride + x + dx;
        const int  error  = m_motionSearch.m_motionErrorLumaInt8( orgBlk, org.stride, refBlk, refBuf.stride, bw, bh, best.error );
        if( error < best.error )
        {
          best.set( dx * MV_PREC, dy * MV_PREC, error );
        }
      };

      check( 0, 0 );
      if( zeroCentred && zeroCentred->get( bx, by ).error != INT_LEAST32_MAX )
      {
        const MotionVector& c = zeroCentred->get( bx, by );
        check( c.x / MV_PREC, c.y / MV_PREC );
      }
      for( int py = by / 2 - 1; py <= by / 2 + 1; py++ )
      {
        for( int px = bx / 2 - 1; px <= bx / 2 + 1; px++ )
        {
          if( px >= 0 && py >= 0 && px < coarse.w() && py < coarse.h() && coarse.get( px, py ).error != INT_LEAST32_MAX )
          {
            const MotionVector& c = coarse.get( px, py );
            check( 2 * c.x / MV_PREC, 2 * c.y / MV_PREC );
          }
        }
      }
      for( int iter = 0; iter < 8; iter++ )
      {
        const MotionVector center = best;
        check( center.x / MV_PREC - 1, center.y / MV_PREC );
        check( center.x / MV_PREC + 1, center.y / MV_PREC );
        check( center.x / MV_PREC, center.y / MV_PREC - 1 );
        check( center.x / MV_PREC, center.y / MV_PREC + 1 );
        if( best.x == center.x && best.y == center.y )
        {
          break;
        }
      }
      mvs.get( bx, by ) = best;
    }
  } );
}

// Motion of the N x N analysis blocks from the integer motion of the 2N x 2N blocks: the best of the parent's and
// its neighbours' vectors and zero, refined to half and then quarter sample with the bilinear predictor.
void CuTree::xSearchFractional( const Frame& cur, const Frame& ref, const Array2D<MotionVector>& coarse, Array2D<MotionVector>& mvs ) const
{
  const CPelBuf org    = cur.lowRes[0].Y();
  const CPelBuf refBuf = ref.lowRes[0].Y();
  const int            n         = m_blkSize;
  const TplPredBlockFn predBlock = m_predBlock[m_blkSizeIdx];
  const TplPredErrorFn predError = m_predError[m_blkSizeIdx];
  const int            rows      = org.height / n;
  const int            cols      = org.width  / n;

  xForEachRow( rows, [&]( int by )
  {
    Pel pred[MAX_BLK_SIZE * MAX_BLK_SIZE];
    for( int bx = 0; bx < cols; bx++ )
    {
      const int  x      = bx * n, y = by * n;
      const Pel* orgBlk = org.buf + y * org.stride + x;
      MotionVector     best;
      CheckedPositions checked;
      auto check = [&]( int mvx, int mvy )
      {
        if( ! checked.add( mvx, mvy ) )
        {
          return;
        }
        // the fused kernel's full error and the motion search's error (which may stop early above the best) lead to
        // the same decision
        const int x0 = x + ( mvx >> 4 ), y0 = y + ( mvy >> 4 );
        int       error;
        if( predError && insidePadded( refBuf, x0, y0, n ) )
        {
          error = predError( refBuf.buf + y0 * refBuf.stride + x0, refBuf.stride, mvx & ( MV_PREC - 1 ), mvy & ( MV_PREC - 1 ), orgBlk, org.stride );
        }
        else
        {
          MotionVector mv;
          mv.set( mvx, mvy, 0 );
          predictBlock( predBlock, n, refBuf, x, y, mv, pred );
          error = m_motionSearch.m_motionErrorLumaInt8( orgBlk, org.stride, pred, n, n, n, best.error );
        }
        if( error < best.error )
        {
          best.set( mvx, mvy, error );
        }
      };

      check( 0, 0 );
      for( int py = by / 2 - 1; py <= by / 2 + 1; py++ )
      {
        for( int px = bx / 2 - 1; px <= bx / 2 + 1; px++ )
        {
          if( px >= 0 && py >= 0 && px < coarse.w() && py < coarse.h() )
          {
            const MotionVector& c = coarse.get( px, py );
            check( c.x, c.y );
          }
        }
      }
      for( int step = MV_PREC / 2; step >= MV_PREC / 4; step /= 2 )
      {
        const MotionVector center = best;
        for( int dy = -step; dy <= step; dy += step )
        {
          for( int dx = -step; dx <= step; dx += step )
          {
            if( dx || dy )
            {
              check( center.x + dx, center.y + dy );
            }
          }
        }
      }
      mvs.get( bx, by ) = best;
    }
  } );
}

// Walks the analysed pictures from firstPoc on in reverse coding order and passes each block's dependency to the
// reference blocks it predicts from (Han et al., Eqs. 12, 16 and 17):
//   dD_ref += dD + dD / D_rec * D_prop
//   dR_ref += dR + log2( 2^(2 R_prop) / ( D_src / D_rec * 2^(2 R_prop) + 1 - D_src / D_rec ) )
void CuTree::xPropagate( int firstPoc )
{
  std::vector<Frame*> order;
  for( auto& entry : m_frames )
  {
    Frame& frame = *entry.second;
    std::fill( frame.propDist.begin(), frame.propDist.end(), 0.0 );
    std::fill( frame.propRate.begin(), frame.propRate.end(), 0.0 );
    if( frame.poc >= firstPoc && frame.analysed && ! frame.isIntra )
    {
      order.push_back( &frame );
    }
  }
  std::sort( order.begin(), order.end(), []( const Frame* a, const Frame* b ) { return a->codingNum > b->codingNum; } );

  for( Frame* frame : order )
  {
    Frame* refs[2] = { xFindFrame( frame->refPoc[0] ), xFindFrame( frame->refPoc[1] ) };

    for( int by = 0; by < m_blkHeight; by++ )
    {
      for( int bx = 0; bx < m_blkWidth; bx++ )
      {
        const int idx  = by * m_blkWidth + bx;
        const int mode = frame->predMode[idx];
        if( mode == CTP_INTRA || frame->distRec[idx] <= 0.f )
        {
          continue;
        }
        const double distRec  = frame->distRec[idx];
        const double propRate = frame->propRate[idx];
        const double growth   = propRate > 0.0 ? std::pow( 2.0, 2.0 * propRate ) : 1.0;

        for( int l = 0; l < 2; l++ )
        {
          const bool usesRef = mode == CTP_BI || mode == ( l == 0 ? CTP_L0 : CTP_L1 );
          if( ! usesRef || ! refs[l] )
          {
            continue;
          }
          const double deltaDist = frame->deltaDist[l][idx];
          const double srcRatio  = frame->distSrc[l][idx] / distRec;
          const double dist      = deltaDist + deltaDist / distRec * frame->propDist[idx];
          const double rate      = frame->deltaRate[l][idx] + ( propRate > 0.0 ? propagatedRate( propRate, growth, srcRatio ) : 0.0 );
          if( dist > 0.0 || rate > 0.0 )
          {
            xDistribute( *refs[l], bx, by, frame->mvs[l].get( bx, by ), dist, rate );
          }
        }
      }
    }
  }
}

// Adds the dependency to the up to four reference blocks that the displaced block overlaps, in proportion to the
// overlapping area. Parts outside the picture are dropped.
void CuTree::xDistribute( Frame& ref, int bx, int by, const MotionVector& mv, double dist, double rate ) const
{
  const int log2Units = floorLog2( m_blkSize * MV_PREC );   // log2 of one block in motion vector units
  const int units     = 1 << log2Units;
  const int posX = bx * units + mv.x;
  const int posY = by * units + mv.y;
  // floor division and remainder; positions can be negative, and >> rounds those down
  const int x0 = posX >> log2Units;
  const int y0 = posY >> log2Units;
  const int fx = posX & ( units - 1 );
  const int fy = posY & ( units - 1 );
  const double distScale = dist / double( units * units );
  const double rateScale = rate / double( units * units );

  const int xs[2] = { x0, x0 + 1 };
  const int ys[2] = { y0, y0 + 1 };
  const int ws[2] = { units - fx, fx };
  const int hs[2] = { units - fy, fy };

  for( int j = 0; j < 2; j++ )
  {
    if( ys[j] < 0 || ys[j] >= m_blkHeight || hs[j] == 0 )
    {
      continue;
    }
    for( int i = 0; i < 2; i++ )
    {
      if( xs[i] < 0 || xs[i] >= m_blkWidth || ws[i] == 0 )
      {
        continue;
      }
      const int    idx  = ys[j] * m_blkWidth + xs[i];
      const double area = double( ws[i] * hs[j] );
      ref.propDist[idx] += distScale * area;
      ref.propRate[idx] += rateScale * area;
    }
  }
}

// The picture-level QP offsets of BIM 2 (MCTF): MCTF's offset for the pictures it analysed, and for the others 3/4 of
// the mean of their two references' offsets, as EncGOP's initPicAuxQPOffsets derives them for BIM 2. They lower the QP
// of whole pictures in static content, which CU-tree's CTU offsets, relative to the picture's own mean dependency,
// cannot do. Runs in coding order, so the references come first; MCTF has to have run, its offsets are read before
// xSetQpOffsets replaces them.
// With CuTreePicStrength the CU tree derives the picture offsets itself (xSetQpOffsets); these offsets are then only
// part of the QP the picture would get without it (PicShared::m_picQpOffsetNoPicStrength), which bounds its chroma QP
// (EncSlice::xInitSliceLambdaQP) and the rate cap's key-picture offset (EncGOP).
void CuTree::xSetPicQpOffsets( const std::vector<Picture*>& codingOrder, int batchEndPoc )
{
  for( auto pic : codingOrder )
  {
    Frame* frame = xFindFrame( pic->poc );
    if( pic->poc > batchEndPoc || ! frame )
    {
      continue;
    }
    if( ! pic->m_picShared->m_ctuBimQpOffset.empty() )
    {
      frame->picQpOffset = pic->m_picShared->m_picAuxQpOffset;
      continue;
    }
    const Frame* ref0 = xFindFrame( frame->refPoc[0] );
    const Frame* ref1 = xFindFrame( frame->refPoc[1] );
    if( ref0 && ref1 )
    {
      const int sum      = ref0->picQpOffset + ref1->picQpOffset;
      frame->picQpOffset = ( 3 * sum + ( sum < 0 ? 3 : 4 ) ) >> 3;   // rounding as in initPicAuxQPOffsets
    }
  }
}

// CuTreePicStrength's picture QP offset, before rounding, for log2Dep = log2( 1 + alpha_pic ).
// The model's lambda is divided by 1 + alpha_pic, and lambda goes with 2^(QP / 3): 3 QP per unit of log2Dep, which is
// what strength 2 gives. Two deviations, both measured:
// - inter pictures with next to no dependency keep the unreferenced pictures' QP, as in the QP cascade;
// - an I picture gains less from dependency beyond the knee, which only nearly static content reaches: there the
//   offset grows by the strength itself, 2 QP per unit at strength 2.
static double getPicQpOffset( const double strength, const double log2Dep, const bool isIntra )
{
  const double slope = 1.5 * strength;
  if( isIntra )
  {
    return -slope * std::min( INTRA_PIC_DEP_KNEE, log2Dep ) - strength * std::max( 0.0, log2Dep - INTRA_PIC_DEP_KNEE );
  }
  return -slope * std::max( 0.0, log2Dep - INTER_PIC_DEP_DEAD_ZONE );
}

// The QP offset of each CTU (Han et al., Eqs. 19 to 21): with the dependency factor
//   alpha = ( distortion + lambda * rate owed by later pictures ) / own distortion
// of the CTU and of the picture, lambda_ctu = lambda * ( 1 + alpha_pic ) / ( 1 + alpha_ctu ). As lambda goes with
// 2^(QP / 3), the QP offset is a multiple of -log2( beta ), beta = ( 1 + alpha_ctu ) / ( 1 + alpha_pic ). Like
// libaom's superblock QP, the change is damped to the square root of beta for intra pictures and for CTUs below
// the picture's average, and to the fourth root for CTUs above it in inter pictures. The offsets go where QPA
// and the non-QPA path pick up the BIM offsets. The picture QP gets BIM 2's picture offset (xSetPicQpOffsets) and,
// rounded, the mean of the CTU offsets, which the CTUs lose again: as with BIM 2, the CTU offsets average 0, so rate
// control, which sets the picture QP itself, still gets the QP it chose.
// With CuTreePicStrength the picture offset comes from the dependency model instead, as libaom derives its frame QP
// from the TPL r0 (getPicQpOffset). Unreferenced pictures (alpha 0) keep the coding QP (getCodingQP), the QP the
// cascade gives them, and the offsets replace the temporal layers' QP cascade (EncSlice::xGetQPForPicture), so every
// picture is placed by its own dependency. log2( 1 + alpha_pic ) is capped at MAX_LOG2_PIC_DEP.
void CuTree::xSetQpOffsets( const Frame& frame, Picture* pic ) const
{
  const int ctuSize      = m_encCfg->m_bimCtuSize;
  const int widthInCtus  = ( m_encCfg->m_PadSourceWidth  + ctuSize - 1 ) / ctuSize;
  const int heightInCtus = ( m_encCfg->m_PadSourceHeight + ctuSize - 1 ) / ctuSize;
  const int blksPerCtu   = ctuSize / ( 2 * m_blkSize );

  PicShared* picShared = pic->m_picShared;
  picShared->m_ctuBimQpOffset.assign( widthInCtus * heightInCtus, 0 );
  picShared->m_picAuxQpOffset = frame.picQpOffset;
  picShared->m_picQpOffsetNoPicStrength = frame.picQpOffset;
  picShared->m_noiseFloorQp    = -1;
  picShared->m_noiseFloorRaise = 0;
  if( m_encCfg->useTplQps() )
  {
    // the CTU offsets stay 0 (not empty: the picture has its QPs from this stage), SVT-AV1-HDR's rules set the QPs
    xSetTplQps( frame, pic );
    return;
  }
  if( m_blkWidth == 0 || m_blkHeight == 0 || ! frame.analysed )
  {
    // picture smaller than one analysis block, or not analysed: with CuTreePicStrength, which codes from the coding QP
    // (EncSlice::xGetQPForPicture), code it at the QP cascade's QP for the configured QP (without MCTF's picture
    // offset)
    if( m_encCfg->m_cuTreePicScale > 0.0 )
    {
      const GOPEntry& gopEntry = *pic->gopEntry;
      picShared->m_picAuxQpOffset = getCascadeQP( *m_encCfg, gopEntry, gopEntry.m_sliceType == 'I', m_encCfg->m_configuredQP, m_qpBDOffset ) - m_encCfg->m_QP;
    }
    return;
  }

  auto blockDep = [&]( int idx ) { return frame.propDist[idx] + m_lambdaLeaf * frame.propRate[idx]; };

  double picDep = 0.0, picDist = 0.0;
  for( int idx = 0; idx < m_blkWidth * m_blkHeight; idx++ )
  {
    picDep  += blockDep( idx );
    picDist += frame.distRec[idx];
  }
  const double alphaPic = picDep / std::max( picDist, 1.0 );
  if( m_encCfg->m_cuTreePicScale > 0.0 )
  {
    const double log2Dep = std::min( MAX_LOG2_PIC_DEP, std::log2( 1.0 + alphaPic ) );
    const int  tplOffset = int( std::lround( getPicQpOffset( m_encCfg->m_cuTreePicScale, log2Dep, frame.isIntra ) ) );
    picShared->m_picAuxQpOffset = tplOffset;
    // only at a change of content: elsewhere the model's coarser I picture is right, as little of it carries over; and
    // not on the sequence's last picture, as nothing predicts from it later
    picShared->m_capIntraQp = frame.isIntra && frame.contentChange && m_frames.rbegin()->first > frame.poc;

    // noise floor for the pictures of the layers MCTF does not filter, where the dependency model lowered the QP:
    // the QP whose quantiser step, 2^(bitDepth - 8) * 2^((QP - 4) / 6), is NOISE_FLOOR_STEPS noise sigmas; applied after
    // QPA (EncSlice::xInitSliceLambdaQP), never above the QP without the dependency model's decrease
    if( tplOffset < 0 && pic->gopEntry->m_mctfIndex < 0 && m_noiseVar > 0.0 )
    {
      const double sigma = std::sqrt( m_noiseVar );
      picShared->m_noiseFloorQp    = int( std::ceil( 4.0 + 6.0 * std::log2( NOISE_FLOOR_STEPS * sigma / double( 1 << ( m_encCfg->m_internalBitDepth[CH_L] - 8 ) ) ) ) );
      picShared->m_noiseFloorRaise = -tplOffset;
    }
  }

  for( int cy = 0; cy < heightInCtus; cy++ )
  {
    // CTUs at the right and bottom edge may lie beyond the last full analysis block
    const int by0 = std::min( cy * blksPerCtu, m_blkHeight - 1 );
    const int by1 = std::max( by0 + 1, std::min( ( cy + 1 ) * blksPerCtu, m_blkHeight ) );
    for( int cx = 0; cx < widthInCtus; cx++ )
    {
      const int bx0 = std::min( cx * blksPerCtu, m_blkWidth - 1 );
      const int bx1 = std::max( bx0 + 1, std::min( ( cx + 1 ) * blksPerCtu, m_blkWidth ) );

      double dep = 0.0, dist = 0.0;
      for( int by = by0; by < by1; by++ )
      {
        for( int bx = bx0; bx < bx1; bx++ )
        {
          dep  += blockDep( by * m_blkWidth + bx );
          dist += frame.distRec[by * m_blkWidth + bx];
        }
      }
      const double alphaCtu = dep / std::max( dist, 1.0 );
      const double beta     = ( 1.0 + alphaCtu ) / ( 1.0 + alphaPic );
      const double damping  = beta < 1.0 || frame.isIntra ? 0.5 : 0.25;
      picShared->m_ctuBimQpOffset[cy * widthInCtus + cx] = int( std::lround( -m_encCfg->m_cuTreeScale * damping * std::log2( beta ) ) );
    }
  }

  // move the mean into the picture QP, rounded as MCTF does for BIM 2
  const int numCtu = widthInCtus * heightInCtus;
  int       sum    = 0;
  for( int offset : picShared->m_ctuBimQpOffset ) sum += offset;
  const int mean = ( sum + ( sum < 0 ? -( numCtu >> 1 ) : numCtu >> 1 ) ) / numCtu;
  for( int& offset : picShared->m_ctuBimQpOffset ) offset -= mean;
  picShared->m_picAuxQpOffset += mean;
  picShared->m_picQpOffsetNoPicStrength += mean;
}

// ---------------------------------------------------------------------------------------------------------------------
// TPL: the picture QP and the block QP offsets from the dependency ratio r0
// (SVT-AV1-HDR rc_crf_cqp.c 194-361, rc_aq.c 479-603)
// ---------------------------------------------------------------------------------------------------------------------

// SVT-AV1-HDR's constant-quality mode gives the pictures nothing depends on the configured quantizer, and every picture
//   qstep ratio = sqrt( r0 ) x weight x ( 1 + 0.125 x qp-scale-compress ),   not above the weight when compress > 0
// of it (rc_crf_cqp.c 281-296), weight 0.75 for I pictures, 0.9 for the lowest temporal layer, 1 for the others
// (rc_process.c 46). With all pictures in the TPL group r0 is used as measured, except that an I picture's is divided
// by a factor of the number of temporal layers, 0.7 with six (svt_av1_tpl_hl_islice_div_factor, rc_process.c 43,
// rc_crf_cqp.c 241). SVT-AV1-HDR takes the highest quantizer index whose step is not above the target, and never one
// above the configured index (297-304): on VVC's coarser QP scale (a QP is 4 to 5 AV1 indices) the QP nearest the
// target ratio, never above 0.
// Not ported: the weight + 0.1 of a lowest-layer picture whose TPL group is cut short (286-289, the end of a sequence).
static int tplPicQpOffset( double r0, bool intraPicture, int temporalId, int maxTemporalId, double qpCompressStrength )
{
  static const double     ISLICE_DIV_FACTOR[6] = { 1, 2, 2, 1, 1, 0.7 };   // by the highest temporal layer
  static constexpr double R0_MIN               = 1e-6;                     // rc_process.c 222: R0_MIN_DIVISOR
  r0 = std::max( R0_MIN, intraPicture ? r0 / ISLICE_DIV_FACTOR[std::min( 5, std::max( 0, maxTemporalId ) )] : r0 );

  const double weight    = intraPicture ? 0.75 : temporalId == 0 ? 0.9 : 1.0;
  double       stepRatio = std::sqrt( r0 ) * weight * ( 1.0 + 0.125 * qpCompressStrength );
  if( qpCompressStrength > 0.0 )
  {
    stepRatio = std::min( weight, stepRatio );
  }
  return std::min( 0, int( std::floor( 6.0 * std::log2( stepRatio ) + 0.5 ) ) );
}

// SVT-AV1-HDR gives block QP offsets to the temporal layers 0-3 of six, 0-2 of five, 0-1 of four, else to the lowest
// (initial_rc_process.c 745-761)
static int tplMaxBlockQpLayer( int maxTemporalId )
{
  return std::max( 0, maxTemporalId - 2 );
}

// The tune's TPL: SVT-AV1-HDR's two uses of its TPL statistics, on this stage's dependency model.
//
// SVT-AV1-HDR (src_ops_process.c svt_aom_generate_r0beta) sums over the picture's blocks
//   r0 = sum( recrf_dist ) / sum( recrf_dist + mc_dep_delta ),     mc_dep_delta = mc_dep_dist + lambda x mc_dep_rate,
// the block's own coding distortion against what the later pictures owe it, and per 64x64 superblock the same ratio
// rk, beta = r0 / rk. Here these are distRec and propDist + lambda x propRate: r0 = 1 / ( 1 + alpha_pic ) and
// beta = ( 1 + alpha_block ) / ( 1 + alpha_pic ), xSetQpOffsets' quantities. From them
//   - the picture QP (rc_crf_cqp.c 281-297; PsyTune.cpp tplPicQpOffset), in place of the QP cascade and of
//     CuTreePicStrength;
//   - the QP offset of each 64x64 block in the lower temporal layers (rc_aq.c 571-603, initial_rc_process.c 744-761),
//     in place of the CTU offsets of CuTreeStrength. Only beta is stored: SVT-AV1-HDR derives the offset from the
//     block's quantizer after the variance boost (EncSlice::xInitPsyTunePicture).
// How this model differs from SVT-AV1-HDR's TPL: it runs on half-resolution luma in 8x8 or 16x16 blocks (SVT-AV1-HDR:
// full resolution, 16x16 blocks, 32x32 for sources of 720 lines and more at its faster TPL levels); its costs are of a
// Hadamard transform coded at the QP cascade's QPs (SVT-AV1-HDR: its 16x16 DCT at the configured quantizer); it looks
// CuTreeLookAheadGOPs GOPs ahead (SVT-AV1-HDR: the picture's GOP and the next one); it propagates with the lambda of
// the pictures nothing depends on (SVT-AV1-HDR: with the picture's own).
void CuTree::xSetTplQps( const Frame& frame, Picture* pic ) const
{
  PicShared* picShared = pic->m_picShared;
  picShared->m_picAuxQpOffset           = 0;
  picShared->m_picQpOffsetNoPicStrength = 0;
  picShared->m_tplAnalysed           = false;
  picShared->m_tplBetas.clear();
  if( m_blkWidth == 0 || m_blkHeight == 0 || ! frame.analysed )
  {
    return;   // the picture is coded at the QP cascade's QP
  }

  const auto blockDep = [&]( int idx ) { return frame.propDist[idx] + m_lambdaLeaf * frame.propRate[idx]; };
  double picDep = 0.0, picDist = 0.0;
  for( int idx = 0; idx < m_blkWidth * m_blkHeight; idx++ )
  {
    picDep  += blockDep( idx );
    picDist += frame.distRec[idx];
  }
  const double alphaPic   = picDep / std::max( picDist, 1.0 );
  const int    temporalId = pic->gopEntry->m_temporalId;
  picShared->m_tplAnalysed = true;
  picShared->m_picAuxQpOffset = tplPicQpOffset( 1.0 / ( 1.0 + alphaPic ), frame.isIntra, temporalId, m_encCfg->m_maxTLayer, m_encCfg->m_psyTune.qpCompress );

  if( temporalId > tplMaxBlockQpLayer( m_encCfg->m_maxTLayer ) )
  {
    return;
  }
  // an analysis block covers 2 x m_blkSize samples of the picture
  const int unitSize     = 1 << TUNE_QP_UNIT_LOG2;
  const int blksPerUnit  = unitSize / ( 2 * m_blkSize );
  static_assert( ( 1 << TUNE_QP_UNIT_LOG2 ) / ( 2 * tplBlkSide( TPL_BLK_8 ) ) == 4 &&
                 ( 1 << TUNE_QP_UNIT_LOG2 ) / ( 2 * tplBlkSide( TPL_BLK_16 ) ) == 2, "m_unitSums' units" );
  const int unitsPerRow  = ( m_encCfg->m_PadSourceWidth  + unitSize - 1 ) / unitSize;
  const int unitsPerCol  = ( m_encCfg->m_PadSourceHeight + unitSize - 1 ) / unitSize;
  // the units whose blocks all lie inside the analysed area, from the left; the rest are summed below
  const int fullUnitsPerRow = std::min( unitsPerRow, m_blkWidth / blksPerUnit );
  std::vector<double> unitPropDist( unitsPerRow ), unitPropRate( unitsPerRow ), unitDist( unitsPerRow );
  picShared->m_tplUnitsPerRow = unitsPerRow;
  picShared->m_tplBetas.assign( size_t( unitsPerRow ) * unitsPerCol, 1.f );
  for( int unitY = 0; unitY < unitsPerCol; unitY++ )
  {
    // units at the right and bottom edge may lie beyond the last full analysis block
    const int by0 = std::min( unitY * blksPerUnit, m_blkHeight - 1 );
    const int by1 = std::max( by0 + 1, std::min( ( unitY + 1 ) * blksPerUnit, m_blkHeight ) );
    int unitX = 0;
    if( by1 - by0 == blksPerUnit )
    {
      const size_t row = size_t( by0 ) * m_blkWidth;
      m_unitSums[m_blkSizeIdx]( &frame.propDist[row], &frame.propRate[row], &frame.distRec[row], m_blkWidth,
                                fullUnitsPerRow, unitPropDist.data(), unitPropRate.data(), unitDist.data() );
      unitX = fullUnitsPerRow;
    }
    for( ; unitX < unitsPerRow; unitX++ )
    {
      const int bx0 = std::min( unitX * blksPerUnit, m_blkWidth - 1 );
      const int bx1 = std::max( bx0 + 1, std::min( ( unitX + 1 ) * blksPerUnit, m_blkWidth ) );
      double sumPropDist = 0.0, sumPropRate = 0.0, sumDist = 0.0;
      for( int by = by0; by < by1; by++ )
      {
        for( int bx = bx0; bx < bx1; bx++ )
        {
          const int idx = by * m_blkWidth + bx;
          sumPropDist += frame.propDist[idx];
          sumPropRate += frame.propRate[idx];
          sumDist     += frame.distRec[idx];
        }
      }
      unitPropDist[unitX] = sumPropDist;
      unitPropRate[unitX] = sumPropRate;
      unitDist[unitX]     = sumDist;
    }
    for( unitX = 0; unitX < unitsPerRow; unitX++ )
    {
      const double unitDep   = unitPropDist[unitX] + m_lambdaLeaf * unitPropRate[unitX];
      const double alphaUnit = unitDep / std::max( unitDist[unitX], 1.0 );
      picShared->m_tplBetas[size_t( unitY ) * unitsPerRow + unitX] = float( ( 1.0 + alphaUnit ) / ( 1.0 + alphaPic ) );
    }
  }
}

} // namespace vvenc

//! \}
