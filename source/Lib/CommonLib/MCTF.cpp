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


/** \file     MCTF.cpp
\brief    MCTF class
*/

// Portions of this file are ported from SVT-AV1-HDR (https://github.com/juliobbv-p/SVT-AV1-HDR, as carried in
// https://github.com/Uranite/svt-av1-tritium at 6ae295f8) and SVT-AV1-Essential
// (https://github.com/nekotrix/SVT-AV1-Essential at 9f7ebdc); the comments name the source file and lines of each
// part. The notices of those files:
//   temporal_filtering.h: Copyright(c) 2019 Netflix, Inc.; Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   definitions.h: Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   md_process.c: Copyright(c) 2019 Intel Corporation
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
//   temporal_filtering.c: Copyright(c) 2019 Netflix, Inc.; Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   pd_process.c: Copyright(c) 2019 Intel Corporation; Copyright(c) 2019 Netflix, Inc.
//   pic_analysis_process.c: Copyright(c) 2019 Intel Corporation
// subject to the terms of the BSD 3-Clause Clear License (https://www.aomedia.org/license; the conditions and
// disclaimer of this file's licence above) and the Alliance for Open Media Patent License 1.0
// (https://www.aomedia.org/license/patent-license).

#include "MCTF.h"
#include <algorithm>
#include <cmath>
#include <math.h>
#include "CommonLib/Picture.h"
#include "CommonLib/dtrace_buffer.h"
#include "Utilities/NoMallocThreadPool.h"

namespace vvenc {

#ifdef TRACE_ENABLE_ITT
static __itt_string_handle* itt_handle_est = __itt_string_handle_create( "MCTF_est" );
static __itt_domain* itt_domain_MCTF_est   = __itt_domain_create( "MCTFEst" );
static __itt_string_handle* itt_handle_flt = __itt_string_handle_create( "MCTF_flt" );
static __itt_domain* itt_domain_MCTF_flt   = __itt_domain_create( "MCTFFlt" );
#endif

// ====================================================================================================================
// Constructor / destructor / initialization / destroy
// ====================================================================================================================

const double MCTF::m_chromaFactor     =  0.55;
const double MCTF::m_sigmaMultiplier  =  9.0;
const int MCTF::m_range               = VVENC_MCTF_RANGE-2;
const int MotionSearch::m_motionVectorFactor = 16;
const int MotionSearch::m_padding           = MCTF_PADDING;
const int16_t MotionSearch::m_interpolationFilter8[16][8] =
{
  {   0,   0,   0,  64,   0,   0,   0,   0 },   //0
  {   0,   1,  -3,  64,   4,  -2,   0,   0 },   //1 -->-->
  {   0,   1,  -6,  62,   9,  -3,   1,   0 },   //2 -->
  {   0,   2,  -8,  60,  14,  -5,   1,   0 },   //3 -->-->
  {   0,   2,  -9,  57,  19,  -7,   2,   0 },   //4
  {   0,   3, -10,  53,  24,  -8,   2,   0 },   //5 -->-->
  {   0,   3, -11,  50,  29,  -9,   2,   0 },   //6 -->
  {   0,   3, -11,  44,  35, -10,   3,   0 },   //7 -->-->
  {   0,   1,  -7,  38,  38,  -7,   1,   0 },   //8
  {   0,   3, -10,  35,  44, -11,   3,   0 },   //9 -->-->
  {   0,   2,  -9,  29,  50, -11,   3,   0 },   //10-->
  {   0,   2,  -8,  24,  53, -10,   3,   0 },   //11-->-->
  {   0,   2,  -7,  19,  57,  -9,   2,   0 },   //12
  {   0,   1,  -5,  14,  60,  -8,   2,   0 },   //13-->-->
  {   0,   1,  -3,   9,  62,  -6,   1,   0 },   //14-->
  {   0,   0,  -2,   4,  64,  -3,   1,   0 }    //15-->-->
};

const int16_t MotionSearch::m_interpolationFilter4[16][4] =
{
  {  0, 64,  0,  0 },    //0
  { -2, 62,  4,  0 },    //1 -->-->
  { -2, 58, 10, -2 },    //2 -->
  { -4, 56, 14, -2 },    //3 -->-->
  { -4, 54, 16, -2 },    //4
  { -6, 52, 20, -2 },    //5 -->-->
  { -6, 46, 28, -4 },    //6 -->
  { -4, 42, 30, -4 },    //7 -->-->
  { -4, 36, 36, -4 },    //8
  { -4, 30, 42, -4 },    //9 -->-->
  { -4, 28, 46, -6 },    //10-->
  { -2, 20, 52, -6 },    //11-->-->
  { -2, 16, 54, -4 },    //12
  { -2, 14, 56, -4 },    //13-->-->
  { -2, 10, 58, -2 },    //14-->
  {  0,  4, 62, -2 },    //15-->-->
};

const double MCTF::m_refStrengths[2][6] = // min(..., {3 or 5} / (1 + 2 * |POC offset|))
{ // abs(POC offset)
  // 1       2       3       4       5       6
  { 0.84375, 0.6, 0.4286, 0.3333, 0.2727, 0.2308 }, // RA
  { 1.12500, 1.0, 0.7143, 0.5556, 0.4545, 0.3846 }  // LD
};

const int    MCTF::m_cuTreeThresh[4] = { 75, 60,     30, 15 };
const double MCTF::m_cuTreeCenter    =           45;

int motionErrorLumaInt( const Pel* org, const ptrdiff_t origStride, const Pel* buf, const ptrdiff_t buffStride, const int w, const int h, const int besterror )
{
  int error = 0;

  for( int y1 = 0; y1 < h; y1++ )
  {
    const Pel* origRowStart   = org + y1 * origStride;
    const Pel* bufferRowStart = buf + y1 * buffStride;

    for( int x1 = 0; x1 < w; x1 += 2 )
    {
      int diff = origRowStart[x1] - bufferRowStart[x1];
      error += diff * diff;
      diff = origRowStart[x1 + 1] - bufferRowStart[x1 + 1];
      error += diff * diff;
    }
    if( error > besterror )
    {
      return error;
    }
  }

  return error;
}

int motionErrorLumaFrac6( const Pel *org, const ptrdiff_t origStride, const Pel *buf, const ptrdiff_t buffStride, const int w, const int h, const int16_t *xFilter, const int16_t *yFilter, const int bitDepth, const int besterror )
{
  int error = 0;
  Pel tempArray[64 + 8][64];
  int sum, base;
  const Pel maxSampleValue = ( 1 << bitDepth ) - 1;

  for( int y1 = 1; y1 < h + 7; y1++ )
  {
    const int yOffset = y1 - 3;
    const Pel *sourceRow = buf + yOffset * buffStride;
    for( int x1 = 0; x1 < w; x1++ )
    {
      sum = 0;
      base = x1 - 3;
      const Pel *rowStart = sourceRow + base;

      sum += xFilter[1] * rowStart[1];
      sum += xFilter[2] * rowStart[2];
      sum += xFilter[3] * rowStart[3];
      sum += xFilter[4] * rowStart[4];
      sum += xFilter[5] * rowStart[5];
      sum += xFilter[6] * rowStart[6];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );

      tempArray[y1][x1] = sum;
    }
  }

  for( int y1 = 0; y1 < h; y1++ )
  {
    const Pel *origRow = org + y1 * origStride;
    for( int x1 = 0; x1 < w; x1++ )
    {
      sum = 0;
      sum += yFilter[1] * tempArray[y1 + 1][x1];
      sum += yFilter[2] * tempArray[y1 + 2][x1];
      sum += yFilter[3] * tempArray[y1 + 3][x1];
      sum += yFilter[4] * tempArray[y1 + 4][x1];
      sum += yFilter[5] * tempArray[y1 + 5][x1];
      sum += yFilter[6] * tempArray[y1 + 6][x1];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );

      error += ( sum - origRow[x1] ) * ( sum - origRow[x1] );
    }
    if( error > besterror )
    {
      return error;
    }
  }

  return error;
}

int motionErrorLumaFrac4( const Pel* org, const ptrdiff_t origStride, const Pel* buf, const ptrdiff_t buffStride, const int w, const int h, const int16_t* xFilter, const int16_t* yFilter, const int bitDepth, const int besterror )
{
  int error = 0;
  Pel tempArray[64 + 4][64];
  int sum, base;
  const Pel maxSampleValue = ( 1 << bitDepth ) - 1;

  for( int y1 = 0; y1 < h + 3; y1++ )
  {
    const int yOffset = y1 - 1;
    const Pel* sourceRow = buf + yOffset * buffStride;
    for( int x1 = 0; x1 < w; x1++ )
    {
      sum = 0;
      base = x1 - 1;
      const Pel* rowStart = sourceRow + base;

      sum += xFilter[0] * rowStart[0];
      sum += xFilter[1] * rowStart[1];
      sum += xFilter[2] * rowStart[2];
      sum += xFilter[3] * rowStart[3];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );

      tempArray[y1][x1] = sum;
    }
  }

  for( int y1 = 0; y1 < h; y1++ )
  {
    const Pel* origRow = org + y1 * origStride;
    for( int x1 = 0; x1 < w; x1++ )
    {
      sum = 0;
      sum += yFilter[0] * tempArray[y1 + 0][x1];
      sum += yFilter[1] * tempArray[y1 + 1][x1];
      sum += yFilter[2] * tempArray[y1 + 2][x1];
      sum += yFilter[3] * tempArray[y1 + 3][x1];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );

      error += ( sum - origRow[x1] ) * ( sum - origRow[x1] );
    }
    if( error > besterror )
    {
      return error;
    }
  }

  return error;
}

// MotionSearch::m_filterColumn4 in C: the horizontal pass of motionErrorLumaFrac4 for numRows rows, row r from source row r - 1.
static void filterColumn4Core( const Pel* buf, const ptrdiff_t buffStride, const int w, const int numRows, const int16_t* xFilter, const int bitDepth, Pel* filtered )
{
  const Pel maxSampleValue = ( 1 << bitDepth ) - 1;

  for( int r = 0; r < numRows; r++ )
  {
    const Pel* rowStart = buf + ( r - 1 ) * buffStride - 1;
    for( int x = 0; x < w; x++ )
    {
      int sum = xFilter[0] * rowStart[x] + xFilter[1] * rowStart[x + 1] + xFilter[2] * rowStart[x + 2] + xFilter[3] * rowStart[x + 3];
      sum = ( sum + ( 1 << 5 ) ) >> 6;
      filtered[r * w + x] = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );
    }
  }
}

// MotionSearch::m_motionErrorLumaFracColumn in C: the vertical pass of motionErrorLumaFrac4 for each vector, on the rows of
// filterColumn4Core from rowOffset[i] on, and its exact error (no early exit).
static void motionErrorLumaFracColumnCore( const Pel* org, const ptrdiff_t origStride, const Pel* filtered, const int w, const int h, const int num,
                                           const int16_t* const* yFilter, const int* rowOffset, const int bitDepth, int* error )
{
  const Pel maxSampleValue = ( 1 << bitDepth ) - 1;

  for( int i = 0; i < num; i++ )
  {
    const int16_t* f    = yFilter[i];
    const Pel*     rows = filtered + rowOffset[i] * w;
    int            sumError = 0;
    for( int y = 0; y < h; y++ )
    {
      const Pel* row     = rows + y * w;
      const Pel* origRow = org + y * origStride;
      for( int x = 0; x < w; x++ )
      {
        int sum = f[0] * row[x] + f[1] * row[x + w] + f[2] * row[x + 2 * w] + f[3] * row[x + 3 * w];
        sum = ( sum + ( 1 << 5 ) ) >> 6;
        sum = sum < 0 ? 0 : ( sum > maxSampleValue ? maxSampleValue : sum );
        sumError += ( sum - origRow[x] ) * ( sum - origRow[x] );
      }
    }
    error[i] = sumError;
  }
}

void applyFrac8Core_6Tap( const Pel* org, const ptrdiff_t origStride, Pel* dst, const ptrdiff_t dstStride, const int w, const int h, const int16_t* xFilter, const int16_t* yFilter, const int bitDepth )
{
  const int numFilterTaps   = 7;
  const int centreTapOffset = 3;
  const int maxValue        = ( 1 << bitDepth ) - 1;

  Pel tempArray[64 + numFilterTaps][64];

  for( int by = 1; by < h + numFilterTaps - 1; by++ )
  {
    const int yOffset = by - centreTapOffset;
    const Pel *sourceRow = org + yOffset * origStride;
    for( int bx = 0; bx < w; bx++ )
    {
      int base = bx - centreTapOffset;
      const Pel *rowStart = sourceRow + base;

      int sum = 0;
      sum += xFilter[1] * rowStart[1];
      sum += xFilter[2] * rowStart[2];
      sum += xFilter[3] * rowStart[3];
      sum += xFilter[4] * rowStart[4];
      sum += xFilter[5] * rowStart[5];
      sum += xFilter[6] * rowStart[6];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      tempArray[by][bx] = sum;
    }
  }

  Pel *dstRow = dst;
  for( int by = 0; by < h; by++, dstRow += dstStride )
  {
    Pel *dstPel = dstRow;
    for( int bx = 0; bx < w; bx++, dstPel++ )
    {
      int sum = 0;

      sum += yFilter[1] * tempArray[by + 1][bx];
      sum += yFilter[2] * tempArray[by + 2][bx];
      sum += yFilter[3] * tempArray[by + 3][bx];
      sum += yFilter[4] * tempArray[by + 4][bx];
      sum += yFilter[5] * tempArray[by + 5][bx];
      sum += yFilter[6] * tempArray[by + 6][bx];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxValue ? maxValue : sum );
      *dstPel = sum;
    }
  }
}

void applyFrac8Core_4Tap( const Pel* org, const ptrdiff_t origStride, Pel* dst, const ptrdiff_t dstStride, const int w, const int h, const int16_t* xFilter, const int16_t* yFilter, const int bitDepth )
{
  const int numFilterTaps   = 3;
  const int centreTapOffset = 1;
  const int maxValue        = ( 1 << bitDepth ) - 1;

  Pel tempArray[64 + numFilterTaps][64];

  for( int by = 0; by < h + numFilterTaps; by++ )
  {
    const int yOffset    = by - centreTapOffset;
    const Pel* sourceRow = org + yOffset * origStride;

    for( int bx = 0; bx < w; bx++ )
    {
      int base = bx - centreTapOffset;
      const Pel* rowStart = sourceRow + base;

      int sum = 0;
      sum += xFilter[0] * rowStart[0];
      sum += xFilter[1] * rowStart[1];
      sum += xFilter[2] * rowStart[2];
      sum += xFilter[3] * rowStart[3];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      tempArray[by][bx] = sum;
    }
  }

  Pel* dstRow = dst;
  for( int by = 0; by < h; by++, dstRow += dstStride )
  {
    Pel* dstPel = dstRow;
    for( int bx = 0; bx < w; bx++, dstPel++ )
    {
      int sum = 0;
      sum += yFilter[0] * tempArray[by + 0][bx];
      sum += yFilter[1] * tempArray[by + 1][bx];
      sum += yFilter[2] * tempArray[by + 2][bx];
      sum += yFilter[3] * tempArray[by + 3][bx];

      sum = ( sum + ( 1 << 5 ) ) >> 6;
      sum = sum < 0 ? 0 : ( sum > maxValue ? maxValue : sum );
      *dstPel = sum;
    }
  }
}

inline static float fastExp( float n, float d )
{
  // using the e^x ~= ( 1 + x/n )^n for n -> inf. The base is clamped at 0, e^x's limit: from x = -1024 on it would turn
  // negative and its even power grow without bound (inf from about x = -2140, then a NaN sample stored as 0, a black
  // dot). VVenC's own sigmas keep x above about -710 (luma) and -910 (chroma, sigma^2 900); the tune's small SVT-AV1
  // sigma reached it at bright moving edges.
  float x = std::max( 0.0f, 1.0f + n / ( d * 1024 ) );
  x *= x; x *= x; x *= x; x *= x;
  x *= x; x *= x; x *= x; x *= x;
  x *= x; x *= x;
  return x;
}

static const int32_t xSzm[6] = {0, 1, 20, 336, 5440, 87296};

// works for bit depths up to incl. 12 and power-of-2 block dimensions in both directions
void applyPlanarCorrectionCore( const Pel* refPel, const ptrdiff_t refStride, Pel* dstPel, const ptrdiff_t dstStride, const int32_t w, const int32_t h, const ClpRng& clpRng, const uint16_t motionError )
{
  const int32_t blockSize = w * h;
  const int32_t log2Width = floorLog2 (w);
  const int32_t maxPelVal = clpRng.max();
  const int32_t mWeight   = std::min (512u, (uint32_t) motionError * (uint32_t) motionError);
  const int32_t xSum      = (blockSize * (w - 1)) >> 1;
  int32_t x1yzm = 0,  x2yzm = 0,  ySum = 0;
  int32_t b0, b1, b2;
  int64_t numer, denom;

  for (int32_t y = 0; y < h; y++) // sum up dot-products between indices and sample diffs
  {
    for (int32_t x = 0; x < w; x++)
    {
      const Pel* pDst = dstPel + y * dstStride + x;
      const Pel* pRef = refPel + y * refStride + x;
      const int32_t z = *pDst - *pRef;

      x1yzm += x * z;  x2yzm += y * z;  ySum += z;
    }
  }

  denom = blockSize * xSzm[log2Width]; // plane-fit parameters, in fixed-point arithmetic
  numer = (int64_t) mWeight * ((int64_t) x1yzm * blockSize - xSum * ySum);
  b1 = int32_t ((numer < 0 ? numer - (denom >> 1) : numer + (denom >> 1)) / denom);
  b1 = (b1 < INT16_MIN ? INT16_MIN : (b1 > INT16_MAX ? INT16_MAX : b1));
  numer = (int64_t) mWeight * ((int64_t) x2yzm * blockSize - xSum * ySum);
  b2 = int32_t ((numer < 0 ? numer - (denom >> 1) : numer + (denom >> 1)) / denom);
  b2 = (b2 > INT16_MAX ? INT16_MAX : (b2 < INT16_MIN ? INT16_MIN : b2));
  b0 = (mWeight * ySum - (b1 + b2) * xSum + (blockSize >> 1)) >> (log2Width << 1);

  if (b0 == 0 && b1 == 0 && b2 == 0) return;

  for (int32_t y = 0; y < h; y++) // perform deblocking by adding fitted correction plane
  {
    for (int32_t x = 0; x < w; x++)
    {
      Pel* const pDst = dstPel + y * dstStride + x;
      const int32_t p = (b0 + b1 * x + b2 * y + 256) >> 9; // fixed-point plane corrector
      const int32_t z = *pDst - p;

      *pDst = Pel (z < 0 ? 0 : (z > maxPelVal ? maxPelVal : z));
    }
  }
}

void applyBlockCore( const CPelBuf& src, PelBuf& dst, const CompArea& blk, const ClpRng& clpRng, const Pel** correctedPics, int numRefs, const int* verror, const double* refStrenghts, double weightScaling, double sigmaSq )
{
  const int         w = blk.width;
  const int         h = blk.height;
  const int        bx = blk.x;
  const int        by = blk.y;

  const ptrdiff_t srcStride = src.stride;
  const ptrdiff_t dstStride = dst.stride;

  const Pel *srcPel = src.bufAt( bx, by );
        Pel *dstPel = dst.bufAt( bx, by );

  const Pel maxSampleValue = clpRng.max();

  int vnoise[2 * VVENC_MCTF_RANGE] = { 0, };
  float vsw [2 * VVENC_MCTF_RANGE] = { 0.0f, };
  float vww [2 * VVENC_MCTF_RANGE] = { 0.0f, };

  int minError = INT32_MAX;

  for( int i = 0; i < numRefs; i++ )
  {
    int64_t variance = 0, diffsum = 0;
    const ptrdiff_t refStride = w;
    const Pel *     refPel    = correctedPics[i];
    for( int y1 = 0; y1 < h; y1++ )
    {
      for( int x1 = 0; x1 < w; x1++ )
      {
        const Pel pix = *( srcPel + srcStride * y1 + x1 );
        const Pel ref = *( refPel + refStride * y1 + x1 );

        const int diff = pix - ref;
        variance += diff * diff;
        if( x1 != w - 1 )
        {
          const Pel pixR = *( srcPel + srcStride * y1 + x1 + 1 );
          const Pel refR = *( refPel + refStride * y1 + x1 + 1 );
          const int diffR = pixR - refR;
          diffsum += ( diffR - diff ) * ( diffR - diff );
        }
        if( y1 != h - 1 )
        {
          const Pel pixD = *( srcPel + srcStride * y1 + x1 + srcStride );
          const Pel refD = *( refPel + refStride * y1 + x1 + refStride );
          const int diffD = pixD - refD;
          diffsum += ( diffD - diff ) * ( diffD - diff );
        }
      }
    }
    variance *= (int64_t) 1 << (2*(10-clpRng.bd));
    diffsum  *= (int64_t) 1 << (2*(10-clpRng.bd));
    const int cntV = w * h;
    const int cntD = 2 * cntV - w - h;
    vnoise[i] = ( int ) round( ( 15.0 * cntD / cntV * variance + 5.0 ) / ( diffsum + 5.0 ) );
    minError = std::min( minError, verror[i] );
  }

  for( int i = 0; i < numRefs; i++ )
  {
    const int error = verror[i];
    const int noise = vnoise[i];
    float ww = 1, sw = 1;
    ww *= ( noise < 25 ) ? 1.0 : 0.6;
    sw *= ( noise < 25 ) ? 1.0 : 0.8;
    ww *= ( error < 50 ) ? 1.2 : ( ( error > 100 ) ? 0.6 : 1.0 );
    sw *= ( error < 50 ) ? 1.0 : 0.8;
    ww *= ( ( minError + 1.0 ) / ( error + 1.0 ) );

    vww[i] = ww * weightScaling * refStrenghts[i];
    vsw[i] = sw * 2 * sigmaSq;
  }

  for( int y = 0; y < h; y++ )
  {
    for( int x = 0; x < w; x++ )
    {
      const Pel orgVal  = *( srcPel + srcStride * y + x );
      float temporalWeightSum = 1.0;
      float newVal = ( float ) orgVal;

      for( int i = 0; i < numRefs; i++ )
      {
        const Pel* pCorrectedPelPtr = correctedPics[i] + y * w + x;
        const int    refVal = *pCorrectedPelPtr;
        const int    diff   = refVal - orgVal;
        const float  diffSq = diff * diff;

        float weight = vww[i] * fastExp( -diffSq, vsw[i] );
        newVal += weight * refVal;
        temporalWeightSum += weight;
      }
      newVal /= temporalWeightSum;
      Pel sampleVal = ( Pel ) ( newVal + 0.5 );
      sampleVal = ( sampleVal < 0 ? 0 : ( sampleVal > maxSampleValue ? maxSampleValue : sampleVal ) );
      *( dstPel + dstStride * y + x ) = sampleVal;
    }
  }
}

double calcVarCore( const Pel* org, const ptrdiff_t origStride, const int w, const int h )
{
  // calculate average
  int avg = 0;
  for( int y1 = 0; y1 < h; y1++ )
  {
    for( int x1 = 0; x1 < w; x1++ )
    {
      avg = avg + *( org + x1 + y1 * origStride );
    }
  }
  avg <<= 4;
  avg = avg / ( w * h );

  // calculate variance
  int64_t variance = 0;
  for( int y1 = 0; y1 < h; y1++ )
  {
    for( int x1 = 0; x1 < w; x1++ )
    {
      int pix = *( org + x1 + y1 * origStride ) << 4;
      variance = variance + ( pix - avg ) * ( pix - avg );
    }
  }

  return variance / 256.0;
}

MotionSearch::MotionSearch( bool enableOpt )
  : m_encCfg    ( nullptr )
  , m_threadPool( nullptr )
{
  m_motionErrorLumaIntX     = motionErrorLumaInt;
  m_motionErrorLumaInt8     = motionErrorLumaInt;
  m_motionErrorLumaInt4     = motionErrorLumaInt4Loop<motionErrorLumaInt>;
  m_motionErrorLumaFracX[0] = motionErrorLumaFrac6;
  m_motionErrorLumaFrac8[0] = motionErrorLumaFrac6;
  m_motionErrorLumaFracX[1] = motionErrorLumaFrac4;
  m_motionErrorLumaFrac8[1] = motionErrorLumaFrac4;
  m_filterColumn4             = filterColumn4Core;
  m_motionErrorLumaFracColumn = motionErrorLumaFracColumnCore;
  m_calcVar                 = calcVarCore;

  if( enableOpt )
  {
#if defined( TARGET_SIMD_X86 ) && ENABLE_SIMD_OPT_MCTF
    initMotionSearch_X86();
#endif
#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT_MCTF
    initMotionSearch_ARM();
#endif
  }
}

void MotionSearch::initSearch( const VVEncCfg& encCfg, NoMallocThreadPool* threadPool )
{
  m_encCfg          = &encCfg;
  m_threadPool      = threadPool;
  m_lowResFltSearch = encCfg.m_vvencMCTF.MCTFSpeed > 0;
  m_searchPttrn     = encCfg.m_vvencMCTF.MCTFSpeed > 0 ? ( encCfg.m_vvencMCTF.MCTFSpeed >= 3 ? 2 : 1 ) : 0;
  m_mctfUnitSize    = encCfg.m_vvencMCTF.MCTFUnitSize;
}

MCTF::MCTF( bool enableOpt )
  : MotionSearch ( enableOpt )
  , m_isFinalPass( true )
  , m_filterPoc  ( 0 )
  , m_lastPicIn  ( nullptr )
{
  m_applyFrac[0][0]         = applyFrac8Core_6Tap;
  m_applyFrac[0][1]         = applyFrac8Core_4Tap;
  m_applyFrac[1][0]         = applyFrac8Core_6Tap;
  m_applyFrac[1][1]         = applyFrac8Core_4Tap;
  m_applyPlanarCorrection   = applyPlanarCorrectionCore;
  m_applyBlock              = applyBlockCore;
  FGAnalyzer::initKernels( m_fgaKernels );

  if( enableOpt )
  {
#if defined( TARGET_SIMD_X86 ) && ENABLE_SIMD_OPT_MCTF
    initMCTF_X86();
#endif
#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT_MCTF
    initMCTF_ARM();
#endif
  }
}

MCTF::~MCTF()
{
}

void MCTF::init( const VVEncCfg& encCfg, bool isFinalPass, NoMallocThreadPool* threadPool )
{
  CHECK( encCfg.m_vvencMCTF.numFrames != encCfg.m_vvencMCTF.numStrength, "should have been checked before" );

  initSearch( encCfg, threadPool );
  m_isFinalPass = isFinalPass;
  m_filterPoc   = 0;
  m_noisyGate     = false;
  std::fill( m_noiseFp16, m_noiseFp16 + MAX_NUM_COMP, 0 );
  m_area        = Area( 0, 0, m_encCfg->m_PadSourceWidth, m_encCfg->m_PadSourceHeight );

  // TLayer (TL) dependent definition of drop frames: TL = 4,  TL = 3,  TL = 2,  TL = 1,  TL = 0
  const static int sMCTFSpeed[5] { 0, 0, ((3<<12) + (2<<9) + (2<<6) + (0<<3) + 0),   ((3<<12) + (2<<9) + (2<<6) + (0<<3) + 0),   ((3<<12) + (3<<9) + (3<<6) + (2<<3) + 2) };

  m_MCTFSpeedVal     = sMCTFSpeed[ m_encCfg->m_vvencMCTF.MCTFSpeed ];

  // The filter strength per MCTF index, from the GOP's key pictures (the last index, the pictures most others predict
  // from) down the temporal levels: the configured strength, raised for the three upper levels with MCTFLevelTilt. A
  // cleaner reference pays most where more pictures predict from it. The configuration allows it in random access only
  // (checkCfgParameter): with GOP size 1 (all intra) every picture has MCTF index 0 and none is predicted from another,
  // and in low delay (no picture reordering) the raise costs bits (measured +0.8 to +0.9 % BD-rate on a grainy and a
  // clean clip). BIM keeps the configured strength, the film grain analysis its own fixed strength.
  static constexpr double LEVEL_RAISE[ 4 ] = { 0.6, 0.46, 0.21, 0.0 };   // from the key pictures down
  const bool levelTilt = m_encCfg->m_vvencMCTF.MCTFLevelTilt > 0;
  const int  numFrames = m_encCfg->m_vvencMCTF.numFrames;
  for( int i = 0; i < numFrames; i++ )
  {
    const int level     = std::min( numFrames - 1 - i, 3 );
    m_filterStrength[i] = m_encCfg->m_vvencMCTF.MCTFStrengths[i] * ( levelTilt ? 1.0 + LEVEL_RAISE[level] : 1.0 );
  }
}

// ====================================================================================================================
// Public member functions
// ====================================================================================================================


void MCTF::initPicture( Picture* pic )
{
  pic->getOrigBuf().extendBorderPel( MCTF_FRAME_MARGIN, true );
  pic->setSccFlags( m_encCfg );
}

void MCTF::processPictures( const PicList& picList, AccessUnitList& auList, PicList& doneList, PicList& freeList )
{
  // ensure this is only processed if necessary 
  if( picList.empty() || ( m_lastPicIn == picList.back() && ! picList.back()->isFlush ))
  {
    return;
  }
  m_lastPicIn = picList.back();

  // filter one picture (either all or up to frames to be encoded)
  if( picList.size()
      && m_filterPoc <= picList.back()->poc
      && ( m_encCfg->m_framesToBeEncoded <= 0 || m_filterPoc < m_encCfg->m_framesToBeEncoded ) )
  {
    // setup fifo of pictures to be filtered
    std::deque<Picture*> picFifo;
    int filterIdx = 0;
    for( auto pic : picList )
    {
      const int minPoc = m_filterPoc - VVENC_MCTF_RANGE;
      const int maxPoc = m_encCfg->m_vvencMCTF.MCTFFutureReference ? m_filterPoc + VVENC_MCTF_RANGE : m_filterPoc;
      if( pic->poc >= minPoc && pic->poc <= maxPoc )
      {
        picFifo.push_back( pic );
        if( pic->poc < m_filterPoc )
        {
          filterIdx += 1;
        }
      }
    }
    CHECK( picFifo.empty(), "MCTF: no pictures to be filtered found" );
    CHECK( filterIdx >= (int)picFifo.size(), "MCTF: picture filter error" );
    CHECK( picFifo[ filterIdx ]->poc != m_filterPoc, "MCTF: picture filter error" );
    // filter picture (when more than 1 picture is available for processing)
    if( picFifo.size() > 1 )
    {
      filter( picFifo, filterIdx );
    }
    // set picture done
    doneList.push_back( picFifo[ filterIdx ] );
  }

  // mark pictures not needed anymore
  for( auto pic : picList )
  {
    if( pic->poc > m_filterPoc - VVENC_MCTF_RANGE )
      break;
    freeList.push_back( pic );
  }
  m_filterPoc += 1;
}

void MCTF::subsampleReference( ReferenceSearch& ref, const bool addLevel ) const
{
  subsampleLuma( ref.srcPic->picBuffer, ref.bufferSub2 );
  subsampleLuma( ref.bufferSub2, ref.bufferSub4 );
  if( addLevel )
  {
    subsampleLuma( ref.bufferSub4, ref.bufferSub8 );
  }
}

void MCTF::subsampleReferences( std::deque<ReferenceSearch>& refs, const bool addLevel ) const
{
  if( !m_threadPool || refs.size() < 2 )
  {
    for( ReferenceSearch& ref : refs )
    {
      subsampleReference( ref, addLevel );
    }
    return;
  }

  struct SubsampleParams
  {
    const MCTF*      mctf;
    ReferenceSearch* ref;
    bool             addLevel;
  };
  static auto task = []( int, void* taskParam )
  {
    SubsampleParams* params = static_cast<SubsampleParams*>( taskParam );
    params->mctf->subsampleReference( *params->ref, params->addLevel );
    return true;
  };

  std::vector<SubsampleParams> params( refs.size() );   // sized up front: the tasks point into it
  WaitCounter taskCounter;
  for( size_t i = 0; i < refs.size(); i++ )
  {
    params[i] = { this, &refs[i], addLevel };
    m_threadPool->addBarrierTask( task, &params[i], &taskCounter );
  }
  taskCounter.wait();
}

void MCTF::motionEstimationMCTF(const std::vector<Picture*>& refPics, std::deque<TemporalFilterSourcePicInfo> &srcFrameInfo, const PelStorage& origBuf, PelStorage& origSubsampled2, PelStorage& origSubsampled4, PelStorage& origSubsampled8, std::vector<double> &mvErr, double &minError, bool addLevel, bool calcErr)
{
  if( refPics.empty() )
  {
    return;
  }
  const int wInBlks = (m_area.width + m_mctfUnitSize - 1) / m_mctfUnitSize;
  const int hInBlks = (m_area.height + m_mctfUnitSize - 1) / m_mctfUnitSize;
  const int width   = m_area.width;
  const int height  = m_area.height;

  // Each reference's srcPic points into srcFrameInfo, a deque, whose elements stay in place while more are appended.
  std::deque<ReferenceSearch> refs;
  for( Picture* refPic : refPics )
  {
    srcFrameInfo.push_back(TemporalFilterSourcePicInfo());
    TemporalFilterSourcePicInfo& srcPic = srcFrameInfo.back();
    srcPic.picBuffer.createFromBuf(refPic->getOrigBuf());
    srcPic.mvs.allocate(wInBlks, hInBlks);
    srcPic.index = std::min(5, std::abs(refPic->poc - m_filterPoc) - 1);

    refs.emplace_back();
    ReferenceSearch& ref = refs.back();
    ref.srcPic = &srcPic;
    ref.mv_0.allocate(width / (m_mctfUnitSize * 8) + 1, height / (m_mctfUnitSize * 8) + 1);
    ref.mv_1.allocate(width / (m_mctfUnitSize * 4) + 1, height / (m_mctfUnitSize * 4) + 1);
    ref.mv_2.allocate(width / (m_mctfUnitSize * 2) + 1, height / (m_mctfUnitSize * 2) + 1);
    if (addLevel)
    {
      ref.mv_m.allocate(width / (m_mctfUnitSize * 16) + 1, height / (m_mctfUnitSize * 16) + 1);
    }
  }
  subsampleReferences( refs, addLevel );

  // The search levels, coarse to fine: 1/8 resolution (only with addLevel), 1/4, 1/2, full resolution with blocks of
  // 2 x blockSize, full resolution with blockSize; each level starts from the previous level's vectors of the same
  // reference, so the levels run in turn, while the references of one level are independent and run together.
  const int blockSize = m_mctfUnitSize;
  std::vector<MotionSearchJob> jobs( refs.size() );
  for( int level = addLevel ? 0 : 1; level < 5; level++ )
  {
    for( size_t i = 0; i < refs.size(); i++ )
    {
      ReferenceSearch& r = refs[i];
      switch( level )
      {
      case 0:  jobs[i] = { &r.mv_m,        &origSubsampled8, &r.bufferSub8,        m_padding,         2 * blockSize, nullptr,                   1, false }; break;
      case 1:  jobs[i] = { &r.mv_0,        &origSubsampled4, &r.bufferSub4,        m_padding,         2 * blockSize, addLevel ? &r.mv_m : nullptr, addLevel ? 2 : 1, false }; break;
      case 2:  jobs[i] = { &r.mv_1,        &origSubsampled2, &r.bufferSub2,        m_padding,         2 * blockSize, &r.mv_0,                   2, false }; break;
      case 3:  jobs[i] = { &r.mv_2,        &origBuf,         &r.srcPic->picBuffer, MCTF_FRAME_MARGIN, 2 * blockSize, &r.mv_1,                   2, false }; break;
      default: jobs[i] = { &r.srcPic->mvs, &origBuf,         &r.srcPic->picBuffer, MCTF_FRAME_MARGIN,     blockSize, &r.mv_2,                   1, true  }; break;
      }
    }
    motionEstimationLumaJobs( jobs );
  }

  if (calcErr)
  {
    for( const ReferenceSearch& ref : refs )
    {
      const Array2D<MotionVector>& mvs = ref.srcPic->mvs;
      double sumErr = 0.0;
      for (int y = 0; y < mvs.h(); y++) // going over ref pic in block steps
      {
        for (int x = 0; x < mvs.w(); x++)
        {
          sumErr += mvs.get(x, y).error;
        }
      }
      double S = 1.0 / (mvs.w() * mvs.h());
      mvErr.push_back(sumErr * S);
      minError = std::min(minError, sumErr * S);
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// Tune film: noise gate and temporal filter (SVT-AV1-Essential, Source/Lib/Codec)
// ---------------------------------------------------------------------------------------------------------------------

// A picture is noisy when the luma estimate is at least this. Essential tests log1p( noise ) in 16.16 >= 16000
// (pd_process.c 3864, svt_aom_noise_log1p_fp16 temporal_filtering.c 571-589): its table of ln( x ) x 65536 in steps of
// 1 / 32 has 14623 and 16242 at the entries 40 and 41 (x = 1.25, 1.28125), the interpolation 14623 + rest x 1619 / 2048
// reaches 16000 from rest 1742, so noise >= 81920 + 1742 - 65536 = 18126 (0.2766 of an 8-bit level). An unreliable
// estimate (-65536) is not noisy.
static constexpr int NOISY_LEVEL_FP16 = 18126;

// Essential's flat-picture limit of its noisy rule (definitions.h 88: VQ_PIC_AVG_VARIANCE_TH)
static constexpr int VQ_PIC_AVG_VARIANCE = 1000;

// svt_estimate_noise_highbd_fp16_c (temporal_filtering.c 3591-3621), over the interior samples: where the
// Sobel gradient is below EDGE_THRESHOLD (8-bit units) the Laplacian's magnitude is summed; the mean x sqrt(
// pi / 2 ) / 6 is the noise's standard deviation (Immerkaer's estimator). Both measures are rounded to 8-bit
// units sample by sample, as there.
static int noiseLevelFp16( const int16_t* plane, ptrdiff_t stride, int width, int height, int bitDepth )
{
  static constexpr int     EDGE_THRESHOLD    = 50;      // temporal_filtering.h 19
  static constexpr int64_t SQRT_PI_BY_2_FP16 = 82137;   // temporal_filtering.h 20
  static constexpr int     SMOOTH_THRESHOLD  = 16;      // temporal_filtering.h 21: fewer smooth samples, no estimate
  int64_t sum = 0, num = 0;
  g_pelBufOP.smoothLaplacianSums( plane, stride, width, height, bitDepth, EDGE_THRESHOLD, sum, num );
  return num < SMOOTH_THRESHOLD ? -65536 : int( ( sum * SQRT_PI_BY_2_FP16 ) / ( 6 * num ) );
}

// the pictures Essential's temporal filter processes under the recipe: no key pictures (enable_tf_key 0), layers 0 and
// 1 only (pd_process.c 4512-4525); the noise is estimated on them alone
static bool vqFiltersPicture( bool intraPicture, int temporalId )
{
  return !intraPicture && temporalId <= 1;
}

// Essential's luma decay control is 3, + 1 when filt_to_unfilt_diff x 100 / log1p( noise ) > 150 on a non-I picture
// (temporal_filtering.c 2697-2711). filt_to_unfilt_diff is measured only on a filtered I picture and starts at
// ( uint32_t ) ~0 (pd_process.c 5147); no I picture is filtered under the recipe, so the unsigned product wraps to
// 4294967196 and the ratio, an int, depends on log1p( noise ) in 16.16 alone, ( noise x 2016 ) >> 11 for small noise
// (temporal_filtering.c 571-589): 0 for noise 1 (ratio 0), 1 for noise 2 (ratio -100), from noise 3 on 2 or more (ratio
// above 150). The by-the-book value would stay 3.
static int tfDecayControl( int lumaNoiseFp16 )
{
  return lumaNoiseFp16 >= 3 ? 4 : 3;
}

// temporal_filtering.c 2714-2741: the configured quantizer's index less percents[ hierarchical levels <= 4 ][ offset ]
// % of its quantizer (md_process.c 24-26), offset 0 for a key picture, else min( layer + 1, 5 ); found with
// svt_av1_compute_qdelta_fp (av1QIndexDelta). Essential's quantizers are fp8: the target is not rounded to an integer.
static int tfQIndex( int leafQp, bool intraPicture, int temporalId, int maxTemporalId )
{
  static const int PERCENTS[2][6] = { { 75, 70, 60, 20, 15, 0 }, { 76, 60, 30, 15, 8, 4 } };
  const int    baseQIndex = av1QIndexOfVvcQp( leafQp );
  const int    offset     = intraPicture ? 0 : std::min( temporalId + 1, 5 );
  const int    percent    = PERCENTS[maxTemporalId <= 4 ? 1 : 0][offset];
  const double target     = g_av1AcQuant[baseQIndex] * ( 100 - percent ) / 100.0;
  return baseQIndex + av1QIndexDelta( g_av1AcQuant[baseQIndex], target );
}

// decay = n^2 x q_decay x 2^( 12 - shift ), shift = 10 + ( 4 - tf_strength ) (temporal_filtering.c 2764-2773, 601-606);
// n = decay control x ( 0.7 + log1p( noise ) ) (592-598, 2757; std::log1p in place of Essential's table, under 1e-4
// apart); q_decay = ( q >= 128 ? q^2 >> 5 : max( 4q, 1 ) ) / 256 (2748-2754, TF_QINDEX_CUTOFF 128)
static double tfDecay( int decayControl, int noiseFp16, int qIndex, int tfStrength )
{
  const double n         = decayControl * ( 0.7 + std::log1p( std::max( noiseFp16, 0 ) / 65536.0 ) );
  const int    qDecayFp8 = qIndex >= 128 ? ( qIndex * qIndex ) >> 5 : std::max( qIndex << 2, 1 );
  return n * n * ( qDecayFp8 / 256.0 ) * std::ldexp( 1.0, tfStrength - 2 );
}

// Essential's exponent E / decay against VVenC's diff^2 / ( 2 x sw x sigmaSq ): a 10-bit difference
// squared is 16 times the 8-bit one, so the two are equal for the same difference when 2 x sigmaSq = 16 x
// decay at 10 bits (sw stays VVenC's)
static double tfSigmaSq( double decay, int bitDepth )
{
  return std::ldexp( 8.0 * decay, 2 * ( bitDepth - 10 ) );
}

// compute_picture_spatial_statistics (pic_analysis_process.c 602-620): the 64x64 blocks' variances, integers, averaged
// with an integer division; the blocks on the right and bottom edges padded as measureVarBoostUnit pads them
static int picAvgVariance( const int16_t* luma, ptrdiff_t stride, int width, int height, int bitDepth )
{
  const int unitsPerRow    = ( width  + VAR_BOOST_UNIT - 1 ) >> TUNE_QP_UNIT_LOG2;
  const int unitsPerColumn = ( height + VAR_BOOST_UNIT - 1 ) >> TUNE_QP_UNIT_LOG2;
  VarBoostUnitStats stats;
  int64_t sum = 0;
  for( int unitY = 0; unitY < unitsPerColumn; unitY++ )
  {
    for( int unitX = 0; unitX < unitsPerRow; unitX++ )
    {
      measureVarBoostUnit( luma, stride, width, height, unitX, unitY, bitDepth, stats );
      sum += int64_t( stats.variance );
    }
  }
  return int( sum / ( int64_t( unitsPerRow ) * unitsPerColumn ) );
}


void MCTF::filter( const std::deque<Picture*>& picFifo, int filterIdx )
{
  PROFILER_SCOPE_AND_STAGE( 1, g_timeProfiler, P_MCTF );

  Picture* pic = picFifo[ filterIdx ];

  // first-pass temporal downsampling
  if( ! m_isFinalPass && pic->gopEntry->m_skipFirstPass )
  {
    return;
  }

  // The tune's SVT-AV1-style temporal filter: whether Essential filters this picture (film's filtered-picture set, else
  // VVenC's set) and the noise gate (film's noise gate), estimated on those pictures before filtering and held for the
  // pictures after them in POC order, Essential's display order (pd_process.c 3773-3776, 3864)
  const bool vqPicture    = pic->gopEntry && vqFiltersPicture( pic->gopEntry->m_sliceType == 'I', pic->gopEntry->m_temporalId );
  const bool mayFilter      = !m_encCfg->m_psyTune.tfVq || vqPicture;
  if( m_encCfg->m_psyTune.noise )
  {
    if( vqPicture && pic->useMCTF )
    {
      estimateNoise( *pic );
    }
    pic->m_picShared->m_isNoisy = m_noisyGate;
  }

  const int mctfIdx            = pic->gopEntry ? pic->gopEntry->m_mctfIndex : -1;
  const double overallStrength = mctfIdx >= 0 ? m_encCfg->m_vvencMCTF.MCTFStrengths[ mctfIdx ] : -1.0;
  const double filterStrength  = mctfIdx >= 0 ? m_filterStrength[ mctfIdx ] : -1.0;   // with the level tilt
  double   meanRmsAcrossPic    = 0.0;
  uint64_t sumSRmsAcrossPic    = 0;
  uint16_t nMax = 0, maxRmsCTU = 0;
  bool  isFilterThisFrame      = mctfIdx >= 0 && ( pic->useMCTF || pic->gopEntry->m_isStartOfGop );
  // The film grain analysis looks at the first picture of every GOP, the pictures FgaMaxTempDepth adds
  // (GOPCfg::xSetFgaLayer) and the first picture of every shot: the sequence's first picture and the scene cuts
  // PreProcess finds, so that no shot is given the grain of another. PreProcess marks a cut when the picture after it
  // has passed, which MCTF's future references guarantee here; with the look-ahead, pictures reach the analysis in
  // coding order, where only GOP starts keep the analyses in POC order (EncGOP::xAnalyzeFilmGrain).
  const bool fgaShots          = !m_encCfg->m_LookAhead && m_encCfg->m_vvencMCTF.MCTFFutureReference;
  const bool fgaShotStart      = fgaShots && ( pic->poc == 0 || pic->m_picShared->fgaSceneCut() );
  // A shot start has no neighbour before it in its shot, so its temporal residual is one-sided and overshoots the
  // grain (11-28 % in the fine band on a 4K film shot, where two-sided analyses inside the shot land at 0.88-0.95).
  // So with the improved analysis (--fga 2) the picture after it, whose neighbours are both inside the shot, is analysed
  // as well and restarts the shot's statistics without the start's analysis (EncGOP::xIssueFgaTask), which then serves
  // the start picture alone. PreProcess has marked the cut on the picture before it by then (fgaLastSceneCutPoc).
  // POCs follow the input order here and never restart (POC0IDR and leading pictures change only the coding order),
  // so POC 1 is always the picture after the first shot start, POC 0.
  const bool fgaShotRestart    = fgaShots && m_encCfg->m_fga >= 2
                                 && ( pic->poc == 1 || pic->m_picShared->fgaLastSceneCutPoc() == pic->poc - 1 );
  const bool fgaPicture        = m_encCfg->m_fga && m_isFinalPass
                                 && ( pic->gopEntry->m_isStartOfGop || pic->gopEntry->m_isFgaPicture || fgaShotStart || fgaShotRestart );
  if( fgaPicture && fgaShotRestart )
  {
    pic->m_picShared->fgaShotRestart() = true;
  }
  // A picture the analysis looks at that MCTF does not filter: its motion is estimated for the analysis copies only,
  // nothing that changes the coding (the filtered picture, the QP offsets).
  const bool fgaOnly           = fgaPicture && !isFilterThisFrame;

  int dropFrames = ( m_encCfg->m_usePerceptQPA ? VVENC_MCTF_RANGE >> 1 : 0 );
  if( isFilterThisFrame || fgaOnly )
  {
    // the reference range of the picture's temporal level: for an analysis-only picture that of its analysis layer,
    // at most 4 (MCTF has a level 5 only for GOP 64 below QP 16); a shot start that FgaMaxTempDepth does not select
    // gets level 0, the full range of a GOP start
    const int fgaTLayer = pic->gopEntry->m_isFgaPicture ? std::min( pic->gopEntry->m_fgaLayer, 4 ) : 0;
    const int idxTLayer = isFilterThisFrame ? m_encCfg->m_vvencMCTF.numFrames - (mctfIdx + 1) : fgaTLayer;
    const int threshold = (m_MCTFSpeedVal >> (idxTLayer * 3)) & 7;

    dropFrames          = std::min(VVENC_MCTF_RANGE, threshold);
    isFilterThisFrame   = isFilterThisFrame && threshold < VVENC_MCTF_RANGE;
  }

  const int filterFrames = VVENC_MCTF_RANGE - 2 - dropFrames;

  int dropFramesFront = std::min( std::max(                                          filterIdx - filterFrames, 0 ), dropFrames + 2 );
  int dropFramesBack  = std::min( std::max( static_cast<int>( picFifo.size() ) - 1 - filterIdx - filterFrames, 0 ), dropFrames + 2 );

  if ( isFilterThisFrame || fgaOnly )
  {
    bool  useMCTFadaptation = true;
    const bool condAddLevel = useMCTFadaptation && m_area.width >= 1920;
    std::vector<double> mvErr;
    double minError = MAX_DOUBLE;

    const PelStorage& origBuf = pic->getOrigBuffer();
          PelStorage& fltrBuf = pic->getFilteredOrigBuffer();

    // subsample original picture so it only needs to be done once
    PelStorage origSubsampled2;
    PelStorage origSubsampled4;
    PelStorage origSubsampled8;
    subsampleLuma( origBuf,         origSubsampled2 );
    subsampleLuma( origSubsampled2, origSubsampled4 );
    if (condAddLevel)
    {
      subsampleLuma(origSubsampled4, origSubsampled8);
    }

    // determine motion vectors
    std::deque<TemporalFilterSourcePicInfo> srcFrameInfo;
    std::vector<Picture*> refPics;
    for ( int i = dropFramesFront; i < picFifo.size() - dropFramesBack; i++ )
    {
      Picture* curPic = picFifo[ i ];
      if ( curPic->poc == m_filterPoc )
      {
        continue;
      }
      refPics.push_back( curPic );
    }
    motionEstimationMCTF(refPics, srcFrameInfo, origBuf, origSubsampled2, origSubsampled4, origSubsampled8 ,mvErr, minError, condAddLevel, useMCTFadaptation);

    int lastIndexRefFr = -1;
    if ((m_encCfg->m_vvencMCTF.MCTFSpeed < 4) && (minError > 80))
    {
      useMCTFadaptation = false;
    }
    if (useMCTFadaptation && minError)
    {
      const double errThr = 0.75 * minError * srcFrameInfo.size();
      int avgErrCond = 0;
      int minErrCond = 0;
      double factErr = m_encCfg->m_vvencMCTF.MCTFSpeed < 4 ? 1.0 : 2.0 ;
      double SizeThi = m_encCfg->m_vvencMCTF.MCTFSpeed < 4  ? filterFrames + 1 : 3.0;

      for (const double& framMvErr : mvErr)
      {
        if (factErr * framMvErr > errThr)
        {
          avgErrCond++;
        }
        if (framMvErr > SizeThi * minError)
        {
          minErrCond++;
        }
      }
      int newFilterFrames = minErrCond ? filterFrames : (filterFrames + 2 - avgErrCond);
      if (filterFrames <= 2 && newFilterFrames > 3)   newFilterFrames = 3;

      // MCTFSpeed 4 stops at the first reference whose error is too large, so it searches them one at a time; otherwise
      // all further references are searched together after the loop
      const bool stopOnError = m_encCfg->m_vvencMCTF.MCTFSpeed == 4;
      std::vector<Picture*> furtherRefPics;
      for (int curIdx = filterFrames + 1; (curIdx < newFilterFrames + 1)&&((lastIndexRefFr == -1)); curIdx++)
      {
        for (int i = 0; i < picFifo.size(); i++)
        {
          Picture* curPic = picFifo[i];
          if (curIdx == std::abs(curPic->poc - m_filterPoc))
          {
            if( !stopOnError )
            {
              furtherRefPics.push_back( curPic );
              continue;
            }
            motionEstimationMCTF({ curPic }, srcFrameInfo, origBuf, origSubsampled2, origSubsampled4, origSubsampled8, mvErr, minError, condAddLevel, true);
            int nSize = (int(srcFrameInfo.size()) & 1) + int(srcFrameInfo.size());
            const double errThrcur = 0.75 * minError * nSize;
            if (mvErr.back() > errThrcur)
            {
              lastIndexRefFr = curIdx;
              break;
            }
          }
        }
      }
      motionEstimationMCTF(furtherRefPics, srcFrameInfo, origBuf, origSubsampled2, origSubsampled4, origSubsampled8, mvErr, minError, condAddLevel, false);
      if ((lastIndexRefFr != -1))
      {
        for (auto it = srcFrameInfo.begin(); it != srcFrameInfo.end(); )
        {
          if ((it->index + 1) >= lastIndexRefFr)
          {
            it = srcFrameInfo.erase(it);
          }
          else
          {
            ++it;
          }
        }
      }
    }

    // the sigma of the tune's SVT-AV1-style filter strength (--tf-strength), or VVenC's own
    double tuneSigmaSqOfComp[ MAX_NUM_COMP ];
    const double* sigmaSqOfComp = nullptr;
    if( m_encCfg->m_psyTune.tfStrength >= 0 && isFilterThisFrame && mayFilter )
    {
      tuneSigmaSq( *pic, tuneSigmaSqOfComp );
      sigmaSqOfComp = tuneSigmaSqOfComp;
    }

    // filter
    if( isFilterThisFrame && pic->useMCTF && mayFilter )
    {
      fltrBuf.create( m_encCfg->m_internChromaFormat, m_area, 0, MCTF_FRAME_MARGIN );
      bilateralFilter( origBuf, srcFrameInfo, fltrBuf, filterStrength, sigmaSqOfComp );

      // CuTreePicStrength's noise floor (CuTree::xSetQpOffsets): the luma energy the filter removes, measured on the
      // pictures of temporal layer 2, whose strength-table entry does not change with the QP (the filter's sigma does)
      if( m_encCfg->m_cuTreePicScale > 0.0 && pic->gopEntry->m_temporalId == 2 )
      {
        const CPelBuf orig = origBuf.get( COMP_Y );
        const CPelBuf filt = fltrBuf.get( COMP_Y );
        int64_t sse = 0;
        for( int y = 0; y < (int)orig.height; y++ )
        {
          for( int x = 0; x < (int)orig.width; x++ )
          {
            const int64_t d = orig.at( x, y ) - filt.at( x, y );
            sse += d * d;
          }
        }
        pic->m_picShared->m_mctfNoiseVar = double( sse ) / ( double( orig.width ) * orig.height );
      }
    }

    // The film grain analysis compares the original with a filtered copy of fixed strength, independent of the
    // filtering for the encoding, as the dedicated temporal filter of the VTM analysis does (strength 1.5), on the
    // pictures chosen above (fgaPicture), whose motion has just been estimated.
    if( fgaPicture )
    {
      static constexpr double FGA_FILTER_STRENGTH = 1.5;
      if( isFilterThisFrame && pic->useMCTF && mayFilter && !sigmaSqOfComp && filterStrength == FGA_FILTER_STRENGTH )
      {
        // the picture filtered for the encoding is exactly the one the analysis needs (from QP 20 on with MCTFLevelTilt
        // off; the tilt raises the upper temporal levels' strength, so for those the analysis filters its own copy)
        pic->m_picShared->fgaUsesFilteredBuf() = true;
      }
      else
      {
        PelStorage& fgaBuf = pic->m_picShared->getFgaFilteredBuf();
        fgaBuf.create( m_encCfg->m_internChromaFormat, m_area );
        bilateralFilter( origBuf, srcFrameInfo, fgaBuf, FGA_FILTER_STRENGTH );
      }

      // The filtered picture gives the flat areas. With the improvements (--fga 2) the grain itself is measured from the
      // temporal residual of the picture and its neighbours, whose motion has just been estimated.
      pic->m_picShared->fgaResidualWeight() = m_encCfg->m_fga >= 2
        ? fgaTemporalResidual( origBuf, pic->poc, picFifo, srcFrameInfo, pic->m_picShared->getFgaResidualBuf() ) : 0;
    }

    if( isFilterThisFrame && ( m_encCfg->hasBlockQpOffsets() || m_encCfg->m_usePerceptQPA || pic->gopEntry->m_isStartOfGop ) )
    {
      const int ctuSize        = m_encCfg->m_bimCtuSize;
      const int widthInCtus    = ( m_area.width  + ctuSize - 1 ) / ctuSize;
      const int heightInCtus   = ( m_area.height + ctuSize - 1 ) / ctuSize;
      const int numCtu         = widthInCtus * heightInCtus;
      const int ctuBlocks      = ctuSize / m_mctfUnitSize;

      std::vector<double> sumError( numCtu * 2, 0 );
      std::vector<uint32_t> sumRMS( numCtu * 2, 0 ); // RMS of motion estimation error
      std::vector<uint16_t> maxRMS( numCtu * 2, 0 ); // maximum block estimation error
      std::vector<double> blkCount( numCtu * 2, 0 );

      int distFactor[2] = { 3,3 };

      for( auto& srcPic : srcFrameInfo )
      {
        if( srcPic.index >= 2 )
        {
          continue;
        }

        int dist = srcPic.index;
        distFactor[dist]--;

        for( int y = 0; y < srcPic.mvs.h(); y++ ) // going over ref pic in block steps
        {
          for( int x = 0; x < srcPic.mvs.w(); x++ )
          {
            const int ctuX    = x / ctuBlocks;
            const int ctuY    = y / ctuBlocks;
            const int ctuId   = ctuY * widthInCtus + ctuX;
            const auto& mvBlk = srcPic.mvs.get( x, y );
            sumError[dist * numCtu + ctuId] += mvBlk.error;
            sumRMS  [dist * numCtu + ctuId] += mvBlk.rmsme;
            maxRMS  [dist * numCtu + ctuId] = std::max( maxRMS[dist * numCtu + ctuId], mvBlk.rmsme );
            blkCount[dist * numCtu + ctuId] += mvBlk.overlap;
          }
        }
      }

      if( distFactor[0] < 3 && distFactor[1] < 3 && ( m_encCfg->m_usePerceptQPA || pic->gopEntry->m_isStartOfGop ) )
      {
        const double bd12bScale = double (m_encCfg->m_internalBitDepth[CH_L] < 12 ? 4 : 1);

        for( int i = 0; i < numCtu; i++ ) // start noise estimation with motion errors
        {
          const Position pos ((i % widthInCtus) * ctuSize, (i / widthInCtus) * ctuSize);
          const CompArea ctuArea  = clipArea (CompArea (COMP_Y, pic->chromaFormat, Area (pos.x, pos.y, ctuSize, ctuSize)), pic->Y());
          const unsigned avgIndex = pic->getOrigBuf (ctuArea).getAvg() >> (m_encCfg->m_internalBitDepth[CH_L] - 3); // one of 8 mean level regions
          double meanInCTU;

          sumRMS[i] = std::min (sumRMS[i], sumRMS[i + numCtu]);
          meanInCTU = bd12bScale * sumRMS[i] / blkCount[i];
          meanRmsAcrossPic += meanInCTU;
          if (meanInCTU < pic->m_picShared->m_minNoiseLevels[avgIndex])
          {
            pic->m_picShared->m_minNoiseLevels[avgIndex] = uint8_t (0.5 + meanInCTU); // scaled to 12 bit, see filterAndCalculateAverageActivity()
          }

          maxRMS[i] = std::min (maxRMS[i], maxRMS[i + numCtu]);
          maxRmsCTU = std::max (maxRmsCTU, maxRMS[i]);
          sumSRmsAcrossPic += (uint64_t) maxRMS[i] * maxRMS[i];
          if (maxRMS[i] > 0)
          {
            nMax++; // count all CTUs with non-zero motion error (excludes e.g. black borders). CTU with the motion error peak is subtracted below
          }
        }
        pic->m_picShared->m_picMotEstError = uint16_t (0.5 + meanRmsAcrossPic / numCtu);

        if( pic->gopEntry->m_isStartOfGop && !pic->useMCTF && m_encCfg->m_vvencMCTF.MCTF > 0 && meanRmsAcrossPic > numCtu * 27.0 )
        {
          // check application (re-enabling) of MCTF filter for key pictures, in case MCTF has been disabled based on SCC detection
          bool allNoiseZero = true;
          for( int i = 0; i < QPA_MAX_NOISE_LEVELS; i++ )
          {
            if( pic->m_picShared->m_minNoiseLevels[i] && pic->m_picShared->m_minNoiseLevels[i] < 255 )
            {
              allNoiseZero = false;
              break;
            }
          }
          int numZeroRMSCtus = 0;
          if( allNoiseZero )
          {
            for( int i = 0; i < numCtu; i++ )
            {
              if( sumRMS[i] == 0 )
              {
                numZeroRMSCtus += 1;
              }
            }
          }
          const bool doFilter = ( numZeroRMSCtus * 100 <= numCtu * 6 );
          if( doFilter && mayFilter )
          {
            fltrBuf.create( m_encCfg->m_internChromaFormat, m_area, 0, MCTF_FRAME_MARGIN );
            bilateralFilter( origBuf, srcFrameInfo, fltrBuf, filterStrength, sigmaSqOfComp );
          }
        }
      }
      if (m_encCfg->m_forceScc <= 0)
      {
        bool forceSCC = false;
        if (pic->gopEntry->m_isStartOfGop)
        {
          forceSCC = true;
          for (int j = 0; j < QPA_MAX_NOISE_LEVELS; j++)
          {
            if (pic->m_picShared->m_minNoiseLevels[j] < 255 && pic->m_picShared->m_minNoiseLevels[j])
            {
              forceSCC = false;
              break;
            }
          }
          if (forceSCC)
          {
            for (int s = 0; s < mvErr.size(); s++)
            {
              if (int(mvErr[s]) == 0)
              {
                forceSCC = false;
                break;
              }
            }
          }
        }
        pic->m_picShared->m_forceSCC = forceSCC;
      }

      // BIM 2 uses these offsets as they are. CU-tree (BIM 1) keeps their picture offset, m_picAuxQpOffset (unless
      // CuTreePicStrength replaces it as well), and replaces the CTU offsets with its own.
      if( !m_encCfg->hasBlockQpOffsets() || !pic->useMCTF )
      {
        CHECKD( !pic->m_picShared->m_ctuBimQpOffset.empty(), "BIM disabled, but offset vector not empty!" );
        return;
      }

      pic->m_picShared->m_ctuBimQpOffset.resize( numCtu, 0 );

      if( distFactor[0] < 3 && distFactor[1] < 3 )
      {
        const double weight = std::min( 1.0, overallStrength );
        const double factor = std::min( 1.0, sqrt((1920.0 * 1080.0) / double (m_encCfg->m_SourceWidth * m_encCfg->m_SourceHeight)) ) * ( ( m_encCfg->m_configuredQP + m_encCfg->m_QPFraction ) / (MAX_QP + 1.0) );
        int sumCtuQpOffsets = 0;

        meanRmsAcrossPic = (!m_encCfg->m_usePerceptQPA || !m_encCfg->m_salienceBasedOpt || maxRmsCTU == 0 || nMax < 2 ? 65535.0 : sqrt (double (sumSRmsAcrossPic - (uint64_t) maxRmsCTU * maxRmsCTU) / (nMax - 1.0)));

        for( int i = 0; i < numCtu; i++ )
        {
          const int avgErrD1 = ( int ) ( ( sumError[i         ] / blkCount[i         ] ) * distFactor[0] );
          const int avgErrD2 = ( int ) ( ( sumError[i + numCtu] / blkCount[i + numCtu] ) * distFactor[1] );
          int weightedErr = std::max( avgErrD1, avgErrD2 ) + abs( avgErrD2 - avgErrD1 ) * 3;
          weightedErr     = ( int ) ( weightedErr * weight + ( 1 - weight ) * m_cuTreeCenter );

          int qpOffset = 0;

          if( weightedErr > m_cuTreeThresh[0] )
          {
            qpOffset = 2;
          }
          else if( weightedErr > m_cuTreeThresh[1] )
          {
            qpOffset = 1;
          }
          else if( weightedErr < m_cuTreeThresh[3] )
          {
            qpOffset = -2;
          }
          else if( weightedErr < m_cuTreeThresh[2] )
          {
            qpOffset = -1;
          }

          if (meanRmsAcrossPic < maxRMS[i] * factor)
          {
            qpOffset += int (6.0 * log (std::max ((ctuSize > 64 ? 0.625 : 0.5) * maxRMS[i] * factor, meanRmsAcrossPic) / (maxRMS[i] * factor)) / (sqrt (weight) * log (2.0)) - 0.5);
          }

          pic->m_picShared->m_ctuBimQpOffset[i] = qpOffset;
          sumCtuQpOffsets += qpOffset;
        }

        pic->m_picShared->m_picAuxQpOffset = ( sumCtuQpOffsets + ( sumCtuQpOffsets < 0 ? -(numCtu >> 1) : numCtu >> 1 ) ) / numCtu; // pic average
        for( int i = 0; i < numCtu; i++ )
        {
          pic->m_picShared->m_ctuBimQpOffset[i] -= pic->m_picShared->m_picAuxQpOffset; // delta-QP relative to above average, see xGetQPForPicture
        }
      }
      else
      {
        std::fill( pic->m_picShared->m_ctuBimQpOffset.begin(), pic->m_picShared->m_ctuBimQpOffset.end(), 0 );
      }
    }
  }
  if( !isFilterThisFrame )
  {
    pic->m_picShared->m_ctuBimQpOffset.resize( 0 );
  }
}

// ====================================================================================================================
// Private member functions
// ====================================================================================================================

void MotionSearch::subsampleLuma(const PelStorage &input, PelStorage &output, const int factor) const
{
  const int newWidth = input.Y().width / factor;
  const int newHeight = input.Y().height / factor;
  output.create(CHROMA_400, Area(0, 0, newWidth, newHeight), 0, m_padding);

  CHECK( factor != 2, "Only 2x2 subsampling is supported" );
  g_pelBufOP.downsample2x2( input.Y().buf, input.Y().stride, output.Y().buf, output.Y().stride, newWidth, newHeight );
  output.extendBorderPel(m_padding, m_padding);
}

// Film grain analysis (--fga 2): a neighbour whose mean RMS motion compensation error is above twice that of the other
// neighbour, plus this many 10-bit sample values, is left out of the temporal residual (a scene cut).
static constexpr double FGA_NEIGHBOUR_RMS_MARGIN = 1.0;

// Mean RMS motion compensation error of the blocks with an estimate, in 10-bit sample values; -1 without any.
static double fgaMeanMotionRms( const Array2D<MotionVector>& mvs )
{
  double sum = 0.0;
  int    num = 0;
  for( int y = 0; y < mvs.h(); y++ )
  {
    for( int x = 0; x < mvs.w(); x++ )
    {
      const MotionVector& mv = mvs.get( x, y );
      if( mv.error < INT_LEAST32_MAX )
      {
        sum += mv.rmsme;
        num++;
      }
    }
  }
  return num ? sum / num : -1.0;
}

// The w x h block of ref at (x, y), in full samples. The input pictures keep MCTF_FRAME_MARGIN samples of replicated
// border, scaled down for chroma to margin; a block that leaves it is copied into tmp with clamped coordinates, which
// gives the same samples as a wider replicated border.
static const Pel* fgaRefBlock( const CPelBuf& ref, int margin, int x, int y, int w, int h, Pel* tmp, ptrdiff_t& stride )
{
  if( x >= -margin && y >= -margin && x + w <= ( int ) ref.width + margin && y + h <= ( int ) ref.height + margin )
  {
    stride = ref.stride;
    return ref.buf + y * ref.stride + x;
  }
  for( int r = 0; r < h; r++ )
  {
    const Pel* src = ref.buf + Clip3( 0, ( int ) ref.height - 1, y + r ) * ref.stride;
    for( int c = 0; c < w; c++ )
    {
      tmp[ r * w + c ] = src[ Clip3( 0, ( int ) ref.width - 1, x + c ) ];
    }
  }
  stride = w;
  return tmp;
}

// The vector of a block for the temporal residual. MCTF refines its vectors on the pictures with their grain, so on
// static content they partly line the neighbour's grain up with this picture's, and the residual reads the grain low
// (5-15 % on Beekeeper and nocturne). A vector that rounds to within one luma sample of zero is taken as zero, for all
// components alike (decided on luma: a halved chroma vector would round differently by its sign). The choice does not
// look at the residual, so it adds no bias of its own. On flat blocks a motion below one sample misaligns nothing that
// matters; where the block has texture the analyzer leaves it out (FGAnalyzer::markMotionFailures). Known limit: a
// slow pan of about one sample per picture is measured with zero vectors.
static MotionVector fgaResidualVector( const MotionVector& mv )
{
  if( std::abs( ( mv.x + 8 ) >> 4 ) <= 1 && std::abs( ( mv.y + 8 ) >> 4 ) <= 1 )
  {
    MotionVector zero = mv;
    zero.x = zero.y = 0;
    return zero;
  }
  return mv;
}

// For grain that is independent from picture to picture, the residual e = 2 O - P - N of a picture O and its motion
// compensated neighbours P and N has six times the grain variance and the spectrum of the grain, whatever the filter
// keeps of it (one neighbour: e = O - P, twice the grain variance). The vectors are the filter's own (hierarchical
// search over a wide range, 1/16 sample), rounded to full samples: interpolating the neighbours would low-pass their
// grain and bias the measured spectrum.
int MCTF::fgaTemporalResidual( const PelStorage& orig, int poc, const std::deque<Picture*>& picFifo,
                               const std::deque<TemporalFilterSourcePicInfo>& srcFrameInfo,
                               PelStorage& residual ) const
{
  // the entries of the neighbours: an entry's buffer wraps the original of its picture
  const TemporalFilterSourcePicInfo* prev = nullptr;
  const TemporalFilterSourcePicInfo* next = nullptr;
  for( const Picture* p : picFifo )
  {
    if( p->poc != poc - 1 && p->poc != poc + 1 )
    {
      continue;
    }
    for( const TemporalFilterSourcePicInfo& src : srcFrameInfo )
    {
      if( src.picBuffer.Y().buf == p->getOrigBuf( COMP_Y ).buf )
      {
        ( p->poc < poc ? prev : next ) = &src;
      }
    }
  }
  if( prev && next )
  {
    const double rmsPrev = fgaMeanMotionRms( prev->mvs );
    const double rmsNext = fgaMeanMotionRms( next->mvs );
    if( rmsPrev > 2.0 * rmsNext + FGA_NEIGHBOUR_RMS_MARGIN && rmsNext >= 0.0 )
    {
      prev = nullptr;
    }
    else if( rmsNext > 2.0 * rmsPrev + FGA_NEIGHBOUR_RMS_MARGIN && rmsPrev >= 0.0 )
    {
      next = nullptr;
    }
  }
  if( !prev && !next )
  {
    return 0;
  }
  // the first neighbour of the residual, and the second one if both are used
  const TemporalFilterSourcePicInfo* first  = prev ? prev : next;
  const TemporalFilterSourcePicInfo* second = prev ? next : nullptr;

  const ChromaFormat chromaFormat = m_encCfg->m_internChromaFormat;
  residual.destroy();
  residual.create( chromaFormat, Area( 0, 0, orig.Y().width, orig.Y().height ) );
  std::vector<Pel> tmpFirst( m_mctfUnitSize * m_mctfUnitSize ), tmpSecond( m_mctfUnitSize * m_mctfUnitSize );
  for( int c = 0; c < getNumberValidComponents( chromaFormat ); c++ )
  {
    const ComponentID compId = ComponentID( c );
    const int csx    = getComponentScaleX( compId, chromaFormat );
    const int csy    = getComponentScaleY( compId, chromaFormat );
    const int bw     = m_mctfUnitSize >> csx;
    const int bh     = m_mctfUnitSize >> csy;
    const int margin = MCTF_FRAME_MARGIN >> std::max( csx, csy );
    const CPelBuf o  = orig.get( compId );
    PelBuf        r  = residual.get( compId );
    for( int by = 0; by < first->mvs.h(); by++ )
    {
      const int y0 = by * bh;
      const int h  = std::min( bh, ( int ) o.height - y0 );
      for( int bx = 0; bx < first->mvs.w(); bx++ )
      {
        const int x0 = bx * bw;
        const int w  = std::min( bw, ( int ) o.width - x0 );
        if( w <= 0 || h <= 0 )
        {
          continue;
        }
        // the vectors in full samples of this component, rounded (1/16 luma samples, ( 1 << csx ) luma samples per sample)
        const MotionVector mvFirst = fgaResidualVector( first->mvs.get( bx, by ) );
        ptrdiff_t strideFirst = 0, strideSecond = 0;
        const Pel* f = fgaRefBlock( first->picBuffer.get( compId ), margin, x0 + ( ( mvFirst.x + ( 8 << csx ) ) >> ( 4 + csx ) ),
                                    y0 + ( ( mvFirst.y + ( 8 << csy ) ) >> ( 4 + csy ) ), w, h, tmpFirst.data(), strideFirst );
        const Pel* s = nullptr;
        if( second )
        {
          const MotionVector mvSecond = fgaResidualVector( second->mvs.get( bx, by ) );
          s = fgaRefBlock( second->picBuffer.get( compId ), margin, x0 + ( ( mvSecond.x + ( 8 << csx ) ) >> ( 4 + csx ) ),
                           y0 + ( ( mvSecond.y + ( 8 << csy ) ) >> ( 4 + csy ) ), w, h, tmpSecond.data(), strideSecond );
        }
        for( int y = 0; y < h; y++ )
        {
          m_fgaKernels.residualRow( o.bufAt( x0, y0 + y ), f + y * strideFirst, s ? s + y * strideSecond : nullptr, w,
                                    r.bufAt( x0, y0 + y ) );
        }
      }
    }
  }
  return second ? 6 : 2;
}

// The interpolation kernels above read up to 2 samples before and 3 samples after a block. The
// bounds below include one more sample on each side.
static constexpr int REF_TAPS_BEFORE = 3;
static constexpr int REF_TAPS_AFTER  = 4;
static constexpr int REF_MAX_BLOCK   = 64;   // largest block width and height the kernels accept

// Copies the w x h reference block at (x, y) with its filter taps into a per-thread buffer, clamping
// the coordinates to the frame, and returns the block's first sample.
static const Pel* copyClampedRefBlock( const CPelBuf& ref, const int x, const int y, const int w, const int h, ptrdiff_t& stride )
{
  CHECK( w > REF_MAX_BLOCK || h > REF_MAX_BLOCK, "MCTF reference block too large" );

  // A thread uses one copied block at a time, so one buffer per thread suffices.
  static thread_local Pel tmp[( REF_MAX_BLOCK + REF_TAPS_BEFORE + REF_TAPS_AFTER ) * ( REF_MAX_BLOCK + REF_TAPS_BEFORE + REF_TAPS_AFTER )];

  const int left  = x - REF_TAPS_BEFORE;
  const int top   = y - REF_TAPS_BEFORE;
  const int cols  = w + REF_TAPS_BEFORE + REF_TAPS_AFTER;
  const int rows  = h + REF_TAPS_BEFORE + REF_TAPS_AFTER;
  const int width = ( int ) ref.width;

  // Columns [inBegin, inEnd) of the copy lie inside the frame; those left of it repeat the first
  // sample of the row and those right of it the last one.
  const int inBegin = Clip3( 0, cols, -left );
  const int inEnd   = Clip3( 0, cols, width - left );

  for( int r = 0; r < rows; r++ )
  {
    const Pel* src = ref.buf + Clip3( 0, ( int ) ref.height - 1, top + r ) * ref.stride;
    Pel*       dst = tmp + r * cols;
    if( inBegin < inEnd )
    {
      std::fill_n( dst, inBegin, src[0] );
      memcpy( dst + inBegin, src + left + inBegin, ( inEnd - inBegin ) * sizeof( Pel ) );
      std::fill_n( dst + inEnd, cols - inEnd, src[width - 1] );
    }
    else
    {
      // The whole row of the copy lies right of the frame (inEnd == 0) or left of it.
      std::fill_n( dst, cols, inEnd == 0 ? src[width - 1] : src[0] );
    }
  }

  stride = cols;
  return tmp + REF_TAPS_BEFORE * cols + REF_TAPS_BEFORE;
}

// Whether the w x h reference block at (x, y) and its filter taps lie inside the reference's border of margin samples.
static inline bool refBlockInBorder( const CPelBuf& ref, const int margin, const int x, const int y, const int w, const int h )
{
  return x - REF_TAPS_BEFORE >= -margin && y - REF_TAPS_BEFORE >= -margin
         && x + w + REF_TAPS_AFTER <= ( int ) ref.width + margin && y + h + REF_TAPS_AFTER <= ( int ) ref.height + margin;
}

// Returns the samples of the w x h reference block at (x, y) and sets stride. The input frames only
// keep MCTF_FRAME_MARGIN samples of replicated border, while the motion search reaches up to about
// 100 samples outside the frame. A block whose filter taps leave the border is copied with clamped
// coordinates, which gives the same samples as a wider replicated border.
static inline const Pel* getRefBlock( const CPelBuf& ref, const int margin, const int x, const int y, const int w, const int h, ptrdiff_t& stride )
{
  if( refBlockInBorder( ref, margin, x, y, w, h ) )
  {
    stride = ref.stride;
    return ref.buf + y * ref.stride + x;
  }
  return copyClampedRefBlock( ref, x, y, w, h, stride );
}

int MotionSearch::motionErrorLuma(const PelStorage &orig,
  const PelStorage &buffer,
  const int refMargin,
  const int x,
  const int y,
  int dx,
  int dy,
  const int bs,
  const int besterror = MAX_INT) const
{
  int fx = dx & 0xf;
  int fy = dy & 0xf;

  int error = 0;// dx * 10 + dy * 10;

  CHECKD( bs & 7, "Blocksize has to be a multiple of 8!" );

  const int w = std::min<int>( bs, orig.Y().width  - x ) & ~7;
  const int h = std::min<int>( bs, orig.Y().height - y ) & ~7;

  CHECK( !w || !h, "Incompatible sizes!" );

  const int  origStride = orig.Y().stride;
  const Pel* org        = orig.Y().buf + x + y * origStride;
  // The motion vector is in 1/16 samples; the reference block starts at its integer part.
  ptrdiff_t  buffStride = 0;
  const Pel* buf        = getRefBlock( buffer.Y(), refMargin, x + ( dx >> 4 ), y + ( dy >> 4 ), w, h, buffStride );

  if( ( fx | fy ) == 0 )
  {
    return m_motionErrorLumaInt8( org, origStride, buf, buffStride, w, h, besterror );
  }
  else if( m_lowResFltSearch )
  {
    const int16_t *xFilter = m_interpolationFilter4[fx];
    const int16_t *yFilter = m_interpolationFilter4[fy];

    return m_motionErrorLumaFrac8[1]( org, origStride, buf, buffStride, w, h, xFilter, yFilter, m_encCfg->m_internalBitDepth[CH_L], besterror );
  }
  else
  {
    const int16_t *xFilter = m_interpolationFilter8[fx];
    const int16_t *yFilter = m_interpolationFilter8[fy];

    return m_motionErrorLumaFrac8[0]( org, origStride, buf, buffStride, w,h, xFilter, yFilter, m_encCfg->m_internalBitDepth[CH_L], besterror );
  }

  return error;
}

// One refinement step of the subpel search: the vectors center + ( x2, y2 ) for x2 and y2 from -range to range in steps
// of step, except the center itself, tested in row order (only a smaller error replaces the best, so the first of equal
// errors wins). Where a column kernel exists, the vectors that share a fractional horizontal position are filtered
// horizontally once and their exact errors are replayed in the same order. That picks the same best vector with the same
// error as testing them one by one, on every SIMD level: every per-vector kernel (C, SSE, AVX2, NEON, SVE) returns the exact
// error when it is below the best error passed in and some value not below it otherwise, so a vector replaces the best
// in exactly the same cases. Every other vector is tested as before, with the early exit against the best error so far.
// The filtered rows of a column are kept in columns, so a later step of the same block that needs rows of the same
// horizontal position (the column of the best vector so far) takes them from there: they depend only on that position
// and the reference rows.
void MotionSearch::testSubpelLattice( const PelStorage& orig, const PelStorage& buffer, const int refMargin, const int x, const int y, const int bs,
                              const MotionVector& center, const int range, const int step, FilteredColumns& columns, MotionVector& best ) const
{
  static constexpr int MAX_VECTORS = 48;   // ( 2 * 12 / 4 + 1 )^2 - 1: the widest lattice (MCTFSpeed 0)
  static constexpr int MAX_COLUMN  = 4;    // vectors per column in the widest 4-tap lattice, y2 in { -6, -2, 2, 6 }

  int  dx[MAX_VECTORS], dy[MAX_VECTORS], error[MAX_VECTORS];
  bool known[MAX_VECTORS];
  int  num = 0;
  for( int y2 = -range; y2 <= range; y2 += step )
  {
    for( int x2 = -range; x2 <= range; x2 += step )
    {
      if( x2 || y2 )
      {
        CHECKD( num == MAX_VECTORS, "Too many subpel vectors" );
        dx[num]    = center.x + x2;
        dy[num]    = center.y + y2;
        known[num] = false;
        num++;
      }
    }
  }

  const int w = std::min<int>( bs, orig.Y().width  - x ) & ~7;
  const int h = std::min<int>( bs, orig.Y().height - y ) & ~7;
  if( m_lowResFltSearch && w >= 16 && ( w & 15 ) == 0 )
  {
    CHECKD( w > FilteredColumns::MAX_WIDTH || h > FilteredColumns::MAX_WIDTH, "The block is larger than MCTFUnitSize allows" );
    for( int i = 0; i < num; i++ )
    {
      if( known[i] || ( dx[i] & 15 ) == 0 )
      {
        continue;   // done, or a full-sample horizontal position: no horizontal pass to share
      }
      int column[MAX_COLUMN], n = 0;
      int top = dy[i] >> 4, bottom = top;
      bool fits = true;
      for( int j = i; j < num; j++ )
      {
        if( dx[j] == dx[i] )
        {
          if( n == MAX_COLUMN )
          {
            fits = false;
            break;
          }
          column[n++] = j;
          top         = std::min( top,    dy[j] >> 4 );
          bottom      = std::max( bottom, dy[j] >> 4 );
        }
      }
      if( !fits || n < 2 || bottom - top > 1 )
      {
        continue;   // tested one by one below
      }

      const int16_t* yFilter[MAX_COLUMN];
      int rowOffset[MAX_COLUMN], columnError[MAX_COLUMN];
      for( int k = 0; k < n; k++ )
      {
        yFilter[k]   = m_interpolationFilter4[dy[column[k]] & 15];
        rowOffset[k] = ( dy[column[k]] >> 4 ) - top;
      }
      // the filtered rows of all vectors of the column: a kept column of this position whose rows include them, else
      // the horizontal pass of h plus the one-row spread of their vertical positions (and the vertical taps), kept in a
      // free slot or, with none left, in the last one
      const Pel* filtered = columns.find( dx[i], top, bottom, w );
      if( !filtered )
      {
        Pel* rows = columns.add( dx[i], top, bottom );
        ptrdiff_t  buffStride = 0;
        const Pel* buf        = getRefBlock( buffer.Y(), refMargin, x + ( dx[i] >> 4 ), y + top, w, h + bottom - top, buffStride );
        m_filterColumn4( buf, buffStride, w, h + 3 + bottom - top, m_interpolationFilter4[dx[i] & 15], m_encCfg->m_internalBitDepth[CH_L], rows );
        filtered = rows;
      }
      m_motionErrorLumaFracColumn( orig.Y().buf + x + y * orig.Y().stride, orig.Y().stride, filtered, w, h, n, yFilter, rowOffset,
                                   m_encCfg->m_internalBitDepth[CH_L], columnError );
      for( int k = 0; k < n; k++ )
      {
        error[column[k]] = columnError[k];
        known[column[k]] = true;
      }
    }
  }

  for( int i = 0; i < num; i++ )
  {
    const int err = known[i] ? error[i] : motionErrorLuma( orig, buffer, refMargin, x, y, dx[i], dy[i], bs, best.error );
    if( err < best.error )
    {
      best.set( dx[i], dy[i], err );
    }
  }
}

// Whether v is a tested vector at ( x, y ). Testing a vector again cannot change the search: its error is not below the
// best error at its first test, and the best error only decreases.
static inline bool isTestedVector( const MotionVector& v, const int x, const int y )
{
  return v.error != INT_LEAST32_MAX && v.x == x && v.y == y;
}

// Whether the integer search of estimateLumaLn tested v: a full-sample vector on its lattice, every step samples from
// center - range to center + range in both directions (positions in full samples).
static inline bool testedByIntegerSearch( const MotionVector& v, const int centerX, const int centerY, const int range, const int step, const int factor )
{
  if( v.x % factor || v.y % factor )
  {
    return false;
  }
  const int ix = v.x / factor - ( centerX - range );
  const int iy = v.y / factor - ( centerY - range );
  return ix >= 0 && ix <= 2 * range && iy >= 0 && iy <= 2 * range && ix % step == 0 && iy % step == 0;
}

namespace
{
// Full-sample vectors of one block, tested four at a time with the four-position kernel where it takes the block, and
// compared in the order they were queued. That gives the same result as testing them one at a time: a partial sum is
// above the best error at the call, later best errors are not larger, so it is above them too; only exact errors can
// win. The queued reference blocks share one stride and must stay valid until flush() tests the last 1-3 of them.
class IntegerVectorQueue
{
public:
  IntegerVectorQueue( const MotionSearch& search, const Pel* org, const ptrdiff_t orgStride, const int w, const int h )
    : m_search( search ), m_org( org ), m_orgStride( orgStride ), m_w( w ), m_h( h )
    , m_enabled( ( w & 15 ) == 0 && w * h <= MotionSearch::MAX_EXACT_INT_AREA )
  {
  }

  bool enabled() const { return m_enabled; }

  bool holds( const int vx, const int vy ) const
  {
    for( int k = 0; k < m_num; k++ )
    {
      if( m_x[k] == vx && m_y[k] == vy )
      {
        return true;
      }
    }
    return false;
  }

  void push( const int vx, const int vy, const Pel* ref, const ptrdiff_t refStride, MotionVector& best )
  {
    CHECKD( !m_enabled || ( m_num && refStride != m_refStride ), "The queue takes no vectors or another stride" );
    m_x[m_num]   = vx;
    m_y[m_num]   = vy;
    m_ref[m_num] = ref;
    m_refStride  = refStride;
    if( ++m_num == 4 )
    {
      int errors[4];
      m_search.m_motionErrorLumaInt4( m_org, m_orgStride, m_ref, m_refStride, m_w, m_h, best.error, errors );
      for( int k = 0; k < 4; k++ )
      {
        if( errors[k] < best.error )
        {
          best.set( m_x[k], m_y[k], errors[k] );
        }
      }
      m_num = 0;
    }
  }

  void flush( MotionVector& best )
  {
    for( int k = 0; k < m_num; k++ )
    {
      const int error = m_search.m_motionErrorLumaInt8( m_org, m_orgStride, m_ref[k], m_refStride, m_w, m_h, best.error );
      if( error < best.error )
      {
        best.set( m_x[k], m_y[k], error );
      }
    }
    m_num = 0;
  }

private:
  const MotionSearch& m_search;
  const Pel*      m_org;
  const ptrdiff_t m_orgStride;
  const int       m_w;
  const int       m_h;
  const bool      m_enabled;
  int             m_x[4];
  int             m_y[4];
  const Pel*      m_ref[4];
  ptrdiff_t       m_refStride = 0;
  int             m_num       = 0;
};
} // namespace

// The integer search: the full-sample vectors ( centerX + x2, centerY + y2 ) for x2 and y2 from -range to range in
// steps of step, in row order, except the vector tested (tested already). All of them read inside one window around
// the block, so the window is checked against the reference's border, and copied with clamped coordinates where it
// leaves the border, once per block instead of once per vector. The samples are the same either way: the border
// replicates the picture's edge samples, as the clamped copy does.
void MotionSearch::testIntegerLattice( const PelStorage& orig, const PelStorage& buffer, const int refMargin, const int x, const int y, const int bs,
                               const int centerX, const int centerY, const int range, const int step, const MotionVector& tested, MotionVector& best ) const
{
  const int w = std::min<int>( bs, orig.Y().width  - x ) & ~7;
  const int h = std::min<int>( bs, orig.Y().height - y ) & ~7;
  CHECK( !w || !h, "Incompatible sizes!" );

  const int  origStride = orig.Y().stride;
  const Pel* org        = orig.Y().buf + x + y * origStride;
  const int  windowW    = w + 2 * range;
  const int  windowH    = h + 2 * range;
  const bool oneWindow  = windowW <= REF_MAX_BLOCK && windowH <= REF_MAX_BLOCK;   // the size a clamped copy can hold
  const Pel* window     = nullptr;   // fetched at the first vector to test
  ptrdiff_t  windowStride = 0;

  IntegerVectorQueue queue( *this, org, origStride, w, h );
  const bool         queueVectors = oneWindow && queue.enabled();

  for( int y2 = -range; y2 <= range; y2 += step )
  {
    for( int x2 = -range; x2 <= range; x2 += step )
    {
      const int vx = ( centerX + x2 ) * m_motionVectorFactor;
      const int vy = ( centerY + y2 ) * m_motionVectorFactor;
      if( isTestedVector( tested, vx, vy ) )
      {
        continue;
      }
      int error;
      if( oneWindow )
      {
        if( !window )
        {
          window = getRefBlock( buffer.Y(), refMargin, x + centerX - range, y + centerY - range, windowW, windowH, windowStride );
        }
        if( queueVectors )
        {
          queue.push( vx, vy, window + ( y2 + range ) * windowStride + x2 + range, windowStride, best );
          continue;
        }
        error = m_motionErrorLumaInt8( org, origStride, window + ( y2 + range ) * windowStride + x2 + range, windowStride, w, h, best.error );
      }
      else
      {
        error = motionErrorLuma( orig, buffer, refMargin, x, y, vx, vy, bs, best.error );
      }
      if( error < best.error )
      {
        best.set( vx, vy, error );
      }
    }
  }
  queue.flush( best );
}

bool MotionSearch::estimateLumaLn( std::atomic_int& blockX_, std::atomic_int* prevLineX, Array2D<MotionVector> &mvs, const PelStorage &orig, const PelStorage &buffer, const int refMargin, const int blockSize,
  const Array2D<MotionVector> *previous, const int factor, const bool doubleRes, int blockY, int bitDepth ) const
{
  PROFILER_SCOPE_AND_STAGE( 1, _TPROF, P_MCTF_SEARCH );

  const int stepSize = blockSize;
  const int origWidth  = orig.Y().width;

  for( int blockX = blockX_.load(); blockX + 8 <= origWidth; blockX += stepSize, blockX_.store( blockX) )
  {
    if( prevLineX && blockX >= prevLineX->load() ) return false;

    int range = doubleRes ? 0 : ( m_searchPttrn == 2 ? 3 : 5 );
    const int stepSize = blockSize;

    MotionVector best;

    if (previous == NULL)
    {
      range = 8;
    }
    else
    {
      // The start vectors: the previous level's vectors around the block, then the zero vector. The full-sample ones
      // whose reference block lies inside the border are tested four at a time in the same order (the queue's rule); any
      // other vector first tests the queued ones. A vector that is the best one or queued is a repeat: testing it again
      // cannot change the search.
      const int          w = std::min<int>( blockSize, origWidth - blockX ) & ~7;
      const int          h = std::min<int>( blockSize, orig.Y().height - blockY ) & ~7;
      const CPelBuf      ref = buffer.Y();
      IntegerVectorQueue queue( *this, orig.Y().bufAt( blockX, blockY ), orig.Y().stride, w, h );
      auto testStartVector = [&]( const int vx, const int vy )
      {
        if( isTestedVector( best, vx, vy ) || queue.holds( vx, vy ) )
        {
          return;
        }
        const int rx = blockX + ( vx >> 4 );
        const int ry = blockY + ( vy >> 4 );
        if( queue.enabled() && ( ( vx | vy ) & 15 ) == 0 && refBlockInBorder( ref, refMargin, rx, ry, w, h ) )
        {
          queue.push( vx, vy, ref.bufAt( rx, ry ), ref.stride, best );
          return;
        }
        queue.flush( best );
        const int error = motionErrorLuma( orig, buffer, refMargin, blockX, blockY, vx, vy, blockSize, best.error );
        if( error < best.error )
        {
          best.set( vx, vy, error );
        }
      };

      for( int py = -1; py <= 1; py++ )
      {
        int testy = blockY / (2 * blockSize) + py;
        if( (testy >= 0) && (testy < previous->h()) )
        {
          for (int px = -1; px <= 1; px++)
          {
            int testx = blockX / (2 * blockSize) + px;
            if ((testx >= 0) && (testx < previous->w()) )
            {
              const MotionVector& old = previous->get(testx, testy);
              testStartVector( old.x * factor, old.y * factor );
            }
          }
        }
      }
      testStartVector( 0, 0 );
      queue.flush( best );
    }
    MotionVector prevBest = best;
    const int d = previous == NULL && m_searchPttrn == 2 ? 2 : 1;
    // the integer search around the best start vector (tested already, except without a previous level)
    const int centerX = prevBest.x / m_motionVectorFactor;
    const int centerY = prevBest.y / m_motionVectorFactor;
    testIntegerLattice( orig, buffer, refMargin, blockX, blockY, blockSize, centerX, centerY, range, d, prevBest, best );
    if (doubleRes)
    { // merge into one loop, probably with precision array (here [12, 3] or maybe [4, 1]) with setable number of iterations
      PROFILER_SCOPE_AND_STAGE( 1, _TPROF, P_MCTF_SEARCH_SUBPEL );
      FilteredColumns columns;   // the block's horizontally filtered columns, shared by the three iterations

      // first iteration, 49 - 1 or 16 checks or 9 - 1 checks
      prevBest = best;
      testSubpelLattice( orig, buffer, refMargin, blockX, blockY, blockSize, prevBest, m_searchPttrn ? 6 : 12, m_searchPttrn == 2 ? 6 : 4, columns, best );

      // second iteration, 9 - 1 checks
      prevBest = best;
      testSubpelLattice( orig, buffer, refMargin, blockX, blockY, blockSize, prevBest, 2, 2, columns, best );

      // third iteration, 9 - 1 checks
      prevBest = best;
      testSubpelLattice( orig, buffer, refMargin, blockX, blockY, blockSize, prevBest, 1, 1, columns, best );
    } 
    if( blockY > 0 )
    {
      MotionVector aboveMV = mvs.get( blockX / stepSize, ( blockY - stepSize ) / stepSize );
      if( !isTestedVector( best, aboveMV.x, aboveMV.y ) && !testedByIntegerSearch( aboveMV, centerX, centerY, range, d, m_motionVectorFactor ) )
      {
        int error = motionErrorLuma( orig, buffer, refMargin, blockX, blockY, aboveMV.x, aboveMV.y, blockSize, best.error );
        if( error < best.error )
        {
          best.set( aboveMV.x, aboveMV.y, error );
        }
      }
    }
    if( blockX > 0 )
    {
      MotionVector leftMV = mvs.get( ( blockX - stepSize ) / stepSize, blockY / stepSize );
      if( !isTestedVector( best, leftMV.x, leftMV.y ) && !testedByIntegerSearch( leftMV, centerX, centerY, range, d, m_motionVectorFactor ) )
      {
        int error = motionErrorLuma( orig, buffer, refMargin, blockX, blockY, leftMV.x, leftMV.y, blockSize, best.error );
        if( error < best.error )
        {
          best.set( leftMV.x, leftMV.y, error );
        }
      }
    }

    if( doubleRes )
    {
      const int w = std::min<int>( blockSize, orig.Y().width  - blockX ) & ~7;
      const int h = std::min<int>( blockSize, orig.Y().height - blockY ) & ~7;

      CHECKD(bitDepth>10, "unsupported internal bit depth (also in calcVar)" );
      const double bdScale = double(1<<(2*(10-bitDepth)));
      const double dvar = m_calcVar( orig.Y().bufAt( blockX, blockY ), orig.Y().stride, w, h ) * bdScale;
      const double mse  = best.error * bdScale / double( w * h );

      best.error   = ( int ) ( 20 * ( ( best.error*bdScale + 5.0 ) / ( dvar + 5.0 ) ) + mse / 50.0 );
      best.rmsme   = uint16_t( 0.5 + sqrt( mse ) );
      best.overlap = ( ( double ) w * h ) / ( m_mctfUnitSize * m_mctfUnitSize );
    }

    mvs.get(blockX / stepSize, blockY / stepSize) = best;
  }

  return true;
}

void MotionSearch::motionEstimationLuma(Array2D<MotionVector> &mvs, const PelStorage &orig, const PelStorage &buffer, const int refMargin, const int blockSize, const Array2D<MotionVector> *previous, const int factor, const bool doubleRes) const
{
  motionEstimationLumaJobs( { MotionSearchJob{ &mvs, &orig, &buffer, refMargin, blockSize, previous, factor, doubleRes } } );
}

void MotionSearch::motionEstimationLumaJobs( const std::vector<MotionSearchJob>& jobs ) const
{
  const int bitDepth = m_encCfg->m_internalBitDepth[CH_L];

  if( m_threadPool )
  {
    struct EstParams
    {
      std::atomic_int blockX;
      std::atomic_int* prevLineX;
      Array2D<MotionVector> *mvs;
      const PelStorage* orig; 
      const PelStorage* buffer; 
      int   refMargin;
      const Array2D<MotionVector> *previous; 
      int   blockSize; 
      int   factor; 
      bool  doubleRes;
      int   blockY;
      int   bitDepth;
      const MotionSearch* search;
    };

    size_t numRows = 0;
    for( const MotionSearchJob& job : jobs )
    {
      numRows += job.orig->Y().height / job.blockSize + 1;
    }
    std::vector<EstParams> EstParamsArray( numRows );

    static auto task = []( int, void* task_param )
    {
      ITT_TASKSTART( itt_domain_MCTF_est, itt_handle_est );

      EstParams* params = static_cast<EstParams*>( task_param );
      bool ret = params->search->estimateLumaLn( params->blockX, params->prevLineX, *params->mvs, *params->orig, *params->buffer, params->refMargin, params->blockSize, params->previous, params->factor, params->doubleRes, params->blockY, params->bitDepth );

      ITT_TASKEND( itt_domain_MCTF_est, itt_handle_est );
      return ret;
    };
    // Ready only when the line can make progress: it is the first line, it has no block left (the task then finishes
    // at once; a level narrower than 8 samples has none, and the line above never moves), or the line above is ahead of
    // it (the test estimateLumaLn makes first). A blocked line then costs a few compares in the pool's scan, instead of
    // a task run that returns at once and the wake-up of the idle thread after it.
    static auto ready = []( int, void* task_param )
    {
      const EstParams* params = static_cast<const EstParams*>( task_param );
      const int blockX = params->blockX.load();
      return !params->prevLineX || blockX + 8 > int( params->orig->Y().width ) || blockX < params->prevLineX->load();
    };

    WaitCounter taskCounter;

    int n = 0;
    for( const MotionSearchJob& job : jobs )
    {
      const int origHeight = job.orig->Y().height;
      const int firstRow   = n;   // each job's rows wait only on the row above in the same job
      for( int blockY = 0; blockY + 8 <= origHeight; blockY += job.blockSize, n++ )
      {
        EstParams& cEstParams = EstParamsArray[n];
        cEstParams.blockX = 0;
        cEstParams.prevLineX = n == firstRow ? nullptr : &EstParamsArray[n-1].blockX;
        cEstParams.mvs = job.mvs;
        cEstParams.orig = job.orig;
        cEstParams.buffer = job.buffer;
        cEstParams.refMargin = job.refMargin;
        cEstParams.previous = job.previous;
        cEstParams.blockSize = job.blockSize;
        cEstParams.factor = job.factor;
        cEstParams.doubleRes = job.doubleRes;
        cEstParams.search = this;
        cEstParams.blockY = blockY;
        cEstParams.bitDepth = bitDepth;

        m_threadPool->addBarrierTask( task, &cEstParams, &taskCounter, nullptr, {}, ready );
      }
    }
    pollBeforeWait();
    taskCounter.wait();
  }
  else
  {
    for( const MotionSearchJob& job : jobs )
    {
      const PelStorage& orig = *job.orig;
      for( int blockY = 0; blockY + 8 <= orig.Y().height; blockY += job.blockSize )
      {
        std::atomic_int blockX( 0 ), prevBlockX( orig.Y().width + job.blockSize );
        estimateLumaLn( blockX, blockY ? &prevBlockX : nullptr, *job.mvs, orig, *job.buffer, job.refMargin, job.blockSize, job.previous, job.factor, job.doubleRes, blockY, bitDepth );
      }
    }
  }
}

void MCTF::xFinalizeBlkLine( const PelStorage &orgPic, std::deque<TemporalFilterSourcePicInfo> &srcFrameInfo, PelStorage &newOrgPic, int yStart, const double sigmaSqCh[MAX_NUM_CH], double overallStrength, const double* sigmaSqOfComp ) const
{
  PROFILER_SCOPE_AND_STAGE( 1, _TPROF, P_MCTF_APPLY );

  const int numRefs = int(srcFrameInfo.size());

  int refStrengthRow = m_encCfg->m_picReordering ? 0 : 1;

  // max 64*64*8*2 = 2^(6+6+3+1)=2^16=64kbps, usually 16*16*8*2=2^(4+4+3+1)=4kbps, and allow for overread of one line
  Pel* dstBufs = ( Pel* ) alloca( sizeof( Pel ) * ( numRefs * m_mctfUnitSize * m_mctfUnitSize + m_mctfUnitSize ) );

  for( int c = 0; c < getNumberValidComponents( m_encCfg->m_internChromaFormat ); c++ )
  {
    const ComponentID compID = ( ComponentID ) c;
    const int height    = orgPic.bufs[c].height;
    const int width     = orgPic.bufs[c].width;

    const double sigmaSq = sigmaSqOfComp ? sigmaSqOfComp[compID] : sigmaSqCh[ toChannelType( compID) ];
    const double weightScaling = overallStrength * ( isChroma( compID ) ? m_chromaFactor : 0.4 );
    const ClpRng clpRng{ m_encCfg->m_internalBitDepth[toChannelType( compID )] };

    const int blkSizeY = m_mctfUnitSize >> getComponentScaleY( compID, m_encCfg->m_internChromaFormat );
    const int blkSizeX = m_mctfUnitSize >> getComponentScaleX( compID, m_encCfg->m_internChromaFormat );
    const int yOut     = yStart         >> getComponentScaleY( compID, m_encCfg->m_internChromaFormat );
    // The chroma border is scaled like the chroma planes; take the narrower direction.
    const int refMargin = MCTF_FRAME_MARGIN >> std::max( getComponentScaleX( compID, m_encCfg->m_internChromaFormat ), getComponentScaleY( compID, m_encCfg->m_internChromaFormat ) );

    for( int by = yOut, yBlkAddr = yStart / m_mctfUnitSize; by < std::min( yOut + blkSizeY, height ); by += blkSizeY, yBlkAddr++ )
    {
      const int h = std::min( blkSizeY, height - by );

      for( int bx = 0, xBlkAddr = 0; bx < width; bx += blkSizeX, xBlkAddr++ )
      {
        const int w = std::min( blkSizeX, width - bx );

        const int csx = getComponentScaleX( compID, m_encCfg->m_internChromaFormat );
        const int csy = getComponentScaleY( compID, m_encCfg->m_internChromaFormat );

        const Pel* correctedPics[2 * VVENC_MCTF_RANGE] = { nullptr, };
              Pel* currDst = dstBufs;
        int verror     [2 * VVENC_MCTF_RANGE] = { 0,   };
        double refStr  [2 * VVENC_MCTF_RANGE] = { 0.0, };

        for( int i = 0; i < numRefs; i++, currDst += w * h )
        {
                Pel* dst      = currDst;
          const int dstStride = w;
          correctedPics[i]    = dst;

          const MotionVector& mv = srcFrameInfo[i].mvs.get( xBlkAddr, yBlkAddr);
          const int dx   = mv.x >> csx;
          const int dy   = mv.y >> csy;
          const int xInt = mv.x >> ( 4 + csx );
          const int yInt = mv.y >> ( 4 + csy );

          ptrdiff_t  srcStride = 0;
          const Pel* src       = getRefBlock( srcFrameInfo[i].picBuffer.bufs[compID], refMargin, bx + xInt, by + yInt, w, h, srcStride );

          if( m_lowResFltApply ) // || isChroma( compID )
          {
            const int16_t* xFilter = m_interpolationFilter4[dx & 0xf];
            const int16_t* yFilter = m_interpolationFilter4[dy & 0xf]; // will add 6 bit.

            m_applyFrac[toChannelType( compID )][1]( src, srcStride, dst, dstStride, w, h, xFilter, yFilter, m_encCfg->m_internalBitDepth[toChannelType( compID )] );
          }
          else
          {
            const int16_t* xFilter = m_interpolationFilter8[dx & 0xf];
            const int16_t* yFilter = m_interpolationFilter8[dy & 0xf]; // will add 6 bit.

            m_applyFrac[toChannelType( compID )][0]( src, srcStride, dst, dstStride, w, h, xFilter, yFilter, m_encCfg->m_internalBitDepth[toChannelType( compID )] );
          }

          if( mv.rmsme > 0 && m_encCfg->m_configuredQP <= 32 && w == h && w <= 32 ) // "deblocking"
          {
            m_applyPlanarCorrection( orgPic.bufs[c].bufAt( bx, by ), orgPic.bufs[c].stride, dst, dstStride, w, h, clpRng, mv.rmsme );
          }

          verror[i] = mv.error;
          refStr[i] = m_refStrengths[refStrengthRow][srcFrameInfo[i].index];
        }

        m_applyBlock( orgPic.bufs[c], newOrgPic.bufs[c], CompArea( compID, orgPic.chromaFormat, Area( bx, by, w, h ) ), clpRng, correctedPics, numRefs, verror, refStr, weightScaling, sigmaSq );
      }
    }
  }
}

// Essential's noise estimate of every plane of the unfiltered picture (temporal_filtering.c 3558-3587, 3591-3621) and
// its noisy gate (pd_process.c 3864): luma at least NOISY_LEVEL_FP16
void MCTF::estimateNoise( Picture& pic )
{
  const PelStorage& orig = pic.getOrigBuffer();
  std::fill( m_noiseFp16, m_noiseFp16 + MAX_NUM_COMP, 0 );
  for( int c = 0; c < getNumberValidComponents( m_encCfg->m_internChromaFormat ); c++ )
  {
    const ComponentID compID = ComponentID( c );
    const CPelBuf     plane  = orig.get( compID );
    m_noiseFp16[c] = noiseLevelFp16( plane.buf, plane.stride, plane.width, plane.height, m_encCfg->m_internalBitDepth[ toChannelType( compID ) ] );
  }
  m_noisyGate = m_noiseFp16[ COMP_Y ] >= NOISY_LEVEL_FP16;
}

// MCTF's sigma squared per component from Essential's decay of its filter weights at --tf-strength
// (temporal_filtering.c 2691-2773): decay control 3 (4 from a noise estimate of 3 on) for luma and 6 for chroma, 1 for
// all on a noisy picture whose 64x64 blocks' mean variance is below 1000 (film's filtered-picture set, 2697-2702)
void MCTF::tuneSigmaSq( Picture& pic, double sigmaSqOfComp[ MAX_NUM_COMP ] ) const
{
  const GOPEntry& gopEntry = *pic.gopEntry;
  int decayControl[ MAX_NUM_COMP ] = { tfDecayControl( m_noiseFp16[ COMP_Y ] ), 6, 6 };
  if( m_encCfg->m_psyTune.tfVq && m_noisyGate )
  {
    const CPelBuf luma = pic.getOrigBuffer().get( COMP_Y );
    if( picAvgVariance( luma.buf, luma.stride, luma.width, luma.height, m_encCfg->m_internalBitDepth[ CH_L ] ) < VQ_PIC_AVG_VARIANCE )
    {
      std::fill( decayControl, decayControl + MAX_NUM_COMP, 1 );
    }
  }

  const int qIndex = tfQIndex( m_tfLeafQp, gopEntry.m_sliceType == 'I', gopEntry.m_temporalId, m_encCfg->m_maxTLayer );
  for( int c = 0; c < MAX_NUM_COMP; c++ )
  {
    const double decay = tfDecay( decayControl[c], m_noiseFp16[c], qIndex, m_encCfg->m_psyTune.tfStrength );
    sigmaSqOfComp[c]   = tfSigmaSq( decay, m_encCfg->m_internalBitDepth[ toChannelType( ComponentID( c ) ) ] );
  }
}

void MCTF::bilateralFilter(const PelStorage& orgPic, std::deque<TemporalFilterSourcePicInfo>& srcFrameInfo, PelStorage& newOrgPic, double overallStrength, const double* sigmaSqOfComp) const
{
  const double qp          = m_encCfg->m_configuredQP + m_encCfg->m_QPFraction;
  const double lumaSigmaSq = m_sigmaMultiplier * ( 128.0 + 3.0 / 256.0 * qp * qp * qp );
  const double chromaSigmaSq = 30 * 30;

  double sigmaSqCh[MAX_NUM_CH];
  for(int c=0; c< getNumberValidChannels(m_encCfg->m_internChromaFormat); c++)
  {
    const ChannelType ch=(ChannelType)c;
    const Pel maxSampleValue = (1<<m_encCfg->m_internalBitDepth[ch])-1;
    const double bitDepthDiffWeighting=1024.0 / (maxSampleValue+1);
    sigmaSqCh[ch] = ( isChroma( ch ) ? chromaSigmaSq : lumaSigmaSq ) / ( bitDepthDiffWeighting * bitDepthDiffWeighting );
  }

  if( m_threadPool )
  {
    struct FltParams
    {
      const PelStorage *orgPic; 
      std::deque<TemporalFilterSourcePicInfo> *srcFrameInfo; 
      PelStorage *newOrgPic;
      const double *sigmaSqCh;
      double overallStrength;
      const double *sigmaSqOfComp;
      const MCTF* mctf;
      int yStart; 
    };

    std::vector<FltParams> FltParamsArray( orgPic.Y().height / m_mctfUnitSize + 1 );

    WaitCounter taskCounter;
    for( int n = 0, yStart = 0; yStart < orgPic.Y().height; yStart += m_mctfUnitSize, n++ )
    {
      static auto task = []( int, void* task_param )
      {
        ITT_TASKSTART( itt_domain_MCTF_flt, itt_handle_flt );

        FltParams* params = static_cast<FltParams*>( task_param );
        params->mctf->xFinalizeBlkLine( *params->orgPic, *params->srcFrameInfo, *params->newOrgPic, params->yStart, params->sigmaSqCh, params->overallStrength, params->sigmaSqOfComp );

        ITT_TASKEND( itt_domain_MCTF_flt, itt_handle_flt );
        return true;
      };

      FltParams& cFltParams      = FltParamsArray[n];
      cFltParams.orgPic          = &orgPic;
      cFltParams.srcFrameInfo    = &srcFrameInfo;
      cFltParams.newOrgPic       = &newOrgPic;
      cFltParams.sigmaSqCh       = sigmaSqCh;
      cFltParams.overallStrength = overallStrength;
      cFltParams.sigmaSqOfComp   = sigmaSqOfComp;
      cFltParams.mctf            = this;
      cFltParams.yStart          = yStart;

      m_threadPool->addBarrierTask( task, &cFltParams, &taskCounter );
    }
    pollStartStage();
    taskCounter.wait();
  }
  else
  {
    for (int yStart = 0; yStart < orgPic.Y().height; yStart += m_mctfUnitSize )
    {
      xFinalizeBlkLine( orgPic, srcFrameInfo, newOrgPic, yStart, sigmaSqCh, overallStrength, sigmaSqOfComp );
    }
  }
}

} // namespace vvenc

//! \}
