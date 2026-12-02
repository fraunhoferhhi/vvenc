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
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.


------------------------------------------------------------------------------------------- */
/** \file     PsyTune.cpp
    \brief    the psychovisual tunes (--tune grain, --tune film): the configuration and the rules several files share
*/

// Portions of this file are ported from SVT-AV1-HDR (https://github.com/juliobbv-p/SVT-AV1-HDR, as carried in
// https://github.com/Uranite/svt-av1-tritium at 6ae295f8) and SVT-AV1-Essential
// (https://github.com/nekotrix/SVT-AV1-Essential at 9f7ebdc); the comments name the source file and lines of each
// part. The notices of those files:
//   inv_transforms.c: Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   rc_aq.c: Copyright(c) 2026 Meta Platforms, Inc. and affiliates.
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
//   pic_analysis_process.c: Copyright(c) 2019 Intel Corporation
// subject to the terms of the BSD 3-Clause Clear License (https://www.aomedia.org/license; the conditions and
// disclaimer of this file's licence above) and the Alliance for Open Media Patent License 1.0
// (https://www.aomedia.org/license/patent-license).

#include "PsyTune.h"
#include "Unit.h"   // g_pelBufOP (Buffer.h)

#include <algorithm>

namespace vvenc {

// ---------------------------------------------------------------------------------------------------------------------
// the configuration
// ---------------------------------------------------------------------------------------------------------------------

PsyTuneCfg PsyTuneCfg::fromConfig( const vvenc_config& cfg )
{
  const bool grain = cfg.m_tune == VVENC_TUNE_GRAIN;
  const bool film  = cfg.m_tune == VVENC_TUNE_FILM;
  PsyTuneCfg psyTune;
  psyTune.acBias          = cfg.m_acBiasVal / 16.0;
  psyTune.acBiasFast      = grain ? 1 : film ? 2 : 0;   // complex_hvs 1 (Tritium enc_handle.c 5402; Essential's first stage)
  psyTune.txBias          = cfg.m_txBias;
  psyTune.sharpTx         = cfg.m_sharpTx != 0;
  psyTune.lightChromaRdoq = cfg.m_tune != VVENC_TUNE_NONE;   // light_rdoq 1 (Tritium enc_settings.c 1449; always on in Essential)
  psyTune.iDeblock        = grain;                           // key-picture loop-filter sharpness (deblocking_filter.c 1480-1482)
  psyTune.altDlf          = film;                            // alt_dlf 1 (Essential enc_handle.c 5229)
  psyTune.qpCompress      = cfg.m_qpScaleCompressStrengthVal / 16.0;
  psyTune.varBoost        = cfg.m_varianceBoostStrength;
  psyTune.varBoostCurve   = cfg.m_varianceBoostCurve;
  psyTune.varBoostOctile  = cfg.m_varianceOctile;
  psyTune.qmLumaMin       = cfg.m_qmMin;
  psyTune.qmLumaMax       = cfg.m_qmMax;
  psyTune.qmChromaMin     = cfg.m_chromaQmMin;
  psyTune.qmChromaMax     = cfg.m_chromaQmMax;
  psyTune.qm              = psyTune.qmLumaMin < NUM_AV1_QM_LEVELS - 1 || psyTune.qmChromaMin < NUM_AV1_QM_LEVELS - 1;
  psyTune.qmRecentre      = !film;                           // rc_aq.c 303-309 in Tritium; Essential keeps base_q_idx
  psyTune.noiseNorm       = cfg.m_noiseNormStrength;
  psyTune.sharpness       = cfg.m_sharpness;
  psyTune.tpl             = cfg.m_tune != VVENC_TUNE_NONE;   // aq_mode 2
  psyTune.lumaBias        = cfg.m_luminanceQpBias;
  // tune 0 + noise_adaptive_filtering 4 of the film tune: unipred_bias, ifs, restoration off on noisy pictures; the VQ
  // picture set and decay of its temporal filter (Essential enc_handle.c 3444-3496)
  psyTune.noise           = film;
  psyTune.uniPred         = film;
  psyTune.ifs             = film;
  psyTune.noisyAlfOff     = film;
  psyTune.tfStrength      = cfg.m_tfStrength;
  psyTune.tfVq            = film;
  return psyTune;
}

// ---------------------------------------------------------------------------------------------------------------------
// AV1's quantizer scale: several of the forks' rules are written in AV1 quantizer indices
// ---------------------------------------------------------------------------------------------------------------------

// AV1's 8-bit AC quantizer table (AV1 specification, Ac_Qlookup[0]; SVT-AV1-HDR inv_transforms.c 3364). An
// entry is 8 times the quantizer step in 8-bit sample units of an orthonormal transform: index 255 (1828 / 8 =
// 228.5) is the step of VVC QP 51.
const int16_t g_av1AcQuant[AV1_NUM_QINDEX] = {
  4,    8,    9,    10,   11,   12,   13,   14,   15,   16,   17,   18,   19,   20,   21,   22,   23,   24,   25,
  26,   27,   28,   29,   30,   31,   32,   33,   34,   35,   36,   37,   38,   39,   40,   41,   42,   43,   44,
  45,   46,   47,   48,   49,   50,   51,   52,   53,   54,   55,   56,   57,   58,   59,   60,   61,   62,   63,
  64,   65,   66,   67,   68,   69,   70,   71,   72,   73,   74,   75,   76,   77,   78,   79,   80,   81,   82,
  83,   84,   85,   86,   87,   88,   89,   90,   91,   92,   93,   94,   95,   96,   97,   98,   99,   100,  101,
  102,  104,  106,  108,  110,  112,  114,  116,  118,  120,  122,  124,  126,  128,  130,  132,  134,  136,  138,
  140,  142,  144,  146,  148,  150,  152,  155,  158,  161,  164,  167,  170,  173,  176,  179,  182,  185,  188,
  191,  194,  197,  200,  203,  207,  211,  215,  219,  223,  227,  231,  235,  239,  243,  247,  251,  255,  260,
  265,  270,  275,  280,  285,  290,  295,  300,  305,  311,  317,  323,  329,  335,  341,  347,  353,  359,  366,
  373,  380,  387,  394,  401,  408,  416,  424,  432,  440,  448,  456,  465,  474,  483,  492,  501,  510,  520,
  530,  540,  550,  560,  571,  582,  593,  604,  615,  627,  639,  651,  663,  676,  689,  702,  715,  729,  743,
  757,  771,  786,  801,  816,  832,  848,  864,  881,  898,  915,  933,  951,  969,  988,  1007, 1026, 1046, 1066,
  1087, 1108, 1129, 1151, 1173, 1196, 1219, 1243, 1267, 1292, 1317, 1343, 1369, 1396, 1423, 1451, 1479, 1508, 1537,
  1567, 1597, 1628, 1660, 1692, 1725, 1759, 1793, 1828,
};

// The AV1 quantizer index whose AC quantizer is nearest (in ratio) 8 times the quantizer step of a VVC QP, 2^( ( QP - 4
// ) / 6 ): index 0 up to QP 0, 255 from QP 51 on (the step of QP 51 is index 255's), one entry per QP in between.
static const uint8_t AV1_QINDEX_OF_VVC_QP[52] = {
  0,   1,   1,   1,   1,   2,   3,   4,   6,   7,   9,   11,  13,  16,  18,  22,
  25,  29,  33,  38,  44,  50,  57,  65,  74,  84,  95,  101, 108, 116, 123, 130,
  137, 143, 150, 156, 163, 169, 176, 182, 188, 194, 201, 207, 213, 219, 225, 231,
  237, 243, 249, 255,
};

int av1QIndexOfVvcQp( int qp )
{
  return AV1_QINDEX_OF_VVC_QP[std::min( 51, std::max( 0, qp ) )];
}

// svt_av1_compute_qdelta_fp (rc_aq.c 40-61)
int av1QIndexDelta( int startQuant, double targetQuant )
{
  const auto firstIndexReaching = []( double quant )
  {
    int index = 0;   // the forks' search stops one index short of the last
    while( index < AV1_NUM_QINDEX - 2 && g_av1AcQuant[index] < quant )
    {
      index++;
    }
    return index;
  };
  return firstIndexReaching( targetQuant ) - firstIndexReaching( startQuant );
}

// ---------------------------------------------------------------------------------------------------------------------
// The 64x64 block statistics of the variance boost (rc_aq.c 82-217) and of the temporal filter's flat-picture rule
// (pic_analysis_process.c 602-620); the 8x8 variances as in pic_analysis_process.c 337-440
// ---------------------------------------------------------------------------------------------------------------------

// the sums of an 8x8 block at ( x, y ) reaching past the picture's right or bottom edge, which repeat its last column
// and row
static void clampedBlockSums( const int16_t* luma, ptrdiff_t stride, int width, int height, int x, int y, int shiftTo8Bit, int& sum, int& sumSquares )
{
  sum = sumSquares = 0;
  for( int dy = 0; dy < VAR_BOOST_SUBBLOCK; dy++ )
  {
    const int16_t* row = luma + std::min( y + dy, height - 1 ) * stride;
    for( int dx = 0; dx < VAR_BOOST_SUBBLOCK; dx++ )
    {
      const int sample = row[std::min( x + dx, width - 1 )] >> shiftTo8Bit;
      sum        += sample;
      sumSquares += sample * sample;
    }
  }
}

void measureVarBoostUnit( const int16_t* luma, ptrdiff_t stride, int width, int height, int unitX, int unitY, int bitDepth,
                          VarBoostUnitStats& stats )
{
  const int    shiftTo8Bit     = bitDepth - 8;
  const double samplesPerBlock = VAR_BOOST_SUBBLOCK * VAR_BOOST_SUBBLOCK;
  const int    unitLeft        = unitX << TUNE_QP_UNIT_LOG2;
  const int    unitTop         = unitY << TUNE_QP_UNIT_LOG2;
  // the 8x8 blocks inside the picture: one kernel call per row of blocks
  const int    insidePerRow    = std::min( VAR_BOOST_SUBBLOCKS_PER_ROW, std::max( 0, ( width - unitLeft ) / VAR_BOOST_SUBBLOCK ) );
  int          sums[VAR_BOOST_SUBBLOCKS], sumSquares[VAR_BOOST_SUBBLOCKS];
  for( int blockRow = 0; blockRow < VAR_BOOST_SUBBLOCKS_PER_ROW; blockRow++ )
  {
    const int y      = unitTop + VAR_BOOST_SUBBLOCK * blockRow;
    const int first  = blockRow * VAR_BOOST_SUBBLOCKS_PER_ROW;
    const int inside = y + VAR_BOOST_SUBBLOCK <= height ? insidePerRow : 0;
    if( inside > 0 )
    {
      g_pelBufOP.blockSumsShifted8x8( luma + y * stride + unitLeft, stride, inside, shiftTo8Bit, sums + first, sumSquares + first );
    }
    for( int col = inside; col < VAR_BOOST_SUBBLOCKS_PER_ROW; col++ )
    {
      clampedBlockSums( luma, stride, width, height, unitLeft + VAR_BOOST_SUBBLOCK * col, y, shiftTo8Bit, sums[first + col], sumSquares[first + col] );
    }
  }

  int64_t unitSum = 0, unitSumSquares = 0;
  for( int i = 0; i < VAR_BOOST_SUBBLOCKS; i++ )
  {
    const double mean = sums[i] / samplesPerBlock;
    stats.variances[i] = sumSquares[i] / samplesPerBlock - mean * mean;
    unitSum        += sums[i];
    unitSumSquares += sumSquares[i];
  }
  const double samplesPerUnit = samplesPerBlock * VAR_BOOST_SUBBLOCKS;
  stats.mean     = unitSum / samplesPerUnit;
  stats.variance = unitSumSquares / samplesPerUnit - stats.mean * stats.mean;
}

// ---------------------------------------------------------------------------------------------------------------------
// Quantization matrices
// ---------------------------------------------------------------------------------------------------------------------

int QmScalingLists::entryOfCoeff( int id, int x, int y, int log2Width, int log2Height ) const
{
  if( id >= FIRST_SCALING_LIST_WITH_DC && x == 0 && y == 0 )
  {
    return dc[id - FIRST_SCALING_LIST_WITH_DC];
  }
  const int size     = matrixSize( id );
  const int log2Size = size == 2 ? 1 : size == 4 ? 2 : 3;
  const int column   = ( x << log2Size ) >> log2Width;
  const int row      = ( y << log2Size ) >> log2Height;
  return entries[id][row * size + column];
}

} // namespace vvenc
