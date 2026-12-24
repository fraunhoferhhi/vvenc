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
/** \file     PsyTune.h
    \brief    the psychovisual tunes (--tune grain, --tune film) as the encoder reads them, and what their rules share
*/

#pragma once

#include "vvenc/vvencCfg.h"

#include <cstddef>
#include <cstdint>

namespace vvenc {

// The tunes and their options are ported from two SVT-AV1 forks; the comments name the source file
// and lines of each ported part:
//   grain: SVT-AV1-HDR's --tune 6 (film grain), lines as in the Tritium tree that carries it
//          (https://github.com/Uranite/svt-av1-tritium, 6ae295f8)
//   film:  SVT-AV1-Essential's --distortion-bias-preset 2 (https://github.com/nekotrix/SVT-AV1-Essential, 9f7ebdc)
// Several of their rules are written in AV1 quantizer indices: the helpers below map VVC QPs to them.

// The tune (vvenc_init_tune) and its options as the encoder reads them: the options of vvenc_config decoded, plus the
// switches that come with a tune and have no option of their own. Made once from the checked configuration
// (VVEncCfg::xInitCfgMembers). With every option off the encoder writes the same streams as without this code.
struct PsyTuneCfg
{
  double acBias     = 0.0;     // --ac-bias: the Hadamard AC-energy gap in every full-RD distortion (0: off)
  int    acBiasFast = 0;       // the same term in the SATD lists of intra and merge: 1 with SVT-AV1-HDR's first-stage
                               // strengths (grain), 2 with the full-RD strengths and no TX-bias factor
                               // (film: Essential's first stage)
  int    txBias     = 0;       // --tx-bias: SVT-AV1-HDR's level; 1: the distortion factors of intra and bi-predicted
                               // candidates and of the smoothing filter, 2: only the intra 64x64 and
                               // smoothing-filter factors, 3: only the latter
  bool   sharpTx    = false;   // --sharp-tx: luma levels decided by distortion alone (without dependent quantization)
  bool   lightChromaRdoq = false;   // with a tune: a lighter RDOQ rate weight on nearly flat chroma blocks
  bool   iDeblock   = false;   // grain: a lower deblocking beta on I slices at high QP
  bool   altDlf     = false;   // film: Essential's alt-dlf 1 level range (4-10 luma, 0-2 chroma) as slice deblocking offsets
  double qpCompress = 0.0;     // --qp-scale-compress-strength: the factor ( 1 + 0.125 x strength ) on the picture's
                               // quantizer-step ratio of the TPL picture QPs (needs a tune)
  int    varBoost   = 0;       // --variance-boost-strength: a lower QP for 64x64 blocks of low 8x8 variance (0: off)
  int    varBoostCurve  = -1;  // --variance-boost-curve: 0 or 3; -1: 3 for PQ video, else 0 (enc_handle.c 5409-5413)
  int    varBoostOctile = 5;   // --variance-octile: the octile of the 8x8 variances the boost reads
  bool   qm         = false;   // AV1's quantization matrices as VVC scaling lists, the level by the picture's QP: on when
                               // --qm-min or --chroma-qm-min is below 15
  int    qmLumaMin   = 15, qmLumaMax   = 15;   // --qm-min, --qm-max: the range of the luma matrix levels (15: flat)
  int    qmChromaMin = 15, qmChromaMax = 15;   // --chroma-qm-min, --chroma-qm-max
  bool   qmRecentre = true;    // the matrix level from the middle of the picture's blocks' range after the variance boost,
                               // not from the picture's own QP (SVT-AV1-HDR re-centres, Essential (film) does not)
  int    noiseNorm  = 0;       // --noise-norm-strength: noise normalization of the luma levels (without dependent quantization)
  int    sharpness  = 0;       // --sharpness: the plain quantizer's rounding in blocks coded below the QP of the pictures
                               // nothing depends on
  bool   tpl        = false;   // with a tune: the picture QP and the 64x64 QP offsets from the CU tree's dependency ratio r0
                               // (BIM 1)
  int    lumaBias   = 0;       // --luminance-qp-bias: Essential's luminance QP bias, a lower QP for dark pictures above layer 0
  bool   noise      = false;   // film: Essential's noise estimate in MCTF and its "noisy picture" gate
  bool   uniPred    = false;   // film: single-reference candidates cheaper on noisy pictures
  bool   ifs        = false;   // film: the half-sample smoothing filter dearer on noisy pictures
  bool   noisyAlfOff = false;  // film: no ALF / CCALF on noisy pictures
  int    tfStrength = -1;      // --tf-strength: MCTF's sigma from Essential's temporal-filter decay at this strength; -1: VVenC's
  bool   tfVq       = false;   // film: MCTF filters only Essential's pictures (inter, layers 0 and 1), with its tighter
                               // decay on noisy flat pictures

  bool usesBlockQps() const { return varBoost > 0 || tpl; }

  static PsyTuneCfg fromConfig( const vvenc_config& cfg );
};

// the side of the 64x64 blocks that carry the tunes' block QPs (the forks' superblock)
static constexpr int TUNE_QP_UNIT_LOG2 = 6;

// AV1's 8-bit AC quantizer table, indexed by the AV1 quantizer index (PsyTune.cpp)
static constexpr int AV1_NUM_QINDEX = 256;
extern const int16_t g_av1AcQuant[AV1_NUM_QINDEX];

// the AV1 quantizer index whose quantizer step is nearest (in ratio) that of a VVC QP
int av1QIndexOfVvcQp( int qp );
// the difference of the first AV1 quantizer indices whose quantizer reaches each value (rc_aq.c 40-61)
int av1QIndexDelta( int startQuant, double targetQuant );

// The statistics of a 64x64 block as the forks measure them for the variance boost and the temporal filter's
// flat-picture rule (pic_analysis_process.c 337-440, 602-620): on the 8 most significant bits of the samples, samples
// outside the picture repeating its last column and row (the forks measure the padded source).
static constexpr int VAR_BOOST_UNIT              = 1 << TUNE_QP_UNIT_LOG2;
static constexpr int VAR_BOOST_SUBBLOCK          = 8;
static constexpr int VAR_BOOST_SUBBLOCKS_PER_ROW = VAR_BOOST_UNIT / VAR_BOOST_SUBBLOCK;
static constexpr int VAR_BOOST_SUBBLOCKS         = VAR_BOOST_SUBBLOCKS_PER_ROW * VAR_BOOST_SUBBLOCKS_PER_ROW;
struct VarBoostUnitStats
{
  double variances[VAR_BOOST_SUBBLOCKS];   // of the 8x8 blocks, in raster order (EncSlice's varBoostQIndex reorders them)
  double mean;                             // of the 64x64 block
  double variance;                         // of the 64x64 block
};
// the statistics of the 64x64 block at ( unitX, unitY ) x 64
void measureVarBoostUnit( const int16_t* luma, ptrdiff_t stride, int width, int height, int unitX, int unitY, int bitDepth,
                          VarBoostUnitStats& stats );

// ---------------------------------------------------------------------------------------------------------------------
// Quantization matrices (md_config_process.c 185-188, 304-368; AV1's tables: q_matrices.h)
// ---------------------------------------------------------------------------------------------------------------------

static constexpr int NUM_AV1_QM_LEVELS          = 16;   // AV1's levels 0 (steepest) to 14, and 15: no matrix
static constexpr int NUM_QM_SCALING_LISTS       = 28;   // VVC's scaling lists (H.266 7.3.2.21)
static constexpr int FIRST_SCALING_LIST_WITH_DC = 14;   // the lists of 16x16 and larger blocks code their DC entry apart

// The VVC scaling lists made from AV1's matrices of one level and plane type (Av1QmLists.cpp): row by row, rows =
// vertical frequency; 16 is the neutral entry. The lists of 16x16 and larger blocks are 8x8 with a DC entry.
struct Av1QmLists
{
  uint8_t list2x2[4];
  uint8_t list4x4[16];
  uint8_t list8x8[64];
  uint8_t list16x16[64];
  uint8_t list32x32[64];
  uint8_t list64x64[64];
  uint8_t dc[3];   // of 16x16, 32x32, 64x64
};
extern const Av1QmLists g_av1QmLists[NUM_AV1_QM_LEVELS - 1][2];

// AV1's matrix levels of a picture
struct QmLevels
{
  int luma = NUM_AV1_QM_LEVELS - 1;
  int cb   = NUM_AV1_QM_LEVELS - 1;
  int cr   = NUM_AV1_QM_LEVELS - 1;
  bool operator==( const QmLevels& other ) const { return luma == other.luma && cb == other.cb && cr == other.cr; }
  int  key() const { return ( luma * NUM_AV1_QM_LEVELS + cb ) * NUM_AV1_QM_LEVELS + cr; }
};

// The 28 scaling lists of a picture as VVC signals them: entries[id] row by row (rows = vertical frequency), 2x2 for
// the ids 0-1, 4x4 for 2-7, 8x8 from 8 on; dc[id - 14] for the ids from 14 on.
struct QmScalingLists
{
  uint8_t entries[NUM_QM_SCALING_LISTS][64];
  uint8_t dc[NUM_QM_SCALING_LISTS - FIRST_SCALING_LIST_WITH_DC];

  static int matrixSize( int id ) { return id < 2 ? 2 : id < 8 ? 4 : 8; }
  // the entry for the coefficient ( x, y ) of a width x height transform block (H.266 8.7.3)
  int entryOfCoeff( int id, int x, int y, int log2Width, int log2Height ) const;
};

} // namespace vvenc
