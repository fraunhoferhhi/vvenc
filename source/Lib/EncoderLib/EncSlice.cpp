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


/** \file     EncSlice.cpp
    \brief    slice encoder class
*/

// Portions of this file are ported from SVT-AV1-HDR (https://github.com/juliobbv-p/SVT-AV1-HDR, as carried in
// https://github.com/Uranite/svt-av1-tritium at 6ae295f8) and SVT-AV1-Essential
// (https://github.com/nekotrix/SVT-AV1-Essential at 9f7ebdc); the comments name the source file and lines of each
// part. The notices of those files:
//   inv_transforms.c, deblocking_filter.c, deblocking_common.c, md_config_process.c, enc_inter_prediction.c: Copyright(c) 2019 Intel Corporation; Copyright (c) 2016, Alliance for Open Media. All rights reserved
//   rc_aq.c, rc_crf_cqp.c: Copyright(c) 2026 Meta Platforms, Inc. and affiliates.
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
//   pic_analysis_process.c: Copyright(c) 2019 Intel Corporation
// subject to the terms of the BSD 3-Clause Clear License (https://www.aomedia.org/license; the conditions and
// disclaimer of this file's licence above) and the Alliance for Open Media Patent License 1.0
// (https://www.aomedia.org/license/patent-license).

#include "EncSlice.h"
#include "EncStage.h"
#include "EncLib.h"
#include "EncPicture.h"
#include "BitAllocation.h"
#include "QmTableStore.h"
#include "CommonLib/UnitTools.h"
#include "CommonLib/Picture.h"
#include "CommonLib/LoopFilter.h"
#include "CommonLib/TimeProfiler.h"
#include "CommonLib/dtrace_codingstruct.h"
#include "Utilities/NoMallocThreadPool.h"

#include <algorithm>
#include <cmath>
#include <math.h>
#include "vvenc/vvencCfg.h"

//! \ingroup EncoderLib
//! \{

namespace vvenc {

#ifdef TRACE_ENABLE_ITT
static const __itt_domain* itt_domain_encode              = __itt_domain_create( "Encode" );
static const __itt_string_handle* itt_handle_ctuEncode    = __itt_string_handle_create( "Encode_CTU" );
static const __itt_string_handle* itt_handle_rspLfVer     = __itt_string_handle_create( "RspLfVer_CTU" );
static const __itt_string_handle* itt_handle_lfHor        = __itt_string_handle_create( "LfHor_CTU" );
static const __itt_string_handle* itt_handle_sao          = __itt_string_handle_create( "SAO_CTU" );
static const __itt_string_handle* itt_handle_alf_stat     = __itt_string_handle_create( "ALF_CTU_STAT" );
static const __itt_string_handle* itt_handle_alf_derive   = __itt_string_handle_create( "ALF_DERIVE" );
static const __itt_string_handle* itt_handle_alf_recon    = __itt_string_handle_create( "ALF_RECONSTRUCT" );
static const __itt_string_handle* itt_handle_ccalf_stat   = __itt_string_handle_create( "CCALF_CTU_STAT" );
static const __itt_string_handle* itt_handle_ccalf_derive = __itt_string_handle_create( "CCALF_DERIVE" );
static const __itt_string_handle* itt_handle_ccalf_recon  = __itt_string_handle_create( "CCALF_RECONSTRUCT" );
#endif

void setArbitraryWppPattern( const PreCalcValues& pcv, std::vector<int>& ctuAddrMap, int stepX = 1 )
{
  ctuAddrMap.resize( pcv.sizeInCtus, 0 );
  std::vector<int> x_in_line( pcv.heightInCtus, 0 );
  int x = 0, y = 0, addr = 0;
  int y_top = 0;
  const int step = stepX; // number of CTUs in x-direction to scan 
  ctuAddrMap[addr++] = x++; // first entry (can be omitted)
  while( addr < pcv.sizeInCtus )
  {
    // fill entries in x-direction
    int x1 = x;
    while( x < std::min(x1 + step, (int)pcv.widthInCtus) )
    {
      // general WPP condition (top-right CTU availability)
      if( y > 0 && !( x_in_line[y - 1] - x >= 2 ) && x != pcv.widthInCtus - 1 )
        break;
      ctuAddrMap[addr++] = y*pcv.widthInCtus + x;
      x++;
    }
    x_in_line[y] = x;
        
    y += 1;

    if( y >= pcv.heightInCtus )
    {
      // go up
      if( x_in_line[y_top] >= pcv.widthInCtus )
      {
        y_top++;
        if( y_top >= pcv.heightInCtus )
        {
          // done
          break;
        }
      }
      y = y_top;
    }
    x = x_in_line[y];

    CHECK( y >= pcv.heightInCtus, "Height in CTUs is exceeded" );
  }
}

struct TileLineEncRsrc
{
  BitEstimator            m_BitEstimator;
  CABACWriter             m_CABACEstimator;
  BitEstimator            m_SaoBitEstimator;
  CABACWriter             m_SaoCABACEstimator;
  BitEstimator            m_AlfBitEstimator;
  CABACWriter             m_AlfCABACEstimator;
  ReuseUniMv              m_ReuseUniMv;
  BlkUniMvInfoBuffer      m_BlkUniMvInfoBuffer;
  AffineProfList          m_AffineProfList;
  IbcBvCand               m_CachedBvs;
  EncSampleAdaptiveOffset m_encSao;
  int                     m_prevQp[ MAX_NUM_CH ];
  TileLineEncRsrc( const VVEncCfg& encCfg ) : m_CABACEstimator( m_BitEstimator ), m_SaoCABACEstimator( m_SaoBitEstimator ), m_AlfCABACEstimator( m_AlfBitEstimator ) { m_AffineProfList.init( ! encCfg.m_picReordering ); }
};

struct PerThreadRsrc
{
  CtxCache  m_CtxCache;
  EncCu     m_encCu;
  PelStorage m_alfTempCtuBuf;
  PelStorage m_saoCtuBuf;      ///< pre-SAO samples of the CTU being filtered, see EncSampleAdaptiveOffset::loadCtuPreSao
};

ThreadRsrcPool::~ThreadRsrcPool()
{
  for( PerThreadRsrc* set : m_sets )
  {
    set->m_alfTempCtuBuf.destroy();
    delete set;
  }
  m_sets.clear();
}

void ThreadRsrcPool::init( const VVEncCfg& encCfg, const SPS& sps, const PPS& pps, std::vector<int>* const globalCtuQpVector, RateCtrl& rateCtrl, const int numSets )
{
  CHECK( !m_sets.empty(), "thread resources are already initialized" );

  // The quantizers of all sets share the read-only tables of the first set's quantizer.
  TrQuant* firstTrQuant = nullptr;

  m_sets.resize( numSets, nullptr );
  for( PerThreadRsrc*& set : m_sets )
  {
    set = new PerThreadRsrc();
    set->m_encCu.init( encCfg, sps, globalCtuQpVector, &rateCtrl, firstTrQuant );
    firstTrQuant = firstTrQuant ? firstTrQuant : &set->m_encCu.getTrQuant();
    set->m_alfTempCtuBuf.create( pps.pcv->chrFormat, Area( 0, 0, pps.pcv->maxCUSize + (MAX_ALF_PADDING_SIZE << 1), pps.pcv->maxCUSize + (MAX_ALF_PADDING_SIZE << 1) ), pps.pcv->maxCUSize, MAX_ALF_PADDING_SIZE, 0, false );
    if( encCfg.m_bUseSAO )
    {
      set->m_saoCtuBuf.create( pps.pcv->chrFormat, Area( 0, 0, pps.pcv->maxCUSize, pps.pcv->maxCUSize ), 0, SAO_CTU_BUF_MARGIN, 0, false );
    }
  }
}

struct CtuEncParam
{
  Picture*  pic;
  EncSlice* encSlice;
  int       ctuRsAddr;
  int       ctuPosX;
  int       ctuPosY;
  UnitArea  ctuArea;
  int       tileLineResIdx;

  CtuEncParam() : pic( nullptr ), encSlice( nullptr ), ctuRsAddr( 0 ), ctuPosX( 0 ), ctuPosY( 0 ), ctuArea(), tileLineResIdx( 0 ) {}
  CtuEncParam( Picture* _p, EncSlice* _s, const int _r, const int _x, const int _y, const int _tileLineResIdx )
    : pic( _p )
    , encSlice( _s )
    , ctuRsAddr( _r )
    , ctuPosX( _x )
    , ctuPosY( _y )
    , ctuArea( pic->chromaFormat, pic->slices[0]->pps->pcv->getCtuArea( _x, _y ) )
    , tileLineResIdx( _tileLineResIdx ) {}
};

// ====================================================================================================================
// Constructor / destructor / create / destroy
// ====================================================================================================================

EncSlice::EncSlice()
  : m_pcEncCfg           ( nullptr)
  , m_threadRsrc         ( nullptr )
  , m_globalCtuQpVector  ( nullptr )
  , m_threadPool         ( nullptr )
  , m_ctuTasksDoneCounter( nullptr )
  , m_ctuEncDelay        ( 1 )
  , m_pLoopFilter        ( nullptr )
  , m_pALF               ( nullptr )
  , m_pcRateCtrl         ( nullptr )
  , m_CABACWriter        ( m_BinEncoder )
  , m_encCABACTableIdx   ( VVENC_I_SLICE )
{
}


EncSlice::~EncSlice()
{
  for( auto* lnRsc : m_TileLineEncRsrc )
  {
    delete lnRsc;
  }
  m_TileLineEncRsrc.clear();

  m_saoReconParams.clear();

  for( int i = 0; i < m_saoStatData.size(); i++ )
  {
    for( int compIdx = 0; compIdx < MAX_NUM_COMP; compIdx++ )
    {
      delete[] m_saoStatData[ i ][ compIdx ];
    }
    delete[] m_saoStatData[ i ];
  }
  m_saoStatData.clear();
}

void EncSlice::init( const VVEncCfg& encCfg,
                     const SPS& sps,
                     const PPS& pps,
                     std::vector<int>* const globalCtuQpVector,
                     LoopFilter& loopFilter,
                     EncAdaptiveLoopFilter& alf,
                     RateCtrl& rateCtrl,
                     NoMallocThreadPool* threadPool,
                     ThreadRsrcPool& threadRsrc,
                     QmTableStore& qmTableStore,
                     WaitCounter* ctuTasksDoneCounter )
{
  m_pcEncCfg            = &encCfg;
  m_pLoopFilter         = &loopFilter;
  m_pALF                = &alf;
  m_pcRateCtrl          = &rateCtrl;
  m_threadPool          = threadPool;
  m_threadRsrc          = &threadRsrc;
  m_qmTableStore        = &qmTableStore;
  m_acRdCost.create();
  m_globalCtuQpVector   = globalCtuQpVector;
  m_ctuTasksDoneCounter = ctuTasksDoneCounter;
  m_syncPicCtx.resize( encCfg.m_entropyCodingSyncEnabled ? pps.getNumTileLineIds() : 0 );

  
  const int maxCntRscr = ( encCfg.m_numThreads > 0 ) ? pps.getNumTileLineIds() : 1;

  m_TileLineEncRsrc.resize( maxCntRscr, nullptr );

  for( TileLineEncRsrc*& lnRsc : m_TileLineEncRsrc )
  {
    lnRsc = new TileLineEncRsrc( encCfg );
    if( sps.saoEnabled )
    {
      lnRsc->m_encSao.init( encCfg );
    }
  }

  // the bottom rows of every CTU line one after another; the margin holds the top-left samples left of the picture
  const PreCalcValues& pcv = *pps.pcv;
  m_ctuLineBottoms.create( pcv.chrFormat, Area( 0, 0, pcv.widthInCtus << pcv.maxCUSizeLog2, pcv.heightInCtus * Picture::CTU_LINE_BOTTOM_ROWS ), 0, Picture::CTU_LINE_BOTTOM_ROWS );

  const int sizeInCtus = pps.pcv->sizeInCtus;
  m_processStates = std::vector<ProcessCtuState>( sizeInCtus );
  m_saoReconParams.resize( sizeInCtus );
  if( encCfg.m_bUseSAO )
  {
    m_saoPreFilterEdges.create( pps.pcv->chrFormat, *pps.pcv );
  }

  ::memset( m_saoDisabledRate, 0, sizeof( m_saoDisabledRate ) );

  // sao statistics
  if( encCfg.m_bUseSAO )
  {
    m_saoStatData.resize( sizeInCtus );
    for( int i = 0; i < sizeInCtus; i++ )
    {
      m_saoStatData[ i ] = new SAOStatData*[ MAX_NUM_COMP ];
      for( int compIdx = 0; compIdx < MAX_NUM_COMP; compIdx++ )
      {
        m_saoStatData[ i ][ compIdx ] = new SAOStatData[ NUM_SAO_NEW_TYPES ];
      }
    }
  }
  ctuEncParams.resize( sizeInCtus );
  setArbitraryWppPattern( *pps.pcv, m_ctuAddrMap, 3 );

  const unsigned asuHeightInCtus = m_pALF->getAsuHeightInCtus();
  const unsigned numDeriveLines  = encCfg.m_ifpLines ? 
    std::min( ((encCfg.m_ifpLines & (~(asuHeightInCtus - 1))) + asuHeightInCtus), pps.pcv->heightInCtus ) : pps.pcv->heightInCtus;
  m_alfDeriveCtu  = numDeriveLines * pps.pcv->widthInCtus - 1;
  m_ccalfDeriveCtu = encCfg.m_ifpLines ? pps.pcv->widthInCtus * std::min((unsigned)encCfg.m_ifpLines + 1, pps.pcv->heightInCtus) - 1: pps.pcv->sizeInCtus - 1;
}


// ---------------------------------------------------------------------------------------------------------------------
// The tunes' rules of a picture (xInitPsyTunePicture, initPic, xLumaBiasQpDiff, applyAltDlf, xInitSliceLambdaQP)
// ---------------------------------------------------------------------------------------------------------------------

// AV1's 8-bit DC quantizer table (AV1 specification, Dc_Qlookup[0]; SVT-AV1-HDR inv_transforms.c 3419): SVT-AV1-HDR's
// TPL rules measure the quantizer step with it
static const int16_t av1DcQuant[AV1_NUM_QINDEX] = {
  4,   8,   8,   9,   10,  11,  12,  12,  13,   14,   15,   16,   17,   18,   19,   19,   20,  21,  22,  23,
  24,  25,  26,  26,  27,  28,  29,  30,  31,   32,   32,   33,   34,   35,   36,   37,   38,  38,  39,  40,
  41,  42,  43,  43,  44,  45,  46,  47,  48,   48,   49,   50,   51,   52,   53,   53,   54,  55,  56,  57,
  57,  58,  59,  60,  61,  62,  62,  63,  64,   65,   66,   66,   67,   68,   69,   70,   70,  71,  72,  73,
  74,  74,  75,  76,  77,  78,  78,  79,  80,   81,   81,   82,   83,   84,   85,   85,   87,  88,  90,  92,
  93,  95,  96,  98,  99,  101, 102, 104, 105,  107,  108,  110,  111,  113,  114,  116,  117, 118, 120, 121,
  123, 125, 127, 129, 131, 134, 136, 138, 140,  142,  144,  146,  148,  150,  152,  154,  156, 158, 161, 164,
  166, 169, 172, 174, 177, 180, 182, 185, 187,  190,  192,  195,  199,  202,  205,  208,  211, 214, 217, 220,
  223, 226, 230, 233, 237, 240, 243, 247, 250,  253,  257,  261,  265,  269,  272,  276,  280, 284, 288, 292,
  296, 300, 304, 309, 313, 317, 322, 326, 330,  335,  340,  344,  349,  354,  359,  364,  369, 374, 379, 384,
  389, 395, 400, 406, 411, 417, 423, 429, 435,  441,  447,  454,  461,  467,  475,  482,  489, 497, 505, 513,
  522, 530, 539, 549, 559, 569, 579, 590, 602,  614,  626,  640,  654,  668,  684,  700,  717, 736, 755, 775,
  796, 819, 843, 869, 896, 925, 955, 988, 1022, 1058, 1098, 1139, 1184, 1232, 1282, 1336,
};

// the quantizer step of a VVC QP in 8-bit sample units (orthonormal transform)
static double vvcQuantStep( int qp )
{
  return std::pow( 2.0, ( qp - 4 ) / 6.0 );
}

// the QP difference of the quantizer steps of two AV1 quantizer indices, rounded to whole QPs
static int vvcQpDiffOfAv1QIndices( int fromQIndex, int toQIndex )
{
  return int( std::floor( 6.0 * std::log2( double( g_av1AcQuant[toQIndex] ) / g_av1AcQuant[fromQIndex] ) + 0.5 ) );
}

// ---------------------------------------------------------------------------------------------------------------------
// TPL: the block QP offsets from the dependency ratios (rc_aq.c 479-603)
// ---------------------------------------------------------------------------------------------------------------------

// SVT-AV1-HDR's svt_av1_get_deltaq_offset (rc_aq.c 479-510) and its use (586-603): the block's quantizer step
// / sqrt( beta ), or / the fourth root where that lowers the step in an inter picture, found on the DC quantizer
// table, the index change kept within +- 35. beta = ( 1 + the block's dependency ) / ( 1 + the picture's ).
static int tplBlockQpOffset( int blockQp, double beta, bool intraPicture )
{
  static constexpr int MAX_QINDEX_CHANGE = 9 * 4 - 1;
  const int    startQIndex = av1QIndexOfVvcQp( blockQp );
  const int    startQuant  = av1DcQuant[startQIndex];
  const double stepFactor  = !intraPicture && beta > 1.0 ? std::sqrt( std::sqrt( beta ) ) : std::sqrt( beta );
  const int    targetQuant = int( std::rint( startQuant / stepFactor ) );

  int qIndex = startQIndex;
  if( targetQuant < startQuant )
  {
    while( qIndex > 0 && av1DcQuant[--qIndex] > targetQuant ) {}
  }
  else if( targetQuant > startQuant )
  {
    while( qIndex < AV1_NUM_QINDEX - 1 && av1DcQuant[++qIndex] < targetQuant ) {}
  }
  const int change    = std::min( MAX_QINDEX_CHANGE, std::max( -MAX_QINDEX_CHANGE, qIndex - startQIndex ) );
  const int newQIndex = std::min( AV1_NUM_QINDEX - 1, std::max( 1, startQIndex + change ) );
  return vvcQpDiffOfAv1QIndices( startQIndex, newQIndex );
}

// ---------------------------------------------------------------------------------------------------------------------
// AV1's loop-filter level and limits (SVT-AV1-Essential deblocking_filter.c 1337-1384, deblocking_common.c 568-587)
// ---------------------------------------------------------------------------------------------------------------------

static constexpr int AV1_MAX_FILTER_LEVEL = 63;   // MAX_LOOP_FILTER

// The forks' estimate of the luma level from the quantizer before its clamp to 0..63 (svt_av1_pick_filter_level_by_q,
// deblocking_filter.c 1354 and 1365-1368: the 10-bit fit ROUND_POWER_OF_TWO( q x 20723 + 4060632, 20 ), 4 less on key
// pictures; q is the 10-bit AC quantizer, 32 x the step in 8-bit units). VVenC codes 10 bit internally.
static int av1FilterGuessByQ( int sliceQp, bool keyPicture )
{
  const int64_t acQuant10 = int64_t( 32.0 * vvcQuantStep( sliceQp ) + 0.5 );
  return int( ( acQuant10 * 20723 + 4060632 + ( 1 << 19 ) ) >> 20 ) - ( keyPicture ? 4 : 0 );
}

static int clampAv1FilterLevel( int level )
{
  return std::min( AV1_MAX_FILTER_LEVEL, std::max( 0, level ) );   // deblocking_filter.c 1382-1384
}

static int av1FilterLevelByQ( int sliceQp, bool keyPicture )
{
  return clampAv1FilterLevel( av1FilterGuessByQ( sliceQp, keyPicture ) );
}

// svt_aom_update_sharpness (deblocking_common.c 568-587)
static int av1InsideLimit( int level, int sharpness )
{
  int limit = level >> ( ( sharpness > 0 ) + ( sharpness > 4 ) );
  if( sharpness > 0 )
  {
    limit = std::min( limit, 9 - sharpness );
  }
  return std::max( 1, limit );
}

static int av1EdgeLimit( int level, int sharpness )
{
  return 2 * ( level + 2 ) + av1InsideLimit( level, sharpness );
}

// The deblocking offset (in units of 2 table indices) whose table value is nearest the target, searched from
// the configured offset towards the target (down where the target is below the configured offset's value,
// else up) to the syntax's limit of -12 or 12; on a tie the offset nearer the configured one is kept.
// valueAt( offset ): the table value.
template<typename ValueAt>
static int nearestDeblockOffsetDiv2( int configuredOffsetDiv2, double target, const ValueAt& valueAt )
{
  static constexpr int MIN_OFFSET_DIV2 = -12, MAX_OFFSET_DIV2 = 12;
  const int step = target < valueAt( configuredOffsetDiv2 ) ? -1 : 1;
  int       best = configuredOffsetDiv2;
  for( int offset = configuredOffsetDiv2 + step; offset >= MIN_OFFSET_DIV2 && offset <= MAX_OFFSET_DIV2; offset += step )
  {
    if( std::abs( valueAt( offset ) - target ) < std::abs( valueAt( best ) - target ) )
    {
      best = offset;
    }
  }
  return best;
}

// ---------------------------------------------------------------------------------------------------------------------
// I-slice deblocking (SVT-AV1-HDR deblocking_filter.c 1476-1482, deblocking_common.c 568-587)
// ---------------------------------------------------------------------------------------------------------------------

// SVT-AV1-HDR's tune raises AV1's loop-filter sharpness from 1 to 3 on key pictures. Sharpness only enters the interior
// limit of the filter-on decision, min( level >> 1, 9 - sharpness ): 8 becomes 6, so the limit drops only at filter
// levels of 14 and above (x 6/7 at levels 14 and 15, x 0.75 from 16). VVC's counterpart of that edge-activity limit is
// beta. AV1's level is searched per picture at the slow presets; here it is SVT-AV1-HDR's own estimate from the
// quantizer for 10-bit key pictures (deblocking_filter.c 1421, 1433: ( q x 20723 + 4060632 ) >> 20, - 4, q the 10-bit
// AC quantizer = 32 x the step in 8-bit units): no change up to QP 30, x 6/7 at QP 31, x 0.75 from QP 32.
static int intraBetaOffsetDiv2( int sliceQp, int configuredBetaOffsetDiv2, const uint8_t* betaOfQp, int maxQp )
{
  const int level       = av1FilterLevelByQ( sliceQp, true );
  const int limitSharp1 = av1InsideLimit( level, 1 );
  const int limitSharp3 = av1InsideLimit( level, 3 );
  if( limitSharp3 == limitSharp1 )
  {
    return 0;
  }
  const auto   betaAt     = [&]( int offsetDiv2 ) { return double( betaOfQp[std::min( maxQp, std::max( 0, sliceQp + 2 * offsetDiv2 ) )] ); };
  const double targetBeta = betaAt( configuredBetaOffsetDiv2 ) * limitSharp3 / limitSharp1;
  // the target is below the configured beta: the search goes down to the syntax's minimum of -12
  return nearestDeblockOffsetDiv2( configuredBetaOffsetDiv2, targetBeta, betaAt ) - configuredBetaOffsetDiv2;
}

// ---------------------------------------------------------------------------------------------------------------------
// Deblocking level range (Essential alt-dlf 1, deblocking_filter.c 1163-1246)
// ---------------------------------------------------------------------------------------------------------------------

// alt-dlf 1's level range (search_filter_level_facade, deblocking_filter.c 1235-1240): Essential searches the level
// only within it, luma never below 4
static constexpr int ALT_DLF_MIN_LUMA_LEVEL   = 4;
static constexpr int ALT_DLF_MAX_LUMA_LEVEL   = 10;
static constexpr int ALT_DLF_MIN_CHROMA_LEVEL = 0;
static constexpr int ALT_DLF_MAX_CHROMA_LEVEL = 2;
// the film recipe's loop-filter sharpness (Essential enc_settings.c 1264); its key pictures' 3 gives the same limits up
// to level 13, above every level of the range
static constexpr int ALT_DLF_SHARPNESS = 1;
// the tc table index of an edge of bS 2 lies this far above bS 1's (VVC's DEFAULT_INTRA_TC_OFFSET, LoopFilter.cpp)
static constexpr int TC_INDEX_OFFSET_BS2 = 2;

// A plane's level estimate (chroma: from half the luma guess, deblocking_filter.c 1370) and that level kept within the
// alt-dlf 1 range, 4..10 for luma and 0..2 for chroma (deblocking_filter.c 1235-1240)
struct AltDlfLevels
{
  int estimate;
  int capped;
};

static AltDlfLevels altDlfLevels( int sliceQp, bool keyPicture, bool chroma )
{
  // chroma's estimate is half the luma guess, taken before the guess is clamped (deblocking_filter.c 1370)
  const int guess    = av1FilterGuessByQ( sliceQp, keyPicture );
  const int estimate = clampAv1FilterLevel( chroma ? guess / 2 : guess );
  const int minLevel = chroma ? ALT_DLF_MIN_CHROMA_LEVEL : ALT_DLF_MIN_LUMA_LEVEL;
  const int maxLevel = chroma ? ALT_DLF_MAX_CHROMA_LEVEL : ALT_DLF_MAX_LUMA_LEVEL;
  return { estimate, std::min( maxLevel, std::max( minLevel, estimate ) ) };
}

struct DeblockOffsets
{
  int betaDiv2 = 0;
  int tcDiv2   = 0;
  bool operator==( const DeblockOffsets& other ) const { return betaDiv2 == other.betaDiv2 && tcDiv2 == other.tcDiv2; }
  bool operator!=( const DeblockOffsets& other ) const { return !( *this == other ); }
};

// The deblocking offsets of one component of a slice coded at sliceQp (keyPicture: an I slice) whose component is coded
// at compQp: beta scaled as AV1's interior limit and tc as its edge limit scale from the estimated level to the level
// in the range. configured: the slice's offsets before the rule, returned where nothing changes. betaOfQp: VVC's beta
// table, maxQp + 1 entries; tcOfQp: its tc table, maxQp + 3 entries.
// VVenC's stock deblocking at the component's QP is taken to stand where Essential's filter stands at its estimated
// level; Essential filters at the level in the range instead. VVC's beta tests the flatness beside an edge, as AV1's
// interior limit does; its tc gates and clips the correction across the edge, where AV1's edge limit gates it: each is
// scaled by the ratio of its AV1 limit at the two levels, and the offset whose table value is nearest is coded.
static DeblockOffsets altDlfOffsets( int sliceQp, int compQp, bool keyPicture, bool chroma, DeblockOffsets configured,
                                     const uint8_t* betaOfQp, const uint16_t* tcOfQp, int maxQp )
{
  const AltDlfLevels levels = altDlfLevels( sliceQp, keyPicture, chroma );
  // level 0 is AV1's filter switched off: no limits to scale from
  if( levels.capped == levels.estimate || levels.estimate == 0 )
  {
    return configured;
  }
  // the table indices clipped as the filter clips them (LoopFilter.cpp xEdgeFilterLuma / xEdgeFilterChroma); tc at
  // bS 2 on I slices (all their edges), at bS 1 on the others
  const int  tcBsOffset = keyPicture ? TC_INDEX_OFFSET_BS2 : 0;
  const auto betaAt     = [&]( int offsetDiv2 ) { return double( betaOfQp[std::min( maxQp, std::max( 0, compQp + 2 * offsetDiv2 ) )] ); };
  const auto tcAt       = [&]( int offsetDiv2 )
  {
    return double( tcOfQp[std::min( maxQp + TC_INDEX_OFFSET_BS2, std::max( 0, compQp + tcBsOffset + 2 * offsetDiv2 ) )] );
  };

  DeblockOffsets offsets         = configured;
  const int         insideEstimate  = av1InsideLimit( levels.estimate, ALT_DLF_SHARPNESS );
  const int         insideCapped    = av1InsideLimit( levels.capped,   ALT_DLF_SHARPNESS );
  if( insideCapped != insideEstimate )
  {
    const double targetBeta = betaAt( configured.betaDiv2 ) * insideCapped / insideEstimate;
    offsets.betaDiv2        = nearestDeblockOffsetDiv2( configured.betaDiv2, targetBeta, betaAt );
  }
  const double targetTc = tcAt( configured.tcDiv2 ) * av1EdgeLimit( levels.capped, ALT_DLF_SHARPNESS )
                          / av1EdgeLimit( levels.estimate, ALT_DLF_SHARPNESS );
  offsets.tcDiv2        = nearestDeblockOffsetDiv2( configured.tcDiv2, targetTc, tcAt );
  return offsets;
}

// ---------------------------------------------------------------------------------------------------------------------
// Variance boost (SVT-AV1-HDR rc_aq.c 82-217 av1_get_deltaq_sb_variance_boost, octile 5, curves 0 and 3; the 8x8
// variances: pic_analysis_process.c 337-440)
// ---------------------------------------------------------------------------------------------------------------------

// what differs between SVT-AV1-HDR's default curve and its curve for PQ video (rc_aq.c 71-74, 139-205)
struct VarBoostCurve
{
  double strengths[5];       // the exponent's factor of the strengths 0 to 4
  double minVariance;
  int    maxStepRatio;       // VAR_BOOST_MAX_(PQ_)QSTEP_RATIO_BOOST
  int    maxQIndexBoost;     // VAR_BOOST_MAX_(PQ_)DELTAQ_RANGE
  int    qIndexScaleOffset;  // the boost is x ( index + offset ) / ( 255 + offset ): smaller at low quantizer indices
  bool   darkAttenuation;    // PQ: less boost the darker the block
};
static const VarBoostCurve varBoostCurveDefault = { { 0, 0.4,  0.8, 1.2, 1.8 }, 1.0,  8,  80,  200, false };
static const VarBoostCurve varBoostCurvePq      = { { 0, 0.65, 1.1, 1.6, 2.5 }, 0.25, 14, 120, 2000, true };

// the AV1 quantizer index of one 64x64 block after its boost; reorders stats.variances
static int varBoostQIndex( VarBoostUnitStats& stats, int baseQIndex, int strength, int octile, const VarBoostCurve& curve )
{
  // the last 8x8 block of the octile and of its two neighbours in ascending order, weighted 1:2:1; SVT-AV1-HDR sorts all
  // variances, selecting the three ranks gives the same values
  const int    subblocksPerOctile = VAR_BOOST_SUBBLOCKS / 8;
  const int    midIdx   = octile * subblocksPerOctile - 1;
  const int    lowIdx   = std::max( subblocksPerOctile - 1, midIdx - subblocksPerOctile );
  const int    uppIdx   = std::min( VAR_BOOST_SUBBLOCKS - 1, midIdx + subblocksPerOctile );
  double* const v       = stats.variances;
  std::nth_element( v, v + midIdx, v + VAR_BOOST_SUBBLOCKS );
  if( lowIdx < midIdx )
  {
    std::nth_element( v, v + lowIdx, v + midIdx );
  }
  if( uppIdx > midIdx )
  {
    std::nth_element( v + midIdx + 1, v + uppIdx, v + VAR_BOOST_SUBBLOCKS );
  }
  const double variance = std::max( curve.minVariance, ( v[lowIdx] + 2 * v[midIdx] + v[uppIdx] ) / 4 );

  // no boost at a variance of 256 and above, growing fast below
  double stepRatio = std::pow( 1.018, curve.strengths[strength] * ( -10 * std::log2( variance ) + 80 ) );
  if( curve.darkAttenuation )
  {
    // rc_aq.c 171-181: a block with a mean of up to 25000 / 256 (8-bit samples) keeps a quarter of its boost at black,
    // all of it at that mean, unless the 64x64 block as a whole is of mixed variance
    static constexpr double DARK_MEAN = 25000.0 / 256.0;
    if( stats.mean <= DARK_MEAN && !( stats.variance > 256.0 ) )
    {
      const double attenuation = 0.25 + 0.75 * ( stats.mean * stats.mean ) / ( DARK_MEAN * DARK_MEAN );
      stepRatio = ( stepRatio - 1.0 ) * attenuation + 1.0;
    }
  }
  stepRatio = std::min<double>( curve.maxStepRatio, std::max( 1.0, stepRatio ) );

  // The boost in AV1 quantizer indices, scaled down at low indices and capped. SVT-AV1-HDR compares quantizers in an
  // 8.8 fixed point ( x 64 ) and truncates the target: the same here.
  const int baseQuant   = g_av1AcQuant[baseQIndex] << 6;
  const int targetQuant = int( baseQuant / stepRatio );
  const int qIndexDelta = av1QIndexDelta( g_av1AcQuant[baseQIndex], targetQuant / 64.0 );
  const int boost       = std::min( curve.maxQIndexBoost, ( baseQIndex + curve.qIndexScaleOffset ) * -qIndexDelta / ( 255 + curve.qIndexScaleOffset ) );
  return std::min( AV1_NUM_QINDEX - 1, std::max( 1, baseQIndex - boost ) );
}

// A decrease only, and not compensated: SVT-AV1-HDR lowers each superblock's quantizer index by its boost and then
// moves only the picture's index to the middle of the superblocks' range, a range of at most the largest boost (rc_aq.c
// 289-320); every block keeps its own index. The moved index is what SVT-AV1-HDR's picture-level rules read
// (recentredQIndex: the quantization-matrix level).
static void buildVarBoostQpDrops( const int16_t* luma, ptrdiff_t stride, int width, int height, int bitDepth, int sliceQp, int strength,
                                  int octile, int curve, std::vector<int8_t>& qpDrops, int& unitsPerRow, int& recentredQIndex )
{
  unitsPerRow              = ( width  + VAR_BOOST_UNIT - 1 ) >> TUNE_QP_UNIT_LOG2;
  const int unitsPerColumn = ( height + VAR_BOOST_UNIT - 1 ) >> TUNE_QP_UNIT_LOG2;
  const int baseQIndex     = av1QIndexOfVvcQp( sliceQp );
  const VarBoostCurve& boostCurve = curve == 3 ? varBoostCurvePq : varBoostCurveDefault;
  qpDrops.assign( size_t( unitsPerRow ) * unitsPerColumn, 0 );

  VarBoostUnitStats stats;
  int minQIndex = AV1_NUM_QINDEX - 1, maxQIndex = 0;
  for( int unitY = 0; unitY < unitsPerColumn; unitY++ )
  {
    for( int unitX = 0; unitX < unitsPerRow; unitX++ )
    {
      measureVarBoostUnit( luma, stride, width, height, unitX, unitY, bitDepth, stats );
      const int qIndex = varBoostQIndex( stats, baseQIndex, strength, octile, boostCurve );
      minQIndex = std::min( minQIndex, qIndex );
      maxQIndex = std::max( maxQIndex, qIndex );
      // back to VVC: the QP difference of the two quantizer steps
      qpDrops[size_t( unitY ) * unitsPerRow + unitX] = int8_t( std::max( 0, -vvcQpDiffOfAv1QIndices( baseQIndex, qIndex ) ) );
    }
  }
  recentredQIndex = minQIndex + ( std::min( maxQIndex - minQIndex, boostCurve.maxQIndexBoost ) >> 1 );
}

// ---------------------------------------------------------------------------------------------------------------------
// Tune film: luminance QP bias (rc_crf_cqp.c 544-551) and the biases of noisy pictures
// ---------------------------------------------------------------------------------------------------------------------

// new_qindex += rint( -sqrt( ( 255 - avg_luma ) / ( 1024 / ( layer x 4 x 0.01 x bias ) ) ) x new_qindex / 8 ), clamped;
// layer 0 divides by infinity: no change
static int lumaBiasQIndex( int qIndex, int avgLuma8, int temporalId, int bias )
{
  if( temporalId == 0 || bias == 0 )
  {
    return qIndex;
  }
  const double change = std::rint( -std::sqrt( ( 255 - avgLuma8 ) / ( 1024.0 / ( temporalId * 4 * ( 0.01 * bias ) ) ) ) * ( qIndex / 8.0 ) );
  return std::min( AV1_NUM_QINDEX - 1, std::max( 1, qIndex + int( change ) ) );
}

// SVT-AV1-HDR averages its 1 / 16 decimated plane (pic_analysis_process.c 531-593); every
// sample here, under one level apart
static int meanLuma8( const int16_t* luma, ptrdiff_t stride, int width, int height, int bitDepth )
{
  return int( g_pelBufOP.sumShifted( luma, stride, width, height, bitDepth - 8 ) / ( int64_t( width ) * height ) );
}

static int av1PictureQp( int sliceQp )
{
  return std::min( 63, std::max( 0, ( av1QIndexOfVvcQp( sliceQp ) + 2 ) >> 2 ) );
}

// uni_psy_bias (md_process.c 29-33): 85 for picture_qp 0-15, 95 for 16-47, 100 from 48
static int uniPredBias100( int svtPictureQp )
{
  return svtPictureQp < 16 ? 85 : svtPictureQp < 48 ? 95 : 100;
}

// ifs_smooth_bias (enc_inter_prediction.c 2113-2116): 130, 120, 110, 100 for picture_qp 0-15, 16-31, 32-47, 48-63
static int smoothFilterBias100( int svtPictureQp )
{
  return svtPictureQp < 16 ? 130 : svtPictureQp < 32 ? 120 : svtPictureQp < 48 ? 110 : 100;
}

// ---------------------------------------------------------------------------------------------------------------------
// Quantization matrices
// ---------------------------------------------------------------------------------------------------------------------

// SVT-AV1-HDR's aom_get_qmlevel (md_config_process.c 185-188): the quantizer indices spread evenly over the levels
static int av1QmLevel( int qIndex, int firstLevel, int lastLevel )
{
  return std::min( lastLevel, std::max( firstLevel, firstLevel + ( qIndex * ( lastLevel + 1 - firstLevel ) ) / AV1_NUM_QINDEX ) );
}

// SVT-AV1-HDR takes the luma level from the picture's quantizer index and each chroma level from that plane's index
// (md_config_process.c 338-366), within the configured level ranges. In VVC the chroma planes are quantized at their
// own QPs (the chroma QP table and offsets): the caller passes the index of each plane's QP.
static QmLevels qmLevelsOfQIndices( int lumaQIndex, int cbQIndex, int crQIndex, int lumaMinLevel, int lumaMaxLevel, int chromaMinLevel, int chromaMaxLevel )
{
  const auto inRange = []( int qIndex ) { return std::min( AV1_NUM_QINDEX - 1, std::max( 0, qIndex ) ); };
  QmLevels levels;
  levels.luma = av1QmLevel( inRange( lumaQIndex ), lumaMinLevel,   lumaMaxLevel );
  levels.cb   = av1QmLevel( inRange( cbQIndex ),   chromaMinLevel, chromaMaxLevel );
  levels.cr   = av1QmLevel( inRange( crQIndex ),   chromaMinLevel, chromaMaxLevel );
  return levels;
}


void EncSlice::initPic( Picture* pic )
{
  Slice* slice = pic->cs->slice;

  if( slice->pps->numTileCols * slice->pps->numTileRows > 1 )
  {
    slice->sliceMap = slice->pps->sliceMap[0];
  }
  else
  {
    slice->sliceMap.addCtusToSlice( 0, pic->cs->pcv->widthInCtus, 0, pic->cs->pcv->heightInCtus, pic->cs->pcv->widthInCtus);
  }

  // this ensures that independently encoded bitstream chunks can be combined to bit-equal
  const SliceType cabacTableIdx = ! slice->pps->cabacInitPresent || slice->pendingRasInit ? slice->sliceType : m_encCABACTableIdx;
  slice->encCABACTableIdx = cabacTableIdx;

  // the AC bias of the tunes: the source's tile energies, once per picture, before its CTUs are coded
  if( m_pcEncCfg->m_psyTune.acBias > 0.0 )
  {
    m_acRdCost.buildOrgAcEnergies( *pic );
  }

  // film's rules: the noisy gate MCTF set (film's noise gate), and the source's mean luma before the QP is set
  // (--luminance-qp-bias: Essential measures the unfiltered input, pic_analysis_process.c)
  pic->isNoisy   = pic->m_picShared->m_isNoisy;
  pic->avgLuma8 = -1;
  if( m_pcEncCfg->m_psyTune.lumaBias > 0 )
  {
    const CPelBuf luma = pic->getOrigBuf( COMP_Y );
    pic->avgLuma8 = meanLuma8( luma.buf, luma.stride, luma.width, luma.height, slice->sps->bitDepths[ CH_L ] );
  }

  // set QP and lambda values
  xInitSliceLambdaQP( slice );
  if( m_pcEncCfg->useTuneBlockQps() || m_pcEncCfg->m_psyTune.qm || m_pcEncCfg->m_psyTune.uniPred || m_pcEncCfg->m_psyTune.ifs )
  {
    xInitPsyTunePicture( pic, slice );
  }

  // Worker threads apply this state to their CU encoders when they reach the picture's CTUs. The id
  // tells pictures apart, also when this slice encoder is reused for the next picture.
  static std::atomic<uint64_t> lastPicEncStateId{ 0 };
  m_picEncState.pic        = pic;
  m_picEncState.id         = ++lastPicEncStateId;
  m_picEncState.syncPicCtx = m_syncPicCtx.data();
  pic->m_ctuLineBottoms    = &m_ctuLineBottoms;

  for( auto* lnRsc : m_TileLineEncRsrc )
  {
    lnRsc->m_ReuseUniMv.resetReusedUniMvs();
  }

  m_ctuEncDelay = 1;
  if( pic->useIBC )
  {
    // IBC needs unfiltered samples up to max IBC search range
    // therefore ensure that numCtuDelayLUT CTU's have been enocded first
    // assuming IBC localSearchRangeX / Y = 128
    const int numCtuDelayLUT[ 3 ] = { 15, 3, 1 };
    CHECK( pic->cs->pcv->maxCUSizeLog2 < 5 || pic->cs->pcv->maxCUSizeLog2 > 7, "invalid max CTUSize" );
    m_ctuEncDelay = numCtuDelayLUT[ pic->cs->pcv->maxCUSizeLog2 - 5 ];
  }
}


// the QP a chroma component of the slice is quantized at where the block QP is the slice QP
static int sliceChromaQp( const Slice& slice, const ComponentID compID )
{
  const int minQP    = -slice.sps->qpBDOffset[CH_C];
  const int mappedQP = slice.sps->chromaQpMappingTable.getMappedChromaQpValue( compID, Clip3( minQP, MAX_QP, slice.sliceQp ) );
  return Clip3( minQP, MAX_QP, mappedQP + slice.pps->chromaQpOffset[compID] + slice.sliceChromaQpDelta[compID] );
}

// Film's alt-dlf: Essential's alt-dlf 1 searches the deblocking level of each plane only within 4..10
// (luma) and 0..2 (chroma). Here: the slice's beta and tc offsets of Y, Cb and Cr, moved as far as AV1's limits move
// from Essential's level estimate for the slice QP to that level kept in the range (altDlfOffsets),
// on top of the offsets the slice has, through its deblocking override. The PPS lets slices override its offsets and
// carries chroma offsets of its own with film's alt-dlf (EncGOP::xInitPPS), so the slice header can code Cb's and Cr's.
static void applyAltDlf( Slice& slice )
{
  const bool key       = slice.isIntra();
  const int  numComps  = slice.sps->chromaFormatIdc == CHROMA_400 ? 1 : MAX_NUM_COMP;
  bool       changed   = false;
  DeblockOffsets offsets[MAX_NUM_COMP];
  for( int comp = 0; comp < MAX_NUM_COMP; comp++ )
  {
    const DeblockOffsets configured{ slice.deblockingFilterBetaOffsetDiv2[comp], slice.deblockingFilterTcOffsetDiv2[comp] };
    offsets[comp] = configured;
    if( comp < numComps )
    {
      const ComponentID compID = ComponentID( comp );
      const int         compQp = compID == COMP_Y ? slice.sliceQp : sliceChromaQp( slice, compID );
      offsets[comp] = altDlfOffsets( slice.sliceQp, compQp, key, compID != COMP_Y, configured, LoopFilter::betaTable(),
                                     LoopFilter::tcTable(), MAX_QP );
      changed |= offsets[comp] != configured;
    }
  }
  if( !changed )
  {
    return;
  }
  slice.deblockingFilterOverride = true;
  for( int comp = 0; comp < MAX_NUM_COMP; comp++ )
  {
    slice.deblockingFilterBetaOffsetDiv2[comp] = slice.picHeader->deblockingFilterBetaOffsetDiv2[comp] = offsets[comp].betaDiv2;
    slice.deblockingFilterTcOffsetDiv2  [comp] = slice.picHeader->deblockingFilterTcOffsetDiv2  [comp] = offsets[comp].tcDiv2;
  }
}

// The tunes' rules (PsyTune.h) that need the picture's QP: once per picture, after its QP is set
// and before its CTUs are coded.
//  - variance boost and the tune's TPL: the QP of every 64x64 block against the slice QP (EncCu::xCompressCU applies
//    them). As in SVT-AV1-HDR the variance boost lowers the block's QP first (rc_aq.c 221-288, measured on the source
//    the CTUs code), and the TPL offset is found from the lowered QP and added (rc_aq.c 586-603).
//  - the levels of the tune's quantization matrices. SVT-AV1-HDR takes them from the picture's quantizer index
//    after its variance boost has moved that index to the middle of the superblocks' range (rc_aq.c 289-307; the
//    superblocks keep their quantizers): the same index here, and for a chroma component the index of its own QP,
//    moved by as much.
void EncSlice::xInitPsyTunePicture( Picture* pic, const Slice* slice ) const
{
  const PsyTuneCfg& psyTune     = m_pcEncCfg->m_psyTune;
  const int         sliceQIndex = av1QIndexOfVvcQp( slice->sliceQp );
  int               qmQIndex    = sliceQIndex;

  pic->blockQpOffsets64.clear();
  pic->blockQpUnitsPerRow = 0;
  if( m_pcEncCfg->useTuneBlockQps() )
  {
    // SVT-AV1-HDR's variances come from the picture analysis, before its temporal filter
    // (pic_analysis_process.c 616, 2071)
    const CPelBuf org         = pic->getOrigBuf( COMP_Y );
    const int     unitSize    = 1 << TUNE_QP_UNIT_LOG2;
    const int     unitsPerRow = ( org.width  + unitSize - 1 ) >> TUNE_QP_UNIT_LOG2;
    const int     unitsPerCol = ( org.height + unitSize - 1 ) >> TUNE_QP_UNIT_LOG2;
    pic->blockQpUnitsPerRow = unitsPerRow;
    pic->blockQpOffsets64.assign( size_t( unitsPerRow ) * unitsPerCol, 0 );

    if( m_pcEncCfg->useVarianceBoost() )
    {
      // SVT-AV1-HDR's curve for PQ video where the configuration says the video is PQ (enc_handle.c 5409-5413)
      const bool pqVideo = m_pcEncCfg->m_transferCharacteristics == 16 || m_pcEncCfg->m_HdrMode == VVENC_HDR_PQ || m_pcEncCfg->m_HdrMode == VVENC_HDR_PQ_BT2020;
      const int  curve   = psyTune.varBoostCurve >= 0 ? psyTune.varBoostCurve : pqVideo ? 3 : 0;
      std::vector<int8_t> qpDrops;
      int                 dropUnitsPerRow = 0;
      buildVarBoostQpDrops( org.buf, org.stride, org.width, org.height, slice->sps->bitDepths[CH_L], slice->sliceQp, psyTune.varBoost,
                            psyTune.varBoostOctile, curve, qpDrops, dropUnitsPerRow, qmQIndex );
      CHECK( qpDrops.size() != pic->blockQpOffsets64.size(), "the variance boost's grid is not the block QP grid" );
      for( size_t i = 0; i < qpDrops.size(); i++ )
      {
        pic->blockQpOffsets64[i] = int8_t( -qpDrops[i] );
      }
    }
    const PicShared& picShared = *pic->m_picShared;
    if( m_pcEncCfg->useTplQps() && picShared.m_tplBetas.size() == pic->blockQpOffsets64.size() )
    {
      const int minQp = -slice->sps->qpBDOffset[CH_L];
      for( size_t i = 0; i < pic->blockQpOffsets64.size(); i++ )
      {
        const int boostedQp = Clip3( minQp, MAX_QP, slice->sliceQp + pic->blockQpOffsets64[i] );
        pic->blockQpOffsets64[i] = int8_t( boostedQp + tplBlockQpOffset( boostedQp, picShared.m_tplBetas[i], slice->isIntra() ) - slice->sliceQp );
      }
    }
  }
  if( psyTune.qm )
  {
    if( !psyTune.qmRecentre )
    {
      // Essential takes the level from the picture's own quantizer index (md_config_process.c 185-188)
      qmQIndex = sliceQIndex;
    }
    const int  qIndexShift = qmQIndex - sliceQIndex;
    const bool hasChroma   = slice->sps->chromaFormatIdc != CHROMA_400;
    const int  cbQIndex    = hasChroma ? av1QIndexOfVvcQp( sliceChromaQp( *slice, COMP_Cb ) ) + qIndexShift : qmQIndex;
    const int  crQIndex    = hasChroma ? av1QIndexOfVvcQp( sliceChromaQp( *slice, COMP_Cr ) ) + qIndexShift : qmQIndex;
    pic->qmLevels = qmLevelsOfQIndices( qmQIndex, cbQIndex, crQIndex, psyTune.qmLumaMin, psyTune.qmLumaMax, psyTune.qmChromaMin, psyTune.qmChromaMax );
    const int maxLog2TrDynamicRange[MAX_NUM_CH] = { slice->sps->getMaxLog2TrDynamicRange(), slice->sps->getMaxLog2TrDynamicRange() };
    pic->qmTables = m_qmTableStore->tablesOf( pic->qmLevels, maxLog2TrDynamicRange, slice->sps->bitDepths );
  }
  // Essential's cost factors of noisy pictures, by its picture QP (md_process.c 29-33,
  // enc_inter_prediction.c 2113-2116)
  const int svtPictureQp = av1PictureQp( slice->sliceQp );
  pic->uniPredBias      = psyTune.uniPred && pic->isNoisy ? uniPredBias100( svtPictureQp ) : 100;
  pic->smoothFilterBias = psyTune.ifs     && pic->isNoisy ? smoothFilterBias100( svtPictureQp ) : 100;
}

// The slice chroma QP offset with which a chroma component of a slice at sliceQP is coded as in a slice at
// sliceQP + lumaQpShift, the difference of the two mapped chroma QPs, where that makes chroma finer; else 0.
static int getFinerChromaQpOffset( const Slice* slice, const ComponentID compID, const int sliceQP, const int lumaQpShift )
{
  const ChromaQpMappingTable& table = slice->sps->chromaQpMappingTable;
  const int minQP                   = -slice->sps->qpBDOffset[CH_C];
  const int mappedQP                = table.getMappedChromaQpValue( compID, Clip3( minQP, MAX_QP, sliceQP ) );
  const int mappedShiftedQP         = table.getMappedChromaQpValue( compID, Clip3( minQP, MAX_QP, sliceQP + lumaQpShift ) );

  return std::min( 0, mappedShiftedQP - mappedQP );
}

void EncSlice::xInitSliceLambdaQP( Slice* slice )
{
  // pre-compute lambda and QP
  const bool rcp = (m_pcEncCfg->m_RCTargetBitrate > 0 && slice->pic->picInitialQP >= 0); // 2nd pass

  // CuTreePicStrength: the rate control's QP is the picture's level, the QP before the CU tree's picture offset, and
  // takes the place of the coding QP: the offset is added to it as at constant QP, and the lambda moves with it. The
  // rate control gets the level back (EncGOP's first-pass statistics, RateCtrl::updateAfterPicEncRC), so its model
  // pairs levels with the bits coded at them, as x264's does with MB-tree.
  const int baseQP = (rcp ? slice->pic->picInitialQP - slice->pic->gopAdaptedQP : m_pcEncCfg->m_QP);
  slice->pic->cuTreePicQpOffset = xGetCuTreePicQpOffset (slice, baseQP, rcp ? slice->pic->picInitialQP : -1);
  // The tune's TPL in two-pass rate control: --sharpness's reference is the picture's level, not the sequence's
  slice->pic->sharpRefQp = (rcp && m_pcEncCfg->useTplQps() ? slice->pic->picInitialQP : -1);
  if (rcp && slice->pic->cuTreePicQpOffset != 0)
  {
    const int levelQP = slice->pic->picInitialQP;

    slice->pic->picInitialQP      = Clip3 (0, MAX_QP, levelQP + slice->pic->cuTreePicQpOffset); // not below 0: still the RC's QP
    slice->pic->cuTreePicQpOffset = slice->pic->picInitialQP - levelQP;                         // what the clipping left of it
    slice->pic->picInitialLambda *= pow (2.0, double (slice->pic->cuTreePicQpOffset) / 3.0);
  }

  int  iQP = Clip3 (-slice->sps->qpBDOffset[CH_L], MAX_QP, slice->pic->picInitialQP); // RC start QP
  double dQP     = (rcp ? (double) slice->pic->picInitialQP : xGetQPForPicture (slice));

  // A fractional QP gives a fractional picture QP. Its integer part sets the slice QP and lambda as for an integer QP,
  // and its fraction raises some blocks or pictures by one QP: with QPA, the CTUs whose activity-based QP lies closest
  // to the next integer, see BitAllocation::applyQPAdaptationSlice; without QPA, a share of the pictures equal to the
  // fraction. Each block keeps the lambda of its integer QP, so the RD trade-off stays consistent.
  slice->pic->picQPFraction = dQP - floor (dQP);
  dQP -= slice->pic->picQPFraction;
  if (!m_pcEncCfg->m_usePerceptQPA)
  {
    // The thresholds come from the low-discrepancy sequence frac(POC * (sqrt(2) - 1)), whose values stay evenly
    // spread also for the power-of-two POC spacing of one temporal layer, so every layer gets its share of raised QPs.
    const double ditherPos = slice->poc * 0.41421356237309515;

    if (slice->pic->picQPFraction > ditherPos - floor (ditherPos)) dQP += 1.0;
    slice->pic->picQPFraction = 0.0;
  }
  const int picQP = (int) dQP; // the picture QP, before QPA and the noise floor move the slice QP

  double dLambda = (rcp ? slice->pic->picInitialLambda : xCalculateLambda (slice, slice->TLayer, dQP, dQP, iQP));
  int sliceChromaQpOffsetIntraOrPeriodic[2] = { m_pcEncCfg->m_sliceChromaQpOffsetIntraOrPeriodic[0], m_pcEncCfg->m_sliceChromaQpOffsetIntraOrPeriodic[1] };
  const int lookAheadRCCQpOffset = 0;   // was (m_pcEncCfg->m_RCTargetBitrate > 0 && m_pcEncCfg->m_LookAhead && CS::isDualITree (*slice->pic->cs) ? 1 : 0);
  int cbQP = 0, crQP = 0, cbCrQP = 0;

  if (m_pcEncCfg->m_usePerceptQPA) // adapt sliceChromaQpOffsetIntraOrPeriodic and pic->ctuAdaptedQP
  {
    const bool cqp = (slice->isIntra() && !slice->sps->IBC) || (m_pcEncCfg->m_sliceChromaQpOffsetPeriodicity > 0 && (slice->poc % m_pcEncCfg->m_sliceChromaQpOffsetPeriodicity) == 0);
    const uint32_t startCtuTsAddr    = slice->sliceMap.ctuAddrInSlice[0];
    const uint32_t boundingCtuTsAddr = slice->pic->cs->pcv->sizeInCtus;

    // the first-pass memory index only in the final pass (the first pass runs without a target rate), as the first pass
    // is still filling the statistics list it reads
    if ((iQP = BitAllocation::applyQPAdaptationSlice (slice, m_pcEncCfg, iQP, dLambda, &slice->pic->picVA.visAct, // updates pic->picInitialQP
                                                      *m_globalCtuQpVector, m_pcRateCtrl->getIntraPQPAStats(),
                                                      (slice->isIntra() && m_pcEncCfg->m_RCNumPasses == 2 && m_pcEncCfg->m_RCTargetBitrate > 0 ? m_pcRateCtrl->getIntraPQPAIndex (slice->poc) : -1),
                                                      (slice->pps->sliceChromaQpFlag && cqp ? sliceChromaQpOffsetIntraOrPeriodic : nullptr),
                                                      m_pcRateCtrl->getMinNoiseLevels(), startCtuTsAddr, boundingCtuTsAddr)) != BitAllocation::QPA_QP_NOT_SET) // QP OK?
    {
      dLambda *= pow (2.0, ((double) iQP - dQP) / 3.0); // adjust lambda based on change of slice QP
    }
    else iQP = (int) dQP; // revert to unadapted slice QP
  }
  else if (rcp)
  {
    slice->pic->picInitialQP = -1; // no QPA - unused now
  }

  // CuTreePicStrength: a picture MCTF does not filter whose QP the dependency model lowered is coded no finer than its
  // noise floor (CuTree::xSetQpOffsets); the slice QP and lambda and QPA's CTU QPs and lambdas move together, as for
  // capped CQF in BitAllocation::applyQPAdaptationSlice (QPA's slice chroma QP offsets stay as QPA derived them)
  const PicShared* picShared = slice->pic->m_picShared;
  const int qpBelowNoiseFloor = iQP; // the slice QP before the noise floor raises it
  if (picShared->m_noiseFloorQp >= 0 && iQP < picShared->m_noiseFloorQp)
  {
    const int    qpRaise     = std::min (picShared->m_noiseFloorQp - iQP, picShared->m_noiseFloorRaise);
    const double lambdaScale = pow (2.0, double (qpRaise) / 3.0);

    iQP     += qpRaise;
    dLambda *= lambdaScale;
    slice->pic->cuTreePicQpOffset += qpRaise; // not part of the rate control's level
    if (m_pcEncCfg->m_usePerceptQPA)
    {
      for (uint32_t ctuRsAddr = slice->sliceMap.ctuAddrInSlice[0]; ctuRsAddr < slice->pic->cs->pcv->sizeInCtus; ctuRsAddr++)
      {
        slice->pic->ctuQpaLambda[ctuRsAddr] *= lambdaScale;
        slice->pic->ctuAdaptedQP[ctuRsAddr] = std::min (MAX_QP, slice->pic->ctuAdaptedQP[ctuRsAddr] + qpRaise);
      }
      slice->pic->picInitialQP = Clip3 (0, MAX_QP, slice->pic->picInitialQP + qpRaise); // used in applyQPAdaptationSubCtu
    }
  }

  if (slice->pps->sliceChromaQpFlag && CS::isDualITree (*slice->pic->cs) && !m_pcEncCfg->m_usePerceptQPA && (m_pcEncCfg->m_sliceChromaQpOffsetPeriodicity == 0))
  {
    cbQP = m_pcEncCfg->m_chromaCbQpOffsetDualTree + lookAheadRCCQpOffset; // QP offset for dual-tree
    crQP = m_pcEncCfg->m_chromaCrQpOffsetDualTree + lookAheadRCCQpOffset;
    cbCrQP = m_pcEncCfg->m_chromaCbCrQpOffsetDualTree + lookAheadRCCQpOffset;
  }
  else if (slice->pps->sliceChromaQpFlag)
  {
    const GOPEntry &gopEntry             = *(slice->pic->gopEntry);
    const bool bUseIntraOrPeriodicOffset = (slice->isIntra() && !slice->sps->IBC) || (m_pcEncCfg->m_sliceChromaQpOffsetPeriodicity > 0 && (slice->poc % m_pcEncCfg->m_sliceChromaQpOffsetPeriodicity) == 0);

    cbQP = (bUseIntraOrPeriodicOffset ? sliceChromaQpOffsetIntraOrPeriodic[0] : gopEntry.m_CbQPoffset) + lookAheadRCCQpOffset;
    crQP = (bUseIntraOrPeriodicOffset ? sliceChromaQpOffsetIntraOrPeriodic[1] : gopEntry.m_CrQPoffset) + lookAheadRCCQpOffset;
    cbCrQP = (cbQP + crQP) >> 1; // use floor of average CbCr chroma QP offset for joint-CbCr coding

    cbQP = Clip3 (-12, 12, cbQP + slice->pps->chromaQpOffset[COMP_Cb]) - slice->pps->chromaQpOffset[COMP_Cb];
    crQP = Clip3 (-12, 12, crQP + slice->pps->chromaQpOffset[COMP_Cr]) - slice->pps->chromaQpOffset[COMP_Cr];
    cbCrQP = Clip3 (-12, 12, cbCrQP + slice->pps->chromaQpOffset[COMP_JOINT_CbCr]) - slice->pps->chromaQpOffset[COMP_JOINT_CbCr];
  }

  // CuTreePicStrength: the dependency model sets the picture QP from luma alone (CuTree::xSetQpOffsets), and chroma
  // would follow it: coarser in the pictures of the lowest temporal layer, and with them, as the other layers predict
  // their chroma from those, in every layer. So chroma is never coarser than at the QP the picture would get without
  // CuTreePicStrength, the QP cascade's QP for the configured QP plus MCTF's picture offset and the CU tree's mean
  // (PicShared::m_picQpOffsetNoPicStrength) where they lower it; a raise is left out, as it cost chroma more than it
  // saved (measured, mostly in fast motion): where the picture QP is above it, the slice chroma QP offsets take the
  // difference of the mapped chroma QPs. Where it is below, chroma keeps the finer QP: the pictures of the higher
  // layers then gain in chroma as in luma, which holding them at the cascade's chroma QP gave back (measured).
  // The offsets add to those above, which that picture carries as well. QPA's change of the slice QP is kept, the
  // picture QP's dithered raise for a fractional QP goes into the QP cascade's QP, and the noise floor's raise counts
  // as picture QP. Under rate control its level takes the place of the coding QP, as for the picture QP above.
  if (m_pcEncCfg->m_cuTreePicScale > 0.0 && slice->pps->sliceChromaQpFlag && m_pcEncCfg->m_internChromaFormat != VVENC_CHROMA_400
      && m_pcEncCfg->m_costMode != VVENC_COST_LOSSLESS_CODING)
  {
    const int lumaQpBDOffset = slice->sps->qpBDOffset[CH_L];
    const int codingQpOffset = m_pcEncCfg->m_QP - m_pcEncCfg->m_configuredQP;
    const int ditherRaise    = picQP - xGetQPForPicture (slice, baseQP);
    const int cascadeQP      = getCascadeQP (*m_pcEncCfg, *slice->pic->gopEntry, slice->isIntra(), baseQP - codingQpOffset + slice->pic->gopAdaptedQP + ditherRaise, lumaQpBDOffset);
    const int targetQP       = Clip3 (-lumaQpBDOffset, MAX_QP, cascadeQP + std::min (0, slice->pic->m_picShared->m_picQpOffsetNoPicStrength));
    const int lumaQpShift    = targetQP - (picQP + iQP - qpBelowNoiseFloor);

    // the sum of the PPS and the slice chroma QP offset has to stay in the range of -12 to 12 as well
    cbQP = Clip3 (-12, 12, cbQP + getFinerChromaQpOffset (slice, COMP_Cb, iQP, lumaQpShift) + slice->pps->chromaQpOffset[COMP_Cb]) - slice->pps->chromaQpOffset[COMP_Cb];
    crQP = Clip3 (-12, 12, crQP + getFinerChromaQpOffset (slice, COMP_Cr, iQP, lumaQpShift) + slice->pps->chromaQpOffset[COMP_Cr]) - slice->pps->chromaQpOffset[COMP_Cr];
    if (slice->sps->jointCbCr) // otherwise there may be no joint CbCr mapping table
    {
      cbCrQP = Clip3 (-12, 12, cbCrQP + getFinerChromaQpOffset (slice, COMP_JOINT_CbCr, iQP, lumaQpShift) + slice->pps->chromaQpOffset[COMP_JOINT_CbCr]) - slice->pps->chromaQpOffset[COMP_JOINT_CbCr];
    }
  }

  slice->sliceChromaQpDelta[COMP_Cb] = Clip3 (-12, 12, cbQP);
  slice->sliceChromaQpDelta[COMP_Cr] = Clip3 (-12, 12, crQP);
  slice->sliceChromaQpDelta[COMP_JOINT_CbCr] = (slice->sps->jointCbCr ? Clip3 (-12, 12, cbCrQP) : 0);

  // SAO and ALF use the slice lambdas. The CU encoders get the picture lambda when a worker
  // thread binds them to this picture.
  double dLambdas[MAX_NUM_COMP];
  double weights [MAX_NUM_COMP];
  EncCu::deriveComponentLambdas( *m_pcEncCfg, *slice, dLambda, iQP, dLambdas, weights );
  slice->setLambdas( dLambdas );
  m_picEncState.lambda = dLambda;
  m_picEncState.qp     = iQP;

  slice->sliceQp            = iQP;
  slice->chromaQpAdjEnabled = slice->pps->chromaQpOffsetListLen > 0;

  // Grain's I-slice deblocking: SVT-AV1-HDR's tune raises the loop-filter sharpness of key pictures, which
  // lowers the filter's edge-activity limit at high QP (intraBetaOffsetDiv2). Here: a lower beta
  // offset on I slices through the slice's deblocking override, tc as configured. AV1's sharpness is one value for
  // the picture's three planes: the chroma components' offsets move with luma's. (They must where the PPS carries no
  // chroma offsets of its own: the decoder then takes the slice's luma offset for chroma.) Film's alt-dlf replaces it:
  // within its level range (luma at most 10) the key pictures' sharpness changes no limit, and the two must not stack.
  if( m_pcEncCfg->m_psyTune.iDeblock && !m_pcEncCfg->m_psyTune.altDlf && slice->isIntra() && slice->pps->deblockingFilterOverrideEnabled
      && !slice->deblockingFilterDisable )
  {
    const int change = intraBetaOffsetDiv2( iQP, slice->deblockingFilterBetaOffsetDiv2[COMP_Y], LoopFilter::betaTable(), MAX_QP );
    if( change != 0 )
    {
      slice->deblockingFilterOverride = true;
      for( int comp = 0; comp < MAX_NUM_COMP; comp++ )
      {
        const int offset = std::max( -12, slice->deblockingFilterBetaOffsetDiv2[comp] + change );   // the syntax's lowest value
        slice->deblockingFilterBetaOffsetDiv2[comp] = slice->picHeader->deblockingFilterBetaOffsetDiv2[comp] = offset;
      }
    }
  }

  if( m_pcEncCfg->m_psyTune.altDlf && slice->pps->deblockingFilterOverrideEnabled && !slice->deblockingFilterDisable )
  {
    applyAltDlf( *slice );
  }
}

static constexpr int MAX_DEF_TL_QP_OFFSET = 5; // deeper temporal layers (GOP 64) use the last offset
static constexpr int highTL[MAX_DEF_TL_QP_OFFSET + 1] = { -1, 0, 0, 2, 4, 5 };

// The tune's TPL: the QP of the pictures nothing depends on, the QP cascade's QP of the highest
// temporal layer for the base QP. SVT-AV1-HDR's constant-quality mode gives those pictures the configured quantizer and
// every other picture a quantizer below it (rc_crf_cqp.c 281-304); here the same pictures keep the QP they have.
int EncSlice::getTuneLeafQP( const VVEncCfg& encCfg, int qp, const int lumaQpBDOffset )
{
  int leafQp = -lumaQpBDOffset;
  for( int i = 0; i < encCfg.m_GOPSize && i < VVENC_MAX_GOP; i++ )
  {
    GOPEntry entry;
    entry.setDefaultGOPEntry();
    entry.copyFromGopCfg( encCfg.m_GOPList[i] );
    entry.m_vtl = std::min( 5, entry.m_temporalId );
    leafQp = std::max( leafQp, getCascadeQP( encCfg, entry, false, qp, lumaQpBDOffset ) );
  }
  return leafQp;
}

// The picture QP before block QP offsets: the base QP plus the offset of the picture's temporal layer.
int EncSlice::getCascadeQP( const VVEncCfg& encCfg, const GOPEntry& gopEntry, const bool isIntra, int qp, const int lumaQpBDOffset )
{
  if (encCfg.m_usePerceptQPA)
  {
    const int tlayer = gopEntry.m_vtl;

    qp = (isIntra ? std::min (qp, ((qp - std::min (3, floorLog2 (encCfg.m_GOPSize) - 4/*TODO 3 with JVET-AC0149?*/)) * 15 + 3) >> 4) : highTL[std::min (tlayer, MAX_DEF_TL_QP_OFFSET)] + ((qp * (16 + std::min (2, tlayer))) >> 4) + 0/*TODO +-1?*/);
  }
  else if( isIntra )
  {
    qp += encCfg.m_intraQPOffset;
  }
  else
  {
    if( qp != -lumaQpBDOffset )
    {
      // adjust QP according to the QP offset for the GOP entry.
      qp += gopEntry.m_QPOffset;

      // adjust QP according to QPOffsetModel for the GOP entry.
      double dqpOffset = qp * gopEntry.m_QPOffsetModelScale + gopEntry.m_QPOffsetModelOffset + 0.5;
      int qpOffset = (int)floor( Clip3<double>( 0.0, 3.0, dqpOffset ) );
      qp += qpOffset;
    }
  }
  return qp;
}

double EncSlice::xGetQPForPicture( const Slice* slice )
{
  const int qp = xGetQPForPicture( slice, m_pcEncCfg->m_QP );

  if( m_pcEncCfg->m_QPFraction <= 0.0 || m_pcEncCfg->m_costMode == VVENC_COST_LOSSLESS_CODING )
  {
    return qp;
  }
  // With a fractional QP, interpolate linearly between the picture QPs of the two neighbouring integer QPs. The
  // per-picture QP rules (temporal layer scaling, offsets, clipping) are integer functions of the base QP, and the
  // interpolation keeps the result between them, so the rate moves smoothly from one integer QP to the next.
  const int qpNext = xGetQPForPicture( slice, m_pcEncCfg->m_QP + 1 );

  return qp + m_pcEncCfg->m_QPFraction * ( qpNext - qp );
}

int EncSlice::xGetQPForPicture( const Slice* slice, const int baseQP )
{
  const int lumaQpBDOffset = slice->sps->qpBDOffset[ CH_L ];
  int qp;

  if ( m_pcEncCfg->m_costMode == VVENC_COST_LOSSLESS_CODING )
  {
    qp = LOSSLESS_AND_MIXED_LOSSLESS_RD_COST_TEST_QP;
  }
  else
  {
    const bool hasBlockOffsets = m_pcEncCfg->hasBlockQpOffsets() && !slice->pic->m_picShared->m_ctuBimQpOffset.empty();
    // with CuTreePicStrength the CU tree's picture offset (m_picAuxQpOffset) takes the place of the QP cascade
    const bool picQpFromCuTree = m_pcEncCfg->m_cuTreePicScale > 0.0 && hasBlockOffsets;
    // the tune's TPL: SVT-AV1-HDR's picture QP, m_picAuxQpOffset below the QP of the pictures nothing
    // depends on (CuTree::xSetTplQps), takes the place of the QP cascade
    const bool picQpFromTpl = m_pcEncCfg->useTplQps() && hasBlockOffsets && slice->pic->m_picShared->m_tplAnalysed;
    qp = picQpFromTpl
           ? getTuneLeafQP( *m_pcEncCfg, baseQP + slice->pic->gopAdaptedQP, lumaQpBDOffset )
       : picQpFromCuTree
           ? baseQP + slice->pic->gopAdaptedQP
           : getCascadeQP( *m_pcEncCfg, *slice->pic->gopEntry, slice->isIntra(), baseQP + slice->pic->gopAdaptedQP, lumaQpBDOffset );

    if( hasBlockOffsets )
    {
      qp += slice->pic->m_picShared->m_picAuxQpOffset;
    }

    // An intra picture at a change of content (film credits: a new card) comes out of the dependency model little
    // reused, and would be coded coarser than the pictures that predict from it: never above the configured QP plus one.
    if( m_pcEncCfg->m_cuTreePicScale > 0.0 && hasBlockOffsets && slice->isIntra() && slice->pic->m_picShared->m_capIntraQp )
    {
      const int configuredQp = baseQP - ( m_pcEncCfg->m_QP - m_pcEncCfg->m_configuredQP ) + slice->pic->gopAdaptedQP;
      qp = std::min( qp, configuredQp + 1 );
    }

    // --luminance-qp-bias: Essential's luminance QP bias, after the picture's quantizer is set
    // (rc_crf_cqp.c 544-551), at constant QP as there (two-pass rate control adds it above the level
    // instead, xGetCuTreePicQpOffset)
    if( m_pcEncCfg->m_RCTargetBitrate == 0 )
    {
      qp += xLumaBiasQpDiff( slice, qp );
    }
  }
  qp = Clip3( -lumaQpBDOffset, MAX_QP, qp );
  return qp;
}

// --luminance-qp-bias: the QP change (<= 0) of Essential's luminance bias for a picture coded at qp
int EncSlice::xLumaBiasQpDiff( const Slice* slice, const int qp ) const
{
  const int lumaBias = m_pcEncCfg->m_psyTune.lumaBias;
  if( lumaBias <= 0 || slice->pic->avgLuma8 < 0 )
  {
    return 0;
  }
  // the bias only lowers the quantizer: Essential's clamp to index 1 would raise a QP that maps to index 0
  const int qIndex = av1QIndexOfVvcQp( qp );
  const int biased = std::min( qIndex, lumaBiasQIndex( qIndex, slice->pic->avgLuma8, slice->TLayer, lumaBias ) );
  return vvcQpDiffOfAv1QIndices( qIndex, biased );
}

// The QP that CuTreePicStrength or the tune's TPL adds to a picture above its level: the dependency model's picture
// offset, which takes the place of the QP cascade (CuTreePicStrength: with the cap of an I picture at a change of
// content; TPL: with the luma bias). 0 without either. levelQP: the rate control's QP of the picture in the final pass
// of two-pass rate control, else -1 (the offset is then that of the picture coded from baseQP, for the statistics).
int EncSlice::xGetCuTreePicQpOffset( const Slice* slice, const int baseQP, const int levelQP )
{
  const bool hasBlockOffsets = m_pcEncCfg->hasBlockQpOffsets() && !slice->pic->m_picShared->m_ctuBimQpOffset.empty();

  // The tune's TPL, two-pass rate control only: the one-pass look-ahead encoder runs with this config too and must
  // keep slice QPs in its statistics
  if( m_pcEncCfg->useTplQps() && m_pcEncCfg->m_RCNumPasses == 2 && hasBlockOffsets && m_pcEncCfg->m_costMode != VVENC_COST_LOSSLESS_CODING )
  {
    const int lumaQpBDOffset = slice->sps->qpBDOffset[ CH_L ];
    if( levelQP < 0 )
    {
      return xGetQPForPicture( slice, baseQP ) - getTuneLeafQP( *m_pcEncCfg, baseQP + slice->pic->gopAdaptedQP, lumaQpBDOffset );
    }
    // as xGetQPForPicture: the TPL offset below the leaf level, or for a picture the model did not analyse the
    // cascade's distance to the leaf level; then the luma bias at the QP so reached
    const int offset = slice->pic->m_picShared->m_tplAnalysed
                         ? slice->pic->m_picShared->m_picAuxQpOffset
                         : getCascadeQP( *m_pcEncCfg, *slice->pic->gopEntry, slice->isIntra(), m_pcEncCfg->m_QP, lumaQpBDOffset )
                             - getTuneLeafQP( *m_pcEncCfg, m_pcEncCfg->m_QP, lumaQpBDOffset ) + slice->pic->m_picShared->m_picAuxQpOffset;
    return offset + xLumaBiasQpDiff( slice, levelQP + offset );
  }

  if( m_pcEncCfg->m_cuTreePicScale <= 0.0 || !hasBlockOffsets || m_pcEncCfg->m_costMode == VVENC_COST_LOSSLESS_CODING )
  {
    return 0;
  }
  const int qpWithoutOffset = Clip3( -slice->sps->qpBDOffset[ CH_L ], MAX_QP, baseQP + slice->pic->gopAdaptedQP );

  return xGetQPForPicture( slice, baseQP ) - qpWithoutOffset;
}


double EncSlice::xCalculateLambda( const Slice* slice,
                                   const int    depth, // slice GOP hierarchical depth.
                                   const double refQP, // initial slice-level QP
                                   const double dQP,   // initial double-precision QP
                                         int&   iQP )  // returned integer QP.
{
  const GOPEntry &gopEntry = *(slice->pic->gopEntry);
  const int SHIFT_QP       = 12;
  const int temporalId     = gopEntry.m_temporalId;
  std::vector<double> intraLambdaModifiers;
  for ( int i = 0; i < VVENC_MAX_TLAYER; i++ )
  {
    if( m_pcEncCfg->m_adIntraLambdaModifier[i] != 0.0 ) intraLambdaModifiers.push_back( m_pcEncCfg->m_adIntraLambdaModifier[i] );
    else break;
  }

  int bitdepth_luma_qp_scale = 6
                               * (slice->sps->bitDepths[ CH_L ] - 8
                                  - DISTORTION_PRECISION_ADJUSTMENT(slice->sps->bitDepths[ CH_L ]));
  double qp_temp = dQP + bitdepth_luma_qp_scale - SHIFT_QP;
  // Case #1: I or P-slices (key-frame)
  double dQPFactor = gopEntry.m_QPFactor;
  if( slice->sliceType == VVENC_I_SLICE )
  {
    if (m_pcEncCfg->m_dIntraQpFactor>=0.0 && gopEntry.m_sliceType != 'I')
    {
      dQPFactor = m_pcEncCfg->m_dIntraQpFactor;
    }
    else
    {
      dQPFactor = 0.57;
      if( ! m_pcEncCfg->m_lambdaFromQPEnable )
      {
        const int NumberBFrames = ( m_pcEncCfg->m_GOPSize - 1 );
        const double dLambda_scale = 1.0 - Clip3( 0.0, 0.5, 0.05 * (double)NumberBFrames );
        dQPFactor *= dLambda_scale;
      }
    }
  }
  else if( m_pcEncCfg->m_lambdaFromQPEnable )
  {
    dQPFactor=0.57;
  }

  double dLambda = dQPFactor*pow( 2.0, qp_temp/3.0 );

  if( !(m_pcEncCfg->m_lambdaFromQPEnable) && depth>0 )
  {
    double qp_temp_ref = refQP + bitdepth_luma_qp_scale - SHIFT_QP;
    dLambda *= Clip3(2.00, 4.00, (qp_temp_ref / 6.0));   // (j == B_SLICE && p_cur_frm->layer != 0 )
  }

  // if hadamard is used in ME process
  if ( !m_pcEncCfg->m_bUseHADME && slice->sliceType != VVENC_I_SLICE )
  {
    dLambda *= 0.95;
  }

  double lambdaModifier;
  if( slice->sliceType != VVENC_I_SLICE || intraLambdaModifiers.empty())
  {
    lambdaModifier = m_pcEncCfg->m_adLambdaModifier[ temporalId ];
  }
  else
  {
    lambdaModifier = intraLambdaModifiers[ (temporalId < intraLambdaModifiers.size()) ? temporalId : (intraLambdaModifiers.size()-1) ];
  }
  dLambda *= lambdaModifier;

  iQP = Clip3( -slice->sps->qpBDOffset[ CH_L ], MAX_QP, (int) floor( dQP + 0.5 ) );

  if( m_pcEncCfg->m_DepQuantEnabled )
  {
    dLambda *= pow( 2.0, 0.25/3.0 ); // slight lambda adjustment for dependent quantization (due to different slope of quantizer)
  }

  // NOTE: the lambda modifiers that are sometimes applied later might be best always applied in here.
  return dLambda;
}


// ====================================================================================================================
// Public member functions
// ====================================================================================================================


/** \param pic   picture class
 */
void EncSlice::compressSlice( Picture* pic )
{
  PROFILER_SCOPE_AND_STAGE( 1, g_timeProfiler, P_COMPRESS_SLICE );
  CodingStructure& cs         = *pic->cs;
  Slice* const slice          = cs.slice;
  uint32_t  startCtuTsAddr    = slice->sliceMap.ctuAddrInSlice[0];
  uint32_t  boundingCtuTsAddr = pic->cs->pcv->sizeInCtus;

  cs.pcv      = slice->pps->pcv;
  cs.fracBits = 0;

  if( startCtuTsAddr == 0 )
  {
    cs.initStructData( slice->sliceQp );
  }

  for( auto* lnRsrc : m_TileLineEncRsrc )
  {
    lnRsrc->m_CABACEstimator    .initCtxModels( *slice );
    lnRsrc->m_SaoCABACEstimator .initCtxModels( *slice );
    lnRsrc->m_AlfCABACEstimator .initCtxModels( *slice );
    lnRsrc->m_AffineProfList    .resetAffineMVList();
    lnRsrc->m_BlkUniMvInfoBuffer.resetUniMvList();
    lnRsrc->m_CachedBvs         .resetIbcBvCand();

    if( slice->sps->saoEnabled && pic->useSAO )
    {
      lnRsrc->m_encSao          .initSlice( slice );
    }
  }

  if( slice->sps->fpelMmvd && !slice->picHeader->disFracMMVD )
  {
    slice->picHeader->disFracMMVD = ( pic->lwidth() * pic->lheight() > 1920 * 1080 ) ? true : false;
  }

  xProcessCtus( pic, startCtuTsAddr, boundingCtuTsAddr );
}

void setJointCbCrModes( CodingStructure& cs, const Position topLeftLuma, const Size sizeLuma )
{
  bool              sgnFlag = true;

  if( isChromaEnabled( cs.picture->chromaFormat) )
  {
    const CompArea  cbArea  = CompArea( COMP_Cb, cs.picture->chromaFormat, Area(topLeftLuma,sizeLuma), true );
    const CompArea  crArea  = CompArea( COMP_Cr, cs.picture->chromaFormat, Area(topLeftLuma,sizeLuma), true );

    const CPelBuf   orgCb   = cs.picture->getFilteredOrigBuffer().valid() ? cs.picture->getFiltOrigBuf( cbArea ): cs.picture->getOrigBuf( cbArea );
    const CPelBuf   orgCr   = cs.picture->getFilteredOrigBuffer().valid() ? cs.picture->getFiltOrigBuf( crArea ): cs.picture->getOrigBuf( crArea );
    const int       x0      = ( cbArea.x > 0 ? 0 : 1 );
    const int       y0      = ( cbArea.y > 0 ? 0 : 1 );
    const int       x1      = ( cbArea.x + cbArea.width  < cs.picture->Cb().width  ? cbArea.width  : cbArea.width  - 1 );
    const int       y1      = ( cbArea.y + cbArea.height < cs.picture->Cb().height ? cbArea.height : cbArea.height - 1 );
    const int       cbs     = orgCb.stride;
    const int       crs     = orgCr.stride;
    const Pel*      pCb     = orgCb.buf + y0 * cbs + x0;
    const Pel*      pCr     = orgCr.buf + y0 * crs + x0;

    // determine inter-chroma transform sign from correlation between high-pass filtered (i.e., zero-mean) Cb and Cr planes
    const int64_t   sumCbCr = g_pelBufOP.highPassCorrelation( pCb, cbs, pCr, crs, x1 - x0, y1 - y0, cs.sps->bitDepths[CH_C] );

    sgnFlag = ( sumCbCr < 0 );
  }

  cs.slice->picHeader->jointCbCrSign = sgnFlag;
}

struct CtuPos
{
  const int ctuPosX;
  const int ctuPosY;
  const int ctuRsAddr;

  CtuPos( int _x, int _y, int _a ) : ctuPosX( _x ), ctuPosY( _y ), ctuRsAddr( _a ) {}
};

class CtuTsIterator
{
  private:
    const CodingStructure& cs;
    const int        m_startTsAddr;
    const int        m_endTsAddr;
    std::vector<int> m_ctuAddrMap;
          int        m_ctuTsAddr;

  private:
    int getNextTsAddr( const int _tsAddr ) const
    {
      const PreCalcValues& pcv  = *cs.pcv;
      const int startSliceRsRow = m_startTsAddr / pcv.widthInCtus;
      const int startSliceRsCol = m_startTsAddr % pcv.widthInCtus;
      const int endSliceRsRow   = (m_endTsAddr - 1) / pcv.widthInCtus;
      const int endSliceRsCol   = (m_endTsAddr - 1) % pcv.widthInCtus;
            int ctuTsAddr = _tsAddr;
      CHECK( ctuTsAddr > m_endTsAddr, "error: array index out of bounds" );
      while( ctuTsAddr < m_endTsAddr )
      {
        ctuTsAddr++;
        const int ctuRsAddr = ctuTsAddr; 
        if( cs.slice->pps->rectSlice
            && ( (ctuRsAddr / pcv.widthInCtus) < startSliceRsRow
              || (ctuRsAddr / pcv.widthInCtus) > endSliceRsRow
              || (ctuRsAddr % pcv.widthInCtus) < startSliceRsCol
              || (ctuRsAddr % pcv.widthInCtus) > endSliceRsCol ) )
          continue;
        break;
      }
      return ctuTsAddr;
    }

    int mapAddr( const int _addr ) const
    {
      if( _addr < 0 )
        return _addr;
      if( _addr >= m_ctuAddrMap.size() )
        return _addr;
      return m_ctuAddrMap[ _addr ];
    }

  public:
    CtuTsIterator( const CodingStructure& _cs, int _s, int _e,       std::vector<int>& _m         ) : cs( _cs ), m_startTsAddr( _s ), m_endTsAddr( _e ), m_ctuAddrMap( _m ), m_ctuTsAddr( _s ) {}
    CtuTsIterator( const CodingStructure& _cs, int _s, int _e, bool _wpp                          ) : cs( _cs ), m_startTsAddr( _s ), m_endTsAddr( _e ),                     m_ctuTsAddr( _s ) { if( _wpp ) setWppPattern(); }
    CtuTsIterator( const CodingStructure& _cs, int _s, int _e, const std::vector<int>& _m         ) : cs( _cs ), m_startTsAddr( _s ), m_endTsAddr( _e ), m_ctuAddrMap( _m ), m_ctuTsAddr( _s ) {}
    CtuTsIterator( const CodingStructure& _cs, int _s, int _e, const std::vector<int>& _m, int _c ) : cs( _cs ), m_startTsAddr( _s ), m_endTsAddr( _e ), m_ctuAddrMap( _m ), m_ctuTsAddr( std::max( _s, _c ) ) {}
    CtuTsIterator( const CodingStructure& _cs, int _s, int _e, const std::vector<int>* _m, bool _wpp ) : cs( _cs ), m_startTsAddr( _s ), m_endTsAddr( _e ), m_ctuTsAddr( _s ) {  if( _wpp ) m_ctuAddrMap = *_m;  }

    virtual ~CtuTsIterator() { m_ctuAddrMap.clear(); }

    CtuTsIterator& operator++()                { m_ctuTsAddr = getNextTsAddr( m_ctuTsAddr ); return *this; }
    CtuTsIterator  operator++(int)             { auto retval = *this; ++(*this); return retval; }
    bool operator==(CtuTsIterator other) const { return m_ctuTsAddr == other.m_ctuTsAddr; }
    bool operator!=(CtuTsIterator other) const { return m_ctuTsAddr != other.m_ctuTsAddr; }
    CtuPos operator*()                   const { const int ctuRsAddr = mapAddr( m_ctuTsAddr );  return CtuPos( ctuRsAddr % cs.pcv->widthInCtus, ctuRsAddr / cs.pcv->widthInCtus, ctuRsAddr ); }

    CtuTsIterator begin() { return CtuTsIterator( cs, m_startTsAddr, m_endTsAddr, m_ctuAddrMap ); };
    CtuTsIterator end()   { return CtuTsIterator( cs, m_startTsAddr, m_endTsAddr, m_ctuAddrMap, m_endTsAddr ); };

    using iterator_category = std::forward_iterator_tag;
    using value_type        = int;
    using pointer           = int*;
    using reference         = int&;
    using difference_type   = ptrdiff_t;

    void setWppPattern()
    {
      const PreCalcValues& pcv = *cs.pcv;
      m_ctuAddrMap.resize( pcv.sizeInCtus, 0 );
      int addr = 0;
      for( int i = 1; i < pcv.sizeInCtus; i++ )
      {
        int x = addr % pcv.widthInCtus;
        int y = addr / pcv.widthInCtus;
        x -= 1;
        y += 1;
        if( x < 0 || y >= pcv.heightInCtus )
        {
          x += 1 + y;
          y  = 0;
        }
        if( x >= pcv.widthInCtus )
        {
          y += ( x - pcv.widthInCtus ) + 1;
          x  = pcv.widthInCtus - 1;
        }
        addr = y * pcv.widthInCtus + x;
        m_ctuAddrMap[ i ] = addr;
      }
    }
};

void EncSlice::saoDisabledRate( CodingStructure& cs, SAOBlkParam* reconParams )
{
  EncSampleAdaptiveOffset::disabledRate( cs, m_saoDisabledRate, reconParams, m_pcEncCfg->m_saoEncodingRate, m_pcEncCfg->m_saoEncodingRateChroma, m_pcEncCfg->m_internChromaFormat );
}

void EncSlice::finishCompressSlice( Picture* pic, Slice& slice )
{
  CodingStructure& cs = *pic->cs;

  // every CTU is encoded: nothing reads the line bottoms any more, and this slice encoder will keep the next picture's
  pic->m_ctuLineBottoms = nullptr;

  // finalize
  if( slice.sps->saoEnabled && pic->useSAO )
  {
    // store disabled statistics
    if( !m_pcEncCfg->m_numThreads )
      saoDisabledRate( cs, &m_saoReconParams[ 0 ] );

    // set slice header flags
    CHECK( m_saoEnabled[ COMP_Cb ] != m_saoEnabled[ COMP_Cr ], "Unspecified error");
    for( auto s : pic->slices )
    {
      s->saoEnabled[ CH_L ] = m_saoEnabled[ COMP_Y  ];
      s->saoEnabled[ CH_C ] = m_saoEnabled[ COMP_Cb ];
    }
  }
}

void EncSlice::xProcessCtus( Picture* pic, const unsigned startCtuTsAddr, const unsigned boundingCtuTsAddr )
{
  PROFILER_SCOPE_TOP_LEVEL_EXT( 1, g_timeProfiler, P_IGNORE, pic->cs );
  CodingStructure& cs      = *pic->cs;
  Slice&           slice   = *cs.slice;
  const PreCalcValues& pcv = *cs.pcv;

  // initialization
  if( slice.sps->jointCbCr )
  {
    setJointCbCrModes( cs, Position(0, 0), cs.area.lumaSize() );
  }

  if( slice.sps->saoEnabled && pic->useSAO )
  {
    // check SAO enabled or disabled
    EncSampleAdaptiveOffset::decidePicParams( cs, m_saoDisabledRate, m_saoEnabled, m_pcEncCfg->m_saoEncodingRate, m_pcEncCfg->m_saoEncodingRateChroma, m_pcEncCfg->m_internChromaFormat );

    m_saoAllDisabled = true;
    for( int compIdx = 0; compIdx < getNumberValidComponents( pcv.chrFormat ); compIdx++ )
    {
      m_saoAllDisabled &= ! m_saoEnabled[ compIdx ];
    }

    std::fill( m_saoReconParams.begin(), m_saoReconParams.end(), SAOBlkParam() );
  }
  else
  {
    m_saoAllDisabled = true;
  }

  if( slice.sps->alfEnabled )
  {
    m_pALF->initEncProcess( slice );
  }

  std::fill( m_processStates.begin(), m_processStates.end(), CTU_ENCODE );

  // fill encoder parameter list
  int idx = 0;
  const std::vector<int> base = slice.sliceMap.ctuAddrInSlice;
  auto ctuIter = CtuTsIterator( cs, startCtuTsAddr, boundingCtuTsAddr, &m_ctuAddrMap, m_pcEncCfg->m_numThreads > 0 );
  for( auto ctuPos : ctuIter )
  {
    ctuEncParams[ idx ].pic       = pic;
    ctuEncParams[ idx ].encSlice  = this;
    ctuEncParams[ idx ].ctuRsAddr = ctuPos.ctuRsAddr;
    ctuEncParams[ idx ].ctuPosX   = ctuPos.ctuPosX;
    ctuEncParams[ idx ].ctuPosY   = ctuPos.ctuPosY;
    ctuEncParams[ idx ].ctuArea   = UnitArea( pic->chromaFormat, slice.pps->pcv->getCtuArea( ctuPos.ctuPosX, ctuPos.ctuPosY ) );

    if( m_pcEncCfg->m_numThreads > 0 )
    {
      ctuEncParams[idx].tileLineResIdx = slice.pps->getTileLineId( ctuPos.ctuPosX, ctuPos.ctuPosY );
    }
    else
    {
      ctuEncParams[idx].tileLineResIdx = 0;
    }
    idx++;
  }

  //for( int i = 0; i < idx; i++ )
  //{
  //  for( int j = i; j < idx; j++ )
  //  {
  //    if( ctuEncParams[i].tileLineResIdx != ctuEncParams[j].tileLineResIdx ) continue;
  //
  //    CHECK( ctuEncParams[i].ctuPosY != ctuEncParams[j].ctuPosY, "Not the same CTU line!" );
  //    CHECK( slice.pps->getTileIdx( ctuEncParams[i].ctuPosX, ctuEncParams[i].ctuPosY ) != slice.pps->getTileIdx( ctuEncParams[j].ctuPosX, ctuEncParams[j].ctuPosY ), "Not the same tile!" );
  //  }
  //}

  CHECK( idx != pcv.sizeInCtus, "array index out of bounds" );

  // process ctu's until last ctu is done
  if( m_pcEncCfg->m_numThreads > 0 )
  {
    // the picture started first gets free threads first: it frees its picture encoder soonest for the next ready picture
    const int64_t taskPriority = 1 + pic->encStartOrder;
    for( auto& ctuEncParam : ctuEncParams )
    {
      m_threadPool->addBarrierTask( EncSlice::xProcessCtuTask<false>,
                                    &ctuEncParam,
                                    m_ctuTasksDoneCounter,
                                    nullptr,
                                    {},
                                    EncSlice::xProcessCtuTask<true>,
                                    taskPriority );
    }
  }
  else
  {
    do
    {
      for( auto& ctuEncParam : ctuEncParams )
      {
        if( m_processStates[ctuEncParam.ctuRsAddr] != PROCESS_DONE )
          EncSlice::xProcessCtuTask<false>( 0, &ctuEncParam );
      }
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == SAO_FILTER && m_processStates[ boundingCtuTsAddr - 1 ] == SAO_FILTER, D_REC_CB_LUMA_LF,   cs, cs.getRecoBuf(), COMP_Y  );
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == SAO_FILTER && m_processStates[ boundingCtuTsAddr - 1 ] == SAO_FILTER, D_REC_CB_CHROMA_LF, cs, cs.getRecoBuf(), COMP_Cb );
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == SAO_FILTER && m_processStates[ boundingCtuTsAddr - 1 ] == SAO_FILTER, D_REC_CB_CHROMA_LF, cs, cs.getRecoBuf(), COMP_Cr );
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == ALF_GET_STATISTICS && m_processStates[ boundingCtuTsAddr - 1 ] == ALF_GET_STATISTICS, D_REC_CB_LUMA_SAO,   cs, cs.getRecoBuf(), COMP_Y  );
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == ALF_GET_STATISTICS && m_processStates[ boundingCtuTsAddr - 1 ] == ALF_GET_STATISTICS, D_REC_CB_CHROMA_SAO, cs, cs.getRecoBuf(), COMP_Cb );
      DTRACE_PIC_COMP_COND( m_processStates[ 0 ] == ALF_GET_STATISTICS && m_processStates[ boundingCtuTsAddr - 1 ] == ALF_GET_STATISTICS, D_REC_CB_CHROMA_SAO, cs, cs.getRecoBuf(), COMP_Cr );
    }
    while( m_processStates[ boundingCtuTsAddr - 1 ] != PROCESS_DONE );
  }
}

inline bool checkCtuTaskNbTop( const PPS& pps, const int& ctuPosX, const int& ctuPosY, const int& ctuRsAddr, const ProcessCtuState* processStates, const TaskType tskType, bool override = false )
{
  return ctuPosY > 0 && ( override || pps.canFilterCtuBdry( ctuPosX, ctuPosY, 0, -1 ) ) && processStates[ ctuRsAddr - pps.pcv->widthInCtus ] <= tskType;
}

inline bool checkCtuTaskNbBot( const PPS& pps, const int& ctuPosX, const int& ctuPosY, const int& ctuRsAddr, const ProcessCtuState* processStates, const TaskType tskType, bool override = false )
{
  return ctuPosY + 1 < pps.pcv->heightInCtus && ( override || pps.canFilterCtuBdry( ctuPosX, ctuPosY, 0, 1 ) ) && processStates[ ctuRsAddr     + pps.pcv->widthInCtus ] <= tskType;
}

inline bool checkCtuTaskNbRgt( const PPS& pps, const int& ctuPosX, const int& ctuPosY, const int& ctuRsAddr, const ProcessCtuState* processStates, const TaskType tskType, bool override = false )
{
  return ctuPosX + 1 < pps.pcv->widthInCtus && ( override || pps.canFilterCtuBdry( ctuPosX, ctuPosY, 1, 0 ) ) && processStates[ ctuRsAddr + 1 ] <= tskType;
}

inline bool checkCtuTaskNbTopRgt( const PPS& pps, const int& ctuPosX, const int& ctuPosY, const int& ctuRsAddr, const ProcessCtuState* processStates, const TaskType tskType, bool override = false )
{
  return ctuPosY > 0 && ctuPosX + 1 < pps.pcv->widthInCtus && ( override || pps.canFilterCtuBdry( ctuPosX, ctuPosY, 1, -1 ) ) && processStates[ ctuRsAddr - pps.pcv->widthInCtus + 1 ] <= tskType;
}

inline bool checkCtuTaskNbBotRgt( const PPS& pps, const int& ctuPosX, const int& ctuPosY, const int& ctuRsAddr, const ProcessCtuState* processStates, const TaskType tskType, const int rightOffset = 1, bool override = false )
{
  return ctuPosX + rightOffset < pps.pcv->widthInCtus && ctuPosY + 1 < pps.pcv->heightInCtus && ( override || pps.canFilterCtuBdry( ctuPosX, ctuPosY, rightOffset, 1 ) ) && processStates[ ctuRsAddr + rightOffset + pps.pcv->widthInCtus ] <= tskType;
}

// With IFP, below the derivation lines the CCALF statistics are read only by selectCcAlfFilterForCtuLine. They are unused
// once the derivation has turned CCALF off for Cb and Cr, and are skipped then.
bool EncSlice::xCcAlfStatsUnused( const ProcessCtuState* processStates, const int ctuRsAddr ) const
{
  if( !m_pcEncCfg->m_ifpLines )
    return false;
  // above the derivation lines the statistics feed the derivation; below them they are needed until its decision is known
  if( ctuRsAddr <= (int)m_ccalfDeriveCtu || processStates[ m_ccalfDeriveCtu ] < CCALF_RECONSTRUCT )
    return false;
  // the flags are final here: the derivation task sets them before its atomic state store to CCALF_RECONSTRUCT
  const CcAlfFilterParam& ccAlfParam = m_pALF->getCcAlfFilterParam();
  return !ccAlfParam.ccAlfFilterEnabled[COMP_Cb - 1] && !ccAlfParam.ccAlfFilterEnabled[COMP_Cr - 1];
}

template<bool checkReadyState>
bool EncSlice::xProcessCtuTask( int threadIdx, void* taskParam )
{
  CtuEncParam* ctuEncParam       = static_cast<CtuEncParam*>( taskParam );
  Picture* pic                   = ctuEncParam->pic;
  EncSlice* encSlice             = ctuEncParam->encSlice;
  CodingStructure& cs            = *pic->cs;
  Slice&           slice         = *cs.slice;
  const PPS&       pps           = *slice.pps;
  const PreCalcValues& pcv       = *cs.pcv;
  const int ctuRsAddr            = ctuEncParam->ctuRsAddr;
  const int ctuPosX              = ctuEncParam->ctuPosX;
  const int ctuPosY              = ctuEncParam->ctuPosY;
  const int x                    = ctuPosX << pcv.maxCUSizeLog2;
  const int y                    = ctuPosY << pcv.maxCUSizeLog2;
  const int width                = std::min( pcv.maxCUSize, pcv.lumaWidth  - x );
  const int height               = std::min( pcv.maxCUSize, pcv.lumaHeight - y );
  const int ctuStride            = pcv.widthInCtus;
  const int lineIdx              = ctuEncParam->tileLineResIdx;
  ProcessCtuState* processStates = encSlice->m_processStates.data();
  const UnitArea& ctuArea        = ctuEncParam->ctuArea;
  const bool wppSyncEnabled      = cs.sps->entropyCodingSyncEnabled;
  const TaskType currState       = processStates[ ctuRsAddr ];
  const unsigned syncLines       = encSlice->m_pcEncCfg->m_ifpLines;

  DTRACE_UPDATE( g_trace_ctx, std::make_pair( "poc", cs.slice->poc ) );
  DTRACE_UPDATE( g_trace_ctx, std::make_pair( "ctu", ctuRsAddr ) );
  DTRACE_UPDATE( g_trace_ctx, std::make_pair( "final", processStates[ ctuRsAddr ] == CTU_ENCODE ? 0 : 1 ) );

  // process ctu's line wise from left to right
  const bool tileParallel = encSlice->m_pcEncCfg->m_tileParallelCtuEnc;
  if( tileParallel && currState == CTU_ENCODE && ctuPosX > 0 && slice.pps->getTileIdx( ctuPosX, ctuPosY ) != slice.pps->getTileIdx( ctuPosX - 1, ctuPosY ) )
    ; // for CTU_ENCODE on tile boundaries, allow parallel processing of tiles
  else if( ctuPosX > 0 && processStates[ ctuRsAddr - 1 ] <= currState && currState < PROCESS_DONE )
    return false;

  switch( currState )
  {
    // encode
    case CTU_ENCODE:
      {
        // CTU line-wise inter-frame parallel processing synchronization
        if( syncLines )
        {
          const bool lineStart = ctuPosX == 0 || ( tileParallel && slice.pps->getTileIdx( ctuPosX, ctuPosY ) != slice.pps->getTileIdx( ctuPosX - 1, ctuPosY ) );
          if( lineStart && !refPicCtuLineReady( slice, ctuPosY + (int)syncLines, pcv ) )
          {
            return false;
          }
        }

        // general wpp conditions, top and top-right ctu have to be encoded
        if( encSlice->m_pcEncCfg->m_tileParallelCtuEnc && ctuPosY > 0 && slice.pps->getTileIdx( ctuPosX, ctuPosY ) != slice.pps->getTileIdx( ctuPosX, ctuPosY - 1 ) )
          ; // allow parallel processing of CTU-encoding on independent tiles
        else if( ctuPosY > 0                                  && processStates[ ctuRsAddr - ctuStride     ] <= CTU_ENCODE )
          return false;
        else if( ctuPosY > 0 && ctuPosX + 1 < pcv.widthInCtus && processStates[ ctuRsAddr - ctuStride + 1 ] <= CTU_ENCODE && !wppSyncEnabled )
          return false;
        
        if( checkReadyState )
          return true;

#ifdef TRACE_ENABLE_ITT
        std::stringstream ss;
        ss << "Encode_" << slice.poc << "_CTU_" << ctuPosY << "_" << ctuPosX;
        __itt_string_handle* itt_handle_ctuEncode = __itt_string_handle_create( ss.str().c_str() );
#endif
        ITT_TASKSTART( itt_domain_encode, itt_handle_ctuEncode );

        TileLineEncRsrc* lineEncRsrc = encSlice->m_TileLineEncRsrc[ lineIdx ];
        PerThreadRsrc* taskRsrc      = &encSlice->m_threadRsrc->get( threadIdx );
        EncCu& encCu                 = taskRsrc->m_encCu;

        encCu.bindToPicture( encSlice->m_picEncState );
        encCu.setCtuEncRsrc( &lineEncRsrc->m_CABACEstimator, &taskRsrc->m_CtxCache, &lineEncRsrc->m_ReuseUniMv, &lineEncRsrc->m_BlkUniMvInfoBuffer, &lineEncRsrc->m_AffineProfList, &lineEncRsrc->m_CachedBvs );
        encCu.encodeCtu( pic, lineEncRsrc->m_prevQp, ctuPosX, ctuPosY );

        // cleanup line memory when last ctu in line done to reduce overall memory consumption
        if( encSlice->m_pcEncCfg->m_ensureWppBitEqual && ( ctuPosX == pcv.widthInCtus - 1 || slice.pps->getTileIdx( ctuPosX, ctuPosY ) != slice.pps->getTileIdx( ctuPosX + 1, ctuPosY ) ) )
        {
          lineEncRsrc->m_AffineProfList    .resetAffineMVList();
          lineEncRsrc->m_BlkUniMvInfoBuffer.resetUniMvList();
          lineEncRsrc->m_ReuseUniMv        .resetReusedUniMvs();
          lineEncRsrc->m_CachedBvs         .resetIbcBvCand();
        }

        // the line below reads these rows unfiltered (Picture::getRecoAboveCtuTop), and deblocking may start before it does
        if( ctuPosY + 1 < pcv.heightInCtus )
        {
          pic->keepCtuBottomRows( ctuArea );
        }

        DTRACE_UPDATE( g_trace_ctx, std::make_pair( "final", 1 ) );
        ITT_TASKEND( itt_domain_encode, itt_handle_ctuEncode );

        processStates[ ctuRsAddr ] = LF_VER;
      }
      break;

    // vertical loopfilter
    case LF_VER:
      {
        // clip check to right tile border (CTU_ENCODE pre-processing delay due to IBC)
        const int tileCol = slice.pps->ctuToTileCol[ctuPosX];
        const int lastCtuPosXInTile = slice.pps->tileColBd[tileCol] + slice.pps->tileColWidth[tileCol] - 1;
        const int checkRight = std::min<int>( encSlice->m_ctuEncDelay, lastCtuPosXInTile - ctuPosX );

        const bool hasTiles = encSlice->m_pcEncCfg->m_tileParallelCtuEnc && slice.pps->getNumTiles() > 1;

        // need to check line above bcs of tiling, which allows CTU_ENCODE to run independently across tiles
        if( hasTiles )
        {
          if( ctuPosY > 0 )
          {
            for( int i = -!!ctuPosX; i <= checkRight; i++ )
              if( pps.canFilterCtuBdry( ctuPosX, ctuPosY, i, -1 ) && processStates[ctuRsAddr - ctuStride + i] <= CTU_ENCODE )
                return false;
          }
        }
        
        // ensure all surrounding ctu's are encoded (intra pred requires non-reshaped and unfiltered residual, IBC requires unfiltered samples too)
        // check right with max offset (due to WPP condition above, this implies top-right has been already encoded)
        for( int i = hasTiles ? -!!ctuPosX : checkRight; i <= checkRight; i++ )
          if( pps.canFilterCtuBdry( ctuPosX, ctuPosY, i, 0 ) && processStates[ctuRsAddr + i] <= CTU_ENCODE )
            return false;

        // No wait for the line below: it reads the unfiltered rows above it from the kept CTU bottoms (keepCtuBottomRows).
        // IBC reads far deeper into the unfiltered picture, so with IBC the bottom right CTU (1 CTU delay) must be encoded
        // first; at the right picture border this checks the bottom CTU.
        if( pic->useIBC )
        {
          const int checkBottomRight = std::min<int>( 1, lastCtuPosXInTile - ctuPosX );
          if( checkCtuTaskNbBotRgt( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, CTU_ENCODE, checkBottomRight ) )
            return false;
        }

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_rspLfVer );

        // loopfilter
        if( !cs.pps->deblockingFilterControlPresent || !cs.pps->deblockingFilterDisabled || cs.pps->deblockingFilterOverrideEnabled )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_DEBLOCK_FILTER, &cs, CH_L );
          // calculate filter strengths
          encSlice->m_pLoopFilter->calcFilterStrengthsCTU( cs, ctuArea, true );

          // vertical filter
          PelUnitBuf reco = cs.picture->getRecoBuf();
          encSlice->m_pLoopFilter->xDeblockArea<EDGE_VER>( cs, ctuArea, MAX_NUM_CH, reco );
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_rspLfVer );

        processStates[ ctuRsAddr ] = LF_HOR;
      }
      break;

    // horizontal loopfilter
    case LF_HOR:
      {
        // ensure horizontal ordering (from top to bottom)
        if( checkCtuTaskNbTop   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, LF_HOR ) )         
          return false;

        // ensure vertical loop filter of neighbor ctu's will not modify current residual
        // check top, top-right and right ctu
        // (top, top-right checked implicitly due to ordering check above)
        if( checkCtuTaskNbRgt   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, LF_VER ) )
          return false;

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_lfHor );

        if( !cs.pps->deblockingFilterControlPresent || !cs.pps->deblockingFilterDisabled || cs.pps->deblockingFilterOverrideEnabled )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_DEBLOCK_FILTER, &cs, CH_L );
          PelUnitBuf reco = cs.picture->getRecoBuf();
          encSlice->m_pLoopFilter->xDeblockArea<EDGE_HOR>( cs, ctuArea, MAX_NUM_CH, reco );
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_lfHor );

        processStates[ ctuRsAddr ] = SAO_FILTER;
      }
      break;

    // SAO filter
    case SAO_FILTER:
      {
        // general wpp conditions, top and top-right ctu have to be filtered
        if( checkCtuTaskNbTop   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, SAO_FILTER, true ) ) return false;
        if( checkCtuTaskNbTopRgt( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, SAO_FILTER, true ) ) return false;

        // ensure loop filter of neighbor ctu's will not modify current residual
        // sao processing dependents on +1 pixel to each side
        // due to wpp condition above, only right, bottom and bottom-right ctu have to be checked
        if( checkCtuTaskNbRgt   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, LF_HOR,    true ) ) return false;
        if( checkCtuTaskNbBot   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, LF_HOR,    true ) ) return false;
        if( checkCtuTaskNbBotRgt( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, LF_HOR, 1, true ) ) return false;

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_sao );

        // SAO filter
        if( slice.sps->saoEnabled && pic->useSAO )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_SAO, &cs, CH_L );
          TileLineEncRsrc* lineEncRsrc    = encSlice->m_TileLineEncRsrc[ lineIdx ];
          PerThreadRsrc* taskRsrc         = &encSlice->m_threadRsrc->get( threadIdx );
          EncSampleAdaptiveOffset& encSao = lineEncRsrc->m_encSao;

          encSao.setCtuEncRsrc( &lineEncRsrc->m_SaoCABACEstimator, &taskRsrc->m_CtxCache, &taskRsrc->m_saoCtuBuf );
          encSao.loadCtuPreSao( cs, ctuArea, ctuPosY, encSlice->m_saoPreFilterEdges );
          encSao.getCtuStatistics( cs, encSlice->m_saoStatData, ctuArea, ctuRsAddr );
          encSao.decideCtuParams( cs, encSlice->m_saoStatData, encSlice->m_saoEnabled, encSlice->m_saoAllDisabled, ctuArea, ctuRsAddr, &encSlice->m_saoReconParams[ 0 ], cs.picture->getSAO() );
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        // ALF border extension
        if( cs.sps->alfEnabled )
        {
          // we have to do some kind of position aware boundary padding
          // it's done here because the conditions are readable
          PelUnitBuf recoBuf = cs.picture->getRecoBuf();
          const int fltSize  = ( MAX_ALF_FILTER_LENGTH + 1 ) >> 1;
          const int xL       = ( ctuPosX == 0 )                 ? ( x-fltSize       ) : ( x );
          const int xR       = ( ctuPosX+1 == pcv.widthInCtus ) ? ( x+width+fltSize ) : ( x+width );

          if( ctuPosX == 0 )                  recoBuf.extendBorderPelLft( y, height, fltSize );
          if( ctuPosX+1 == pcv.widthInCtus )  recoBuf.extendBorderPelRgt( y, height, fltSize );
          if( ctuPosY == 0 )                  recoBuf.extendBorderPelTop( xL, xR-xL, fltSize );
          if( ctuPosY+1 == pcv.heightInCtus ) recoBuf.extendBorderPelBot( xL, xR-xL, fltSize );

          encSlice->m_pALF->copyCTUforALF(cs, ctuPosX, ctuPosY);
        }

        // The motion of the CTU is final, and so is its DMVR refinement, which only temporal motion vector
        // prediction uses.
        if( cs.hasColocatedMotionBuf() )
        {
          CS::setColocatedMotionCTU( cs, ctuPosX, ctuPosY, slice.sps->DMVR && !slice.picHeader->disDmvrFlag );
        }
        ITT_TASKEND( itt_domain_encode, itt_handle_sao );

        const int tileCol = slice.pps->ctuToTileCol[ctuPosX];
        const int lastCtuColInTileRow = slice.pps->tileColBd[tileCol] + slice.pps->tileColWidth[tileCol] - 1;
        if( ctuPosX == lastCtuColInTileRow )
        {
          processStates[ctuRsAddr] = ALF_GET_STATISTICS;
        }
        else
        {
          processStates[ctuRsAddr] = PROCESS_DONE;
          return true;
        }
      }
      break;

    case ALF_GET_STATISTICS:
      {
        // ensure all surrounding ctu's are filtered (ALF will use pixels of adjacent CTU's)
        // due to wpp condition above in SAO_FILTER, only right, bottom and bottom-right ctu have to be checked
        if( checkCtuTaskNbRgt   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, SAO_FILTER ) ) return false;
        if( checkCtuTaskNbBot   ( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, SAO_FILTER ) ) return false;
        if( checkCtuTaskNbBotRgt( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, SAO_FILTER ) ) return false;

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_alf_stat );

        // ALF pre-processing
        if( slice.sps->alfEnabled )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_ALF, &cs, CH_L );
          PelUnitBuf recoBuf = cs.picture->getRecoBuf();
          const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
          for( int ctu = firstCtuInRow; ctu <= ctuRsAddr; ctu++ )
          {
            encSlice->m_pALF->getStatisticsCTU( *cs.picture, cs, recoBuf, ctu, encSlice->m_threadRsrc->get( threadIdx ).m_alfTempCtuBuf );
          }
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_alf_stat );

        // start alf filter derivation either for a sub-set of CTUs (syncLines mode) or for the whole picture (regular mode)
        const unsigned deriveFilterCtu = encSlice->m_alfDeriveCtu;
        processStates[ctuRsAddr] = (ctuRsAddr < deriveFilterCtu) ? ALF_RECONSTRUCT: ALF_DERIVE_FILTER;
      }
      break;

    case ALF_DERIVE_FILTER:
      {
        const unsigned deriveFilterCtu = encSlice->m_alfDeriveCtu;
        if( ctuRsAddr == deriveFilterCtu )
        {
          // ensure statistics from all previous ctu's have been collected
          int numCheckLines = deriveFilterCtu / pcv.widthInCtus + 1;
          for( int y = 0; y < numCheckLines; y++ )
          {
            for( int tileCol = 0; tileCol < slice.pps->numTileCols; tileCol++ )
            {
              const int lastCtuInTileRow = y * pcv.widthInCtus + slice.pps->tileColBd[tileCol] + slice.pps->tileColWidth[tileCol] - 1;
              if( processStates[lastCtuInTileRow] <= ALF_GET_STATISTICS )
                return false;
            }
          }
        }
        else if( syncLines )
        {
          // ALF bitstream coding dependency for the sub-sequent ctu-lines
          if( processStates[deriveFilterCtu] < ALF_RECONSTRUCT || checkCtuTaskNbTop( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, ALF_DERIVE_FILTER ) ) 
            return false;
        }
        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_alf_derive );
        // ALF post-processing
        if( slice.sps->alfEnabled )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_ALF, &cs, CH_L );
          if( ctuRsAddr == deriveFilterCtu )
          {
            encSlice->m_pALF->initDerivation( slice );
            encSlice->m_pALF->deriveFilter( *cs.picture, cs, slice.getLambdas(), deriveFilterCtu + 1 );
            encSlice->m_pALF->reconstructCoeffAPSs( cs, cs.slice->alfEnabled[COMP_Y], cs.slice->alfEnabled[COMP_Cb] || cs.slice->alfEnabled[COMP_Cr], false );
          }
          else if( syncLines )
          {
            // in sync lines mode: derive/select filter for the remaining lines
            TileLineEncRsrc* lineEncRsrc = encSlice->m_TileLineEncRsrc[ lineIdx ];
            PerThreadRsrc*   taskRsrc    = &encSlice->m_threadRsrc->get( threadIdx );
            const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
            for(int ctu = firstCtuInRow; ctu <= ctuRsAddr; ctu++)
            {
              encSlice->m_pALF->selectFilterForCTU( cs, &lineEncRsrc->m_AlfCABACEstimator, &taskRsrc->m_CtxCache, ctu );
            }
          }
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_alf_derive );
        processStates[ ctuRsAddr ] = ALF_RECONSTRUCT;
      }
      break;

    case ALF_RECONSTRUCT:
      {
        // start alf filter derivation either for a sub-set of CTUs (syncLines mode) or for the whole picture (regular mode)
        const unsigned deriveFilterCtu = encSlice->m_alfDeriveCtu;
        if( processStates[deriveFilterCtu] < ALF_RECONSTRUCT )
          return false;
        else if( syncLines && ctuRsAddr > deriveFilterCtu && encSlice->m_pALF->getAsuHeightInCtus() > 1 )
        {
          const int asuHeightInCtus = encSlice->m_pALF->getAsuHeightInCtus();
          const int botCtuLineInAsu = std::min( (( ctuPosY & ( ~(asuHeightInCtus - 1) ) ) + asuHeightInCtus - 1), (int)pcv.heightInCtus - 1 );
          if( processStates[botCtuLineInAsu * ctuStride + ctuPosX] < ALF_RECONSTRUCT ) 
            return false;
        }

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_alf_recon );

        if( slice.sps->alfEnabled )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_ALF, &cs, CH_L );
          const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
          for( int ctu = firstCtuInRow; ctu <= ctuRsAddr; ctu++ )
          {
            encSlice->m_pALF->reconstructCTU_MT( *cs.picture, cs, ctu, encSlice->m_threadRsrc->get( threadIdx ).m_alfTempCtuBuf );
          }
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_alf_recon );
        processStates[ctuRsAddr] = CCALF_GET_STATISTICS;
        // neighbours waiting for this state may run now, while this task goes on with the next stage
        if( encSlice->m_threadPool )
        {
          encSlice->m_threadPool->signalProgress();
        }
      }
      // dont break, no additional deps, can continue straigt away!
      //break;

    case CCALF_GET_STATISTICS:
      {
        // No wait for the lines above and below: the statistics read their luma from the pre-ALF copy, complete since
        // ALF_GET_STATISTICS waited for SAO below, and their chroma only inside this line
        if( checkReadyState )
          return true;

        const bool statsUnused = encSlice->xCcAlfStatsUnused( processStates, ctuRsAddr );

        ITT_TASKSTART( itt_domain_encode, itt_handle_ccalf_stat );

        // ALF pre-processing
        if( slice.sps->ccalfEnabled && !statsUnused )
        {
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_ALF, &cs, CH_L);
          const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
          for( int ctu = firstCtuInRow; ctu <= ctuRsAddr; ctu++ )
          {
            encSlice->m_pALF->deriveStatsForCcAlfFilteringCTU( cs, ctu, encSlice->m_threadRsrc->get( threadIdx ).m_alfTempCtuBuf );
          }
          PROFILER_EXT_ACCUM_AND_START_NEW_SET( 1, _TPROF, P_IGNORE, &cs, CH_L );
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_ccalf_stat );

        // start alf filter derivation either for a sub-set of CTUs (syncLines mode) or for the whole picture (regular mode)
        processStates[ctuRsAddr] = (ctuRsAddr < encSlice->m_ccalfDeriveCtu) ? CCALF_RECONSTRUCT: CCALF_DERIVE_FILTER;
      }
      break;

    case CCALF_DERIVE_FILTER:
      {
        // synchronization dependencies
        const unsigned deriveFilterCtu = encSlice->m_ccalfDeriveCtu;
        if( ctuRsAddr == deriveFilterCtu )
        {
          // ensure statistics from all previous ctu's have been collected
          int numCheckLines = deriveFilterCtu / pcv.widthInCtus + 1;
          for( int y = 0; y < numCheckLines; y++ )
          {
            for( int tileCol = 0; tileCol < slice.pps->numTileCols; tileCol++ )
            {
              const int lastCtuInTileRow = y * pcv.widthInCtus + slice.pps->tileColBd[tileCol] + slice.pps->tileColWidth[tileCol] - 1;
              if( processStates[lastCtuInTileRow] <= CCALF_GET_STATISTICS )
                return false;
            }
          }
        }
        else if( syncLines )
        {
          // ALF bitstream coding dependency for the sub-sequent CTU-lines
          if( processStates[deriveFilterCtu] < CCALF_RECONSTRUCT || checkCtuTaskNbTop( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, CCALF_DERIVE_FILTER ) ) 
            return false;
        }
        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_ccalf_derive );

        // start task
        if( slice.sps->ccalfEnabled )
        {
          if( ctuRsAddr == deriveFilterCtu )
          {
            encSlice->m_pALF->deriveCcAlfFilter( *cs.picture, cs, encSlice->m_ccalfDeriveCtu + 1 );
          }
          else if( syncLines )
          {
            // in sync lines mode: derive/select filter for the remaining lines
            TileLineEncRsrc* lineEncRsrc = encSlice->m_TileLineEncRsrc[ lineIdx ];
            PerThreadRsrc*   taskRsrc    = &encSlice->m_threadRsrc->get( threadIdx );
            const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
            encSlice->m_pALF->selectCcAlfFilterForCtuLine( cs, COMP_Cb, cs.getRecoBuf(), &lineEncRsrc->m_AlfCABACEstimator, &taskRsrc->m_CtxCache, firstCtuInRow, ctuRsAddr );
            encSlice->m_pALF->selectCcAlfFilterForCtuLine( cs, COMP_Cr, cs.getRecoBuf(), &lineEncRsrc->m_AlfCABACEstimator, &taskRsrc->m_CtxCache, firstCtuInRow, ctuRsAddr );
          }
        }
        ITT_TASKEND( itt_domain_encode, itt_handle_ccalf_derive );

        // IFP: the ALF filters (derived before, at ALF_DERIVE_FILTER) and the CC-ALF filters are final now
        if( ctuRsAddr == deriveFilterCtu && syncLines && encSlice->m_alfFiltersDerived )
        {
          encSlice->m_alfFiltersDerived( *cs.picture );
        }

        processStates[ctuRsAddr] = CCALF_RECONSTRUCT;
      }
      break;

    case CCALF_RECONSTRUCT:
      {
        // start ccalf filter derivation either for a sub-set of CTUs (syncLines mode) or for the whole picture (regular mode)
        const unsigned deriveFilterCtu = encSlice->m_ccalfDeriveCtu;
        if( processStates[deriveFilterCtu] < CCALF_RECONSTRUCT )
          return false;

        if( syncLines )
        {
          // ensure line-by-line reconstruction due to line synchronization
          if( checkCtuTaskNbTop( pps, ctuPosX, ctuPosY, ctuRsAddr, processStates, CCALF_RECONSTRUCT ) ) return false;
        }

        if( checkReadyState )
          return true;

        ITT_TASKSTART( itt_domain_encode, itt_handle_ccalf_recon );

        if( slice.sps->ccalfEnabled )
        {
          const int firstCtuInRow = ctuRsAddr + 1 - slice.pps->tileColWidth[slice.pps->ctuToTileCol[ctuPosX]];
          for( int ctu = firstCtuInRow; ctu <= ctuRsAddr; ctu++ )
          {
            encSlice->m_pALF->applyCcAlfFilterCTU( cs, COMP_Cb, ctu, encSlice->m_threadRsrc->get( threadIdx ).m_alfTempCtuBuf );
            encSlice->m_pALF->applyCcAlfFilterCTU( cs, COMP_Cr, ctu, encSlice->m_threadRsrc->get( threadIdx ).m_alfTempCtuBuf );
          }
        }

        ITT_TASKEND( itt_domain_encode, itt_handle_ccalf_recon );

        // extend pic border
        // CCALF reconstruction stage is done per tile, ensure that all tiles in current CTU row are done  
        if( ++(pic->m_tileColsDone->at(ctuPosY)) >= pps.numTileCols )
        {
          PelUnitBuf recoBuf = cs.picture->getRecoBuf();
          const int margin = cs.picture->margin;
          recoBuf.extendBorderPelLft( y, height, margin );
          recoBuf.extendBorderPelRgt( y, height, margin );
          if(ctuPosY == 0)
            recoBuf.extendBorderPelTop( -margin, pcv.lumaWidth + 2 * margin, margin );
          if(ctuPosY + 1 == pcv.heightInCtus)
            recoBuf.extendBorderPelBot( -margin, pcv.lumaWidth + 2 * margin, margin );

          // for IFP lines synchro, do an additional increment signaling that CTU row is ready
          if( syncLines )
            ++(pic->m_tileColsDone->at( ctuPosY ));
        }

        // perform finish only once for whole picture
        const unsigned finishCtu = pcv.sizeInCtus - 1;
        if( ctuRsAddr < finishCtu )
        {
          processStates[ctuRsAddr] = PROCESS_DONE;
          // processing done => terminate thread
          return true;
        }
        processStates[ctuRsAddr] = FINISH_SLICE;
        // the last row may make other pictures' CTU tasks ready, while this task goes on to finish the slice
        if( encSlice->m_threadPool )
        {
          encSlice->m_threadPool->signalProgress();
        }
      }

    case FINISH_SLICE:
      {
        CHECK( ctuRsAddr != pcv.sizeInCtus - 1, "invalid state, finish slice only once for last ctu" );

        // ensure all coding tasks have been done for all previous ctu's
        for( int i = 0; i < ctuRsAddr; i++ )
          if( processStates[ i ] < FINISH_SLICE )
            return false;

        if( checkReadyState )
          return true;

        encSlice->finishCompressSlice( cs.picture, slice );

        processStates[ ctuRsAddr ] = PROCESS_DONE;
        // processing done => terminate thread
        return true;
      }

    case PROCESS_DONE:
      CHECK( true, "process state is PROCESS_DONE, but thread is still running" );
      return true;

    default:
      CHECK( true, "unknown process state" );
      return true;
  }

  return false;
}

void EncSlice::encodeSliceData( Picture* pic )
{
  CodingStructure& cs              = *pic->cs;
  Slice* const slice               = cs.slice;
  const uint32_t startCtuTsAddr    = slice->sliceMap.ctuAddrInSlice[0];
  const uint32_t boundingCtuTsAddr = cs.pcv->sizeInCtus;
  const bool wavefrontsEnabled     = slice->sps->entropyCodingSyncEnabled;

  // this ensures that independently encoded bitstream chunks can be combined to bit-equal
  const SliceType cabacTableIdx = ! slice->pps->cabacInitPresent || slice->pendingRasInit ? slice->sliceType : m_encCABACTableIdx;
  slice->encCABACTableIdx = cabacTableIdx;

  // initialise entropy coder for the slice
  m_CABACWriter.initCtxModels( *slice );

  DTRACE( g_trace_ctx, D_HEADER, "=========== POC: %d ===========\n", slice->poc );

  int prevQP[MAX_NUM_CH];
  prevQP[0] = prevQP[1] = slice->sliceQp;

  const PreCalcValues& pcv        = *cs.pcv;
  const uint32_t widthInCtus      = pcv.widthInCtus;
  uint32_t uiSubStrm              = 0;
  const int numSubstreamsColumns  = slice->pps->numTileCols;
  const int numSubstreamRows      = slice->sps->entropyCodingSyncEnabled ? pic->cs->pcv->heightInCtus : slice->pps->numTileRows;
  const int numSubstreams         = std::max<int>( numSubstreamRows * numSubstreamsColumns, 0/*(int)pic->brickMap->bricks.size()*/ );
  std::vector<OutputBitstream> substreamsOut( numSubstreams );

  slice->clearSubstreamSizes();

  for( uint32_t ctuTsAddr = startCtuTsAddr; ctuTsAddr < boundingCtuTsAddr; ctuTsAddr++ )
  {
    const uint32_t ctuRsAddr            = slice->sliceMap.ctuAddrInSlice[ctuTsAddr];
    const uint32_t ctuXPosInCtus        = ctuRsAddr % widthInCtus;
    const uint32_t ctuYPosInCtus        = ctuRsAddr / widthInCtus;
    const uint32_t tileXPosInCtus       = slice->pps->tileColBd[cs.pps->ctuToTileCol[ctuXPosInCtus]];
    const uint32_t tileYPosInCtus       = slice->pps->tileRowBd[cs.pps->ctuToTileRow[ctuYPosInCtus]];

    DTRACE_UPDATE( g_trace_ctx, std::make_pair( "ctu", ctuRsAddr ) );

    const Position pos (ctuXPosInCtus * pcv.maxCUSize, ctuYPosInCtus * pcv.maxCUSize);
    const UnitArea ctuArea (cs.area.chromaFormat, Area(pos.x, pos.y, pcv.maxCUSize, pcv.maxCUSize));
    CHECK( uiSubStrm >= numSubstreams, "array index out of bounds" );
    m_CABACWriter.initBitstream( &substreamsOut[ uiSubStrm ] );

    // set up CABAC contexts' state for this CTU
    if (ctuXPosInCtus == tileXPosInCtus && ctuYPosInCtus == tileYPosInCtus )
    {
      if (ctuTsAddr != startCtuTsAddr) // if it is the first CTU, then the entropy coder has already been reset
      {
        m_CABACWriter.initCtxModels( *slice );
      }
      prevQP[0] = prevQP[1] = slice->sliceQp;
    }
    else if (ctuXPosInCtus == tileXPosInCtus && wavefrontsEnabled)
    {
      // Synchronize cabac probabilities with upper-right CTU if it's available and at the start of a line.
      if (ctuTsAddr != startCtuTsAddr) // if it is the first CTU, then the entropy coder has already been reset
      {
        m_CABACWriter.initCtxModels( *slice );
      }
      if( cs.getCURestricted( pos.offset( 0, -1 ), pos, slice->independentSliceIdx, slice->pps->getTileIdx( ctuXPosInCtus, ctuYPosInCtus ), CH_L, TREE_D ) )
      {
        // Top-right is available, so use it.
        m_CABACWriter.getCtx() = m_entropyCodingSyncContextState;
      }
      prevQP[0] = prevQP[1] = slice->sliceQp;
    }

    m_CABACWriter.coding_tree_unit( cs, ctuArea, prevQP, ctuRsAddr );

    // store probabilities of second CTU in line into buffer
    if( ctuXPosInCtus == tileXPosInCtus && wavefrontsEnabled )
    {
      m_entropyCodingSyncContextState = m_CABACWriter.getCtx();
    }

    // terminate the sub-stream, if required (end of slice-segment, end of tile, end of wavefront-CTU-row):
    bool isMoreCTUsinSlice = ctuTsAddr != (boundingCtuTsAddr - 1);
    bool isLastCTUinTile   = isMoreCTUsinSlice && slice->pps->getTileIdx( ctuRsAddr ) != slice->pps->getTileIdx( slice->sliceMap.ctuAddrInSlice[ctuTsAddr+1] );
    bool isLastCTUinWPP    = wavefrontsEnabled && isMoreCTUsinSlice && !isLastCTUinTile && ( (slice->sliceMap.ctuAddrInSlice[ctuTsAddr+1] % widthInCtus) == cs.pps->tileColBd[cs.pps->ctuToTileCol[slice->sliceMap.ctuAddrInSlice[ctuTsAddr+1] % widthInCtus]] ); //TODO: adjust tile bound condition

    if (isLastCTUinWPP || !isMoreCTUsinSlice || isLastCTUinTile )         // this the the last CTU of either tile/brick/WPP/slice
    {
      m_CABACWriter.end_of_slice();

      // Byte-alignment in slice_data() when new tile
      substreamsOut[ uiSubStrm ].writeByteAlignment();

      if (isMoreCTUsinSlice) //Byte alignment only when it is not the last substream in the slice
      {
        // write sub-stream size
        slice->addSubstreamSize( ( substreamsOut[ uiSubStrm ].getNumberOfWrittenBits() >> 3 ) + substreamsOut[ uiSubStrm ].countStartCodeEmulations() );
      }
      uiSubStrm++;
    }
  } // CTU-loop

  if(slice->pps->cabacInitPresent)
  {
    m_encCABACTableIdx = m_CABACWriter.getCtxInitId( *slice );
  }
  else
  {
    m_encCABACTableIdx = slice->sliceType;
  }

  // concatenate substreams
  OutputBitstream& outStream = pic->sliceDataStreams[ 0/*slice->sliceIdx*/ ];
  for ( int i = 0; i < slice->getNumberOfSubstreamSizes() + 1; i++ )
  {
    outStream.addSubstream( &(substreamsOut[ i ]) );
  }
  pic->sliceDataNumBins += m_CABACWriter.getNumBins();
}

} // namespace vvenc

//! \}

