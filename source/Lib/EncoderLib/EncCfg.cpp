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
/** \file     EncCfg.cpp
    \brief    encoder internal configuration class
*/


#include "EncCfg.h"
#include "CommonLib/CommonDef.h"

#include <cmath>

namespace vvenc {

VVEncCfg::VVEncCfg()
  : m_stageParallelProc( false )
  , m_salienceBasedOpt( true )
  , m_rateCap ( false )
  , m_bimCtuSize( 64 )
  , m_MaxQT { 128, 128, 128 }
  , m_cuTreeScale( 0.0 )
  , m_cuTreePicScale( 0.0 )
  , m_configuredQP( 0 )
  , m_QPFraction( 0.0 )
  , m_fgaStrength( 0.0 )
{
  m_fg.m_fgcSEIEnabled = false;
  m_fg.m_fgcSEICompModelPresent[0] = false;
  m_fg.m_fgcSEICompModelPresent[1] = false;
  m_fg.m_fgcSEICompModelPresent[2] = false;
}

VVEncCfg& VVEncCfg::operator= ( const vvenc_config& extern_cfg )
{
  *((vvenc_config*)this) = extern_cfg;
  xInitCfgMembers();

  return *this;
}

int getCuTreeLookAheadGops( const vvenc_config& c )
{
  return c.m_cuTreeLookAheadGOPs > 0 ? c.m_cuTreeLookAheadGOPs : 1;
}

static unsigned getMaxTlVal( unsigned perTlVal )
{
  unsigned maxVal = 0;
  while( perTlVal > 0 )
  {
    maxVal    = std::max( maxVal, perTlVal % 10 );
    perTlVal /= 10;
  }
  return maxVal;
}

static constexpr int MAX_DEF_TL_QP_OFFSET = 5; // deeper temporal layers (GOP 64) use the last offset
static constexpr int highTL[MAX_DEF_TL_QP_OFFSET + 1] = { -1, 0, 0, 2, 4, 5 };

int getCascadeQP( const vvenc_config& encCfg, const GOPEntry& gopEntry, const bool isIntra, int qp, const int lumaQpBDOffset )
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

int getUnreferencedPicQP( const vvenc_config& c, const int qp )
{
  const vvencGOPEntry* topLayer = &c.m_GOPList[0];
  for( int i = 1; i < c.m_GOPSize && i < VVENC_MAX_GOP; i++ )
  {
    if( c.m_GOPList[i].m_temporalId > topLayer->m_temporalId ) topLayer = &c.m_GOPList[i];
  }
  GOPEntry gopEntry;
  gopEntry.setDefaultGOPEntry();
  gopEntry.copyFromGopCfg( *topLayer );
  gopEntry.m_vtl = c.m_picReordering && c.m_GOPSize > 1 ? ceilLog2( c.m_GOPSize ) : 0;

  const int lumaQpBDOffset = 6 * ( c.m_internalBitDepth[CH_L] - 8 );
  return Clip3( -lumaQpBDOffset, MAX_QP, getCascadeQP( c, gopEntry, false, qp, lumaQpBDOffset ) );
}

int getCodingQP( const vvenc_config& c, const int configuredQP )
{
  return c.m_cuTreePicStrength > 0 ? getUnreferencedPicQP( c, configuredQP ) : configuredQP;
}

void VVEncCfg::setConfiguredQP( const int qp )
{
  m_configuredQP = qp;
  m_QP           = getCodingQP( *this, qp );
}

void VVEncCfg::xInitCfgMembers()
{
  setConfiguredQP( m_QP );
  m_stageParallelProc   = m_numThreads > 0 && m_maxParallelFrames > 0;
  m_log2GopSize         = floorLog2( m_GOPSize );
  m_maxTLayer           = m_picReordering && m_GOPSize > 1 ? vvenc::ceilLog2( m_GOPSize ) : 0;
  m_bimCtuSize          = m_CTUSize;
  m_QPFraction          = m_QPFractionVal / 256.0;
  m_fgaStrength         = m_fgaStrengthVal / 64.0;
  m_MaxQT[0]            =
  m_MaxQT[1]            = 
  m_MaxQT[2]            = m_CTUSize;
  m_rateCap             = m_RCMaxBitrate > 0 && m_RCMaxBitrate < INT32_MAX && m_RCTargetBitrate == 0;
  m_reuseCuResults      = ( m_IntraPeriod > 1 && getMaxTlVal( m_maxMTTDepth ) > 1 ) || m_maxMTTDepthI > ( m_IntraPeriod == 1 ? 1 : 2 );
  m_splitCostThrParamId = getMaxTlVal(m_maxMTTDepth);
  m_cuTreeScale         = m_cuTreeStrength / 32.0;
  m_cuTreePicScale      = m_cuTreePicStrength / 32.0;

  m_mergeRdCandQuotaRegular = std::min( NUM_MRG_SATD_CAND, std::max( ( int ) m_maxNumMergeCand - 2, 1 ) );
  //                                        0  1  2  3  4
  static constexpr int mrgNumSmallBlk[] = { 0, 1, 1, 2, 2 };
  m_mergeRdCandQuotaRegularSmallBlk
                            = mrgNumSmallBlk[m_mergeRdCandQuotaRegular];
  m_mergeRdCandQuotaSubBlk  = std::min( m_Affine ? NUM_AFF_MRG_SATD_CAND : 0, ( int ) m_maxNumAffineMergeCand );
  m_mergeRdCandQuotaCiip    = m_CIIP > 0 && m_CIIP < 3 ? 1 : 0;
  m_mergeRdCandQuotaGpm     = m_Geo ? ( m_Geo > 1 ? 2 : GEO_MAX_TRY_WEIGHTED_SATD ) : 0;
  //                                     0  1  2  3  4  5  6  7  8  9  10  11  12  13  14  15
  static constexpr int mrgNumTotal[] = { 0, 1, 2, 3, 3, 4, 5, 5, 6, 7,  7,  8,  9,  9, 10, 11 };
  m_maxMergeRdCandNumTotal  = mrgNumTotal[m_mergeRdCandQuotaRegular + m_mergeRdCandQuotaSubBlk + m_mergeRdCandQuotaCiip + m_mergeRdCandQuotaGpm];

  if ( this->m_fga )
  {
    memset( m_fg.m_fgcSEIIntensityIntervalLowerBound, 0, sizeof(uint8_t) * 3 * VVENC_MAX_NUM_INTENSITIES );
    memset( m_fg.m_fgcSEIIntensityIntervalUpperBound, 255, sizeof(uint8_t) * 3 * VVENC_MAX_NUM_INTENSITIES );
    memset( m_fg.m_fgcSEICompModelValue, 0, sizeof(uint32_t) * 3 * VVENC_MAX_NUM_INTENSITIES * VVENC_MAX_NUM_MODEL_VALUES );
    m_fg.m_fgcSEIEnabled = true;
    m_fg.m_fgcSEICompModelPresent[0] = true; // FGA is performed only for the luma plane
    m_fg.m_fgcSEICompModelPresent[1] = true;
    m_fg.m_fgcSEICompModelPresent[2] = true;
    m_fg.m_fgcSEICancelFlag = false;
    m_fg.m_fgcSEIPersistenceFlag = true;
    m_fg.m_fgcSEIModelID = this->m_fga == 3 ? 1 : 0;   // --fga 3: the auto-regressive model
    m_fg.m_fgcSEISepColourDescPresentFlag = false;
    m_fg.m_fgcSEIBlendingModeID = 0;
    m_fg.m_fgcSEILog2ScaleFactor = 0;
    m_fg.m_fgcSEIPerPictureSEI = false;
    m_fg.m_fgcSEINumIntensityIntervalMinus1[0] = 0;
    m_fg.m_fgcSEINumIntensityIntervalMinus1[1] = 0;
    m_fg.m_fgcSEINumIntensityIntervalMinus1[2] = 0;
    m_fg.m_fgcSEINumModelValuesMinus1[0] = 0;
    m_fg.m_fgcSEINumModelValuesMinus1[1] = 0;
    m_fg.m_fgcSEINumModelValuesMinus1[2] = 0;
  }
  
  if( m_usePerceptQPATempFiltISlice > 2 )
  {
    m_internalUsePerceptQPATempFiltISlice = m_usePerceptQPATempFiltISlice - 2;
    m_disableForce2ndOderFilter           = true;
  }
  else
  {
    m_internalUsePerceptQPATempFiltISlice = m_usePerceptQPATempFiltISlice;
    m_disableForce2ndOderFilter           = false;
  }
}

}

