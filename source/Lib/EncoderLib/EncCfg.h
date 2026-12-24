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
/** \file     EncCfg.h
    \brief    encoder internal configuration class (header)
*/

#pragma once

#include "vvenc/vvencCfg.h"
#include "CommonLib/PsyTune.h"

#define VVENC_MAX_NUM_INTENSITIES             256
#define VVENC_MAX_NUM_MODEL_VALUES            6

namespace vvenc {

struct GOPEntry;

typedef struct vvencFG
{
  bool      m_fgcSEIEnabled;
  bool      m_fgcSEICancelFlag;
  bool      m_fgcSEIPersistenceFlag;
  uint8_t   m_fgcSEIModelID;
  bool      m_fgcSEISepColourDescPresentFlag;
  uint8_t   m_fgcSEIBlendingModeID;
  uint8_t   m_fgcSEILog2ScaleFactor;
  bool      m_fgcSEICompModelPresent[VVENC_MAX_NUM_COMP];
  bool      m_fgcSEIPerPictureSEI;
  uint8_t   m_fgcSEINumModelValuesMinus1[VVENC_MAX_NUM_COMP];
  uint8_t   m_fgcSEINumIntensityIntervalMinus1[VVENC_MAX_NUM_COMP];
  uint8_t   m_fgcSEIIntensityIntervalLowerBound[VVENC_MAX_NUM_COMP][VVENC_MAX_NUM_INTENSITIES];
  uint8_t   m_fgcSEIIntensityIntervalUpperBound[VVENC_MAX_NUM_COMP][VVENC_MAX_NUM_INTENSITIES];
  uint32_t  m_fgcSEICompModelValue[VVENC_MAX_NUM_COMP][VVENC_MAX_NUM_INTENSITIES][VVENC_MAX_NUM_MODEL_VALUES];
}vvencFG;

struct VVEncCfg : public vvenc_config
{

  VVEncCfg();

  VVEncCfg& operator= ( const vvenc_config& extern_cfg );

  // Sets the configured QP and the coding QP that follows from it.
  void setConfiguredQP( int qp );

  // m_QP is the coding QP (getCodingQP), which differs from the configured QP with CuTreePicStrength; it is the base
  // of the slice QPs. The QP-dependent defaults and rate-regime decisions (MCTF, QPA, fast mode decisions) keep
  // reading the configured QP (m_configuredQP), the operating point. vvenc_get_config returns the configured QP.

  // Both kinds of block importance mapping deliver per-CTU QP offsets through PicShared::m_ctuBimQpOffset and a
  // picture offset through m_picAuxQpOffset. BIM 2 takes both from MCTF; CU-tree (BIM 1) takes the picture offset from
  // MCTF (with CuTreePicStrength from its own look-ahead too) and the CTU offsets from its own look-ahead.
  bool hasBlockQpOffsets() const { return m_blockImportanceMapping > 0; }
  bool useCuTree()         const { return m_blockImportanceMapping == 1; }
  // The tune's TPL: the picture QPs and block QP offsets of the forks' TPL rules, from the CU tree's dependency model
  // (BIM 1) in place of its own QP offsets and of the QP cascade. At constant QP and in two-pass rate control, whose QP
  // is the level of the pictures nothing depends on with the picture offset added after it
  // (EncSlice::xGetCuTreePicQpOffset). The configuration checks keep every other source of block QPs off (QPA,
  // LumaLevelToDeltaQP, CuTreePicStrength, one-pass rate control).
  bool useTplQps()         const { return m_psyTune.tpl; }
  // the variance boost and the TPL set the QP of every 64x64 block
  bool useTuneBlockQps()   const { return m_psyTune.usesBlockQps(); }
  bool useVarianceBoost()  const { return m_psyTune.varBoost > 0; }

  bool      m_stageParallelProc;
  bool      m_salienceBasedOpt;
  bool      m_rateCap;
  int       m_log2GopSize;
  int       m_maxTLayer;
  int       m_bimCtuSize;
  unsigned  m_MaxQT[3];
  int       m_maxMergeRdCandNumTotal;
  int       m_mergeRdCandQuotaRegular;
  int       m_mergeRdCandQuotaRegularSmallBlk;
  int       m_mergeRdCandQuotaSubBlk;
  int       m_mergeRdCandQuotaCiip;
  int       m_mergeRdCandQuotaGpm;
  bool      m_reuseCuResults;
  int       m_splitCostThrParamId;
  vvencFG   m_fg;
  int       m_internalUsePerceptQPATempFiltISlice;
  bool      m_disableForce2ndOderFilter;
  double    m_cuTreeScale;      // scale of CU-tree's QP offsets, decoded from the 5-bit fixed point m_cuTreeStrength
  double    m_cuTreePicScale;   // scale of CU-tree's picture QP offsets, decoded from m_cuTreePicStrength (0: off, the QP cascade)
  int       m_configuredQP;     // the QP as configured; m_QP is the coding QP (getCodingQP)
  double    m_QPFraction;       // m_QPFraction in QP units (0 <= value < 1)
  double    m_fgaStrength;      // Film grain strength as the fraction of the analysed strength (0 <= value <  4)
  PsyTuneCfg m_psyTune;         // the rules of the tune (m_tune) and of its options (PsyTuneCfg::fromConfig)


private:
  void xInitCfgMembers();
};

// The QP cascade: a picture's QP before block QP offsets, the base QP plus the offset of the picture's temporal layer.
int getCascadeQP( const vvenc_config& encCfg, const GOPEntry& gopEntry, bool isIntra, int qp, int lumaQpBDOffset );

// The QP the cascade gives the unreferenced pictures, the GOP's top temporal layer, for a base QP.
int getUnreferencedPicQP( const vvenc_config& c, int qp );

// The QP the encoder codes at for a configured QP. CuTreePicStrength replaces the QP cascade with picture offsets that only
// lower the referenced pictures' QPs, so it starts from the QP the cascade gives the unreferenced ones (7 to 9 above the
// configured QP at QP 22 to 37, GOP 32): these keep their QP. The mean rate at a given QP then stays within about x0.85 to
// x1.2 of the cascade's (13 clips, QP 22 to 37); a single clip's moves further, with how much its pictures are reused.
// Only the slice QPs (and the CU tree's analysis and rate control, which model them) build on the coding QP; QP-dependent
// defaults and rate-regime decisions stay at the configured QP.
int getCodingQP( const vvenc_config& c, int configuredQP );

}


