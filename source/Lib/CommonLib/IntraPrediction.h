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
/** \file     IntraPrediction.h
    \brief    prediction class (header)
*/

#pragma once

#include "Unit.h"
#include "Picture.h"
#include "MatrixIntraPrediction.h"

//! \ingroup CommonLib
//! \{

namespace vvenc {

#if ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_X86 )
using namespace x86_simd;
#endif
#if ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_ARM )
using namespace arm_simd;
#endif

// ====================================================================================================================
// Class definition
// ====================================================================================================================

/// prediction class
enum PredBuf
{
  PRED_BUF_UNFILTERED = 0,
  PRED_BUF_FILTERED   = 1,
  NUM_PRED_BUF        = 2
};

static const uint32_t MAX_INTRA_FILTER_DEPTHS=8;

class IntraPrediction
{
private:
  Pel         m_refBuffer[MAX_NUM_COMP][NUM_PRED_BUF][(MAX_CU_SIZE * 2 + 1 + MAX_REF_LINE_IDX) * 2];
  // xPredIntraAng's transposed prediction of horizontal modes; a member, since as a 32 KB local it made every call
  // probe its stack pages (___chkstk_ms on Windows)
  Pel         m_tempArray[MAX_CU_SIZE * MAX_CU_SIZE];
  uint32_t    m_refBufferStride[MAX_NUM_COMP];
  int         m_numIntraNeighbor;
  bool        m_neighborFlags[4 * MAX_NUM_PART_IDXS_IN_CTU_WIDTH + 1];
  Area        m_lastArea;
  ChannelType m_lastCh;

  static const uint8_t m_aucIntraFilter[MAX_INTRA_FILTER_DEPTHS];

  struct IntraPredParam //parameters of Intra Prediction
  {
    bool refFilterFlag;
    bool applyPDPC;
    bool isModeVer;
    int  multiRefIndex;
    int  intraPredAngle;
    int  absInvAngle;
    bool interpolationFlag;
    int  angularScale;

    IntraPredParam()
      : refFilterFlag     (false)
      , applyPDPC         (false)
      , isModeVer         (false)
      , multiRefIndex     (-1)
      , intraPredAngle    (std::numeric_limits<int>::max())
      , absInvAngle       (std::numeric_limits<int>::max())
      , interpolationFlag (false)
      , angularScale      (-1)
    {
    }
  };

  IntraPredParam        m_ipaParam;
  static void xDerivePredIntraParams( IntraPredParam& param, const ChannelType chType, const Size& blockSize, const Size& puSize, const int dirMode,
                                      const int multiRefIdx, const bool useISP, const bool isMIP, const bool bdpcm );
  Pel*                  m_pMdlmTemp; // for MDLM mode
  MatrixIntraPrediction m_matrixIntraPred;

  // The above and left reference rows of one reference buffer as xPredIntraAng reads them: each after a front margin,
  // into which negative angles write their projection of the side row, and replicated past its end as far as positive
  // angles read. Built once per filling of the reference buffers (m_refGeneration, bumped by initIntraPatternChType*)
  // instead of copied for every mode the encoder tests.
  static const int EXT_REF_MARGIN = MAX_CU_SIZE;
  static const int EXT_REF_SIZE   = EXT_REF_MARGIN + 2 * MAX_CU_SIZE + 3 + 33 * MAX_REF_LINE_IDX;
  struct ExtRefRows
  {
    Pel      above[EXT_REF_SIZE] = {};   // initialised once: the windows of IntraPredAngleLumaHor and IntraAnglePDPC_SIMD
    Pel      left [EXT_REF_SIZE] = {};   // load up to 3 / 7 samples past the ones they use, maybe past the ones built
    uint64_t generation    = 0;   // m_refGeneration when built (0: never)
    int      multiRefIdx   = -1;
    int      width         = 0;
    int      height        = 0;
    int      topRefLength  = 0;
    int      leftRefLength = 0;
  };
  ExtRefRows            m_extRef[MAX_NUM_COMP][NUM_PRED_BUF];
  uint64_t              m_refGeneration = 1;
  ExtRefRows&           xGetExtRefRows( const ComponentID compID, const CPelBuf& pSrc, const int width, const int height, const int multiRefIdx );

protected:
  ChromaFormat          m_currChromaFormat;

  int                   m_topRefLength;
  int                   m_leftRefLength;
  void setReferenceArrayLengths(const CompArea& area);

private:
  static bool isIntegerSlope      ( const int absAng) { return (0 == (absAng & 0x1F)); }
  static int getWideAngle         ( int width, int height, int predMode );

  // prediction
  void xPredIntraDc               ( PelBuf& pDst, const CPelBuf& pSrc );
  void xPredIntraAng              ( PelBuf& pDst, const CPelBuf& pSrc, const ComponentID compID, const ClpRng& clpRng);
  Pel  xGetPredValDc              ( const CPelBuf& pSrc, const Size& dstSize );
  void xPredIntraBDPCM            ( PelBuf& pDst, const CPelBuf& pSrc, const uint32_t dirMode, const ClpRng& clpRng );

  void xFillReferenceSamples      ( const CPelBuf& recoBuf,      Pel* refBufUnfiltered, const CompArea& area, const CodingUnit &cu );
  void xFilterReferenceSamples    ( const Pel* refBufUnfiltered, Pel* refBufFiltered, const CompArea& area, const SPS &sps, int multiRefIdx, int predStride = 0 );
  void xGetLMParameters(const CodingUnit& cu, const ComponentID compID, const CompArea& chromaArea, int& a, int& b, int& iShift);

#if ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_X86 )
  void initIntraPredictionX86();
  template <X86_VEXT vext>
  void _initIntraPredictionX86();
#endif

#if ENABLE_SIMD_OPT_INTRAPRED && defined( TARGET_SIMD_ARM )
  void initIntraPredictionARM();
  template <ARM_VEXT vext>
  void _initIntraPredictionARM();
#endif

public:
  IntraPrediction( bool enableOpt = true );
  virtual ~IntraPrediction();

  void init                   ( ChromaFormat chromaFormatIDC, const unsigned bitDepthY);
  void reset                  ();
  void destroy                ();

  void initPredIntraParams    ( const CodingUnit& cu,  const CompArea compArea, const SPS& sps );

  // initPredIntraParams for plain luma blocks (no ISP, MIP, reference line or BDPCM), where the parameters depend only on
  // the block size and the mode: getLumaParamRow gives a block's row once (nullptr: not such a block, initPredIntraParams
  // has to be used), setLumaModeParams then sets the parameters of one mode from its entry. For every size
  // 4..MAX_CU_SIZE and mode, derived at first use with xDerivePredIntraParams (initPredIntraParams' own derivation);
  // where initPredIntraParams leaves a field unchanged (the angles of planar and DC, angularScale of non-positive
  // angles) the table holds 0 (angles) or -1 (scale); none of these is read for those modes.
  struct LumaModeParam
  {
    int16_t intraPredAngle;
    int16_t absInvAngle;
    int8_t  angularScale;
    uint8_t flags;   // 1: isModeVer, 2: applyPDPC, 4: refFilterFlag, 8: interpolationFlag
    int16_t unused;
  };
  const LumaModeParam* getLumaParamRow( const CodingUnit& cu ) const;
  void setLumaModeParams      ( const LumaModeParam& p )
  {
    m_ipaParam.isModeVer         = ( p.flags & 1 ) != 0;
    m_ipaParam.applyPDPC         = ( p.flags & 2 ) != 0;
    m_ipaParam.refFilterFlag     = ( p.flags & 4 ) != 0;
    m_ipaParam.interpolationFlag = ( p.flags & 8 ) != 0;
    m_ipaParam.multiRefIndex     = 0;
    m_ipaParam.intraPredAngle    = p.intraPredAngle;
    m_ipaParam.absInvAngle       = p.absInvAngle;
    m_ipaParam.angularScale      = p.angularScale;
  }

  // Angular Intra
  void predIntraAng           ( const ComponentID compId, PelBuf& piPred, const CodingUnit& cu);
  Pel* getPredictorPtr        ( const ComponentID compId ) { return m_refBuffer[compId][m_ipaParam.refFilterFlag ? PRED_BUF_FILTERED : PRED_BUF_UNFILTERED]; }

  // Cross-component Chroma
  void predIntraChromaLM      ( const ComponentID compID, PelBuf& piPred, const CodingUnit& cu, const CompArea& chromaArea, int intraDir);
  void loadLMLumaRecPels      ( const CodingUnit& cu, const CompArea& chromaArea );
  /// set parameters from CU data for accessing intra data
  void initIntraPatternChType ( const CodingUnit &cu, const CompArea& area, const bool forceRefFilterFlag = false); // use forceRefFilterFlag to get both filtered and unfiltered buffers
  void keepIntraPatternChType ( const CodingUnit &cu, const CompArea& area );   // for another mode of the block initIntraPatternChType was last called for
  void initIntraPatternChTypeISP( const CodingUnit& cu, const CompArea& area, PelBuf& piReco, const bool forceRefFilterFlag = false );

  // Matrix-based intra prediction
  void initIntraMip           ( const CodingUnit& cu);
  void predIntraMip           ( PelBuf &piPred, const CodingUnit& cu);

  int getNumIntraCiip         ( const CodingUnit& cu )
  {
    const Position posBL = cu.Y().bottomLeft();
    const Position posTR = cu.Y().topRight();
    const CodingUnit *neigh0 = cu.cs->getCURestricted(posBL.offset(-1, 0), cu, CH_L);
    const CodingUnit *neigh1 = cu.cs->getCURestricted(posTR.offset(0, -1), cu, CH_L);

    int numIntra = 0;
    numIntra += (neigh0 && (neigh0->predMode == MODE_INTRA))?1:0;
    numIntra += (neigh1 && (neigh1->predMode == MODE_INTRA))?1:0;

    return numIntra;
  }

  void ( *IntraPredAngleLuma )    ( Pel* pDstBuf, const ptrdiff_t dstStride, Pel* refMain, int width, int height, int deltaPos, int intraPredAngle, const TFilterCoeff* ff, const bool useCubicFilter, const ClpRng& clpRng );
  void ( *IntraPredAngleChroma )  ( Pel* pDst, const ptrdiff_t dstStride, Pel* pBorder, int width, int height, int deltaPos, int intraPredAngle );
  void ( *IntraAnglePDPC )        ( Pel* pDsty, const int dstStride, Pel* refSide, const int width, const int height, int scale, int invAngle );
  // horizontal luma modes with a fractional |angle| <= 29 straight into the block (width >= 8, height >= 4: the block's),
  // IntraPredAngleLuma and IntraAnglePDPC of the transposed block, transposed; nullptr: xPredIntraAng predicts into a
  // temporary block and transposes it
  void ( *IntraPredAngleLumaHor ) ( Pel* dst, const ptrdiff_t dstStride, const Pel* refMain, const Pel* refSide, const int width, const int height,
                                    const int intraPredAngle, const int multiRefIdx, const int scale, const int invAngle, const bool useCubicFilter,
                                    const bool applyPDPC, const ClpRng& clpRng );
  void ( *IntraHorVerPDPC )       ( Pel* pDsty, const int dstStride, Pel* refSide, const int width, const int height, int scale, const Pel* refMain, const ClpRng& clpRng );
  void ( *IntraPredSampleFilter ) ( PelBuf& piPred, const CPelBuf& pSrc );
  void ( *xPredIntraPlanar )      ( PelBuf& pDst, const CPelBuf& pSrc );
  // CCLM: 4:2:0 luma downsampling with the 6-tap filter (no vertical collocation), height chroma rows from src rows
  // 2 * y and 2 * y + 1; without a left neighbour the samples left of the block are replaced by the first column
  void ( *LMLumaDownsample420 )   ( const Pel* src, const ptrdiff_t srcStride, Pel* dst, const ptrdiff_t dstStride, const int width, const int height, const bool leftAvailable );
  void ( *LMLumaDownsampleCollocated420 )( const Pel* src, ptrdiff_t srcStride, const Pel* firstAbove, Pel* dst,
                                           ptrdiff_t dstStride, int width, int height, bool leftAvailable );
  // [1 2 1] smoothing of the reference samples 1 ... length - 1
  void ( *IntraFilterRefSamples ) ( const Pel* src, Pel* dst, const int length );
};

} // namespace vvenc

//! \}

