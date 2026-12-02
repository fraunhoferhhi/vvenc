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
/** \file     Quant.h
    \brief    base quantization class (header)
*/

#pragma once

#include "CommonDef.h"
#include "Unit.h"
#include "Contexts.h"
#include "ContextModelling.h"
#include "UnitPartitioner.h"

//! \ingroup CommonLib
//! \{

namespace vvenc {

struct QmScalingLists;

#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_QUANT
using namespace x86_simd;
#endif

// ====================================================================================================================
// Constants
// ====================================================================================================================

#define QP_BITS                 15

static inline int getTransformShift(const int channelBitDepth, const Size size, const int maxLog2TrDynamicRange)
{
  return maxLog2TrDynamicRange - channelBitDepth - ( ( Log2(size.width) + Log2(size.height) ) >> 1 );
}

static inline int getScalingListType(const PredMode predMode, const ComponentID compID)
{
  return ((predMode == MODE_INTRA) ? 0 : MAX_NUM_COMP) + compID;
}

// ====================================================================================================================
// Class definition
// ====================================================================================================================
struct TrQuantParams
{
  int     rightShift;
  int     qScale;
};

/// QP struct
class QpParam
{
public:
  short  Qps[2];
  int8_t pers[2];
  int8_t rems[2];

public:
  QpParam(const TransformUnit& tu, const ComponentID &compID, const bool allowACTQpoffset = true);
  
  int Qp ( const bool ts ) const { return Qps [ts?1:0]; }
  int per( const bool ts ) const { return pers[ts?1:0]; }
  int rem( const bool ts ) const { return rems[ts?1:0]; }
}; // END STRUCT DEFINITION QpParam

/// transform and quantization class
class Quant
{
public:
  Quant( const Quant* other, bool useScalingLists, bool enableOpt = true );
  virtual ~Quant();

  // initialize class
  virtual void init( int rdoq, bool useRDOQTS, int thrVal, int sbbSkipThrVal );
  // The all-zero sub-block limit of RDOQ2 and DQ on |coeff| * qScale: sbbSkipThrVal (SbbSkipThr, 6 fractional bits) half
  // quantization steps of 1 << halfStepShift each (0: off). Exact for halfStepShift >= 6 (the >> 6 drops only zero bits);
  // clamped to 32 bits, which no |coeff| * qScale reaches.
  static int sbbSkipLimit( int sbbSkipThrVal, int halfStepShift )
  {
    CHECKD( halfStepShift < 6 || halfStepShift > 40, "the sub-block skip limit assumes 6 <= halfStepShift <= 40" );
    return int( std::min<int64_t>( ( int64_t( sbbSkipThrVal ) << halfStepShift ) >> 6, std::numeric_limits<int>::max() ) );
  }

public:

  void  setLambdas                ( const double lambdas[MAX_NUM_COMP] )   { for (uint32_t component = 0; component < MAX_NUM_COMP; component++) m_lambdas[component] = lambdas[component]; }
  void  selectLambda              ( const ComponentID compId )             { m_dLambda = m_lambdas[ compId ]; }
  void  getLambdas                ( double (&lambdas)[MAX_NUM_COMP]) const { for (uint32_t component = 0; component < MAX_NUM_COMP; component++) lambdas[component] = m_lambdas[component]; }
  void  scaleLambda               ( const double scale)                    { m_dLambda *= scale;}

  int*  getQuantCoeff             ( uint32_t list, int qp, uint32_t sizeX, uint32_t sizeY ) { return m_quantCoef            [sizeX][sizeY][list][qp]; };  //!< get Quant Coefficent
  int*  getDequantCoeff           ( uint32_t list, int qp, uint32_t sizeX, uint32_t sizeY ) { return m_dequantCoef          [sizeX][sizeY][list][qp]; };  //!< get DeQuant Coefficent

  bool  getUseScalingList         ( const uint32_t width, const uint32_t height, const bool isTransformSkip, const bool lfnstApplied )
  {
    return (m_scalingListEnabled && !isTransformSkip && (!lfnstApplied));
  };
  bool getScalingListEnabled      ()   { return m_scalingListEnabled; }
  virtual void setFlatScalingList ( const int maxLog2TrDynamicRange[MAX_NUM_CH], const BitDepths &bitDepths );

  // The tune's quantization matrices (PsyTune.h). A quantizer that owns its tables fills them from these
  // scaling lists instead of flat ones (set before setFlatScalingList; the lists must outlive the call). Every
  // other quantizer takes the tables of the owner whose lists its picture signals: adoptScalingListsOf, before
  // the picture's blocks are coded.
  void         setQmScalingLists ( const QmScalingLists* lists ) { m_qmScalingLists = lists; }
  virtual void adoptScalingListsOf( const Quant* owner );

  // The tunes' rules on the quantizers that run without dependent quantization (QuantRDOQ::quant, Quant::quant)
  struct LevelTools
  {
    bool sharpTx         = false;   // PsyTuneCfg::sharpTx
    bool lightChromaRdoq = false;   // PsyTuneCfg::lightChromaRdoq
    int  noiseNorm = 0;   // PsyTuneCfg::noiseNorm
    int  sharpness = 0;   // PsyTuneCfg::sharpness
    int  sharpnessRefQp = 0;   // the QP below which --sharpness acts: that of the pictures nothing depends on
    // the rules that replace or follow RDOQ (QuantRDOQ::quant); --sharpness acts in the plain quantizer
    bool changeLevels() const { return sharpTx || lightChromaRdoq || noiseNorm > 0; }
  };
  void         setLevelTools        ( const LevelTools& tools ) { m_levelTools = tools; }

  // quantization
  virtual void quant              ( TransformUnit& tu, const ComponentID compID, const CCoeffBuf& pSrc, TCoeff &uiAbsSum, const QpParam& cQP, const Ctx& ctx );
  // de-quantization
  virtual void dequant            ( const TransformUnit& tu, CoeffBuf& dstCoeff, const ComponentID compID, const QpParam& cQP );

protected:
  bool    xNeedRDOQ               ( TransformUnit& tu, const ComponentID compID, const CCoeffBuf& pSrc, const QpParam& cQP );
  LevelTools m_levelTools;
private:
  const QmScalingLists* m_qmScalingLists = nullptr;   // setQmScalingLists
  // what --sharpness adds to the plain quantizer's rounding offset, in 1 / 512 of a step
  int     xSharpnessRounding512( const TransformUnit& tu ) const;
  void    xInitScalingList        ( const Quant* other, bool useScalingLists );
  void    xDestroyScalingList     ();
  void    xSetFlatScalingList     ( uint32_t list, uint32_t sizeX, uint32_t sizeY, int qp );
  void    xSignBitHidingHDQ       ( TCoeffSig* pQCoef, const TCoeff* pCoef, TCoeff* deltaU, const CoeffCodingContext& cctx, int &lastPos, const int maxLog2TrDynamicRange);
  void    xInvResDPCM             ( const TransformUnit& tu, const ComponentID compID, CoeffSigBuf& dstBuf ) const;

#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_QUANT
  void initQuantX86();
  template <X86_VEXT vext>
  void _initQuantX86();
#endif
#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT_QUANT
  void initQuantARM();
  template <ARM_VEXT vext>
  void _initQuantARM();
#endif

public:
  // The highest scan position at or below firstTestPos whose coefficient's magnitude exceeds th (-1 if none), skipping the
  // positions in the zero-out region (zeroOut: x >= zeroOutWidth or y >= zeroOutHeight). scan: the block's scan, width its
  // stride. With 4x4 sub-blocks (log2SbbWidth == log2SbbHeight == 2) firstTestPos must be the last position of a sub-block
  // (the SIMD versions test whole sub-blocks).
  void    ( *xFindFirstPos )      ( int& firstTestPos, const TCoeff* tCoeff, const ScanElement* scan, int width, int log2SbbWidth, int log2SbbHeight,
                                    int th, bool zeroOut, int zeroOutWidth, int zeroOutHeight );
  static void findFirstPosCore    ( int& firstTestPos, const TCoeff* tCoeff, const ScanElement* scan, int width, int log2SbbWidth, int log2SbbHeight,
                                    int th, bool zeroOut, int zeroOutWidth, int zeroOutHeight );
  // Whether all 16 coefficients of a 4x4 block (rows of stride) quantize to level 0: |c| * quantScale < zeroLimit. The
  // products must fit 32 bits.
  bool    ( *xAllZeroLevels4x4 )  ( const TCoeff* src, ptrdiff_t stride, int quantScale, int zeroLimit );
  static bool allZeroLevels4x4Core( const TCoeff* src, ptrdiff_t stride, int quantScale, int zeroLimit );
  bool    ( *xNeedRdoq )          ( const TCoeff* pCoeff, size_t numCoeff, int quantCoeff, int64_t offset, int shift );
  // the BDPCM residual in place: each coefficient minus its left (horizontal) or upper (vertical) neighbour
  void    ( *xFwdResDPCM )        ( TCoeffSig* coef, const ptrdiff_t stride, const int width, const int height, const bool vertical );
  // the inverse vertical BDPCM residual: the column sums of coef, each clipped to the 16-bit coefficient range
  void    ( *xInvResDPCMVer )     ( const TCoeffSig* coef, const ptrdiff_t coefStride, TCoeffSig* dst, const ptrdiff_t dstStride, const int width, const int height );
  // the C versions of xFwdResDPCM and xInvResDPCMVer, also used by the SIMD versions for widths that are not a multiple of 4
  static void fwdResDPCMCore       ( TCoeffSig* coef, const ptrdiff_t stride, const int width, const int height, const bool vertical );
  static void invResDPCMVerCore    ( const TCoeffSig* coef, const ptrdiff_t coefStride, TCoeffSig* dst, const ptrdiff_t dstStride, const int width, const int height );
  void    ( *xDeQuant )           ( const int maxX, const int maxY, const int scale, const TCoeffSig* const piQCoef, const size_t piQCfStride, TCoeff* const piCoef, const int rightShift, const int inputMaximum, const TCoeff transformMaximum );
  // deltaU is only populated up to lastScanPos, and only when signHiding is true
  void    ( *xQuant )             ( const TransformUnit tu, const ComponentID compID,
                                    const CCoeffBuf& piCoef, CoeffSigBuf piQCoef,
                                    TCoeff& uiAbsSum, int& lastScanPos, TCoeff* deltaU,
                                    const int defaultQuantisationCoefficient, const int iQBits, const int64_t iAdd,
                                    const TCoeff entropyCodingMinimum, const TCoeff entropyCodingMaximum,
                                    const bool signHiding,
                                    const TCoeff m_thrVal );
  // With scaling lists (on only with the tunes grain and film) every coefficient has its own scale. Dequantization of
  // numCoeff levels in a row: the flat xDeQuant with dequantCoef[n] for the scale; the entries must fit 15 bits.
  void    ( *xDeQuantScaled )     ( const TCoeffSig* level, const int* dequantCoef, TCoeff* coef, int numCoeff, int rightShift,
                                    int inputMaximum, TCoeff transformMaximum );
  // The plain quantizer on a width x height region whose coef, quantCoef, level and deltaU rows are stride apart:
  // magnitude = ( |coef| x quantCoef + add ) >> qBits with coef's sign, clipped to +-entropyCodingMaximum; deltaU is the
  // remainder >> ( qBits - 8 ). Returns the sum of the magnitudes.
  TCoeff  ( *xQuantScaled )       ( const TCoeff* coef, const int* quantCoef, ptrdiff_t stride, int width, int height, int qBits,
                                    int64_t add, TCoeff entropyCodingMaximum, TCoeffSig* level, TCoeff* deltaU );
  // xNeedRdoq with quantCoef[n] for the scale
  bool    ( *xNeedRdoqScaled )    ( const TCoeff* coef, const int* quantCoef, int numCoeff, int64_t add, int qBits );
  // Rounding to the nearest level on a width x height region whose coef and level rows are stride apart (the tunes grain
  // and film): magnitude = min( maxLevel, ( |coef| x scale + ( 1 << ( shift - 1 ) ) ) >> shift ) with coef's sign, scale
  // being quantCoef[n] (rows stride apart) or, with quantCoef nullptr, the flat scale. Returns the sum of the
  // magnitudes. Every magnitude before the clip must fit 31 bits.
  TCoeff  ( *xQuantNearest )      ( const TCoeff* coef, const int* quantCoef, int scale, ptrdiff_t stride, int width, int height,
                                    int shift, TCoeff maxLevel, TCoeffSig* level );
  // The highest scan position below numScanPos whose level is not 0, or -1. scan: the block's grouped scan, width the
  // block's width (the stride of level); log2SbbWidth / log2SbbHeight its sub-block size. With 4x4 sub-blocks
  // numScanPos must be a whole number of sub-blocks: the SIMD versions test them whole. The C version is also used by
  // the SIMD versions for other sub-block sizes.
  int     ( *xLastLevelScanPos )  ( const TCoeffSig* level, int width, const ScanElement* scan, int numScanPos, int log2SbbWidth,
                                    int log2SbbHeight );
  static int lastLevelScanPosCore ( const TCoeffSig* level, int width, const ScanElement* scan, int numScanPos, int log2SbbWidth,
                                    int log2SbbHeight );
  // Noise normalization's test (the tune grain): mask[n] = -1 where level n is not 0 and the coefficient lies between
  // threshold16 / 16 and ( 32 - threshold16 ) / 16 of a quantizer step above it (scaled = |coef| x scale, a step
  // 1 << shift; scale as in xQuantNearest), else 0. On a width x height region, rows stride apart; 0 < threshold16 < 16.
  void    ( *xRaisableLevels )    ( const TCoeff* coef, const int* quantCoef, int scale, const TCoeffSig* level, ptrdiff_t stride,
                                    int width, int height, int shift, int threshold16, TCoeffSig* mask );

protected:
  int      m_RDOQ;
  bool     m_useRDOQTS;
  double   m_dLambda;
  TCoeffSig m_tmpBdpcm[1 << ( MAX_TB_LOG2_SIZEY << 1 )];
  int      m_thrVal;
  int      m_sbbSkipThrVal;   // the all-zero sub-block limit of RDOQ2 and DQ in half quantization steps, 6 fractional bits (0: off)

private:
  double   m_lambdas[MAX_NUM_COMP];
  bool     m_scalingListEnabled;
  bool     m_isScalingListOwner;

  int      *m_quantCoef            [SCALING_LIST_SIZE_NUM][SCALING_LIST_SIZE_NUM][SCALING_LIST_NUM][SCALING_LIST_REM_NUM]; ///< array of quantization matrix coefficient 4x4
  int      *m_dequantCoef          [SCALING_LIST_SIZE_NUM][SCALING_LIST_SIZE_NUM][SCALING_LIST_NUM][SCALING_LIST_REM_NUM]; ///< array of dequantization matrix coefficient 4x4
};// END CLASS DEFINITION Quant

} // namespace vvenc

//! \}

