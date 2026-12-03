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
/** \file     RdCost.h
    \brief    RD cost computation classes (header)
*/

#pragma once

#include "CommonDef.h"
#include "Mv.h"
#include "Unit.h"
#include "Slice.h"

#include <math.h>

//! \ingroup CommonLib
//! \{

namespace vvenc {

struct PsyTuneCfg;
  
#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_DIST
using namespace x86_simd;
#endif
#if defined(TARGET_SIMD_ARM)  && ENABLE_SIMD_OPT_DIST
using namespace arm_simd;
#endif

class DistParam;

// ====================================================================================================================
// Type definition
// ====================================================================================================================

// for function pointer
typedef Distortion( *FpDistFunc   )( const DistParam& );
typedef void      ( *FpDistFuncX5 )( const DistParam&, Distortion*, bool );
// The SADs of four reference positions. A result above maximumDistortionForEarlyExit may be a partial sum.
typedef void      ( *FpSadFourPositions )( const DistParam&, const Pel* const*, Distortion* );

// ====================================================================================================================
// Class definition
// ====================================================================================================================

/// distortion parameter class
class DistParam
{
public:
  CPelBuf               org;
  CPelBuf               cur;
  FpDistFunc            distFunc  = nullptr;
  FpDistFuncX5          dmvrSadX5 = nullptr;
  FpSadFourPositions    sadFourPositions = nullptr; // SADs of four reference positions; null where no kernel exists
#if ENABLE_MEASURE_SEARCH_SPACE
  FpDistFunc            xDistFunc = nullptr;
#endif
  int                   bitDepth    = 0;
  int                   subShift    = 0;
  ComponentID           compID      = MAX_NUM_COMP;
  bool                  applyWeight = false;     // whether weighted prediction is used or not
  Distortion            maximumDistortionForEarlyExit = MAX_DISTORTION; /// During cost calculations, if distortion exceeds this value, cost calculations may early-terminate.
  const WPScalingParam* wpCur   = nullptr;           // weighted prediction scaling parameters for current ref
  const CPelBuf*        orgLuma = nullptr;

  const Pel*            mask        = nullptr;
  int                   maskStride  = 0;
  int                   stepX       = 0;
  int                   maskStride2 = 0;

  DistParam() = default;

  // org and cur have the same size and the kernels only read org's, so cur's width and height stay 0
  DistParam( const Pel* _org, int _orgStride, const Pel* _cur, int _curStride, int _width, int _height, FpDistFunc _distFunc, int _bitDepth, int _subShift, ComponentID _compID )
    : distFunc(_distFunc), bitDepth(_bitDepth), subShift(_subShift), compID(_compID)
  {
    org.buf    = _org;
    org.stride = _orgStride;
    org.width  = _width;
    org.height = _height;
    cur.buf    = _cur;
    cur.stride = _curStride;
  }
};

/// RD cost computation class
class RdCost
{
public:
  Distortion ( *m_fxdWtdPredPtr )( const DistParam& dp, uint32_t fixedWeight );
  // the bits of getBitsMultiplePredsIBC( x0 + i * xStep, y ) for i = 0 ... count - 1, with the given predictors
  void       ( *m_bvBitsLineIBC )( const Mv* predictors, const int x0, const int xStep, const int count, const int y, const bool useIMV, unsigned* bits );
  // AC bias (getAcEnergyGap): the sum over the width x height block's 8x8 tiles (4x4 tiles where it is under 8 wide or
  // high; both at least 4) of | AC energy of the source - AC energy of rec (+ resi) |. 10-bit samples: rec is a clipped prediction or
  // reconstruction in [0, 1023], which the SIMD versions keep in 16 bits; resi may be null.
  // The source's energies are given: the one of the tile in tile row ty and column tx is
  // orgEnergies[ty * orgEnergyStride + tx * orgEnergyStep].
  int64_t    ( *m_acEnergyGap )( const int32_t* orgEnergies, ptrdiff_t orgEnergyStride, int orgEnergyStep, const Pel* rec, ptrdiff_t recStride, const Pel* resi, ptrdiff_t resiStride, int width, int height );
  // the AC energies of numTiles tile x tile blocks (tile 8 or 4) of 10-bit samples, step samples apart in a row from src
  void       ( *m_acTileEnergies )( const Pel* src, ptrdiff_t stride, int tile, int step, int numTiles, int32_t* energies );

  // for distortion
  FpDistFunc              m_afpDistortFunc[2][DF_TOTAL_FUNCTIONS]; // [eDFunc]
  FpDistFuncX5            m_afpDistortFuncX5[2]; // [eDFunc]
  FpSadFourPositions      m_afpSadFourPositions[8] = {}; // [log2 of the width], SAD at bit depths up to 10 without weights

private:
  vvencCostMode           m_costMode;
  double                  m_distortionWeight[MAX_NUM_COMP]; // only chroma values are used.
  double                  m_dLambda;
  double                  m_dLambda_unadjusted; // TODO: check is necessary
  double                  m_DistScaleUnadjusted;

  std::vector<uint32_t>   m_lumaLevelToWeightPLUT;

  double                  m_chromaWeight;
  ChromaFormat            m_cf;
  double                  m_DistScale;
  double                  m_dLambdaMotionSAD;

  // for motion cost
  Mv                      m_mvPredictor;
  Mv                      m_bvPredictors[2];
  double                  m_motionLambda;
  // The motion search asks for the cost of a bit count at every position it tests. A multiplication and a conversion back take longer than this lookup.
  static const uint32_t   MOTION_COST_TABLE_SIZE = 128;
  Distortion              m_motionCost[MOTION_COST_TABLE_SIZE];
  int                     m_iCostScale;
  double                  m_dCostIBC;
  // the tunes' rules (PsyTune.h), set for each slice by setPsyTuneSlice; all 0: off
  double                  m_acBias     = 0.0;      // AC bias of the slice's pictures in the full-RD distortion
  double                  m_acBiasFast = 0.0;      // the same in the SATD candidate lists
  int                     m_txBiasLevel     = 0;        // PsyTuneCfg::txBias, Essential's --tx-bias level (0: off)
  bool                    m_txBiasFast = false;    // the TX-bias factor in the SATD candidate lists too
  int                     m_psyTemporalId = 0;        // the slice's temporal layer (TX bias weighs intra blocks by it)
public:
  RdCost();
  virtual ~RdCost();

  void          create( bool enableOpt = true );

#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_DIST
  void          initRdCostX86();
  template <X86_VEXT vext>
  void          _initRdCostX86();
#endif

#if defined(TARGET_SIMD_ARM)  && ENABLE_SIMD_OPT_DIST
  void initRdCostARM();
  template<ARM_VEXT vext>
  void _initRdCostARM();
#endif   // TARGET_SIMD_ARM

  void          setDistortionWeight ( const ComponentID compID, const double distortionWeight ) { m_distortionWeight[compID] = distortionWeight; }
  void          setLambda           ( double dLambda, const BitDepths &bitDepths );
  void          setCostMode         ( vvencCostMode m )                      { m_costMode = m; }

  double        getLambda           ( bool unadj = false )              { return unadj ? m_dLambda_unadjusted : m_dLambda; }
  double        getChromaWeight     ()                                  { return ((m_distortionWeight[COMP_Cb] + m_distortionWeight[COMP_Cr]) / 2.0); }
  double        calcRdCost          ( uint64_t fracBits, Distortion distortion, bool useUnadjustedLambda = true ) const
  {
    return ( useUnadjustedLambda ? m_DistScaleUnadjusted : m_DistScale ) * double( distortion ) + double( fracBits );
  }

  // The tunes' rules (PsyTune.h): AC bias and TX bias of SVT-AV1-HDR's film-grain tune. Separate from the
  // psy-rd above, which they do not touch.
  void          setPsyTuneSlice         ( const PsyTuneCfg& psyTune, bool intraSlice, int temporalId );
  bool          usePsyTuneDist          ()                            const { return m_acBias > 0.0 || m_txBiasLevel > 0; }
  bool          useAcBiasFast    ()                            const { return m_acBiasFast > 0.0; }
  // The full-RD distortion of a transform block: its SSE (as getDistPart returns it) with the TX-bias factors of the
  // block's CU, plus the AC-bias term of the reconstruction rec, or rec + resi when resi is given (not clipped)
  Distortion    getPsyTuneDist          ( Distortion sse, const CodingUnit& cu, const CompArea& block, const CPelBuf& org, const CPelBuf& rec, const CPelBuf& resi = CPelBuf() ) const;
  // its two parts
  Distortion    scaleTxBias      ( Distortion sse, const CodingUnit& cu, const CompArea& block ) const;
  Distortion    getAcBiasDist    ( const Picture& pic, const CompArea& block, const CPelBuf& org, const CPelBuf& rec ) const { return xAcBiasDist( pic, block, org, rec, CPelBuf(), m_acBias ); }
  // the AC-bias term of a luma prediction for a SATD candidate list whose cost is distortion + sadLambda x bits
  double        getAcBiasFastCost( const Picture& pic, const CompArea& block, const CPelBuf& org, const CPelBuf& pred, double sadLambda ) const;
  // what the TX-bias factor of an inter candidate adds to its cost in such a list (0 for a candidate without a factor)
  double        getTxBiasFastCost( const CodingUnit& cu, const CPelBuf& org, const CPelBuf& pred, int bitDepth, double sadLambda );
  // the sum over the block's 8x8 (4x4) tiles of | AC energy of org - AC energy of rec (+ resi) |, in SVT-AV1-HDR's
  // 10-bit units. block: org's position in the picture (the source's energies come from its table where they can)
  int64_t       getAcEnergyGap     ( const Picture& pic, const CompArea& block, const CPelBuf& org, const CPelBuf& rec, const CPelBuf& resi ) const;
  // the source's AC energies of a picture for the AC bias (Picture::orgAcEnergy), once before its CTUs are coded
  void          buildOrgAcEnergies ( Picture& pic ) const;
private:
  Distortion    xAcBiasDist      ( const Picture& pic, const CompArea& block, const CPelBuf& org, const CPelBuf& rec, const CPelBuf& resi, double acBias ) const;
public:

  void          setDistParam        ( DistParam &rcDP, const CPelBuf& org, const Pel* piRefY , int iRefStride, int bitDepth, ComponentID compID, int subShiftMode = 0, int useHadamard = 0 );
  DistParam     setDistParam        ( const CPelBuf& org, const CPelBuf& cur, int bitDepth, DFunc dfunc );
  DistParam     setDistParam        ( const Pel* pOrg, const Pel* piRefY, int iOrgStride, int iRefStride, int bitDepth, ComponentID compID, int width, int height, int subShift, bool isDMVR = false );
  void          setDistParamGeo     ( DistParam &rcDP, const CPelBuf& org, const Pel *piRefY, int iRefStride, const Pel *mask, int iMaskStride, int stepX, int iMaskStride2, int bitDepth, ComponentID compID );

  double        getMotionLambda     ()                      const { return m_dLambdaMotionSAD; }
  void          selectMotionLambda  ()                            { if( m_motionLambda != getMotionLambda() ) { setMotionLambda( getMotionLambda() ); } }
  void          setPredictor        ( const Mv& rcMv )            { m_mvPredictor = rcMv; }
  void          setCostScale        ( int iCostScale )            { m_iCostScale = iCostScale; }
  Distortion    getCost             ( uint32_t b )          const { return b < MOTION_COST_TABLE_SIZE ? m_motionCost[b] : Distortion( m_motionLambda * b ); }
  // for motion cost
  static uint32_t    xGetExpGolombNumberOfBits( int iVal )
  {
    CHECKD( iVal == std::numeric_limits<int>::min(), "Wrong value" );

#if ENABLE_SIMD_OPT && defined( TARGET_SIMD_X86 )
    // the proper Log2 is not restricted to 0...MAX_CU_SIZE
    return 1 + ( Log2( iVal <= 0 ? ( unsigned( -iVal ) << 1 ) + 1 : unsigned( iVal << 1 ) ) << 1 );
#else
    unsigned uiLength2 = 1, uiTemp2 = ( iVal <= 0 ) ? ( unsigned( -iVal ) << 1 ) + 1 : unsigned( iVal << 1 );

    while( uiTemp2 > MAX_CU_SIZE )
    {
      uiLength2 += ( MAX_CU_DEPTH << 1 );
      uiTemp2  >>=   MAX_CU_DEPTH;
    }

    return uiLength2 + ( Log2(uiTemp2) << 1 );
#endif
  }
  Distortion     getCostOfVectorWithPredictor( const int x, const int y, const unsigned imvShift )  { return getCost( getBitsOfVectorWithPredictor( x, y, imvShift ) ); }
  uint32_t       getBitsOfVectorWithPredictor( const int x, const int y, const unsigned imvShift )  { return getBitsOfVectorHor( x, imvShift ) + getBitsOfVectorVer( y, imvShift ); }
  // the two halves of getBitsOfVectorWithPredictor: each depends on one component only
  uint32_t       getBitsOfVectorHor( const int x, const unsigned imvShift ) const { return xGetExpGolombNumberOfBits( ( ( x * ( 1 << m_iCostScale ) ) - m_mvPredictor.hor ) >> imvShift ); }
  uint32_t       getBitsOfVectorVer( const int y, const unsigned imvShift ) const { return xGetExpGolombNumberOfBits( ( ( y * ( 1 << m_iCostScale ) ) - m_mvPredictor.ver ) >> imvShift ); }

  void           saveUnadjustedLambda ();
  void           setMotionLambda      ( double motionLambda );
  void           setChromaFormat      ( ChromaFormat cf )   { m_cf = cf; }
  void           setPredictorsIBC     (Mv* pcMv)
  {
    for (int i = 0; i < 2; i++)
    {
      m_bvPredictors[i] = pcMv[i];
    }
  }
  void           getMotionCostIBC(int add) { m_dCostIBC = m_dLambdaMotionSAD + add; }
  Distortion     getBvCostMultiplePredsIBC(int x, int y, bool useIMV);
  Distortion     getBvCostIBC         ( const unsigned bits ) const { return Distortion( m_dCostIBC * bits ); }
  // the bits of the block vectors ( x0 + i * xStep, y ), i = 0 ... count - 1, as getBitsMultiplePredsIBC
  void           getBvBitsRowIBC      ( const int x0, const int xStep, const int count, const int y, const bool useIMV, unsigned* bits ) const
  {
    m_bvBitsLineIBC( m_bvPredictors, x0, xStep, count, y, useIMV, bits );
  }
  // the bits of the block vectors ( x, y0 + i * yStep ): the estimate is symmetric in the two components, so this is
  // the row of the transposed vectors
  void           getBvBitsColumnIBC   ( const int x, const int y0, const int yStep, const int count, const bool useIMV, unsigned* bits ) const
  {
    const Mv transposed[2] = { Mv( m_bvPredictors[0].ver, m_bvPredictors[0].hor ), Mv( m_bvPredictors[1].ver, m_bvPredictors[1].hor ) };
    m_bvBitsLineIBC( transposed, y0, yStep, count, x, useIMV, bits );
  }
	
  static Distortion xGetSAD8          ( const DistParam& pcDtParam );
  static Distortion xGetSAD16         ( const DistParam& pcDtParam ); // needs to be public for xGetSAD_MxN_SIMD ( NOTE: they are all public in vvenc )
  static void       xGetSAD16X5       ( const DistParam& pcDtParam, Distortion* cost, bool isCalCentrePos ); // needs to be public for xGetSADX5_16xN_SIMD ( NOTE: they are all public in vvenc )

  static Distortion xGetSSE           ( const DistParam& pcDtParam );
  static Distortion xGetSSE4          ( const DistParam& pcDtParam );
  static Distortion xGetSSE8          ( const DistParam& pcDtParam );
  static Distortion xGetSSE16         ( const DistParam& pcDtParam );
  static Distortion xGetSSE32         ( const DistParam& pcDtParam );
  static Distortion xGetSSE64         ( const DistParam& pcDtParam );
  static Distortion xGetSSE128        ( const DistParam& pcDtParam );


  static Distortion xGetSAD           ( const DistParam& pcDtParam );
  static Distortion xGetSAD4          ( const DistParam& pcDtParam );
  static Distortion xGetSAD32         ( const DistParam& pcDtParam );
  static Distortion xGetSAD64         ( const DistParam& pcDtParam );
  static Distortion xGetSAD128        ( const DistParam& pcDtParam );
  static Distortion xGetSADwMask      ( const DistParam &pcDtParam );
  
  static void       xGetSAD8X5        ( const DistParam& pcDtParam, Distortion* cost, bool isCalCentrePos );
  
  static Distortion xCalcHADs2x2      ( const Pel* piOrg, const Pel* piCur, int iStrideOrg, int iStrideCur );
  static Distortion xGetHAD2SADs      ( const DistParam& pcDtParam );
  static int64_t    xAcEnergyGap     ( const int32_t* orgEnergies, ptrdiff_t orgEnergyStride, int orgEnergyStep, const Pel* rec, ptrdiff_t recStride, const Pel* resi, ptrdiff_t resiStride, int width, int height );
  static void       xAcTileEnergies  ( const Pel* src, ptrdiff_t stride, int tile, int step, int numTiles, int32_t* energies );
  // stop: return the partial sum after a row of tiles once it exceeds maximumDistortionForEarlyExit (DF_HAD_STOP*)
  template<bool fastHad, bool stop = false>
  static Distortion xGetHADs          ( const DistParam& pcDtParam );
  static bool       xHadStops         ( Distortion sum, const DistParam& dp ) { return ( sum >> DISTORTION_PRECISION_ADJUSTMENT( dp.bitDepth ) ) > dp.maximumDistortionForEarlyExit; }

#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_DIST

  template<X86_VEXT vext>
  static Distortion xGetSSE_SIMD    ( const DistParam& pcDtParam );
  template<int iWidth, X86_VEXT vext>
  static Distortion xGetSSE_NxN_SIMD( const DistParam& pcDtParam );

  template<X86_VEXT vext>
  static Distortion xGetSAD_SIMD    ( const DistParam& pcDtParam );
  template<int iWidth, X86_VEXT vext>
  static Distortion xGetSAD_NxN_SIMD( const DistParam& pcDtParam );

  template <X86_VEXT vext>
  static void xGetSADX5_8xN_SIMD    ( const DistParam& rcDtParam, Distortion* cost, bool isCalCentrePos );
  template <X86_VEXT vext>
  static void xGetSADX5_16xN_SIMD_X86   ( const DistParam& rcDtParam, Distortion* cost, bool isCalCentrePos );

  template<X86_VEXT vext, bool fastHad, bool stop = false>
  static Distortion xGetHADs_SIMD   ( const DistParam& pcDtParam );
  template<X86_VEXT vext>
  static Distortion xGetHAD2SADs_SIMD( const DistParam &rcDtParam );

  template<X86_VEXT vext> 
  static Distortion xGetSADwMask_SIMD( const DistParam &pcDtParam );
#endif

  unsigned int   getBitsMultiplePredsIBC(int x, int y, bool useIMV);

  Distortion   getDistPart( const CPelBuf& org, const CPelBuf& cur, int bitDepth, const ComponentID compId, DFunc eDFunc );

  void initLumaLevelToWeightTable( int lumaBD );
};// END CLASS DEFINITION RdCost

} // namespace vvenc

//! \}

