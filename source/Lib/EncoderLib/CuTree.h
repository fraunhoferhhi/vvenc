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


/** \file     CuTree.h
    \brief    look-ahead stage for CU-tree adaptive quantization
*/

#pragma once

#include "CommonLib/CommonDef.h"
#include "CommonLib/MCTF.h"
#include "CommonLib/RdCost.h"
#include "EncStage.h"

#include <functional>
#include <map>
#include <memory>

//! \ingroup EncoderLib
//! \{

namespace vvenc {

class NoMallocThreadPool;

// Quantizer of the block coder, in the unnormalised N x N Hadamard domain (N times the orthonormal one):
// level = ( |c| * scale + round ) >> 16, dequantised |c| = ( level * deqStep + 8 ) >> 4.
struct TplQuant
{
  int32_t scale;      // 2^16 / step
  int32_t round;      // dead-zone rounding offset, 2^16 units
  int32_t deqStep;    // step, 2^4 units
};

// The analysis works on half-resolution luma in N x N blocks, N = 8 or 16 (16x16 or 32x32 at full resolution, set
// by vvenc_config::m_cuTreeBlockSize). The block kernels come in one version per size, indexed by TplBlkSize.
enum TplBlkSize { TPL_BLK_8 = 0, TPL_BLK_16 = 1, NUM_TPL_BLK_SIZES = 2 };
static constexpr int tplBlkSide( int sizeIdx ) { return 8 << sizeIdx; }

// Codes the N x N residual org - pred: Hadamard transform, quantization, and when recon is given the inverse
// transform added to pred. Returns the squared coefficient error in the unnormalised domain (N^2 times the error in
// samples) and the estimated bits (Exp-Golomb length of each level plus sign and significance).
typedef void ( *TplCodeBlockFn )( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride,
                                  const TplQuant& quant, int maxVal, int64_t& dist, int& bits );

template<int N>
void tplCodeBlockCore( const Pel* org, ptrdiff_t orgStride, const Pel* pred, Pel* recon, ptrdiff_t reconStride,
                       const TplQuant& quant, int maxVal, int64_t& dist, int& bits );

// Bilinear prediction of an N x N block from the ( N + 1 )^2 reference samples at src, at the fractional position
// ( fx, fy ) in 1/16 sample.
typedef void ( *TplPredBlockFn )( const Pel* src, ptrdiff_t srcStride, int fx, int fy, Pel* dst );

template<int N>
void tplPredBlockCore( const Pel* src, ptrdiff_t srcStride, int fx, int fy, Pel* dst );

// The squared error between the N x N block at org and its bilinear prediction from src at ( fx, fy ), as
// TplPredBlockFn predicts it: the fractional motion search's cost without storing the prediction.
typedef int ( *TplPredErrorFn )( const Pel* src, ptrdiff_t srcStride, int fx, int fy, const Pel* org, ptrdiff_t orgStride );

// One row of 2x2 averages, ( a + b + c + d + 2 ) >> 2.
typedef void ( *TplDownsampleRowFn )( const Pel* src, ptrdiff_t srcStride, Pel* dst, int dstWidth );

void tplDownsampleRowCore( const Pel* src, ptrdiff_t srcStride, Pel* dst, int dstWidth );

// For each of numUnits units of BPU x BPU analysis blocks side by side, from the first block of the block arrays (rows
// stride blocks apart): the sums over its blocks of the propagated distortion propDist, the propagated rate propRate
// and the coding distortion distRec, each added in raster order. Additions only: a multiply-add may be fused into one
// rounding by some compilers and not by others, so the caller applies lambda to the sums. Indexed by TplBlkSize: BPU 4
// for 8x8 blocks, 2 for 16x16.
typedef void ( *TplUnitSumsFn )( const double* propDist, const double* propRate, const float* distRec, ptrdiff_t stride,
                                 int numUnits, double* propDistSum, double* propRateSum, double* distSum );

template<int BPU>
void tplUnitSumsCore( const double* propDist, const double* propRate, const float* distRec, ptrdiff_t stride,
                      int numUnits, double* propDistSum, double* propRateSum, double* distSum );

// ====================================================================================================================
// CU-tree adaptive quantization
//
// CU-tree (the macroblock-tree of x264, J. Garrett-Glaser 2009) lowers the QP of blocks that later pictures predict
// from, so the bits spent on them improve every picture that copies them. This stage estimates that dependency
// with the temporal dependency model (TPL) of J. Han, P. Wilkins, Y. Xu, J. Bankoski, "A quantitative approach to
// the temporal dependency in video coding", arXiv:2108.11586, 2021, which libaom uses. MB-tree measures the
// dependency on source samples, which overstates it where quantization removes the detail (film grain, low rates).
// TPL codes every block at its picture's QP from both the original and a reconstructed reference; the extra
// distortion and rate caused by the reference's coding error is what propagates.
//
// The analysis runs on half-resolution luma in 8x8 or 16x16 blocks (see TplBlkSize), in coding order. The stage
// holds back the pictures of a GOP until the next GOP has arrived, because the GOP's key picture is also
// referenced by the next one. The result is a QP offset per CTU, applied where QPA and the frame QP apply the
// block importance mapping (BIM) offsets, which CU-tree replaces.
// ====================================================================================================================

class RateCtrl;

class CuTree : public EncStage
{
public:
  CuTree();
  virtual ~CuTree();

  void init( const VVEncCfg& encCfg, const RateCtrl* rateCtrl, NoMallocThreadPool* threadPool );

  // number of pictures the stage holds in addition to the encoder's own GOP queue
  static int getNumLookAheadPics( const VVEncCfg& encCfg );

  // The reference pictures of a picture as the encoder will build its lists (see CuTree.cpp), public for the unit test.
  enum class RefState { AVAILABLE, MISSING, NOT_ARRIVED };
  struct PocCodingNum
  {
    int poc       = -MAX_INT;   // -MAX_INT and -1: none
    int codingNum = -1;
  };
  struct RefContext             // what decides which references a picture can use
  {
    int          poc;
    int          codingNum;
    PocCodingNum idr;           // the IDR coded last before the picture
    PocCodingNum irap;          // the IRAP coded last before it among those with a lower POC
    int          lastPoc;       // the highest POC received
    bool         flush;         // no more pictures will arrive
  };
  static bool     isCodedAsIdr( bool isIrap, int poc, bool cra, bool poc0idr, bool& idrAbove0 );
  static RefState refState    ( int refPoc, int refCodingNum, const RefContext& ctx );
  static bool     selectRefs  ( const GOPEntry& gopEntry, const RefContext& ctx,
                                const std::function<int( int )>& codingNumOf, int refPoc[2] );

  TplCodeBlockFn     m_codeBlock[NUM_TPL_BLK_SIZES];   // kernels per block size, SIMD where available
  TplPredBlockFn     m_predBlock[NUM_TPL_BLK_SIZES];
  TplPredErrorFn     m_predError[NUM_TPL_BLK_SIZES];   // AVX2 only; elsewhere the search predicts, then measures
  TplDownsampleRowFn m_downsampleRow;
  TplUnitSumsFn      m_unitSums[NUM_TPL_BLK_SIZES];    // per-unit sums of the tune grain and film block QPs

#if defined( TARGET_SIMD_X86 ) && ENABLE_SIMD_OPT
  void initCuTree_X86();
  template <X86_VEXT vext>
  void _initCuTree_X86();
#endif
#if defined( TARGET_SIMD_ARM ) && ENABLE_SIMD_OPT
  void initCuTreeARM();
  template <ARM_VEXT vext>
  void _initCuTreeARM();
#endif

protected:
  virtual void initPicture    ( Picture* pic );
  virtual void processPictures( const PicList& picList, AccessUnitList& auList, PicList& doneList, PicList& freeList );

private:
  struct Frame;

  const VVEncCfg*                       m_encCfg;
  const RateCtrl*                       m_rateCtrl;      // gives the analysis QP with look-ahead rate control (CuTreePicStrength)
  NoMallocThreadPool*                   m_threadPool;
  MCTF                                  m_motionSearch;  // provides the integer motion search of the coarsest level
  RdCost                                m_rdCost;        // provides the SIMD Hadamard SATD
  FpDistFunc                            m_hadFunc;
  int                                   m_lookAheadPics;
  int                                   m_blkSizeIdx;    // TplBlkSize of the analysis blocks
  int                                   m_blkSize;       // their side at half resolution
  int                                   m_blkWidth;      // width and height of the picture in analysis blocks
  int                                   m_blkHeight;
  int                                   m_qpBDOffset;
  int                                   m_analysisQP;    // the QP whose QP cascade the analysis codes the pictures at
  double                                m_lambdaLeaf;    // Lagrange multiplier at the QP of unreferenced pictures
  double                                m_noiseVar;      // CuTreePicStrength: mean MCTF noise estimate of the latest batch's T2 pictures
  std::map<int, std::unique_ptr<Frame>> m_frames;        // analysis data by POC, kept while it can still be referenced
  // the IRAP and the IDR picture coded last among the erased ones
  PocCodingNum                          m_lastErasedIrap;
  PocCodingNum                          m_lastErasedIdr;

  void   xForEachRow         ( int numRows, const std::function<void( int )>& fn ) const;
  void   xSetAnalysisQP      ( int qp );
  void   xDownsample         ( const PelStorage& src, PelStorage& dst ) const;
  double xMeanAbsDiff        ( const PelStorage& a, const PelStorage& b ) const;
  bool   xIsBatchReady       ( const PicList& picList, int& batchEndPoc ) const;
  Frame* xFindFrame          ( int poc ) const;
  void   xMarkRandomAccess   ( const PicList& picList );
  void   xGetRefContext      ( const Frame& cur, bool flush, RefContext& ctx ) const;
  void   xAnalyse            ( Frame& frame, Picture* pic, bool flush );
  void   xEstimateMotion     ( const Frame& cur, const Frame& ref, Array2D<MotionVector>& mvs ) const;
  void   xSearchInteger      ( const PelStorage& curPic, const PelStorage& refPic, const Array2D<MotionVector>& coarse, Array2D<MotionVector>& mvs ) const;
  void   xSearchFractional   ( const Frame& cur, const Frame& ref, const Array2D<MotionVector>& coarse, Array2D<MotionVector>& mvs ) const;
  void   xPropagate          ( int firstPoc );
  void   xDistribute         ( Frame& ref, int bx, int by, const MotionVector& mv, double dist, double rate ) const;
  void   xSetPicQpOffsets    ( const std::vector<Picture*>& codingOrder, int batchEndPoc );
  void   xSetQpOffsets       ( const Frame& frame, Picture* pic ) const;
  void   xSetTplQps       ( const Frame& frame, Picture* pic ) const;
};

} // namespace vvenc

//! \}

