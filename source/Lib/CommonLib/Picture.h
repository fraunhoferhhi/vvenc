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
/** \file     Picture.h
 *  \brief    Description of a coded picture
 */

#pragma once

#include "CommonDef.h"
#include "Common.h"
#include "Unit.h"
#include "Slice.h"
#include "CodingStructure.h"
#include "BitStream.h"
#include "PsyTune.h"

#include <deque>
#include <chrono>
#include <atomic>
#include <memory>

//! \ingroup CommonLib
//! \{

namespace vvenc {

class SEI;
class SEIDecodedPictureHash;
class EncRCPic;
class PicShared;
class MsgLog;

typedef std::list<SEI*> SEIMessages;


struct StopClock
{
  StopClock() : m_startTime(), m_timer() {}

  int  getTimerInSec() const { return (int)std::chrono::duration_cast<std::chrono::seconds>( m_timer ).count(); };
  void resetTimer()          { m_timer = std::chrono::steady_clock::duration::zero(); }
  void startTimer()          { m_startTime  = std::chrono::steady_clock::now(); }
  void stopTimer()           { auto endTime = std::chrono::steady_clock::now(); m_timer += endTime - m_startTime; m_startTime = endTime; }

  std::chrono::steady_clock::time_point m_startTime;
  std::chrono::steady_clock::duration   m_timer;
};


struct PicVisAct
{
  PicVisAct()
    : spatAct       { 0, 0 }
    , prevTL0spatAct{ 0, 0 }
    , visAct        ( 0 )
    , visActTL0     ( 0 )
  {
  }
  void reset() { *this = PicVisAct(); }
  uint16_t spatAct[MAX_NUM_CH];
  uint16_t prevTL0spatAct[MAX_NUM_CH];
  uint16_t visAct;
  uint16_t visActTL0;
};

struct Picture;

class BlkStat
{
public:
  BlkStat()
    : m_bResetAMaxBT( true )
  {
  }

  ~BlkStat()
  {
  }

  void storeBlkSize ( const Picture& pic );
  void updateMaxBT  ( const Slice& slice, const BlkStat& blkStat );
  void setSliceMaxBT( Slice& slice );

protected:
  uint32_t m_uiBlkSize[NUM_AMAXBT_LAYER];
  uint32_t m_uiNumBlk[NUM_AMAXBT_LAYER];
  uint32_t m_uiPrevISlicePOC;
  bool     m_bResetAMaxBT;
};

struct PicApsGlobal{
  int      poc;
  unsigned tid;
  bool     initalized = false;
  int      refCnt = 0;
  ParameterSetMap<APS> apsMap;
  PicApsGlobal( int _p ) : poc(_p), tid(MAX_UINT), apsMap( MAX_NUM_APS * MAX_NUM_APS_TYPE ) {}
  PicApsGlobal( int _p, unsigned _t ) : poc(_p), tid(_t), apsMap( MAX_NUM_APS * MAX_NUM_APS_TYPE ) {}
};

// Film grain analysis: the 16x16 DCT power of a picture component's flat original blocks with one 8-bit block mean, and of
// the same blocks of the reconstruction, summed over the picture (FGAnalyzer::lostGrainSpectra). The film grain SEI is
// scaled down to the grain power the coding lost (EncGOP::xScaleToLostGrain).
struct LostGrainSpectrum
{
  int    mean8  = 0;
  int    blocks = 0;
  double orig[ 256 ] = {};
  double reco[ 256 ] = {};
};

struct QmTables;

struct Picture : public UnitArea
{
  // tune grain / film AC bias: the source's AC energies of the 8x8 [.][0] and 4x4 [.][1] tiles at every 4-sample grid
  // position of each component (acGridW[comp] per row), of the source the CU search reads (the filtered one where MCTF
  // made it); built by RdCost::buildOrgAcEnergies before the picture's CTUs are coded, empty when the AC bias is off
  std::vector<int32_t> orgAcEnergy[MAX_NUM_COMP][2];
  int                  acGridW[MAX_NUM_COMP] = {};
  // The tunes' rules (PsyTune.h), set before the picture's CTUs are coded (EncSlice::xInitPsyTunePicture): the QP of
  // each 64x64 block against the slice QP, from the variance boost and TPL, blockQpUnitsPerRow per row (empty when both
  // are off); the levels of the quantization matrices the picture's scaling lists are made from, and the quantizer
  // tables of those lists (QmTableStore), held until the picture's access unit is written
  std::vector<int8_t>  blockQpOffsets64;
  int                  blockQpUnitsPerRow = 0;
  QmLevels             qmLevels;
  std::shared_ptr<const QmTables> qmTables;
  // Film's rules (EncSlice::initPic): the mean 8-bit luma of the source (-1: not measured; --luminance-qp-bias),
  // Essential's noisy-picture gate (film's noise gate), and on noisy pictures the cost factors in percent of
  // single-reference candidates and of the half-sample smoothing filter (film's single-reference and
  // smoothing-filter factors); 100: no factor
  int                  avgLuma8           = -1;
  bool                 isNoisy            = false;
  int                  uniPredBias        = 100;
  int                  smoothFilterBias   = 100;
  // Two-pass rate control with the tune's TPL: the picture's level, the reference QP of --sharpness in place of the
  // sequence's (Quant::xSharpnessRounding512); -1 elsewhere
  int                  sharpRefQp         = -1;
  uint32_t margin;
  Picture();

  void create( ChromaFormat _chromaFormat, const Size& size, unsigned _maxCUSize, unsigned _margin, bool _decoder );
  void reset();
  void destroy( bool bPicHeader );

  void linkSharedBuffers( PelStorage* origBuf, PelStorage* filteredBuf, PelStorage* prevOrigBufs[ NUM_QPA_PREV_FRAMES ], PicShared* picShared );
  void releasePrevBuffers();
  void releaseSharedBuffers();

  // The reconstruction and the motion field are needed from the start of the picture's encoding
  // until the picture is released, not while it waits in the GOP queue.
  void createEncodingBuffers();
  void releaseEncodingBuffers();

  void extendPicBorder();
  void finalInit( const VPS& vps, const SPS& sps, const PPS& pps, PicHeader* picHeader, XUCache& unitCache, std::mutex* mutex, APS** alfAps );
  void setSccFlags( const VVEncCfg* encCfg );

  int  getPOC()                                                     const { return poc; }

  const PelStorage& getOrigBuffer()                                       { return *m_sharedBufs[       PIC_ORIGINAL]; }
         PelUnitBuf getOrigBuf()                                          { return getSharedBuf(        PIC_ORIGINAL); }
  const CPelUnitBuf getOrigBuf()                                    const { return getSharedBuf(        PIC_ORIGINAL); }
  const CPelBuf     getOrigBuf(const ComponentID compID)            const { return getSharedBuf(compID, PIC_ORIGINAL); }
  const CPelBuf     getOrigBuf(const CompArea& blk)                 const { return getSharedBuf(blk,    PIC_ORIGINAL); }
  const CPelUnitBuf getOrigBuf(const UnitArea& unit)                const { return getSharedBuf(unit,   PIC_ORIGINAL); }

         PelBuf     getRecoBuf(const ComponentID compID)                  { return getPicBuf(compID, PIC_RECONSTRUCTION); }
  const CPelBuf     getRecoBuf(const ComponentID compID)            const { return getPicBuf(compID, PIC_RECONSTRUCTION); }
         PelBuf     getRecoBuf(const CompArea& blk)                       { return getPicBuf(blk,    PIC_RECONSTRUCTION); }
  const CPelBuf     getRecoBuf(const CompArea& blk)                 const { return getPicBuf(blk,    PIC_RECONSTRUCTION); }
         PelUnitBuf getRecoBuf(const UnitArea& unit)                      { return getPicBuf(unit,   PIC_RECONSTRUCTION); }
  const CPelUnitBuf getRecoBuf(const UnitArea& unit)                const { return getPicBuf(unit,   PIC_RECONSTRUCTION); }
         PelUnitBuf getRecoBuf()                                          { return getPicBuf(        PIC_RECONSTRUCTION); }
  const CPelUnitBuf getRecoBuf()                                    const { return getPicBuf(        PIC_RECONSTRUCTION); }
         int        getRecoBufStride(const ComponentID compID)      const { return m_picBufs[PIC_RECONSTRUCTION].bufs[compID].stride; }
  const  Pel*       getRecoBufPtr   (const ComponentID compID)      const { return m_picBufs[PIC_RECONSTRUCTION].bufs[compID].buf; }

  // The rows above a CTU top as the CTU line above was encoded, before its loop filters. The readers of unfiltered samples
  // there (intra reference samples, CCLM, the deblocking estimate EDO) use it, so a line is deblocked without waiting for the
  // encoding of the line below. blk lies in the bottom CTU_LINE_BOTTOM_ROWS (luma) rows of one CTU line.
  const CPelBuf     getRecoAboveCtuTop(const CompArea& blk)         const;
  // Keeps the bottom rows of an encoded CTU for getRecoAboveCtuTop (called before its deblocking may start).
  void              keepCtuBottomRows (const UnitArea& ctuArea);

        PelStorage& getFilteredOrigBuffer()                               { return *m_sharedBufs[       PIC_FILT_ORIGINAL]; }
         PelUnitBuf getFiltOrigBuf()                                      { return getSharedBuf(        PIC_FILT_ORIGINAL); }
  const CPelUnitBuf getFiltOrigBuf()                                const { return getSharedBuf(        PIC_FILT_ORIGINAL); }
  const CPelBuf     getFiltOrigBuf(const ComponentID compID)        const { return getSharedBuf(compID, PIC_FILT_ORIGINAL); }
  const CPelBuf     getFiltOrigBuf(const CompArea& blk)             const { return getSharedBuf(blk,    PIC_FILT_ORIGINAL); }
  const CPelUnitBuf getFiltOrigBuf(const UnitArea& unit)            const { return getSharedBuf(unit,   PIC_FILT_ORIGINAL); }

  const CPelBuf     getOrigBufPrev(const CompArea &blk, const PrevFrameType type) const;
  const CPelUnitBuf getOrigBufPrev(const PrevFrameType type) const;
  const CPelBuf     getOrigBufPrev(const ComponentID compID, const PrevFrameType type) const;

private:
         PelUnitBuf getPicBuf(                          const PictureType type)         { return m_picBufs[ type ]; }
  const CPelUnitBuf getPicBuf(                          const PictureType type)   const { return m_picBufs[ type ]; }
         PelBuf     getPicBuf(const ComponentID compID, const PictureType type)         { return m_picBufs[ type ].getBuf( compID ); }
  const CPelBuf     getPicBuf(const ComponentID compID, const PictureType type)   const { return m_picBufs[ type ].getBuf( compID ); }
         PelBuf     getPicBuf(const CompArea& blk,      const PictureType type)         { return ( !blk.valid() ) ? PelBuf() : m_picBufs[ type ].getBuf( blk ); }
  const CPelBuf     getPicBuf(const CompArea& blk,      const PictureType type)   const { return ( !blk.valid() ) ? PelBuf() : m_picBufs[ type ].getBuf( blk ); }
         PelUnitBuf getPicBuf(const UnitArea& unit,     const PictureType type);
  const CPelUnitBuf getPicBuf(const UnitArea& unit,     const PictureType type) const;

         PelUnitBuf getSharedBuf(                          const PictureType type)         { return *m_sharedBufs[ type ]; }
  const CPelUnitBuf getSharedBuf(                          const PictureType type)   const { return *m_sharedBufs[ type ]; }
         PelBuf     getSharedBuf(const ComponentID compID, const PictureType type)         { return  m_sharedBufs[ type ]->getBuf( compID ); }
  const CPelBuf     getSharedBuf(const ComponentID compID, const PictureType type)   const { return  m_sharedBufs[ type ]->getBuf( compID ); }
         PelBuf     getSharedBuf(const CompArea& blk,      const PictureType type)         { return ( !blk.valid() ) ? PelBuf() : m_sharedBufs[ type ]->getBuf( blk ); }
  const CPelBuf     getSharedBuf(const CompArea& blk,      const PictureType type)   const { return ( !blk.valid() ) ? PelBuf() : m_sharedBufs[ type ]->getBuf( blk ); }
         PelUnitBuf getSharedBuf(const UnitArea& unit,     const PictureType type);
  const CPelUnitBuf getSharedBuf(const UnitArea& unit,     const PictureType type) const;

public:
  CodingStructure*              cs;
  const VPS*                    vps;
  const DCI*                    dci;
  ParameterSetMap<APS>          picApsMap;
  std::deque<Slice*>            slices;
  std::vector<const Slice*>     ctuSlice;
  SEIMessages                   SEIs;
  BlkStat                       picBlkStat;
  std::vector<OutputBitstream>  sliceDataStreams;

  bool                          isInitDone;
  std::atomic_bool              isReconstructed;    // usable as a reference: reconstruction, motion and ALF APSs final
  std::atomic_bool              isEncoded;          // finalizePicture done too: slice data written, picture encoder free
  bool                          isBorderExtended;
  bool                          isReferenced;
  bool                          isNeededForOutput;
  bool                          isFinished;
  bool                          isLongTerm;
  bool                          isFlush;
  bool                          isInProcessList;
  bool                          precedingDRAP; // preceding a DRAP picture in decoding order

  const GOPEntry*               gopEntry;

  int                           refCounter;
  int                           poc;
  unsigned                      TLayer;
  int                           layerId;
  bool                          isSubPicBorderSaved;
  int                           sliceDataNumBins;
  uint64_t                      cts;
  bool                          ctsValid;
  int64_t                       picsInMissing;      // summed up missing frames on input
  int64_t                       picOutOffset;       // signalization of pic offset to re-calc dts
  bool                          isPreAnalysis;
  int64_t                       encStartOrder;      // 1, 2, ...: the order in which the pictures got a picture encoder (per EncGOP)

  PicShared*                    m_picShared;

  PelStorage                    m_picBufs[ NUM_PIC_TYPES ];
  PelStorage*                   m_sharedBufs[ NUM_PIC_TYPES ];
  PelStorage*                   m_bufsOrigPrev[ NUM_QPA_PREV_FRAMES ];

  std::vector<double>           ctuQpaLambda;
  std::vector<int>              ctuAdaptedQP;
  int                           gopAdaptedQP; // QP offset of GOP (delta relative to base QP)
  bool                          force2ndOrder; // force 2nd-order high-pass in activity calc.
  bool                          isSceneCutGOP;
  bool                          isSceneCutCheckAdjQP;
  bool                          isMeanQPLimited;
  std::mutex                    wppMutex;
  int                           picInitialQP;
  double                        picInitialLambda;
  double                        picQPFraction; // fractional part of the picture QP with a fractional --qp, applied by QPA
  int                           cuTreePicQpOffset; // QP that CuTreePicStrength added to the picture (picture offset, intra cap, noise floor), 0 without it
  int16_t                       picMemorySTA;
  PicVisAct                     picVA;
  std::vector<LostGrainSpectrum> lostGrainSpectra[ MAX_NUM_COMP ];   // ascending mean8; from the picture's end to its SEI
  double                        psnr[MAX_NUM_COMP];
  double                        mse [MAX_NUM_COMP];

  StopClock                     encTime;
  bool                          isSccWeak;
  bool                          isSccStrong;
  bool                          useME;
  bool                          useMCTF;
  bool                          useTS;
  bool                          useBDPCM;
  bool                          useIBC;
  bool                          useSAO;
  bool                          useNumRefs;
  bool                          useSelectiveRdoq;
  int                           useFastMrg;
  int                           useQtbttSpeedUpMode;
  int                           actualHeadBits;
  int                           actualTotalBits;
  std::shared_ptr<EncRCPic>     encRCPic;
  PicApsGlobal*                 picApsGlobal;
  PicApsGlobal*                 refApsGlobal;

  std::vector<SAOBlkParam>      m_sao[ 2 ];
  std::vector<uint8_t>          m_alfCtuEnabled[ MAX_NUM_COMP ];
  std::vector<short>            m_alfCtbFilterIndex;
  std::vector<uint8_t>          m_alfCtuAlternative[ MAX_NUM_COMP ];
  std::vector<std::atomic<int>>*  m_tileColsDone = nullptr;
  // While the picture is encoded: the bottom CTU_LINE_BOTTOM_ROWS luma rows (and the chroma rows beside them) of every CTU
  // line, unfiltered, owned by the slice encoder. Null otherwise; getRecoAboveCtuTop then reads the reconstruction.
  PelStorage*                   m_ctuLineBottoms = nullptr;
  // the deepest of those readers, EDO, looks 8 luma rows above a CU
  static constexpr int          CTU_LINE_BOTTOM_ROWS = 8;

  void*                         userData;

public:
  Slice*          allocateNewSlice();
  Slice*          swapSliceObject( Slice* p, uint32_t i );

  SAOBlkParam    *getSAO    (int id = 0)                     { return &m_sao[id][0]; };
  void            resizeSAO (unsigned numEntries, int dstid) { m_sao[dstid].resize(numEntries); }
  void            copySAO   (const Picture& src, int dstid)  { std::copy(src.m_sao[0].begin(), src.m_sao[0].end(), m_sao[dstid].begin()); }

  void            resizeAlfCtuBuffers( int numEntries );
};

int calcAndPrintHashStatus(const CPelUnitBuf& pic, const SEIDecodedPictureHash* pictureHashSEI, const BitDepths &bitDepths, const vvencMsgLevel msgl, MsgLog& logger );

typedef std::list<Picture*> PicList;

} // namespace vvenc

//! \}

