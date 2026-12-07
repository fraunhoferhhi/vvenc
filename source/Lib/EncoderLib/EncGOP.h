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
/** \file     EncGOP.h
    \brief    GOP encoder class (header)
*/

#pragma once

#include "EncSampleAdaptiveOffset.h"
#include "VLCWriter.h"
#include "SEIwrite.h"
#include "SEIEncoder.h"
#include "Analyze.h"
#include "EncPicture.h"
#include "CommonLib/Picture.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/Nal.h"
#include "EncHRD.h"

#include <deque>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include "EncStage.h"
#include "SEIFilmGrainAnalyzer.h"

#include <vector>
#include <list>
#include <stdlib.h>
#include <atomic>


#include "Utilities/NoMallocThreadPool.h"
#include <mutex>
#include <condition_variable>

//! \ingroup EncoderLib
//! \{

namespace vvenc {

// ====================================================================================================================

class InputByteStream;
class DecLib;
class EncHRD;
class MsgLog;
class GOPCfg;

// ====================================================================================================================

class EncGOP;
struct FinishTaskParam {
  EncGOP*     gopEncoder;
  EncPicture* picEncoder;
  Picture*    pic;
  unsigned    setupNum;   ///< the picture's place in the order of the setup tasks (when its setup runs as a task)
  FinishTaskParam()                                          : gopEncoder( nullptr ), picEncoder( nullptr ), pic( nullptr ), setupNum( 0 ) {}
  FinishTaskParam( EncGOP* _g, EncPicture* _e, Picture* _p ) : gopEncoder( _g ),      picEncoder( _e ),      pic( _p ),      setupNum( 0 ) {}
};

// ====================================================================================================================
struct RateCapParam {
  unsigned accumActualBits = 0;
  unsigned accumTargetBits = 0;
  unsigned accumGopCounter = 0;
  double   nonRateCapEstim = 0.0;
  int      gopAdaptedQPAdj = 0;

  void reset()
  {
    accumActualBits = 0;
    accumTargetBits = 0;
    accumGopCounter = 0;
  }
};

// ====================================================================================================================
// film grain parameters estimated by the film grain analysis, as signalled in the FGC SEI
struct FilmGrainParam {
  int               log2ScaleFactor = 0;
  SeiFgc::CompModel compModel[ MAX_NUM_COMP ];
  // With the lost-grain fit (--fga 2 and 3, EncGOP::xLostGrainSei): the shot the set belongs to (the start of its first
  // set) and the set's SEI fitted to the grain the coding lost, fitted once (EncGOP::xFreezeLostGrainFit).
  int               shotStartPoc = std::numeric_limits<int>::min();
  bool              fitFrozen    = false;
  SeiFgc            fit;

  FilmGrainParam() = default;
  // The parameters of the analysis, with the grain strength set to strength percent of the analysed grain.
  FilmGrainParam( const FGAnalyzer& fgAnalyzer, double strength )
  {
    fgAnalyzer.getSignalledParameters( strength, log2ScaleFactor, compModel );
    for( auto& cm : compModel )
    {
      // only the signalled intervals and model values, as the SEI writer expects
      cm.intensityValues.resize( cm.numIntensityIntervals );
      for( auto& iv : cm.intensityValues )
      {
        iv.compModelValue.resize( cm.numModelValues );
      }
    }
  }
};

class EncGOP : public EncStage
{
private:
  MsgLog&                   msg;

  Analyze                   m_AnalyzeAll;
  Analyze                   m_AnalyzeI;
  Analyze                   m_AnalyzeP;
  Analyze                   m_AnalyzeB;

  std::function<void( void*, vvencYUVBuffer* )> m_recYuvBufFunc;
  void*                                         m_recYuvBufCtx;

  NoMallocThreadPool*       m_threadPool;
  std::mutex                m_gopEncMutex;
  std::condition_variable   m_gopEncCond;
  // pictures finished so far and the count waitForFreeEncoders last returned on (both guarded by m_gopEncMutex)
  uint64_t                  m_numPicsFinished       = 0;
  uint64_t                  m_numPicsFinishedWaited = 0;
  XUCache                   m_shrdUnitCache;
  std::mutex                m_unitCacheMutex;

  const VVEncCfg*           m_pcEncCfg;
  const GOPCfg*             m_gopCfg;
  RateCtrl*                 m_pcRateCtrl;
  HLSWriter                 m_HLSWriter;
  SEIWriter                 m_seiWriter;
  SEIEncoder                m_seiEncoder;
  BlkStat                   m_BlkStat;

  ParameterSetMap<SPS>      m_spsMap;
  ParameterSetMap<PPS>      m_ppsMap;
  EncHRD                    m_EncHRD;
  VPS                       m_VPS;
  DCI                       m_DCI;

  bool                      m_isPreAnalysis;
  bool                      m_bFirstWrite;
  bool                      m_bRefreshPending;
  int                       m_lastCodingNum;
  int                       m_numPicsCoded;
  int                       m_numPicsInMissing;
  int                       m_numPicsOutOffset;
  uint64_t                  m_lastCts;
  int                       m_pocRecOut;
  int                       m_ticksPerFrameMul4;
  int                       m_lastIDR;
  int                       m_lastRasPoc;
  int                       m_pocCRA;
  int                       m_associatedIRAPPOC;
  vvencNalUnitType          m_associatedIRAPType;
  RateCapParam              m_rcap;

  ThreadRsrcPool            m_threadRsrc;          ///< CU encoders of the worker threads, shared by all picture encoders
  bool                      m_picSetupTasks;       ///< the pictures' setups run as thread pool tasks, see xEncodePicture
  unsigned                  m_numSetupsQueued;     ///< setup tasks queued so far (main thread only)
  std::atomic<unsigned>     m_numSetupsDone;       ///< setup tasks finished so far, which lets the next one in order run
  int64_t                   m_numPicsStarted;      ///< pictures that got a picture encoder so far (main thread only)
  std::list<EncPicture*>    m_freePicEncoderList;
  std::list<Picture*>       m_gopEncListInput;
  std::list<Picture*>       m_gopEncListOutput;
  std::list<Picture*>       m_procList;
  std::list<Picture*>       m_rcUpdateList;
  std::list<Picture*>       m_rcInputReorderList;  // used in RC in IFP lines synchro mode
  std::deque<PicApsGlobal*> m_globalApsList;
  std::vector<int>          m_globalCtuQpVector;
  bool                      m_forceSCC;

  FGAnalyzer              m_fgAnalyzer;                 ///< film grain analysis (--fga)

  // An analysis, run as a thread pool task. The tasks run one after the other in POC order (each waits for the
  // previous one), because every analysis adds to the statistics of the previous ones.
  struct FgaTask
  {
    EncGOP*        gop       = nullptr;
    Picture*       pic       = nullptr;
    int            codingNum = 0;   ///< the picture with whose access unit the result is taken
    int            startPoc  = std::numeric_limits<int>::min();   ///< the first picture in output order its result is for; written pictures keep theirs
    bool           sceneCut  = false;   ///< a scene cut lies between the previously analysed picture and this one
    bool           newShot   = false;   ///< the first analysis, or its set starts at a new scene cut: a new shot
    FilmGrainParam result;
    WaitCounter    counter;
  };
  std::deque<std::unique_ptr<FgaTask>> m_fgaTasks;      ///< analyses whose access unit is not written yet
  std::unique_ptr<FgaTask>             m_fgaConsumed;   ///< the last consumed task, kept until the next one has run
  FgaTask*                             m_fgaLast = nullptr;   ///< the last submitted task
  int                                  m_fgaPrevAnalysedPoc = std::numeric_limits<int>::min();   ///< POC of the last analysed picture
  // The film grain parameter sets by the POC from which they apply in output order: an analysis applies from the
  // picture after the previously analysed one, or from a scene cut between them, but never before the picture after
  // the last written one. A set is kept while a picture not written yet may need it (xAddFilmGrainParameters).
  std::map<int, FilmGrainParam> m_fgcByStartPoc;
  // The lowest POC whose access unit is not written yet, and the written POCs above it; in the pass that analyses.
  int                       m_fgcFirstUnwrittenPoc = 0;
  std::set<int>             m_fgcWrittenAfterUnwritten;
  bool                      m_fgcCompSignalled[ MAX_NUM_COMP ] = { false, false, false };   ///< components present in a parameter set so far
  // The latest access units written in the current coded layer video sequence (more than two GOPs), with the film
  // grain characteristics in effect for each, the last of them (in coding order), and whether a RASL picture carried a
  // film grain SEI since the last other picture; to decide where the SEI is needed.
  static constexpr size_t   FGC_SEI_HISTORY = 160;
  std::map<int, SeiFgc>     m_fgcWritten;
  int                       m_fgcLastWrittenPoc = std::numeric_limits<int>::min();
  bool                      m_fgcRaslSeiPending = false;
  // Access units written before the first picture of their parameter set in output order, whose film grain
  // characteristics are those of the set's lost-grain fit, not fitted yet (xLostGrainSei): their m_fgcWritten entries
  // are filled when it is.
  std::set<int>             m_fgcDeferred;
  // Decoders that apply a film grain SEI in decoding order (FFmpeg) need it in an access unit whose characteristics
  // differ from those of the access unit written before it. Where that access unit is a deferred one, the SEI is added
  // to it once its set is fitted, in the same GOP (a late SEI; EncLib holds the written access units back meanwhile,
  // filmGrainSeiHold): the deferred access units that get one, with their temporal layers; the late SEIs not added yet,
  // by POC (insertLateFilmGrainSeis); and whether a RASL picture got a late SEI since the last other picture.
  std::map<int, int>        m_fgcLate;
  std::vector<std::pair<int, NALUnitEBSP*>> m_fgcLateSeis;
  bool                      m_fgcRaslLatePending = false;
  // The film grain SEI fitted to the grain the coding lost (--fga 2 and 3, xLostGrainSei). Per temporal layer, the
  // spectra of its latest written picture (FGAnalyzer::lostGrainSpectra) with the shot of its parameter set, and the
  // layer's pictures per GOP, its weight in the pool of a fit.
  struct LostGrainPicture
  {
    int                            shotStartPoc = std::numeric_limits<int>::min();
    bool                           intra        = false;
    std::vector<LostGrainSpectrum> spectra[ MAX_NUM_COMP ];
  };
  std::vector<LostGrainPicture> m_lostGrainLatest;
  std::vector<int>              m_lostGrainLayerWeight;
  // What a fit is limited by, so that the synthesized grain does not pulse: the shot of the last fit that limits the next
  // (at first the first shot, which starts at min) and the first picture of its parameter set (the next fit's rise limit
  // counts the pictures since), per component and intensity interval its cut-offs and scaling factor, per component its
  // cut-off shift, and with the auto-regressive model (--fga 3) the grain of the filter last fitted
  // (FGAnalyzer::arGrain is computed once per filter).
  struct LostGrainFitted
  {
    int h, w, scale;
  };
  using LostGrainKey = std::tuple<int, int, int>;   ///< component, interval lower and upper bound
  struct ArGrainOfFilter
  {
    std::vector<int>    filter;   ///< log2 scale factor, then the model values after the scaling factor
    FGAnalyzer::ArGrain grain;
  };
  struct LostGrainState
  {
    int                                     shotStartPoc = std::numeric_limits<int>::min();
    int                                     setFirstPoc  = std::numeric_limits<int>::min();
    std::map<LostGrainKey, LostGrainFitted> fitted;
    std::map<int, std::pair<int, int>>      shift;   ///< component -> (dh, dw)
    ArGrainOfFilter                         arGrain[ MAX_NUM_COMP ];
  };
  LostGrainState            m_lostGrainState;

public:
  EncGOP( MsgLog& msglog );
  virtual ~EncGOP();

  void setRecYUVBufferCallback( void* ctx, std::function<void( void*, vvencYUVBuffer* )> func );

  void init               ( const VVEncCfg& encCfg, const GOPCfg* gopCfg, RateCtrl& rateCtrl, NoMallocThreadPool* threadPool, bool isPreAnalysis );
  void printOutSummary    ( const bool printMSEBasedSNR, const bool printSequenceMSE, const bool printHexPsnr );
  void getParameterSets   ( AccessUnitList& accessUnit );
  size_t filmGrainSeiHold ( ) const;
  void insertLateFilmGrainSeis( std::deque<AccessUnitList>& heldAccessUnits );

protected:
  virtual void initPicture    ( Picture* pic );
  virtual void processPictures( const PicList& picList, AccessUnitList& auList, PicList& doneList, PicList& freeList );
  virtual bool hasEnoughPictures( const PicList& picList ) const;
  virtual bool waitForFreeEncoders();
  virtual void startReadyPictures();

private:
  void xUpdateRasInit                 ( Slice* slice );
  void xProcessPictures               ( AccessUnitList& auList, PicList& doneList );
  bool xIsLockStep                    () const;
  bool xFetchOnEveryPass              ( bool lockStepMode ) const;
  void xStartPictures                 ( bool lockStepMode, bool fetchOnEveryPass, int maxStarts );   // maxStarts 0: no limit
  void xEncodePicture                 ( Picture* pic, EncPicture* picEncoder );
  void xOutputRecYuv                  ( const PicList& picList );
  void xReleasePictures               ( const PicList& picList, PicList& freeList );
  bool xFgaReadsSource                ( const Picture& pic ) const;

  void xInitVPS                       ( VPS &vps ) const;
  void xInitDCI                       ( DCI &dci, const SPS &sps, const int dciId ) const;
  void xInitConstraintInfo            ( ConstraintInfo &ci ) const;
  void xInitSPS                       ( SPS &sps ) const;
  void xInitPPS                       ( PPS &pps, const SPS &sps ) const;
  void xInitPPSforTiles               ( PPS &pps, const SPS &sps ) const;
  void xInitRPL                       ( SPS &sps ) const;
  void xInitHrdParameters             ( SPS &sps );

  vvencNalUnitType xGetNalUnitType    ( const GOPEntry* _gopEntry ) const;
  bool xIsSliceTemporalSwitchingPoint ( const Slice* slice, const PicList& picList ) const;

  void xSetupPicAps                   ( Picture* pic );
  void xAnalyzeFilmGrain              ( const Picture& current, const PicList& picList );
  void xIssueFgaTask                  ( Picture& pic, int codingNum );
  void xRunFgaTask                  ( FgaTask& task );
  void xWaitFgaTasks                ();
  void xInitPicsInCodingOrder         ( const PicList& picList );
  void xGetProcessingLists            ( std::list<Picture*>& procList, std::list<Picture*>& rcUpdateList, const bool lockStepMode );
  void xUpdateVAStartOfLastGop        ( Picture& keyPic ) const;
  void xInitGopQpCascade              ( Picture& keyPic, PicList::const_iterator picItr, const PicList& picList );
  void xInitFirstSlice                ( Picture& pic, const PicList& picList, bool isEncodeLtRef );
  void xInitSliceTMVPFlag             ( PicHeader* picHeader, const Slice* slice );
  void xUpdateRPRtmvp                 ( PicHeader* picHeader, Slice* slice );
  void xInitSliceMvdL1Zero            ( PicHeader* picHeader, const Slice* slice );
  void xSelectReferencePictureList    ( Slice* slice ) const;
  void xSyncAlfAps                    ( Picture& pic );

  void xUpdateRcIfp                   ();
  void xWritePicture                  ( Picture& pic, AccessUnitList& au, bool isEncodeLtRef );
  int  xWriteParameterSets            ( Picture& pic, AccessUnitList& accessUnit, HLSWriter& hlsWriter );
  int  xWritePictureSlices            ( Picture& pic, AccessUnitList& accessUnit, HLSWriter& hlsWriter );
  void xAddFilmGrainParameters       ( const FgaTask& task );
  const FilmGrainParam& xFilmGrainParametersAt( int poc ) const;
  FilmGrainParam& xFilmGrainParametersAt( int poc );
  SeiFgc xFilmGrainSei                ( const FilmGrainParam& param, ChromaFormat chromaFormat );
  bool xFilmGrainSeiNeeded           ( const Slice& slice, SeiFgc& sei, ChromaFormat chromaFormat, bool scaled );
  bool xAnalysesFilmGrain            ( ) const;
  void xMarkFilmGrainPocWritten      ( int poc );
  bool xFitsLostGrain                ( ) const;
  void xStoreLostGrainSpectra        ( Picture& pic ) const;
  void xKeepLostGrainSpectra         ( Picture& pic, const Slice& slice );
  bool xLostGrainSei                 ( int poc, bool required, ChromaFormat chromaFormat, SeiFgc& sei );
  void xFreezeLostGrainFit           ( int poc, ChromaFormat chromaFormat );
  void xFitToLostGrain               ( int shotStartPoc, ChromaFormat chromaFormat, int numPics, LostGrainState& state,
                                       SeiFgc& sei ) const;
  static void xFitLostGrainAr        ( int c, int bitDepth, int log2ScaleFactor, int numPics,
                                       const std::vector<FGAnalyzer::LostGrainPower>& power, LostGrainState& state,
                                       SeiFgc::CompModel& cm );
  static void xFitLostGrain          ( int c, int bitDepth, bool chroma420, int log2ScaleFactor, int numPics,
                                       const std::vector<FGAnalyzer::LostGrainPower>& power, LostGrainState& state,
                                       SeiFgc::CompModel& cm );
  void xWriteLeadingSEIs              ( Picture& pic, AccessUnitList& accessUnit );
  void xWriteTrailingSEIs             ( const Picture& pic, AccessUnitList& accessUnit, std::string& digestStr );
  int  xWriteVPS                      ( AccessUnitList &accessUnit, const VPS *vps, HLSWriter& hlsWriter );
  int  xWriteDCI                      ( AccessUnitList &accessUnit, const DCI *dci, HLSWriter& hlsWriter );
  int  xWriteSPS                      ( AccessUnitList &accessUnit, const SPS *sps, HLSWriter& hlsWriter );
  int  xWritePPS                      ( AccessUnitList &accessUnit, const PPS *pps, const SPS *sps, HLSWriter& hlsWriter );
  int  xWriteAPS                      ( AccessUnitList &accessUnit, const APS *aps, HLSWriter& hlsWriter, vvencNalUnitType eNalUnitType );
  void xWriteAccessUnitDelimiter      ( AccessUnitList &accessUnit, Slice* slice, bool IrapOrGdr, HLSWriter& hlsWriter );
  void xWriteSEI                      ( vvencNalUnitType naluType, SEIMessages& seiMessages, AccessUnitList &accessUnit, AccessUnitList::iterator &auPos, int temporalId, const SPS *sps );
  void xWriteSEISeparately            ( vvencNalUnitType naluType, SEIMessages& seiMessages, AccessUnitList &accessUnit, AccessUnitList::iterator &auPos, int temporalId, const SPS *sps );
  void xAttachSliceDataToNalUnit      ( OutputNALUnit& rNalu, const OutputBitstream* pcBitstreamRedirect );
  void xCabacZeroWordPadding          ( const Picture& pic, const Slice* slice, uint32_t binCountsInNalUnits, uint32_t numBytesInVclNalUnits, std::ostringstream &nalUnitData );

  void xUpdateRateCap();
  void xUpdateRateCapBits             ( const Picture* pic, const uint32_t uibits );
  void xAddPSNRStats( const Picture* pic, CPelUnitBuf cPicD, AccessUnitList&, bool printFrameMSE, double* PSNR_Y, bool isEncodeLtRef );
  uint64_t xFindDistortionPlane       ( const CPelBuf& pic0, const CPelBuf& pic1, uint32_t rshift ) const;
  void xPrintPictureInfo              ( const Picture& pic, AccessUnitList& accessUnit, const std::string& digestStr, bool printFrameMSE, bool isEncodeLtRef );
  inline bool xEncodersFinished       () { return ( int ) m_freePicEncoderList.size() >= std::max(1, m_pcEncCfg->m_maxParallelFrames); }
  inline bool xLockStepPicsFinished   ()
  {
    std::lock_guard<std::mutex> lock( m_gopEncMutex );
    return ( int ) m_freePicEncoderList.size() >= std::max(1, m_pcEncCfg->m_maxParallelFrames); 
  }
  void xForceScc                      ( Picture& pic );

};// END CLASS DEFINITION EncGOP

} // namespace vvenc

//! \}

