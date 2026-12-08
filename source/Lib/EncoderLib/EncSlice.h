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
/** \file     EncSlice.h
    \brief    slice encoder class (header)
*/

#pragma once

#include "EncCu.h"
#include "EncSampleAdaptiveOffset.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/Picture.h"
#include "InterSearch.h"
#include "Utilities/NoMallocThreadPool.h"

#include <atomic>
#include <array>
#include <functional>
#include <mutex>

//! \ingroup EncoderLib
//! \{

namespace vvenc {

struct SAOStatData;
class EncSampleAdaptiveOffset;
class EncAdaptiveLoopFilter;
class EncPicture;
class NoMallocThreadPool;
struct WaitCounter;
class MsgLog;

// ====================================================================================================================
// Class definition
// ====================================================================================================================

struct TileLineEncRsrc;
struct PerThreadRsrc;
struct CtuEncParam;

enum TaskType {
  CTU_ENCODE     = 0,
  LF_VER,
  LF_HOR,
  SAO_FILTER,
  ALF_GET_STATISTICS,
  ALF_DERIVE_FILTER,
  ALF_RECONSTRUCT,
  CCALF_GET_STATISTICS,
  CCALF_DERIVE_FILTER,
  CCALF_RECONSTRUCT,
  FINISH_SLICE,
  PROCESS_DONE
};

using ProcessCtuState = std::atomic<TaskType>;

/// Multi-slice IFP publishes the row-wise QPA history of the lowest temporal layer; the slice encoder and the GOP
/// encoder both gate their publication on it, so both ask this one predicate.
static inline bool publishesQpaHistory( const VVEncCfg& cfg, int tLayer )
{
  return cfg.m_numSlicesInPic > 1 && cfg.m_ifpLines > 0 && cfg.m_usePerceptQPA
      && cfg.m_internalUsePerceptQPATempFiltISlice == 2 && cfg.m_salienceBasedOpt && tLayer == 0;
}

/// Read-only audit points of the ALF/CCALF CTU stages, see ThreadRsrcPool::auditAlfRead
#if IFP_AUDIT_TRAIL
enum AlfAuditSite
{
  ALF_AUDIT_STAT = 0,       ///< ALF_GET_STATISTICS: segment CTUs of the CTU row below read from the pre-ALF buffer
  ALF_AUDIT_RECON,          ///< ALF_RECONSTRUCT: same region read while the ALF filter writes the reconstruction
  CCALF_AUDIT_STAT,         ///< CCALF_GET_STATISTICS: luma of the CTU row below read from the pre-ALF buffer
  CCALF_AUDIT_RECON,        ///< CCALF_RECONSTRUCT: same region read while CCALF filters the reconstruction
  ALF_AUDIT_DERIVE,         ///< ALF derive barrier: segment tails of all checked CTU rows before derivation
  CCALF_AUDIT_DERIVE,       ///< CCALF derive barrier: segment tails of all checked CTU rows before derivation
  ALF_AUDIT_DERIVE_WAIT,    ///< derive barrier observed a segment tail that is not ready yet
  ALF_AUDIT_ASU,            ///< ALF_RECONSTRUCT waited for the last CTU row of an ALF unit spanning several rows
  ALF_AUDIT_SITES
};
#endif

struct CtuEncodeCompletion
{
  void reset( unsigned numCtus )
  {
    done.lock();
    m_remaining.store( numCtus, std::memory_order_relaxed );
  }

  void complete()
  {
    // The last worker acquires all preceding workers' writes before publishing the barrier.
    if( m_remaining.fetch_sub( 1, std::memory_order_acq_rel ) == 1 )
      done.unlock();
  }

  Barrier done;

private:
  std::atomic<unsigned> m_remaining{ 0 };
};

/// CU encoders and scratch buffers for CTU tasks, one set per worker thread.
/// A worker runs one task at a time, so the slice encoders of all pictures that are encoded in
/// parallel can share these sets instead of owning one each. A set takes about 12 MB with 128x128
/// CTUs at the medium preset, and sharing saves one set per thread for every extra parallel frame.
class ThreadRsrcPool
{
public:
  ThreadRsrcPool() = default;
  ~ThreadRsrcPool();

  ThreadRsrcPool( const ThreadRsrcPool& )            = delete;
  ThreadRsrcPool& operator=( const ThreadRsrcPool& ) = delete;

  void           init( const VVEncCfg& encCfg, const SPS& sps, const PPS& pps, std::vector<int>* const globalCtuQpVector, RateCtrl& rateCtrl, const int numSets );
  PerThreadRsrc& get ( const int threadIdx )
  {
    CHECK( threadIdx < 0 || threadIdx >= ( int ) m_sets.size(), "no thread resources for this worker thread" );
    return *m_sets[threadIdx];
  }

#if IFP_AUDIT_TRAIL
  void beginCtu( const int threadIdx, const Slice& slice, const int ctuRsAddr );
  void endCtu( const int threadIdx );
  void printFrameParallelism( MsgLog& msg, int pass, const char* stage );

  bool recordRowPublication() const { return m_recordIfp; }
  void auditRowPublication( int poc, int row, int boundary, int badOwn, int badBelow, int badCtu, int badState, int readyValue, int readyExpected );
  void auditAlfRead( int poc, int row, int site, int examined, int badCtu, int badState );

private:
  struct ActiveCtu { const Picture* pic = nullptr; int poc = 0; int ctu = 0; int slice = 0; };
  std::vector<PerThreadRsrc*> m_sets;
  bool m_recordFrameParallelism = false;
  std::mutex m_activeCtuMutex;
  std::vector<ActiveCtu> m_activeCtus;
  std::array<ActiveCtu, 2> m_overlapWitness;
  unsigned m_peakConcurrentPictures = 0;
  bool m_recordIfp = false;
  unsigned m_ifpCtus = 0;
  ActiveCtu m_ifpWitness;
  int m_ifpRefPoc = 0, m_ifpRow = 0, m_ifpReady = 0, m_ifpRequired = 0, m_ifpPendingRow = 0, m_ifpPendingReady = 0;
  unsigned m_pubTiles = 0, m_pubRows = 0, m_pubBoundary = 0;
  unsigned m_pubBadOwn = 0, m_pubBadBelow = 0, m_pubBadReady = 0;
  int m_pubBadKind = 0, m_pubBadPoc = 0, m_pubBadRow = 0, m_pubBadCtu = 0, m_pubBadState = 0, m_pubBadValue = 0, m_pubBadExpected = 0;
  unsigned m_alfScans[ALF_AUDIT_SITES] = { 0 };
  unsigned m_alfBads[ALF_AUDIT_SITES]  = { 0 };
  int m_alfBadSite = 0, m_alfBadPoc = 0, m_alfBadRow = 0, m_alfBadCtu = 0, m_alfBadState = 0;
#else
private:
  std::vector<PerThreadRsrc*> m_sets;
#endif
};

/// slice encoder class
class EncSlice
{
private:
  // encoder configuration
  const VVEncCfg*              m_pcEncCfg;                           ///< encoder configuration class

  ThreadRsrcPool*              m_threadRsrc;
  PicEncState                  m_picEncState;                        ///< state that worker threads apply to their CU encoders
  std::vector<int>*            m_globalCtuQpVector;
  std::vector<TileLineEncRsrc*>m_TileLineEncRsrc;
  NoMallocThreadPool*          m_threadPool;
  WaitCounter*                 m_ctuTasksDoneCounter;
  CtuEncodeCompletion          m_ctuEncodeCompletion;
  bool                         m_publishQpaHistory = false;
  std::vector<ProcessCtuState> m_processStates;
  int                          m_ctuEncDelay;
  PelStorage                   m_ctuLineBottoms;                     ///< the encoded picture's unfiltered CTU line bottoms (Picture::m_ctuLineBottoms)

  LoopFilter*                  m_pLoopFilter;
  EncAdaptiveLoopFilter*       m_pALF;
  RateCtrl*                    m_pcRateCtrl;
  BinEncoder                   m_BinEncoder;
  CABACWriter                  m_CABACWriter;

  Ctx                          m_entropyCodingSyncContextState;      ///< context storage for state of contexts at the wavefront/WPP/entropy-coding-sync second CTU of tile-row used for writing
  std::vector<Ctx>             m_syncPicCtx;                         ///< context storage for state of contexts at the wavefront/WPP/entropy-coding-sync second CTU of tile-row used for estimation
  SliceType                    m_encCABACTableIdx;
  unsigned                     m_alfDeriveCtu;
  unsigned                     m_ccalfDeriveCtu;

  double                       m_saoDisabledRate[ MAX_NUM_COMP ][ VVENC_MAX_TLAYER ];
  bool                         m_saoEnabled[ MAX_NUM_COMP ];
  bool                         m_saoAllDisabled;
  std::vector<SAOBlkParam>     m_saoReconParams;
  std::vector<SAOStatData**>   m_saoStatData;
  SaoPreFilterEdges            m_saoPreFilterEdges;
  std::vector<CtuEncParam>     ctuEncParams;
  std::vector<int>             m_ctuAddrMap;

public:
  std::function<void( Picture& )> m_alfFiltersDerived;               ///< IFP: called when the ALF and CC-ALF filters (the APSs) are final

  EncSlice();
  virtual ~EncSlice();

  void    init                ( const VVEncCfg& encCfg,
                                const SPS& sps,
                                const PPS& pps,
                                std::vector<int>* const globalCtuQpVector,
                                LoopFilter& loopFilter,
                                EncAdaptiveLoopFilter& alf,
                                RateCtrl& rateCtrl,
                                NoMallocThreadPool* threadPool,
                                ThreadRsrcPool& threadRsrc,
                                WaitCounter* ctuTasksDoneCounter );

  void    initPic             ( Picture* pic );

  // compress and encode slice
  void    compressSlice       ( Picture* pic );      ///< analysis stage of slices
  void    encodeSliceData     ( Picture* pic, int sliceIdx );
  void    saoDisabledRate     ( CodingStructure& cs, SAOBlkParam* reconParams );
  void    finishCompressSlice ( Picture* pic, Slice& slice );
  const Barrier& getCtuEncodeDoneBarrier() const { return m_ctuEncodeCompletion.done; }

private:
  void    xInitSliceLambdaQP  ( Slice* slice );
  double  xCalculateLambda    ( const Slice* slice, const int depth, const double refQP, const double dQP, int& iQP );
  void    xProcessCtus        ( Picture* pic, const unsigned startCtuTsAddr, const unsigned boundingCtuTsAddr );
  bool    xCcAlfStatsUnused   ( const ProcessCtuState* processStates, const int ctuRsAddr ) const;
  template<bool checkReadyState=false>
  static bool xProcessCtuTask ( int taskIdx, void* taskParam );

  double  xGetQPForPicture    ( const Slice* slice );
  int     xGetQPForPicture    ( const Slice* slice, const int baseQP );

public:
  static int getCascadeQP     ( const VVEncCfg& encCfg, const GOPEntry& gopEntry, const bool isIntra, int qp, const int lumaQpBDOffset );
};

} // namespace vvenc

//! \}

